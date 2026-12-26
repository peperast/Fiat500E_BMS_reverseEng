// Fiat 500e BPCM <-> EVCU bus monitor (BPCM connector pins B3 = CAN+, B2 = CAN-).
// Listen-only: decodes the confirmed BPCM signals and serves them over Wi-Fi,
// plus a raw view of every ID with recently changed bytes highlighted.
// Board: WEMOS D1 MINI ESP32 + 3.3 V CAN transceiver (e.g. SN65HVD230).
#include <WiFi.h>
#include <WebServer.h>
#include "driver/twai.h"

#define CAN_TX GPIO_NUM_17  // not needed for listening: wire transceiver TXD to 3.3 V instead
#define CAN_RX GPIO_NUM_16  // transceiver CRX/RXD
const char *SSID = "500e-bus", *PASS = "change-me-500e";

// DECODER-BEGIN
struct Decoded {
  // BPCM (A046)
  bool  curValid; float current_A;     // + = discharge
  float packV;                          // V
  int   contactor;                      // 0258 byte 1 raw (38 open, 3A closed, 39 after opening)
  int   cellAvg, cellMax, cellMin;      // mV
  float lim[6];                         // kW: charge 10s, 2s, 30s, discharge 10s, 2s, 30s
  float soc;                            // %
  int   coolIn, coolOut, modMax, modMin, radiator;  // degC
  // other nodes
  int   hvRequest;                      // EVCU 0400A042 byte 4 (02 HV wanted, 03 ack closed)
  int   powerMode;                      // 022CA040 byte 2 (07 waking, 37 awake, 87 ready, E7 key-off)
  uint32_t seen[9];                     // millis() each source was last decoded
};
enum { S_0258, S_0640, S_0838, S_0848, S_0840, S_0E40, S_0400, S_022C, S_COUNT };

// Bits numbered from the most significant bit of byte 0, as in the logs.
static uint32_t bitsAt(const uint8_t *d, int start, int len) {
  uint32_t v = 0;
  for (int i = 0; i < len; i++) {
    int b = start + i;
    v = (v << 1) | ((d[b / 8] >> (7 - b % 8)) & 1);
  }
  return v;
}

void decodeFrame(Decoded &o, uint32_t id, const uint8_t *d, int dlc, uint32_t now) {
  switch (id) {
    case 0x0258A046:
      if (dlc < 6) return;
      o.contactor = d[1];
      {
        uint16_t raw = (d[2] << 8) | d[3];
        o.curValid = d[2] != 0xFF && raw != 0;
        if (o.curValid) o.current_A = (int(raw >> 5) - 1024) * 0.5f;
      }
      o.packV = ((d[4] << 4) | (d[5] >> 4)) * 0.125f;
      o.seen[S_0258] = now; break;
    case 0x0640A046:
      if (dlc < 6) return;
      o.cellAvg = ((d[0] << 8) | d[1]) >> 3;
      o.cellMax = ((d[2] << 8) | d[3]) >> 3;
      o.cellMin = ((d[4] << 8) | d[5]) >> 3;
      o.seen[S_0640] = now; break;
    case 0x0838A046:
      if (dlc < 7) return;
      for (int k = 0; k < 6; k++) o.lim[k] = bitsAt(d, k * 9, 9) * 0.25f;
      o.seen[S_0838] = now; break;
    case 0x0848A046:
      if (dlc < 1) return;
      o.soc = d[0] / 2.55f;
      o.seen[S_0848] = now; break;
    case 0x0840A046:
      if (dlc < 6) return;
      o.coolIn = d[0] - 40; o.coolOut = d[1] - 40;
      o.modMax = int(bitsAt(d, 25, 8)) - 40;
      o.modMin = int(bitsAt(d, 34, 8)) - 40;
      o.seen[S_0840] = now; break;
    case 0x0E40A046:
      if (dlc < 8) return;
      o.radiator = int(bitsAt(d, 51, 8)) - 40;
      o.seen[S_0E40] = now; break;
    case 0x0400A042:
      if (dlc < 5) return;
      o.hvRequest = d[4]; o.seen[S_0400] = now; break;
    case 0x022CA040:
      if (dlc < 3) return;
      o.powerMode = d[2]; o.seen[S_022C] = now; break;
  }
}
// DECODER-END

// Raw table of every ID seen, for decoding the rest.
struct RawId { uint32_t id; bool ext; uint8_t dlc, d[8]; uint32_t changed[8], last, first, count; };
const int MAX_IDS = 160;
RawId raws[MAX_IDS];
int nRaw = 0;

Decoded dec = {};
portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
const int rateK = 500;
volatile uint32_t frames = 0;

void onFrame(const twai_message_t &m, uint32_t now) {
  frames++;
  if (m.rtr) return;
  decodeFrame(dec, m.identifier, m.data, m.data_length_code, now);
  int k = 0;
  while (k < nRaw && (raws[k].id != m.identifier || raws[k].ext != (bool)m.extd)) k++;
  if (k == nRaw) {
    if (nRaw == MAX_IDS) return;
    raws[k] = {};
    raws[k].id = m.identifier; raws[k].ext = m.extd; raws[k].first = now; nRaw++;
  }
  RawId &r = raws[k];
  for (int i = 0; i < m.data_length_code && i < 8; i++)
    if (r.count && r.d[i] != m.data[i]) r.changed[i] = now;
  r.dlc = m.data_length_code;
  memcpy(r.d, m.data, 8);
  r.last = now; r.count++;
}

bool startCan() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX, CAN_RX, TWAI_MODE_LISTEN_ONLY);
  g.rx_queue_len = 256;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();   // this bus is 500 kbit/s; no scanning
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  return twai_driver_install(&g, &t, &f) == ESP_OK && twai_start() == ESP_OK;
}

// The CAN controller is set up once and never restarted, so the TX pin is not reconfigured
// while the car is awake. For a listen-only tap, also wire the transceiver's TXD to 3.3 V
// instead of to the ESP32, so it cannot drive the bus at all.
void canTask(void *) {
  startCan();
  for (;;) {
    twai_message_t m;
    if (twai_receive(&m, pdMS_TO_TICKS(100)) == ESP_OK) {
      portENTER_CRITICAL(&lock);
      onFrame(m, millis());
      portEXIT_CRITICAL(&lock);
    }
  }
}

const char PAGE[] PROGMEM = R"HTML(<!doctype html><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1"><title>500e bus</title>
<style>
:root{color-scheme:light dark;--bg:#eef1f3;--card:#fff;--ink:#17212b;--mute:#5b6773;--hi:#e8a317;--bad:#c62f2f;--ok:#23805a}
@media(prefers-color-scheme:dark){:root{--bg:#141b22;--card:#1d2731;--ink:#e6ecf0;--mute:#93a1ad}}
body{margin:0;padding:12px;background:var(--bg);color:var(--ink);font:15px system-ui,sans-serif;font-variant-numeric:tabular-nums}
h1{font-size:1.1rem;margin:0 0 8px}h2{font-size:.9rem;margin:16px 0 6px;color:var(--mute)}
.g{display:grid;grid-template-columns:repeat(auto-fill,minmax(150px,1fr));gap:8px}
.c{background:var(--card);border-radius:6px;padding:8px 10px}.c small{color:var(--mute);display:block}.c b{font-size:1.25rem}
.old{opacity:.35}.ok{color:var(--ok)}.bad{color:var(--bad)}
table{border-collapse:collapse;width:100%;font:13px ui-monospace,monospace}td,th{padding:2px 6px;text-align:left;white-space:nowrap}
tr:nth-child(even){background:var(--card)}.ch{background:var(--hi);color:#000;border-radius:3px}
button{font:inherit;padding:4px 10px}
</style>
<h1 id=st>Waiting for data</h1><div class=g id=t></div>
<h2>All IDs <button onclick="raw=!raw">show / hide</button> <small>bytes highlighted changed in the last 2 s</small></h2>
<table id=r></table>
<script>
let raw=true;
const PM={0x07:'waking',0x37:'awake',0x87:'READY',0xE7:'key off'},CT={0x38:'open',0x3A:'closed',0x39:'opened'},HV={2:'HV wanted',3:'closed ack',0:'none'};
const hx=(v,n=2)=>v.toString(16).toUpperCase().padStart(n,'0');
function card(l,v,u,age,cls=''){return`<div class="c ${age<0||age>2000?'old':''}"><small>${l}</small><b class="${cls}">${v}</b> ${u||''}</div>`}
async function tick(){try{
const d=await(await fetch('/data',{signal:AbortSignal.timeout(2000)})).json(),a=d.age,f=(x,n=1)=>x.toFixed(n);
st.textContent=`${d.frames} frames, ${d.rate} kbit/s`+(d.frames?'':' – no traffic: wake the car, or check CAN-H/CAN-L');
t.innerHTML=
 card('Power mode',PM[d.pm]||('0x'+hx(d.pm)),'',a[7])+
 card('Contactors',CT[d.ct]||('0x'+hx(d.ct)),'',a[0],d.ct==0x3A?'ok':'')+
 card('EVCU HV request',HV[d.hv]??('0x'+hx(d.hv)),'',a[6])+
 card('Pack voltage',f(d.v),'V',a[0])+
 card('Pack current',d.iv?f(d.i):'–','A',a[0])+
 card('Power',d.iv?f(d.v*d.i/1000,2):'–','kW',a[0])+
 card('SOC (BPCM)',f(d.soc),'%',a[3])+
 card('Cell max / min',d.cmax+' / '+d.cmin,'mV',a[1])+
 card('Cell avg / spread',d.cavg+' / '+(d.cmax-d.cmin),'mV',a[1],d.cmax-d.cmin>100?'bad':'')+
 card('Charge limit 2 / 10 / 30 s',d.lim[1]+' / '+d.lim[0]+' / '+d.lim[2],'kW',a[2])+
 card('Discharge limit 2 / 10 / 30 s',d.lim[4]+' / '+d.lim[3]+' / '+d.lim[5],'kW',a[2])+
 card('Module temp max / min',d.tmax+' / '+d.tmin,'°C',a[4])+
 card('Coolant in / out',d.cin+' / '+d.cout,'°C',a[4])+
 card('Radiator inlet',d.rad,'°C',a[5]);
r.innerHTML=raw?'<tr><th>ID<th>Hz<th>Data'+d.raw.map(x=>`<tr><td>${hx(x[0],x[1]?8:3)}<td>${x[3]}<td>`+x[4].map((b,i)=>`<span class="${x[5]>>i&1?'ch':''}">${hx(b)}</span>`).join(' ')).join(''):'';
}catch(e){st.textContent='Lost connection to the ESP32'}
setTimeout(tick,500)}
tick();
</script>)HTML";

WebServer server(80);

void sendData() {
  uint32_t now = millis();
  portENTER_CRITICAL(&lock);
  Decoded o = dec;
  int n = nRaw;
  static RawId snap[MAX_IDS];
  memcpy(snap, raws, sizeof(RawId) * n);
  uint32_t fr = frames;
  portEXIT_CRITICAL(&lock);
  String j; j.reserve(4000 + n * 70);
  j += "{\"frames\":" + String(fr) + ",\"rate\":" + String(rateK);
  j += ",\"age\":[";
  for (int k = 0; k < S_COUNT; k++) j += String(k ? "," : "") + (o.seen[k] ? String(now - o.seen[k]) : String(-1));
  j += "],\"pm\":" + String(o.powerMode) + ",\"ct\":" + String(o.contactor) + ",\"hv\":" + String(o.hvRequest);
  j += ",\"v\":" + String(o.packV, 2) + ",\"iv\":" + String(o.curValid ? 1 : 0) + ",\"i\":" + String(o.current_A, 1);
  j += ",\"soc\":" + String(o.soc, 2) + ",\"cavg\":" + String(o.cellAvg) + ",\"cmax\":" + String(o.cellMax) + ",\"cmin\":" + String(o.cellMin);
  j += ",\"lim\":[";
  for (int k = 0; k < 6; k++) j += String(k ? "," : "") + String(o.lim[k], 2);
  j += "],\"tmax\":" + String(o.modMax) + ",\"tmin\":" + String(o.modMin) + ",\"cin\":" + String(o.coolIn) +
       ",\"cout\":" + String(o.coolOut) + ",\"rad\":" + String(o.radiator) + ",\"raw\":[";
  // sort by ID (11-bit IDs first) for a stable table
  int idx[MAX_IDS];
  for (int k = 0; k < n; k++) idx[k] = k;
  for (int a = 1; a < n; a++) { int v = idx[a], b = a - 1;
    while (b >= 0 && (snap[idx[b]].id & 0x1FFFFFFF) > (snap[v].id & 0x1FFFFFFF)) { idx[b + 1] = idx[b]; b--; } idx[b + 1] = v; }
  bool first = true;
  for (int q = 0; q < n; q++) {
    RawId &r = snap[idx[q]];
    if (now - r.last > 5000) continue;                 // hide IDs that went quiet
    float hz = r.count > 1 && r.last > r.first ? (r.count - 1) * 1000.0f / (r.last - r.first) : 0;
    int mask = 0;
    for (int i = 0; i < r.dlc && i < 8; i++) if (r.changed[i] && now - r.changed[i] < 2000) mask |= 1 << i;
    j += String(first ? "" : ",") + "[" + String(r.id) + "," + (r.ext ? "1" : "0") + "," + String(r.dlc) + "," +
         String(hz, hz < 10 ? 1 : 0) + ",[";
    for (int i = 0; i < r.dlc && i < 8; i++) j += String(i ? "," : "") + String(r.d[i]);
    j += "]," + String(mask) + "]";
    first = false;
  }
  server.send(200, "application/json", j + "]}");
}

void setup() {
  WiFi.softAP(SSID, PASS);
  server.on("/", [] { server.send_P(200, "text/html", PAGE); });
  server.on("/data", sendData);
  server.begin();
  xTaskCreatePinnedToCore(canTask, "can", 4096, nullptr, 5, nullptr, 1);
}

void loop() { server.handleClient(); delay(2); }
