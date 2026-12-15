// Fiat 500e 97-cell live display. Listen-only on the pack's internal CAN bus.
// Board: WEMOS D1 MINI ESP32 + 3.3 V CAN transceiver (e.g. SN65HVD230).
#include <WiFi.h>
#include <WebServer.h>
#include "driver/twai.h"

#define CAN_TX GPIO_NUM_17   // transceiver CTX/TXD
#define CAN_RX GPIO_NUM_16   // transceiver CRX/RXD
const char *SSID = "500e-cells", *PASS = "12345678";

// DECODER-BEGIN
// Calibration: mV = raw * CAL_GAIN + CAL_OFFSET. Fitted to 33 multimeter readings on
// CSC 0, 1, 5, 6, 7 and 8 (about 20 mV typical error, worst 78 mV). Pack sum 275.3 V
// against a metered 274.8 V. CSC 2 and 4 have no direct measurements yet.
// The gain is the 14-bit ADC scale of a 6.25 V full-scale monitor (6250 / 16383 mV per
// count); only the offset is fitted. Retune the offset when you take more readings.
const float CAL_GAIN = 0.38149f, CAL_OFFSET = 18.2f;
const int CELLS[9] = {12,10,10,10,10,10,11,12,12};
struct Board { uint8_t buf[40]; int len, got; uint8_t seq; bool active;
               int mv[12]; uint32_t stamp; bool seen; } boards[9];

void decode(Board &b, int n, uint32_t now) {
  if (b.len < 13 + (n * 14 + 7) / 8 || b.buf[0] != 0x71 || b.buf[1] != 0x07) return;
  for (int c = 0; c < n; c++) {
    int raw = 0;
    for (int i = 0, bit = 13 * 8 + c * 14; i < 14; i++, bit++)
      raw = (raw << 1) | ((b.buf[bit / 8] >> (7 - bit % 8)) & 1);
    b.mv[c] = lroundf(raw * CAL_GAIN + CAL_OFFSET);
  }
  b.stamp = now; b.seen = true;
}

void onFrame(uint32_t id, const uint8_t *d, int dlc, uint32_t now) {
  if (id < 0x11 || id > 0x21 || !(id & 1) || dlc < 3) return;
  int k = (id - 0x11) / 2;
  Board &b = boards[k];
  int type = d[0] >> 4;
  if (type == 1) {                      // first frame
    b.len = ((d[0] & 15) << 8) | d[1];
    b.active = dlc == 8 && b.len <= (int)sizeof(b.buf) && b.len > 6;
    if (b.active) { memcpy(b.buf, d + 2, 6); b.got = 6; b.seq = 1; }
  } else if (type == 2 && b.active) {   // consecutive frame
    if ((d[0] & 15) != b.seq) { b.active = false; return; }
    b.seq = (b.seq + 1) & 15;
    int n = min(dlc - 1, b.len - b.got);
    memcpy(b.buf + b.got, d + 1, n); b.got += n;
    if (b.got >= b.len) { b.active = false; decode(b, CELLS[k], now); }
  }
}
// DECODER-END

const char PAGE[] PROGMEM = R"HTML(<!doctype html><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1"><title>500e cells</title>
<style>
:root{color-scheme:light dark;--bg:#eef1f3;--ink:#17212b;--low:#c62f2f;--mid:#b97800;--ok:#23805a}
@media(prefers-color-scheme:dark){:root{--bg:#141b22;--ink:#e6ecf0}}
body{margin:0;padding:12px;background:var(--bg);color:var(--ink);font:15px system-ui,sans-serif;font-variant-numeric:tabular-nums}
h1{font-size:1.15rem;margin:0 0 4px}h2{font-size:.95rem;margin:14px 0 4px}
.g{display:grid;grid-template-columns:repeat(4,1fr);gap:3px}
@media(min-width:800px){.g{grid-template-columns:repeat(12,1fr)}}
.c{padding:4px;border-radius:3px;color:#fff;background:#6b7580;text-align:center}
.c small{display:block;opacity:.85}.low{background:var(--low)}.mid{background:var(--mid)}.ok{background:var(--ok)}
.min{outline:3px solid var(--ink)}.old{opacity:.4}
</style><h1 id=s>Waiting for data</h1>
<div>Red below 2.5 V, amber below 3.0 V. Outline marks the lowest cell. Faded means no fresh data.</div><div id=b></div>
<script>
async function tick(){try{
const d=await(await fetch('/data',{signal:AbortSignal.timeout(2000)})).json();
const all=d.b.filter(x=>x.age>=0&&x.age<2000).flatMap(x=>x.v),lo=Math.min(...all),hi=Math.max(...all),f=v=>(v/1000).toFixed(3);
s.textContent=all.length?`${(all.reduce((a,v)=>a+v,0)/1000).toFixed(1)} V from ${all.length}/97 cells, ${f(lo)} to ${f(hi)} V, ${all.filter(v=>v<2500).length} below 2.5 V`:`No cell data. Check A2 wake and wiring (${d.rate} kbit/s)`;
let n=0;b.innerHTML=d.b.map((x,i)=>`<h2>CSC ${i}</h2><div class="g ${x.age<0||x.age>=2000?'old':''}">`+x.v.map(v=>{n++;
const k=x.age<0?'':v<2500?'low':v<3000?'mid':'ok';
return `<div class="c ${k} ${v==lo&&k?'min':''}"><small>${n}</small>${x.age<0?'-':f(v)}</div>`}).join('')+'</div>').join('');
}catch(e){s.textContent='Lost connection to the ESP32'}
setTimeout(tick,500)}
tick()
</script>)HTML";

WebServer server(80);
portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
volatile int rateK = 500;

bool startCan(int k) {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX, CAN_RX, TWAI_MODE_LISTEN_ONLY);
  g.rx_queue_len = 128;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  if (k == 250) t = TWAI_TIMING_CONFIG_250KBITS();
  if (k == 125) t = TWAI_TIMING_CONFIG_125KBITS();
  if (k == 1000) t = TWAI_TIMING_CONFIG_1MBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  return twai_driver_install(&g, &t, &f) == ESP_OK && twai_start() == ESP_OK;
}

void canTask(void *) {
  const int rates[] = {500, 250, 125, 1000};
  int r = 0; bool locked = false;
  startCan(rates[0]);
  uint32_t since = millis();
  for (;;) {
    twai_message_t m;
    if (twai_receive(&m, pdMS_TO_TICKS(100)) == ESP_OK) {
      locked = true;
      if (!m.rtr) {
        portENTER_CRITICAL(&lock);
        onFrame(m.identifier, m.data, m.data_length_code, millis());
        portEXIT_CRITICAL(&lock);
      }
    } else if (!locked && millis() - since > 1500) {  // try the next bitrate
      twai_stop(); twai_driver_uninstall();
      r = (r + 1) % 4; rateK = rates[r]; startCan(rates[r]); since = millis();
    }
  }
}

void sendData() {
  String j = "{\"rate\":" + String(rateK) + ",\"b\":[";
  for (int i = 0; i < 9; i++) {
    portENTER_CRITICAL(&lock);
    Board b = boards[i];
    portEXIT_CRITICAL(&lock);
    j += String(i ? "," : "") + "{\"age\":" + (b.seen ? String(millis() - b.stamp) : String(-1)) + ",\"v\":[";
    for (int c = 0; c < CELLS[i]; c++) j += String(c ? "," : "") + b.mv[c];
    j += "]}";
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
