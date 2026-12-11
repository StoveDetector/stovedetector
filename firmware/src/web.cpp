#include "web.h"

#include <Arduino.h>
#include <ArduinoJson.h>
#include <ESPmDNS.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <WiFiManager.h>
#include <cmath>
#include <cstring>

#include "config.h"
#include "safety.h"
#include "settings.h"

namespace web {

namespace {

WebServer server(80);
WiFiManager wm;
String device_id;
bool server_started = false;
bool portal_active = false;
uint32_t last_sent_seq = 0;
uint32_t boot_press_start = 0;

// Embedded single-page thermal heatmap + ThermalObserver telemetry dashboard.
static const char kIndexHtml[] PROGMEM = R"HTML(<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>StoveDetector</title>
<style>
:root{--bg:#0f1115;--card:#181c23;--line:#2a3140;--txt:#e6edf3;--mut:#8b949e;--ok:#3fb950;--warn:#d29922;--bad:#f85149;--cool:#58a6ff}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--txt);font:15px/1.45 -apple-system,BlinkMacSystemFont,Segoe UI,Roboto,sans-serif}
.wrap{max-width:760px;margin:0 auto;padding:16px}
header{display:flex;justify-content:space-between;align-items:center;margin-bottom:14px;gap:10px;flex-wrap:wrap}
h1{font-size:20px;margin:0} .badge{padding:4px 10px;border-radius:999px;font-weight:700;text-transform:uppercase;font-size:12px;letter-spacing:.04em}
.b-idle{background:#21262d;color:var(--mut)}.b-watching{background:#341a00;color:var(--warn)}.b-cooling{background:#0c2d6b;color:var(--cool)}.b-alarm{background:#490202;color:var(--bad)}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:14px;margin-bottom:14px}
canvas{width:100%;aspect-ratio:32/24;border-radius:8px;image-rendering:pixelated;display:block;background:#000}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(135px,1fr));gap:10px;margin-top:12px}
.stat{background:#11141a;border:1px solid var(--line);border-radius:8px;padding:10px}
.stat .k{font-size:11px;color:var(--mut);text-transform:uppercase;letter-spacing:.04em}.stat .v{font-size:18px;font-weight:700;margin-top:2px}
.row{display:flex;gap:8px;flex-wrap:wrap;margin-top:10px}
button{background:#238636;color:#fff;border:0;border-radius:8px;padding:8px 13px;font-weight:600;cursor:pointer;font-size:14px}
button.sec{background:#21262d;border:1px solid var(--line);color:var(--txt)} button.danger{background:#da3633}
label{display:flex;flex-direction:column;gap:4px;font-size:12px;color:var(--mut);flex:1;min-width:130px}
input{background:#0d1117;border:1px solid var(--line);color:var(--txt);border-radius:6px;padding:7px 9px;font-size:14px}
.msg{font-size:13px;color:var(--ok);margin-top:8px;min-height:18px}
</style></head><body><div class="wrap">
<header><h1 id="dev">StoveDetector</h1><span id="phase" class="badge b-idle">loading</span></header>
<div class="card">
  <canvas id="cv" width="32" height="24"></canvas>
  <div class="grid">
    <div class="stat"><div class="k">Max Temp</div><div class="v" id="tmax">--</div></div>
    <div class="stat"><div class="k">Excess (T-Tr)</div><div class="v" id="exc">--</div></div>
    <div class="stat"><div class="k">Cooling &tau;</div><div class="v" id="tau">--</div></div>
    <div class="stat"><div class="k">Active Heat</div><div class="v" id="heat">--</div></div>
    <div class="stat"><div class="k">Remaining</div><div class="v" id="rem">--</div></div>
    <div class="stat"><div class="k">Snooze</div><div class="v" id="snz">--</div></div>
  </div>
  <div class="row">
    <button class="sec" onclick="snooze(15)">Snooze 15m</button>
    <button class="sec" onclick="snooze(30)">Snooze 30m</button>
    <button class="sec" onclick="snooze(60)">Snooze 60m</button>
    <button class="danger" onclick="snooze(0)">Clear Snooze</button>
    <button class="sec" onclick="fetch('/api/beep',{method:'POST'})">Test Beep</button>
  </div>
</div>
<div class="card">
  <strong>Settings</strong>
  <div class="row">
    <label>Hot Threshold (&deg;C)<input id="hot_c" type="number" min="29" max="300"></label>
    <label>Timeout (s)<input id="timeout_s" type="number" min="30" max="3600"></label>
    <label>Room Ref (&deg;C)<input id="room_c" type="number" min="10" max="40"></label>
  </div>
  <div class="row">
    <label>Buzzer Vol (%)<input id="bvol" type="number" min="0" max="100"></label>
    <label>Buzzer Hz<input id="bhz" type="number" min="500" max="4000"></label>
    <label>Active Buzzer<input id="bact" type="checkbox" style="width:20px;height:20px;margin-top:6px"></label>
  </div>
  <div class="row">
    <label style="flex:2">Webhook URL (optional HTTP/HTTPS JSON POST on alarm)<input id="wh" type="url" placeholder="https://ntfy.sh/my-stove or http://homeassistant.local:8123/api/webhook/..."></label>
  </div>
  <div class="row">
    <button onclick="saveCfg()">Save Settings</button>
    <button class="sec" onclick="testWh()">Test Webhook</button>
  </div>
  <div id="msg" class="msg"></div>
</div>
<div style="font-size:12px;color:var(--mut)" id="foot"></div>
</div>
<script>
const $=id=>document.getElementById(id);
let loaded=false;
function heatColor(t,lo,hi){
  const u=Math.max(0,Math.min(1,(t-lo)/Math.max(10,hi-lo)));
  const r=Math.round(Math.min(255,Math.max(0,255*(u<0.5?u*2:1))));
  const g=Math.round(Math.min(255,Math.max(0,255*(u<0.3?0:(u<0.8?(u-0.3)*2:1)))));
  const b=Math.round(Math.min(255,Math.max(0,255*(u<0.4?0.3+u*1.5:(u<0.7?(0.7-u)*3:0)))));
  return [r,g,b];
}
async function pollStatus(){
  try{
    const r=await fetch('/api/status'); const d=await r.json();
    $('dev').textContent=d.device+' ('+d.fw+')';
    const p=d.phase||'idle';
    $('phase').textContent=d.sensor_ok?p:'sensor fault';
    $('phase').className='badge b-'+(d.sensor_ok?p:'alarm');
    $('tmax').textContent=d.sensor_ok?d.max_temp_c.toFixed(1)+' °C':'--';
    $('exc').textContent=d.sensor_ok?d.excess_c.toFixed(1)+' °C':'--';
    $('tau').textContent=(d.tau_est_s==null)?'flat/heat':Math.round(d.tau_est_s)+' s';
    $('heat').textContent=d.active_heat?'YES':'no';
    $('rem').textContent=p==='idle'?'--':Math.ceil(d.remaining_s)+' s';
    $('snz').textContent=d.snooze_s>0?Math.ceil(d.snooze_s/60)+' m':'off';
    $('foot').textContent='Sensor die: '+(d.die_temp_c==null?'--':d.die_temp_c.toFixed(1)+' °C')+
      ' · Room median: '+d.room_median_c.toFixed(1)+' °C · Frames: '+d.frames+' · WiFi RSSI: '+d.rssi+' dBm';
    if(!loaded){
      loaded=true;
      $('hot_c').value=d.settings.hot_c; $('timeout_s').value=d.settings.timeout_s;
      $('room_c').value=d.settings.room_c; $('bvol').value=d.settings.buzzer_vol;
      $('bhz').value=d.settings.buzzer_hz; $('bact').checked=d.settings.buzzer_active;
      $('wh').value=d.settings.webhook_url||'';
    }
  }catch(e){}
}
async function pollFrame(){
  try{
    const r=await fetch('/api/frame'); if(!r.ok) return;
    const d=await r.json(); const px=d.pixels; if(!px||px.length!==768) return;
    let lo=999,hi=-999; for(const v of px){if(v<lo)lo=v;if(v>hi)hi=v;}
    const ctx=$('cv').getContext('2d'); const img=ctx.createImageData(32,24);
    for(let i=0;i<768;i++){
      const c=heatColor(px[i],lo,Math.max(hi,lo+15));
      img.data[i*4]=c[0]; img.data[i*4+1]=c[1]; img.data[i*4+2]=c[2]; img.data[i*4+3]=255;
    }
    ctx.putImageData(img,0,0);
    ctx.strokeStyle='#ffffff'; ctx.lineWidth=0.6;
    ctx.strokeRect(d.hot_col+0.15,d.hot_row+0.15,0.7,0.7);
  }catch(e){}
}
async function snooze(m){
  await fetch('/api/snooze',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({minutes:m})});
  $('msg').textContent=m?('Snoozed '+m+' min'):'Snooze cleared'; pollStatus();
}
async function saveCfg(){
  const body={hot_c:+$('hot_c').value,timeout_s:+$('timeout_s').value,room_c:+$('room_c').value,
    buzzer_vol:+$('bvol').value,buzzer_hz:+$('bhz').value,buzzer_active:$('bact').checked,webhook_url:$('wh').value.trim()};
  const r=await fetch('/api/settings',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
  $('msg').textContent=r.ok?'Saved to flash':'Save failed'; pollStatus();
}
async function testWh(){
  $('msg').textContent='Sending test webhook...';
  const r=await fetch('/api/webhook-test',{method:'POST'});
  const t=await r.text(); $('msg').textContent=t;
}
setInterval(pollStatus,1000); setInterval(pollFrame,1500); pollStatus(); pollFrame();
</script></body></html>)HTML";

bool postWebhook(const char* url, const char* event_name, const safety::Snapshot& snap) {
    if (!url || !*url || WiFi.status() != WL_CONNECTED) return false;

    JsonDocument doc;
    doc["device"] = device_id;
    doc["event"] = event_name;
    doc["phase"] = sd::phaseName(snap.telem.phase);
    doc["max_temp_c"] = snap.max_temp_c;
    doc["excess_c"] = snap.telem.excess_c;
    if (std::isfinite(snap.telem.tau_est_s)) doc["tau_est_s"] = snap.telem.tau_est_s;
    doc["active_heat"] = snap.telem.active_heat;
    doc["elapsed_s"] = snap.telem.elapsed_s;
    doc["remaining_s"] = snap.telem.remaining_s;

    String payload;
    serializeJson(doc, payload);

    HTTPClient http;
    http.setTimeout(5000);
    int code = -1;
    if (strncmp(url, "https://", 8) == 0) {
        WiFiClientSecure client;
        client.setInsecure();  // Replace with setCACert() if pinning a specific server CA.
        if (http.begin(client, url)) {
            http.addHeader("Content-Type", "application/json");
            code = http.POST(payload);
            http.end();
        }
    } else if (strncmp(url, "http://", 7) == 0) {
        WiFiClient client;
        if (http.begin(client, url)) {
            http.addHeader("Content-Type", "application/json");
            code = http.POST(payload);
            http.end();
        }
    }
    Serial.printf("[webhook] %s -> HTTP %d\n", event_name, code);
    return code >= 200 && code < 300;
}

void handleRoot() { server.send_P(200, "text/html; charset=utf-8", kIndexHtml); }

void handleStatus() {
    safety::Snapshot snap;
    safety::getSnapshot(&snap);
    const settings::Data cfg = settings::get();

    JsonDocument doc;
    doc["device"] = device_id;
    doc["fw"] = SD_FW_VERSION;
    doc["sensor_ok"] = snap.sensor_ok;
    doc["phase"] = sd::phaseName(snap.telem.phase);
    doc["max_temp_c"] = snap.max_temp_c;
    doc["room_median_c"] = snap.room_median_c;
    doc["excess_c"] = snap.telem.excess_c;
    if (std::isfinite(snap.telem.tau_est_s)) {
        doc["tau_est_s"] = snap.telem.tau_est_s;
    } else {
        doc["tau_est_s"] = nullptr;
    }
    doc["rate_per_s"] = snap.telem.rate_per_s;
    doc["active_heat"] = snap.telem.active_heat;
    doc["elapsed_s"] = snap.telem.elapsed_s;
    doc["remaining_s"] = snap.telem.remaining_s;
    doc["snooze_s"] = snap.snooze_remaining_s;
    doc["motion"] = snap.motion;
    doc["mask_guard"] = snap.mask_guard;
    if (std::isfinite(snap.die_temp_c)) {
        doc["die_temp_c"] = snap.die_temp_c;
    } else {
        doc["die_temp_c"] = nullptr;
    }
    doc["flagged_pixels"] = snap.flagged_pixels;
    doc["frames"] = snap.frame_count;
    doc["rssi"] = WiFi.RSSI();
    doc["ip"] = WiFi.localIP().toString();

    JsonObject s = doc["settings"].to<JsonObject>();
    s["hot_c"] = cfg.hot_c;
    s["timeout_s"] = cfg.timeout_s;
    s["room_c"] = cfg.room_c;
    s["buzzer_vol"] = cfg.buzzer_vol;
    s["buzzer_hz"] = cfg.buzzer_hz;
    s["buzzer_active"] = cfg.buzzer_active;
    s["webhook_url"] = cfg.webhook_url;

    String out;
    serializeJson(doc, out);
    server.send(200, "application/json", out);
}

void handleFrame() {
    static float frame[sd::kPixels];
    int hr = 0, hc = 0;
    if (!safety::getFrame(frame, &hr, &hc)) {
        server.send(503, "application/json", "{\"error\":\"no frame yet\"}");
        return;
    }
    String out;
    out.reserve(5200);
    out += "{\"rows\":24,\"cols\":32,\"hot_row\":";
    out += String(hr);
    out += ",\"hot_col\":";
    out += String(hc);
    out += ",\"pixels\":[";
    char buf[16];
    for (int i = 0; i < sd::kPixels; ++i) {
        if (i) out += ',';
        snprintf(buf, sizeof(buf), "%.1f", frame[i]);
        out += buf;
    }
    out += "]}";
    server.send(200, "application/json", out);
}

void handleSnooze() {
    JsonDocument doc;
    if (deserializeJson(doc, server.arg("plain")) != DeserializationError::Ok) {
        server.send(400, "application/json", "{\"error\":\"bad json\"}");
        return;
    }
    safety::setSnoozeMinutes(doc["minutes"] | 0);
    server.send(200, "application/json", "{\"ok\":true}");
}

void handleSettings() {
    JsonDocument doc;
    if (deserializeJson(doc, server.arg("plain")) != DeserializationError::Ok) {
        server.send(400, "application/json", "{\"error\":\"bad json\"}");
        return;
    }
    settings::Data cfg = settings::get();
    if (doc["hot_c"].is<int>()) cfg.hot_c = doc["hot_c"];
    if (doc["timeout_s"].is<int>()) cfg.timeout_s = doc["timeout_s"];
    if (doc["room_c"].is<int>()) cfg.room_c = doc["room_c"];
    if (doc["buzzer_vol"].is<int>()) cfg.buzzer_vol = doc["buzzer_vol"];
    if (doc["buzzer_hz"].is<int>()) cfg.buzzer_hz = doc["buzzer_hz"];
    if (doc["buzzer_active"].is<bool>()) cfg.buzzer_active = doc["buzzer_active"];
    if (doc["webhook_url"].is<const char*>()) {
        strncpy(cfg.webhook_url, doc["webhook_url"].as<const char*>(), SD_WEBHOOK_URL_MAX - 1);
        cfg.webhook_url[SD_WEBHOOK_URL_MAX - 1] = '\0';
    }
    if (!settings::save(cfg)) {
        server.send(500, "application/json", "{\"error\":\"save failed\"}");
        return;
    }
    server.send(200, "application/json", "{\"ok\":true}");
}

void handleBeep() {
    safety::triggerTestBeep();
    server.send(200, "application/json", "{\"ok\":true}");
}

void handleWebhookTest() {
    const settings::Data cfg = settings::get();
    if (!cfg.webhook_url[0]) {
        server.send(400, "text/plain", "Set and save a webhook URL first");
        return;
    }
    safety::Snapshot snap;
    safety::getSnapshot(&snap);
    const bool ok = postWebhook(cfg.webhook_url, "test", snap);
    server.send(ok ? 200 : 502, "text/plain", ok ? "Webhook delivered (2xx)" : "Webhook failed");
}

void startWebServer() {
    if (server_started) return;
    server.on("/", HTTP_GET, handleRoot);
    server.on("/api/status", HTTP_GET, handleStatus);
    server.on("/api/frame", HTTP_GET, handleFrame);
    server.on("/api/snooze", HTTP_POST, handleSnooze);
    server.on("/api/settings", HTTP_POST, handleSettings);
    server.on("/api/beep", HTTP_POST, handleBeep);
    server.on("/api/webhook-test", HTTP_POST, handleWebhookTest);
    server.begin();
    server_started = true;
    MDNS.begin(SD_MDNS_HOST);
    Serial.printf("[web] dashboard ready at http://%s/ (or http://%s.local/)\n",
                  WiFi.localIP().toString().c_str(), SD_MDNS_HOST);
}

}  // namespace

void begin() {
    pinMode(SD_PIN_BOOT_BUTTON, INPUT_PULLUP);

    uint64_t mac = ESP.getEfuseMac();
    char id_buf[32];
    snprintf(id_buf, sizeof(id_buf), "%s%04X", SD_AP_PREFIX, (unsigned)((mac >> 32) & 0xFFFF));
    device_id = id_buf;

    WiFi.mode(WIFI_STA);
    wm.setConfigPortalBlocking(false);
    wm.setConfigPortalTimeout(SD_PORTAL_TIMEOUT_S);
    wm.setConnectTimeout(15);
    wm.setConnectRetries(2);
    wm.setHostname(SD_MDNS_HOST);

    if (wm.autoConnect(device_id.c_str())) {
        safety::triggerWifiChime();
        startWebServer();
    } else {
        portal_active = true;
        Serial.printf("[web] setup portal open: WiFi AP '%s' -> http://192.168.4.1\n", device_id.c_str());
    }
}

void loop() {
    // Hold BOOT for 5 s to reopen the WiFi setup portal.
    if (digitalRead(SD_PIN_BOOT_BUTTON) == LOW) {
        if (boot_press_start == 0) boot_press_start = millis();
        if (millis() - boot_press_start >= SD_BOOT_HOLD_MS && !portal_active) {
            boot_press_start = 0;
            Serial.println("[web] BOOT held -> opening WiFi setup portal");
            wm.startConfigPortal(device_id.c_str());
            portal_active = true;
        }
    } else {
        boot_press_start = 0;
    }

    if (portal_active) {
        wm.process();
        if (WiFi.status() == WL_CONNECTED) {
            portal_active = false;
            safety::triggerWifiChime();
            startWebServer();
        } else if (!wm.getConfigPortalActive()) {
            portal_active = false;
            Serial.println("[web] setup portal timed out; continuing offline and retrying saved WiFi");
            WiFi.mode(WIFI_STA);
            WiFi.begin();
        }
        return;
    }

    if (WiFi.status() == WL_CONNECTED) {
        if (!server_started) startWebServer();
        server.handleClient();

        // Deliver optional webhook on alarm / cleared edges.
        safety::Snapshot snap;
        safety::getSnapshot(&snap);
        if (snap.event_seq != last_sent_seq) {
            last_sent_seq = snap.event_seq;
            const settings::Data cfg = settings::get();
            if (cfg.webhook_url[0]) {
                const char* ev = (snap.last_event == safety::WebhookEvent::Alarm) ? "alarm" : "cleared";
                postWebhook(cfg.webhook_url, ev, snap);
            }
        }
    }
}

}  // namespace web
