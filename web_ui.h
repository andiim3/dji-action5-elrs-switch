#pragma once

#ifdef ARDUINO
#include <Arduino.h>
#include <WebServer.h>
#include "config_store.h"

namespace web_ui {

// Self-contained mobile-friendly configuration UI (no external CDNs)
static const char INDEX_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>XIAO C6 FPV Cam Controller</title>
<style>
:root{--bg:#0f172a;--card:#1e293b;--bdr:#334155;--fg:#f1f5f9;--mut:#94a3b8;--acc:#38bdf8;--ok:#22c55e;--warn:#f59e0b;--bad:#ef4444}
*{box-sizing:border-box;font-family:system-ui,-apple-system,sans-serif}
body{margin:0;padding:12px;background:var(--bg);color:var(--fg);max-width:720px;margin-inline:auto}
h1{font-size:1.15rem;margin:4px 0 2px;color:var(--acc)}
.sub{font-size:.8rem;color:var(--mut);margin-bottom:12px}
.card{background:var(--card);border:1px solid var(--bdr);border-radius:10px;padding:12px;margin-bottom:12px}
.card h2{font-size:.92rem;margin:0 0 10px;color:#e2e8f0;border-bottom:1px solid var(--bdr);padding-bottom:6px}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}
@media(max-width:520px){.grid{grid-template-columns:1fr}}
.stat{background:#0b1220;border:1px solid var(--bdr);border-radius:8px;padding:8px}
.stat .k{font-size:.72rem;color:var(--mut);text-transform:uppercase}
.stat .v{font-size:.95rem;font-weight:600;margin-top:2px}
.row{display:flex;justify-content:space-between;align-items:center;gap:8px;margin:7px 0}
label{font-size:.84rem;color:#cbd5e1}
input[type=text],input[type=password],input[type=number],select{background:#0b1220;color:var(--fg);border:1px solid var(--bdr);border-radius:6px;padding:6px 8px;font-size:.84rem;width:54%}
input[type=checkbox]{width:18px;height:18px;accent-color:var(--acc)}
.btns{display:flex;flex-wrap:wrap;gap:8px;margin-top:8px}
button{border:none;border-radius:7px;padding:8px 12px;font-size:.84rem;font-weight:600;cursor:pointer;background:var(--acc);color:#0f172a}
button.sec{background:#334155;color:var(--fg)}
button.ok{background:var(--ok);color:#052e16}
button.bad{background:var(--bad);color:#fff}
button.sm{padding:4px 8px;font-size:.76rem}
.cam{display:flex;justify-content:space-between;align-items:center;background:#0b1220;border:1px solid var(--bdr);border-radius:7px;padding:7px 9px;margin:6px 0}
.cam small{color:var(--mut);display:block;font-size:.74rem}
.toast{position:fixed;bottom:14px;right:14px;background:var(--ok);color:#052e16;padding:8px 14px;border-radius:8px;font-weight:600;font-size:.85rem;display:none}
</style>
</head>
<body>
<h1>DJI / GoPro FPV Controller — XIAO ESP32-C6</h1>
<div class="sub">BLE Record Switch • u-blox GPS Overlay • BF 2025.12+ OSD • SpeedyBee BLE Bridge</div>

<div class="card">
  <h2>Live Status</h2>
  <div class="grid">
    <div class="stat"><div class="k">Camera Link</div><div class="v" id="st_cam">-</div></div>
    <div class="stat"><div class="k">Recording / Battery</div><div class="v" id="st_rec">-</div></div>
    <div class="stat"><div class="k">GPS (u-blox)</div><div class="v" id="st_gps">-</div></div>
    <div class="stat"><div class="k">PINIO / BLE Bridge</div><div class="v" id="st_br">-</div></div>
  </div>
  <div class="btns">
    <button class="ok" onclick="act('rec_start')">Start Rec</button>
    <button class="bad" onclick="act('rec_stop')">Stop Rec</button>
    <button class="sec" onclick="act('rescan')">Rescan Camera</button>
    <button class="sec" onclick="act('wifi_off')">Stop Wi-Fi AP</button>
    <button class="sec" onclick="act('reboot')">Reboot XIAO</button>
  </div>
</div>

<div class="card">
  <h2>Saved Cameras (Priority Order)</h2>
  <div id="cam_list" class="sub">Loading...</div>
  <div class="btns"><button class="bad sm" onclick="act('clear_cams')">Clear All Saved Cameras</button></div>
</div>

<form id="cfg_form" onsubmit="saveCfg(event)">
<div class="card">
  <h2>Trigger &amp; Camera</h2>
  <div class="row"><label>PINIO Active High (ARM=3.3V)</label><input type="checkbox" id="pinioActiveHigh"></div>
  <div class="row"><label>Sync Recording on Connect</label><input type="checkbox" id="syncOnConnect"></div>
  <div class="row"><label>Disarm Stop Delay (ms)</label><input type="number" id="disarmDelayMs" min="0" max="30000" step="100"></div>
  <div class="row"><label>Camera Protocol</label>
    <select id="cameraMode"><option value="0">Auto (DJI + GoPro)</option><option value="1">DJI Only</option><option value="2">GoPro Only</option></select>
  </div>
  <div class="row"><label>DJI Wake-on-BLE (WKP) on Arm</label><input type="checkbox" id="djiWakeOnArm"></div>
  <div class="row"><label>GoPro Wake Guard</label><input type="checkbox" id="goproWakeGuard"></div>
  <div class="row"><label>First-Pair Min RSSI (dBm)</label><input type="number" id="firstPairMinRssi" min="-100" max="-30"></div>
</div>

<div class="card">
  <h2>u-blox GPS Push (DJI Overlay)</h2>
  <div class="row"><label>Enable GPS Push</label><input type="checkbox" id="enableGpsPush"></div>
  <div class="row"><label>Accept NMEA Fallback</label><input type="checkbox" id="gpsAcceptNmea"></div>
  <div class="row"><label>Push Interval (ms, 200=5Hz)</label><input type="number" id="gpsPushIntervalMs" min="100" max="5000" step="50"></div>
  <div class="row"><label>Minimum Satellites</label><input type="number" id="gpsMinSats" min="3" max="15"></div>
</div>

<div class="card">
  <h2>Betaflight 2025.12+ OSD (MSP2_SET_TEXT)</h2>
  <div class="row"><label>Enable Goggle OSD Status</label><input type="checkbox" id="enableOsd"></div>
  <div class="row"><label>Custom Msg 1 (tokens: {cam},{rec},{dur},{bat},{gps},{sats},{link},{arm})</label><input type="text" id="osd0" maxlength="23"></div>
  <div class="row"><label>Custom Msg 2</label><input type="text" id="osd1" maxlength="23"></div>
  <div class="row"><label>Custom Msg 3</label><input type="text" id="osd2" maxlength="23"></div>
  <div class="row"><label>Custom Msg 4</label><input type="text" id="osd3" maxlength="23"></div>
</div>

<div class="card">
  <h2>BLE Config Bridge &amp; Wi-Fi / Radio</h2>
  <div class="row"><label>Enable BLE Config Bridge</label><input type="checkbox" id="enableMspBridge"></div>
  <div class="row"><label>Bridge BLE Profile</label>
    <select id="bridgeProfile"><option value="0">0: SpeedyBee Type 2 (0xABF0)</option><option value="1">1: SpeedyBee Type 1</option><option value="2">2: Nordic UART (NUS)</option><option value="3">3: CC2541 (0xFFE0)</option></select>
  </div>
  <div class="row"><label>Bridge Advertised Name</label><input type="text" id="bridgeName" maxlength="23"></div>
  <div class="row"><label>Silence Bridge While Armed</label><input type="checkbox" id="silenceBridgeOnArm"></div>
  <div class="row"><label>Wi-Fi Auto-Start if No Cam (30s)</label><input type="checkbox" id="wifiAutoStart"></div>
  <div class="row"><label>Wi-Fi Auto-Off When Armed</label><input type="checkbox" id="wifiOffOnArm"></div>
  <div class="row"><label>Wi-Fi AP SSID</label><input type="text" id="wifiSsid" maxlength="23"></div>
  <div class="row"><label>Wi-Fi AP Password (min 8 chars)</label><input type="password" id="wifiPass" maxlength="23"></div>
  <div class="row"><label>BLE TX Power (dBm)</label>
    <select id="bleTxDbm"><option value="-15">-15 dBm (quietest)</option><option value="-12">-12 dBm</option><option value="-9">-9 dBm (default)</option><option value="-6">-6 dBm</option><option value="-3">-3 dBm</option><option value="0">0 dBm (max range)</option></select>
  </div>
  <div class="row"><label>Use External U.FL Antenna</label><input type="checkbox" id="useExtAntenna"></div>
  <div class="btns"><button type="submit">Save Settings to NVS</button></div>
</div>
</form>

<div id="toast" class="toast">Saved!</div>
<script>
const $=id=>document.getElementById(id);
function toast(m){const t=$('toast');t.textContent=m;t.style.display='block';setTimeout(()=>t.style.display='none',2200);}
async function refresh(){
  try{
    const r=await fetch('/api/status');const s=await r.json();
    $('st_cam').textContent=s.camConnected?(s.camType+' ('+s.linkState+')'):s.linkState;
    $('st_rec').textContent=(s.recording?'REC':'IDLE')+' | '+(s.hasBat?(s.bat+'%'):'--');
    $('st_gps').textContent=(s.gpsValid?'FIX ':'NO FIX ')+s.gpsSats+' sats ('+s.gpsPushed+' pushed)';
    $('st_br').textContent=(s.armed?'ARMED':'DISARM')+' | '+(s.brConn?'Phone ON':(s.brAdv?'Adv':'Idle'));
    let h='';
    if(!s.cameras.length)h='No cameras paired yet. Power camera nearby to auto-pair.';
    s.cameras.forEach((c,i)=>{
      h+=`<div class="cam"><div><b>#${i+1} ${c.name}</b> (${c.kind})<small>${c.mac}</small></div><div>`;
      if(i>0)h+=`<button type="button" class="sec sm" onclick="camAct('promote',${i})">Up</button> `;
      h+=`<button type="button" class="bad sm" onclick="camAct('del',${i})">Del</button></div></div>`;
    });
    $('cam_list').innerHTML=h;
  }catch(e){}
}
async function loadCfg(){
  const r=await fetch('/api/config');const c=await r.json();
  ['pinioActiveHigh','syncOnConnect','djiWakeOnArm','goproWakeGuard','enableGpsPush','gpsAcceptNmea',
   'enableOsd','enableMspBridge','silenceBridgeOnArm','wifiAutoStart','wifiOffOnArm','useExtAntenna']
   .forEach(k=>$(k).checked=!!c[k]);
  ['disarmDelayMs','cameraMode','firstPairMinRssi','gpsPushIntervalMs','gpsMinSats',
   'bridgeProfile','bridgeName','wifiSsid','wifiPass','bleTxDbm'].forEach(k=>$(k).value=c[k]);
  for(let i=0;i<4;i++)$('osd'+i).value=c.osdSlot[i];
}
async function saveCfg(e){
  e.preventDefault();
  const c={
    pinioActiveHigh:$('pinioActiveHigh').checked,syncOnConnect:$('syncOnConnect').checked,
    disarmDelayMs:+$('disarmDelayMs').value,cameraMode:+$('cameraMode').value,
    djiWakeOnArm:$('djiWakeOnArm').checked,goproWakeGuard:$('goproWakeGuard').checked,
    firstPairMinRssi:+$('firstPairMinRssi').value,enableGpsPush:$('enableGpsPush').checked,
    gpsAcceptNmea:$('gpsAcceptNmea').checked,gpsPushIntervalMs:+$('gpsPushIntervalMs').value,
    gpsMinSats:+$('gpsMinSats').value,enableOsd:$('enableOsd').checked,
    osdSlot:[$('osd0').value,$('osd1').value,$('osd2').value,$('osd3').value],
    enableMspBridge:$('enableMspBridge').checked,bridgeProfile:+$('bridgeProfile').value,
    bridgeName:$('bridgeName').value,silenceBridgeOnArm:$('silenceBridgeOnArm').checked,
    wifiAutoStart:$('wifiAutoStart').checked,wifiOffOnArm:$('wifiOffOnArm').checked,
    wifiSsid:$('wifiSsid').value,wifiPass:$('wifiPass').value,
    bleTxDbm:+$('bleTxDbm').value,useExtAntenna:$('useExtAntenna').checked
  };
  await fetch('/api/config',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(c)});
  toast('Saved to NVS! Reboot for antenna/name changes.');
}
async function act(a){await fetch('/api/action?do='+encodeURIComponent(a),{method:'POST'});toast('Done: '+a);refresh();}
async function camAct(a,i){await fetch('/api/cameras?op='+a+'&idx='+i,{method:'POST'});refresh();}
loadCfg();refresh();setInterval(refresh,1500);
</script>
</body>
</html>
)rawliteral";

// Minimal JSON field extractors (avoids needing ArduinoJson)
inline bool jsonGetBool(const String& body, const char* key, bool cur) {
  String pat = String("\"") + key + "\":";
  int p = body.indexOf(pat);
  if (p < 0) return cur;
  p += pat.length();
  while (p < static_cast<int>(body.length()) && body[p] == ' ') ++p;
  if (body.startsWith("true", p)) return true;
  if (body.startsWith("false", p)) return false;
  return cur;
}

inline long jsonGetLong(const String& body, const char* key, long cur) {
  String pat = String("\"") + key + "\":";
  int p = body.indexOf(pat);
  if (p < 0) return cur;
  p += pat.length();
  return body.substring(p).toInt();
}

inline void jsonGetStr(const String& body, const char* key, char* dst, size_t dstCap) {
  String pat = String("\"") + key + "\":\"";
  int p = body.indexOf(pat);
  if (p < 0) return;
  p += pat.length();
  int e = body.indexOf('"', p);
  if (e < 0) return;
  String v = body.substring(p, e);
  snprintf(dst, dstCap, "%s", v.c_str());
}

inline void jsonGetStrArray4(const String& body, const char* key, char dst[4][24]) {
  String pat = String("\"") + key + "\":[";
  int p = body.indexOf(pat);
  if (p < 0) return;
  p += pat.length();
  for (int i = 0; i < 4; ++i) {
    int q1 = body.indexOf('"', p);
    if (q1 < 0) break;
    int q2 = body.indexOf('"', q1 + 1);
    if (q2 < 0) break;
    String v = body.substring(q1 + 1, q2);
    snprintf(dst[i], 24, "%s", v.c_str());
    p = q2 + 1;
  }
}

inline String jsonEscape(const char* s) {
  String out;
  for (size_t i = 0; s && s[i]; ++i) {
    if (s[i] == '"' || s[i] == '\\') out += '\\';
    out += s[i];
  }
  return out;
}

} // namespace web_ui
#endif
