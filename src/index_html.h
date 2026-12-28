#pragma once
#include <Arduino.h>

// Super-rare delimiter so no accidental closure from HTML/JS:
static const char INDEX_HTML[] PROGMEM = R"IDX7f1f(
<!doctype html><html><head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Sensor-Prototype Config</title>
<style>
 body{
  font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;
  margin:0;
  background:#0b1220;
  color:#e2e8f0
 }
 .wrap{
  max-width:980px;
  margin:0 auto;
  padding:24px 16px 32px
 }
 h1{
  font-size:22px;
  margin:0 0 16px
 }
 h3{
  margin:0 0 8px;
  font-size:16px
 }
 .card{
  background:#111827;
  border:1px solid #1f2937;
  border-radius:14px;
  padding:18px;
  margin:14px 0
 }
 label{
  display:block;
  font-size:13px;
  margin:8px 0 4px
 }
 input,select{
  width:100%;
  padding:9px 10px;
  border-radius:10px;
  border:1px solid #334155;
  background:#0b1220;
  color:#e2e8f0;
  box-sizing:border-box;
  font-size:13px;
  line-height:1.3
 }
 input[disabled],select[disabled]{
  opacity:0.8
 }
 .row{
  display:grid;
  gap:10px;
  grid-template-columns:repeat(auto-fit,minmax(190px,1fr));
  align-items:flex-start
 }
 .row2{
  display:flex;
  flex-wrap:wrap;
  gap:10px;
  align-items:center
 }
 .row2 > input{
  flex:1 1 220px;
  min-width:0
 }
 .row2 > .btn,
 .row2 > label.btn{
  flex:0 0 auto;
  white-space:nowrap
 }
 .btn{
  background:#2563eb;
  border:none;
  color:#fff;
  padding:9px 14px;
  border-radius:10px;
  cursor:pointer;
  font-size:13px;
  line-height:1.2
 }
 .btn:active{
  transform:translateY(1px)
 }
 .btn-secondary{
  background:#374151
 }
 .btn-success{
  background:#10b981
 }
 .btn-danger{
  background:#ef4444
 }
 .muted{
  opacity:.8;
  font-size:12px
 }
 code{
  background:#0b1220;
  border:1px solid #334155;
  border-radius:8px;
  padding:2px 6px;
  font-size:12px
 }
 .ok{color:#34d399}
 .bad{color:#f87171}
 table{
  width:100%;
  border-collapse:collapse;
  margin-top:10px;
  font-size:13px
 }
 th,td{
  padding:7px 8px;
  border-bottom:1px solid #1f2937;
  text-align:left;
  vertical-align:middle
 }
 a{
  color:#93c5fd;
  text-decoration:none
 }
 a:hover{
  text-decoration:underline
 }
 .pill{
  display:inline-block;
  background:#0b1220;
  border:1px solid #334155;
  border-radius:999px;
  padding:2px 8px;
  font-size:11px
 }
 .modal{
  position:fixed;
  inset:0;
  background:rgba(0,0,0,.5);
  display:flex;
  align-items:center;
  justify-content:center;
  z-index:9999
 }
 .modal.hidden{
  display:none
 }
 .modal-card{
  background:#111827;
  border:1px solid #1f2937;
  border-radius:14px;
  padding:18px;
  max-width:460px;
  width:90%
 }
 .modal-card .btn{
  margin-right:8px
 }

 /* Channel checkbox layout */
 .channel-grid{
  display:grid;
  grid-template-columns:repeat(auto-fit,minmax(80px,1fr));
  gap:8px;
  margin-top:4px
 }
 .channel-checkbox{
  display:flex;
  align-items:center;
  gap:6px;
  font-size:13px
 }
 .channel-checkbox input{
  width:auto;
  margin:0
 }

 /* Measurement row: avoid cramped fifth column */
 .meas-row{
  display:grid;
  gap:10px;
  grid-template-columns:repeat(auto-fit,minmax(180px,1fr));
  align-items:flex-start
 }

 /* Make log viewer text readable but non-overflowing */
 #tailOut{
  margin-top:10px;
  background:#0b1220;
  border:1px solid #334155;
  border-radius:10px;
  padding:12px;
  max-height:360px;
  overflow:auto;
  white-space:pre-wrap;
  font-size:12px
 }

 @media (max-width:600px){
  .wrap{
    padding:18px 10px 24px
  }
  .row2 > .btn,
  .row2 > label.btn{
    padding:8px 10px
  }
 }
</style>
</head><body><div class="wrap">
  <h1>Sensor Config</h1>

  <!-- CONFIG -->
  <div class="card">
    <form id="cfgForm" method="POST" action="/save" enctype="application/x-www-form-urlencoded">
      <p class="muted">Serial %SERIAL% · %BOARD% · ADS1015</p>
      <label>Device name</label>
      <input name="devName" value="%DEVNAME%">

      <label>Server URL (fixed production server)</label>
      <input name="serverUrl" value="%SERVERURL%" readonly aria-readonly="true">
      <p class="muted">Configured automatically by the firmware. No change is needed.</p>

      <label>Device ID</label>
      <input name="deviceId" value="%DEVICEID%" placeholder="tank-node-01">

      <label>API key (X-API-KEY)</label>
      <input name="apiKey" value="%APIKEY%" placeholder="api_xxx">

      <label>Command secret (HMAC key)</label>
      <input name="cmdSecret" value="%CMDSECRET%" placeholder="hex or random secret">

      <div class="row2" style="margin-top:8px">
        <label><input type="checkbox" id="remoteEnabled" name="remoteEnabled" %REMOTECHK%> Enable remote commands</label>
        <label><input type="checkbox" id="cloud" name="cloud" %CLOUDCHK%> Enable cloud telemetry push</label>
        <label><input type="checkbox" id="uploadOnStop" name="uploadOnStop" %UPLOADSTOPCHK%> Auto-upload on Stop (legacy)</label>
        <label><input type="checkbox" id="commissioning" name="commissioning" %COMMISSIONCHK%> Keep AP commissioning mode</label>
      </div>

      <label><input type="checkbox" name="continuous" %LIVECHK%> Continuous recording (AM1 v3)</label>
      <p class="muted">Start with the measurement controls. Recording resumes after a restart until you press Stop. With cloud enabled, completed two-minute parts upload in the background. Local-only recordings stay on SD.</p>
      <label>Keep acknowledged files on SD (days, 0 keeps all)</label>
      <input type="number" min="0" max="3650" step="1" name="retentionDays" value="%RETAINDAYS%">
      <label style="margin-top:10px">Cloud push period (s)</label>
      <input id="period" name="period" type="number" min="2" step="1" value="%PERIOD%">

      <label>TLS SHA1 fingerprint (optional legacy pin)</label>
      <input id="tlsfp" name="tlsfp" value="%SHAFINGERPRINT%">

      <label>Ethernet mode</label>
      <select name="mode" id="modeSel">
        <option value="dhcp" %DHCPSEL%>DHCP</option>
        <option value="static" %STATICSEL%>Static</option>
      </select>

      <div id="ipBox" style="display:%IPBOXDISP%">
        <div class="row">
          <div><label>IP</label><input name="ip"   value="%IP%"></div>
          <div><label>Mask</label><input name="mask" value="%MASK%"></div>
          <div><label>Gateway</label><input name="gw"  value="%GW%"></div>
          <div><label>DNS</label><input name="dns" value="%DNS%"></div>
        </div>
      </div>

      <div style="margin-top:14px">
        <button class="btn" type="submit">Save</button>
        <a class="btn" style="background:#10b981" href="#" id="rebootBtn">Reboot</a>
      </div>
      <p class="muted">AP: connect to <code>%APSSID%</code> (pass <code>%APPASS%</code>) -> <code>http://192.168.4.1</code></p>
    </form>
  </div>

  <!-- STATUS -->
  <div class="card">
    <h3 style="margin-top:0;font-size:16px">Status</h3>
    <div id="s"></div>
  </div>

  <!-- SENSOR (ADS1015, 4-20 mA dual) -->
  <div class="card" id="adsCard">
    <h3 style="margin-top:0;font-size:16px">Sensor (ADS1015, 4-20 mA)</h3>

    <div style="margin-top:8px">
      <h4 style="margin:0 0 6px;font-size:14px;font-weight:600">Electrical</h4>
      <div class="row">
        <div>
          <label>Rate (SPS)</label>
          <select id="adsRate" data-initial-rate="%ADSRATE%">
            <option>128</option>
            <option>250</option>
            <option>490</option>
            <option>920</option>
            <option>1600</option>
            <option>2400</option>
            <option>3300</option>
          </select>
        </div>
      </div>
      <div class="row" style="align-items:center">
      <div style="grid-column:1 / -1">
        <label style="margin-bottom:4px">Active channels</label>
        <div class="channel-grid">
          <label class="channel-checkbox">
            <input type="checkbox" id="adsActive0" checked> <span>A0</span>
          </label>
          <label class="channel-checkbox">
            <input type="checkbox" id="adsActive1" checked> <span>A1</span>
          </label>
          <label class="channel-checkbox">
            <input type="checkbox" id="adsActive2" checked> <span>A2</span>
          </label>
          <label class="channel-checkbox">
            <input type="checkbox" id="adsActive3" checked> <span>A3</span>
          </label>
        </div>
      </div>
    </div>
      <p class="muted" style="margin:8px 0 0">Shunt resistance and Gain: 160 Ohm and 4 V (fixed in firmware)</p>
      <div style="margin-top:10px">
        <button id="btnAdsSaveElec" class="btn" type="button">Save electrical</button>
      </div>
    </div>

    <div style="margin-top:18px">
      <h4 style="margin:0 0 6px;font-size:14px;font-weight:600">Units</h4>
      <div class="row">
        <div>
          <label>Channel0 Type</label>
          <select id="adsType0" data-initial-type="%ADSTYPE0%"><option value="40">40 mm</option><option value="80">80 mm</option></select>
        </div>
        <div>
          <label>Channel1 Type</label>
          <select id="adsType1" data-initial-type="%ADSTYPE1%"><option value="40">40 mm</option><option value="80">80 mm</option></select>
        </div>
        <div>
          <label>Channel2 Type</label>
          <select id="adsType2" data-initial-type="%ADSTYPE2%"><option value="40">40 mm</option><option value="80">80 mm</option></select>
        </div>
        <div>
          <label>Channel3 Type</label>
           <select id="adsType3" data-initial-type="%ADSTYPE3%"><option value="40">40 mm</option><option value="80">80 mm</option></select>
        </div>
      </div>
      <div style="margin-top:10px">
        <button id="btnAdsSaveUnits" class="btn" type="button">Save units</button>
      </div>
    </div>

    <div id="adsRead" class="muted" style="margin-top:12px"></div>
  </div>

    <!-- MEASUREMENT CONTROL -->
  <div class="card" id="measCard">
    <h3 style="margin-top:0;font-size:16px">Measurement</h3>

    <div class="row" style="margin-top:8px">
      <div>
        <label>Folder (on SD)</label>
        <input id="measDir" value="/meas" placeholder="/meas">
      </div>
    </div>

    <div class="meas-row" style="margin-top:8px">
      <div>
        <label>Effective period (A0)</label>
        <input id="measDt0" disabled value="--">
      </div>
      <div>
        <label>Effective period (A1)</label>
        <input id="measDt1" disabled value="--">
      </div>
      <div>
        <label>Effective period (A2)</label>
        <input id="measDt2" disabled value="--">
      </div>
      <div>
        <label>Effective period (A3)</label>
        <input id="measDt3" disabled value="--">
      </div>
      <div>
        <label>Derived from ADS rate (SPS)</label>
        <input id="measSpsNote" disabled value="--">
      </div>
    </div>

    <div style="margin-top:10px">
      <button class="btn" id="measStartBtn" style="background:#10b981">Start</button>
      <button class="btn" id="measStopBtn"  style="background:#ef4444">Stop</button>
      <span id="measMsg" class="muted" style="margin-left:10px"></span>
    </div>

    <div id="measState" class="muted" style="margin-top:8px"></div>
  </div>

  <!-- SD BROWSER -->
  <div class="card">
    <h3 style="margin-top:0;font-size:16px">SD Browser</h3>
    <div class="row2">
      <input id="p" value="/" />
      <button class="btn" onclick="go()">Go</button>
      <button class="btn" onclick="up()">Up</button>
      <button class="btn" onclick="downloadCurrentFolder()">Download folder (.tar)</button>
      <button class="btn" onclick="mk()">Mkdir</button>
      <label class="btn" style="display:inline-block">
        Upload<input id="upl" type="file" style="display:none" onchange="upload()">
      </label>
    </div>
    <div id="msg" class="muted" style="margin-top:8px"></div>
    <table id="t"><thead><tr><th>Name</th><th>Size</th><th>Type</th><th></th></tr></thead><tbody></tbody></table>
    <p class="muted" style="margin-top:8px">Tip: Use <code>Download folder (.tar)</code> for complete raw session bundles, or click individual <code>.am1</code> files for single-file downloads.</p>
  </div>

  <!-- OTA -->
  <div class="card">
    <h3 style="margin-top:0;font-size:16px">Firmware Update (OTA)</h3>
    <div class="row">
      <div>
        <label>Expected MD5 (optional but recommended)</label>
        <input id="otaMd5" placeholder="e.g. b1946ac92492d2347c6235b4d2611184">
      </div>
      <div>
        <label>Firmware .bin</label>
        <input id="otaFile" type="file" accept=".bin">
      </div>
    </div>
    <div style="margin-top:10px">
      <button class="btn" onclick="doOTA()">Upload & Flash</button>
      <span id="otaMsg" class="muted" style="margin-left:10px"></span>
    </div>
  </div>

  <!-- LOGS -->
  <div class="card">
    <h3 style="margin-top:0;font-size:16px">Logs</h3>
    <div>
      <button class="btn" onclick="loadLogs()">Refresh</button>
      <button class="btn" onclick="clearLogs()">Clear all</button>
    </div>
    <table id="logs"><thead><tr><th>File</th><th>Size</th><th></th></tr></thead><tbody></tbody></table>
  </div>

  <!-- LOG VIEWER (tail) -->
  <div class="card">
    <h3 style="margin-top:0;font-size:16px">Log Viewer (tail)</h3>
    <div class="row" style="align-items:end">
      <div>
        <label>File</label>
        <select id="tailFile"></select>
      </div>
      <div>
        <label>Lines</label>
        <select id="tailLines">
          <option>100</option>
          <option selected>200</option>
          <option>500</option>
          <option>1000</option>
        </select>
      </div>
      <div>
        <label>&nbsp;</label>
        <button class="btn" id="tailPauseBtn" onclick="toggleTail()">Pause</button>
      </div>
    </div>
    <pre id="tailOut" style="margin-top:10px; background:#0b1220; border:1px solid #334155; border-radius:10px; padding:12px; max-height:360px; overflow:auto; white-space:pre-wrap;"></pre>
  </div>
</div>

<script>
const el=(id)=>document.getElementById(id);
const AUTH_TOKEN = "%AUTHTOKEN%";
function authFetch(url, opts={}){
  const merged = Object.assign({}, opts);
  const hdrs = new Headers(merged.headers || {});
  if (AUTH_TOKEN) hdrs.set('Authorization', 'Bearer ' + AUTH_TOKEN);
  merged.headers = hdrs;
  return fetch(url, merged);
}
function fmt(n){ if(n==null) return ''; if(n<1024) return n+' B'; if(n<1024*1024) return (n/1024).toFixed(1)+' KB'; return (n/1024/1024).toFixed(1)+' MB'; }
function showMsg(m,c){ const e=el('msg'); e.textContent=m; e.style.color=c||'#e2e8f0'; }

let _adsInitOnce = false;
let _adsActiveChannels = 4;
let _adsActiveMask = 0x0F;

function activeCheckboxes(){ return [0,1,2,3].map(i=>document.getElementById('adsActive'+i)).filter(Boolean); }
function markActiveTouched(){ activeCheckboxes().forEach(cb=>{ if (!cb.dataset.bound){ cb.addEventListener('change', ()=>{ cb.dataset.userTouched='1'; onActiveChanged(); }); cb.dataset.bound='1'; } }); }
function onActiveChanged(){
  const cbs = activeCheckboxes();
  let mask = 0;
  cbs.forEach((cb,idx)=>{ if (cb.checked) mask |= (1<<idx); });
  _adsActiveMask = mask;
  const cnt = Math.max(1, cbs.filter(cb=>cb.checked).length || 0);
  _adsActiveChannels = cnt;
  measRefreshDerivedFromSelectors();
}
function applyActiveFromConfig(arr){
  if (!Array.isArray(arr)) return;
  let mask = 0;
  arr.forEach((v,idx)=>{
    const cb = document.getElementById('adsActive'+idx);
    if (!cb) return;
    const on = !!v;
    if (cb.dataset.userTouched !== '1') cb.checked = on;
    cb.dataset.loaded = on ? '1' : '0';
    if (on) mask |= (1<<idx);
  });
  _adsActiveMask = mask;
  const cnt = arr.filter(v=>!!v).length;
  _adsActiveChannels = Math.max(1, cnt || _adsActiveChannels || 1);
  measRefreshDerivedFromSelectors();
}
function appendActiveParams(p){
  const cbs = activeCheckboxes();
  if (!cbs.length) return;
  const vals = cbs.map(cb=>cb.checked ? '1' : '0');
  p.set('active', vals.join(','));
  vals.forEach((v,idx)=>p.set('active'+idx, v));
}


function hydrateRateFromDataset(){
  const sel = document.getElementById('adsRate');
  if (!sel) return;
  const init = sel.dataset && sel.dataset.initialRate;
  if (!init) return;
  setSelectValue(sel, init);
  sel.dataset.loaded = init;
  sel.dataset.loadedValue = init;
}

function hydrateUnitsFromDataset(){
  [0,1,2,3].forEach(ch=>{
    const sel = document.getElementById('adsType'+ch);
    if (!sel || !sel.dataset) return;
    const init = sel.dataset.initialType;
    if (!init) return;
    setSelectValue(sel, init);
    sel.dataset.loaded = init;
    sel.dataset.loadedValue = init;
  });
}

function markRateTouched(){
  const sel = document.getElementById('adsRate');
  if (sel && !sel.dataset.bound){
    sel.addEventListener('change', ()=>{ sel.dataset.userTouched = '1'; });
    sel.dataset.bound = '1';
  }
}

function setSelectValue(sel,v){ if(!sel) return; for(let i=0;i<sel.options.length;i++){ if(sel.options[i].value==v||sel.options[i].text==v){ sel.selectedIndex=i; return; } } }

function fmt3(x){ return (x==null||isNaN(x))?'--':(+x).toFixed(3); }
function fmt2(x){ return (x==null||isNaN(x))?'--':(+x).toFixed(2); }
function fmt1(x){ return (x==null||isNaN(x))?'--':(+x).toFixed(1); }

function cloudUIInit(){
  const chk = document.getElementById('cloud');
  const per = document.getElementById('period');
  const fp  = document.getElementById('tlsfp');

  // If those fields are not on the page anymore, just do nothing.
  if (!chk || !per) return;

  const update = ()=>{ const on = chk.checked; per.disabled = !on; /* keep fp editable */ };
  chk.addEventListener('change', update);
  update(); // set initial state from %CLOUDCHK%
}
window.addEventListener('load', cloudUIInit);

// Poll readings + (first call) initialize controls from device config
function adsTick(initControls=false){
  const url = '/ads?sel=all&ts=' + Date.now();

  markRateTouched();
  markActiveTouched();

  fetch(url, {cache:'no-store'})
    .then(r=>r.json())
    .then(j=>{
      const out = document.getElementById('adsRead');
      if (!j || j.ok===false){ out.textContent = 'ADS not ready'; return; }

      // One-time initialization of controls from device
      if (initControls && !_adsInitOnce){
        let applied = false;

        if (j.units && Array.isArray(j.units.fsmm)){
          const fs = j.units.fsmm;
          for (let ch=0; ch<fs.length && ch<4; ch++){
            const sel = document.getElementById('adsType'+ch);
            if (!sel) continue;
            const raw = parseFloat(fs[ch]);
            const val = (!isNaN(raw) && Math.abs(raw-80)<1e-3)?'80':'40';
            setSelectValue(sel, val);
            sel.dataset.loadedValue = val;
            if (sel.dataset.userTouched !== '1') sel.dataset.userTouched = '0';
          }
          applied = true;
        }
        if (j.cfg){
          const G=j.cfg.gain||[], R=j.cfg.rate||[];
          const gainSel = document.getElementById('adsGain');
          const rateSel = document.getElementById('adsRate');
          if (G.length && gainSel){
            setSelectValue(gainSel, G[0]||'4.096');
            applied = true;
          }
          if (R.length && rateSel && !isNaN(R[0])){
            const rateVal = String(R[0]);
            setSelectValue(rateSel, rateVal);
            rateSel.dataset.loaded = rateVal;
            applied = true;
          }
          if (!applied && rateSel && j.rate!=null){
            const rateVal = String(j.rate);
            setSelectValue(rateSel, rateVal);
            rateSel.dataset.loaded = rateVal;
            applied = true;
          }
        } else {
          const rateSel = document.getElementById('adsRate');
          if (rateSel && j.rate!=null){
            const rateVal = String(j.rate);
            if (rateSel.dataset.userTouched !== '1'){
              setSelectValue(rateSel, rateVal);
            }
            rateSel.dataset.loaded = rateVal;
            applied = true;
          }
        }

        if (j && j.cfg && Array.isArray(j.cfg.active)){
          applyActiveFromConfig(j.cfg.active);
          applied = true;
        }

        _adsInitOnce = applied;
      } else {
        const rateSel = document.getElementById('adsRate');
        const R = j && j.cfg && j.cfg.rate;
        if (rateSel && Array.isArray(R) && R.length){
          const rateVal = String(R[0]);
          if (rateSel.dataset.userTouched !== '1'){
            setSelectValue(rateSel, rateVal);
          }
          rateSel.dataset.loaded = rateVal;
          rateSel.dataset.loadedValue = rateVal;
          }
        if (j && j.cfg && Array.isArray(j.cfg.active)){
          applyActiveFromConfig(j.cfg.active);
        }
      }

      // Refresh units from device when provided (unless user touched)
      if (j.units && Array.isArray(j.units.fsmm)){
        const fs = j.units.fsmm;
        for (let ch=0; ch<fs.length && ch<4; ch++){
          const sel = document.getElementById('adsType'+ch);
          if (!sel) continue;
          const val = (fs[ch] && Math.abs(fs[ch]-80)<1e-3)?'80':'40';
          sel.dataset.loadedValue = val;
          if (sel.dataset.userTouched !== '1') setSelectValue(sel, val);
        }
      }

      const readings = Array.isArray(j.readings)
        ? j.readings
        : (j.readings && typeof j.readings === 'object') ? [j.readings] : [];
      const cfgActiveCount = (j && j.cfg && Array.isArray(j.cfg.active))
        ? j.cfg.active.filter(v=>!!v).length
        : 0;
      if (cfgActiveCount > 0){
        _adsActiveChannels = cfgActiveCount;
      } else {
        _adsActiveChannels = Math.max(1, readings.length || (j.mode==='all'||j.mode==='multi' ? 4 : 1));
      }
      measRefreshDerivedFromSelectors();

      // Render readings
      const f3=(x)=> (x==null||isNaN(x))?'--':(+x).toFixed(3);
      const f2=(x)=> (x==null||isNaN(x))?'--':(+x).toFixed(2);
      const f1=(x)=> (x==null||isNaN(x))?'--':(+x).toFixed(1);

      if (readings.length){
        out.innerHTML = readings.map(r=>{
          const ch = (r.ch==null)?0:r.ch;
          return `A${ch}: <code>${f3(r.ma)} mA</code> (${f1(r.pct)}%) - <code>${f2(r.mm)} mm</code> `
            + `<span class="muted">${f3(r.mv)} mV, raw ${r.raw}</span>`;
        }).join('<br>');
      } else {
        const ch = (j.ch==null)?0:j.ch;
        out.innerHTML =
          `A${ch}: <code>${f3(j.ma)} mA</code> (${f1(j.pct)}%) - <code>${f2(j.mm)} mm</code> `
          + `<span class="muted">${f3(j.mv)} mV, raw ${j.raw}</span>`;
      }
    })
    .catch(e=>{ /* ignore transient fetch errors */ });
}
// MEAS HELPERS
// --- Helpers
function _fmtms(x){ return (isNaN(x) ? '--' : x.toFixed(2)+' ms'); }

async function measStatus(){
  try{
    const r = await fetch('/measure/status?ts='+Date.now(), {cache:'no-store'});
    const j = await r.json();
    const st  = document.getElementById('measState');
    const msg = document.getElementById('measMsg');

    if (!j || typeof j.active === 'undefined'){
      if (st) st.textContent = 'Status: n/a';
      return;
    }

    // Store running state globally, so preview logic can see it.
    window._measIsRunning = !!j.active;

    // If a measurement becomes active while the full portal is open, leave the
    // heavy page and fall back to the lightweight measurement control screen.
    if (j.active && !window._measLockRedirecting){
      window._measLockRedirecting = true;
      window.location.replace('/');
      return;
    }

    const runBadge = j.active ? 'RUNNING' : 'IDLE';
    const file = j.file ? `<code>${j.file}</code>` : '(none)';

    const spsArr = Array.isArray(j.sps)    ? j.sps    : [];
    const dtArr  = Array.isArray(j.dt_ms)  ? j.dt_ms  : [];
    const totalSps = spsArr.reduce((acc,v)=>acc + (+v || 0), 0);

    // --- channel count from firmware ---
    let activeChCount = 0;

    if (typeof j.active_channels === 'number' && j.active_channels > 0){
      activeChCount = j.active_channels;
    } else if (typeof j.active_mask === 'number'){
      let m = j.active_mask & 0x0F;
      for (let i=0;i<4;i++) if (m & (1<<i)) activeChCount++;
    }
    if (activeChCount === 0){
      activeChCount = spsArr.filter(v => (+v || 0) > 0).length;
    }
    if (activeChCount <= 0) activeChCount = 1;
    if (activeChCount > 4)  activeChCount = 4;

    const perChSps = (totalSps > 0 && activeChCount > 0)
      ? (totalSps / activeChCount)
      : 0;
    const perChFmt = perChSps > 0 ? perChSps.toFixed(1) : '--';

    const hz = (typeof j.frame_hz === 'number') ? j.frame_hz : NaN;
    const hzPart = isNaN(hz) ? '' : ` | frame Hz: ${hz.toFixed(1)}`;

    const frames = (typeof j.frames === 'number') ? j.frames : null;
    const bytes  = (typeof j.bytes  === 'number') ? j.bytes  : null;
    const framesPart = (frames != null) ? ` | frames: ${frames}` : '';
    const bytesPart  = (bytes  != null) ? ` | bytes: ${bytes}`   : '';

    const spsPart = (totalSps > 0)
      ? ` | SPS: ${totalSps.toFixed(1)} total (~${perChFmt} per ch over ${activeChCount} ch)`
      : '';

    if (st){
      st.innerHTML = `${runBadge} | file: ${file}${spsPart}${hzPart}${framesPart}${bytesPart}`;
    }

    // ❗ IMPORTANT: only touch dt & note WHEN ACTIVE.
    if (j.active){
      [0,1,2,3].forEach(idx=>{
        const el  = document.getElementById('measDt'+idx);
        const val = dtArr[idx];
        if (!el) return;

        if (val != null && !isNaN(val)){
          el.value = _fmtms(val);
        }
      });

      const noteEl = document.getElementById('measSpsNote');
      if (noteEl){
        if (totalSps > 0){
          noteEl.value = perChSps > 0
            ? `${totalSps.toFixed(1)} SPS total (~${perChFmt} SPS per channel)`
            : `${totalSps.toFixed(1)} SPS total`;
        }
      }
    }

    if (msg && j.note) msg.textContent = j.note;
  }catch(e){
    // ignore transient errors
  }
}

async function measStart(){
  const dir  = document.getElementById('measDir').value.trim() || '/meas';
  const rate = document.getElementById('adsRate');

  const body = new URLSearchParams();
  body.set('dir', dir);                    // optional — firmware creates /meas anyway
  if (rate && rate.value) {
    const loaded = rate.dataset && (rate.dataset.loaded || rate.dataset.loadedValue);
    if (!loaded || String(loaded) !== String(rate.value)) {
      body.set('rate', rate.value);        // override only when user differs from loaded config
    }
  }

  const msg = document.getElementById('measMsg');
  msg.textContent = 'Starting...';
  try{
    const r = await authFetch('/measure/start', {method:'POST', body});
    const j = await r.json();
    if (j.ok){
      msg.textContent = 'Started. Opening measurement control...';
      window.location.replace('/');
      return;
    }
    msg.textContent = 'Failed: '+(j.err||'');
  }catch(e){
    msg.textContent = 'Start error';
  }
}

async function measStop(){
  const msg = document.getElementById('measMsg');
  msg.textContent = 'Stopping...';
  try{
    const r = await authFetch('/measure/stop', {method:'POST'});
    const j = await r.json();
    msg.textContent = j.ok ? ('Stopped'+(j.file?(' ('+j.file+')'):'') ) : ('Failed: '+(j.err||''));
    measStatus();
  }catch(e){
    msg.textContent = 'Stop error';
  }
}

function measRefreshDerivedFromSelectors(){
  // If measurement is running, live data wins – do not override.
  const isRunning = !!window._measIsRunning;
  if (isRunning) return;

  const rateEl = document.getElementById('adsRate');
  const totalSps = rateEl ? parseFloat(rateEl.value) : NaN;

  // derive channel count from UI active mask
  let chCount = 0;
  let mask = (typeof _adsActiveMask === 'number') ? _adsActiveMask : 0x0F; // default: all 4
  for (let i=0;i<4;i++) if (mask & (1<<i)) chCount++;
  if (chCount <= 0) chCount = 1;

  const perChSps = (!isNaN(totalSps) && totalSps > 0)
    ? (totalSps / chCount)
    : NaN;
  const dtMs = (!isNaN(perChSps) && perChSps > 0)
    ? (1000 / perChSps)
    : NaN;
  const dtStr = _fmtms(dtMs);

  // preview dt values: only for active channels
  [0,1,2,3].forEach(idx=>{
    const el = document.getElementById('measDt'+idx);
    if (!el) return;
    if ((mask & (1<<idx)) && !isNaN(dtMs)){
      el.value = dtStr;
    }else{
      el.value = '--';
    }
  });

  // preview SPS note
  const note = document.getElementById('measSpsNote');
  if (note){
    if (!isNaN(totalSps) && totalSps > 0){
      if (!isNaN(perChSps) && perChSps > 0){
        const perFmt = perChSps.toFixed(1);
        note.value = `${totalSps} SPS total (~${perFmt} SPS per channel)`;
      }else{
        note.value = `${totalSps} SPS total`;
      }
    }else{
      note.value = '--';
    }
  }
}

function measInit(){
  const bStart = document.getElementById('measStartBtn');
  const bStop  = document.getElementById('measStopBtn');
  if (bStart) bStart.addEventListener('click', measStart);
  if (bStop)  bStop.addEventListener('click', measStop);

  // Show derived periods from the ADS rate selectors (read-only)
  measRefreshDerivedFromSelectors();
  const rateEl = document.getElementById('adsRate');
  if (rateEl) rateEl.addEventListener('change', measRefreshDerivedFromSelectors);

  // Poll status while page is open
  measStatus();
  setInterval(measStatus, 1000);
}
window.addEventListener('load', measInit);

// Save electrical config (shared gain/rate)
function adsSaveElectrical(){
  const p = new URLSearchParams();
  const gainEl = document.getElementById('adsGain');
  const rateEl = document.getElementById('adsRate');
  if (gainEl) p.set('gain', gainEl.value);
  if (rateEl) p.set('rate', rateEl.value);
  p.set('sel', 'all');
  appendActiveParams(p);

  console.log('[ADS] save electrical → /adsconf', p.toString());
  authFetch('/adsconf', {method:'POST', body:p})
    .then(r=>r.json())
    .then(j=>{
      console.log('[ADS] resp', j);
      if (rateEl && rateEl.value) rateEl.dataset.loaded = rateEl.value;
      measRefreshDerivedFromSelectors();
      adsTick(false);
    })
    .catch(e=>console.error('[ADS] save error', e));
}

// Save units only
function adsApplyUnits(){
  const p = new URLSearchParams();
  p.set('type0', document.getElementById('adsType0').value);
  p.set('type1', document.getElementById('adsType1').value);
  const t2 = document.getElementById('adsType2');
  const t3 = document.getElementById('adsType3');
  if (t2) p.set('type2', t2.value);
  if (t3) p.set('type3', t3.value);

  console.log('[ADS] save units → /adsconf', p.toString());
  authFetch('/adsconf', {method:'POST', body:p})
    .then(r=>r.json())
    .then(j=>{
      console.log('[ADS] resp', j);
      adsTick(false);
    })
    .catch(e=>console.error('[ADS] save error', e));
}

// Wire up UI
window.addEventListener('load', ()=>{
  const bElec  = document.getElementById('btnAdsSaveElec');
  const bUnits = document.getElementById('btnAdsSaveUnits');
  if (bElec)  bElec.addEventListener('click', adsSaveElectrical);
  if (bUnits) bUnits.addEventListener('click', adsApplyUnits);

  [0,1,2,3].forEach(idx=>{
    const sel = document.getElementById('adsType'+idx);
    if (!sel) return;
    sel.addEventListener('change', ()=>{ sel.dataset.userTouched = '1'; });
  });

  adsTick(true);
  setInterval(()=>adsTick(false), 3000);
});

// ---- SD browser ----
function renderFsLists(list){
  const path = (list && typeof list.path === 'string') ? list.path : '/';
  const items = (list && Array.isArray(list.items)) ? list.items : [];
  const tb = document.getElementById('t').querySelector('tbody');
  tb.innerHTML = '';

  items.forEach(it=>{
    const tr = document.createElement('tr');

    // ---- Name column (with primary action) ----
    const nameTd = document.createElement('td');
    const a = document.createElement('a');
    a.textContent = it.name;

    const full = path + (path === '/' ? '' : '/') + it.name;
    if (it.type === 'dir') {
      a.href = 'javascript:void(0)';
      a.onclick = ()=>{ document.getElementById('p').value = full; go(); };
    } else {
      if (it.name.toLowerCase().endsWith('.am1')) {
        // Primary click → binary download; CSV exports remain in action links
        a.href  = '/dl?path=' + encodeURIComponent(full);
        a.title = 'Download binary (.am1). Use CSV actions for conversions.';
      } else {
        // Other files → normal download
        a.href = '/dl?path=' + encodeURIComponent(full);
      }
    }
    nameTd.appendChild(a);

    // ---- Size column ----
    const sizeTd = document.createElement('td');
    sizeTd.textContent = it.type === 'dir' ? '' : fmt(it.size);

    // ---- Type column ----
    const typeTd = document.createElement('td');
    typeTd.innerHTML = (it.type === 'dir')
      ? '<span class="pill">dir</span>'
      : '<span class="pill">file</span>';

    // ---- Actions column ----
    const actTd = document.createElement('td');

    if (it.type === 'dir') {
      const bundle = document.createElement('a');
      bundle.textContent = 'Bundle';
      bundle.href = '/dlbundle?path=' + encodeURIComponent(full);
      bundle.style.marginRight = '8px';
      actTd.appendChild(bundle);
    } else if (it.type === 'file') {
      if (it.name.toLowerCase().endsWith('.am1')) {
        // Extra quick actions for binary measurement files
        const aBin  = document.createElement('a');
        aBin.textContent = 'BIN';
        aBin.href = '/dl?path=' + encodeURIComponent(full);
        aBin.style.marginRight = '8px';
        actTd.appendChild(aBin);

        const aRaw  = document.createElement('a');
        aRaw.textContent = 'CSV raw';
        aRaw.href = '/export_csv?path=' + encodeURIComponent(full) + '&cols=raw';
        aRaw.style.marginRight = '8px';
        actTd.appendChild(aRaw);

        const aFull = document.createElement('a');
        aFull.textContent = 'CSV full';
        aFull.href = '/export_csv?path=' + encodeURIComponent(full) + '&cols=full';
        aFull.style.marginRight = '8px';
        actTd.appendChild(aFull);
      } else {
        const dl = document.createElement('a');
        dl.textContent = '';
        dl.href = '/dl?path=' + encodeURIComponent(full);
        dl.style.marginRight = '8px';
        actTd.appendChild(dl);
      }
    }

    // Delete (files & dirs)
    const del = document.createElement('a');
    del.textContent = 'Delete';
    del.href = 'javascript:void(0)';
    del.onclick = ()=>{
      if (confirm('Delete ' + it.name + '?')) {
        authFetch('/rm?path=' + encodeURIComponent(full), {method:'POST'})
          .then(r=>r.json())
          .then(r=>{ showMsg(r.ok ? 'Deleted' : 'Delete failed', '#f87171'); go(); });
      }
    };
    actTd.appendChild(del);

    tr.appendChild(nameTd);
    tr.appendChild(sizeTd);
    tr.appendChild(typeTd);
    tr.appendChild(actTd);
    tb.appendChild(tr);
  });

  showMsg('Listed ' + items.length + ' item(s) in ' + path);
}

function up(){
  let p=el('p').value.trim(); if(!p.startsWith('/')) p='/'+p;
  if(p=='/') return; const i=p.lastIndexOf('/'); p = (i<=0?'/':p.substring(0,i));
  el('p').value=p; go();
}
function downloadCurrentFolder(){
  let p = el('p').value.trim();
  if (!p.startsWith('/')) p = '/' + p;
  if (!p) p = '/';
  window.location.href = '/dlbundle?path=' + encodeURIComponent(p);
}
function go(){
  let p = el('p').value.trim(); if (!p.startsWith('/')) p = '/' + p;
  fetch('/fs?path=' + encodeURIComponent(p))
    .then(r => r.json())
    .then(j => {
      if (!j.ok) { showMsg(j.err || 'Error', '#f87171'); return; }
      // Use the new renderer:
      renderFsLists(j);
    })
    .catch(_ => showMsg('Fetch error', '#f87171'));
}
function mk(){
  let d=prompt('New folder name:'); if(!d) return;
  let p=el('p').value.trim(); if(!p.startsWith('/')) p='/'+p;
  authFetch('/mkdir?path='+encodeURIComponent(p+(p=='/'?'':'/')+d), {method:'POST'})
   .then(r=>r.json()).then(j=>{ showMsg(j.ok?'Folder created':'Create failed','#f87171'); go(); });
}
function upload(){
  const f = el('upl').files[0];
  if (!f) return;
  let p = el('p').value.trim(); if (!p.startsWith('/')) p = '/' + p;
  const form = new FormData(); form.append('file', f, f.name);
  authFetch('/upload?dir=' + encodeURIComponent(p), { method:'POST', body: form })
    .then(r => r.json())
    .then(j => { showMsg(j.ok ? 'Uploaded' : 'Upload failed', '#f87171'); go(); })
    .catch(_ => showMsg('Upload error', '#f87171'));
}

// ---- Status ----
// ---- Status ----
function upd(){
  fetch('/status')
    .then(r => r.json())
    .then(j => {
      const ok = (b,t)=>`<span class="${b?'ok':'bad'}">${t}</span>`;

      // alarms[] comes from /status; _adsActiveMask comes from ADS config UI
      const alarms = Array.isArray(j.alarms) ? j.alarms : [];

      const isChActive = (idx)=>{
        try{
          return (typeof _adsActiveMask === 'number')
            ? !!(_adsActiveMask & (1 << idx))
            : true;  // fallback: treat as active
        }catch(_){
          return true;
        }
      };

      const alarmBadge = (idx)=>{
        const s = isChActive(idx) ? (alarms[idx] || 'NORMAL') : null;

        if (s === 'OVER' || s === 'UNDER') return `<span class="bad">${s}</span>`;
        if (s === 'NORMAL')              return `<span class="ok">NORMAL</span>`;

        // Inactive channel or missing alarm → show "?"
        return `<span class="muted">?</span>`;
      };

      const alarmAny = (b)=> b ? `<span class="bad">ACTIVE</span>` : `<span class="ok">none</span>`;

      document.getElementById('s').innerHTML =
        `ETH: ${ok(j.ethUp,'up')} | LINK: ${ok(j.link,''+j.link)} | IP: <code>${j.ip}</code> | INET: ${ok(j.inet,'ok')}<br>`+
        `SD: ${ok(j.sd,'mounted')} | Time: <code>${j.time}</code> | Uptime: <code>${j.uptime}</code> | Reboot: <code>${j.reboot}</code> | mDNS: <code>${j.mdns}</code><br>`+
        `ADS: ${ok(j.adsReady,'ok')} | Fails: <code>${(typeof j.adsFail==='number')?j.adsFail:0}</code> | Last: <code>${j.adsLastErr||'none'}</code><br>`+
        `ALARM: A0=${alarmBadge(0)} - A1=${alarmBadge(1)} - A2=${alarmBadge(2)} - A3=${alarmBadge(3)} - Any=${alarmAny(!!j.aAny)}`;
    })
    .catch(()=>{ /* ignore transient errors */ });
}

upd(); setInterval(upd,1000);

const modeSel = document.getElementById('modeSel');
if (modeSel) {
  modeSel.addEventListener('change', e=>{
    const box = document.getElementById('ipBox');
    if (!box) return;
    box.style.display = (e.target.value === 'static') ? 'block' : 'none';
  });
}

window.onload = ()=>{
  hydrateRateFromDataset();        // seed UI with device-provided rate
  hydrateUnitsFromDataset();       // seed unit selectors from device
  go(); loadLogs();
  adsTick(true);                   // initialize controls from device ONCE
  setInterval(()=>adsTick(false), 1500);  // periodic poll: never resets controls
};

// ---- Save/Reboot UX ----
function $(id){return document.getElementById(id);}
function showModal(title, text, buttons=[]) {
  $('modal-title').textContent = title;
  $('modal-text').innerHTML = text;
  const box = $('modal-actions'); box.innerHTML = '';
  buttons.forEach(b=>{
    const el = document.createElement('button');
    el.className = 'btn' + (b.class?(' '+b.class):'');
    el.type='button'; el.textContent = b.label; el.onclick = b.onClick;
    box.appendChild(el);
  });
  $('modal').classList.remove('hidden');
}
function hideModal(){ $('modal').classList.add('hidden'); }
$('cfgForm').addEventListener('submit', async (e)=>{
  e.preventDefault();
  const fd = new FormData(e.target);
  const body = new URLSearchParams(fd);
  try{
    const res = await authFetch('/save', {method:'POST', body});
    const j = await res.json();
    if(!j.ok) throw new Error('Save failed');
    showModal('Settings saved', 'Reboot to apply networking.', [
      {label:'Reboot now', onClick: ()=>rebootNow()},
      {label:'Close', onClick: ()=>hideModal()}
    ]);
  }catch(err){
    showModal('Save failed', `<code>${(err && err.message)||'Error'}</code>`, [{label:'Close', onClick: ()=>hideModal()}]);
  }
});
$('rebootBtn').addEventListener('click', (e)=>{ e.preventDefault(); rebootNow(); });
async function rebootNow(){
  showModal('Rebooting...', 'Back in a few seconds.<br><span id="cd">10</span> s', []);
  authFetch('/reboot').catch(()=>{});
  let t=10; const timer=setInterval(()=>{ t--; if($('cd')) $('cd').textContent=t; if(t<=0) clearInterval(timer); },1000);
  await waitForBack(30); location.reload();
}
async function waitForBack(timeoutSec){
  const end = Date.now() + timeoutSec*1000;
  while(Date.now() < end){
    try{ const r = await fetch('/status?ts='+Date.now(), {cache:'no-store'}); if(r.ok) return true; }catch(_){}
    await new Promise(r=>setTimeout(r,1000));
  } return false;
}

// ---- OTA ----
async function doOTA(){
  const f = el('otaFile').files[0];
  const md5 = el('otaMd5').value.trim();
  if(!f){ el('otaMsg').textContent='Pick a .bin file first.'; return; }
  el('otaMsg').textContent='Uploading...';
  const form = new FormData(); form.append('fw', f, f.name);
  try{
    const r = await authFetch('/ota?md5='+encodeURIComponent(md5), {method:'POST', body:form});
    const j = await r.json();
    el('otaMsg').textContent = j.ok ? ('Flashed OK. MD5='+j.md5) : ('Failed: '+(j.err||'error'));
    if(j.ok){
      showModal('Firmware updated', 'Reboot to run the new firmware.', [
        {label:'Reboot now', onClick: ()=>rebootNow()},
        {label:'Close', onClick: ()=>hideModal()}
      ]);
    }
  }catch(e){
    el('otaMsg').textContent = 'Upload error';
  }
}

// ---- LOGS ----
function basename(p){ const i=p.lastIndexOf('/'); return (i>=0)? p.substring(i+1) : p; }
function loadLogs(){
  fetch('/logs?ts='+Date.now(), {cache:'no-store'})
    .then(r=>r.json())
    .then(j=>{
      const tb = document.getElementById('logs').querySelector('tbody');
      tb.innerHTML='';
      j.items.forEach(it=>{
        const nm = basename(it.name);
        const tr = document.createElement('tr');
        const n  = document.createElement('td'); n.textContent = nm;
        const s  = document.createElement('td'); s.textContent = fmt(it.size||0);
        const a  = document.createElement('td');
        const dl = document.createElement('a'); dl.textContent='Download';
        dl.href = '/logdl?file=' + encodeURIComponent(nm);
        a.appendChild(dl);
        tr.appendChild(n); tr.appendChild(s); tr.appendChild(a);
        tb.appendChild(tr);
      });
    });
}

function clearLogs(){
  if(!confirm('Delete all log files?')) return;
  authFetch('/logclear', {method:'POST'}).then(_=>loadLogs());
}

let es = null;
let tailPaused = false;

function sseStart(){
  const file  = (document.getElementById('tailFile').value || 'log0.log');
  const lines = (document.getElementById('tailLines').value || '200');

  if (es) { es.close(); es = null; }

  // Build SSE URL; browser will auto-reconnect on drop
  const url = '/logstream?file=' + encodeURIComponent(file) + '&lines=' + encodeURIComponent(lines);
  es = new EventSource(url);

  es.onmessage = (ev)=>{
    const pre = document.getElementById('tailOut');
    const atBottom = pre.scrollTop + pre.clientHeight >= pre.scrollHeight - 4;
    // Data may contain \n; already formatted by server as a single event block
    pre.textContent = ev.data || '(empty)';
    if (atBottom) pre.scrollTop = pre.scrollHeight;
  };

  es.onerror = (_)=>{
    // Let EventSource handle reconnects (honors server "retry: 1000")
    // You could show a small "reconnecting..." indicator here if desired
  };
}

function toggleTail(){
  tailPaused = !tailPaused;
  const btn = document.getElementById('tailPauseBtn');
  if (tailPaused) {
    if (es) { es.close(); es = null; }
    btn.textContent = 'Resume';
  } else {
    btn.textContent = 'Pause';
    sseStart();
  }
}

function tailPopulateFilesFromLogs(items){
  const sel = document.getElementById('tailFile');
  const cur = sel.value;
  sel.innerHTML = '';
  // Default to log0.log first
  let names = items.map(it => basename(it.name));
  names.sort();
  if (!names.includes('log0.log')) names.unshift('log0.log');
  names = [...new Set(names)];
  names.forEach(n=>{
    const opt=document.createElement('option'); opt.value=n; opt.textContent=n; sel.appendChild(opt);
  });
  if (cur && names.includes(cur)) sel.value = cur;
}

document.addEventListener('change', (e)=>{
  if (e.target && (e.target.id === 'tailFile' || e.target.id === 'tailLines')) {
    tailRefresh();
  }
});

// Hook into your existing loadLogs() so the dropdown is populated.
const _origLoadLogs = loadLogs;
loadLogs = function(){
  fetch('/logs?ts='+Date.now(), {cache:'no-store'})
    .then(r=>r.json())
    .then(j=>{
      // Fill the table as before
      const tb = document.getElementById('logs').querySelector('tbody'); tb.innerHTML='';
      const names = [];
      (j.items||[]).forEach(it=>{
        const nm = basename(it.name);
        names.push(nm);
        const tr = document.createElement('tr');
        const n  = document.createElement('td'); n.textContent = nm;
        const s  = document.createElement('td'); s.textContent = fmt(it.size||0);
        const a  = document.createElement('td');
        const dl = document.createElement('a'); dl.textContent='Download';
        dl.href = '/logdl?file=' + encodeURIComponent(nm);
        a.appendChild(dl);
        tr.appendChild(n); tr.appendChild(s); tr.appendChild(a);
        tb.appendChild(tr);
      });

      // Populate viewer <select id="tailFile">
      const sel = document.getElementById('tailFile');
      const cur = sel.value;
      sel.innerHTML = '';
      let list = [...new Set(names.sort())];
      if (!list.includes('log0.log')) list.unshift('log0.log');
      list.forEach(n=>{ const o=document.createElement('option'); o.value=n; o.textContent=n; sel.appendChild(o); });
      if (cur && list.includes(cur)) sel.value = cur;

      // Start SSE if not paused
      if (!tailPaused) sseStart();
    })
    .catch(()=>{});
};

document.addEventListener('change', (e)=>{
  if (e.target && (e.target.id === 'tailFile' || e.target.id === 'tailLines')) {
    if (!tailPaused) sseStart();
  }
});
</script>

<div id="modal" class="modal hidden">
  <div class="modal-card">
    <h3 id="modal-title" style="margin:0 0 8px;font-size:16px"></h3>
    <div id="modal-text" class="muted" style="margin-bottom:14px"></div>
    <div id="modal-actions" class="row"></div>
  </div>
</div>
</body>
</html>
)IDX7f1f";

static const char MEASUREMENT_RUNNING_HTML[] PROGMEM = R"LOCK0f42(
<!doctype html><html><head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Measurement Running</title>
<style>
 body{
  font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;
  margin:0;
  background:#0b1220;
  color:#e2e8f0
 }
 .wrap{
  max-width:760px;
  margin:0 auto;
  padding:24px 16px 32px
 }
 .card{
  background:#111827;
  border:1px solid #1f2937;
  border-radius:16px;
  padding:22px
 }
 h1{
  margin:0 0 10px;
  font-size:24px
 }
 p{
  margin:0 0 12px;
  line-height:1.45
 }
 .muted{
  color:#94a3b8;
  font-size:13px
 }
 .grid{
  display:grid;
  gap:10px;
  grid-template-columns:repeat(auto-fit,minmax(220px,1fr));
  margin:18px 0
 }
 .stat{
  background:#0b1220;
  border:1px solid #334155;
  border-radius:12px;
  padding:12px
 }
 .label{
  display:block;
  font-size:12px;
  color:#94a3b8;
  margin-bottom:4px
 }
 .value{
  font-size:14px;
  word-break:break-word
 }
 code{
  background:#020617;
  border:1px solid #334155;
  border-radius:8px;
  padding:2px 6px;
  font-size:12px
 }
 .actions{
  display:flex;
  flex-wrap:wrap;
  gap:10px;
  margin-top:18px
 }
 .btn{
  border:none;
  border-radius:10px;
  padding:10px 14px;
  cursor:pointer;
  color:#fff;
  font-size:14px;
  line-height:1.2
 }
 .btn:disabled{
  opacity:.7;
  cursor:default
 }
 .btn-danger{
  background:#dc2626
 }
 .btn-secondary{
  background:#374151
 }
 #msg{
  min-height:20px;
  margin-top:14px
 }
 @media (max-width:600px){
  .wrap{
   padding:18px 12px 24px
  }
  .actions{
   flex-direction:column
  }
 }
</style>
</head><body><div class="wrap">
  <div class="card">
    <h1>%CAPTURESTATUS%</h1>
    <p>The full AP portal is temporarily locked to protect measurement reliability. This page keeps local stop control available without loading the heavier browser, log, config, or OTA tools.</p>

    <div class="grid">
      <div class="stat"><span class="label">Recording format</span><div class="value">%CAPTUREMODE%</div></div>
      <div class="stat"><span class="label">Waiting for upload</span><div class="value">%QUEUED%</div></div>
      <div class="stat"><span class="label">Session</span><div class="value"><code>%MEASID%</code></div></div>
      <div class="stat"><span class="label">Current file</span><div class="value"><code>%MEASFILE%</code></div></div>
      <div class="stat"><span class="label">Frames</span><div class="value">%MEASFRAMES%</div></div>
      <div class="stat"><span class="label">Bytes</span><div class="value">%MEASBYTES%</div></div>
      <div class="stat"><span class="label">Time</span><div class="value">%NOW%</div></div>
      <div class="stat"><span class="label">Uptime</span><div class="value">%UPTIME%</div></div>
    </div>

    <div id="msg" class="muted">Leave the run alone, refresh this page, or stop the measurement from here.</div>

    <div class="actions">
      <button id="stopBtn" class="btn btn-danger" type="button">Stop measurement</button>
      <button id="refreshBtn" class="btn btn-secondary" type="button" onclick="location.reload()">Refresh status</button>
      <button id="portalBtn" class="btn btn-secondary" type="button" onclick="leaveAsIs()">Cancel / leave as-is</button>
    </div>

    <p class="muted" style="margin-top:18px">Supported direct path during a run: <code>http://192.168.4.1/</code>. Config changes, file browsing, logs, and uploads unlock again after measurement stops.</p>
  </div>
</div>

<script>
const AUTH_TOKEN = "%AUTHTOKEN%";
const MEAS_ACTIVE = %MEASACTIVE%;
const stopBtn = document.getElementById('stopBtn');
const portalBtn = document.getElementById('portalBtn');
const msg = document.getElementById('msg');
let busy = false;

function authHeaders(){
  const headers = new Headers();
  if (AUTH_TOKEN) headers.set('Authorization', 'Bearer ' + AUTH_TOKEN);
  return headers;
}

function leaveAsIs(){
  if (MEAS_ACTIVE){
    msg.textContent = 'Measurement left running. You can close this page.';
    return;
  }
  window.location.replace('/?full=1');
}

async function stopMeasurement(){
  if (busy) return;
  busy = true;
  stopBtn.disabled = true;
  msg.textContent = 'Stopping measurement...';
  try{
    const r = await fetch('/measure/stop', {
      method:'POST',
      headers: authHeaders(),
      cache:'no-store'
    });
    const j = await r.json();
    if (!j.ok){
      msg.textContent = 'Stop failed: ' + (j.err || 'unknown error');
      busy = false;
      stopBtn.disabled = false;
      return;
    }
    if (j.uploaded){
      msg.textContent = 'Measurement stopped. Upload completed and reboot may follow shortly.';
      setTimeout(()=>location.reload(), 5000);
      return;
    }
    msg.textContent = 'Measurement stopped. The lightweight control page will stay open until you choose Open full portal.';
    setTimeout(()=>window.location.replace('/'), 900);
  }catch(e){
    msg.textContent = 'Stop error. Please try again.';
    busy = false;
    stopBtn.disabled = false;
  }
}

if (!AUTH_TOKEN){
  stopBtn.disabled = true;
  msg.textContent = 'Stop is unavailable because no local auth token is configured.';
} else if (MEAS_ACTIVE) {
  stopBtn.addEventListener('click', stopMeasurement);
} else {
  stopBtn.disabled = true;
  stopBtn.textContent = 'Measurement stopped';
  msg.textContent = 'Measurement is no longer running. Open the full portal only when you need the heavier tools.';
}

if (!MEAS_ACTIVE && portalBtn){
  portalBtn.textContent = 'Open full portal';
}
</script>
</body>
</html>
)LOCK0f42";
