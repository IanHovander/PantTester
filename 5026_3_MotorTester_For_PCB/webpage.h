// MotorTester web page (HTML + JS), kept out of the .ino on purpose.
//
// The Arduino IDE's sketch preprocessor auto-generates function prototypes by
// scanning .ino tabs, and it does NOT understand C++ raw string literals. A big
// HTML/JS blob with JS "function" declarations inside an R"(...)" string trips
// it up, producing bogus "'function' does not name a type" errors. Header files
// are never preprocessed that way, so the raw string is safe here.
#pragma once

const char PAGE_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html><html><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>MotorTester</title>
<style>
  body{font-family:system-ui,sans-serif;max-width:30rem;margin:1.5rem auto;
       padding:0 1rem;color:#e6e6e6;background:#1b1e24}
  h1{font-size:1.5rem;margin:.2rem 0}
  .sub{font-size:.8rem;color:#7a869a;margin-bottom:.8rem}
  .card{background:#242832;border-radius:.6rem;padding:.9rem 1rem;margin:.8rem 0}
  .card h2{font-size:.8rem;text-transform:uppercase;letter-spacing:.05em;
           color:#9aa;margin:0 0 .6rem}
  .row{display:flex;justify-content:space-between;align-items:baseline;
       padding:.18rem 0;border-bottom:1px solid #2f333d;font-size:1rem}
  .row:last-child{border-bottom:0}
  .row .k{color:#9aa}
  .row .v{font-weight:600;font-variant-numeric:tabular-nums}
  .on{color:#22c55e}
  .off{color:#7a869a}
  .warn{color:#ff6b4a}
  .bar{height:.5rem;background:#2f333d;border-radius:.25rem;overflow:hidden;margin-top:.3rem}
  .bar>span{display:block;height:100%;background:#3b82f6;width:0;transition:width .15s}
  .dot{display:inline-block;width:.55rem;height:.55rem;border-radius:50%;
       background:#7a869a;margin-right:.35rem;vertical-align:middle}
  .dot.live{background:#22c55e}
  table{width:100%;border-collapse:collapse;font-size:1rem}
  th,td{text-align:left;padding:.3rem .2rem;border-bottom:1px solid #2f333d}
  th{color:#9aa;font-weight:600;font-size:.8rem}
  td{font-variant-numeric:tabular-nums}
  tr.sel td{background:#2f3a4d}
  .pill{display:inline-block;padding:.05rem .45rem;border-radius:.6rem;font-size:.8rem;font-weight:600}
  .pill.coast{background:#334155;color:#cbd5e1}
  .pill.brake{background:#5a1f1f;color:#ffb4a4}
  .pill.off{background:#3a3f4b;color:#9aa}
  #stale{display:none;background:#5a1f1f;color:#ffb4a4;padding:.4rem .8rem;
         border-radius:.4rem;font-size:.85rem;margin:.5rem 0}
</style></head><body>
<h1><span id="live" class="dot"></span>MotorTester</h1>
<div class="sub" id="sub">connecting&hellip;</div>
<div id="stale">No update from device&hellip; (is it still powered / on WiFi?)</div>

<div class="card">
  <h2>Motors</h2>
  <div class="row"><span class="k">Selected</span><span class="v" id="msel">&mdash;</span></div>
  <div class="row"><span class="k">Focus</span><span class="v" id="mfocus">&mdash;</span></div>
  <div class="row"><span class="k">Run</span><span class="v" id="mrun">&mdash;</span></div>
  <table style="margin-top:.5rem">
    <thead><tr><th>Motor</th><th>Output</th><th>Dir</th><th>Mode</th></tr></thead>
    <tbody id="mtbody"></tbody>
  </table>
</div>

<div class="card">
  <h2>Joystick</h2>
  <div class="row"><span class="k">Raw X</span><span class="v" id="jx">&mdash;</span></div>
  <div class="bar"><span id="jxbar"></span></div>
  <div class="row"><span class="k">Raw Y</span><span class="v" id="jy">&mdash;</span></div>
  <div class="bar"><span id="jybar"></span></div>
  <div class="row"><span class="k">Button</span><span class="v" id="jb">&mdash;</span></div>
</div>

<div class="card">
  <h2>Battery</h2>
  <div class="row"><span class="k">Level</span><span class="v" id="blvl">&mdash;</span></div>
  <div class="row"><span class="k">Raw ADC</span><span class="v" id="braw">&mdash;</span></div>
  <div class="bar"><span id="brawbar"></span></div>
</div>

<div class="card">
  <h2>System</h2>
  <div class="row"><span class="k">WiFi</span><span class="v" id="ywifi">&mdash;</span></div>
  <div class="row"><span class="k">IP</span><span class="v" id="yip">&mdash;</span></div>
  <div class="row"><span class="k">Signal</span><span class="v" id="yrssi">&mdash;</span></div>
  <div class="row"><span class="k">Uptime</span><span class="v" id="yup">&mdash;</span></div>
  <div class="row"><span class="k">Free heap</span><span class="v" id="yheap">&mdash;</span></div>
  <div class="row"><span class="k">OLED (I2C)</span><span class="v" id="yoled">&mdash;</span></div>
</div>

<script>
function pct(v,max){return Math.max(0,Math.min(100,(v/max)*100));}
function onoff(el,b,onTxt,offTxt){
  el.textContent=b?(onTxt||'yes'):(offTxt||'no');
  el.className='v '+(b?'on':'off');
}
function fmtUp(s){
  var d=Math.floor(s/86400),h=Math.floor(s%86400/3600),
      m=Math.floor(s%3600/60),ss=s%60;
  if(d)return d+'d '+h+'h '+m+'m';
  if(h)return h+'h '+m+'m';
  if(m)return m+'m '+ss+'s';
  return ss+'s';
}
var MOTORS=['M1','M2','M3'];
var FOCUS={TOP:'Motor (top)',BOTTOM:'Mode (bottom)',RUN:'Run'};
var miss=0;
function dirTxt(d){return d>0?'CW (+)':(d<0?'CCW (-)':'—');}
function modePill(m){
  var c=m==='BRAKE'?'brake':(m==='OFF'?'off':'coast');
  return '<span class="pill '+c+'">'+m+'</span>';
}
async function tick(){
  try{
    var r=await fetch('/data',{cache:'no-store'});
    var d=await r.json();
    miss=0;
    document.getElementById('stale').style.display='none';
    document.getElementById('live').classList.add('live');

    // Motors
    document.getElementById('msel').textContent=MOTORS[d.selectedMotor]||d.selectedMotor;
    document.getElementById('mfocus').textContent=FOCUS[d.focus]||d.focus;
    onoff(document.getElementById('mrun'),d.motorActive,'RUNNING','held / idle');
    var rows='';
    for(var i=0;i<d.motors.length;i++){
      var mo=d.motors[i];
      var sel=(i===d.selectedMotor)?' class="sel"':'';
      var out=(mo.mode==='OFF')?'—':(mo.percent+' %');
      rows+='<tr'+sel+'><td>'+MOTORS[i]+'</td><td>'+out+'</td><td>'+
            (mo.mode==='OFF'?'—':dirTxt(mo.dir))+'</td><td>'+modePill(mo.mode)+'</td></tr>';
    }
    document.getElementById('mtbody').innerHTML=rows;

    // Joystick
    document.getElementById('jx').textContent=d.joystick.x;
    document.getElementById('jy').textContent=d.joystick.y;
    document.getElementById('jxbar').style.width=pct(d.joystick.x,4095)+'%';
    document.getElementById('jybar').style.width=pct(d.joystick.y,4095)+'%';
    onoff(document.getElementById('jb'),d.joystick.button===0,'PRESSED','released');

    // Battery
    document.getElementById('blvl').textContent=d.battery.volts;
    document.getElementById('braw').textContent=d.battery.raw;
    document.getElementById('brawbar').style.width=pct(d.battery.raw,4095)+'%';

    // System
    document.getElementById('ywifi').textContent=d.ssid||'—';
    document.getElementById('yip').textContent=d.ip||'—';
    document.getElementById('yrssi').textContent=(d.rssi===null?'—':d.rssi+' dBm');
    document.getElementById('yup').textContent=fmtUp(d.uptime);
    document.getElementById('yheap').textContent=(d.heap/1024).toFixed(1)+' KB';
    document.getElementById('yoled').textContent=d.oled?('found at 0x'+d.oled.toString(16).toUpperCase()):'NOT FOUND (check wiring/power)';
    document.getElementById('sub').textContent='fw '+d.fw+'  ·  '+d.build;
  }catch(e){
    if(++miss>=3){
      document.getElementById('stale').style.display='block';
      document.getElementById('live').classList.remove('live');
    }
  }
}
tick();
setInterval(tick,500);
</script>
</body></html>
)HTML";
