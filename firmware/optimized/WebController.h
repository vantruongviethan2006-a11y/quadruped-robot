#pragma once
#include <WiFi.h>
#include <WebServer.h>

static const char *AP_SSID = "QUADRUPED ROBOT";
static const char *AP_PASS = "12345678";

static WebServer server(80);
static int cachedClients = 0;
static unsigned long lastClientCheckMs = 0;

const char INDEX_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<title>QUADRUPED ROBOT</title>
<style>
  :root{--txt:#f1f5f9;--mut:#94a3b8;--tri:#22c55e;--cir:#fb7185;--cro:#38bdf8;--sqr:#e879f9}
  *{box-sizing:border-box;margin:0;padding:0;-webkit-tap-highlight-color:transparent;user-select:none;-webkit-user-select:none;touch-action:none}
  html,body{width:100%;height:100%;overflow:hidden;background:radial-gradient(circle at 50% 25%,#1e293b,#090d16 75%);color:var(--txt);font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif}
  .wrap{width:100%;height:100%;display:flex;align-items:center;justify-content:center;padding:8px}
  .pad{width:min(98vw,840px);background:linear-gradient(165deg,#252e40,#151b28 45%,#0f1420);border:2px solid #334155;border-radius:42px 42px 54px 54px;box-shadow:0 22px 55px rgba(0,0,0,.7),inset 0 2px 3px rgba(255,255,255,.12);padding:12px 18px 16px;display:flex;flex-direction:column;gap:10px}
  .shoulders{display:flex;justify-content:space-between;align-items:center;gap:10px;padding:0 8px}
  .sh-grp{display:flex;gap:8px}
  .sh-btn{background:linear-gradient(180deg,#334155,#1e293b);border:1.5px solid #475569;border-radius:14px 14px 8px 8px;color:#e2e8f0;font-weight:700;font-size:12px;padding:7px 14px;cursor:pointer;display:flex;flex-direction:column;align-items:center;line-height:1.15;box-shadow:0 4px 0 #090d16}
  .sh-btn small{font-size:9px;font-weight:500;color:var(--mut)}
  .sh-btn.active,.sh-btn:active{transform:translateY(3px);box-shadow:0 1px 0 #090d16;background:linear-gradient(180deg,#0284c7,#0369a1);border-color:#38bdf8;color:#fff}
  .brand{text-align:center;flex:1}
  .brand h1{font-size:14px;letter-spacing:2px;font-weight:800;color:#e2e8f0}
  .conn{display:inline-flex;align-items:center;gap:6px;margin-top:2px;font-size:11px;color:var(--mut)}
  .dot{width:8px;height:8px;border-radius:50%;background:#ef4444;box-shadow:0 0 8px #ef4444}
  .dot.ok{background:#22c55e;box-shadow:0 0 8px #22c55e}
  .main{display:grid;grid-template-columns:1fr 210px 1fr;align-items:center;gap:12px}
  .zone{display:flex;flex-direction:column;align-items:center;justify-content:center;gap:10px;background:radial-gradient(circle at 50% 45%,rgba(255,255,255,.04),rgba(0,0,0,.18));border:1px solid rgba(148,163,184,.12);border-radius:30px;padding:14px 10px}
  .dpad{position:relative;width:168px;height:168px}
  .d-btn{position:absolute;width:54px;height:54px;background:linear-gradient(180deg,#2b3548,#181f2e);border:1.5px solid #475569;color:#e2e8f0;font-size:20px;font-weight:800;display:flex;align-items:center;justify-content:center;cursor:pointer;box-shadow:0 5px 0 #090d16}
  .d-up{top:2px;left:57px;border-radius:12px 12px 6px 6px}
  .d-down{bottom:2px;left:57px;border-radius:6px 6px 12px 12px}
  .d-left{left:2px;top:57px;border-radius:12px 6px 6px 12px}
  .d-right{right:2px;top:57px;border-radius:6px 12px 12px 6px}
  .d-mid{position:absolute;left:57px;top:57px;width:54px;height:54px;border-radius:50%;background:radial-gradient(circle,#111827,#1e293b);border:1px solid #334155}
  .d-btn.active{transform:translateY(3px);box-shadow:0 1px 0 #090d16,0 0 18px rgba(56,189,248,.65);background:linear-gradient(180deg,#0ea5e9,#0284c7);border-color:#7dd3fc;color:#fff}
  .stick-base{position:relative;width:82px;height:82px;border-radius:50%;background:radial-gradient(circle,#090d16 40%,#1e293b);border:2px solid #334155;box-shadow:inset 0 4px 12px rgba(0,0,0,.85)}
  .stick-knob{position:absolute;left:50%;top:50%;width:44px;height:44px;border-radius:50%;transform:translate(-50%,-50%);background:radial-gradient(circle at 35% 30%,#475569,#1e293b 65%,#0f172a);border:2px solid #64748b;box-shadow:0 6px 12px rgba(0,0,0,.7);pointer-events:none}
  .stick-knob.live{border-color:#38bdf8;box-shadow:0 0 16px rgba(56,189,248,.7)}
  .center{display:flex;flex-direction:column;align-items:center;gap:12px}
  .hud{width:100%;background:#060b14;border:1.5px solid #1e3a5f;border-radius:14px;padding:10px 8px;text-align:center;box-shadow:inset 0 0 14px rgba(56,189,248,.16)}
  .hud-mode{font-size:15px;font-weight:800;color:#38bdf8}
  .hud-sub{font-size:10px;color:var(--mut);margin-top:3px;font-family:monospace}
  .hud-imu{font-size:10px;color:#7dd3fc;margin-top:3px;font-family:monospace;white-space:nowrap}
  .hud-hold{display:inline-block;margin-top:6px;padding:2px 8px;border-radius:99px;font-size:9px;font-weight:700;background:#1e293b;color:#cbd5e1;border:1px solid #334155}
  .hud-hold.latch{background:#14532d;color:#86efac;border-color:#22c55e}
  .mid-row{display:flex;align-items:center;justify-content:center;gap:10px;width:100%}
  .pill-btn{background:linear-gradient(180deg,#334155,#1e293b);border:1.5px solid #475569;border-radius:99px;color:#cbd5e1;font-size:9.5px;font-weight:800;padding:8px 11px;cursor:pointer;box-shadow:0 3px 0 #090d16}
  .pill-btn:active,.pill-btn.active{transform:translateY(2px);box-shadow:0 1px 0 #090d16;background:#0284c7;color:#fff;border-color:#38bdf8}
  .ps-btn{width:50px;height:50px;border-radius:50%;cursor:pointer;background:radial-gradient(circle at 35% 30%,#334155,#0f172a);border:2px solid #38bdf8;color:#38bdf8;font-size:12px;font-weight:900;box-shadow:0 4px 0 #090d16,0 0 16px rgba(56,189,248,.4);display:flex;flex-direction:column;align-items:center;justify-content:center;line-height:1}
  .ps-btn small{font-size:7px;color:var(--mut);margin-top:2px}
  .ps-btn:active,.ps-btn.active{transform:translateY(3px);background:#0284c7;color:#fff}
  .face{position:relative;width:176px;height:176px}
  .f-btn{position:absolute;width:58px;height:58px;border-radius:50%;cursor:pointer;background:radial-gradient(circle at 35% 30%,#2d3748,#141a26);border:2px solid #475569;display:flex;flex-direction:column;align-items:center;justify-content:center;box-shadow:0 5px 0 #090d16}
  .f-btn .sym{font-size:22px;font-weight:900;line-height:1}
  .f-btn .lbl{font-size:8.5px;font-weight:700;color:#cbd5e1;margin-top:2px}
  .f-tri{top:0;left:59px;border-color:rgba(34,197,94,.55)} .f-tri .sym{color:var(--tri)}
  .f-cro{bottom:0;left:59px;border-color:rgba(56,189,248,.55)} .f-cro .sym{color:var(--cro)}
  .f-sqr{left:0;top:59px;border-color:rgba(232,121,249,.55)} .f-sqr .sym{color:var(--sqr)}
  .f-cir{right:0;top:59px;border-color:rgba(251,113,133,.55)} .f-cir .sym{color:var(--cir)}
  .f-btn.active,.f-btn:active{transform:translateY(3px);box-shadow:0 1px 0 #090d16}
  .f-tri.active{background:#14532d;border-color:var(--tri)}
  .f-cro.active{background:#0c4a6e;border-color:var(--cro)}
  .f-sqr.active{background:#581c87;border-color:var(--sqr)}
  .f-cir.active{background:#881337;border-color:var(--cir)}
  @media (max-width:680px){
    .pad{border-radius:26px;padding:10px;gap:8px}
    .main{grid-template-columns:1fr 1fr;gap:8px}
    .center{grid-column:1/3;order:-1;gap:8px}
    .zone{padding:10px 6px;border-radius:20px}
    .dpad{width:144px;height:144px}
    .d-btn{width:46px;height:46px;font-size:18px}
    .d-up,.d-down{left:49px} .d-left,.d-right{top:49px}
    .d-mid{left:49px;top:49px;width:46px;height:46px}
    .face{width:148px;height:148px}
    .f-btn{width:50px;height:50px}
    .f-tri,.f-cro{left:49px} .f-sqr,.f-cir{top:49px}
    .f-btn .sym{font-size:19px} .f-btn .lbl{font-size:7.5px}
    .stick-base{display:none}
    .sh-btn{padding:6px 10px;font-size:11px}
  }
</style>
</head>
<body>
<div class="wrap">
  <div class="pad">
    <div class="shoulders">
      <div class="sh-grp">
        <button class="sh-btn" data-tap="I">L2<small>F/B</small></button>
        <button class="sh-btn" data-tap="-">L1<small>-Buoc</small></button>
      </div>
      <div class="brand">
        <h1>QUADRUPED ROBOT</h1>
        <div class="conn"><span id="dot" class="dot"></span><span id="connTxt">...</span></div>
      </div>
      <div class="sh-grp">
        <button class="sh-btn" data-tap="+">R1<small>+Buoc</small></button>
        <button class="sh-btn" data-tap="T">R2<small>L/R</small></button>
      </div>
    </div>
    <div class="main">
      <div class="zone">
        <div class="dpad">
          <button class="d-btn d-up"    data-hold="F">▲</button>
          <button class="d-btn d-down"  data-hold="B">▼</button>
          <button class="d-btn d-left"  data-hold="L">◄</button>
          <button class="d-btn d-right" data-hold="R">►</button>
          <div class="d-mid"></div>
        </div>
        <div class="stick-base" id="stickBase"><div class="stick-knob" id="stickKnob"></div></div>
      </div>
      <div class="center">
        <div class="hud">
          <div class="hud-mode" id="hudMode">DUNG YEN</div>
          <div class="hud-sub" id="hudSub">50Hz · 100%</div>
          <div class="hud-imu" id="hudImu">MPU ...</div>
          <div class="hud-hold" id="hudHold">GIU DE DI</div>
        </div>
        <div class="mid-row">
          <button class="pill-btn" id="btnLatch">SELECT</button>
          <button class="ps-btn" data-tap="S">PS<small>STOP</small></button>
          <button class="pill-btn" data-tap="O">START</button>
        </div>
      </div>
      <div class="zone">
        <div class="face">
          <button class="f-btn f-tri" data-tap="1"><span class="sym">△</span><span class="lbl">DUNG</span></button>
          <button class="f-btn f-cir" data-tap="O"><span class="sym">○</span><span class="lbl">OLED</span></button>
          <button class="f-btn f-cro" data-tap="0"><span class="sym">✕</span><span class="lbl">NGOI</span></button>
          <button class="f-btn f-sqr" data-tap="S"><span class="sym">□</span><span class="lbl">STOP</span></button>
        </div>
      </div>
    </div>
  </div>
</div>
<script>
const M={F:'DI TIEN',B:'DI LUI',L:'RE TRAI',R:'RE PHAI','1':'DUNG YEN','0':'NGOI NGHI',S:'DUNG YEN'};
const dot=document.getElementById('dot'),connTxt=document.getElementById('connTxt'),
      hudMode=document.getElementById('hudMode'),hudSub=document.getElementById('hudSub'),
      hudImu=document.getElementById('hudImu'),hudHold=document.getElementById('hudHold'),
      btnLatch=document.getElementById('btnLatch');
let latchMode=false,activeCmd=null;
const buzz=ms=>{if(navigator.vibrate)try{navigator.vibrate(ms);}catch(e){}};
const sgn=v=>(v>=0?'+':'')+v;
function apply(d){
  dot.classList.add('ok');
  connTxt.textContent='ONLINE ('+(d.clients||1)+')';
  hudMode.textContent=M[d.mode]||d.mode;
  hudSub.textContent='50Hz · '+(d.sc||100)+'% · '+(d.mode==='F'?'4-nhip':'Trot');
  if(d.imu)hudImu.textContent=`R:${sgn(Number(d.r).toFixed(1))}° P:${sgn(Number(d.p).toFixed(1))}° Y:${sgn(Math.round(d.gz))}°/s`;
  else hudImu.textContent='MPU OFF';
}
async function sendCmd(c){
  try{
    const r=await fetch('/cmd?c='+encodeURIComponent(c),{cache:'no-store'});
    if(r.ok)apply(await r.json());
  }catch(e){dot.classList.remove('ok');connTxt.textContent='OFFLINE';}
}
document.querySelectorAll('[data-hold]').forEach(b=>{
  const c=b.dataset.hold;
  const dn=e=>{
    e.preventDefault();try{b.setPointerCapture(e.pointerId);}catch(x){}
    buzz(20);b.classList.add('active');
    if(latchMode){if(activeCmd===c){activeCmd=null;sendCmd('S');}else{activeCmd=c;sendCmd(c);}}
    else{activeCmd=c;sendCmd(c);}
  };
  const up=e=>{
    e.preventDefault();b.classList.remove('active');
    if(!latchMode&&activeCmd===c){activeCmd=null;sendCmd('S');}
  };
  b.addEventListener('pointerdown',dn);
  b.addEventListener('pointerup',up);
  b.addEventListener('pointercancel',up);
});
document.querySelectorAll('[data-tap]').forEach(b=>{
  const c=b.dataset.tap;
  b.addEventListener('pointerdown',e=>{
    e.preventDefault();buzz(16);b.classList.add('active');
    if(c==='S'||c==='1'||c==='0')activeCmd=null;
    sendCmd(c);setTimeout(()=>b.classList.remove('active'),150);
  });
});
btnLatch.addEventListener('pointerdown',e=>{
  e.preventDefault();buzz(24);latchMode=!latchMode;
  btnLatch.classList.toggle('active',latchMode);
  hudHold.classList.toggle('latch',latchMode);
  hudHold.textContent=latchMode?'KHOA RANH TAY':'GIU DE DI';
  if(!latchMode&&activeCmd){activeCmd=null;sendCmd('S');}
});
const sb=document.getElementById('stickBase'),sk=document.getElementById('stickKnob');
let drag=false,sCmd=null;
function moveStick(x,y){
  const r=sb.getBoundingClientRect(),cx=r.left+r.width/2,cy=r.top+r.height/2;
  let dx=x-cx,dy=y-cy,mr=r.width*0.34,d=Math.hypot(dx,dy);
  if(d>mr){dx=dx/d*mr;dy=dy/d*mr;}
  sk.style.transform=`translate(calc(-50% + ${dx}px),calc(-50% + ${dy}px))`;
  let nx=d>14?(Math.abs(dy)>=Math.abs(dx)?(dy<0?'F':'B'):(dx<0?'L':'R')):null;
  if(nx!==sCmd){sCmd=nx;sendCmd(nx||'S');}
}
function endStick(){
  if(!drag)return;drag=false;sk.classList.remove('live');
  sk.style.transform='translate(-50%,-50%)';
  if(sCmd!==null){sCmd=null;sendCmd('S');}
}
sb.addEventListener('pointerdown',e=>{e.preventDefault();sb.setPointerCapture(e.pointerId);drag=true;sk.classList.add('live');moveStick(e.clientX,e.clientY);});
sb.addEventListener('pointermove',e=>{if(drag)moveStick(e.clientX,e.clientY);});
sb.addEventListener('pointerup',endStick);sb.addEventListener('pointercancel',endStick);
const K={KeyW:'F',ArrowUp:'F',KeyS:'B',ArrowDown:'B',KeyA:'L',ArrowLeft:'L',KeyD:'R',ArrowRight:'R'};
let hk=null;
window.addEventListener('keydown',e=>{
  if(e.repeat)return;
  if(K[e.code]){hk=e.code;sendCmd(K[e.code]);}
  else if(e.code==='Space')sendCmd('S');
  else if(e.code==='Digit1')sendCmd('1');
  else if(e.code==='Digit0')sendCmd('0');
  else if(e.code==='KeyO')sendCmd('O');
  else if(e.code==='Equal')sendCmd('+');
  else if(e.code==='Minus')sendCmd('-');
});
window.addEventListener('keyup',e=>{if(e.code===hk){hk=null;if(!latchMode)sendCmd('S');}});
async function poll(){try{const r=await fetch('/status',{cache:'no-store'});if(r.ok)apply(await r.json());}catch(e){dot.classList.remove('ok');connTxt.textContent='OFFLINE';}}
poll();setInterval(poll,500);
</script>
</body>
</html>)rawliteral";

int getWifiClientCount() {
  unsigned long now = millis();
  if (now - lastClientCheckMs >= 1000UL) {
    lastClientCheckMs = now;
    cachedClients = WiFi.softAPgetStationNum();
  }
  return cachedClients;
}

static void sendStatusJson() {
  char buf[160];
  snprintf(buf, sizeof(buf),
           "{\"mode\":\"%c\",\"sc\":%d,\"clients\":%d,\"imu\":%s,\"r\":%.1f,\"p\":%.1f,\"gz\":%.1f}",
           currentMode, (int)roundf(strideScale * 100.0f), getWifiClientCount(),
           mpuReady ? "true" : "false", imuRoll, imuPitch, imuYawRate);
  server.send(200, "application/json", buf);
}

void initWebController() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_11dBm);

  server.on("/", HTTP_GET, []() { server.send_P(200, "text/html", INDEX_HTML); });
  server.on("/cmd", HTTP_GET, []() {
    if (server.hasArg("c")) {
      const String &arg = server.arg("c");
      if (arg.length() > 0) handleCommand(arg[0]);
    }
    sendStatusJson();
  });
  server.on("/status", HTTP_GET, sendStatusJson);
  server.onNotFound([]() { server.sendHeader("Location", "/", true); server.send(302, "text/plain", ""); });
  server.begin();
}

void loopWebController() {
  server.handleClient();
}
