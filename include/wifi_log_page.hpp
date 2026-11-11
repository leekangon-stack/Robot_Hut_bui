#pragma once
#include <Arduino.h>

// Log page served at http://192.168.4.1 (see wifi_log.cpp).
// The browser asks /log?from=<seq> every 0.3 s and keeps up to 20000 lines itself
// (last 5000 also saved in the browser, so a reload or a phone screen lock loses nothing).
namespace robot {
static const char kWifiLogPage[] PROGMEM = R"html(<!doctype html>
<html lang="vi"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Robot CV05 log</title>
<style>
:root{--bg:#111418;--bar:#1b2027;--tx:#d7dde5;--mut:#7d8896;--b:#2b323c;--z:#6cb6ff;--v:#f0a94b;--e:#ff6b6b;--m:#b48cff;--ok:#3fb950}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--tx);font:14px system-ui,sans-serif;height:100vh;display:flex;flex-direction:column}
header{background:var(--bar);border-bottom:1px solid var(--b);padding:8px 12px;display:flex;flex-wrap:wrap;gap:8px;align-items:center}
h1{font-size:15px;margin:0 8px 0 0}
#st{display:flex;align-items:center;gap:6px;color:var(--mut);font-size:13px;margin-right:auto}
#dot{width:10px;height:10px;border-radius:50%;background:var(--e)}
#dot.on{background:var(--ok)}
button{background:#262d37;color:var(--tx);border:1px solid var(--b);border-radius:6px;padding:6px 10px;font-size:13px;cursor:pointer}
button:hover{background:#303845}
button.warn{border-color:#6b2f2f}
input[type=search]{background:#0c0f13;color:var(--tx);border:1px solid var(--b);border-radius:6px;padding:6px 8px;width:150px}
label{font-size:13px;color:var(--mut);display:flex;gap:4px;align-items:center}
#log{flex:1;overflow:auto;padding:6px 12px;font:12px/1.45 ui-monospace,Consolas,monospace;white-space:pre-wrap;word-break:break-all}
#log div{border-bottom:1px solid #161a20}
.z{color:var(--z)}.v{color:var(--v)}.e{color:var(--e);font-weight:600}.m{color:var(--m);font-weight:600}.f{color:#aab4c0}
</style></head><body>
<header>
<h1>Robot CV05</h1>
<div id="st"><span id="dot"></span><span id="stt">Đang kết nối…</span></div>
<input id="q" type="search" placeholder="Lọc (ZZ, EVENT, STOP…)">
<label><input id="hf" type="checkbox">Ẩn FW</label>
<label><input id="au" type="checkbox" checked>Tự cuộn</label>
<button id="pa">⏸ Tạm dừng</button>
<button id="mk">📍 Đánh dấu</button>
<button id="dl">⬇ Tải về</button>
<button id="cl" class="warn">🗑 Xoá log</button>
</header>
<div id="log"></div>
<script>
const MAX=20000,SHOW=3000,SAVE=5000,KEY='robotcv05-log';
const $=id=>document.getElementById(id),log=$('log');
let lines=[],part='',next='0',boot='',paused=false,dirty=false,gen=0,lastOk=0;
try{const s=JSON.parse(localStorage.getItem(KEY)||'null');if(s){lines=s.lines||[];next=s.next||'0';boot=s.boot||'';part=s.part||''}}catch(e){}
const now=()=>new Date().toLocaleTimeString('vi-VN');
function cls(l){if(l.startsWith('---'))return'm';if(l.startsWith('ZZ'))return/why=|DONE|FALLBACK/.test(l)?'v':'z';
if(l.startsWith('EVENT'))return/FAULT|NO_FLOOR|IR=1 /.test(l)?'e':'v';if(l.startsWith('BOOT'))return/BROWNOUT|PANIC|WDT|UNKNOWN/.test(l)?'e':'m';if(/DROP|FAIL|FAULT/.test(l))return'e';return l.startsWith('FW=')?'f':''}
function ok(l){if($('hf').checked&&l.startsWith('FW='))return false;const q=$('q').value.trim().toLowerCase();return!q||l.toLowerCase().includes(q)}
function row(l){const d=document.createElement('div');d.textContent=l;d.className=cls(l);return d}
function bottom(){if($('au').checked)log.scrollTop=log.scrollHeight}
function render(){log.textContent='';const f=document.createDocumentFragment();lines.filter(ok).slice(-SHOW).forEach(l=>f.appendChild(row(l)));log.appendChild(f);bottom();stat()}
function push(l){lines.push(l);if(lines.length>MAX)lines.splice(0,lines.length-MAX);dirty=true;
if(!paused&&ok(l)){log.appendChild(row(l));while(log.childElementCount>SHOW)log.firstChild.remove()}}
function stat(){const on=Date.now()-lastOk<2500;$('dot').className=on?'on':'';
$('stt').textContent=(on?'Đã kết nối':'Mất kết nối – kiểm tra WiFi Robot-CV05')+' · '+lines.length+' dòng'+(paused?' · ĐANG TẠM DỪNG':'')}
async function poll(){let delay=300;const g=gen;
try{const c=new AbortController(),t=setTimeout(()=>c.abort(),3000);
const r=await fetch('/log?from='+next,{cache:'no-store',signal:c.signal});const txt=await r.text();clearTimeout(t);
const b=r.headers.get('X-Boot'),n=r.headers.get('X-Next'),gap=r.headers.get('X-Gap')==='1';
lastOk=Date.now();
if(g!==gen){}
else if(boot&&b!==boot){part='';next='0';boot=b;push('--- ROBOT KHỞI ĐỘNG LẠI ('+now()+') ---');delay=0}
else{if(gap&&next!=='0')push('--- mất một đoạn log (robot chỉ giữ ~80 s gần nhất) ---');
boot=b;next=n;if(txt){const p=(part+txt).split('\n');part=p.pop();p.forEach(l=>push(l.replace(/\r$/,'')));bottom();if(txt.length>=4096)delay=20}}
}catch(e){delay=1000}
stat();setTimeout(poll,delay)}
function save(){if(!dirty)return;dirty=false;try{localStorage.setItem(KEY,JSON.stringify({boot,next,part,lines:lines.slice(-SAVE)}))}catch(e){}}
setInterval(save,2000);setInterval(stat,1000);
$('pa').onclick=()=>{paused=!paused;$('pa').textContent=paused?'▶ Tiếp tục':'⏸ Tạm dừng';if(!paused)render();stat()};
$('mk').onclick=()=>{const t=prompt('Ghi chú cho mốc này (ví dụ: đặt vật cản bên trái):','');if(t===null)return;push('--- MỐC '+now()+(t?': '+t:'')+' ---');bottom()};
$('dl').onclick=()=>{const d=new Date(),z=n=>String(n).padStart(2,'0');
const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([lines.join('\n')+'\n'],{type:'text/plain'}));
a.download='robot-log-'+d.getFullYear()+z(d.getMonth()+1)+z(d.getDate())+'-'+z(d.getHours())+z(d.getMinutes())+z(d.getSeconds())+'.txt';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),5000)};
$('cl').onclick=async()=>{if(!confirm('Xoá toàn bộ log trên trang này và log robot đang giữ?\nNên bấm "Tải về" trước nếu cần giữ lại.'))return;
gen++;lines=[];part='';dirty=true;render();
try{const r=await fetch('/clear',{method:'POST'});const n=r.headers.get('X-Next');if(n)next=n}catch(e){}
gen++;save()};
$('q').oninput=render;$('hf').onchange=render;
log.onscroll=()=>{const atEnd=log.scrollHeight-log.scrollTop-log.clientHeight<30;if($('au').checked!==atEnd&&!paused)$('au').checked=atEnd};
render();poll();
</script></body></html>)html";
}  // namespace robot
