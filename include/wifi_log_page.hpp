#pragma once
#include <Arduino.h>

// Phone page served at http://192.168.4.1 (see wifi_log.cpp), 2026-11-29:
//   * always on top: E-STOP button and a one-line status (polls /s every 0.5 s)
//   * tab "Chạy": Run / Pause / Resume, mode Zigzag / Né vật cản (2026-12-22), run time limit
//     3 / 5 / 10 min (/c)
//   * tab "Lái tay": hold-to-drive pad; a held button repeats /d every 80 ms, release sends
//     stop; reverse = one pulse per press
//   * tab "Log": problems found in the log (in Vietnamese, with what to do), the log lines
//     around the latest problem, and the full log (/log every 0.3 s, as before: filter, hide FW,
//     pause, mark, download, clear; up to 20000 lines, last 5000 kept in the browser).
// Problem detection runs in the browser on the log lines the robot already sends.
// 2026-12-22: problems and texts reviewed with the user, checked on the floor logs 12/12..21/12
// (162 starts): sonar loss counts only after the first 5 s (67 starts were false alarms at
// power-on) and names the sonar; the MPU problems are split; an IR stop is released by Chạy /
// Tạm dừng; a dead end the robot cannot turn round in is reported.
namespace robot {
static const char kWifiLogPage[] PROGMEM = R"html(<!doctype html>
<html lang="vi"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1">
<title>Robot CV05</title>
<style>
:root{--bg:#111418;--card:#1b2027;--tx:#d7dde5;--mut:#8a95a3;--b:#2b323c;--red:#e5484d;--redbg:#3b1d1f;--redtx:#ff9b9e;--amb:#3a2e14;--ambtx:#f5c46b;--grn:#15301f;--grntx:#6fdc8c;--acc:#1f3350;--acctx:#8cc4ff}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{margin:0;background:var(--bg);color:var(--tx);font:15px system-ui,sans-serif}
.top{position:sticky;top:0;z-index:2;background:var(--bg);padding:10px 12px 8px;display:flex;flex-direction:column;gap:8px;border-bottom:1px solid var(--b)}
#es{background:var(--red);color:#fff;border:0;border-radius:14px;height:56px;font-size:19px;font-weight:600;width:100%}
#es:active{filter:brightness(.85)}
#st{border-radius:10px;padding:8px 10px;font-size:14px;background:var(--card);color:var(--mut)}
#st.g{background:var(--grn);color:var(--grntx)}#st.a{background:var(--amb);color:var(--ambtx)}#st.r{background:var(--redbg);color:var(--redtx)}
.tabs{display:grid;grid-template-columns:repeat(3,1fr);border:1px solid var(--b);border-radius:10px;overflow:hidden}
.tabs button{background:none;border:0;color:var(--mut);padding:9px 0;font-size:14px}
.tabs button.on{background:var(--acc);color:var(--acctx);font-weight:600}
.badge{display:inline-block;min-width:18px;padding:0 5px;border-radius:9px;background:var(--red);color:#fff;font-size:11px;margin-left:4px;line-height:18px}
main{padding:12px;display:flex;flex-direction:column;gap:10px}
.pane{display:none;flex-direction:column;gap:10px}.pane.on{display:flex}
.btn{background:#262d37;color:var(--tx);border:1px solid var(--b);border-radius:12px;height:50px;font-size:16px;width:100%}
.btn:active{background:#323b47}
.btn.pri{background:#e9edf2;color:#111;border:0;font-weight:600}
.row{display:grid;grid-template-columns:1fr 1fr;gap:8px}
.lbl{font-size:13px;color:var(--mut)}
.seg{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}
.seg.two{grid-template-columns:1fr 1fr}
.seg button{background:none;border:1px solid var(--b);color:var(--mut);border-radius:10px;height:42px;font-size:15px}
.seg button.on{border:2px solid var(--acctx);color:var(--acctx);font-weight:600}
.view .ctl{opacity:.4;pointer-events:none}
#vw{display:none;font-size:13px;color:var(--ambtx)}.view #vw{display:block}
#cw{display:none;font-size:13px;color:var(--ambtx)}.cal #cw{display:block}.cal .pad{opacity:.4;pointer-events:none}
.pad{display:grid;grid-template-columns:repeat(3,1fr);grid-template-rows:repeat(3,86px);gap:10px;touch-action:none;user-select:none;-webkit-user-select:none}
.pad button{background:#262d37;border:1px solid var(--b);border-radius:16px;color:var(--tx);font-size:34px;touch-action:none;user-select:none;-webkit-user-select:none}
.pad button.dn{background:var(--acc);border-color:var(--acctx);color:var(--acctx)}
.pad .mid{background:none;border:1px dashed var(--b);color:var(--mut);font-size:12px}
.note{font-size:13px;color:var(--mut);line-height:1.6}
.iss{border-radius:12px;padding:9px 11px;font-size:14px;line-height:1.45}
.iss b{display:block}.iss .t{float:right;font-size:12px;opacity:.85}.iss .fx{font-size:13px;margin-top:3px;opacity:.95}
.iss.r{background:var(--redbg);color:var(--redtx)}.iss.a{background:var(--amb);color:var(--ambtx)}.iss.g{background:var(--grn);color:var(--grntx)}
.sum{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}
.sum div{background:var(--card);border-radius:10px;text-align:center;padding:7px 0;font-size:12px;color:var(--mut)}
.sum b{display:block;font-size:18px;color:var(--tx)}
.fold{background:var(--card);border:1px solid var(--b);border-radius:10px;padding:9px 11px;font-size:14px;color:var(--mut);display:flex;justify-content:space-between}
.mono{font:12px/1.45 ui-monospace,Consolas,monospace;white-space:pre-wrap;word-break:break-all}
#near{background:var(--card);border-radius:10px;padding:8px}
#full{display:none;flex-direction:column;gap:8px}#full.on{display:flex}
.tools{display:flex;flex-wrap:wrap;gap:6px;align-items:center}
.tools button{background:#262d37;color:var(--tx);border:1px solid var(--b);border-radius:8px;padding:6px 9px;font-size:13px}
.tools input[type=search]{background:#0c0f13;color:var(--tx);border:1px solid var(--b);border-radius:8px;padding:6px 8px;width:130px}
.tools label{font-size:13px;color:var(--mut);display:flex;gap:4px;align-items:center}
#log{height:55vh;overflow:auto;background:#0c0f13;border-radius:10px;padding:6px 8px}
#log div{border-bottom:1px solid #161a20}
.z{color:#6cb6ff}.v{color:#f0a94b}.e{color:#ff6b6b;font-weight:600}.m{color:#b48cff;font-weight:600}.f{color:#9aa4b0}
</style></head><body>
<div class="top">
<button id="es">DỪNG KHẨN</button>
<div id="st">Đang kết nối…</div>
<div class="tabs"><button data-t="run" class="on">Chạy</button><button data-t="drv">Lái tay</button><button data-t="log">Log<span id="bd"></span></button></div>
</div>
<main>
<section class="pane on" id="p-run">
<div id="vw">Chỉ xem: máy khác đang điều khiển robot (dừng khẩn vẫn dùng được).</div>
<button class="btn pri ctl" data-c="run">▶ Chạy</button>
<div class="row"><button class="btn ctl" data-c="pause">⏸ Tạm dừng</button><button class="btn ctl" data-c="resume">⏭ Tiếp tục</button></div>
<div id="md"><div class="lbl">Chế độ</div>
<div class="seg two ctl"><button data-z="0">Zigzag</button><button data-z="1">Né vật cản</button></div></div>
<div id="tm"><div class="lbl">Thời gian chạy tối đa</div>
<div class="seg ctl"><button data-m="3">3 phút</button><button data-m="5">5 phút</button><button data-m="10">10 phút</button></div></div>
</section>
<section class="pane" id="p-drv">
<div id="cw">Đang hiệu chuẩn, chờ khoảng 5 giây rồi mới lái tay được.</div>
<div class="pad ctl">
<span></span><button data-d="f">▲</button><span></span>
<button data-d="l">⟲</button><button class="mid" disabled>robot</button><button data-d="r">⟳</button>
<span></span><button data-d="b">▼</button><span></span>
</div>
</section>
<section class="pane" id="p-log">
<div id="iss"></div>
<div class="sum"><div><b id="sl">–</b>làn</div><div><b id="sr">–</b>đã chạy</div><div><b id="sc">–</b>lần lùi mép</div></div>
<div id="nearw" style="display:none"><div class="lbl" id="nearl">Log quanh lỗi</div><div id="near" class="mono"></div></div>
<div class="row"><button class="btn" id="dl">⬇ Tải về</button><button class="btn" id="cp">⧉ Chép lỗi</button></div>
<div class="fold" id="fo"><span>Log đầy đủ (<span id="nl">0</span> dòng)</span><span id="fa">▼</span></div>
<div id="full">
<div class="tools"><input id="q" type="search" placeholder="Lọc (ZZ, STOP…)"><label><input id="hf" type="checkbox" checked>Ẩn FW</label><label><input id="au" type="checkbox" checked>Tự cuộn</label>
<button id="pa">⏸ Dừng cuộn</button><button id="mk">📍 Đánh dấu</button><button id="cl">🗑 Xoá log</button></div>
<div id="log" class="mono"></div>
</div>
</section>
</main>
<script>
const $=id=>document.getElementById(id),log=$('log');
let ID=0;try{ID=+sessionStorage.getItem('rid')||0;if(!ID){ID=1+Math.floor(Math.random()*4e9);sessionStorage.setItem('rid',ID)}}catch(e){ID=1+Math.floor(Math.random()*4e9)}
let S=null,sOk=0,ctl=false;
const WHY={TIME_LIMIT:'hết giờ',REGION_DONE:'đã quét hết vùng',EDGE_DONE:'đã quét hết (xuất phát từ mép)',NO_MOTION:'kẹt 3 lần',BROWNOUT:'sụt nguồn'};
const IRW={NOT_FORWARD:'đang quay/lùi/đứng yên',SHORT_PATH:'gặp mép ngay sau khi quay',STILL_NO_FLOOR:'lùi xong vẫn không thấy sàn',TOO_MANY_EDGES:'gặp mép quá nhiều lần'};
const mmss=s=>{s=Math.max(0,Math.round(s));return Math.floor(s/60)+':'+String(s%60).padStart(2,'0')};
document.querySelectorAll('.tabs button').forEach(b=>b.onclick=()=>{document.querySelectorAll('.tabs button').forEach(x=>x.classList.toggle('on',x===b));
document.querySelectorAll('.pane').forEach(p=>p.classList.toggle('on',p.id==='p-'+b.dataset.t));if(b.dataset.t==='log')render()});
function status(){const st=$('st');let c='',t;
if(!S||Date.now()-sOk>2500){t='Mất kết nối – kiểm tra WiFi Robot Hutbui'}
else if(S.held==1){c='r';t='Đã dừng hẳn · IR: '+(IRW[S.irWhy]||S.irWhy)+(S.irWhy=='STILL_NO_FLOOR'?' · cần reset':S.irOk?' · bấm Chạy để đi lại':' · đặt xuống sàn, chờ 2 giây')}
else if(S.held==2){c='r';t='Đã dừng hẳn · lỗi điều khiển · cần reset'}
else if(S.brownout){c='a';t='Sụt nguồn · sạc/kiểm tra pin rồi tắt/bật nguồn'}
else if(S.mode=='ESTOP'){c='r';t='Dừng khẩn · '+(S.irWait?'chưa thấy sàn, đặt robot xuống':'bấm Chạy để đi lại')}
else if(S.mode=='PAUSED'){c='a';t='Tạm dừng'+(S.irWait?' · chưa thấy sàn, đặt robot xuống':S.driving?' · đang lái tay':S.newmode?' · đã chọn '+(S.avoid?'né vật cản':'zigzag')+', bấm Chạy':S.cal?' · đang hiệu chuẩn':'')}
else if(S.phase=='DONE'){t='Xong · '+(WHY[S.why]||S.why||'dừng')}
else if(S.phase=='BOOT'){t='Đang khởi động (đứng yên ~5 giây)…'}
else{c='g';t='Đang chạy'+(S.zigzag&&S.phase!='REACTIVE_ONLY'&&S.phase!='REACTIVE'?' · làn '+S.lanes:S.zigzag&&!S.avoid?' (né vật cản vì MPU6050 lỗi)':' (né vật cản)')+(S.limit?' · còn '+mmss(S.limit-S.run):'')}
st.className=c;st.textContent=t;
if(S){document.body.classList.toggle('view',!S.ctl);document.body.classList.toggle('cal',!!S.cal);$('tm').style.display=$('md').style.display=S.zigzag?'':'none';
document.querySelectorAll('.seg button').forEach(b=>b.classList.toggle('on',b.dataset.z!==undefined?+b.dataset.z===S.avoid:+b.dataset.m===S.min));
$('sl').textContent=S.zigzag&&S.phase!='REACTIVE_ONLY'?S.lanes:'–';$('sr').textContent=mmss(S.run);$('sc').textContent=S.cliffs}}
async function getS(u){try{const c=new AbortController(),tm=setTimeout(()=>c.abort(),2000);const r=await fetch(u,{cache:'no-store',signal:c.signal});clearTimeout(tm);S=await r.json();sOk=Date.now();ctl=!!S.ctl}catch(e){}status()}
function poll(){getS('/s?id='+ID).finally(()=>setTimeout(poll,500))}
const cmd=(c,v)=>getS('/c?id='+ID+'&c='+c+(v?'&v='+v:''));
$('es').onclick=()=>{stopDrive();cmd('estop')};
document.querySelectorAll('[data-c]').forEach(b=>b.onclick=()=>cmd(b.dataset.c));
document.querySelectorAll('[data-m]').forEach(b=>b.onclick=()=>cmd('time',b.dataset.m));
document.querySelectorAll('[data-z]').forEach(b=>b.onclick=()=>cmd('mode',b.dataset.z));
let dm='',dt=0,press=0,dbtn=null;
const dsend=m=>fetch('/d?id='+ID+'&m='+m+'&n='+press,{cache:'no-store'}).catch(()=>{});
function stopDrive(){if(dt){clearInterval(dt);dt=0}if(dbtn)dbtn.classList.remove('dn');dbtn=null;if(dm){dm='';dsend('s')}}
document.querySelectorAll('.pad [data-d]').forEach(b=>{
b.onpointerdown=e=>{e.preventDefault();stopDrive();const m=b.dataset.d;dbtn=b;b.classList.add('dn');
if(m==='b'){press++;dsend('b');return}dm=m;dsend(m);dt=setInterval(()=>dsend(m),80)};
['pointerup','pointercancel','pointerleave'].forEach(ev=>b.addEventListener(ev,stopDrive));
b.oncontextmenu=e=>e.preventDefault()});
document.addEventListener('visibilitychange',()=>{if(document.hidden)stopDrive()});
window.addEventListener('blur',stopDrive);
const MAX=20000,SHOW=2500,SAVE=5000,KEY='robotcv05-log';
let lines=[],total=0,part='',next='0',boot='',paused=false,dirty=false,gen=0,full=false;
const now=()=>new Date().toLocaleTimeString('vi-VN');
let A;function resetA(){A={t:0,list:{},rise:{L:0,C:0,R:0},avoid:false,stall:0,trouble:0,turnFail:0,imuRe:0,ut:0,utFail:0,last:-1,lastAt:0,lastLevel:''}}resetA();
function add(key,level,title,fix,abs,move){const o=A.list[key];
if(o){o.title=title;o.fix=fix;if(!move)return;o.at=A.t;o.abs=abs}else A.list[key]={level,title,fix,at:A.t,abs};
if(level==='r'||A.lastLevel!=='r'){A.last=abs;A.lastAt=A.t;A.lastLevel=level}}
function scan(l,abs){const tm=/\bt=(\d+)/.exec(l);if(tm)A.t=+tm[1];let m;
if(l.startsWith('BOOT RESET=')){resetA();const r=l.slice(11).trim();
if(r==='BROWNOUT')add('bo','a','Robot vừa khởi động lại vì sụt nguồn','Sạc cân bằng pin, siết dây nguồn L298N; tắt/bật nguồn để chạy lại.',abs);
else if(/PANIC|WDT/.test(r))add('crash','r','Robot khởi động lại vì lỗi chương trình ('+r+')','Bấm Tải về và gửi log để kiểm tra.',abs);return}
if(l.startsWith('REMOTE ')){if(l.startsWith('REMOTE UNLOCK'))delete A.list.ir;
if((m=/^REMOTE MODE (\w+)/.exec(l))){A.avoid=m[1]==='avoid';if(A.avoid)delete A.list.imu}return}
if((m=/IR_HELD why=(\w+)/.exec(l))){const w=m[1],go=', chờ 2 giây rồi bấm Chạy để đi lại (hoặc Tạm dừng để chỉ mở khoá).',fx={NOT_FORWARD:'Robot bị nhấc lên? Đặt xuống sàn'+go+' Nếu không nhấc, kiểm tra dây IR GPIO16.',SHORT_PATH:'Đưa robot ra xa mép'+go,STILL_NO_FLOOR:'Có thể dây IR tuột hoặc robot bị nhấc lên. Kiểm tra dây GPIO16 rồi reset.',TOO_MANY_EDGES:'Robot bị mép vây quanh: đưa ra chỗ rộng'+go};
add('ir','r','IR dừng hẳn: '+(IRW[w]||w),fx[w]||'Kiểm tra cảm biến IR rồi reset.',abs);return}
if(/CONTROL_TIMEOUT/.test(l))add('ct','r','Lệnh động cơ bị treo (CONTROL_TIMEOUT)','Lỗi phần mềm: bấm Tải về, gửi log; reset để chạy tiếp.',abs);
if(/SENSOR=FAULT_HELD/.test(l)&&/STOP=SENSOR_(WAIT|FAULT)/.test(l))add('sf','a','Siêu âm chưa đọc ổn định, robot đang thử lại','Kiểm tra vật che trước siêu âm, dây và nguồn 5V. Không cần reset.',abs);
if(A.t>5000&&(m=/CHANNEL=(\w) RANGE=NO_RISE/.exec(l))){A.rise[m[1]]++;const r=A.rise,n=r.L+r.C+r.R;
if(n>=3)add('rise','a','Siêu âm '+[['L','trái'],['C','giữa'],['R','phải']].filter(x=>r[x[0]]).map(x=>x[1]).join(', ')+' mất tín hiệu '+n+' lần','Thường do nhiễu động cơ hoặc pin yếu: kiểm tra dây của siêu âm đó, tụ chống nhiễu, pin.',abs,1)}
if(/why=AVOID_MODE/.test(l))A.avoid=true;
if((m=/YAW=(\?CAL_FAIL|\?LOST|\?MISSING|-?\d)/.exec(l))){if(m[1][0]!=='?')delete A.list.imu;
else if(!A.avoid){const w=m[1].slice(1),tail=': robot chỉ né vật cản, không zigzag';
if(w==='CAL_FAIL')add('imu','a','Hiệu chuẩn MPU6050 hỏng'+tail,'Đặt robot đứng yên trên sàn rồi bấm Chạy để hiệu chuẩn lại. Không chạm vào robot trong khoảng 10 giây đó.',abs);
else if(w==='LOST')add('imu','a','Mất MPU6050 giữa chừng'+tail,'Đặt robot đứng yên rồi bấm Chạy để thử lại. Nếu vẫn lỗi: tắt nguồn, cắm chặt dây SDA 17 / SCL 18.',abs);
else add('imu','a','Không thấy MPU6050'+tail,'Kiểm tra dây SDA 17 / SCL 18 và nguồn MPU6050, rồi tắt/bật nguồn.',abs)}}
if(l.startsWith('ZZ')){
if((m=/ imuRe=(\d+)/.exec(l))&&+m[1]>A.imuRe){A.imuRe=+m[1];add('imure','a','Bus MPU phải khởi động lại '+A.imuRe+' lần','Dây I2C lỏng hoặc nhiễu: siết dây SDA 17 / SCL 18.',abs,1)}
if((m=/ stall=(\d+)/.exec(l))&&+m[1]>A.stall){A.stall=+m[1];add('stall','a','Kẹt bánh '+A.stall+' lần (NO_MOTION)','Vướng dây/thảm, pin yếu hoặc dây động cơ lỏng.',abs,1)}
if((m=/ trouble=(\d+)/.exec(l))){const n=+m[1];if(n>A.trouble&&/why=TURN_FAILED/.test(l)){A.turnFail++;add('turn','a','Quay bị kẹt '+A.turnFail+' lần','Kiểm tra bánh tự do có xoay được không, vật vướng dưới bánh, pin.',abs,1)}A.trouble=Math.max(A.trouble,n)}
if((m=/ uturn=\d+\/(\d+)/.exec(l))&&+m[1]>A.ut&&/why=UTURN_(BLOCKED|STEPS)/.test(l)){A.ut=+m[1];A.utFail++;if(A.utFail>=2)add('dead','a','Kẹt trong ngõ hẹp: quay đầu không được '+A.utFail+' lần','Bấm Tạm dừng, rồi lái tay đưa robot ra chỗ rộng hơn.',abs,1)}}}
function issues(){const L=Object.values(A.list).sort((a,b)=>(a.level==='r'?0:1)-(b.level==='r'?0:1)||b.at-a.at),box=$('iss');box.textContent='';
if(!L.length){const d=document.createElement('div');d.className='iss g';d.innerHTML='<b>✓ Không có lỗi</b>';box.appendChild(d)}
L.forEach(o=>{const d=document.createElement('div');d.className='iss '+o.level;const b=document.createElement('b');b.textContent=o.title;
const t=document.createElement('span');t.className='t';t.textContent=mmss(o.at/1000);b.prepend(t);const f=document.createElement('div');f.className='fx';f.textContent=o.fix;d.append(b,f);box.appendChild(d)});
$('bd').innerHTML=L.length?'<span class="badge">'+L.length+'</span>':'';
const w=$('nearw');if(L.length&&A.last>=0){const first=total-lines.length,i=A.last-first;w.style.display='';
$('nearl').textContent='Log quanh lỗi ('+mmss(A.lastAt/1000)+')';
const near=$('near');near.textContent='';lines.slice(Math.max(0,i-6),Math.max(0,i+4)).forEach(l=>near.appendChild(row(l)))}else w.style.display='none'}
function cls(l){if(l.startsWith('---'))return'm';if(/IR_HELD|CONTROL_TIMEOUT|SENSOR_FAULT|BROWNOUT|PANIC|WDT/.test(l))return'e';if(l.startsWith('ZZ')||l.startsWith('CLIFF')||l.startsWith('REMOTE'))return/why=|DONE|CLIFF|ESTOP/.test(l)?'v':'z';
if(l.startsWith('EVENT'))return/FAULT|NO FLOOR/.test(l)?'e':'v';if(l.startsWith('BOOT'))return'm';return l.startsWith('FW=')||l.startsWith('EVENT FW=')?'f':''}
function ok(l){if($('hf').checked&&/^(EVENT )?FW=/.test(l))return false;const q=$('q').value.trim().toLowerCase();return!q||l.toLowerCase().includes(q)}
function row(l){const d=document.createElement('div');d.textContent=l;d.className=cls(l);return d}
function bottom(){if($('au').checked)log.scrollTop=log.scrollHeight}
function render(){issues();$('nl').textContent=lines.length;if(!full)return;log.textContent='';const f=document.createDocumentFragment();lines.filter(ok).slice(-SHOW).forEach(l=>f.appendChild(row(l)));log.appendChild(f);bottom()}
let iDirty=false;
function push(l){lines.push(l);total++;scan(l,total-1);iDirty=true;if(lines.length>MAX)lines.splice(0,lines.length-MAX);dirty=true;
if(full&&!paused&&ok(l)){log.appendChild(row(l));while(log.childElementCount>SHOW)log.firstChild.remove()}}
try{const s=JSON.parse(localStorage.getItem(KEY)||'null');if(s){next=s.next||'0';boot=s.boot||'';part=s.part||'';(s.lines||[]).forEach(push)}}catch(e){}
async function pollLog(){let delay=300;const g=gen;
try{const c=new AbortController(),t=setTimeout(()=>c.abort(),3000);
const r=await fetch('/log?from='+next,{cache:'no-store',signal:c.signal});const txt=await r.text();clearTimeout(t);
const b=r.headers.get('X-Boot'),n=r.headers.get('X-Next'),gap=r.headers.get('X-Gap')==='1';
if(g!==gen){}
else if(boot&&b!==boot){part='';next='0';boot=b;push('--- ROBOT KHỞI ĐỘNG LẠI ('+now()+') ---');delay=0}
else{if(gap&&next!=='0')push('--- mất một đoạn log (robot chỉ giữ ~80 s gần nhất) ---');
boot=b;next=n;if(txt){const p=(part+txt).split('\n');part=p.pop();p.forEach(l=>push(l.replace(/\r$/,'')));bottom();if(txt.length>=4096)delay=20}}
}catch(e){delay=1000}
setTimeout(pollLog,delay)}
setInterval(()=>{if(iDirty){iDirty=false;issues();$('nl').textContent=lines.length}},700);
function save(){if(!dirty)return;dirty=false;try{localStorage.setItem(KEY,JSON.stringify({boot,next,part,lines:lines.slice(-SAVE)}))}catch(e){}}
setInterval(save,2000);
$('fo').onclick=()=>{full=!full;$('full').classList.toggle('on',full);$('fa').textContent=full?'▲':'▼';render()};
$('pa').onclick=()=>{paused=!paused;$('pa').textContent=paused?'▶ Tiếp tục cuộn':'⏸ Dừng cuộn';if(!paused)render()};
$('mk').onclick=()=>{const t=prompt('Ghi chú cho mốc này (ví dụ: đặt vật cản bên trái):','');if(t===null)return;push('--- MỐC '+now()+(t?': '+t:'')+' ---');bottom()};
$('dl').onclick=()=>{const d=new Date(),z=n=>String(n).padStart(2,'0');
const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([lines.join('\n')+'\n'],{type:'text/plain'}));
a.download='robot-log-'+d.getFullYear()+z(d.getMonth()+1)+z(d.getDate())+'-'+z(d.getHours())+z(d.getMinutes())+z(d.getSeconds())+'.txt';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),5000)};
$('cp').onclick=()=>{const L=Object.values(A.list);let t=L.length?L.map(o=>'['+mmss(o.at/1000)+'] '+o.title+' – '+o.fix).join('\n'):'Không có lỗi';
t+='\n\n'+$('near').innerText;const ta=document.createElement('textarea');ta.value=t;document.body.appendChild(ta);ta.select();
let okc=false;try{okc=document.execCommand('copy')}catch(e){}ta.remove();alert(okc?'Đã chép lỗi.':'Không chép được: hãy bấm Tải về.')};
$('cl').onclick=async()=>{if(!confirm('Xoá toàn bộ log trên trang này và log robot đang giữ?\nNên bấm "Tải về" trước nếu cần giữ lại.'))return;
gen++;lines=[];total=0;part='';resetA();dirty=true;render();
try{const r=await fetch('/clear',{method:'POST'});const n=r.headers.get('X-Next');if(n)next=n}catch(e){}
gen++;save()};
$('q').oninput=render;$('hf').onchange=render;
log.onscroll=()=>{const atEnd=log.scrollHeight-log.scrollTop-log.clientHeight<30;if($('au').checked!==atEnd&&!paused)$('au').checked=atEnd};
setInterval(status,1000);render();poll();pollLog();
</script></body></html>)html";
}  // namespace robot
