"use strict";
const $ = id => document.getElementById(id);
const $$ = sel => [...document.querySelectorAll(sel)];
const show = (id, value) => $(id).textContent = value;
const num = (x, d=2) => Number.isFinite(x) ? x.toFixed(d) : "—";
const teal="#57e1d4", amber="#f6b664", blue="#79baff", muted="#819bad";
let socket, state, received=-Infinity, manual=false, pending=false, paused=null;
let seconds=10, cursor=null, raf=0, display3;
function send(action, more={}) {
  if(socket?.readyState===1 && state) {
    socket.send(JSON.stringify({action, stamp:state.stamp,...more}));
  }
}
function connect() {
  socket=new WebSocket("ws://"+location.host+"/control");
  socket.onclose=()=>{
    received=-Infinity;
    update();
    setTimeout(connect,1200);
  };
  socket.onmessage=e=>{
    state=JSON.parse(e.data);
    received=performance.now();
    update();
    record(state);
  };
}
const axes=[0,0,0,0], pads=["left","right"];
const held=new Map();
function values(){
  const pct=i=>Math.round(axes[i]*Number($("gain").value))+"%";
  show("leftValue","요 "+pct(3)+"  ·  상하 "+pct(2));
  show("rightValue","좌우 "+pct(1)+"  ·  전후 "+pct(0));
}
function transmit() {
  if(manual)send("sticks",{axes:axes.map(v=>Math.max(-1,Math.min(1,v*Number($("gain").value)/100)))});
}
function center(id){
  const el=$(id), pointer=held.get(id);
  held.delete(id);
  if(pointer!==undefined && el.hasPointerCapture(pointer))el.releasePointerCapture(pointer);
  el.firstElementChild.style.transform="translate(-50%,-50%)";
  if(id==="left")axes[2]=axes[3]=0;
  else axes[0]=axes[1]=0;
  values();
}
function neutral(){
  pads.forEach(center);
  transmit();
}
function stop(){
  neutral();
  send("Stop");
}
function deactivate(){
  if(manual || (state?.mine && state?.manual) || pending)stop();
}
for(const id of pads){
  const el=$(id);
  function move(e){
    if(!manual || held.get(id)!==e.pointerId)return;
    const r=el.getBoundingClientRect(), radius=r.width*.385;
    let x=(e.clientX-r.left-r.width/2)/radius, y=(r.top+r.height/2-e.clientY)/radius;
    const norm=Math.max(1,Math.hypot(x,y));
    x/=norm;y/=norm;
    const axis=v=>Math.sign(v)*Math.max(0,(Math.abs(v)-.055)/.945);
    if(id==="left"){axes[2]=axis(y);axes[3]=axis(x)}
    else {axes[0]=axis(y);axes[1]=axis(x)}
    el.firstElementChild.style.transform="translate(-50%,-50%) translate("+x*radius+"px,"+(-y*radius)+"px)";
    values();
  }
  el.onpointerdown=e=>{
    if(!manual || held.has(id) || e.button!==0)return;
    e.preventDefault();
    el.setPointerCapture(e.pointerId);
    held.set(id,e.pointerId);
    move(e);transmit();
  };
  el.onpointermove=move;
  el.onpointerup=el.onpointercancel=el.onlostpointercapture=e=>{
    if(held.get(id)===e.pointerId){center(id);transmit()}
  };
  el.oncontextmenu=e=>e.preventDefault();
}
$("gain").oninput=()=>{show("gainValue",$("gain").value+"%");values()};
$("arm").onclick=()=>{
  if(manual){neutral();return}
  pending=true;send("Manual");
};
$("stop").onclick=$("stopTest").onclick=stop;
document.addEventListener("keydown",e=>{if(e.key==="Escape")stop()});
window.addEventListener("pagehide",deactivate);
window.addEventListener("blur",()=>{
  neutral();
  // Clicking the embedded 3D orbit view focuses its child document.
  setTimeout(()=>{if(!document.hasFocus())deactivate()},0);
});
document.addEventListener("visibilitychange",()=>{if(document.hidden)deactivate()});
setInterval(()=>{
  const gap=performance.now()-received;
  if(gap>250 && manual) neutral();
  if(gap>500)update();
  else if(manual && !document.hidden)transmit();
},50);
const moves={"Forward":"전진","Reverse":"후진","Left":"좌측","Right":"우측","Up":"상승","Down":"하강",
             "Yaw L":"요 왼쪽","Yaw R":"요 오른쪽","Roll L":"롤 왼쪽","Roll R":"롤 오른쪽"};
for(const [id,label] of Object.entries(moves)){
  const b=document.createElement("button");b.textContent=label;b.disabled=true;
  b.onclick=()=>send(id);$("moves").append(b);
}
$("all").onclick=()=>send("Test all");
function testTab(test){
  $("manual").hidden=test;$("auto").hidden=!test;
  $("manualTab").classList.toggle("selected",!test);
  $("testTab").classList.toggle("selected",test);
}
$("manualTab").onclick=()=>testTab(false);
$("testTab").onclick=()=>testTab(true);
function switchView(is3D){
  if(is3D===display3)return;
  display3=is3D;
  $("view3").classList.toggle("selected",is3D);$("view2").classList.toggle("selected",!is3D);
  $("views").hidden=!is3D;$("gauges").hidden=is3D;$("flatLabel").hidden=is3D;
  $("loading").hidden=!is3D;
  if(is3D){
    const frame=document.createElement("iframe");
    frame.title="Viser · BlueROV2";frame.src="/scene?hideViserLogo&darkMode";
    frame.addEventListener("load",()=>{
      frame.contentWindow.addEventListener("keydown",e=>{if(e.key==="Escape")stop()});
    });
    $("scene").append(frame);
  }else{
    $("scene").querySelector("iframe")?.remove();
  }
  localStorage.setItem("uuv-view",is3D?"3":"2");drawSoon();
}
$("view3").onclick=()=>switchView(true);
$("view2").onclick=()=>switchView(false);
$$("[data-camera]").forEach(b=>b.onclick=()=>send(b.dataset.camera));
$("trail").onclick=()=>send("trail",{value:!state?.trail});

const rows=["앞 우","앞 좌","뒤 우","뒤 좌","수직 우","수직 좌"].map((label,i)=>{
  const row=document.createElement("div");row.className="row";
  row.innerHTML="<span>T"+(i+1)+"<em>"+label+"</em></span><span class='track'><i></i></span><span>—</span><span>—</span>";
  row.title=["전방 우측","전방 좌측","후방 우측","후방 좌측","수직 우측","수직 좌측"][i];
  $("rows").append(row);return row;
});
function chip(id,word,tone=""){
  $(id).className="chip "+tone;show(id,word);
}
const controls=$$("#moves button,#all");
function update(){
  const fresh=performance.now()-received<500;
  const s=fresh?state:{};
  const ok=!!s.online, armed=s.armed, ready=ok && s.enabled && s.phase==="Ready" && armed===false;
  if(s.mine || !ok || s.phase==="Ready")pending=false;
  const active=ok && s.mine && s.phase==="Manual" && armed;
  if(manual && !active)neutral();
  manual=!!active;
  $("manual").classList.toggle("active",manual);
  $("arm").disabled=!ready&&!manual;
  show("arm",manual?"스틱 중앙 복귀":s.phase==="Arming"?"시동 확인 중…":"조종 시작");
  show("hint",!ok?"연결 대기 중":manual?"스틱을 놓으면 중립 · 30초 미입력 시 해제":
    s.phase==="Arming"?"ArduSub 응답 대기":s.phase==="Disarming"?"시동 해제 확인 중":
    !ready&&!s.mine?"다른 화면에서 조종 중":"시작 후 스틱을 드래그하세요");
  $("testTab").disabled=!ready&&!!s.manual;
  $("manualTab").disabled=!ready&&!s.manual&&ok;
  controls.forEach(b=>b.disabled=!ready);
  for(const id of ["stop","stopTest"])$(id).disabled=!fresh||(!armed&&s.phase!=="Arming"&&s.phase!=="Manual");
  if(ok&&!ready)testTab(!s.manual);
  show("testStatus",s.status==="Choose a pulse or run all axes"?"시험 방향을 선택하세요":s.status||"—");
  const r=s.result;
  show("lastResult",r?(r.passed?"통과 ":"확인 필요 ")+moves[r.motion]+" "+num(r.delta,3)+" "+r.unit:"각 방향별 단독 시험 가능");
  const count=s.sensor_seq?.filter(v=>v!=null).length||0;
  chip("armStatus",!ok?"오프라인":armed?"시동 켜짐":s.phase==="Warmup"?"초기화 중":"시동 꺼짐",armed?"warn":"");
  chip("link",ok?"Zenoh "+count+"/4":"연결 대기",ok&&count===4?"good":"warn");
  show("engine",s.engine==="newton"?"Newton CPU":"MuJoCo");
  show("time",s.sim!=null?new Date(s.sim/1e6).toISOString().substring(11,19):"--:--:--");
  show("rtf","RTF "+num(s.rtf,3));
  show("speed",s.frd?num(Math.hypot(...s.frd),3):"—");
  show("pressure",s.pressure==null?"—":num(s.pressure/1000));show("alt",num(s.alt));show("yaw",num(-s.gyro?.[2]*180/Math.PI,1));
  show("power",s.power==null?"—":num(s.power,1)+" W");
  show("battery",s.volts==null?"—":num(s.volts,1)+" V  ·  "+num(s.amps,2)+" A");
  show("sonar","Ping360  "+num(s.ping,1)+"°");
  const peak=Math.max(...(s.force||[]).map(Math.abs));
  const scale=peak<=6?6:peak<=15?15:Math.max(60,Math.ceil(peak));
  show("negative","−"+scale+" N");show("positive","+"+scale+" N");
  rows.forEach((row,i)=>{
    const f=s.force?.[i], width=Math.min(Math.abs(f||0)/scale*50,50);
    const bar=row.querySelector("i"),tone=!f?muted:f<0?amber:teal;
    bar.style.left=(f<0?50-width:50)+"%";bar.style.width=width+"%";bar.style.color=tone;
    row.children[2].style.color=tone;row.children[2].textContent=num(f);
    row.children[3].textContent=s.pwm?.[i]??"—";
  });
  $$("[data-camera]").forEach(b=>b.classList.toggle("selected",s.view===b.dataset.camera));
  $("trail").setAttribute("aria-pressed",String(!!s.trail));
  drawSoon();
}
const charts=[
  ["DVL",2,teal,[["전진","m/s",s=>s.frd?.[0]],["우측","m/s",s=>s.frd?.[1]],["하강","m/s",s=>s.frd?.[2]],["고도","m",s=>s.alt]]],
  ["IMU",0,blue,[["요","°/s",s=>-s.gyro?.[2]*180/Math.PI],["롤","°/s",s=>s.gyro?.[0]*180/Math.PI],["피치","°/s",s=>-s.gyro?.[1]*180/Math.PI],
    ...["X","Y","Z"].map((k,i)=>["가속도 "+k,"m/s²",s=>s.accel?.[i]])]],
  ["Bar30",1,amber,[["절대 압력","kPa",s=>s.pressure==null?null:s.pressure/1000]]]
].map(([name,index,color,signals])=>{
  const div=document.createElement("div");div.className="chart";
  div.innerHTML="<div class='chartHead'><span>"+name+"</span><select aria-label='"+name+" 신호'></select><small></small><b></b></div><div class='plot'><canvas></canvas></div>";
  const select=div.querySelector("select");
  signals.forEach(([text])=>select.add(new Option(text)));
  select.onchange=drawSoon;
  if(signals.length===1)select.disabled=true;
  const box=div.querySelector(".plot");
  box.onpointermove=e=>{const r=box.getBoundingClientRect();cursor=Math.min(1,Math.max(0,(e.clientX-r.left)/(r.width-54)));drawSoon()};
  box.onpointerleave=()=>{cursor=null;drawSoon()};
  $("chartList").append(div);
  return {name,index,color,signals,select,canvas:div.querySelector("canvas"),rate:div.querySelector("small"),value:div.querySelector("b"),samples:[],last:null};
});
function record(s){
  if(s.sim==null)return;
  const t=s.sim/1e9;
  for(const chart of charts){
    const i=chart.index, ts=s.capture[i];
    if(chart.last>t+.01){chart.samples.length=0;chart.last=null;paused=null}
    if(i===0){
      for(const [time,gyro,accel] of s.imu_batch){
        if(chart.last!==null && time<=chart.last)continue;
        chart.samples.push([time,...chart.signals.map(a=>a[2]({gyro,accel}))]);
        chart.last=time;
      }
    }else if(ts!=null && chart.last!==ts){
      chart.samples.push([ts,...chart.signals.map(a=>a[2](s))]);chart.last=ts;
    }
    while(chart.samples[0]?.[0]<t-61)chart.samples.shift();
  }
}
function freeze(){
  paused=paused?null:{t:state?.sim/1e9,data:charts.map(c=>c.samples.slice())};
  show("freeze",paused?"▶":"Ⅱ");
  $("freeze").classList.toggle("selected",!!paused);
  $("freeze").title=paused?"그래프 재개":"그래프 일시 정지";
  $("freeze").setAttribute("aria-label",$("freeze").title);
  drawSoon();
}
$("freeze").onclick=freeze;
$$("#period button").forEach(btn=>btn.onclick=()=>{
  seconds=parseInt(btn.textContent);
  $$("#period button").forEach(b=>b.classList.toggle("selected",b===btn));
  drawSoon();
});
function context(canvas){
  const w=canvas.clientWidth,h=canvas.clientHeight,d=Math.min(2,devicePixelRatio);
  if(canvas.width!==Math.round(w*d)||canvas.height!==Math.round(h*d)){
    canvas.width=Math.round(w*d);canvas.height=Math.round(h*d);
  }
  const c=canvas.getContext("2d");c.setTransform(d,0,0,d,0,0);c.clearRect(0,0,w,h);
  return [c,w,h];
}
function stroke(c,x,y,a,b,color,width=1){
  c.beginPath();c.moveTo(x,y);c.lineTo(a,b);c.strokeStyle=color;c.lineWidth=width;c.stroke();
}
function circle(c,x,y,r,color,fill=false){
  c.beginPath();c.arc(x,y,r,0,2*Math.PI);
  if(fill){c.fillStyle=color;c.fill()}
  else {c.strokeStyle=color;c.lineWidth=1;c.stroke()}
}
function plot(chart,k,s,t){
  const {canvas,signals,color,select,index}=chart;
  const [c,total,h]=context(canvas),w=total-54;
  if(w<10||h<10)return;
  const i=select.selectedIndex+1, unit=signals[i-1][1];
  const samples=(paused?paused.data[k]:chart.samples).filter(row=>row[0]>t-seconds && row[0]<=t+.01);
  const values=samples.map(r=>r[i]).filter(Number.isFinite);
  const range=unit==="kPa" ? .05 : unit==="m/s" ? .05 : unit==="°/s" ? 1 : .1;
  let lo=values.length?Math.min(...values):0, hi=values.length?Math.max(...values):0;
  if(unit==="m/s"||unit==="°/s"){lo=Math.min(lo,0);hi=Math.max(hi,0)}
  const mid=(lo+hi)/2,half=Math.max((hi-lo)*.61,range);
  lo=mid-half;hi=mid+half;
  const y=v=>h-8-(v-lo)/(hi-lo)*(h-16),x=v=>(v-t+seconds)/seconds*w;
  for(let j=0;j<=5;j++)stroke(c,w*j/5,8,w*j/5,h-8,"#1d3244");
  for(const v of [lo,mid,hi])stroke(c,0,y(v),w,y(v),"#1e3344");
  if(lo<0 && hi>0)stroke(c,0,y(0),w,y(0),"#395467");
  c.fillStyle=muted;c.font="11px monospace";c.textAlign="right";c.textBaseline="middle";
  for(const v of [lo,hi])c.fillText(num(v,Math.abs(v)>10?1:2),total-1,y(v));
  const at=cursor==null?t:t-(1-cursor)*seconds;
  let prev=null,point=null;
  c.beginPath();
  for(const row of samples){
    if(!Number.isFinite(row[i])){prev=null;continue}
    if(!prev||row[0]-prev[0]>.24)c.moveTo(x(row[0]),y(row[i]));
    else c.lineTo(x(row[0]),y(row[i]));
    if(!point||Math.abs(row[0]-at)<Math.abs(point[0]-at))point=row;
    prev=row;
  }
  c.lineWidth=1.7;c.strokeStyle=color;c.stroke();
  if(cursor!=null)stroke(c,cursor*w,3,cursor*w,h-2,"#92aec8");
  const valid=point&&Math.abs(point[0]-at)<.16&&(paused||s.sensor_seq?.[index]!=null)&&(cursor!=null||paused||Number.isFinite(signals[i-1][2](s)));
  if(valid)circle(c,x(point[0]),y(point[i]),3,color,true);
  chart.value.style.color=color;
  chart.value.textContent=(valid?num(point[i],unit==="m/s"?3:2):"—")+" "+unit;
  chart.rate.textContent=paused?"정지":num(s.rates?.[index],1)+" Hz";
}
function gauges(s){
  if(display3)return;
  const [roll,pitch,yaw]=s.attitude||[],[vx,vy]=s.frd||[];
  show("rpy",roll==null?"—":"R "+num(roll,1)+"°  P "+num(pitch,1)+"°");
  show("uv",vx==null?"—":num(vx)+" / "+num(vy)+" m/s");
  show("bearing",num(s.ping,1)+"°");
  for(const id of ["att","vel","scan"]){
    const [c,w,h]=context($(id)),r=Math.min(w,h)/2-3;
    if(r<5)continue;
    c.translate(w/2,h/2);c.save();
    circle(c,0,0,r,"#0a1825",true);c.clip();
    if(id==="att"&&roll!=null){
      c.save();c.rotate(-roll*Math.PI/180);c.translate(0,pitch*r/45);
      c.fillStyle="#1a5575";c.fillRect(-2*r,-3*r,4*r,3*r);
      c.fillStyle="#574137";c.fillRect(-2*r,0,4*r,3*r);
      stroke(c,-r,0,r,0,"#cce7f8",2);
      for(let j=-3;j<4;j++)if(j)stroke(c,-r*.18,j*r/4,r*.18,j*r/4,"#a2b7be");
      c.restore();
      stroke(c,-.53*r,0,-.12*r,0,amber,3);stroke(c,.12*r,0,.53*r,0,amber,3);circle(c,0,0,3,amber,true);
    }else{
      for(let j=1;j<=3;j++)circle(c,0,0,j*r/4,"#284557");
      stroke(c,-r,0,r,0,"#395362");stroke(c,0,-r,0,r,"#395362");
      if(id==="vel"&&vx!=null){
        const scale=r*.86/Math.max(1,Math.hypot(vx,vy));
        stroke(c,0,0,vy*scale,-vx*scale,blue,3);circle(c,vy*scale,-vx*scale,5,blue,true);
      }
      if(id==="scan"&&s.ping!=null){
        c.rotate(s.ping*Math.PI/180);
        c.fillStyle="#56e1d432";c.beginPath();c.moveTo(0,0);c.arc(0,0,r,-2.15,-Math.PI/2);c.fill();
        stroke(c,0,0,0,-r,teal,2);
      }
    }
    c.restore();circle(c,0,0,r,"#46687c");
    for(let i=0;i<36;i++){stroke(c,0,-r,0,-r+(i%3?4:8),muted);c.rotate(Math.PI/18)}
  }
}
function drawSoon(){
  if(raf)return;
  raf=requestAnimationFrame(()=>{
    raf=0;const s=performance.now()-received<500?state:{};
    const t=paused?paused.t:(state?.sim||0)/1e9;
    charts.forEach((ch,i)=>plot(ch,i,s,t));
    show("cursor",cursor==null?(paused?"그래프 정지 · 조종은 계속됨":"그래프 위에서 시점별 값 확인"):"시뮬레이션 "+num(t-(1-cursor)*seconds,2)+" s");
    gauges(s);
  });
}
window.addEventListener("resize",drawSoon);
switchView(localStorage.getItem("uuv-view")!=="2");
values();update();connect();
