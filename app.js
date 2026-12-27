'use strict';
const $ = (id) => document.getElementById(id);
const colors = {grid:'#e5ebf1',axis:'#9aa8b8',set:'#d4a94d',out:'#087e83',pole:'#b83a43'};
let lastPidData = [];

function drawLineChart(canvas, datasets, xMax, yMin, yMax, xLabel='Waktu (detik)', yLabel='Keluaran') {
  const rect = canvas.getBoundingClientRect();
  const width = Math.max(300, rect.width || 600);
  const height = Number(canvas.getAttribute('height')) || 280;
  const dpr = window.devicePixelRatio || 1;
  canvas.width = Math.round(width*dpr); canvas.height = Math.round(height*dpr);
  const ctx = canvas.getContext('2d'); ctx.setTransform(dpr,0,0,dpr,0,0);
  const pad={l:48,r:16,t:18,b:42}, w=width-pad.l-pad.r, h=height-pad.t-pad.b;
  ctx.clearRect(0,0,width,height); ctx.font='11px Arial'; ctx.lineWidth=1;
  for(let i=0;i<=5;i++){const y=pad.t+h*i/5;ctx.strokeStyle=colors.grid;ctx.beginPath();ctx.moveTo(pad.l,y);ctx.lineTo(width-pad.r,y);ctx.stroke();ctx.fillStyle='#718096';ctx.textAlign='right';ctx.fillText((yMax-(yMax-yMin)*i/5).toFixed(1),pad.l-8,y+4);}
  for(let i=0;i<=6;i++){const x=pad.l+w*i/6;ctx.strokeStyle=colors.grid;ctx.beginPath();ctx.moveTo(x,pad.t);ctx.lineTo(x,pad.t+h);ctx.stroke();ctx.fillStyle='#718096';ctx.textAlign='center';ctx.fillText((xMax*i/6).toFixed(0),x,height-22);}
  ctx.fillStyle='#64748b';ctx.textAlign='center';ctx.fillText(xLabel,pad.l+w/2,height-5);ctx.save();ctx.translate(13,pad.t+h/2);ctx.rotate(-Math.PI/2);ctx.fillText(yLabel,0,0);ctx.restore();
  datasets.forEach(ds=>{ctx.beginPath();ctx.strokeStyle=ds.color;ctx.lineWidth=2.3;ds.data.forEach((p,i)=>{const x=pad.l+(p.x/xMax)*w;const y=pad.t+(1-(p.y-yMin)/(yMax-yMin))*h;if(i===0)ctx.moveTo(x,y);else ctx.lineTo(x,y);});ctx.stroke();});
}
function simulatePID(){
  const kp=+$('kp').value,ki=+$('ki').value,kd=+$('kd').value,zeta=+$('zeta').value,wn=+$('wn').value;
  const mode=$('controller').value, disturbance=$('disturbance').checked;
  const dt=.01, duration=12, count=Math.round(duration/dt), data=[];
  let y=0,v=0,integral=0,prevError=1,maxY=0;
  for(let i=0;i<=count;i++){
    const t=i*dt,error=1-y;
    let p=(mode==='P'||mode==='PI'||mode==='PID')?kp*error:0;
    let d=(mode==='PD'||mode==='PID')?-kd*v:0;
    let candidate=integral;
    if(mode==='PI'||mode==='PID') candidate=Math.max(-5,Math.min(5,integral+error*dt));
    const ii=(mode==='PI'||mode==='PID')?ki*candidate:0;
    const raw=p+ii+d, u=Math.max(-10,Math.min(10,raw));
    // Conditional integration prevents additional windup while actuator is saturated.
    if(raw===u || (raw>10&&error<0) || (raw< -10&&error>0)) integral=candidate;
    const ext=disturbance&&t>=4&&t<4.5?1.5:0;
    const acc=wn*wn*(u-y)-2*zeta*wn*v+ext;
    data.push({t,y}); if(y>maxY)maxY=y;
    v+=acc*dt; y+=v*dt; prevError=error;
  }
  const overshoot=Math.max(0,(maxY-1)*100);
  let settling=null;
  for(let i=0;i<data.length;i++){let settled=true;for(let j=i;j<data.length;j++){if(Math.abs(data[j].y-1)>.02){settled=false;break;}}if(settled){settling=data[i].t;break;}}
  const finalError=Math.abs(1-data[data.length-1].y)*100;
  return {data,overshoot,settling,finalError,maxY,final:data[data.length-1].y};
}
function updatePid(){
  ['kp','ki','kd','zeta','wn'].forEach(id=>$(id+'Out').textContent=Number($(id).value).toFixed(id==='kp'?0:2)+(id==='wn'?' rad/s':''));
  const r=simulatePID();lastPidData=r.data;
  $('overshoot').textContent=r.overshoot.toFixed(2)+'%';$('settling').textContent=r.settling===null?'Belum tercapai':r.settling.toFixed(2)+' s';$('finalError').textContent=r.finalError.toFixed(2)+'%';
  $('pidStatus').textContent=r.settling===null?'Belum settling':r.overshoot>20?'Overshoot tinggi':'Simulasi selesai';
  const yVals=r.data.map(p=>p.y);const min=Math.min(-.1,...yVals),max=Math.max(1.15,...yVals);drawLineChart($('pidChart'),[{data:r.data.map(p=>({x:p.t,y:1})),color:colors.set},{data:r.data.map(p=>({x:p.t,y:p.y})),color:colors.out}],12,Math.min(-.2,min-.1),Math.min(3,max+.1),'Waktu (detik)','Keluaran');
  let msg=`Keluaran akhir ${r.final.toFixed(3)} dengan overshoot ${r.overshoot.toFixed(1)}%. `;
  if(r.overshoot>15)msg+='Respons melewati setpoint cukup besar. Coba kurangi Kp atau Ki dan tingkatkan Kd secara bertahap.';
  else if(r.settling===null)msg+='Sistem belum masuk dan bertahan di dalam zona ±2% sampai akhir simulasi. Periksa parameter dan gangguan.';
  else if(r.finalError>2)msg+='Masih terdapat error akhir yang cukup besar. Evaluasi penguatan integral dan karakteristik plant.';
  else msg+='Respons relatif terkendali pada pengaturan ini. Bandingkan dengan kombinasi parameter lain untuk memahami trade-off kecepatan dan redaman.';
  $('pidInterpretation').textContent=msg;
}
['kp','ki','kd','zeta','wn','controller','disturbance'].forEach(id=>$(id).addEventListener('input',updatePid));
$('runPid').addEventListener('click',updatePid);
$('resetPid').addEventListener('click',()=>{Object.entries({kp:30,ki:3,kd:8,zeta:.35,wn:2}).forEach(([k,v])=>$(k).value=v);$('controller').value='PID';$('disturbance').checked=false;updatePid();});
$('presetDamped').addEventListener('click',()=>{ $('kp').value=15;$('ki').value=1;$('kd').value=15;$('controller').value='PID';updatePid();});
$('presetAggressive').addEventListener('click',()=>{ $('kp').value=70;$('ki').value=15;$('kd').value=1;$('controller').value='PID';updatePid();});

// Thermal comparison: timer duty remains fixed; feedback heater responds to measured temperature.
let loopDisturbed=false, loopTimer=null;
function updateLoop(){
  const tOpen=loopDisturbed?43.5:60, tClosed=loopDisturbed?59.2:60;
  $('openTemp').textContent=tOpen.toFixed(1)+' °C';$('closedTemp').textContent=tClosed.toFixed(1)+' °C';
  $('openBar').style.width=(tOpen/60*100)+'%';$('closedBar').style.width=(tClosed/60*100)+'%';
  $('openMessage').textContent=loopDisturbed?'Timer tetap bekerja 10 menit/jam; tidak mengetahui suhu turun akibat gangguan.':'Sistem berjalan sesuai jadwal timer, tanpa umpan balik suhu.';
  $('closedMessage').textContent=loopDisturbed?'Sensor mendeteksi penurunan suhu dan kontroler menambah pemanasan hingga mendekati setpoint.':'Termokopel memantau suhu dan kontroler menyesuaikan pemanas.';
  $('loopConclusion').textContent=loopDisturbed?'Sistem B lebih mampu mengoreksi gangguan karena menggunakan umpan balik. Sistem A tidak dapat menyesuaikan durasi pemanasan.':'Jalankan gangguan untuk membandingkan kemampuan kedua sistem mempertahankan setpoint.';
}
$('applyDisturbance').addEventListener('click',()=>{loopDisturbed=true;updateLoop();});$('resetLoop').addEventListener('click',()=>{loopDisturbed=false;updateLoop();});

function updateStability(K){
  $('gainK').value=K;$('gainOut').textContent=Number(K).toFixed(1);
  const a=4-K, disc=a*a-40;let p1,p2;
  if(disc>=0){p1={re:(-a+Math.sqrt(disc))/2,im:0};p2={re:(-a-Math.sqrt(disc))/2,im:0};}
  else{p1={re:-a/2,im:Math.sqrt(-disc)/2};p2={re:-a/2,im:-Math.sqrt(-disc)/2};}
  const fmt=p=>`${p.re.toFixed(3)} ${p.im>=0?'+':'−'} j${Math.abs(p.im).toFixed(3)}`;
  $('poleOne').textContent='s₁ = '+fmt(p1);$('poleTwo').textContent='s₂ = '+fmt(p2);
  const badge=$('stabilityBadge');badge.className='status-pill';
  if(Math.abs(K-4)<1e-8){badge.textContent='STABIL MARGINAL';badge.classList.add('marginal');$('stabilityTitle').textContent='Sistem stabil marginal';$('stabilityText').textContent='Pole berada pada sumbu imajiner (bagian real nol). Model ideal menghasilkan osilasi beramplitudo tetap.';}
  else if(K<4){badge.textContent='STABIL';badge.classList.add('stable');$('stabilityTitle').textContent='Sistem stabil';$('stabilityText').textContent='Kedua pole memiliki bagian real negatif. Respons alami mereda terhadap waktu.';}
  else{badge.textContent='TIDAK STABIL';badge.classList.add('unstable');$('stabilityTitle').textContent='Sistem tidak stabil';$('stabilityText').textContent='Pole memiliki bagian real positif. Respons alami tumbuh dan osilasi membesar.';}
  drawPoleChart(p1,p2);
}
function drawPoleChart(p1,p2){
  const c=$('poleChart'),rect=c.getBoundingClientRect(),width=Math.max(280,rect.width||500),height=280,dpr=window.devicePixelRatio||1;c.width=width*dpr;c.height=height*dpr;const ctx=c.getContext('2d');ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,width,height);
  const pad={l:42,r:18,t:16,b:34},w=width-pad.l-pad.r,h=height-pad.t-pad.b,xMin=-5,xMax=3,yMin=-5,yMax=5,X=x=>pad.l+(x-xMin)/(xMax-xMin)*w,Y=y=>pad.t+(yMax-y)/(yMax-yMin)*h;
  ctx.strokeStyle=colors.grid;ctx.lineWidth=1;for(let x=-5;x<=3;x++){ctx.beginPath();ctx.moveTo(X(x),pad.t);ctx.lineTo(X(x),height-pad.b);ctx.stroke();}for(let y=-5;y<=5;y++){ctx.beginPath();ctx.moveTo(pad.l,Y(y));ctx.lineTo(width-pad.r,Y(y));ctx.stroke();}
  ctx.strokeStyle='#718096';ctx.lineWidth=1.5;ctx.beginPath();ctx.moveTo(X(0),pad.t);ctx.lineTo(X(0),height-pad.b);ctx.moveTo(pad.l,Y(0));ctx.lineTo(width-pad.r,Y(0));ctx.stroke();
  ctx.fillStyle='#64748b';ctx.font='10px Arial';ctx.textAlign='center';ctx.fillText('Bagian real (σ)',pad.l+w/2,height-7);ctx.textAlign='right';ctx.fillText('Imajiner (jω)',pad.l-6,pad.t+8);
  [p1,p2].forEach(p=>{ctx.beginPath();ctx.fillStyle=colors.pole;ctx.arc(X(p.re),Y(p.im),6,0,Math.PI*2);ctx.fill();ctx.strokeStyle='#fff';ctx.lineWidth=2;ctx.stroke();});
}
$('gainK').addEventListener('input',e=>updateStability(+e.target.value));document.querySelectorAll('[data-k]').forEach(b=>b.addEventListener('click',()=>updateStability(+b.dataset.k)));

document.querySelectorAll('.tab').forEach(btn=>btn.addEventListener('click',()=>{document.querySelectorAll('.tab').forEach(t=>t.classList.toggle('active',t===btn));document.querySelectorAll('.tab-panel').forEach(p=>p.classList.toggle('active',p.id===btn.dataset.tab));if(btn.dataset.tab==='pid')updatePid();if(btn.dataset.tab==='stability')updateStability(+$('gainK').value);}));
window.addEventListener('resize',()=>{if($('pid').classList.contains('active'))updatePid();if($('stability').classList.contains('active'))updateStability(+$('gainK').value);});
updatePid();updateLoop();updateStability(2);
