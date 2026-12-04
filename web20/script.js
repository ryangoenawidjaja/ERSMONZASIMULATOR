'use strict';
// Port of MonzaERS_v19.m. Distances, efficiencies, corner envelopes and
// battery accounting intentionally follow the MATLAB educational model.
const N=360,L=5793,ds=L/(N-1),s=Array.from({length:N},(_,i)=>i*ds);
const original=[[337,373],[430,375],[540,374],[660,373],[707,367],[734,348],[743,329],[737,311],[720,302],[650,301],[555,300],[445,299],[424,286],[416,267],[401,263],[384,276],[361,250],[327,218],[290,183],[252,147],[224,108],[187,51],[155,51],[113,61],[91,76],[88,97],[99,128],[113,157],[126,175],[139,180],[145,235],[149,281],[162,329],[187,359],[215,372],[257,373],[285,369],[310,361],[332,354],[337,373]];
const turnPx=[[331,386],[330,345],[188,382],[158,181],[108,178],[74,68],[187,35],[378,298],[418,260],[432,316],[752,299]];
const norm=([x,y])=>[(x-50)/730,(445-y)/420];
const dist=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1]);
const reverse=original.slice().reverse();reverse.pop();let start=0,best=Infinity;reverse.forEach((p,i)=>{const d=(p[0]-555)**2+(p[1]-374)**2;if(d<best){best=d;start=i;}});
const pts=[...reverse.slice(start),...reverse.slice(0,start),reverse[start]].map(norm);
const arc=[0];for(let i=1;i<pts.length;i++)arc.push(arc[i-1]+dist(pts[i],pts[i-1]));
function interpolate(t){const target=t*arc.at(-1);let lo=0,hi=arc.length-1;while(lo+1<hi){const mid=(lo+hi)>>1;if(arc[mid]<=target)lo=mid;else hi=mid;}const frac=(target-arc[lo])/Math.max(1e-12,arc[lo+1]-arc[lo]);return [pts[lo][0]+frac*(pts[lo+1][0]-pts[lo][0]),pts[lo][1]+frac*(pts[lo+1][1]-pts[lo][1])];}
const path=Array.from({length:N},(_,i)=>interpolate(i/(N-1)));const turns=turnPx.map(norm),brakeTurn=[1,4,6,7,8,11];
const cornerS=brakeTurn.map(t=>{let index=0,d=Infinity;path.forEach((p,i)=>{const z=dist(p,turns[t-1]);if(z<d){d=z;index=i;}});return s[index];});
const mod=(a,b)=>((a%b)+b)%b;
const brakeS=cornerS.map(x=>mod(x-160,L));
const zones=brakeS.map(x=>s.map(v=>mod(v-x,L)<=160));const braking=s.map((_,i)=>zones.some(z=>z[i]));
const base=Array(N).fill(320),cornerMin=[90,115,165,185,180,190];
for(let z=0;z<cornerS.length;z++)for(let i=0;i<N;i++){
 const delta=mod(s[i]-cornerS[z]+L/2,L)-L/2;
 if(delta>=-160&&delta<=0){const p=(delta+160)/160;base[i]=Math.min(base[i],320-(320-cornerMin[z])*p**1.15);}
 if(delta>0&&delta<450){const q=delta/450;base[i]=Math.min(base[i],cornerMin[z]+(320-cornerMin[z])*q**.70);}
}
const $=id=>document.getElementById(id);const strategies=['Aggressive','Balanced','Conservative','Low-Speed Priority'];
const defaults={mass:800,etaR:.75,etaD:.90,pmax:350,initial:2,deploy:.85,regen:1,reserve:.4,strategy:'Balanced',cap:4};
function params(){return {...defaults,strategy:$('strategy').value,deploy:+$('deploy').value/100,regen:+$('regen').value/100,reserve:+$('reserve').value};}
function simulate(P){
 const v=Array(N).fill(0),E=Array(N).fill(0),rec=Array(N).fill(0),dep=Array(N).fill(0),friction=Array(N).fill(0),conversion=Array(N).fill(0),deployLoss=Array(N).fill(0),power=Array(N).fill(0),dt=Array(N).fill(0),brakeEnergy=Array(N).fill(0);
 v[0]=Math.min(base[0]/3.6,88);E[0]=Math.min(P.initial,P.cap);
 const rho=1.20,CdA=1.15,Crr=.018,Pice=400e3,mu=1.7,g=9.81,axleShare=.60,m=P.mass;
 for(let j=1;j<N;j++){
  const prev=Math.max(5,v[j-1]),limit=base[j]/3.6,localDt=ds/Math.max(prev,15);
  const fDrag=.5*rho*CdA*prev**2,fRoll=Crr*m*g;
  const factor=P.strategy==='Aggressive'?1:P.strategy==='Balanced'?.66:P.strategy==='Conservative'?.28:prev*3.6<195?1:.12;
  if(!braking[j]&&limit>prev+.05){const requested=P.pmax*1000*P.deploy*factor;const pElec=Math.min(requested,P.pmax*1000,Math.max(0,E[j-1]-P.reserve)*1e6/localDt);dep[j]=pElec*localDt/1e6;deployLoss[j]=dep[j]*(1-P.etaD);power[j]=pElec/1000;}
  const pWheel=dep[j]*1e6*P.etaD/localDt,fDrive=Math.min(mu*m*g,(Pice+pWheel)/Math.max(prev,15));
  const nextFree=Math.sqrt(Math.max(25,prev**2+2*(fDrive-fDrag-fRoll)*ds/m));const next=Math.min(nextFree,limit);
  if(nextFree>next+1e-9){brakeEnergy[j]=.5*m*(nextFree**2-next**2)/1e6;
   if(braking[j]&&next<prev){const available=axleShare*brakeEnergy[j],potential=P.etaR*available*P.regen;
    rec[j]=Math.min(potential,P.pmax*localDt/1000,Math.max(0,P.cap-E[j-1]+dep[j]));
    const processed=rec[j]/Math.max(P.etaR,1e-9);conversion[j]=processed-rec[j];
   }
   friction[j]=brakeEnergy[j]-rec[j]-conversion[j];
  }
  friction[j]=Math.max(0,friction[j]);E[j]=Math.min(P.cap,Math.max(0,E[j-1]+rec[j]-dep[j]));if(rec[j]>0)power[j]=-rec[j]*1000/localDt;
  v[j]=next;dt[j]=2*ds/Math.max(1,prev+next);
 }
 const t=[0];for(let j=1;j<N;j++)t[j]=t[j-1]+dt[j];
 const sum=a=>a.reduce((x,y)=>x+y,0),totalRec=sum(rec),totalDep=sum(dep),totalConversion=sum(conversion),totalDeployLoss=sum(deployLoss),totalBrake=sum(brakeEnergy),totalFriction=sum(friction);
 return {s,v:v.map(x=>x*3.6),base,E,rec,dep,friction,conversion,deployLoss,power,t,lap:t.at(-1),maxSpeed:Math.max(...v)*3.6,totalRec,totalDep,totalConversion,totalDeployLoss,totalBrake,totalFriction,residual:E.at(-1)-E[0]-totalRec+totalDep,brakeResidual:totalBrake-totalRec-totalFriction-totalConversion,strategy:P.strategy,P};
}
let result=simulate(params()),currentIndex=0,carPosition=0,running=false,saved=[],challengeActive=false,challengeTarget=82,challengeLast=null;
function showTab(id){document.querySelectorAll('.tab').forEach(el=>el.classList.toggle('active',el.id===id));document.querySelectorAll('#nav button').forEach(el=>el.classList.toggle('active',el.dataset.tab===id));requestAnimationFrame(drawAll);}
document.querySelectorAll('#nav button').forEach(b=>b.addEventListener('click',()=>showTab(b.dataset.tab)));
$('enter').onclick=()=>showTab('race');$('how').onclick=()=>showTab('engineering');
for(const key of ['deploy','regen','reserve']){const slider=$(key),num=$(key+'Num');slider.addEventListener('input',()=>{num.value=slider.value;preview();});num.addEventListener('change',()=>{slider.value=Math.max(+slider.min,Math.min(+slider.max,+num.value));num.value=slider.value;preview();});}
$('strategy').onchange=preview;
function preview(){if(running||paused)return;result=simulate(params());currentIndex=0;carPosition=0;$('status').textContent='PREVIEW READY';drawAll();}
$('reset').onclick=()=>{if(running||paused)$('resetLap').click();$('strategy').value='Balanced';for(const [k,v] of [['deploy',85],['regen',100],['reserve',.4]]){$(k).value=v;$(k+'Num').value=v;}preview();};
// Mutually exclusive, model-derived road activity for the completed part of a lap.
// Regeneration takes precedence over braking; deployment over acceleration.
const activityColors={
 recovery:'#00F5A0',braking:'#FF4F75',deployment:'#00C8FF',
 accelerating:'#FFD400',coasting:'#A8B6D1'
};
function activityAt(i,R=result){
 if(i<=0)return 'coasting';
 if(R.rec[i]>1e-9)return 'recovery';
 if(braking[i] || R.brakeEnergy && R.brakeEnergy[i]>1e-9)return 'braking';
 if(R.dep[i]>1e-9)return 'deployment';
 if(R.v[i]>R.v[i-1]+0.08)return 'accelerating';
 return 'coasting';
}
const colors={bg:'#0d131d',line:'#dce6f3',muted:'#8ca5bf',blue:'#4faaff',green:'#49e98b',red:'#f24d55',amber:'#ffb34d'};
function prepare(canvas){const rect=canvas.getBoundingClientRect(),w=Math.max(1,rect.width),h=Math.max(1,rect.height),dpr=Math.min(1.5,devicePixelRatio||1);const cw=Math.round(w*dpr),ch=Math.round(h*dpr);if(canvas.width!==cw||canvas.height!==ch){canvas.width=cw;canvas.height=ch;}const ctx=canvas.getContext('2d');ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,w,h);return {ctx,w,h};}
function trackDraw(id,withCar){const canvas=$(id);if(!canvas||!canvas.getBoundingClientRect().width)return;const {ctx,w,h}=prepare(canvas);
 const xVals=path.map(p=>p[0]),yVals=path.map(p=>p[1]);const xmin=Math.min(...xVals)-.085,xmax=Math.max(...xVals)+.085,ymin=Math.min(...yVals)-.085,ymax=Math.max(...yVals)+.085;
 const X=x=>(x-xmin)/(xmax-xmin)*(w-22)+11,Y=y=>h-((y-ymin)/(ymax-ymin)*(h-20)+10);
 function strokePath(from,to,color,width){ctx.beginPath();for(let i=from;i<=to;i++){const p=path[i];if(i===from)ctx.moveTo(X(p[0]),Y(p[1]));else ctx.lineTo(X(p[0]),Y(p[1]));}ctx.strokeStyle=color;ctx.lineWidth=width;ctx.lineJoin='round';ctx.lineCap='round';ctx.stroke();}
 const liveTrack = id === 'trackMap';
 const outerWidth = liveTrack ? 56 : 20;
 const borderWidth = liveTrack ? 48 : 14;
 const asphaltWidth = liveTrack ? 43 : 11;
 strokePath(0,N-1,'#20252d',outerWidth);strokePath(0,N-1,'#e1e5e9',borderWidth);strokePath(0,N-1,'#111b24',asphaltWidth);
 [[0,.29,'#f44b4f'],[.29,.63,'#36a0fb'],[.63,1,'#ffcf42']].forEach(([a,b,c])=>strokePath(Math.round(a*(N-1)),Math.round(b*(N-1)),c,liveTrack ? 5 : 3));
 // Draw continuous activity runs rather than rounded strokes for every sample.
 // Merge very short isolated changes (up to 3 samples) to avoid dotted artifacts.
 if(liveTrack && withCar && (running || paused || currentIndex>0)){
   const last=Math.min(N-1,Math.floor(carPosition));
   const states=Array.from({length:last+1},(_,i)=>activityAt(i));
   // Smooth the full simulated lap, not just the revealed portion, so the
   // color classification doesn't flicker when the car passes each point.
   const allStates=Array.from({length:N},(_,i)=>activityAt(i));
   for(let pass=0;pass<2;pass++){
     let j=1;
     while(j<N){
       let k=j+1;while(k<N&&allStates[k]===allStates[j])k++;
       if(k-j<=3&&j>1&&k<N&&allStates[j-1]===allStates[k]){
         for(let n=j;n<k;n++)allStates[n]=allStates[j-1];
       }
       j=k;
     }
   }
   for(let i=1;i<=last;i++)states[i]=allStates[i];
   // Smooth, continuous dual-layer road: no round caps at color transitions.
   // First render a single uninterrupted trail, then paint color runs with
   // butt caps that meet exactly. Tiny 0.7px overlaps prevent antialias gaps.
   function drawColoredRuns(width,lookup,opacity=1){
     ctx.save();
     ctx.globalAlpha=opacity;
     ctx.lineWidth=width;
     ctx.lineCap='butt';
     ctx.lineJoin='round';
     let first=1;
     while(first<=last){
       const state=lookup(first);
       let end=first;
       while(end<last && lookup(end+1)===state)end++;
       const p0=path[first-1];
       const p1=path[end];
       ctx.beginPath();
       ctx.moveTo(X(p0[0]),Y(p0[1]));
       for(let k=first;k<=end;k++)ctx.lineTo(X(path[k][0]),Y(path[k][1]));
       ctx.strokeStyle=state;ctx.stroke();
       // Fill small antialias seams between runs with a joint-colored disk.
       // Radius is slightly below half width, avoiding bulging 'dots'.
       if(end<last){
         const join=path[end],jx=X(join[0]),jy=Y(join[1]);
         ctx.beginPath();ctx.arc(jx,jy,Math.max(0.1,width/2-0.4),0,2*Math.PI);
         ctx.fillStyle=state;ctx.fill();
       }
       first=end+1;
     }
     ctx.restore();
   }
   // Outer braking highlight is a separate layer and follows the same curve.
   // Draw continuous underlay, then show braking as coral side stripes.
   ctx.save();
   ctx.lineCap='round';ctx.lineJoin='round';ctx.lineWidth=30;
   ctx.strokeStyle='#172B3B';
   ctx.beginPath();ctx.moveTo(X(path[0][0]),Y(path[0][1]));
   for(let i=1;i<=last;i++)ctx.lineTo(X(path[i][0]),Y(path[i][1]));
   ctx.stroke();ctx.restore();
   drawColoredRuns(30,i=>braking[i]?'#FF4F75':'#172B3B');
   // A continuous center base hides the inner edge of the outer stripe.
   ctx.save();ctx.lineWidth=17;ctx.lineCap='round';ctx.lineJoin='round';
   ctx.strokeStyle='#A8B6D1';ctx.beginPath();
   ctx.moveTo(X(path[0][0]),Y(path[0][1]));
   for(let i=1;i<=last;i++)ctx.lineTo(X(path[i][0]),Y(path[i][1]));
   ctx.stroke();ctx.restore();
   drawColoredRuns(17,i=>activityColors[states[i]]);

 }
 ctx.font='bold 10px Arial';ctx.textAlign='center';ctx.textBaseline='middle';turns.forEach((p,i)=>{const x=X(p[0]),y=Y(p[1]);ctx.fillStyle='#1c2838';ctx.fillRect(x-11,y-9,22,18);ctx.fillStyle='#fff';ctx.fillText(String(i+1).padStart(2,'0'),x,y);});
 brakeS.forEach((b,z)=>{const ix=nearest(b);const active=withCar&&zones[z][currentIndex];ctx.fillStyle=active?'#38ff65':'#ffad32';for(let i=0;i<N;i++)if(zones[z][i]&&i%3===0){ctx.beginPath();ctx.arc(X(path[i][0]),Y(path[i][1]),2,0,2*Math.PI);ctx.fill();}
 ctx.beginPath();ctx.arc(X(path[ix][0]),Y(path[ix][1]),active?8:6,0,2*Math.PI);ctx.fill();ctx.lineWidth=1.2;ctx.strokeStyle='#fff';ctx.stroke();
 // Place braking annotations OUTSIDE the thick road in screen pixels.
 // These offsets are tuned for Monza's geometry; unlike model-space
 // offsets, they remain readable when the canvas is resized.
 const offsets={
   1:[16,-34], 4:[19,-29], 6:[22,-30],
   7:[-15,-34], 8:[18,-29], 11:[-13,-31]
 };
 const turn=brakeTurn[z], off=offsets[turn]||[16,-30];
 const text='BRAKE → T'+String(turn).padStart(2,'0');
 ctx.font='bold 10px Arial';ctx.textBaseline='middle';
 const tw=ctx.measureText(text).width, pad=5;
 let tx=X(path[ix][0])+off[0],ty=Y(path[ix][1])+off[1];
 if(off[0]<0)tx-=tw;
 tx=Math.max(pad+3,Math.min(w-tw-pad-3,tx));
 ty=Math.max(19,Math.min(h-56,ty));
 ctx.fillStyle='rgba(10,20,34,.90)';
 ctx.fillRect(tx-pad,ty-9,tw+pad*2,18);
 ctx.fillStyle='#ffd16a';ctx.textAlign='left';ctx.fillText(text,tx,ty);
 });
 if(withCar){const p=Math.max(0,Math.min(N-1,carPosition)),i=Math.min(N-2,Math.floor(p)),f=p-i;const a=path[i],b=path[i+1];const angle=Math.atan2(b[1]-a[1],b[0]-a[0]);drawCar(ctx,X(a[0]+(b[0]-a[0])*f),Y(a[1]+(b[1]-a[1])*f),-angle,w,h);}
 if(id==='trackMap'){ $('regenBanner').style.display=withCar&&braking[currentIndex]&&result.rec[currentIndex]>0?'block':'none'; $('phaseBadge').textContent=phaseAt(currentIndex);$('phaseBadge').dataset.phase=phaseAt(currentIndex).split(' ')[0];}
}
function nearest(distance){let i=Math.round(distance/ds);return Math.max(0,Math.min(N-1,i));}
// Pure Canvas vector car: detailed F1 body, wings, wheels, cockpit, halo.
// No external images, fonts or libraries.
function drawCar(ctx,x,y,angle,w,h){const scale=1.18*Math.min((w-22)/1.13,(h-20)/1.04);ctx.save();ctx.translate(x,y);ctx.rotate(angle);ctx.scale(scale,scale);
 function poly(p,color,line='#12161b'){ctx.beginPath();p.forEach(([a,b],i)=>i?ctx.lineTo(a,-b):ctx.moveTo(a,-b));ctx.closePath();ctx.fillStyle=color;ctx.fill();ctx.strokeStyle=line;ctx.lineWidth=.0012;ctx.stroke();}
 function rect(x1,y1,x2,y2,color){poly([[x1,y1],[x2,y1],[x2,y2],[x1,y2]],color);}
 ctx.beginPath();ctx.ellipse(.002,0,.066,.029,0,0,Math.PI*2);ctx.fillStyle='rgba(0,0,0,.3)';ctx.fill();
 rect(-.071,-.054,-.059,.054,'#20252c');rect(-.068,-.052,-.061,.052,'#11161d');rect(-.066,-.045,-.062,.045,'#555d68');
 for(const wx of [-.038,.037])for(const side of [-1,1]){const wy=side*.034;rect(wx-.016,wy-.013,wx+.016,wy+.013,'#080b10');rect(wx-.010,wy-.008,wx+.010,wy+.008,'#20242b');rect(wx-.003,wy-.004,wx+.003,wy+.004,'#69737e');}
 for(const wx of [-.038,.037])for(const side of [-1,1]){poly([[wx-.012,side*.029],[wx-.006,side*.009],[wx-.003,side*.009],[wx+.008,side*.029]],'#252a31');poly([[wx+.008,side*.029],[wx+.002,side*.009],[wx+.006,side*.009],[wx+.013,side*.029]],'#414952');}
 poly([[-.052,-.015],[-.040,-.023],[.011,-.024],[.038,-.012],[.066,-.006],[.066,.006],[.038,.012],[.011,.024],[-.040,.023],[-.052,.015]],'#252a32');
 poly([[-.049,-.011],[-.030,-.018],[-.005,-.019],[.017,-.011],[.043,-.006],[.070,-.003],[.070,.003],[.043,.006],[.017,.011],[-.005,.019],[-.030,.018],[-.049,.011]],'#e40e21');
 for(const side of [-1,1]){poly([[-.032,side*.013],[-.012,side*.024],[.014,side*.021],[.028,side*.010],[.003,side*.011]],'#ff3b37');poly([[-.019,side*.018],[.003,side*.021],[.012,side*.016],[-.009,side*.014]],'#151a20');for(let k=0;k<3;k++){const xx=-.013+k*.005;poly([[xx,side*.016],[xx+.002,side*.018],[xx+.003,side*.016],[xx+.001,side*.014]],'#252a32');}}
 poly([[.009,-.009],[.046,-.006],[.072,-.003],[.077,0],[.072,.003],[.046,.006],[.009,.009]],'#ff3935');rect(.058,-.045,.074,.045,'#20252c');rect(.061,-.043,.069,.043,'#10151b');rect(.068,-.041,.073,.041,'#dd1423');
 for(const side of [-1,1])poly([[.057,side*.025],[.068,side*.041],[.074,side*.041],[.074,side*.026]],'#ff3935');
 poly([[-.027,-.010],[-.013,-.013],[.010,-.008],[.015,0],[.010,.008],[-.013,.013],[-.027,.010]],'#11161c');
 poly([[-.018,-.008],[-.006,-.009],[.005,0],[-.006,.009],[-.018,.008]],'#142e45');
 ctx.beginPath();ctx.arc(-.014,0,.006,0,2*Math.PI);ctx.fillStyle='#ffcb33';ctx.fill();rect(-.027,-.002,.016,.002,'#222831');
 for(const side of [-1,1])poly([[-.021,side*.010],[-.005,side*.013],[.013,side*.003],[.013,side*.001],[-.007,side*.009],[-.021,side*.007]],'#505762');
 poly([[.019,-.0012],[.068,-.0012],[.071,0],[.068,.0012],[.019,.0012]],'#fff');poly([[-.047,-.003],[-.033,-.004],[-.033,.004],[-.047,.003]],'#fff');ctx.restore();}
function chart(id,lines,options={}){
 const canvas=$(id);if(!canvas||!canvas.getBoundingClientRect().width||!lines.length)return;
 const {ctx,w,h}=prepare(canvas),l=51,r=options.right?53:18,t=22,b=34,pw=w-l-r,ph=h-t-b;
 const minX=options.minX??0,maxX=options.maxX??L,minY=options.minY??0;
 const maxY=options.maxY??Math.max(1,...lines.flatMap(z=>z.values));
 const liveEnd=options.liveEnd===undefined?undefined:Math.max(0,Math.min(N-1,options.liveEnd));
 const X=x=>l+(x-minX)/Math.max(1e-8,maxX-minX)*pw;
 const Y=y=>t+ph-(y-minY)/Math.max(1e-8,maxY-minY)*ph;
 const RY=y=>t+ph-(y-(options.rightMin??-370))/((options.rightMax??370)-(options.rightMin??-370))*ph;
 // Subtle cockpit-style background and alternating horizontal bands.
 const bg=ctx.createLinearGradient(0,t,0,t+ph);bg.addColorStop(0,'#101f34');bg.addColorStop(1,'#0a1424');ctx.fillStyle=bg;ctx.fillRect(l,t,pw,ph);
 for(let j=0;j<4;j++){if(j%2===0){ctx.fillStyle='rgba(70,113,164,.045)';ctx.fillRect(l,t+j*ph/4,pw,ph/4);}}
 if(options.phases){for(let i=1;i<N;i++){
   const x1=X(s[i-1]),x2=X(s[i]),width=Math.max(.6,x2-x1);
   if(liveEnd!==undefined && i>liveEnd)continue;
   if(result.rec[i]>1e-9){ctx.fillStyle='rgba(55,235,166,.105)';ctx.fillRect(x1,t,width,ph);ctx.fillStyle='rgba(62,255,174,.66)';ctx.fillRect(x1,t,width,3);}
   else if(result.dep[i]>1e-9){ctx.fillStyle='rgba(72,161,255,.07)';ctx.fillRect(x1,t,width,ph);ctx.fillStyle='rgba(70,159,255,.58)';ctx.fillRect(x1,t,width,3);}
   else if(braking[i]){ctx.fillStyle='rgba(255,173,64,.085)';ctx.fillRect(x1,t,width,ph);ctx.fillStyle='rgba(255,185,77,.6)';ctx.fillRect(x1,t,width,3);}
 }}
 ctx.font='10px ui-sans-serif,system-ui,Arial';ctx.textAlign='right';ctx.lineWidth=.75;
 for(let j=0;j<=4;j++){const y=t+j*ph/4;ctx.strokeStyle='rgba(119,157,196,.22)';ctx.setLineDash([3,5]);ctx.beginPath();ctx.moveTo(l,y);ctx.lineTo(w-r,y);ctx.stroke();ctx.setLineDash([]);ctx.fillStyle='#a4bbd4';ctx.fillText((maxY-j*(maxY-minY)/4).toFixed(options.yDigits??0),l-7,y+3);}
 ctx.textAlign='center';for(let j=0;j<=4;j++){const x=l+j*pw/4;ctx.strokeStyle='rgba(119,157,196,.12)';ctx.beginPath();ctx.moveTo(x,t);ctx.lineTo(x,t+ph);ctx.stroke();ctx.fillStyle='#a4bbd4';ctx.fillText((minX+j*(maxX-minX)/4).toFixed(0),x,h-12);}
 ctx.textAlign='right';ctx.fillStyle='#718faa';ctx.font='9px ui-sans-serif,system-ui,Arial';ctx.fillText('DISTANCE (m)',w-r,h-2);
 for(const line of lines){const pts=line.values.map((v,i)=>[X(line.x?.[i]??s[i]),line.right?RY(v):Y(v)]);
  const shown=liveEnd===undefined?pts:pts.slice(0,liveEnd+1);
  if(!shown.length)continue;
  if(!line.dashed && !line.noFill && shown.length>1){const fill=ctx.createLinearGradient(0,t,0,t+ph);fill.addColorStop(0,hexAlpha(line.color,.27));fill.addColorStop(1,hexAlpha(line.color,.012));ctx.beginPath();ctx.moveTo(shown[0][0],Y(minY));for(const pt of shown)ctx.lineTo(pt[0],pt[1]);ctx.lineTo(shown.at(-1)[0],Y(minY));ctx.closePath();ctx.fillStyle=fill;ctx.fill();}
  ctx.beginPath();shown.forEach(([x,y],i)=>i?ctx.lineTo(x,y):ctx.moveTo(x,y));ctx.setLineDash(line.dashed?[5,5]:[]);
  ctx.strokeStyle=line.color;ctx.lineWidth=line.width??2.2;
  if(!line.dashed){ctx.save();ctx.shadowColor=line.color;ctx.shadowBlur=7;ctx.globalAlpha=.38;ctx.lineWidth=(line.width??2.2)+2.5;ctx.stroke();ctx.restore();}
  ctx.stroke();ctx.setLineDash([]);
 }
 const hi=hoverIndices[id];const cursor=(hi!==undefined?hi:(options.cursor!==undefined?options.cursor:undefined));
 if(cursor!==undefined && options.phases){const i=Math.max(0,Math.min(N-1,Math.round(cursor))),cx=X(s[i]);
  ctx.beginPath();ctx.moveTo(cx,t);ctx.lineTo(cx,t+ph);ctx.strokeStyle='rgba(240,248,255,.85)';ctx.lineWidth=1;ctx.setLineDash([4,4]);ctx.stroke();ctx.setLineDash([]);
  for(const line of lines){const yy=line.right?RY(line.values[i]):Y(line.values[i]);ctx.beginPath();ctx.arc(cx,yy,5,0,2*Math.PI);ctx.fillStyle='#0b1827';ctx.fill();ctx.lineWidth=2.5;ctx.strokeStyle=line.color;ctx.stroke();ctx.beginPath();ctx.arc(cx,yy,2,0,2*Math.PI);ctx.fillStyle='#fff';ctx.fill();}
 }
 if(options.right){ctx.fillStyle='#7ab6ff';ctx.textAlign='right';for(let j=0;j<=4;j++)ctx.fillText((370-j*185).toFixed(0),w-2,t+j*ph/4+4);}
}
function hexAlpha(hex,a){if(/^#[0-9a-f]{6}$/i.test(hex)){const v=parseInt(hex.slice(1),16);return `rgba(${v>>16},${(v>>8)&255},${v&255},${a})`;}return hex;}
// Tire readings are intentionally qualitative synthetic indicators, NOT a thermal model.
// They react to braking / speed only to teach how monitoring could be visualized.
function updateSystems(){
 const cv=$('systemCar');if(!cv||!result)return;
 const {ctx,w,h}=prepare(cv),i=Math.max(0,Math.min(N-1,currentIndex));
 const speed=result.v[i],brake=braking[i],regen=result.rec[i]>1e-8,deploy=result.dep[i]>1e-8;
 const tBase=55+30*Math.min(1,speed/320)+(brake?16:0);
 const temps=[tBase+2,tBase+4,tBase-3,tBase-1].map(v=>Math.round(v));
 const tempColor=t=>t<70?'#4ac9ff':t<90?'#68e8a3':t<103?'#ffc458':'#ff685b';
 ctx.save();ctx.translate(w/2,h/2);ctx.scale(Math.min(w/200,h/195)*1.15,Math.min(w/200,h/195)*1.15);ctx.rotate(-Math.PI/2);
 // Large F1 car uses the same procedural vector model as the track.
 drawCar(ctx,0,0,0,580,580);
 // Tire indicator rings, deliberately schematic (wheel layout: front on right in local coords).
 const positions=[[-57,-28],[-57,28],[55,-28],[55,28]];
 // Draw temperature markers in panel coordinates, independent of the vehicle geometry.
 ctx.restore();
 const markers=[[w*.30,h*.29],[w*.70,h*.29],[w*.30,h*.74],[w*.70,h*.74]];
 markers.forEach(([x,y],k)=>{ctx.beginPath();ctx.arc(x,y,8,0,Math.PI*2);ctx.fillStyle=tempColor(temps[k]);ctx.shadowColor=tempColor(temps[k]);ctx.shadowBlur=12;ctx.fill();ctx.shadowBlur=0;ctx.strokeStyle='#08131e';ctx.lineWidth=2;ctx.stroke();});
 $('tireReadouts').innerHTML=['FL','FR','RL','RR'].map((name,k)=>`<div class="tire-chip"><span style="color:${tempColor(temps[k])}">● ${name}</span><b>${temps[k]}°C</b></div>`).join('');
 const flow=$('energyFlow');const power=regen?Math.round(result.rec[i]/Math.max(i>0?result.t[i]-result.t[i-1]:result.t[1]-result.t[0],.001)*1000):deploy?Math.round(result.power[i]):0;
 const phase=regen?'REGENERATING':deploy?'DEPLOYING':brake?'FRICTION BRAKING':'NO ERS TRANSFER';
 flow.className='energy-flow'+(deploy?' deploying':'');
 const left=regen?'BRAKES':deploy?'BATTERY':'WHEELS';const mid='MGU-K';const right=regen?'BATTERY':deploy?'WHEELS':'BATTERY';
 flow.innerHTML=`<div class="flow-node">${left}<strong>${regen?'KINETIC':deploy?result.E[i].toFixed(2)+' MJ':'—'}</strong></div><div class="flow-arrow ${regen||deploy?'active':''}">→</div><div class="flow-node">${mid}<strong>${power} kW</strong></div><div class="flow-arrow ${regen||deploy?'active':''}">→</div><div class="flow-node">${right}<strong>${regen?result.E[i].toFixed(2)+' MJ':deploy?'DRIVE':'—'}</strong></div><div class="flow-status">${phase} · Battery ${result.E[i].toFixed(2)} MJ · ${regen?'Braking energy → electrical storage':deploy?'Battery → MGU-K → wheel assistance':'No modeled electrical energy transfer'}</div>`;
}
function updateMetrics(){const i=currentIndex,R=result;const sum=(arr)=>arr.slice(0,i+1).reduce((a,b)=>a+b,0);const data=[['ELAPSED LAP TIME',R.t[i].toFixed(2)+' s'],['CURRENT LAP DISTANCE',Math.round(R.s[i])+' / '+L+' m'],['CURRENT SPEED',Math.round(R.v[i])+' km/h'],['MAX SPEED',Math.round(R.maxSpeed)+' km/h'],['ENERGY RECOVERED',sum(R.rec).toFixed(3)+' MJ'],['ENERGY DEPLOYED',sum(R.dep).toFixed(3)+' MJ'],['BATTERY ENERGY',R.E[i].toFixed(3)+' / 4.0 MJ'],['ENERGY BALANCE RESIDUAL',R.residual.toExponential(1)+' MJ'],['BRAKING ENERGY ACCOUNTING RESIDUAL',R.brakeResidual.toExponential(1)+' MJ']];$('metrics').innerHTML=data.map(([a,b])=>`<div class="metric">${a}<b>${b}</b></div>`).join('');updateSystems();}
const hoverIndices={};
const chartDefinitions={speedChart:{series:()=>[{label:'Speed',unit:'km/h',values:result.v,color:colors.blue,width:2.3},{label:'Speed envelope',unit:'km/h',values:result.base,color:'#a0b1c7',dashed:true}],options:{maxY:350}},energyChart:{series:()=>[{label:'Battery energy',unit:'MJ',values:result.E,color:colors.green},{label:'Reserve target',unit:'MJ',values:Array(N).fill(result.P.reserve),color:colors.amber,dashed:true}],options:{maxY:4.2}},deployChart:{series:()=>[{label:'Deployment power',unit:'kW',values:result.power.map(x=>Math.max(0,x)),color:colors.blue}],options:{maxY:370}},regenChart:{series:()=>[{label:'Regenerative power',unit:'kW',values:result.power.map(x=>Math.max(0,-x)),color:colors.green}],options:{maxY:370}}};
function phaseAt(i){return result.rec[i]>1e-8?'RECOVERING':result.dep[i]>1e-8?'DEPLOYING':braking[i]?'BRAKING (NO RECOVERY)':'ACCELERATING / COASTING';}
function setupTelemetryLegends(){for(const [id,d] of Object.entries(chartDefinitions)){
 const canvas=$(id),panel=canvas.closest('.chart');if(!panel||panel.querySelector('.chart-legend'))continue;
 const legend=document.createElement('div');legend.className='chart-legend';
 legend.innerHTML=d.series().map(line=>`<span class="legend-item"><i style="--legend-color:${line.color}"></i>${line.label}</span>`).join('')+`<span class="legend-tip">● Hover to inspect</span>`;
 panel.insertBefore(legend,canvas);
 }}
setupTelemetryLegends();
function drawTelemetryCharts(){for(const [id,d] of Object.entries(chartDefinitions)){chart(id,d.series(),{...d.options,phases:true,liveEnd:(running||paused)?currentIndex:undefined,cursor:(running||paused)?currentIndex:(id==='speedChart'?currentIndex:undefined)});}}
function updateLearning(){const R=result,P=R.P;const min=Math.min(...R.E),reservePass=min>=P.reserve-1e-6;const maxPossible=P.pmax*P.deploy;const full=R.E.filter(v=>v>=P.cap-1e-6).length;const losses=R.totalConversion+R.totalDeployLoss;
 const items=[['YOUR INPUTS',`${P.strategy}; ${Math.round(P.deploy*100)}% deployment (up to ${maxPossible.toFixed(0)} kW requested before strategy weighting); ${Math.round(P.regen*100)}% regeneration; ${P.reserve.toFixed(2)} MJ reserve.`],['LAP OUTCOME',`${R.lap.toFixed(3)} s; ${R.totalRec.toFixed(3)} MJ recovered; ${R.totalDep.toFixed(3)} MJ drawn for deployment; ${R.E.at(-1).toFixed(3)} MJ remaining.`],['BATTERY CHECK',`Minimum ${min.toFixed(3)} MJ; ${reservePass?'reserve maintained':'reserve target breached'}; ${full} sampled points at full capacity. Electrical recovery and deployment are capped at ${P.pmax} kW.`],['ENGINEERING INTERPRETATION',`${R.totalBrake.toFixed(3)} MJ modeled braking energy; ${R.totalRec.toFixed(3)} MJ stored electrically, subject to driven-axle share, efficiency, MGU-K limit and battery headroom. ${losses.toFixed(3)} MJ modeled conversion/deployment losses. Increasing a slider does not guarantee a faster lap: braking opportunity, speed envelope and storage constraints can be limiting.`]];
 $('learningSummary').innerHTML=items.map(([a,b])=>`<div class="learning-item"><strong>${a}</strong><p>${b}</p></div>`).join('');
 $('inputPreview').textContent=`Max requested electrical deployment: ${maxPossible.toFixed(0)} kW (strategy-dependent). Protected reserve: ${(P.reserve/P.cap*100).toFixed(0)}% of battery capacity. Final: ${R.E.at(-1).toFixed(2)} MJ.`;
}
function drawAll(){trackDraw('trackMap',true);trackDraw('homeMap',false);drawTelemetryCharts();updateMetrics();updateLearning();renderCompareChart();renderChallengeChart();renderStudyChart();}
function tooltipAt(e,id){const canvas=$(id),rect=canvas.getBoundingClientRect();const x=e.clientX-rect.left;const i=Math.max(0,Math.min(N-1,Math.round((x-52)/(rect.width-52-18)*(N-1))));hoverIndices[id]=i;let tip=$('chartTooltip');if(!tip){tip=document.createElement('div');tip.id='chartTooltip';tip.className='chart-tooltip';document.body.appendChild(tip);}const rows=chartDefinitions[id].series().map(line=>`<div>${line.label}: <b>${line.values[i].toFixed(3)} ${line.unit}</b></div>`).join('');tip.innerHTML=`<b>${s[i].toFixed(1)} m · ${result.t[i].toFixed(2)} s</b><div>${phaseAt(i)}</div>${rows}<div>Recovered: ${result.rec[i].toFixed(4)} MJ · Deployed: ${result.dep[i].toFixed(4)} MJ</div>`;tip.style.display='block';tip.style.left=Math.min(window.innerWidth-285,e.clientX+16)+'px';tip.style.top=Math.max(10,e.clientY-90)+'px';drawTelemetryCharts();}
for(const id of Object.keys(chartDefinitions)){const el=$(id);el.addEventListener('mousemove',e=>tooltipAt(e,id));el.addEventListener('mouseleave',()=>{delete hoverIndices[id];const tip=$('chartTooltip');if(tip)tip.style.display='none';drawTelemetryCharts();});}
const helpText={strategy:'Controls WHEN assistance is requested: Aggressive favors high deployment, Balanced spreads it, Conservative uses less, and Low-Speed Priority emphasizes slower sections. Strategy weights the deployment-intensity setting.',deploy:'Sets the requested fraction of the 350 kW MGU-K electrical limit. 85% means up to 297.5 kW before strategy weighting. Actual deployment may be lower due to available charge, reserve and driving conditions.',regen:'Controls how much of the model’s available driven-axle braking energy is requested for regeneration. 100% does not mean all braking energy is recovered: efficiency, the 350 kW limit, and battery capacity still apply.',reserve:'Sets the minimum battery energy protected from deployment (0 to 1 MJ). For example, 0.40 MJ means the controller avoids drawing below 10% of the 4 MJ capacity. This is a user-selected design constraint, not a universal F1 requirement.'};
document.querySelectorAll('[data-help]').forEach(b=>b.addEventListener('click',()=>{$('controlHelp').textContent=helpText[b.dataset.help];}));
$('speedChart').addEventListener('click',e=>{if(running||paused)return;const rect=e.currentTarget.getBoundingClientRect(),x=e.clientX-rect.left;currentIndex=nearest(Math.max(0,Math.min(L,(x-52)/(rect.width-52-18)*L)));carPosition=currentIndex;drawAll();});
// Visual playback controls: run, pause/resume and reset.
// The 30-second baseline affects only presentation, never model results.
const playbackDurationMs=30000;
let lapTimer=null,paused=false,elapsedVisualMs=0,previousTickTime=0;
function stopLapTimer(){
 if(lapTimer!==null){clearInterval(lapTimer);lapTimer=null;}
}
function setLapButtons(){
 $('run').disabled=running || paused;
 $('pauseLap').disabled=!running && !paused;
 $('pauseLap').textContent=paused?'▶ RESUME':'⏸ PAUSE';
}
function refreshLapFrame(){
 trackDraw('trackMap',true);
 updateMetrics();
 drawTelemetryCharts();
}
function completeLap(){
 stopLapTimer();
 running=false;paused=false;
 currentIndex=N-1;carPosition=N-1;
 elapsedVisualMs=playbackDurationMs;
 $('status').textContent=`FINISHED ${result.lap.toFixed(2)} s`;
 setLapButtons();
 if(challengeActive)checkChallenge(result);
 drawAll();
}
function lapTick(){
 if(!running || paused)return;
 try{
  const now=performance.now();
  const delta=Math.max(0,Math.min(200,now-previousTickTime));
  previousTickTime=now;
  const rate=Math.max(1,Math.min(5,Number($('playbackSpeed').value)||1));
  elapsedVisualMs=Math.min(playbackDurationMs,elapsedVisualMs+delta*rate);
  const progress=elapsedVisualMs/playbackDurationMs;
  carPosition=progress*(N-1);
  currentIndex=Math.min(N-1,Math.floor(carPosition));
  refreshLapFrame();
  $('status').textContent=`ON TRACK ${result.t[currentIndex].toFixed(2)} s / ${result.lap.toFixed(2)} s`;
  if(progress>=1)completeLap();
 }catch(error){
  console.error('Animated lap stopped:',error);
  stopLapTimer();running=false;paused=false;setLapButtons();
  $('status').textContent='ANIMATION ERROR — PRESS RUN TO RETRY';
 }
}
$('run').onclick=()=>{
 if(running || paused)return;
 stopLapTimer();
 try{
  result=simulate(params());
  currentIndex=0;carPosition=0;elapsedVisualMs=0;
  showTab('race');
 }catch(error){
  console.error('Unable to initialize animated lap:',error);
  running=false;paused=false;setLapButtons();
  $('status').textContent='ANIMATION ERROR — CHECK CONSOLE';
  return;
 }
 running=true;paused=false;previousTickTime=performance.now();
 setLapButtons();
 lapTimer=setInterval(lapTick,1000/30);
 lapTick();
};
$('pauseLap').onclick=()=>{
 if(running && !paused){
  running=false;paused=true;stopLapTimer();
  $('status').textContent=`PAUSED AT ${result.t[currentIndex].toFixed(2)} s — ${Math.round(result.s[currentIndex])} m`;
  setLapButtons();
  refreshLapFrame();
 }else if(paused){
  paused=false;running=true;previousTickTime=performance.now();
  setLapButtons();
  lapTimer=setInterval(lapTick,1000/30);
  lapTick();
 }
};
$('resetLap').onclick=()=>{
 stopLapTimer();running=false;paused=false;
 elapsedVisualMs=0;currentIndex=0;carPosition=0;
 result=simulate(params());
 $('status').textContent='LAP RESET — READY TO RUN';
 setLapButtons();
 drawAll();
};
setLapButtons();
function row(R){return [R.strategy,R.lap.toFixed(4),R.totalRec.toFixed(4),R.totalDep.toFixed(4),R.E.at(-1).toFixed(4),R.maxSpeed.toFixed(1)];}
function renderCompare(){const tbody=$('compareRows');tbody.innerHTML=saved.map(R=>'<tr>'+row(R).map(v=>'<td>'+v+'</td>').join('')+'</tr>').join('');renderCompareChart();}
$('save').onclick=()=>{saved.push(result);renderCompare();$('status').textContent='RESULT SAVED';};
$('compareMode').onchange=()=>{saved=[];renderCompare();$('compareInfo').textContent=$('compareMode').value==='Default Settings'?'Baseline: 85% deployment | 100% regeneration | 0.40 MJ reserve':`Your settings: ${$('deploy').value}% deployment | ${$('regen').value}% regeneration | ${(+ $('reserve').value).toFixed(2)} MJ reserve`;};
$('runAll').onclick=()=>{const P=params();if($('compareMode').value==='Default Settings')Object.assign(P,{deploy:.85,regen:1,reserve:.4});saved=strategies.map(strategy=>simulate({...P,strategy}));renderCompare();showTab('compare');$('status').textContent='4 STRATEGIES COMPARED';};$('clearRuns').onclick=()=>{saved=[];renderCompare();};
function renderCompareChart(){const canvas=$('compareChart');if(!canvas||!canvas.getBoundingClientRect().width)return;const {ctx,w,h}=prepare(canvas);if(!saved.length){ctx.fillStyle='#90a7bd';ctx.font='14px Arial';ctx.fillText('Run all strategies or save individual results to compare.',18,35);return;}const left=60,bottom=h-35,top=20,barW=Math.min(100,(w-90)/saved.length*.56),gap=(w-90)/saved.length;const max=Math.max(...saved.map(x=>x.lap))+1;ctx.strokeStyle='#4b5d72';ctx.beginPath();ctx.moveTo(left,top);ctx.lineTo(left,bottom);ctx.lineTo(w-15,bottom);ctx.stroke();saved.forEach((R,i)=>{const x=left+i*gap+gap/2,y=bottom-R.lap/max*(bottom-top);ctx.fillStyle='#3c9ef0';ctx.fillRect(x-barW/2,y,barW,bottom-y);ctx.fillStyle='#fff';ctx.font='bold 12px Arial';ctx.textAlign='center';ctx.fillText(R.lap.toFixed(3)+' s',x,Math.max(14,y-6));ctx.fillStyle='#adc3d8';ctx.font='10px Arial';ctx.fillText(R.strategy,x,bottom+15);});}
const targets={Easy:83,Medium:82,Hard:81.85};$('difficulty').onchange=()=>{$('target').textContent=targets[$('difficulty').value].toFixed(2)+' s';if(challengeActive)$('challengeResults').textContent='Selection changed. Press ACTIVATE CHALLENGE to apply the new target.';};
$('activate').onclick=()=>{challengeActive=true;challengeTarget=targets[$('difficulty').value];$('challengeResults').innerHTML=`ACTIVE: ${$('difficulty').value.toUpperCase()}<br>Target ${challengeTarget.toFixed(2)} s or faster<br>Minimum finishing battery 0.40 MJ<br>Go to LIVE LAP and run the simulation.`;$('status').textContent='CHALLENGE ACTIVE';preview();showTab('race');};
$('disable').onclick=()=>{challengeActive=false;challengeLast=null;$('challengeResults').textContent='Challenge disabled. Vehicle hardware remains fixed.';renderChallengeChart();};
function checkChallenge(R){challengeLast=R;const timePass=R.lap<=challengeTarget,chargePass=R.E.at(-1)>=.4-1e-8,bounds=R.E.every(v=>v>=-1e-8&&v<=4+1e-8);const pass=timePass&&chargePass&&bounds;$('challengeResults').innerHTML=`<b>${pass?'PASS: CHALLENGE COMPLETED!':'TRY AGAIN: CHALLENGE NOT MET'}</b><p>Lap: ${R.lap.toFixed(3)} s / goal ${challengeTarget.toFixed(3)} s — ${timePass?'PASS':'FAIL'}</p><p>Finish battery: ${R.E.at(-1).toFixed(3)} MJ / minimum 0.400 MJ — ${chargePass?'PASS':'FAIL'}</p><p>Battery bounds: ${bounds?'PASS':'FAIL'}</p><p>Recovered: ${R.totalRec.toFixed(3)} MJ | Deployed: ${R.totalDep.toFixed(3)} MJ</p>`;}
function renderChallengeChart(){if(!challengeLast)return;chart('challengeChart',[{values:challengeLast.E,color:colors.green}],{maxY:4.2});}
let studyResults=[];$('studyRun').onclick=()=>{const P={...params(),strategy:'Conservative',deploy:.85,regen:1,reserve:.4,etaD:.9};studyResults=[.5,.7,.9].map(etaR=>simulate({...P,etaR}));$('studyRows').innerHTML=studyResults.map((R,i)=>`<tr><td>${[50,70,90][i]}%</td><td>${R.lap.toFixed(4)}</td><td>${R.totalRec.toFixed(4)}</td><td>${R.totalDep.toFixed(4)}</td><td>${R.E.at(-1).toFixed(4)}</td><td>${(R.totalConversion+R.totalDeployLoss).toFixed(4)}</td></tr>`).join('');$('studyState').textContent='Completed: recovery efficiency only varied';$('status').textContent='RECOVERY EFFICIENCY STUDY COMPLETE';renderStudyChart();};
function renderStudyChart(){if(!studyResults.length)return;const times=studyResults.map(x=>x.lap);chart('studyChart',[{x:[50,70,90],values:times,color:colors.blue,width:3}],{minX:45,maxX:95,minY:Math.min(...times)-.01,maxY:Math.max(...times)+.01,yDigits:3});}
$('deployStudyRun').onclick=()=>{const P=params();const levels=[0,.25,.5,.75,1],runs=levels.map(deploy=>simulate({...P,deploy}));$('deployStudyRows').innerHTML=runs.map((R,i)=>`<tr><td>${Math.round(levels[i]*100)}%</td><td>${R.lap.toFixed(4)}</td><td>${R.totalRec.toFixed(4)}</td><td>${R.totalDep.toFixed(4)}</td><td>${R.E.at(-1).toFixed(4)}</td><td>${Math.min(...R.E).toFixed(4)}</td><td>${Math.min(...R.E)>=P.reserve-1e-6?'YES':'NO'}</td></tr>`).join('');const valid=runs.filter(R=>Math.min(...R.E)>=P.reserve-1e-6),best=valid.reduce((a,b)=>!a||b.lap<a.lap?b:a,null);$('deployStudyFeedback').textContent=`Holding ${P.strategy}, ${Math.round(P.regen*100)}% regeneration and ${P.reserve.toFixed(2)} MJ reserve fixed: ${best?'Fastest tested reserve-compliant setting was '+Math.round(best.P.deploy*100)+'% deployment at '+best.lap.toFixed(4)+' s.':'No tested setting satisfied the reserve.'} This is a five-point sweep, not a continuous optimum; increasing intensity can hit the battery reserve and stop adding assistance.`;};
$('regenStudyRun').onclick=()=>{const P=params(),levels=[.25,.5,.75,1],runs=levels.map(regen=>simulate({...P,regen}));$('regenStudyRows').innerHTML=runs.map((R,i)=>`<tr><td>${Math.round(levels[i]*100)}%</td><td>${R.lap.toFixed(4)}</td><td>${R.totalRec.toFixed(4)}</td><td>${R.totalDep.toFixed(4)}</td><td>${R.E.at(-1).toFixed(4)}</td><td>${R.E.filter(v=>v>=P.cap-1e-6).length}</td></tr>`).join('');const low=runs[0],high=runs.at(-1);$('regenStudyFeedback').textContent=`With deployment fixed at ${Math.round(P.deploy*100)}%, raising regeneration from 25% to 100% changed recovered energy by ${(high.totalRec-low.totalRec).toFixed(3)} MJ, deployed energy by ${(high.totalDep-low.totalDep).toFixed(3)} MJ, and finishing battery by ${(high.E.at(-1)-low.E.at(-1)).toFixed(3)} MJ. More regeneration can replenish the battery, enabling later deployment; if deployment or charge capacity is already limiting, extra regeneration may leave more energy unused rather than improve lap time. Lap time changed by ${(high.lap-low.lap).toFixed(4)} s in this model.`;};
window.addEventListener('resize',()=>requestAnimationFrame(drawAll));requestAnimationFrame(drawAll);
// Expose the deterministic model for automated validation and classroom inspection.
window.MonzaERS={simulate,defaults,base,braking,brakeS,cornerS,s};
