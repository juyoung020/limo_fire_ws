// 시연 모드: 로봇 없이 앱을 보여 줄 때 서버 대신 같은 모양의 상태를 만든다.
// 지도는 2026-12-14 실물 SLAM 기록(미로), 로봇 움직임·센서·사람·불·카메라는 모두 가상.
const demo=(()=>{
const M={"w":95,"h":144,"res":0.05,"o":[-2.16,-1.63],"rle":[2,352,1,1,2,64,1,39,2,49,1,31,0,1,2,1,1,2,2,1,0,1,1,11,2,30,1,26,2,2,0,29,2,1,0,3,2,1,1,5,2,26,1,16,2,6,0,44,1,4,2,23,1,4,2,1,0,64,2,1,1,3,2,21,1,3,2,1,0,68,2,1,1,3,2,18,1,3,0,71,2,1,1,3,2,16,1,2,2,1,0,73,1,3,2,15,1,2,2,1,0,74,2,1,1,4,2,13,1,2,0,77,1,3,2,13,1,1,0,79,1,3,2,12,1,1,0,80,1,2,2,11,1,2,0,80,2,1,1,2,2,10,1,2,0,80,1,3,2,10,1,2,0,81,1,2,2,10,1,2,0,81,2,1,1,1,2,10,1,2,0,81,2,1,1,1,2,10,1,2,0,82,1,2,2,9,1,2,0,82,1,2,2,9,1,2,0,82,1,2,2,9,1,2,0,82,1,2,2,9,1,2,0,82,1,2,2,9,1,2,0,82,1,2,2,9,1,1,2,1,0,83,1,1,2,9,1,1,2,1,0,82,2,1,1,1,2,9,1,2,0,82,1,3,2,8,1,2,0,82,1,2,2,9,1,2,0,83,1,1,2,9,1,2,0,82,2,1,1,1,2,9,1,2,0,82,1,2,2,9,1,2,0,83,1,1,2,9,1,2,0,83,1,1,2,9,1,2,0,82,2,1,1,1,2,9,1,2,0,82,1,2,2,9,1,2,0,83,1,1,2,9,1,2,0,83,1,1,2,9,1,2,0,82,2,1,1,2,2,8,1,1,2,1,0,82,2,1,1,2,2,8,1,1,0,84,1,2,2,7,1,2,0,84,1,2,2,7,1,2,0,84,1,2,2,7,1,2,0,84,1,2,2,7,1,2,0,84,1,2,2,7,1,2,0,84,1,2,2,7,1,2,0,84,1,2,2,7,1,2,0,84,1,2,2,7,1,2,0,84,1,2,2,7,1,2,0,38,2,2,0,44,1,2,2,7,1,2,0,38,1,4,2,1,0,41,1,2,2,8,1,1,0,38,1,5,0,41,1,3,2,7,1,1,2,1,0,37,2,1,1,2,2,1,0,42,1,3,2,7,1,2,0,38,2,1,1,1,0,43,2,1,1,2,2,7,1,2,0,83,1,3,2,7,1,2,0,83,1,3,2,7,1,2,0,84,1,2,2,7,1,2,0,83,2,1,1,2,2,7,1,2,0,83,1,3,2,7,1,2,0,83,1,3,2,7,1,2,0,83,2,1,1,2,2,7,1,2,0,83,2,1,1,2,2,7,1,2,0,84,1,2,2,7,1,2,0,84,1,2,2,7,1,2,0,84,1,2,2,7,1,2,0,84,1,2,2,7,1,2,0,84,1,2,2,7,1,2,0,84,1,2,2,7,1,2,0,84,1,2,2,7,1,2,0,83,2,1,1,2,2,7,1,2,0,84,1,2,2,7,1,2,0,84,1,2,2,7,1,2,0,84,1,2,2,7,1,2,0,83,2,1,1,2,2,7,1,2,0,83,2,1,1,2,2,7,1,2,0,83,1,1,2,1,1,1,2,7,1,2,0,84,1,2,2,7,1,2,2,1,0,82,2,1,1,2,2,7,1,3,0,82,1,2,2,9,1,2,0,82,1,2,2,9,1,2,0,83,1,1,2,9,1,2,0,37,2,1,0,44,1,3,2,8,1,3,0,35,2,1,1,3,0,42,1,2,2,10,1,2,0,35,1,4,2,1,0,41,1,2,2,10,1,2,0,35,1,1,2,3,0,42,1,2,2,10,1,2,0,35,1,3,0,43,2,1,1,1,2,11,1,2,0,36,2,1,0,43,1,2,2,11,1,2,0,80,1,2,2,12,1,2,0,80,1,1,2,12,1,2,0,79,1,2,2,13,1,2,0,78,1,2,2,13,1,2,2,1,0,78,1,1,2,14,1,2,0,77,2,1,1,1,2,15,1,2,0,76,1,2,2,15,1,3,0,76,1,1,2,16,1,3,0,75,1,1,2,17,1,3,0,73,1,2,2,18,1,3,0,72,1,2,2,20,1,3,0,70,1,2,2,21,1,3,2,1,0,68,1,2,2,23,1,3,0,67,1,2,2,24,1,3,2,1,0,65,1,2,2,26,1,3,2,1,0,62,1,1,2,1,1,1,2,28,1,3,2,1,0,60,2,1,1,2,2,30,1,3,2,1,0,58,2,1,1,1,2,33,1,3,0,57,2,36,1,3,0,56,1,2,2,35,1,3,0,55,1,2,2,36,1,2,2,1,0,53,2,2,1,1,2,37,1,3,0,52,1,3,2,38,1,2,0,53,1,1,2,39,1,2,0,52,2,1,1,1,2,39,1,2,0,52,1,2,2,40,1,2,0,51,1,2,2,40,1,2,0,49,2,1,0,1,1,2,2,40,1,2,0,50,2,2,1,1,2,41,1,2,0,48,2,1,1,2,2,42,1,2,0,49,1,2,2,42,1,2,2,1,0,48,1,2,2,43,1,2,0,48,1,2,2,43,1,2,0,48,1,2,2,44,1,1,0,48,2,47,1,1,2,1,0,47,2,46,1,3,0,46,2,47,1,3,0,45,2,48,1,3,0,44,2,49,1,3,0,44,2,49,1,3,0,43,2,50,1,3,0,42,2,50,1,4,0,42,2,50,1,4,0,41,2,51,1,3,2,1,0,40,2,1,1,1,2,50,1,4,0,39,2,1,1,1,2,52,1,4,2,1,0,36,1,1,2,55,1,6,0,3,2,1,0,29,1,2,2,55,1,12,2,1,0,3,2,1,0,19,1,4,2,62,1,12,2,1,0,11,1,1,0,2,1,5,2,71,1,12,2,2,1,8,2,78,1,12,2,297]};
const W=M.w,H=M.h,R=M.res,[OX,OY]=M.o,N=W*H,truth=new Uint8Array(N);{let i=0;for(let k=0;k<M.rle.length;k+=2)for(let n=M.rle[k+1];n--;)truth[i++]=M.rle[k]}
const cell=(x,y)=>{const c=Math.floor((x-OX)/R),r=Math.floor((y-OY)/R);return c<0||r<0||c>=W||r>=H?-1:r*W+c};
const FIRE=[.45,4.55],PEOPLE=[[-1.25,2.75],[1.75,-.75]],HOME=[0,0];
const TOUR=[[1.3,.4],[1.45,2.2],[1.15,3.6]],SWEEP=[[-.2,3.7],[-.75,2.1],[-1.2,.4],[-.6,-.75],[.85,-.6]];
// 로봇 반지름만큼 벽과 사람·불에서 떨어진 칸만 지나간다
const block=new Uint8Array(N);
for(let i=0;i<N;i++)if(truth[i]===1){const c=i%W,r=i/W|0;for(let y=-6;y<=6;y++)for(let x=-6;x<=6;x++)if(x*x+y*y<=36&&c+x>=0&&c+x<W&&r+y>=0&&r+y<H)block[(r+y)*W+c+x]=1}
for(let i=0;i<N;i++){const x=OX+(i%W+.5)*R,y=OY+((i/W|0)+.5)*R;if(truth[i]===2||[FIRE,...PEOPLE].some(p=>Math.hypot(p[0]-x,p[1]-y)<.45))block[i]=1}
function plan(a,b){
 const s=cell(...a),t=cell(...b),g=new Float32Array(N).fill(1e9),from=new Int32Array(N).fill(-1),open=[[0,s]];g[s]=0;
 while(open.length){let j=0;for(let i=1;i<open.length;i++)if(open[i][0]<open[j][0])j=i;const[,n]=open.splice(j,1)[0];if(n===t)break;
  for(const[dx,dy]of[[1,0],[-1,0],[0,1],[0,-1],[1,1],[1,-1],[-1,1],[-1,-1]]){const m=n+dx+dy*W;if(m<0||m>=N||block[m]&&m!==t)continue;const c=g[n]+Math.hypot(dx,dy);if(c<g[m]-1e-4){if(g[m]>1e8||1)open.push([c+Math.hypot(m%W-t%W,(m/W|0)-(t/W|0)),m]);g[m]=c;from[m]=n}}}
 const p=[];for(let n=t;n>=0;n=from[n])p.push([OX+(n%W+.5)*R,OY+((n/W|0)+.5)*R]);p.reverse();
 if(p.length<2)return[a,b];
 const q=p.map((_,i)=>{const w=p.slice(Math.max(0,i-5),i+6);return[w.reduce((s,v)=>s+v[0],0)/w.length,w.reduce((s,v)=>s+v[1],0)/w.length]});q[q.length-1]=b;return q;
}
function ray(x,y,a,max=12){const dx=Math.cos(a)*.025,dy=Math.sin(a)*.025;for(let d=0,n=max/.025;n--;d+=.025){x+=dx;y+=dy;const i=cell(x,y);if(i<0)return max;if(truth[i]===1)return d}return max}
const sees=(p,q)=>ray(p[0],p[1],Math.atan2(q[1]-p[1],q[0]-p[0]))>Math.hypot(q[0]-p[0],q[1]-p[1])-.1;
const wrap=a=>Math.atan2(Math.sin(a),Math.cos(a)),rnd=s=>(Math.random()-.5)*s;

let Z,known,rev=0,emitS,emitM,evN=0,first=true;
function reset(){
 known=new Uint8Array(N).fill(2);
 Z={p:[0,0,Math.PI/2],v:0,w:0,t:0,step:'explore',k:0,path:null,wait:0,smoke:0,smokeOn:false,act:false,spin:0,fires:[],people:[],ev:[],estop:0,ret:'none',speaker:0,shot:0,ball:0,home:HOME,saved:null,reset:true,top:Z?.top||.4};
 say('info','로봇이 들어감, 탐사 시작');
}
const say=(k,s)=>{Z.ev.unshift({n:++evN,t:Date.now(),k,s});Z.ev.length=Math.min(Z.ev.length,40)};
const goal=q=>{Z.path=plan(Z.p.slice(0,2),q)};
function drive(dt){ // 길을 따라감. 다 가면 true
 if(!Z.path)return true;const p=Z.p;
 while(Z.path.length>1&&Math.hypot(Z.path[0][0]-p[0],Z.path[0][1]-p[1])<.18)Z.path.shift();
 const q=Z.path[0],d=Math.hypot(q[0]-p[0],q[1]-p[1]);if(Z.path.length===1&&d<.06){Z.path=null;Z.v=Z.w=0;return true}
 const e=wrap(Math.atan2(q[1]-p[1],q[0]-p[0])-p[2]),w=Math.max(-1.6,Math.min(1.6,e*3)),v=Math.abs(e)>.7?0:Z.top*Math.cos(e);
 Z.w+=(w-Z.w)*Math.min(1,dt*8);Z.v+=(v-Z.v)*Math.min(1,dt*5);return false;
}
function find(){
 for(const q of PEOPLE)if(!Z.people.includes(q)&&Math.hypot(q[0]-Z.p[0],q[1]-Z.p[1])<1.25&&sees(Z.p,q)){Z.people.push(q);say('person',`사람 발견, 모두 ${Z.people.length}명`)}
 if(!Z.fires.length&&Math.hypot(FIRE[0]-Z.p[0],FIRE[1]-Z.p[1])<1.5&&sees(Z.p,FIRE)){Z.fires=[FIRE];Z.speaker=Math.max(Z.speaker,16);say('fire','불 발견, 모두 1곳')}
}
function tick(dt){
 Z.t+=dt;if(Z.ball&&(Z.ball+=dt)>.9)Z.ball=0;if(Z.estop){Z.estop+=dt;Z.v*=.55;Z.w*=.55;if(Math.abs(Z.v)<.01)Z.v=0;if(Math.abs(Z.w)<.02)Z.w=0}
 else if(Z.shot){Z.v=Z.w=0;Z.shot+=dt;if(Z.shot>4&&!Z.ball&&Z.shot-dt<=4)Z.ball=.001;if(Z.shot>4.5){Z.shot=0;say('fire','발사 끝 (맞았는지는 영상으로 확인)')}}
 else if(Z.ret==='going'){if(Z.wait>0){Z.wait-=dt;Z.v=Z.w=0}else if(!Z.path)goal(Z.home);else if(drive(dt)){Z.ret='arrived';Z.step='rest';Z.wait=20;say('info','복귀 지점 도착')}}
 else switch(Z.step){
  case'explore':if(!Z.path)goal(TOUR[Z.k]);if(drive(dt)&&++Z.k>=TOUR.length){Z.k=0;Z.step='fire';Z.wait=5;if(!Z.fires.length){Z.fires=[FIRE];say('fire','불 발견, 모두 1곳')}Z.speaker=Math.max(Z.speaker,16);say('info','대피 안내 방송 시작')}break;
  case'fire':{const e=wrap(Math.atan2(FIRE[1]-Z.p[1],FIRE[0]-Z.p[0])-Z.p[2]);Z.w=Math.max(-.9,Math.min(.9,e*2));Z.v=0;if((Z.wait-=dt)<3)Z.smokeOn=true;if(Z.wait<0){Z.step='spin';Z.act=true;Z.spin=0;say('info','연기 모드 켜짐')}break}
  case'spin':Z.w=1.1;Z.v=0;Z.spin+=1.1*dt;if(Z.spin>Math.PI*2){Z.w=0;Z.step='sweep';Z.k=0}break;
  case'sweep':find();if(Z.wait>0){Z.wait-=dt;Z.v=Z.w=0;break}if(!Z.path)goal(SWEEP[Z.k]);if(drive(dt)){Z.wait=2.5;if(++Z.k>=SWEEP.length){Z.step='rest';Z.wait=45;say('info',`수색 끝, 사람 ${Z.people.length}명, 불 1곳`)}}break;
  case'rest':Z.v=Z.w=0;if((Z.wait-=dt)<0)reset();break;
  case'idle':Z.v=Z.w=0;if((Z.wait-=dt)<0){Z.step=Z.saved;Z.wait=0;say('info','하던 일을 이어서 함')}break;
 }
 if(Z.speaker>0)Z.speaker-=dt;
 Z.smoke=Z.smokeOn?Math.min(1,Z.smoke+dt/6):Math.max(0,Z.smoke-dt/4);
 Z.p[2]=wrap(Z.p[2]+Z.w*dt);Z.p[0]+=Z.v*Math.cos(Z.p[2])*dt;Z.p[1]+=Z.v*Math.sin(Z.p[2])*dt;
}
function scan(){
 const out=[],p=Z.p;let seen=false;
 for(let i=0;i<150;i++){const a=i/150*Math.PI*2+p[2];let d=ray(p[0],p[1],a);const hit=d<12;
  if(Z.smoke>.5){d=Math.min(d,.25+Math.random()*1.1)}
  else if(hit||1)for(let s=0;s<=d+.06;s+=.04){const i=cell(p[0]+Math.cos(a)*s,p[1]+Math.sin(a)*s);if(i>=0&&known[i]!==truth[i]){for(const j of[i,i+1,i-1,i+W,i-W])if(known[j]!==truth[j]){known[j]=truth[j];seen=true}}}
  if(hit||Z.smoke>.5)out.push([p[0]+Math.cos(a)*d,p[1]+Math.sin(a)*d])}
 return[out,seen];
}
function mapJson(){const r=[];for(const v of known){const n=r.length;if(n&&r[n-2]===v)r[n-1]++;else r.push(v,1)}return{rev:++rev,w:W,h:H,res:R,o:[OX,OY,0],rle:r}}
const HF=55*Math.PI/180;
function thermal(){ // 32×24, 로봇 앞을 보는 열화상
 const p=Z.p,px=new Uint8Array(768),hot=[[FIRE,71,.3,.45],...PEOPLE.map(q=>[q,35.5,.2,.62])].map(([q,t,w,h])=>({d:Math.hypot(q[0]-p[0],q[1]-p[1]),b:wrap(Math.atan2(q[1]-p[1],q[0]-p[0])-p[2]),t,w,h,ok:sees(p,q)})).filter(o=>o.ok&&o.d<4&&Math.abs(o.b)<HF*.7);
 let max=0,at=[0,0];
 for(let i=0;i<768;i++){const u=(i%32-15.5)/32,v=((i/32|0)-11.5)/32;let t=21.5+v*1.5+rnd(.9);
  for(const o of hot){const f=32/(2*Math.tan(HF/2))/32,cx=-Math.tan(o.b)*f,sx=o.w/o.d*f,sy=o.h/o.d*f,cy=(.28-o.h/2)/o.d*f*.9,e=((u-cx)/sx)**2+((v-cy)/sy)**2;t=Math.max(t,22+(o.t-22)*Math.exp(-(e**1.6))/(1+o.d*.06)+rnd(.6))}
  if(t>max){max=t;at=[i%32,i/32|0]}px[i]=Math.round(t*2)}
 let s='';for(const b of px)s+=String.fromCharCode(b);return{w:32,h:24,px:btoa(s),max,at};
}
function state(){
 const p=Z.p,[sc]=lastScan,rad=[...PEOPLE].filter(q=>Math.hypot(q[0]-p[0],q[1]-p[1])<3&&Math.abs(wrap(Math.atan2(q[1]-p[1],q[0]-p[0])-p[2]))<Math.PI/3&&sees(p,q)).map(q=>[q[0]+rnd(.08),q[1]+rnd(.08)]);
 const rel=rad.map(q=>{const d=Math.hypot(q[0]-p[0],q[1]-p[1]),b=Math.atan2(q[1]-p[1],q[0]-p[0])-p[2];return[d*Math.cos(b),d*Math.sin(b)]});
 const left=Z.path?Z.path.reduce((s,q,i,a)=>s+(i?Math.hypot(q[0]-a[i-1][0],q[1]-a[i-1][1]):Math.hypot(q[0]-p[0],q[1]-p[1])),0):0;
 const on=Z.act,still=Z.v===0&&Z.w===0;
 const[mode,detail]=Z.estop?['비상정지','']:Z.shot?['발사',Z.shot>4?'공을 쏘는 중':'공을 장전하는 중. 비상정지를 누르면 취소됩니다']:Z.ret==='going'?['복귀',Z.path?`복귀 지점까지 ${left.toFixed(1)} m`:'다른 작업을 멈추는 중']:{explore:['탐사','지도를 만들며 이동하는 중'],fire:['화재 발견','대피 안내 방송을 하고 연기 모드로 바꾸는 중'],spin:['연기 모드','제자리에서 돌며 위치를 찾는 중'],sweep:['연기 속 수색',`경유지 ${Math.min(Z.k+1,SWEEP.length)}/${SWEEP.length}, ${Z.wait>0?'멈춰서 살펴보는 중':'이동하는 중'}`],rest:[on&&Z.ret!=='arrived'?'연기 모드':'대기',Z.ret==='arrived'?'복귀 지점에 도착했습니다':`수색 끝, 사람 ${Z.people.length}명을 찾았습니다`],idle:[on?'연기 모드':'대기','멈춰서 명령을 기다립니다']}[Z.step];
 const key=Z.estop?'stop':Z.shot?'fire':Z.ret==='going'?'home':{대기:'idle',탐사:'explore','화재 발견':'fire'}[mode]||'search',common=noStart();
 const sonar=[.35,-.35].map(a=>{const d=ray(p[0],p[1],p[2]+a,4);return d<3?d:null}),xy=q=>({x:q[0],y:q[1]}),a=()=>.05+Math.random()*.1;
 const r={pose:[...p],pose_age:.02,pose_by:on?'초음파·바퀴':'라이다',pose_unsure:false,vel:[Z.v,Z.w],mode,detail,auto:true,battery:11.9-Z.t*.0006,fault:0,chassis_age:.02,smoke:on,mission:!Z.estop&&Z.ret==='none',speaker:Z.speaker>0,mode_key:key,alive:true,man:{explore:{on:Z.step==='explore'&&!Z.estop&&Z.ret!=='going',no:common||(on?'연기 모드에서는 탐사할 수 없습니다. 탐사는 라이다로 장애물을 피합니다.':null)},search:{on:['spin','sweep'].includes(Z.step)&&!Z.estop&&Z.ret!=='going',no:common},speaker:{on:Z.speaker>0,no:null}},
  scan:sc,path:Z.path&&!Z.estop?[p.slice(0,2),...Z.path]:null,people:Z.people.map(xy),fires:Z.fires.map(xy),things:[],radar:rel,radar_map:rad,sonar,thermal:thermal(),
  age:{lidar:a(),camera:a(),thermal:a(),radar:a(),sonar:a(),wheel:.02},home:Z.home,speed:Z.top,speed_steps:[.2,.4,.7],speed_miss:[],speed_for:['탐사','주행','연기 모드'],estop:Z.estop?{for:Z.estop,still:still&&Z.estop>.4}:null,fire:{on:!!Z.shot,no:noFire(),moving:moving()&&!turning()},ret:Z.ret,ret_msg:'',events:Z.ev,reset:Z.reset};
 if(locked){for(const k in r.man)r.man[k].no=null;r.fire={on:false,no:null,moving:false}} // 설명을 볼 수 있게 단추를 다 열어 둠
 Z.reset=false;return r;
}
// 거절하는 까닭은 로봇 쪽(robot.rs fire_refusal)과 같게
const noStart=()=>Z.estop?'비상정지가 걸려 있습니다. 먼저 정지를 해제하세요.':Z.shot?'발사하는 중입니다. 끝난 뒤 다시 누르세요.':turning()?'위치를 찾는 중입니다. 끝날 때까지 기다리세요.':null;
const turning=()=>Z.step==='spin'&&Z.ret!=='going';
const moving=()=>!Z.estop&&(Z.ret==='going'||['explore','spin','sweep'].includes(Z.step));
const noFire=()=>Z.estop?'비상정지가 걸려 있습니다. 먼저 정지를 해제하세요.':Z.shot?'이미 발사하는 중입니다.':turning()?'위치를 찾느라 도는 중입니다. 끝날 때까지 기다리세요.':moving()||Math.abs(Z.v)>.02||Math.abs(Z.w)>.05?'로봇이 움직이는 중입니다. 먼저 로봇을 멈추세요.':null;
let lastScan=[[],false];
// 가상 카메라: 지도에서 쏜 빛줄기로 덕트호스 벽을 그리고 불·사람을 세운다
function camera(c){
 const w=c.width=400,h=c.height=300,g=c.getContext('2d'),p=Z.p,F=w/2/Math.tan(35*Math.PI/180),hz=h*.44,fog=d=>Z.smoke*(1-Math.exp(-d*1.5)),grey=[148,150,153];
 const mix=(a,f)=>`rgb(${a.map((v,i)=>v+(grey[i]-v)*f|0)})`;
 let k=g.createLinearGradient(0,0,0,hz);k.addColorStop(0,mix([214,217,220],Z.smoke*.96));k.addColorStop(1,mix([196,200,203],Z.smoke*.97));g.fillStyle=k;g.fillRect(0,0,w,hz);
 k=g.createLinearGradient(0,hz,0,h);k.addColorStop(0,mix([150,146,138],fog(6)));k.addColorStop(.3,mix([160,155,146],fog(1.6)));k.addColorStop(1,mix([176,171,161],fog(.4)));g.fillStyle=k;g.fillRect(0,hz,w,h);
 const depth=[];
 for(let x=0;x<w;x+=2){const a=Math.atan((w/2-x)/F),d=Math.max(.08,ray(p[0],p[1],p[2]+a)*Math.cos(a));depth[x>>1]=d;const top=hz-.08*F/d,bot=hz+.22*F/d;if(d>11)continue;
  const s=ray(p[0],p[1],p[2]+a),hx=(p[0]+Math.cos(p[2]+a)*s+p[1]+Math.sin(p[2]+a)*s)*22;const rib=Math.sin(hx)*9;
  for(let j=0;j<6;j++){const u=(j+.5)/6,sh=62*Math.sin(u*2.6+.35)+18+rib;g.fillStyle=mix([sh,sh+2,sh+6],fog(d));g.fillRect(x,top+(bot-top)*j/6,2,(bot-top)/6+1)}}
 const box=[];
 for(const[q,kind]of[[FIRE,'fire'],...PEOPLE.map(q=>[q,'person'])].sort((a,b)=>Math.hypot(b[0][0]-p[0],b[0][1]-p[1])-Math.hypot(a[0][0]-p[0],a[0][1]-p[1]))){
  const dx=q[0]-p[0],dy=q[1]-p[1],z=dx*Math.cos(p[2])+dy*Math.sin(p[2]),l=-dx*Math.sin(p[2])+dy*Math.cos(p[2]);if(z<.25)continue;const X=w/2-l*F/z;if(X<-60||X>w+60||!sees(p,q))continue;
  const s=F/z,y=hz+.22*s,f=fog(z),o=1-f*.92;g.save();g.translate(X,y);g.scale(s,s);g.globalAlpha=o;
  if(kind==='fire'){const t=Z.t*9;for(const[r,c2]of[[1,'#e2401f'],[.68,'#f7941e'],[.38,'#ffe27a']]){g.fillStyle=c2;g.beginPath();g.moveTo(-.2*r,0);g.bezierCurveTo(-.28*r,-.25*r,-.06*r,-.28*r,-.05*r+Math.sin(t)*.02,-.52*r);g.bezierCurveTo(.08*r,-.38*r,.1*r,-.3*r,.12*r+Math.cos(t)*.015,-.36*r);g.bezierCurveTo(.26*r,-.2*r,.24*r,-.06*r,.2*r,0);g.fill()}}
  else{g.fillStyle='#31435c';g.beginPath();g.roundRect(-.17,-.45,.34,.36,.1);g.fill();g.fillStyle='#22262e';g.beginPath();g.roundRect(-.3,-.15,.6,.15,.07);g.fill();g.fillStyle='#d9a583';g.beginPath();g.arc(0,-.55,.1,0,7);g.fill();g.fillStyle='#1d1a18';g.beginPath();g.arc(0,-.575,.105,Math.PI,0);g.fill()}
  g.restore();if(f<.62)box.push(kind==='fire'?[X-.25*s,y-.56*s,.5*s,.58*s,'fire','#d7263d']:[X-.33*s,y-.72*s,.66*s,.74*s,'person','#2369b8'])}
 if(Z.ball){const z=.25+Z.ball*3.2,s=F/z,y=hz+(.1-Z.ball*.85+Z.ball*Z.ball*1.5)*s;g.globalAlpha=1-fog(z)*.9;g.fillStyle='#fff';g.strokeStyle='#8a8f98';g.lineWidth=1.5;g.beginPath();g.arc(w/2,y,Math.max(2,.02*s),0,7);g.fill();g.stroke();g.globalAlpha=1}
 if(Z.smoke>0)for(let i=0;i<7;i++){const x=(i*97+Z.t*(9+i*3))%(w+200)-100,y=60+i*34+Math.sin(Z.t*.4+i)*12,r=g.createRadialGradient(x,y,5,x,y,110);r.addColorStop(0,`rgba(190,192,195,${.28*Z.smoke})`);r.addColorStop(1,'rgba(190,192,195,0)');g.fillStyle=r;g.fillRect(0,0,w,h)}
 g.font='700 14px sans-serif';for(const[x,y,bw,bh,n,c2]of box){g.strokeStyle=g.fillStyle=c2;g.lineWidth=3;g.strokeRect(x,y,bw,bh);g.fillRect(x-1.5,y-20,n.length*8+12,20);g.fillStyle='#fff';g.fillText(n,x+5,y-5)}
}
// 청중이 여는 시연 화면은 보기만: 단추를 누르면 실제 로봇이 할 일을 설명하고 가상 로봇은 정해진 순서대로 계속 간다.
// 발표자가 조작까지 보여 줄 때는 주소 뒤에 ?control
const locked=!new URLSearchParams(location.search).has('control');
const SHOW={stop:'비상정지를 누르면 로봇이 하던 일을 모두 멈추고, 해제할 때까지 움직이지 않습니다.',home:'복귀를 누르면 로봇이 하던 일을 멈추고 복귀 지점까지 스스로 돌아옵니다.',sethome:'로봇이 지금 있는 자리를 복귀 지점으로 정합니다.',
 explore:'탐사를 켜면 로봇이 스스로 다니며 지도를 만듭니다.',search:'수색을 켜면 로봇이 연기 속에서 레이더와 열화상으로 사람을 찾습니다.',smoke_off:'연기 모드를 끄면 다시 라이다와 카메라로 주행합니다.',speaker:'대피 방송을 켜면 로봇 스피커에서 안내가 나옵니다.',
 fire:'1초 누르면 공을 장전해 로봇 앞쪽으로 발사합니다.',speed:'로봇이 달리는 최고 속도를 바꿉니다.'};
return{camera,locked,
 start(s,m){emitS=s;emitM=m;reset();let last=performance.now(),sent=0,mapAt=0,dirty=true;
  // 처음 열었을 때 빈 화면이 아니게 탐사 중간부터
  for(let i=0;i<140;i++){tick(.05);if(i%4===0)scan()}
  const run=()=>{const n=performance.now();let dt=Math.min(1,(n-last)/1000);last=n;while(dt>0){tick(Math.min(dt,.05));dt-=.05}
   if(Z.reset){dirty=true;s(state())}
   if(n-sent>190){sent=n;lastScan=scan();dirty||=lastScan[1];if(dirty&&n-mapAt>450){mapAt=n;dirty=false;m(mapJson())}s(state())}};
  run();setInterval(run,50)},
 async cmd(c,o){await new Promise(r=>setTimeout(r,120));
  if(locked)return{ok:true,msg:(SHOW[c]||'')+' 시연 화면에서는 설명만 보여 줍니다.'};
  if(c==='stop'){if(!Z.estop){if(Z.shot){Z.shot=0;say('warn','발사 취소됨. 공이 장전돼 있을 수 있음')}Z.estop=.001;if(Z.ret!=='going')Z.saved??=null;if(!['rest','idle'].includes(Z.step))Z.saved=Z.step;Z.ret='none';Z.path=null;say('stop','비상정지')}return{ok:true,msg:'비상정지를 걸었습니다.'}}
  if(c==='release'){Z.estop=0;if(Z.saved){Z.step='idle';Z.wait=60}else{Z.step='rest';Z.wait=25}say('info','비상정지 해제, 로봇은 제자리에서 기다림');return{ok:true,msg:'해제했습니다. 로봇은 제자리에서 기다립니다.'}}
  if(c==='halt'){if(turning())return{ok:false,msg:'위치를 찾는 중입니다. 끝난 뒤 다시 누르세요.'};if(!['rest','idle'].includes(Z.step))Z.saved=Z.step;Z.ret='none';Z.path=null;Z.v=Z.w=0;Z.step=Z.saved?'idle':'rest';Z.wait=60;say('info','하던 일을 멈춤');return{ok:true,msg:'하던 일을 멈췄습니다.'}}
  if(c==='fire'){const no=noFire();if(no)return{ok:false,msg:no};Z.shot=.001;say('fire','수동 발사');return{ok:true,msg:'장전한 뒤 발사합니다. 취소하려면 비상정지를 누르세요.'}}
  if(c==='home'){if(Z.estop)return{ok:false,msg:'비상정지가 걸려 있습니다. 먼저 정지를 해제하세요.'};if(Z.shot)return{ok:false,msg:'발사하는 중입니다. 끝난 뒤 다시 누르세요.'};Z.ret='going';Z.path=null;Z.wait=1;Z.saved=null;say('info','복귀 시작');return{ok:true,msg:'복귀를 시작합니다.'}}
  if(c==='speaker'){Z.speaker=o.on?1e9:0;say('info',o.on?'대피 안내 방송 시작':'대피 안내 방송 끔');return{ok:true,msg:o.on?'대피 방송을 켰습니다.':'대피 방송을 껐습니다.'}}
  if(['explore','search','smoke_off'].includes(c)){
   const pause=w=>{Z.saved=Z.step;Z.step='idle';Z.wait=60;Z.path=null;say('info',w+' 일시정지')};
   if(c==='explore'&&!o.on){if(Z.step==='explore')pause('탐사');return{ok:true,msg:'탐사를 일시정지했습니다.'}}
   if(c==='search'&&!o.on){if(turning())return{ok:false,msg:'위치를 찾는 중입니다. 급하면 비상정지를 누르세요.'};if(Z.step==='sweep')pause('수색');return{ok:true,msg:'수색을 일시정지했습니다. 다시 시작하면 처음부터 훑습니다.'}}
   const no=noStart()||(c==='explore'&&Z.act?'연기 모드에서는 탐사할 수 없습니다. 탐사는 라이다로 장애물을 피합니다.':null);if(no)return{ok:false,msg:no};
   if(c==='smoke_off'){Z.act=Z.smokeOn=false;say('info','연기 모드 꺼짐');if(Z.step!=='rest')Z.saved='explore';Z.k=0;return{ok:true,msg:'연기 모드를 껐습니다.'}}
   Z.ret='none';Z.path=null;Z.saved=null;Z.wait=0;
   if(c==='explore'){if(Z.k>=TOUR.length)Z.k=0;Z.step='explore';say('info','앱에서 탐사 시작');return{ok:true,msg:'탐사를 시작합니다.'}}
   Z.k=0;say('info','앱에서 수색 시작');if(Z.act)Z.step='sweep';else{Z.act=Z.smokeOn=true;Z.step='spin';Z.spin=0;say('info','연기 모드 켜짐')}
   return{ok:true,msg:Z.step==='sweep'?'수색을 시작합니다.':'수색을 준비합니다. 제자리에서 한 바퀴 돕니다.'}}
  if(c==='speed'){Z.top=[.2,.4,.7][o.step];say('info',`최고 속도 ${Z.top} m/s`);return{ok:true,msg:`최고 속도를 ${Z.top} m/s로 정했습니다.`}}
  if(c==='sethome'){Z.home=Z.p.slice(0,2);say('info','복귀 지점을 지금 자리로 바꿈');return{ok:true,msg:'지금 자리를 복귀 지점으로 정했습니다.'}}
  return{ok:false,msg:'모르는 명령입니다.'}}};
})();
