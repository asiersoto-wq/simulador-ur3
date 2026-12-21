/* ================= Dobot CR5 en otra mesa, con su propio entorno de programación (v20) ================= */
// Cobot de 6 ejes CR5 (5 kg, 900 mm). Cinemática del URDF oficial del fabricante (paquete ROS 2 DOBOT_6Axis_ROS2_V4, cr5_robot.urdf):
// equivale a un DH tipo UR con d = [147, 0, 0, 141, 116, 105] mm, a = [0, −427, −357, 0, 0, 0] mm y desfases de −90° en J2 y J4
// (comprobado: error < 1e−14 en 10 posturas al azar). Con todas las articulaciones a 0 el brazo está vertical: brida en
// (0, −246, 1047) mm, Rx −90°, Ry 0°, Rz 180°. Hoja de datos: J1, J2, J4–J6 ±360°, J3 ±160°, 180 °/s por articulación, ±0,02 mm.
// La pantalla sigue la organización del software de programación de estos cobots (barra con habilitar, velocidad global,
// alarmas y parada; vista 3D; programación por bloques y por script Lua; lista de puntos; panel de jog), sin logotipos ni gráficos de la marca.
const CR5=(()=>{
const U=window.UR3SIM;if(!U||!U.scene)return null;
const PI=Math.PI,d2r=PI/180,r2d=180/PI,$=s=>document.querySelector(s),$$=s=>[...document.querySelectorAll(s)];
const esc=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const f1=v=>(Math.abs(v)<0.005?0:v).toFixed(2);
/* ---------- cinemática ---------- */
const CD=[0.147,0,0,0.141,0.116,0.105],CA=[0,-0.427,-0.357,0,0,0],CAL=[PI/2,0,0,PI/2,-PI/2,0],OFF=[0,-PI/2,0,-PI/2,0,0];
const LIMD=[360,360,160,360,360,360],LIM=LIMD.map(v=>v*d2r),VJ=180*d2r,AJ=360*d2r,VL=2.0,AL=4.0,VR=180*d2r,ARR=360*d2r;
function dh(t,d,a,al){const ct=Math.cos(t),st=Math.sin(t),ca=Math.cos(al),sa=Math.sin(al);return[ct,-st*ca,st*sa,a*ct,st,ct*ca,-ct*sa,a*st,0,sa,ca,d,0,0,0,1]}
function fk(q){const F=[K.I()];let T=F[0];for(let i=0;i<6;i++){T=K.mul(T,dh(q[i]+OFF[i],CD[i],CA[i],CAL[i]));F.push(T)}return F}
function ikTh(T,h6){const[d1,,,d4,d5,d6]=CD,a2=CA[1],a3=CA[2],nx=T[0],ox=T[1],ax=T[2],px=T[3],ny=T[4],oy=T[5],ay=T[6],py=T[7],out=[];
 const p5x=px-d6*ax,p5y=py-d6*ay,R=Math.hypot(p5x,p5y);if(R<Math.abs(d4)-1e-9)return out;const phi=Math.atan2(p5y,p5x),ac=Math.acos(Math.min(1,Math.abs(d4)/R));
 for(const sg of[1,-1]){const q1=phi+sg*ac+PI/2,c1=Math.cos(q1),s1=Math.sin(q1),c5=(px*s1-py*c1-d4)/d6;if(Math.abs(c5)>1+1e-9)continue;const a5=Math.acos(Math.max(-1,Math.min(1,c5)));
  for(const s5 of[1,-1]){const q5=s5*a5,sn5=Math.sin(q5),q6=Math.abs(sn5)<1e-5?h6:Math.atan2((-ox*s1+oy*c1)/sn5,(nx*s1-ny*c1)/sn5);
   const T14=K.mul(K.mul(K.inv(dh(q1,d1,0,PI/2)),T),K.inv(K.mul(dh(q5,d5,0,-PI/2),dh(q6,d6,0,0)))),X=T14[3],Y=T14[7],c3=(X*X+Y*Y-a2*a2-a3*a3)/(2*a2*a3);
   if(Math.abs(c3)>1+1e-9)continue;const a3c=Math.acos(Math.max(-1,Math.min(1,c3)));
   for(const s3 of[1,-1]){const q3=s3*a3c,q2=Math.atan2(Y,X)-Math.atan2(a3*Math.sin(q3),a2+a3*Math.cos(q3)),T34=K.mul(K.inv(K.mul(dh(q2,0,a2,0),dh(q3,0,a3,0))),T14);
    out.push([q1,q2,q3,Math.atan2(T34[4],T34[0]),q5,q6])}}}return out}
function near(v,qn,lim){v-=2*PI*Math.round((v-qn)/(2*PI));if(Math.abs(v)<=lim+1e-9)return v;for(const k of[-1,1]){const w=v+2*PI*k;if(Math.abs(w)<=lim+1e-9)return w}return null}
const ss=(a,b)=>a.reduce((s,v,i)=>s+(v-b[i])**2,0);
function ik(T,qn){const S=ikTh(T,qn[5]+OFF[5]).map(th=>th.map((v,i)=>near(v-OFF[i],qn[i],LIM[i]))).filter(q=>q.every(v=>v!=null));if(!S.length)return null;
 S.sort((a,b)=>ss(a,qn)-ss(b,qn));const q=S[0],e=K.err(T,fk(q)[6]);return Math.hypot(e[0],e[1],e[2])<1e-5&&Math.hypot(e[3],e[4],e[5])<1e-4?q:null}
const Ry=t=>{const c=Math.cos(t),s=Math.sin(t);return[c,0,s,0,0,1,0,0,-s,0,c,0,0,0,0,1]};
const p2m=p=>K.mul(K.tr(p[0]/1000,p[1]/1000,p[2]/1000),K.mul(K.rz(p[5]*d2r),K.mul(Ry(p[4]*d2r),K.rx(p[3]*d2r))));
function m2p(T){const sb=-T[8];let a,b,c;if(Math.abs(sb)>0.99999){b=Math.sign(sb)*PI/2;a=0;c=Math.atan2(-T[1],T[5])}else{b=Math.asin(sb);a=Math.atan2(T[9],T[10]);c=Math.atan2(T[4],T[0])}
 return[T[3]*1000,T[7]*1000,T[11]*1000,a*r2d,b*r2d,c*r2d].map(v=>Math.abs(v)<5e-7?0:v)}
/* ---------- estado ---------- */
const READY=[0,0,90,0,-90,0],GRIP=0.145,NT=10,MAXSUB=5;
const DEFPTS=()=>[{name:'P1',alias:'Inicio',pose:[-400,0,250,180,0,90],tool:1,user:0},{name:'P2',alias:'A',pose:[-420,-180,20,180,0,90],tool:1,user:0},{name:'P3',alias:'B',pose:[-420,180,20,180,0,90],tool:1,user:0}];
const DEFSCRIPT=`-- Ejemplo (controladora V3): trasladar la torre de 3 cubos del punto A al punto B
-- Puntos: P1 = Inicio, P2 = A, P3 = B. RP(P, {dx, dy, dz}) desplaza un punto (mm).
-- Go, Move, ToolDO y Wait van a la cola de movimiento y el script sigue;
-- Sync() espera a que la cola termine. "CP=50" une los movimientos sin parar.
local h, sobre = 40, 100          -- altura del cubo y aproximación (mm)
local origen, destino = A, B
Go(Inicio)
for i = 1, 3 do
  local zA = (3 - i) * h          -- cubo de arriba en el origen
  local zB = (i - 1) * h          -- altura de entrega
  ToolDO(1, OFF)                  -- abrir la pinza
  Go(RP(origen, {0, 0, zA + sobre}), "CP=50")
  Move(RP(origen, {0, 0, zA}))    -- bajar en línea recta
  Sync()
  ToolDO(1, ON)                   -- cerrar la pinza
  Wait(300)
  Move(RP(origen, {0, 0, zA + sobre}), "CP=50")
  Go(RP(destino, {0, 0, zB + sobre}), "CP=50")
  Move(RP(destino, {0, 0, zB}))
  Sync()
  ToolDO(1, OFF)                  -- soltar
  Wait(300)
  Move(RP(destino, {0, 0, zB + sobre}))
  Sync()
  print("Cubo " .. i .. " colocado")
end
Go(Inicio)
`;
const DEFSUB=`-- Subhilo: corre en paralelo con el hilo principal.
-- No puede mover el robot; sirve para E/S, comunicaciones y cálculos.
-- Ejemplo: DO1 parpadea mientras el programa está en marcha.
while true do
  DOExecute(1, ON)
  Sleep(500)
  DOExecute(1, OFF)
  Sleep(500)
end
`;
const CUBE=0.04,DEFCUBES=()=>[0,1,2].map(i=>({id:i+1,sh:'box',L:CUBE,W:CUBE,H:CUBE,col:'#3aa55d',x:-0.42,y:-0.18,z:i*CUBE,a:0}));
/* v37: piezas generadas (caja o cilindro, medidas y color a elegir). Medidas en m en el sistema de la base del robot */
const pzD=c=>({sh:c.sh==='cyl'?'cyl':'box',L:+c.L||CUBE,W:c.sh==='cyl'?(+c.L||CUBE):(+c.W||CUBE),H:+c.H||CUBE});
const pzMass=c=>{const d=pzD(c),v=d.sh==='cyl'?Math.PI*d.L*d.L/4*d.H:d.L*d.W*d.H;return Math.max(0.01,Math.min(3,v*700))};
/* semiancho de la huella en la dirección u (unitaria, horizontal) */
const pzExt=(c,ux,uy)=>{const d=pzD(c);if(d.sh==='cyl')return d.L/2;const ca=Math.cos(c.a||0),sa=Math.sin(c.a||0);return d.L/2*Math.abs(ux*ca+uy*sa)+d.W/2*Math.abs(-ux*sa+uy*ca)};
const Z6=()=>[0,0,0,0,0,0],DEFTOOLS=()=>Array.from({length:NT},(_,i)=>i===1?[0,0,145,0,0,0]:Z6()),DEFUSERS=()=>Array.from({length:NT},Z6);
const DEFMB=()=>({name:'E/S remota (simulada)',ip:'192.168.1.20',port:502,co:Array(16).fill(0),di:Array(16).fill(0),hr:Array(16).fill(0),ir:Array(16).fill(0)});
const DEFREM=()=>({mode:'online',proj:'',trig:'rise',io:{start:11,pause:0,resume:0,stop:12,clr:0,pwr:0},ioOut:{stop:0,pause:0,alarm:12,run:11,warn:0,pwr:0,remote:0,coll:0},
 mb:{start:0,pause:1,resume:2,stop:3,clr:4,pwr:5},mbOut:{stop:0,pause:1,alarm:2,run:3,warn:4,pwr:5,remote:6,coll:7}});
const DEFBUS=()=>({inB:Array(64).fill(0),inI:Array(24).fill(0),inF:Array(24).fill(0),outB:Array(64).fill(0),outI:Array(24).fill(0),outF:Array(24).fill(0)});
const ST={q:READY.map(v=>v*d2r),en:false,estop:false,alarms:[],spd:30,tool:1,user:0,tools:DEFTOOLS(),users:DEFUSERS(),payload:0.5,points:DEFPTS(),threads:[DEFSCRIPT],tab:0,blocks:null,blocksLua:'',blocksThr:[],prog:'script',
 cubes:DEFCUBES(),held:null,grip:0,gw:0.07,DO:Array(16).fill(false),DI:Array(16).fill(false),DIw:Array(16).fill(false),TDO:[false,false],TDI:[false,false],jogFr:'joint',jogStep:0,vj:100,aj:100,vl:100,al:100,cp:0,
 coll:3,collAct:'stop',soft:LIMD.slice(),projects:null,pj:0,glob:'',gvars:[],home:READY.slice(),mdef:{vj:100,aj:100,vl:100,al:100,cp:0},pcom:[0,0,0],coordFr:'user',jogMode:'jog',stepV:1,AI:[0,0],AO:[0,0],TAI:[0],ip:'192.168.5.1',side:'ctl',sideOn:true,collOn:true,drag:false,hold:false,mb:DEFMB(),mbSelf:{co:Array(16).fill(0),di:Array(16).fill(0),hr:Array(16).fill(0),ir:Array(16).fill(0)},tcpPeer:{ip:'192.168.1.30',port:6001,echo:false},
 SI:[1,1,1,1,1],siFn:['none','none','none','none','none'],soFn:['none','none'],remote:DEFREM(),trays:[],plug:{grip:false},gpos:1000,gforce:50,gspeed:50,ginit:false,keys:['open','close'],bus:DEFBUS(),sec:{brake:[0,0,0,0,0,0],slope:0,rot:0,sens:[50,50,50,50,50,50],adv:{tm:false,dyn:false,comp:false}},backD:5,mgr:false};
const RUN={on:false,paused:false,stop:false,dbg:false,line:0,lines:[],cnt:0,ty:0,prog:'script',G:null};
let jog=null,open=false,page='script',logs=[];
const toolM=t=>p2m(ST.tools[t]||Z6()),userM=u=>p2m(ST.users[u]||Z6());
function tcpT(q=ST.q,t=ST.tool){return K.mul(fk(q)[6],toolM(t))}
const curPose=(t=ST.tool,u=ST.user,q=ST.q)=>m2p(K.mul(K.inv(userM(u)),tcpT(q,t)));
function flangeOf(pt){return K.mul(K.mul(userM(pt.user??0),p2m(pt.pose)),K.inv(toolM(pt.tool??1)))}
const softLim=()=>ST.soft.map((v,i)=>Math.min(LIMD[i],Math.max(1,+v||LIMD[i]))*d2r);
function fixPoint(p){p.tool=p.tool??1;p.user=p.user??0;if(!p.joint){const q=ik(flangeOf(p),READY.map(v=>v*d2r));p.joint=q?q.map(v=>v*r2d):null}return p}
/* ---------- guardado ---------- */
const LS='ur3sim.cr5',KEYS=['q','spd','tool','user','tools','users','payload','points','threads','blocks','blocksLua','blocksThr','prog','cubes','DO','TDO','cp','coll','collAct','soft','mb','mbSelf','tcpPeer','projects','pj','glob','gvars','home','mdef','pcom','coordFr','jogMode','stepV','AO','ip','side','sideOn','collOn','SI','siFn','soFn','remote','trays','plug','gpos','gforce','gspeed','keys','bus','sec','backD','v3','pzf'];let svT=0;
function save(){clearTimeout(svT);svT=setTimeout(()=>{try{const o={v:2,DIm:ST.DI};for(const k of KEYS)o[k]=ST[k];localStorage.setItem(LS,JSON.stringify(o))}catch{}},300)}
function load(){try{const o=JSON.parse(localStorage.getItem(LS));if(!o)return;for(const k of KEYS)if(o[k]!=null)ST[k]=o[k];if(o.DIm)ST.DI=o.DIm;
  if(!o.threads&&o.script)ST.threads=[o.script];if(o.tz!=null&&!o.tools)ST.tools[1]=[0,0,o.tz*1000,0,0,0];if(o.v<2)ST.points.forEach(p=>{p.user=p.user??0})}catch{}}
load();ST.cubes=(Array.isArray(ST.cubes)?ST.cubes:DEFCUBES()).map(c=>({sh:'box',L:CUBE,W:CUBE,H:CUBE,col:'#3aa55d',...c}));ST.remote={...DEFREM(),...ST.remote};ST.bus={...DEFBUS(),...ST.bus};ST.points.forEach(fixPoint);ST.grip=ST.TDO[0]?1:0;
/* proyectos: como en el software original, cada proyecto (de bloques o de script) guarda su programa y sus puntos */
const PJK=['threads','blocks','blocksLua','blocksThr','points','glob'];
function pjStore(){const p=ST.projects&&ST.projects[ST.pj];if(!p)return;for(const k of PJK)p[k]=JSON.parse(JSON.stringify(ST[k]??null));p.type=ST.prog}
function pjLoad(i){const p=ST.projects[i];if(!p)return;ST.pj=i;for(const k of PJK)ST[k]=JSON.parse(JSON.stringify(p[k]??(k==='threads'?[DEFSCRIPT]:k==='points'?DEFPTS():k==='blocksThr'?[]:k==='glob'?'':null)));ST.points.forEach(fixPoint);ST.prog=p.type;ST.tab=0;p.time=Date.now()}
if(!ST.projects){const pts=JSON.parse(JSON.stringify(ST.points)),t=Date.now();ST.projects=[{name:'ejemplo_script',type:'script',threads:ST.threads,points:pts,glob:'',time:t-1},{name:'ejemplo_bloques',type:'blocks',blocks:ST.blocks,blocksLua:ST.blocksLua,blocksThr:ST.blocksThr,points:pts,glob:'',time:t}];ST.pj=ST.prog==='blocks'?1:0;ST.projects[ST.pj].time=t+1}
ST.projects.forEach(p=>{p.points=p.points||DEFPTS()});
/* v37: el simulador pasa a la controladora V3 → los programas guardados con órdenes de la V4 se convierten una vez */
if(!ST.v3){let n=0;const cv=t=>{if(/^-- Ejemplo: trasladar la torre de 3 cubos del punto A al punto B/.test(t||''))return DEFSCRIPT;const r=v4to3(t);return r};
 ST.projects.forEach(p=>{if(p.threads){const o=JSON.stringify(p.threads);p.threads=p.threads.map(cv);if(JSON.stringify(p.threads)!==o)n++}if(p.glob){const g=v4to3(p.glob);if(g!==p.glob){p.glob=g;n++}}});
 ST.v3=1;ST.v3n=n;setTimeout(save,500)}
pjLoad(Math.min(ST.pj,ST.projects.length-1));
/* ---------- escena 3D: mesa, brazo, pinza y cubos ---------- */
const BASE={x:0.2,y:0.86,a:-PI/2};
const M=(c,o={})=>new THREE.MeshStandardMaterial({color:c,roughness:0.5,metalness:0.08,...o});
const mW=M(0xf3f4f5,{roughness:0.38}),mJ=M(0x3c4148,{roughness:0.45}),mDk=M(0x24282d,{roughness:0.4,metalness:0.25}),mSt=M(0xa0a7ad,{metalness:0.6,roughness:0.3}),mTb=M(0xc3c9cf,{roughness:0.9,metalness:0}),mLg=M(0x8c9298),mCube=M(0x3aa55d,{roughness:0.45}),mRing=new THREE.MeshStandardMaterial({color:0x2f86c8,emissive:0x2f86c8,emissiveIntensity:0.9});
const geoC=new THREE.CylinderGeometry(1,1,1,40),Yv=new THREE.Vector3(0,1,0),va=new THREE.Vector3(),vb=new THREE.Vector3(),vd=new THREE.Vector3();
const bx=(w,d,h,m,x,y,z,par)=>{const o=new THREE.Mesh(new THREE.BoxGeometry(w,d,h),m);o.position.set(x,y,z);o.castShadow=o.receiveShadow=true;par.add(o);return o};
// CG: la mesa del CR5 con el brazo; la vista general la mueve (posición relativa a la original)
const CG=new THREE.Group();(U.wg||U.rg).add(CG);const TG=new THREE.Group();CG.add(TG);
const top=bx(1.0,0.9,0.04,mTb,0.2,1.2,-0.02,TG);top.castShadow=false;
for(const[x,y]of[[-0.27,0.78],[0.67,0.78],[-0.27,1.62],[0.67,1.62]])bx(0.05,0.05,0.72,mLg,x,y,-0.4,TG);
const G=new THREE.Group();G.position.set(BASE.x,BASE.y,0);G.rotation.z=BASE.a;CG.add(G);
{const b=new THREE.Mesh(geoC,mDk);b.rotation.x=PI/2;b.scale.set(0.085,0.012,0.085);b.position.z=0.006;b.castShadow=true;G.add(b)}
const P=(F,i)=>K.pos(F[i]),Z=(F,i)=>K.col(F[i],2),ad=(p,z,s)=>[p[0]+z[0]*s,p[1]+z[1]*s,p[2]+z[2]*s],L1=0.135,L2=0.0;
const LINKS=[
 [mW,0.068,F=>[ad(P(F,0),Z(F,0),0.012),ad(P(F,1),Z(F,0),-0.055)]],[mJ,0.069,F=>[ad(P(F,1),Z(F,0),-0.055),ad(P(F,1),Z(F,0),-0.045)]],
 [mW,0.066,F=>[ad(P(F,1),Z(F,1),-0.06),ad(P(F,1),Z(F,1),L1+0.065)]],[mJ,0.067,F=>[ad(P(F,1),Z(F,1),L1+0.065),ad(P(F,1),Z(F,1),L1+0.075)]],
 [mW,0.047,F=>[ad(P(F,1),Z(F,1),L1),ad(P(F,2),Z(F,1),L1)]],
 [mW,0.052,F=>[ad(P(F,2),Z(F,2),L2-0.055),ad(P(F,2),Z(F,2),L1+0.055)]],[mJ,0.053,F=>[ad(P(F,2),Z(F,2),L2-0.065),ad(P(F,2),Z(F,2),L2-0.055)]],
 [mW,0.04,F=>[ad(P(F,2),Z(F,2),L2),ad(P(F,3),Z(F,2),L2)]],
 [mW,0.043,F=>[ad(P(F,3),Z(F,3),L2-0.045),ad(P(F,4),Z(F,3),0.045)]],[mJ,0.044,F=>[ad(P(F,4),Z(F,3),0.045),ad(P(F,4),Z(F,3),0.055)]],
 [mW,0.043,F=>[ad(P(F,4),Z(F,4),-0.045),ad(P(F,5),Z(F,4),0.045)]],[mJ,0.044,F=>[ad(P(F,4),Z(F,4),-0.055),ad(P(F,4),Z(F,4),-0.045)]],
 [mW,0.043,F=>[ad(P(F,5),Z(F,5),-0.045),ad(P(F,6),Z(F,5),-0.012)]],[mSt,0.032,F=>[ad(P(F,6),Z(F,5),-0.012),P(F,6)]]
].map(([m,r,fn])=>{const o=new THREE.Mesh(geoC,m);o.castShadow=o.receiveShadow=true;G.add(o);return{m:o,r,fn}});
function placeCyl(o,a,b){va.fromArray(a);vb.fromArray(b);vd.subVectors(vb,va);const L=vd.length();o.m.position.addVectors(va,vb).multiplyScalar(0.5);o.m.quaternion.setFromUnitVectors(Yv,vd.normalize());o.m.scale.set(o.r,L,o.r)}
const fl=new THREE.Group();fl.matrixAutoUpdate=false;G.add(fl);
const ring=new THREE.Mesh(new THREE.TorusGeometry(0.0435,0.004,10,40),mRing);ring.position.z=-0.03;fl.add(ring);
const gg=new THREE.Group();fl.add(gg);bx(0.07,0.05,0.07,mDk,0,0,0.045,gg);bx(0.09,0.03,0.012,mDk,0,0,0.084,gg);
const fing=[-1,1].map(s=>{const g=new THREE.Group();gg.add(g);bx(0.01,0.022,0.07,mSt,0,0,0.125,g);return g});
const tcpAx=new THREE.AxesHelper(0.05);tcpAx.layers.set(1);fl.add(tcpAx);
const cubeM=new Map(),pzGeo=new Map(),pzMat=new Map();
function pzG(c){const d=pzD(c),k=`${d.sh}/${d.L.toFixed(4)}/${d.W.toFixed(4)}/${d.H.toFixed(4)}`;let g=pzGeo.get(k);if(!g){const geo=d.sh==='cyl'?new THREE.CylinderGeometry(d.L/2,d.L/2,d.H,40).rotateX(PI/2):new THREE.BoxGeometry(d.L,d.W,d.H);g={geo,ed:new THREE.EdgesGeometry(geo,30),k};pzGeo.set(k,g)}return g}
function pzM(col){col=/^#[0-9a-f]{6}$/i.test(col||'')?col.toLowerCase():'#3aa55d';let m=pzMat.get(col);if(!m){const c=new THREE.Color(col),dk=c.clone().multiplyScalar(0.55);m={m:M(c.getHex(),{roughness:0.45}),e:new THREE.LineBasicMaterial({color:dk.getHex()})};pzMat.set(col,m)}return m}
function cubeMesh(c){const g=pzG(c),mt=pzM(c.col),key=g.k+'|'+(c.col||'');let m=cubeM.get(c.id);if(m&&m.userData.k!==key){G.remove(m);m=null}
 if(!m){m=new THREE.Mesh(g.geo,mt.m);m.castShadow=m.receiveShadow=true;m.add(new THREE.LineSegments(g.ed,mt.e));m.userData.k=key;G.add(m);cubeM.set(c.id,m)}return m}
function pzSync(){for(const[id,m]of cubeM)if(!ST.cubes.some(c=>c.id===id)){G.remove(m);cubeM.delete(id)}}
const hitObjs=()=>[...LINKS.map(o=>o.m),gg,top];
let F=fk(ST.q);
function draw(){F=fk(ST.q);LINKS.forEach(o=>{const[a,b]=o.fn(F);placeCyl(o,a,b)});fl.matrix.set(...F[6]);fl.matrixWorldNeedsUpdate=true;tcpAx.matrixAutoUpdate=false;tcpAx.matrix.set(...toolM(ST.tool));tcpAx.matrixWorldNeedsUpdate=true;
 const w=fingW();fing[0].position.x=-w/2-0.005;fing[1].position.x=w/2+0.005;const now=performance.now();
 const c=ST.alarms.length||ST.estop?0xe0393e:ST.drag?0x2f86c8:RUN.on&&!RUN.paused?0x2fbf6a:ST.en?0x35c46e:0x2f86c8;mRing.color.setHex(c);mRing.emissive.setHex(c);
 mRing.emissiveIntensity=ST.drag?(Math.sin(now/120)>0?1:0.15):RUN.on&&!RUN.paused?0.6+0.4*Math.sin(now/180):0.9;
 for(const c2 of ST.cubes){const m=cubeMesh(c2);if(ST.held&&ST.held.id===c2.id){m.matrixAutoUpdate=false;m.matrix.set(...K.mul(F[6],ST.held.rel));m.matrixWorldNeedsUpdate=true}else{m.matrixAutoUpdate=true;m.position.set(c2.x,c2.y,c2.z+pzD(c2).H/2);m.rotation.set(0,0,c2.a)}}}
const fingW=()=>ST.held?(ST.held.w||CUBE)+0.001:ST.grip?0.012:ST.gw;
/* choques duros: eslabones contra la mesa (la base está sobre el tablero, z = 0) */
/* los UR de la otra mesa como obstáculos: cada eslabón es un cilindro (cápsula) que se lee de la escena */
let urC=null,urT=0;const v0=new THREE.Vector3();
function urSegs(){const now=performance.now();if(urC&&now-urT<30)return urC;urT=now;urC=[];const f=window.UR3SIM&&window.UR3SIM.urLinks;if(!f)return urC;G.updateWorldMatrix(true,false);
 for(const o of f()){const m=o.m;if(!m.visible)continue;m.updateWorldMatrix(true,false);const a=G.worldToLocal(m.localToWorld(v0.set(0,-0.5,0))).toArray(),b=G.worldToLocal(m.localToWorld(v0.set(0,0.5,0))).toArray();urC.push([a,b,o.r])}return urC}
function segD(p1,q1,p2,q2){const d1=[q1[0]-p1[0],q1[1]-p1[1],q1[2]-p1[2]],d2=[q2[0]-p2[0],q2[1]-p2[1],q2[2]-p2[2]],r=[p1[0]-p2[0],p1[1]-p2[1],p1[2]-p2[2]],dot=(u,v)=>u[0]*v[0]+u[1]*v[1]+u[2]*v[2];
 const a=dot(d1,d1),e=dot(d2,d2),f=dot(d2,r),c=dot(d1,r),b=dot(d1,d2),den=a*e-b*b;let s=den>1e-12?Math.max(0,Math.min(1,(b*f-c*e)/den)):0,t=e>1e-12?(b*s+f)/e:0;
 if(t<0){t=0;s=a>1e-12?Math.max(0,Math.min(1,-c/a)):0}else if(t>1){t=1;s=a>1e-12?Math.max(0,Math.min(1,(b-c)/a)):0}
 const x=[p1[0]+d1[0]*s-p2[0]-d2[0]*t,p1[1]+d1[1]*s-p2[1]-d2[1]*t,p1[2]+d1[2]*s-p2[2]-d2[2]*t];return Math.sqrt(dot(x,x))}
function urClear(F2){const U=urSegs();if(!U.length)return 1;const S=LINKS.slice(2).map(o=>{const[a,b]=o.fn(F2);return[a,b,o.r]});const p6=K.pos(F2[6]),z6=K.col(F2[6],2);S.push([p6,ad(p6,z6,GRIP),0.045]);
 let d=1;for(const[a,b,r]of S)for(const[c,e,r2]of U){const x=segD(a,b,c,e)-r-r2;if(x<d)d=x}return d}
function colChk(q){const F2=fk(q);let d=1;for(let i=2;i<=6;i++)d=Math.min(d,F2[i][11]-0.04);const u=urClear(F2);if(u<0&&u<d)return{d:u,m:'el brazo choca con un robot UR'};return{d,m:d<0?'el brazo choca con la mesa':''}}

/* choca si la holgura es negativa y además empeora (así se puede salir de una posición de choque) */
function colMsg(q,from=ST.q){const c=colChk(q);if(!c.m)return'';const c0=colChk(from);return c.d<c0.d-1e-6||!c0.m?c.m:''}
/* ---------- contactos de la pinza (y del cubo que lleva) con la mesa y con los cubos ---------- */
const KC=50000;
function gripPts(f,w){const ap=v=>[f[0]*v[0]+f[1]*v[1]+f[2]*v[2]+f[3],f[4]*v[0]+f[5]*v[1]+f[6]*v[2]+f[7],f[8]*v[0]+f[9]*v[1]+f[10]*v[2]+f[11]],o=[];
 for(const s of[-1,1])for(const x of[w/2,w/2+0.01])for(const y of[-0.011,0.011])for(const z of[0.095,0.13,0.16])o.push({p:ap([s*x,y,z]),w:'la pinza'});
 for(const x of[-0.035,0.035])for(const y of[-0.025,0.025])for(const z of[0.01,0.08])o.push({p:ap([x,y,z]),w:'la pinza'});
 for(const x of[-0.045,0.045])for(const y of[-0.015,0.015])o.push({p:ap([x,y,0.09]),w:'la pinza'});
 if(ST.held){const T=K.mul(f,ST.held.rel),hc=ST.cubes.find(x=>x.id===ST.held.id),d=hc?pzD(hc):{L:CUBE,W:CUBE,H:CUBE};for(const a of[-d.L/2,d.L/2])for(const b of[-d.W/2,d.W/2])for(const c of[-d.H/2,d.H/2])o.push({p:[T[0]*a+T[1]*b+T[2]*c+T[3],T[4]*a+T[5]*b+T[6]*c+T[7],T[8]*a+T[9]*b+T[10]*c+T[11]],w:'la pieza que lleva la pinza',held:1})}
 return o}
function contacts(q){const f=fk(q)[6],pts=gripPts(f,fingW()),list=[],push=[];let pen=0,crash='';
 for(const s of pts){const p=s.p;if(p[2]<0){const e=-p[2];list.push({p,F:[0,0,KC*e]});if(e>pen){pen=e;crash=s.w==='la pinza'?'la pinza choca con la mesa':'la pieza que lleva la pinza choca con la mesa'}}
  for(const c of ST.cubes){if(ST.held&&ST.held.id===c.id)continue;const d=pzD(c),dx=p[0]-c.x,dy=p[1]-c.y,ca=Math.cos(c.a),sa=Math.sin(c.a),lx=ca*dx+sa*dy,ly=-sa*dx+ca*dy,lz=p[2]-c.z;
   if(lz<=0||lz>=d.H)continue;let ex,ey,ux,uy;const ez=d.H-lz;
   if(d.sh==='cyl'){const r=Math.hypot(lx,ly),er=d.L/2-r;if(er<=0)continue;ex=ey=er;ux=r>1e-9?-lx/r*er:-er;uy=r>1e-9?-ly/r*er:0}
   else{if(Math.abs(lx)>=d.L/2||Math.abs(ly)>=d.W/2)continue;ex=d.L/2-Math.abs(lx);ey=d.W/2-Math.abs(ly);ux=ex<ey?-Math.sign(lx)*ex:0;uy=ex<ey?0:-Math.sign(ly)*ey}
   if(ez<=ex&&ez<=ey){list.push({p,F:[0,0,KC*ez]});if(ez>pen){pen=ez;crash=`${s.w==='la pinza'?'la pinza':'la pieza que lleva la pinza'} choca con la pieza ${c.id}`}}
   else push.push({c,dx:ca*ux-sa*uy,dy:sa*ux+ca*uy})}}
 return{list,push,pen,crash}}
/* cada pieza se apoya en la mesa o en la más alta de las que tiene debajo (huellas que se solapan) */
function settle(){const cs=ST.cubes.filter(c=>!(ST.held&&ST.held.id===c.id)).sort((a,b)=>a.z-b.z);for(const c of cs){let z=0;for(const o of cs){if(o===c)break;
  if(Math.abs(o.x-c.x)<(pzExt(o,1,0)+pzExt(c,1,0))*0.9&&Math.abs(o.y-c.y)<(pzExt(o,0,1)+pzExt(c,0,1))*0.9)z=Math.max(z,o.z+pzD(o).H)}c.z=z}}
/* ---------- dinámica con las masas y centros de masa del URDF oficial ---------- */
const UJ=[[[0,0,0.147],[0,0,0]],[[0,0,0],[PI/2,PI/2,0]],[[-0.427,0,0],[0,0,0]],[[-0.357,0,0.141],[0,0,-PI/2]],[[0,-0.116,0],[PI/2,0,0]],[[0,0.105,0],[-PI/2,0,0]]];
const UM=[1.613,5.525,2.854,0.671,0.741,0.158],UC=[[0,-0.00325,-0.00763],[-0.21351,-0.00017,0.14253],[-0.15234,0.00015,0.02268],[0,-0.00203,-0.00155],[0,-0.00613,-0.00127],[0,0.00009,-0.01929]];
const rpyM=(r,p,y)=>K.mul(K.rz(y),K.mul(Ry(p),K.rx(r))),apM=(T,v)=>[T[0]*v[0]+T[1]*v[1]+T[2]*v[2]+T[3],T[4]*v[0]+T[5]*v[1]+T[6]*v[2]+T[7],T[8]*v[0]+T[9]*v[1]+T[10]*v[2]+T[11]];
function uChain(q){let T=K.I();const A=[],L=[];for(let i=0;i<6;i++){T=K.mul(T,K.mul(K.tr(...UJ[i][0]),rpyM(...UJ[i][1])));A.push({o:K.pos(T),z:K.col(T,2)});T=K.mul(T,K.rz(q[i]));L.push(T)}return{A,L}}
function masses(q){const{A,L}=uChain(q),f=fk(q)[6],m=UM.map((mm,i)=>({m:mm,c:apM(L[i],UC[i]),j:i}));m.push({m:0.35,c:apM(f,[0,0,0.05]),j:5});if(ST.payload>0)m.push({m:ST.payload,c:apM(f,[0,0,GRIP]),j:5});if(ST.held){const hc=ST.cubes.find(x=>x.id===ST.held.id);m.push({m:hc?pzMass(hc):0.05,c:apM(K.mul(f,ST.held.rel),[0,0,0]),j:5})}return{A,m}}
function dyn(q,qd,qdd){const h=1e-3,at=t=>q.map((v,i)=>v+qd[i]*t+0.5*qdd[i]*t*t),A=masses(at(-h)),B=masses(q),C=masses(at(h));
 return[0,1,2,3,4,5].map(j=>{const{o,z}=B.A[j];let t=0;B.m.forEach((p,i)=>{if(p.j<j)return;const a=[0,1,2].map(k=>(A.m[i].c[k]-2*p.c[k]+C.m[i].c[k])/(h*h)),f=[p.m*a[0],p.m*a[1],p.m*(a[2]+9.81)],r=[p.c[0]-o[0],p.c[1]-o[1],p.c[2]-o[2]];
  const cx=r[1]*f[2]-r[2]*f[1],cy=r[2]*f[0]-r[0]*f[2],cz=r[0]*f[1]-r[1]*f[0];t+=cx*z[0]+cy*z[1]+cz*z[2]});return t})}
function tauExt(q,list){const{A}=uChain(q);return A.map(({o,z})=>{let t=0;for(const c of list){const r=[c.p[0]-o[0],c.p[1]-o[1],c.p[2]-o[2]],f=c.F;t+=(r[1]*f[2]-r[2]*f[1])*z[0]+(r[2]*f[0]-r[0]*f[2])*z[1]+(r[0]*f[1]-r[1]*f[0])*z[2]}return t})}
const THR0=[60,60,40,15,15,15],LEVK=[0,1,0.75,0.55,0.4,0.28],thr=()=>THR0.map(v=>v*(LEVK[ST.coll]||1));
function ratio(te){const T=thr();let v=0,j=0;te.forEach((x,i)=>{const r=Math.abs(x)/T[i];if(r>v){v=r;j=i}});return{v,j}}
/* acepta la nueva postura q o, si hay choque, para el robot (alarma) */
function physics(q){const hard=colMsg(q);if(hard){collide('Colisión: '+hard,true);return false}
 const c1=contacts(q),c0=contacts(ST.q),lim=ST.coll?0.004:0.0005,te=tauExt(q,c1.list);
 /* la detección por par actúa antes que el choque: si el paso supera el umbral, el robot se queda en la última postura buena */
 if(ST.coll>0){const r=ratio(te),r0=ratio(tauExt(ST.q,c0.list));if(r.v>=1&&r.v>r0.v+1e-9){const tl=thr()[r.j];collide(`Detección de colisión: par externo de ${Math.abs(te[r.j]).toFixed(1)} N·m en J${r.j+1} (umbral ${tl.toFixed(1)} N·m)`,false);return false}}
 if(c1.pen>lim&&c1.pen>c0.pen+1e-6){collide('Colisión: '+c1.crash,true);return false}
 ST.tauExt=te;
 if(c1.push.length){for(const p of c1.push){p.c.x+=p.dx;p.c.y+=p.dy}settle();save()}return true}
function collide(m,hard){if(!hard&&ST.collAct==='back'){alarm(m);backStart();return}if(!hard&&ST.collAct==='drag'){alarm(m);ST.alarms=ST.alarms.filter(a=>a!==m);ST.drag=true;log('Después de la colisión el robot pasa a modo arrastre','warn');renderTop();return}if(hard||ST.collAct==='stop'||!RUN.on){alarm(m);return}ST.hold=true;RUN.paused=true;if(!ST.alarms.includes(m))ST.alarms.push(m);log(m+' · programa en pausa','err');renderTop();renderRun()}
// matriz de la base del brazo en el sistema del mundo (wg), con la mesa movida en la vista general
function baseW(){return K.mul(K.mul(K.tr(CG.position.x,CG.position.y,CG.position.z),K.rz(CG.rotation.z)),K.mul(K.tr(BASE.x,BASE.y,0),K.rz(BASE.a)))}
function heldM(id){return ST.held&&ST.held.mps&&ST.held.id===id?K.mul(baseW(),K.mul(fk(ST.q)[6],ST.held.rel)):null}
function dropMps(){if(ST.held&&ST.held.mps){if(window.MPS)MPS.lost(ST.held.id);ST.held=null}}
/* pinza: DO de herramienta 1. Al cerrar coge el cubo que está entre los dedos; al abrir lo suelta y cae sobre la mesa o sobre otro cubo */
/* pieza entre los dedos: el TCP dentro de su altura y cerca de su eje; e = ancho de la pieza en la dirección de cierre de los dedos */
function pieceAt(f){const T=K.mul(f,K.tr(0,0,GRIP)),p=K.pos(T),z=K.col(T,2),x=K.col(T,0);if(z[2]>-0.9)return null;const h=Math.hypot(x[0],x[1])||1,ux=x[0]/h,uy=x[1]/h;let best=null;
 for(const c of ST.cubes){if(ST.held&&ST.held.id===c.id)continue;const d=pzD(c),dist=Math.hypot(c.x-p[0],c.y-p[1]);if(dist<0.015&&p[2]>c.z+0.002&&p[2]<c.z+d.H-0.001&&(!best||dist<best.d))best={c,d:dist,e:2*pzExt(c,ux,uy)}}return best}
function gripSet(on){if(!!ST.grip===on)return;ST.grip=on?1:0;const f=fk(ST.q)[6],T=K.mul(f,K.tr(0,0,GRIP)),p=K.pos(T);
 if(on&&!ST.held){const z=K.col(T,2);if(z[2]<-0.9){const best=pieceAt(f);
   if(best&&best.e>ST.gw+0.001){log(`Pinza: la pieza ${best.c.id} mide ${(best.e*1000).toFixed(0)} mm entre los dedos y la pinza abre ${(ST.gw*1000).toFixed(0)} mm: no se puede coger`,'warn')}
   else if(best&&best.e<0.013){log(`Pinza: la pieza ${best.c.id} es demasiado estrecha para los dedos (${(best.e*1000).toFixed(0)} mm)`,'warn')}
   else if(best){const c=best.c,cm=K.mul(K.tr(c.x,c.y,c.z+pzD(c).H/2),K.rz(c.a));ST.held={id:c.id,rel:K.mul(K.inv(f),cm),w:best.e};log(`Pinza: pieza ${c.id} cogida`);settle()}
   else if(window.MPS){const B=baseW(),m=MPS.grab('C5',K.mul(B,T));// piezas de las estaciones Festo MPS
    if(m){ST.held={id:m.id,mps:1,rel:K.mul(K.inv(f),K.mul(K.inv(B),m.M))};log(`Pinza: pieza MPS ${m.id.slice(1)} cogida`)}}}}
 else if(!on&&ST.held&&ST.held.mps){const id=ST.held.id,T2=K.mul(baseW(),K.mul(f,ST.held.rel));ST.held=null;if(window.MPS){const w=MPS.release(id,T2);log(w==='mag'?'Pieza MPS metida en el almacén':w==='belt'?'Pieza MPS dejada en la estación':'Pieza MPS soltada');MPS.save()}save()}
 else if(!on&&ST.held){const c=ST.cubes.find(x=>x.id===ST.held.id),T2=K.mul(f,ST.held.rel);ST.held=null;if(c){c.x=T2[3];c.y=T2[7];c.a=Math.atan2(T2[4],T2[0]);c.z=Math.max(0,T2[11]-pzD(c).H/2);settle();log(`Pinza: pieza ${c.id} soltada`)}save()}
 ST.TDO[0]=on}
/* ---------- registro y alarmas ---------- */
function log(m,k=''){const d=new Date();logs.push({t:d.toTimeString().slice(0,8),m,k});if(logs.length>300)logs.shift();renderLog()}
function alarm(m){if(!ST.alarms.includes(m))ST.alarms.push(m);log(m,'err');stopAll(true);renderTop()}
/* ---------- cola de movimiento ----------
   Como en el controlador, MovJ/MovL/Arc/JointMovJ/Rel…, DO, ToolDO y Wait se ponen en cola y el script sigue;
   Sync() espera a que la cola se vacíe. Cada movimiento se planifica desde el final del anterior (qPlan).
   Con CP > 0 el siguiente movimiento empieza antes de que acabe el actual y se suman los dos (unión en el espacio articular). */
function trap(D,v,a){if(D<1e-9)return{T:0,f:()=>1};let ta=v/a;const da=0.5*a*ta*ta;let T,f;
 if(2*da>D){ta=Math.sqrt(D/a);T=2*ta;f=t=>t<ta?0.5*a*t*t/D:(D-0.5*a*(T-t)**2)/D}else{const tc=(D-2*da)/v;T=2*ta+tc;f=t=>t<ta?0.5*a*t*t/D:t<ta+tc?(da+v*(t-ta))/D:(D-0.5*a*(T-t)**2)/D}
 return{T,f:t=>Math.max(0,Math.min(1,f(Math.min(t,T))))}}
const gk=()=>Math.min(ST.spd,SAF.red?REDSPD:100)/100;
function canMove(){if(ST.estop)throw new Error('Parada de emergencia pulsada');if(SAF.ues)throw new Error('Parada de emergencia del usuario activa');if(ST.alarms.length)throw new Error('Hay alarmas sin borrar');if(!ST.en)throw new Error('El robot no está habilitado');if(ST.drag)throw new Error('El robot está en modo arrastre')}
let QU=[],ACT=[],qAnc=null,qPlan=null,syncW=[];
const busyQ=()=>QU.length>0||ACT.length>0,planQ=()=>(qPlan||ST.q).slice();
function seg(qs,T,prof,o){const q0=qs[0],n=qs.length-1;qPlan=qs[n].slice();return{kind:'mv',T,prof,cp:Math.max(0,Math.min(100,o.cp??ST.cp)),
 d:u=>{const x=u*n,i=Math.min(n-1,Math.floor(x)),k=x-i;return qs[i].map((v,j)=>v+(qs[i+1][j]-v)*k-q0[j])}}}
function planJ(qt,o={}){canMove();const q0=planQ(),L=softLim();for(let i=0;i<6;i++)if(Math.abs(qt[i])>L[i]+1e-9)throw new Error(`J${i+1} fuera de su límite${qt[i]<0?' negativo':''} (±${(L[i]*r2d).toFixed(0)}°)`);
 const D=Math.max(...qt.map((v,i)=>Math.abs(v-q0[i])));const pr=trap(D,VJ*(o.v??ST.vj)/100*gk(),AJ*(o.a??ST.aj)/100*gk());return seg([q0,qt],pr.T,pr.f,o)}
function pathPlan(posAt,rotAt,L,ang,o,what){canMove();const N=Math.max(8,Math.min(800,Math.ceil(L/0.002+ang/(0.5*d2r))));const qs=[planQ()];
 for(let k=1;k<=N;k++){const u=k/N,T=K.q2m(rotAt(u),posAt(u)),q=ik(T,qs[k-1]);if(!q)throw new Error(`${what}: el punto o la trayectoria no es alcanzable (cinemática inversa)`);
  if(q.some((v,i)=>Math.abs(v-qs[k-1][i])>8*d2r)){const qp=qs[k-1];throw new Error(`${what}: la trayectoria pasa por una singularidad de ${Math.abs(Math.sin(qp[4]))<0.2?'muñeca':Math.abs(Math.sin(qp[2]))<0.2?'codo':'hombro'}`)}qs.push(q)}
 let vu=Math.min(L>1e-6?(o.speed?o.speed/1000:VL*(o.v??ST.vl)/100)*gk()/L:1e9,ang>1e-6?VR*(o.v??ST.vl)/100*gk()/ang:1e9),au=Math.min(L>1e-6?AL*(o.a??ST.al)/100*gk()/L:1e9,ang>1e-6?ARR*(o.a??ST.al)/100*gk()/ang:1e9);
 if(vu>1e8){vu=1;au=1}let mx=0;for(let k=1;k<=N;k++)for(let j=0;j<6;j++)mx=Math.max(mx,Math.abs(qs[k][j]-qs[k-1][j])*N);if(mx*vu>VJ){const s=VJ/(mx*vu);vu*=s;au*=s*s}
 const pr=trap(1,vu,au);return seg(qs,pr.T,pr.f,o)}
function planL(Tt,o={},what='MovL'){const T0=fk(planQ())[6],p0=K.pos(T0),p1=K.pos(Tt),q0=K.m2q(T0),q1=K.m2q(Tt);const L=Math.hypot(p1[0]-p0[0],p1[1]-p0[1],p1[2]-p0[2]),d=Math.abs(q0[0]*q1[0]+q0[1]*q1[1]+q0[2]*q1[2]+q0[3]*q1[3]),ang=2*Math.acos(Math.min(1,d));
 return pathPlan(u=>p0.map((v,i)=>v+(p1[i]-v)*u),u=>K.slerp(q0,q1,u),L,ang,o,what)}
function planArc(T1,T2,o={}){const T0=fk(planQ())[6],A=K.pos(T0),B=K.pos(T1),C=K.pos(T2),sub=(a,b)=>a.map((v,i)=>v-b[i]),dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2],cr=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
 const ab=sub(B,A),ac=sub(C,A),n=cr(ab,ac),nn=dot(n,n);if(nn<1e-10)throw new Error('Arc3: los tres puntos están alineados');
 const ctr=A.map((v,i)=>v+(cr(n,ab)[i]*dot(ac,ac)+cr(ac,n)[i]*dot(ab,ab))/(2*nn)),r=Math.hypot(...sub(A,ctr)),e1=sub(A,ctr).map(v=>v/r),nu=n.map(v=>v/Math.sqrt(nn)),e2=cr(nu,e1);
 const angOf=P=>{const v=sub(P,ctr);let a=Math.atan2(dot(v,e2),dot(v,e1));if(a<0)a+=2*PI;return a},tC=angOf(C);
 const q0=K.m2q(T0),q2=K.m2q(T2),d=Math.abs(q0[0]*q2[0]+q0[1]*q2[1]+q0[2]*q2[2]+q0[3]*q2[3]);
 return pathPlan(u=>{const a=tC*u;return ctr.map((v,i)=>v+r*(Math.cos(a)*e1[i]+Math.sin(a)*e2[i]))},u=>K.slerp(q0,q2,u),r*tC,2*Math.acos(Math.min(1,d)),o,'Arc3')}
function planCircle(T1,T2,n,o={}){const T0=fk(planQ())[6],A=K.pos(T0),B=K.pos(T1),C=K.pos(T2),sub=(a,b)=>a.map((v,i)=>v-b[i]),dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2],cr=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
 const ab=sub(B,A),ac=sub(C,A),nv=cr(ab,ac),nn=dot(nv,nv);if(nn<1e-10)throw new Error('Circle3: los tres puntos están alineados');
 const ctr=A.map((v,i)=>v+(cr(nv,ab)[i]*dot(ac,ac)+cr(ac,nv)[i]*dot(ab,ab))/(2*nn)),r=Math.hypot(...sub(A,ctr)),e1=sub(A,ctr).map(v=>v/r),nu=nv.map(v=>v/Math.sqrt(nn)),e2=cr(nu,e1),tot=2*PI*Math.max(1,Math.min(999,Math.round(+n)||1)),q0=K.m2q(T0);
 return pathPlan(u=>{const a=tot*u;return ctr.map((v,i)=>v+r*(Math.cos(a)*e1[i]+Math.sin(a)*e2[i]))},()=>q0,r*tot,0,o,'Circle3')}
const tl=t=>{const o=[];for(let i=1;t&&t[i]!==undefined;i++)o.push(t[i]);return o};
const tickP=()=>new Promise(r=>setTimeout(r,20));
async function enqueue(it){while(QU.length>=32){await tickP();if(RUN.stop)throw STOP}const p=new Promise((res,rej)=>{it.res=res;it.rej=rej});p.catch(()=>{});QU.push(it);return{done:p}}
function clearQueue(e=STOP){for(const it of[...QU,...ACT])it.rej&&it.rej(e);QU=[];ACT=[];qPlan=null;qAnc=null;const w=syncW;syncW=[];w.forEach(x=>x.rej(e))}
function sync(){if(!busyQ())return Promise.resolve();return new Promise((res,rej)=>syncW.push({res,rej}))}
const qPaused=()=>ST.hold||SAF.ps||(RUN.on&&RUN.paused);
function execTick(dt){if(qPaused())return;const h=dt/4;
 for(let k=0;k<4;k++){
  while(QU.length){const it=QU[0];
   if(it.kind==='mv'){if(ACT.length){const L=ACT[ACT.length-1],ov=L.cp>0?Math.min(L.T,it.T)*0.5*L.cp/100:0;if(!(ACT.length<2&&ov>0&&L.T-L.t<=ov))break}else qAnc=ST.q.slice();QU.shift();it.t=0;ACT.push(it);continue}
   if(ACT.length)break;
   if(it.kind==='wait'){it.left=(it.left??it.T)-h;if(it.left>0)break;QU.shift();it.res();continue}
   QU.shift();try{it.fn()}catch(e){log(e.message,'err')}it.res();}
  if(!ACT.length)continue;
  if(ACT.length===1&&ACT[0].stopDI!=null&&(ST.DI[ACT[0].stopDI]||ST.DIw[ACT[0].stopDI])){const a=ACT.shift();qAnc=null;if(!QU.length)qPlan=null;log(`Move: DI${a.stopDI+1} en ON, movimiento interrumpido (STOP)`);a.res();continue}
  for(const a of ACT)a.t=Math.min(a.T,a.t+h);
  const q=qAnc.map((v,j)=>v+ACT.reduce((s,a)=>s+a.d(a.T>0?a.prof(a.t):1)[j],0));
  if(!physics(q))return;ST.q=q;
  for(const a of ACT)if(a.io)for(const g of a.io)if(!g.done&&(a.T<=0||a.prof(a.t)>=g.f-1e-9)){g.done=true;ST.DO[g.k]=g.on}
  while(ACT.length&&ACT[0].t>=ACT[0].T){const a=ACT.shift(),d=a.d(1);qAnc=qAnc.map((v,j)=>v+d[j]);a.res()}}
 if(!busyQ()){qPlan=null;const w=syncW;syncW=[];w.forEach(x=>x.res())}}
/* ---------- jog y modo arrastre ---------- */
function frameD(D,fr,Tt){if(fr==='tool')return K.mul(Tt,D);const U0=userM(ST.user),R=[U0[0],U0[1],U0[2],0,U0[4],U0[5],U0[6],0,U0[8],U0[9],U0[10],0,0,0,0,1],Dw=K.mul(R,K.mul(D,K.inv(R))),p=K.pos(Tt);
 return K.mul(K.tr(...p),K.mul(Dw,K.mul(K.tr(-p[0],-p[1],-p[2]),Tt)))}
function jogTick(dt){if(!jog)return;if(!ST.en||ST.alarms.length||ST.estop||RUN.on||ST.drag||busyQ()||SAF.ps||BACK){jog=null;return}
 const g=gk(),st=jog.step,ax=jog.ax,dir=jog.dir,L=softLim();let q;
 if(jog.fr==='joint'){q=ST.q.slice();q[ax]+=dir*(st?st*d2r:dt*40*d2r*g);if(Math.abs(q[ax])>L[ax]){jog=null;log(`J${ax+1} en el límite de ±${(L[ax]*r2d).toFixed(0)}°`,'warn');return}}
 else{const Tt=tcpT();let D;if(ax<3){const dv=[0,0,0];dv[ax]=dir*(st?st/1000:dt*0.25*g);D=K.tr(...dv)}else D=[K.rx,Ry,K.rz][ax-3](dir*(st?st*d2r:dt*40*d2r*g));
  const Tn=frameD(D,jog.fr,Tt);q=ik(K.mul(Tn,K.inv(toolM(ST.tool))),ST.q);if(!q||q.some((v,i)=>Math.abs(v-ST.q[i])>(st?Math.max(6,3*st):6)*d2r)){jog=null;log('Jog: posición no alcanzable o singularidad','warn');return}}
 if(!physics(q)){jog=null;return}ST.q=q;if(st){jog=null;save()}}
function setDrag(on){if(on){try{canMove()}catch(e){log(e.message,'warn');return}if(RUN.on||busyQ()){log('No se puede entrar en modo arrastre con un programa en marcha','warn');return}}ST.drag=on;jog=null;log(on?'Modo arrastre: arrastra el brazo en la vista 3D':'Modo arrastre desactivado');renderTop();liveUI()}
/* ---------- ejecución de programas ---------- */
const STOP=new Error('STOP');
const sleepW=[];const sleep=ms=>new Promise((res,rej)=>sleepW.push({left:Math.max(0,+ms||0)/1000,res,rej}));
function stopAll(silent){if(RUN.on){RUN.stop=true;RUN.paused=false}clearQueue(STOP);sleepW.splice(0).forEach(w=>w.rej(STOP));jog=null;ST.hold=false;if(!silent)renderRun()}
const pt2lua=(p,nm)=>{const ps=LUA.rt.__tab(p.pose.slice(),[]);return{name:nm||p.name,alias:p.alias||'',pose:ps,coordinate:ps,joint:p.joint?LUA.rt.__tab(p.joint.slice(),[]):undefined,tool:p.tool??ST.tool,user:p.user??0}};
const arr6=t=>t&&[1,2,3,4,5,6].map(i=>+t[i]);
function luaPt(P,fn,o){if(!P||typeof P!=='object')throw new Error(`${fn}: se esperaba un punto (por ejemplo P1)`);const pose=arr6(P.pose||P.coordinate),joint=arr6(P.joint);if(pose&&pose.some(isNaN)||joint&&joint.some(isNaN)||(!pose&&!joint))throw new Error(`${fn}: punto no válido`);
 const tool=o&&o.tool!=null?+o.tool:P.tool??ST.tool,user=o&&o.user!=null?+o.user:P.user??ST.user;if(!(tool>=0&&tool<NT)||!(user>=0&&user<NT))throw new Error(`${fn}: índice de herramienta o de usuario fuera de rango (0–9)`);
 return{pose,joint,tool,user,frameChanged:o&&(o.tool!=null||o.user!=null)}}
const opts=o=>o&&typeof o==='object'?{v:o.v,a:o.a,speed:o.speed,cp:o.r!=null?Math.min(100,Math.max(0,+o.r)):o.cp}:{};
/* ---------- Modbus TCP y sockets TCP (equipos simulados: el navegador no puede abrir conexiones de red) ---------- */
const COM={mb:new Map(),mbId:0,tcp:new Map(),tcpId:0,peerIn:[],peerLog:[],peerConn:false};
const MR=LUA.MR;
function mbDev(ip,port){ip=String(ip);port=+port||502;if((ip==='127.0.0.1'||ip==='localhost')&&port===502)return{bank:ST.mbSelf,name:'controlador (esclavo propio)'};if(ip===ST.mb.ip&&port===+ST.mb.port)return{bank:ST.mb,name:ST.mb.name};return null}
function regsGet(a,addr,n,type){type=String(type||'U16').toUpperCase();const w=/32/.test(type)?2:1,o=[];for(let i=0;i<n;i++){const k=addr+i*w;if(k<0||k+w>a.length)throw new Error(`Modbus: dirección fuera de rango (0–${a.length-1})`);
 if(w===1){const v=a[k]&0xffff;o.push(type==='S16'&&v>32767?v-65536:v)}else{const u=((a[k]&0xffff)<<16|(a[k+1]&0xffff))>>>0,b=new DataView(new ArrayBuffer(4));b.setUint32(0,u);o.push(type==='F32'?+b.getFloat32(0).toPrecision(7):type==='S32'?b.getInt32(0):u)}}return LUA.rt.__tab(o,[])}
function regsSet(a,addr,n,t,type){type=String(type||'U16').toUpperCase();const w=/32/.test(type)?2:1;for(let i=0;i<n;i++){const k=addr+i*w,v=+(t&&t[i+1]);if(k<0||k+w>a.length)throw new Error(`Modbus: dirección fuera de rango (0–${a.length-1})`);if(isNaN(v))throw new Error('Modbus: valor no válido');
 if(w===1)a[k]=v&0xffff;else{const b=new DataView(new ArrayBuffer(4));if(type==='F32')b.setFloat32(0,v);else b.setUint32(0,v>>>0);const u=b.getUint32(0);a[k]=u>>>16;a[k+1]=u&0xffff}}renderCom();save()}
function bitsGet(a,addr,n){const o=[];for(let i=0;i<n;i++){const k=addr+i;if(k<0||k>=a.length)throw new Error(`Modbus: dirección fuera de rango (0–${a.length-1})`);o.push(a[k]?1:0)}return LUA.rt.__tab(o,[])}
function mbOf(id){const c=COM.mb.get(+id);if(!c)throw new Error('Modbus: id de conexión no válido');return c.dev.bank}
function peerSend(s){COM.peerLog.push({d:'in',s:String(s)});for(const c of COM.tcp.values())if(c.on)c.rx.push(String(s));renderCom()}
/* ---------- v37: controladora V3 ---------- */
/* configuración del brazo de un punto V3 (armOrientation [r, d, n, cfg]): deducida de point.json reales de CR con la V3
   (r = solución de hombro, d = signo de J3, n = muñeca J5 < 0, cfg = −1 en todos los puntos vistos) */
function armOri(jd){const q=jd.map(v=>v*d2r),T=fk(q)[6],d4=CD[3],d6=CD[5],px=T[3]-d6*T[2],py=T[7]-d6*T[6],R=Math.max(Math.hypot(px,py),1e-9),phi=Math.atan2(py,px),ac=Math.acos(Math.min(1,Math.abs(d4)/R));
 const dd=sg=>{let d=q[0]-(phi+sg*ac+PI/2);d-=2*PI*Math.round(d/(2*PI));return Math.abs(d)};return[ac<1e-6||dd(1)<=dd(-1)?1:-1,jd[2]>=0?1:-1,jd[4]<0?1:-1,-1]}
const rotOnly=M=>{const R=M.slice();R[3]=R[7]=R[11]=0;return R};
function calcL(B,D){const R=K.mul(rotOnly(D),rotOnly(B));R[3]=B[3]+D[3];R[7]=B[7]+D[7];R[11]=B[11]+D[11];return R}
/* lo que cambia un programa solo mientras corre (SetUser, SetTool, LoadSet) se restaura al terminar */
function bk3(k){if(!RUN.bk)RUN.bk={};if(!(k in RUN.bk))RUN.bk[k]=JSON.parse(JSON.stringify(ST[k]))}
const V4ONLY=[['MovJ','Go(P)'],['MovL','Move(P)'],['JointMovJ','MoveJ(P)'],['Arc','Arc3(P1, P2)'],['Circle','Circle3(P1, P2, n)'],['RelMovJUser','GoUserR({x, y, z, rx, ry, rz}, user)'],['RelMovLUser','MoveUserR({x, y, z, rx, ry, rz}, user) o MoveR({dx, dy, dz})'],
 ['RelMovJTool','GoToolR({x, y, z, rx, ry, rz}, tool)'],['RelMovLTool','MoveToolR({x, y, z, rx, ry, rz}, tool)'],['RelJointMovJ','MoveJR({j1, j2, j3, j4, j5, j6})'],['RelPointUser','RP(P, {dx, dy, dz})'],['RelPointTool','RP(P, {dx, dy, dz})'],['RelJoint','RJ(P, {j1, j2, j3, j4, j5, j6})'],
 ['PositiveKin',''],['InverseKin','InverseSolution(P, user, tool)'],['DOInstant','DOExecute(i, ON)'],['ToolDOInstant','ToolDOExecute(i, ON)'],['AOInstant','AOExecute(i, v)'],['VelJ','Speed(r)'],['AccJ','Accel(r)'],['VelL','SpeedS(r)'],['AccL','AccelS(r)'],
 ['Print','print(...)'],['Log','print(...)'],['SetPayload','LoadSet(peso, inercia)'],['User','la opción "User=n" de cada movimiento'],['Tool','la opción "Tool=n" de cada movimiento'],['GetDO',''],['GetToolDO',''],['GetAO',''],['GetDOGroup',''],['SyncAll','Sync()'],['SetPostCollisionMode','']];
/* convierte un programa escrito para la V4 (MovJ, MovL, RelPointUser, {cp = 50}…) a las órdenes de la V3 */
function v4to3(src){src=String(src||'');if(!/\b(MovJ|MovL|JointMovJ|Arc|Circle|Rel(MovJ|MovL)(User|Tool)|RelJointMovJ|RelPoint(User|Tool)|RelJoint|DOInstant|ToolDOInstant|AOInstant|VelJ|AccJ|VelL|AccL|Print|SyncAll|User|Tool)\s*\(/.test(src))return src;
 const close=(t,i)=>{let d=0,q=null;for(let k=i;k<t.length;k++){const c=t[k];if(q){if(c==='\\'){k++;continue}if(c===q)q=null;continue}if(c==='"'||c==="'"){q=c;continue}if(c==='-'&&t[k+1]==='-'){const e=t.indexOf('\n',k);if(e<0)return -1;k=e;continue}if(c==='('||c==='{'||c==='[')d++;else if(c===')'||c==='}'||c===']'){d--;if(d===0)return k}}return -1};
 const calls=(t,name,fn)=>{const re=new RegExp('\\b'+name+'\\s*\\(','g'),hits=[];let m;while((m=re.exec(t))){if(/[.:]$/.test(t.slice(0,m.index)))continue;const o=m.index+m[0].length-1,c=close(t,o);if(c>0)hits.push([m.index,o,c])}
  for(let h=hits.length-1;h>=0;h--){const[a,o,c]=hits[h],r=fn(splitTop(t.slice(o+1,c)));if(r!=null)t=t.slice(0,a)+r+t.slice(c+1)}return t};
 const lit=v=>/^-?\d+(\.\d+)?$/.test(v.trim());
 const optS=(tb,lin)=>{const m=tb.trim().match(/^\{([\s\S]*)\}$/);if(!m)return null;const parts=[];for(const kv of splitTop(m[1])){const x=kv.match(/^(\w+)\s*=\s*([\s\S]+)$/);if(!x)return null;
   const K2={user:'User',tool:'Tool',cp:'CP',r:'CP',v:lin?'SpeedS':'Speed',a:lin?'AccelS':'Accel'}[x[1].toLowerCase()];if(!K2)continue;parts.push([K2,x[2].trim()])}
  if(!parts.length)return'';let o='"',first=true;for(const[k,v]of parts){o+=(first?'':' ')+k+'=';first=false;o+=lit(v)?v:`" .. (${v}) .. "`}o+='"';return o.replace(/ \.\. ""$/,'')};
 const zero=v=>v.trim()==='0';
 let t=src;
 t=calls(t,'RelPointUser',a=>{const m=a[1]&&a[1].trim().match(/^\{([\s\S]*)\}$/);if(!m)return null;const v=splitTop(m[1]);if(v.length>3&&!v.slice(3).every(zero))return null;return`RP(${a[0]}, {${v.slice(0,3).join(', ')}})`});
 t=calls(t,'RelJoint',a=>`RJ(${a.join(', ')})`);
 const MAP={MovJ:['Go',0],MovL:['Move',1],JointMovJ:['MoveJ',0],Arc:['Arc3',1],Circle:['Circle3',1],RelJointMovJ:['MoveJR',0]};
 for(const k in MAP)t=calls(t,k,a=>{const[n,lin]=MAP[k];const np=k==='Arc'?2:k==='Circle'?3:1;if(a.length>np){const o=optS(a[a.length-1],lin);if(o!=null){a=a.slice(0,-1);if(o)a.push(o)}}return`${n}(${a.join(', ')})`});
 for(const[k,n,fr,lin]of[['RelMovJUser','GoUserR','user',0],['RelMovLUser','MoveUserR','user',1],['RelMovJTool','GoToolR','tool',0],['RelMovLTool','MoveToolR','tool',1]])
  t=calls(t,k,a=>{let o=a.length>1?optS(a[1],lin):'';if(o==null)o='';return`${n}(${a[0]}, ${ST[fr]}${o?', '+o:''})`});
 for(const[a,b]of[['DOInstant','DOExecute'],['ToolDOInstant','ToolDOExecute'],['AOInstant','AOExecute'],['VelJ','Speed'],['AccJ','Accel'],['VelL','SpeedS'],['AccL','AccelS'],['Print','print'],['SyncAll','Sync']])t=t.replace(new RegExp('\\b'+a+'(\\s*\\()','g'),b+'$1');
 t=t.replace(/^(\s*)((User|Tool)\s*\([^()\n]*\))[ \t]*$/gm,'$1-- $2  -- V3: se elige en el panel del robot o con "$3=n" en cada movimiento');
 return t}
/* ---------- API del controlador para Lua ---------- */
let ENV0=null;const env0=()=>ENV0||{};
function api(ti){const ON=1,OFF=0,idx=(i,n,w)=>{i=Math.round(+i);if(!(i>=1&&i<=n))throw new Error(`${w}: índice fuera de rango (1–${n})`);return i-1};
 const mv=fn=>{if(ti>0)throw new Error(`${fn}: las órdenes de movimiento solo se pueden usar en el hilo principal`)};
 const tgtQ=(p,fn)=>{if(p.joint&&!p.dirty&&!p.frameChanged)return p.joint.map(v=>v*d2r);const q=ik(flangeOf(p),planQ());if(!q)throw new Error(`${fn}: el punto no es alcanzable (cinemática inversa)`);return q};
 const tgtT=p=>p.pose?flangeOf(p):fk(p.joint.map(v=>v*d2r))[6];
 const rel=(P,o,fn,tool)=>{const p=luaPt(P,fn),d=arr6(o)||[0,0,0,0,0,0];if(d.some(isNaN))throw new Error(`${fn}: desplazamiento no válido`);const pose=p.pose||m2p(K.mul(K.inv(userM(p.user)),K.mul(fk(p.joint.map(v=>v*d2r))[6],toolM(p.tool))));
  const np=tool?m2p(K.mul(p2m(pose),p2m(d))):pose.map((v,i)=>v+d[i]);return{name:'',alias:'',pose:LUA.rt.__tab(np,[]),tool:p.tool,user:p.user}};
 const cur=()=>pt2lua({pose:curPose(),joint:ST.q.map(v=>v*r2d),tool:ST.tool,user:ST.user},'');
 const qd=(fn)=>enqueue({kind:'fn',fn});
 const A={ON,OFF,
  MovJ:async(P,o)=>{mv('MovJ');const p=luaPt(P,'MovJ',o);p.dirty=!P.joint;await enqueue(planJ(tgtQ(p,'MovJ'),opts(o)))},
  MovL:async(P,o)=>{mv('MovL');const p=luaPt(P,'MovL',o);await enqueue(planL(tgtT(p),opts(o)))},
  JointMovJ:async(P,o)=>{mv('JointMovJ');const p=luaPt(P,'JointMovJ',o);await enqueue(planJ(tgtQ(p,'JointMovJ'),opts(o)))},
  Arc:async(P1,P2,o)=>{mv('Arc');const a=luaPt(P1,'Arc',o),b=luaPt(P2,'Arc',o);await enqueue(planArc(tgtT(a),tgtT(b),opts(o)))},
  RelMovLUser:async(d,o)=>{mv('RelMovLUser');const T=fk(planQ())[6];await A.MovL(rel(pt2lua({pose:m2p(K.mul(K.inv(userM(ST.user)),K.mul(T,toolM(ST.tool)))),tool:ST.tool,user:ST.user}),d,'RelMovLUser'),o)},
  RelMovLTool:async(d,o)=>{mv('RelMovLTool');const T=fk(planQ())[6];await A.MovL(rel(pt2lua({pose:m2p(K.mul(K.inv(userM(ST.user)),K.mul(T,toolM(ST.tool)))),tool:ST.tool,user:ST.user}),d,'RelMovLTool',true),o)},
  RelMovJUser:async(d,o)=>{mv('RelMovJUser');const T=fk(planQ())[6];await A.MovJ(rel(pt2lua({pose:m2p(K.mul(K.inv(userM(ST.user)),K.mul(T,toolM(ST.tool)))),tool:ST.tool,user:ST.user}),d,'RelMovJUser'),o)},
  RelMovJTool:async(d,o)=>{mv('RelMovJTool');const T=fk(planQ())[6];await A.MovJ(rel(pt2lua({pose:m2p(K.mul(K.inv(userM(ST.user)),K.mul(T,toolM(ST.tool)))),tool:ST.tool,user:ST.user}),d,'RelMovJTool',true),o)},
  RelPointUser:(P,d)=>rel(P,d,'RelPointUser'),RelPointTool:(P,d)=>rel(P,d,'RelPointTool',true),
  GetPose:async(u,t)=>{await sync();return pt2lua({pose:curPose(t==null?ST.tool:+t,u==null?ST.user:+u),joint:ST.q.map(v=>v*r2d),tool:t==null?ST.tool:+t,user:u==null?ST.user:+u},'')},
  GetAngle:async()=>{await sync();return{joint:LUA.rt.__tab(ST.q.map(v=>v*r2d),[])}},
  DO:async(i,v,t)=>{const k=idx(i,16,'DO'),on=LUA.rt.__T(v)&&v!==0;await qd(()=>{ST.DO[k]=on;if(+t>=25)setTimeout(()=>{ST.DO[k]=!on},Math.min(60000,+t))})},DOInstant:(i,v)=>{ST.DO[idx(i,16,'DOInstant')]=LUA.rt.__T(v)&&v!==0},
  DI:i=>(ST.DI[idx(i,16,'DI')]||ST.DIw[i-1])?ON:OFF,
  ToolDO:async(i,v)=>{const k=idx(i,2,'ToolDO'),on=LUA.rt.__T(v)&&v!==0;await qd(()=>{if(k===0)gripSet(on);else ST.TDO[k]=on})},
  ToolDOInstant:(i,v)=>{const k=idx(i,2,'ToolDOInstant'),on=LUA.rt.__T(v)&&v!==0;if(k===0)gripSet(on);else ST.TDO[k]=on},ToolDI:i=>ST.TDI[idx(i,2,'ToolDI')]?ON:OFF,
  GetDO:i=>ST.DO[idx(i,16,'GetDO')]?ON:OFF,GetToolDO:i=>ST.TDO[idx(i,2,'GetToolDO')]?ON:OFF,
  Sleep:ms=>sleep(ms),
  Wait:async(x,to)=>{if(typeof x==='string'){const f=LUA.compile('return '+x);await sync();const t0=performance.now();for(;;){const r=await f(env0(),{...LUA.rt,__L:async()=>{}});const v=LUA.isMR(r)?r.v[0]:Array.isArray(r)?r[0]:r;if(LUA.rt.__T(v)&&v!==0)return true;if(to!=null&&performance.now()-t0>=+to)return false;await tickP();if(RUN.stop)throw STOP}}
   await enqueue({kind:'wait',T:Math.max(0,+x||0)/1000})},Sync:()=>sync(),SyncAll:()=>sync(),
  Circle:async(P1,P2,n,o)=>{mv('Circle');const a=luaPt(P1,'Circle',o),b=luaPt(P2,'Circle',o);await enqueue(planCircle(tgtT(a),tgtT(b),n,opts(o)))},
  RelJointMovJ:async(d,o)=>{mv('RelJointMovJ');const v=arr6(d);if(!v||v.some(isNaN))throw new Error('RelJointMovJ: desplazamiento no válido');const q=planQ().map((x,i)=>x+v[i]*d2r);await enqueue(planJ(q,opts(o)))},
  RelJoint:(P,d)=>{const p=luaPt(P,'RelJoint'),v=arr6(d);const j=(p.joint||tgtQ(p,'RelJoint').map(x=>x*r2d)).map((x,i)=>x+(v?v[i]:0));return{joint:LUA.rt.__tab(j,[])}},
  PositiveKin:(J,o)=>{const j=arr6(J&&J.joint?J.joint:J);if(!j)throw new Error('PositiveKin: punto no válido');const t=o&&o.tool!=null?+o.tool:ST.tool,u=o&&o.user!=null?+o.user:ST.user;return{pose:LUA.rt.__tab(curPose(t,u,j.map(x=>x*d2r)),[])}},
  InverseKin:(P,o)=>{const p=luaPt(P&&P.pose?P:{pose:P},'InverseKin',o);const q=ik(flangeOf(p),planQ());if(!q)throw new Error('InverseKin: el punto no es alcanzable (cinemática inversa)');return{joint:LUA.rt.__tab(q.map(x=>x*r2d),[])}},
  DOGroup:async(...a)=>{const L=[];for(const t of a){L.push([idx(t[1],16,'DOGroup'),LUA.rt.__T(t[2])&&t[2]!==0])}await qd(()=>{for(const[k,on]of L)ST.DO[k]=on})},
  DIGroup:(...a)=>LUA.rt.__tab(a.map(i=>A.DI(i)),[]),GetDOGroup:(...a)=>LUA.rt.__tab(a.map(i=>A.GetDO(i)),[]),
  AI:i=>ST.AI[idx(i,2,'AI')],AO:async(i,v)=>{const k=idx(i,2,'AO');await qd(()=>{ST.AO[k]=+v||0})},AOInstant:(i,v)=>{ST.AO[idx(i,2,'AOInstant')]=+v||0},GetAO:i=>ST.AO[idx(i,2,'GetAO')],ToolAI:i=>ST.TAI[idx(i,1,'ToolAI')],
  Print:(...a)=>log(a.map(LUA.tostr).join('\t'),'print'),Log:v=>log(LUA.tostr(v),'print'),
  Pause:()=>{RUN.paused=true;log('Programa en pausa (Pause)');renderRun()},
  ResetElapsedTime:async()=>{await sync();RUN.t0=performance.now()},ElapsedTime:async()=>{await sync();return Math.round(performance.now()-(RUN.t0??performance.now()))},
  SetGlobalVariable:(k,v)=>{env0()[k]=v;const g=ST.gvars.find(x=>x.name===k);if(g){g.value=v&&typeof v==='object'?LUA.tostr(v):v;save();renderGV()}},
  SetPayload:(m,x,y,z)=>{if(typeof m==='number'){ST.payload=Math.max(0,Math.min(5,m));ST.pcom=[+x||0,+y||0,+z||0];save()}},
  SetPostCollisionMode:m=>{ST.collAct=['stop','pause','drag','back'][+m]||'stop'},SetBackDistance:d=>{ST.backD=Math.max(0,Math.min(50,+d||0))},
  StartDrag:()=>{throw new Error('StartDrag: no se puede usar dentro de un programa')},
  CP:r=>{ST.cp=Math.max(0,Math.min(100,+r||0))},
  SpeedFactor:r=>{ST.spd=Math.max(1,Math.min(100,Math.round(+r)));renderTop()},VelJ:r=>{ST.vj=Math.max(1,Math.min(100,+r))},AccJ:r=>{ST.aj=Math.max(1,Math.min(100,+r))},VelL:r=>{ST.vl=Math.max(1,Math.min(100,+r))},AccL:r=>{ST.al=Math.max(1,Math.min(100,+r))},
  Tool:i=>{i=+i;if(!(i>=0&&i<NT))throw new Error('Tool: índice fuera de rango (0–9)');ST.tool=i;renderJog()},User:i=>{i=+i;if(!(i>=0&&i<NT))throw new Error('User: índice fuera de rango (0–9)');ST.user=i;renderJog()},
  SetCollisionLevel:l=>{ST.coll=Math.max(0,Math.min(5,Math.round(+l)||0));ST.collOn=ST.coll>0},Systime:()=>Math.round(performance.now()),
  /* Modbus TCP (maestro) */
  ModbusCreate:(ip,port,slave)=>{const d=mbDev(ip,port);if(!d){log(`Modbus: no responde ${ip}:${port||502}`,'warn');return MR([1,-1])}const id=++COM.mbId;COM.mb.set(id,{dev:d});log(`Modbus: conectado a ${d.name} (${ip}:${port||502}), id ${id}`);return MR([0,id])},
  ModbusClose:id=>{COM.mb.delete(+id);return 0},
  GetInBits:(id,a,n)=>bitsGet(mbOf(id).di,+a,+n),GetCoils:(id,a,n)=>bitsGet(mbOf(id).co,+a,+n),
  SetCoils:(id,a,n,t)=>{const b=mbOf(id).co;for(let i=0;i<+n;i++){const k=+a+i;if(k<0||k>=b.length)throw new Error(`Modbus: dirección fuera de rango (0–${b.length-1})`);b[k]=LUA.rt.__T(t&&t[i+1])&&t[i+1]!==0?1:0}renderCom();save();return 0},
  GetInRegs:(id,a,n,ty)=>regsGet(mbOf(id).ir,+a,+n,ty),GetHoldRegs:(id,a,n,ty)=>regsGet(mbOf(id).hr,+a,+n,ty),SetHoldRegs:(id,a,n,t,ty)=>{regsSet(mbOf(id).hr,+a,+n,t,ty);return 0},
  /* sockets TCP */
  TCPCreate:(srv,ip,port)=>{const id=++COM.tcpId;COM.tcp.set(id,{srv:LUA.rt.__T(srv)&&srv!==0,ip:String(ip),port:+port,on:false,rx:[]});return MR([0,id])},
  TCPStart:async(s,to)=>{const c=COM.tcp.get(+s);if(!c)return 1;const P=ST.tcpPeer;
   if(!c.srv){if(c.ip===P.ip&&c.port===+P.port){c.on=true;COM.peerConn=true;log(`TCP: conectado a ${c.ip}:${c.port}`);renderCom();return 0}log(`TCP: no responde ${c.ip}:${c.port}`,'warn');return 1}
   c.wait=true;renderCom();log(`TCP: servidor escuchando en el puerto ${c.port}; pulsa «Conectar con el robot» en Ajustes › Ajustes de comunicación`);const t0=performance.now();
   while(!c.on){await tickP();if(RUN.stop)throw STOP;if(+to>0&&performance.now()-t0>+to*1000){c.wait=false;renderCom();return 1}}return 0},
  TCPWrite:(s,buf)=>{const c=COM.tcp.get(+s);if(!c||!c.on)return 1;const txt=typeof buf==='string'?buf:buf&&typeof buf==='object'?String.fromCharCode(...arr(buf)):LUA.tostr(buf);COM.peerLog.push({d:'out',s:txt});
   if(ST.tcpPeer.echo)setTimeout(()=>peerSend(txt),50);renderCom();return 0},
  TCPRead:async(s,to,type)=>{const c=COM.tcp.get(+s);if(!c||!c.on)return MR([1,'']);const t0=performance.now();while(!c.rx.length){await tickP();if(RUN.stop)throw STOP;if(+to>0&&performance.now()-t0>+to*1000)return MR([1,''])}
   const m=c.rx.shift();return MR([0,String(type).toLowerCase()==='string'?m:LUA.rt.__tab([...m].map(ch=>ch.charCodeAt(0)),[])])},
  TCPDestroy:s=>{const c=COM.tcp.get(+s);if(c&&c.on)log('TCP: conexión cerrada');COM.tcp.delete(+s);COM.peerConn=[...COM.tcp.values()].some(x=>x.on);renderCom();return 0},
  /* bandejas */
  CreateTray:(name,dims,pts)=>{const P=tl(pts).map(x=>{const p=luaPt(x,'CreateTray');return{pose:p.pose||m2p(K.mul(K.inv(userM(p.user)),K.mul(fk(p.joint.map(v=>v*d2r))[6],toolM(p.tool)))),tool:p.tool,user:p.user}});trayMake(name,tl(dims),P);return 0},
  GetTrayPoint:(name,k)=>{const t=TRAYS.get(String(name));if(!t)throw new Error(`GetTrayPoint: no existe la bandeja «${name}»`);return pt2lua({pose:trayPt(t,k),tool:t.tool,user:t.user},'')},
  GetTrayTotal:name=>{const t=TRAYS.get(String(name));if(!t)throw new Error(`GetTrayTotal: no existe la bandeja «${name}»`);return trayN(t)},
  /* bus de campo */
  GetInputBool:a=>busG('inB',a,'GetInputBool'),GetInputInt:a=>busG('inI',a,'GetInputInt'),GetInputFloat:a=>busG('inF',a,'GetInputFloat'),GetOutputBool:a=>busG('outB',a,'GetOutputBool'),GetOutputInt:a=>busG('outI',a,'GetOutputInt'),GetOutputFloat:a=>busG('outF',a,'GetOutputFloat'),
  SetOutputBool:(a,v)=>busS('outB',a,LUA.rt.__T(v)&&v!==0?1:0,'SetOutputBool'),SetOutputInt:(a,v)=>busS('outI',a,Math.max(-2147483648,Math.min(2147483647,Math.trunc(+v||0))),'SetOutputInt'),SetOutputFloat:(a,v)=>busS('outF',a,+v||0,'SetOutputFloat'),
  /* complemento de pinza (Dobot+) */
  GripperInit:async()=>{if(!ST.plug.grip)throw new Error('GripperInit: el complemento de pinza no está instalado (Dobot+)');await sync();await sleep(600);ST.ginit=true;gripMove(1000);renderPlusL()},
  GripperMove:async(pos,force,speed)=>{if(!ST.plug.grip)throw new Error('GripperMove: el complemento de pinza no está instalado (Dobot+)');if(!ST.ginit)throw new Error('GripperMove: la pinza no está inicializada (GripperInit)');
   if(force!=null)ST.gforce=Math.max(20,Math.min(100,+force||50));if(speed!=null)ST.gspeed=Math.max(1,Math.min(100,+speed||50));await sync();const d=Math.abs((+pos||0)-ST.gpos);await sleep(150+d*0.8*100/ST.gspeed);gripMove(pos);renderPlusL()},
  GripperOpen:async()=>A.GripperMove(1000),GripperClose:async()=>A.GripperMove(0),GripperState:()=>!ST.ginit?0:ST.held?2:1,
  HL:async id=>{if(BL.ws)try{BL.ws.highlightBlock(id)}catch{}if(ti===0&&RUN.dbg&&RUN.prog==='blocks'){RUN.paused=true;renderRun();while(RUN.paused&&!RUN.stop)await tickP();if(RUN.stop)throw STOP}}};
 /* ---- v37: órdenes Lua de la controladora V3 (CC162, DobotStudio Pro 2.8) ----
    Fuente: DobotStudio Pro User Guide (CR y Nova, CC162) V2.8.0, anexo C «Script Commands».
    Opciones en un texto: "User=1 Tool=2 CP=50 Speed=50 Accel=20 SYNC=1" (Go, MoveJ) o con SpeedS/AccelS (Move, Arc3, Circle3). */
 const tab=a=>LUA.rt.__tab(a,[]);
 const o3=(o,fn,lin)=>{const r={};if(o==null||o==='')return r;
  if(typeof o==='object')throw new Error(`${fn}: en la V3 las opciones van en un texto entre comillas, por ejemplo "CP=50 ${lin?'SpeedS':'Speed'}=50"`);
  const s=String(o),re=/([A-Za-z_]+)\s*=\s*(-?\d+(?:\.\d+)?)/g;let m,n=0;
  while((m=re.exec(s))){n++;const k=m[1].toLowerCase(),v=+m[2],c=(a,b)=>Math.max(a,Math.min(b,v));
   if(k==='user')r.user=Math.round(v);else if(k==='tool')r.tool=Math.round(v);else if(k==='cp')r.cp=c(0,100);else if(k==='sync')r.sync=v===1;else if(k==='stop'&&fn==='Move')r.stop=Math.round(v);
   else if(k===(lin?'speeds':'speed'))r.v=c(1,100);else if(k===(lin?'accels':'accel'))r.a=c(1,100);
   else log(`${fn}: la opción ${m[1]} no vale para esta orden (${lin?'SpeedS, AccelS':'Speed, Accel'}, CP, User, Tool, SYNC) y no se tiene en cuenta`,'warn')}
  if(!n&&s.trim())throw new Error(`${fn}: opciones no válidas «${s}» (ejemplo: "CP=50 ${lin?'SpeedS':'Speed'}=50")`);return r};
 const op3=(r,lin)=>({v:r.v,a:r.a,cp:r.cp,speed:lin&&ST.tcpV?ST.tcpV:undefined});
 const isCart=P=>P&&typeof P==='object'&&(P.pose||P.coordinate);
 const needCart=(P,fn)=>{if(!P||typeof P!=='object')throw new Error(`${fn}: se esperaba un punto (por ejemplo P1)`);if(!isCart(P))throw new Error(`${fn}: solo admite puntos cartesianos; para un punto {joint = {...}} usa MoveJ`)};
 const fin=async(r,o)=>{if(o.sync)await r.done};
 const tcpLen=(T0,T1)=>{const a=K.pos(T0),b=K.pos(T1);return Math.hypot(a[0]-b[0],a[1]-b[1],a[2]-b[2])*1000};
 const ioTr=(list,L,fn)=>{const out=[];for(const g of tl(list)){if(!g||typeof g!=='object')throw new Error(`${fn}: cada salida va en una tabla {Mode, Distance, Index, Status}`);
   const mode=+g[1],d=+g[2],k=idx(g[3],16,fn),on=+g[4]===1||g[4]===true;if(isNaN(d))throw new Error(`${fn}: distancia no válida`);
   let f=mode===1?(L>1e-6?Math.abs(d)/L:1):Math.abs(d)/100;f=Math.max(0,Math.min(1,f));if(d<0)f=1-f;out.push({f,k,on,done:false})}return out};
 const curP=(u,t)=>m2p(K.mul(K.inv(userM(u)),K.mul(fk(planQ())[6],toolM(t))));
 const ptOf=(pose,t,u)=>{const tb=tab(pose);return{name:'',alias:'',pose:tb,coordinate:tb,tool:t,user:u}};
 const chkT=(i,w)=>{i=Math.round(+i);if(!(i>=0&&i<NT))throw new Error(`${w}: índice fuera de rango (0–9)`);return i};
 const V3={
  Go:async(P,o)=>{mv('Go');needCart(P,'Go');const r=o3(o,'Go',0),p=luaPt(P,'Go',r);p.dirty=!P.joint;await fin(await enqueue(planJ(tgtQ(p,'Go'),op3(r,0))),r)},
  Move:async(P,o)=>{mv('Move');needCart(P,'Move');const r=o3(o,'Move',1),p=luaPt(P,'Move',r);
   if(r.stop!=null){const k=idx(r.stop,16,'Move (STOP)');await sync();const it=planL(tgtT(p),op3(r,1),'Move');it.stopDI=k;await (await enqueue(it)).done;return}
   await fin(await enqueue(planL(tgtT(p),op3(r,1),'Move')),r)},
  MoveJ:async(P,o)=>{mv('MoveJ');if(!P||typeof P!=='object'||!P.joint)throw new Error('MoveJ: el punto debe tener ángulos articulares {joint = {...}}; para un punto cartesiano usa Go');
   const r=o3(o,'MoveJ',0),p=luaPt({joint:P.joint},'MoveJ');await fin(await enqueue(planJ(p.joint.map(v=>v*d2r),op3(r,0))),r)},
  Arc3:async(P1,P2,o)=>{mv('Arc3');needCart(P1,'Arc3');needCart(P2,'Arc3');const r=o3(o,'Arc3',1),a=luaPt(P1,'Arc3',r),b=luaPt(P2,'Arc3',r);await fin(await enqueue(planArc(tgtT(a),tgtT(b),op3(r,1))),r)},
  Circle3:async(P1,P2,n,o)=>{mv('Circle3');needCart(P1,'Circle3');needCart(P2,'Circle3');const r=o3(o,'Circle3',1),a=luaPt(P1,'Circle3',r),b=luaPt(P2,'Circle3',r);await fin(await enqueue(planCircle(tgtT(a),tgtT(b),n,op3(r,1))),r)},
  GoIO:async(P,list,o)=>{mv('GoIO');needCart(P,'GoIO');const r=o3(o,'GoIO',0),p=luaPt(P,'GoIO',r);p.dirty=!P.joint;const T0=fk(planQ())[6],it=planJ(tgtQ(p,'GoIO'),op3(r,0));it.io=ioTr(list,tcpLen(T0,fk(qPlan)[6]),'GoIO');await fin(await enqueue(it),r)},
  MoveIO:async(P,list,o)=>{mv('MoveIO');needCart(P,'MoveIO');const r=o3(o,'MoveIO',1),p=luaPt(P,'MoveIO',r);const T0=fk(planQ())[6],it=planL(tgtT(p),op3(r,1),'MoveIO');it.io=ioTr(list,tcpLen(T0,fk(qPlan)[6]),'MoveIO');await fin(await enqueue(it),r)},
  MoveJIO:async(P,list,o)=>{mv('MoveJIO');if(!P||!P.joint)throw new Error('MoveJIO: el punto debe tener ángulos articulares {joint = {...}}; para un punto cartesiano usa GoIO');const r=o3(o,'MoveJIO',0),p=luaPt({joint:P.joint},'MoveJIO');const T0=fk(planQ())[6],it=planJ(p.joint.map(v=>v*d2r),op3(r,0));it.io=ioTr(list,tcpLen(T0,fk(qPlan)[6]),'MoveJIO');await fin(await enqueue(it),r)},
  RP:(P,d)=>{if(!P||typeof P!=='object')throw new Error('RP: se esperaba un punto (por ejemplo P1)');const p=luaPt(P,'RP'),v=[1,2,3,4,5,6].map(i=>+((d&&d[i])??0));if(v.some(isNaN))throw new Error('RP: desplazamiento no válido');
   const pose=p.pose||m2p(K.mul(K.inv(userM(p.user)),K.mul(fk(p.joint.map(x=>x*d2r))[6],toolM(p.tool))));return ptOf(pose.map((x,i)=>x+v[i]),p.tool,p.user)},
  RJ:(P,d)=>{if(!P||typeof P!=='object')throw new Error('RJ: se esperaba un punto');const p=luaPt(P,'RJ'),v=[1,2,3,4,5,6].map(i=>+((d&&d[i])??0));const j=(p.joint||tgtQ(p,'RJ').map(x=>x*r2d)).map((x,i)=>x+v[i]);return{joint:tab(j)}},
  GoR:async(d,o)=>{mv('GoR');const r=o3(o,'GoR',0),u=r.user??ST.user,t=r.tool??ST.tool,v=[1,2,3].map(i=>+((d&&d[i])??0));const c=curP(u,t);await V3.Go(ptOf(c.map((x,i)=>i<3?x+v[i]:x),t,u),o?String(o).replace(/\b(User|Tool)\s*=\s*\d+/gi,''):o)},
  MoveR:async(d,o)=>{mv('MoveR');const r=o3(o,'MoveR',1),u=r.user??ST.user,t=r.tool??ST.tool,v=[1,2,3].map(i=>+((d&&d[i])??0));const c=curP(u,t);await V3.Move(ptOf(c.map((x,i)=>i<3?x+v[i]:x),t,u),o?String(o).replace(/\b(User|Tool)\s*=\s*\d+/gi,''):o)},
  GoUserR:async(d,U,o)=>{mv('GoUserR');const u=chkT(U,'GoUserR'),r=o3(o,'GoUserR',0),t=r.tool??ST.tool,v=arr6(d);if(!v||v.some(isNaN))throw new Error('GoUserR: desplazamiento no válido');await V3.Go(ptOf(curP(u,t).map((x,i)=>x+v[i]),t,u),o?String(o).replace(/\bTool\s*=\s*\d+/gi,''):o)},
  MoveUserR:async(d,U,o)=>{mv('MoveUserR');const u=chkT(U,'MoveUserR'),r=o3(o,'MoveUserR',1),t=r.tool??ST.tool,v=arr6(d);if(!v||v.some(isNaN))throw new Error('MoveUserR: desplazamiento no válido');await V3.Move(ptOf(curP(u,t).map((x,i)=>x+v[i]),t,u),o?String(o).replace(/\bTool\s*=\s*\d+/gi,''):o)},
  GoToolR:async(d,Tl,o)=>{mv('GoToolR');const t=chkT(Tl,'GoToolR'),r=o3(o,'GoToolR',0),u=r.user??ST.user,v=arr6(d);if(!v||v.some(isNaN))throw new Error('GoToolR: desplazamiento no válido');await V3.Go(ptOf(m2p(K.mul(p2m(curP(u,t)),p2m(v))),t,u),o?String(o).replace(/\bUser\s*=\s*\d+/gi,''):o)},
  MoveToolR:async(d,Tl,o)=>{mv('MoveToolR');const t=chkT(Tl,'MoveToolR'),r=o3(o,'MoveToolR',1),u=r.user??ST.user,v=arr6(d);if(!v||v.some(isNaN))throw new Error('MoveToolR: desplazamiento no válido');await V3.Move(ptOf(m2p(K.mul(p2m(curP(u,t)),p2m(v))),t,u),o?String(o).replace(/\bUser\s*=\s*\d+/gi,''):o)},
  MoveJR:async(d,o)=>{mv('MoveJR');const v=arr6(d);if(!v||v.some(isNaN))throw new Error('MoveJR: desplazamiento no válido');const r=o3(o,'MoveJR',0);await fin(await enqueue(planJ(planQ().map((x,i)=>x+v[i]*d2r),op3(r,0))),r)},
  Speed:r=>{ST.vj=Math.max(1,Math.min(100,+r||1))},Accel:r=>{ST.aj=Math.max(1,Math.min(100,+r||1))},SpeedS:r=>{ST.vl=Math.max(1,Math.min(100,+r||1))},AccelS:r=>{ST.al=Math.max(1,Math.min(100,+r||1))},
  SpeedR:r=>{ST.vr=Math.max(1,Math.min(100,+r||1))},AccelR:r=>{ST.ar=Math.max(1,Math.min(100,+r||1))},
  TCPSpeed:v=>{v=+v;if(!(v>0))throw new Error('TCPSpeed: velocidad no válida (mm/s)');ST.tcpV=Math.min(100000,v)},TCPSpeedEnd:()=>{ST.tcpV=0},
  GetPose:o=>{const r=o3(o,'GetPose',0),t=r.tool??ST.tool,u=r.user??ST.user,c=curPose(t,u),T=tab(c);const x=tab(c);x.coordinate=T;x.pose=T;x.tool=t;x.user=u;x.joint=tab(ST.q.map(v=>v*r2d));x.armOrientation=tab(armOri(ST.q.map(v=>v*r2d)));return x},
  GetAngle:()=>{const j=ST.q.map(v=>v*r2d),x=tab(j);x.joint=tab(j);return x},
  CheckGo:P=>chk(P,0),CheckMove:P=>chk(P,1),
  InverseSolution:(P,U,Tl,near,J)=>{const pose=arr6(P&&(P.pose||P.coordinate)||P);if(!pose||pose.some(isNaN))throw new Error('InverseSolution: punto no válido');const u=chkT(U??0,'InverseSolution'),t=chkT(Tl??0,'InverseSolution');
   const jn=+near===1&&J?arr6(J.joint||J):null,q=ik(K.mul(K.mul(userM(u),p2m(pose)),K.inv(toolM(t))),jn?jn.map(v=>v*d2r):ST.q);if(!q)throw new Error('InverseSolution: el punto no tiene solución (cinemática inversa)');const x=tab(q.map(v=>v*r2d));x.joint=tab(q.map(v=>v*r2d));return x},
  WaitDI:async(i,v,per)=>{const k=idx(i,16,'WaitDI'),want=LUA.rt.__T(v)&&v!==0;for(;;){if(!!(ST.DI[k]||ST.DIw[k])===want)return;await sleep(Math.max(10,+per||50));if(RUN.stop)throw STOP}},
  DOExecute:(i,v)=>A.DOInstant(i,v),ToolDOExecute:(i,v)=>A.ToolDOInstant(i,v),AOExecute:(i,v)=>A.AOInstant(i,v),
  ToolAnalogMode:m=>{ST.tamode=+m||0},SetToolPower:s=>{log(+s===1?'Herramienta sin alimentación (SetToolPower)':'Herramienta alimentada (SetToolPower)')},
  Wait:async ms=>{if(typeof ms==='string')throw new Error('Wait: en la V3 solo admite un tiempo en ms; para esperar una entrada usa WaitDI(1, ON, 50)');await enqueue({kind:'wait',T:Math.max(0,+ms||0)/1000})},
  Systime:()=>Date.now(),
  SetUser:async(i,t)=>{const k=chkT(i,'SetUser'),v=arr6(t);if(!v||v.some(isNaN))throw new Error('SetUser: valores no válidos');await qd(()=>{bk3('users');ST.users[k]=v})},
  SetTool:async(i,t)=>{const k=chkT(i,'SetTool'),v=arr6(t);if(!v||v.some(isNaN))throw new Error('SetTool: valores no válidos');await qd(()=>{bk3('tools');ST.tools[k]=v})},
  CalcUser:(i,dir,t)=>{const k=chkT(i,'CalcUser'),v=arr6(t);if(!v||v.some(isNaN))throw new Error('CalcUser: valores no válidos');const B=userM(k),D=p2m(v);return tab(m2p(+dir===1?calcL(B,D):K.mul(B,D)))},
  CalcTool:(i,dir,t)=>{const k=chkT(i,'CalcTool'),v=arr6(t);if(!v||v.some(isNaN))throw new Error('CalcTool: valores no válidos');const B=toolM(k),D=p2m(v);return tab(m2p(+dir===1?calcL(B,D):K.mul(B,D)))},
  LoadSet:async(w,inert)=>{w=+w;if(!(w>=0&&w<=5))throw new Error('LoadSet: el peso debe estar entre 0 y 5 kg (CR5)');await qd(()=>{bk3('payload');ST.payload=w})},LoadSwitch:s=>{ST.loadSw=+s===1},
  ModbusCreate:(ip,port,slave)=>{if(COM.mb.size>=5)return MR([1,-1]);const loc=ip==null||ip===''||String(ip)==='127.0.0.1'||String(ip)==='0.0.0.1'||String(ip)==='localhost';
   const d=loc?{bank:ST.mbSelf,name:'controlador (esclavo propio)'}:mbDev(ip,port);if(!d){log(`Modbus: no responde ${ip}:${port||502}`,'warn');return MR([3,-1])}
   let id=0;while(COM.mb.has(id))id++;COM.mb.set(id,{dev:d});log(`Modbus: conectado a ${d.name}${loc?'':` (${ip}:${port||502})`}, id ${id}`);return MR([0,id])},
  UDPCreate:(srv,ip,port)=>{const id=++COM.tcpId,P=ST.tcpPeer,on=String(ip)===P.ip||LUA.rt.__T(srv)&&srv!==0;COM.tcp.set(id,{srv:LUA.rt.__T(srv)&&srv!==0,ip:String(ip),port:+port,on,rx:[],udp:1});if(on){COM.peerConn=true;renderCom()}return MR([0,id])},
  UDPWrite:(s,b)=>A.TCPWrite(s,b),UDPRead:(s,to,ty)=>A.TCPRead(s,to,ty)};
 /* órdenes de la V3 que el simulador no reproduce */
 for(const k of['ServoJ','ServoP','GetTraceStartPose','StartTrace','GetPathStartPose','StartPath','InitCam','TriggerCam','SendCam','RecvCam','DestroyCam','CnvVison','GetCnvObject','SetCnvPointOffset','SetCnvTimeCompensation','SyncCnv','StopSyncCnv','SetSafeSkin','SetABZPPC','GetABZ'])
  V3[k]=()=>{throw new Error(`${k}: es una orden de la V3, pero el simulador no la reproduce`)};
 /* órdenes de la V4 que no existen en la V3: error con la equivalente */
 const BLK={};for(const[k,h]of V4ONLY)BLK[k]=()=>{throw new Error(h?`${k}() es de la V4; en la controladora V3 usa ${h}`:`${k}() es de la V4 y no existe en la controladora V3`)};
 A.$L=Object.assign({},A,V3,BLK);
 const chk=(P,lin)=>{const fn=lin?'CheckMove':'CheckGo';if(!isCart(P))return 17;const sv=qPlan;try{const p=luaPt(P,fn);p.dirty=!P.joint;if(lin)planL(tgtT(p),{},fn);else planJ(tgtQ(p,fn),{});return 0}
  catch(e){const m=e.message||'';if(/hombro/.test(m))return lin?32:16;if(/muñeca/.test(m))return lin?35:26;if(/codo/.test(m))return lin?36:27;if(/límite/.test(m))return 18;if(/no es alcanzable|cinemática/.test(m))return lin?33:17;throw e}finally{qPlan=sv}};
 return A}
const arr=t=>{const o=[];for(let i=1;t[i]!==undefined;i++)o.push(+t[i]&255);return o};
async function runProg(dbg){if(RUN.on){if(RUN.paused&&!RUN.dbg){if(ST.alarms.length){log('Borra antes las alarmas','warn');return}ST.hold=false;RUN.paused=false;renderRun()}return}
 try{canMove()}catch(e){log(e.message,'err');renderRun();return}
 if(ST.prog==='blocks'&&BL.ws)BL.gen();const srcs=ST.prog==='blocks'?[ST.blocksLua,...(ST.blocksThr||[])]:ST.threads;const fs=[];
 for(let i=0;i<srcs.length;i++){try{fs.push(LUA.compile(srcs[i]||''))}catch(e){log(`Error de sintaxis en la línea ${e.line||'?'}${i?` (subhilo ${i})`:''}: ${e.message}`,'err');if(ST.prog==='script'){ST.tab=i;markLine(e.line,true)}return}}
 let fg=null;if(ST.glob&&ST.glob.trim())try{fg=LUA.compile(ST.glob)}catch(e){log(`Error de sintaxis en la línea ${e.line||'?'} (global.lua): ${e.message}`,'err');if(ST.prog==='script'){ST.tab=-1;markLine(e.line,true)}return}
 const shared={...LUA.stdlib(s=>log(s,'print'))};ST.gvars.forEach(g=>{shared[g.name]=g.type==='number'?+g.value:g.type==='bool'?g.value===true||g.value==='true':String(g.value??'')});ST.points.forEach(p=>{const o=pt2lua(p);shared[p.name]=o;if(p.alias&&/^[A-Za-z_]\w*$/.test(p.alias)&&!(p.alias in shared))shared[p.alias]=o});
 Object.assign(RUN,{on:true,paused:false,stop:false,dbg:!!dbg,line:0,lines:srcs.map(()=>0),cnt:0,ty:performance.now(),prog:ST.prog});Object.assign(ST,{vj:ST.mdef.vj,aj:ST.mdef.aj,vl:ST.mdef.vl,al:ST.mdef.al,cp:ST.mdef.cp,tcpV:0});RUN.bk=null;ST.hold=false;RUN.t0=performance.now();COM.mb.clear();TRAYS.clear();for(const t of ST.trays)try{trayMake(t.name,t.d,t.P.slice(0,t.d.length===1?2:t.d.length===2?4:8).map(p=>({pose:p,tool:t.tool,user:t.user})))}catch(e){log(`Bandeja ${t.name}: ${e.message}`,'warn')}
 renderRun();log(`Programa (${ST.prog==='blocks'?'bloques':'script'}) en marcha${dbg?' en modo depuración':''}`+(fs.length>1?` · ${fs.length-1} subhilo(s)`:''));
 const mkRt=ti=>({...LUA.rt,__L:async ln=>{RUN.lines[ti]=ln;if(ti===0)RUN.line=ln;if(RUN.stop)throw STOP;if(RUN.prog==='script'){if(ti===ST.tab)markLine(ln);if(ti===0&&RUN.dbg){RUN.paused=true;renderRun()}}
   while(RUN.paused&&!RUN.stop)await tickP();if(RUN.stop)throw STOP;
   if(++RUN.cnt%150===0||performance.now()-RUN.ty>25){RUN.ty=performance.now();await new Promise(r=>setTimeout(r,0))}}});
 const env=ti=>{const a=api(ti).$L;return new Proxy(shared,{get:(t,k)=>k in a?a[k]:t[k],set:(t,k,v)=>{if(k in a)throw new Error(`no se puede cambiar ${String(k)}`);t[k]=v;return true},has:()=>true})};
 let err=null;const fail=(e,ti)=>{if(e===STOP||e.message==='STOP')return;if(!err){err=e;alarm(`Error en la línea ${RUN.lines[ti]??'?'}${ti<0?' (global.lua)':ti?` (subhilo ${ti})`:''}: ${e.message}`)}};
 ENV0=env(0);if(fg)try{await fg(ENV0,mkRt(-1))}catch(e){fail(e,-1);RUN.on=false;renderRun();return}
 const subs=fs.slice(1).map((f,i)=>f(env(i+1),mkRt(i+1)).catch(e=>fail(e,i+1)));
 try{await fs[0](env(0),mkRt(0));await sync();if(!err)log('Programa terminado','ok')}catch(e){if(e===STOP||e.message==='STOP'){if(!err)log('Programa detenido','warn')}else fail(e,0)}
 finally{RUN.stop=true;await Promise.allSettled(subs);clearQueue(STOP);sleepW.splice(0).forEach(w=>w.rej(STOP));for(const c of COM.tcp.values())c.on=false;COM.tcp.clear();COM.peerConn=false;COM.mb.clear();
  if(RUN.bk){Object.assign(ST,RUN.bk);RUN.bk=null}ST.tcpV=0;ENV0=null;RUN.on=false;RUN.paused=false;RUN.dbg=false;RUN.stop=false;ST.hold=false;markLine(0);if(BL.ws)try{BL.ws.highlightBlock(null)}catch{}renderRun();renderIO();renderCom();save()}}
/* ---------- bucle (lo llama el bucle de dibujo del simulador) ---------- */
let last=performance.now(),urChk=0,urPrev=1,pPrev=null,qPrev=null,qdPrev=[0,0,0,0,0,0];
function tick(now){const dt=Math.min(0.05,(now-last)/1000);last=now;
 // sala (v35): el CR5 lo simula el navegador de otro alumno; aquí solo se dibuja
 if(window.SALA&&SALA.on&&!SALA.mine('CR5')){draw();if(open)render3();return}
 if(now-urChk>100){urChk=now;const u=urClear(fk(ST.q));if(ST.en&&u<0&&urPrev>=0&&!busyQ()&&!jog)alarm('Colisión: un robot UR ha chocado con el CR5');urPrev=u}
 if(!qPaused()){for(const w of sleepW)w.left-=dt;for(let i=sleepW.length-1;i>=0;i--)if(sleepW[i].left<=0)sleepW.splice(i,1)[0].res()}
 safeTick();remTick();thermTick(dt);if(BACK)backTick(dt);else{execTick(dt);jogTick(dt)}if(busyQ()||jog)histTick();if(dt>0){const qd=qPrev?ST.q.map((v,i)=>(v-qPrev[i])/dt):[0,0,0,0,0,0];ST.qd=qd;ST.qdd=qd.map((v,i)=>(v-qdPrev[i])/dt);qdPrev=qd;qPrev=ST.q.slice();const pp=K.pos(fk(ST.q)[6]);ST.vtcp=pPrev?0.8*(ST.vtcp||0)+0.2*Math.hypot(pp[0]-pPrev[0],pp[1]-pPrev[1],pp[2]-pPrev[2])*1000/dt:0;pPrev=pp}
 draw();if(open){render3();if(now-tUI>120){tUI=now;liveUI()}}}
let tUI=0;
/* ---------- E/S para el cableado de la célula ---------- */
const src=()=>[...ST.DO.map((_,i)=>['C5.DO'+(i+1),'CR5 · DO'+(i+1)]),...SON.map((n,i)=>['C5.SO'+i,'CR5 · '+n]),['C5.TDO2','CR5 · ToolDO2'],['C5.run','CR5 · programa en marcha'],['C5.alarm','CR5 · alarma']];
const dst=()=>[...ST.DI.map((_,i)=>['C5.DI'+(i+1),'CR5 · DI'+(i+1)]),...SIN.map((n,i)=>['C5.SI'+i,'CR5 · '+n])];
function val(id){const m=id.match(/^C5\.([A-Za-z]+)(\d*)$/);if(!m)return false;switch(m[1]){case'DO':return!!ST.DO[m[2]-1];case'TDO':return!!ST.TDO[m[2]-1];case'run':return RUN.on;case'SO':return soVal(+m[2]);case'alarm':return ST.alarms.length>0||ST.estop}return false}
function clearIn(tg){ST.DIw.fill(false);SAF.wv.clear();if(tg){SAF.wired.clear();for(const t of tg){const m=String(t).match(/^C5\.SI(\d)$/);if(m)SAF.wired.add(+m[1])}}}function setIn(id){{const m=id.match(/^C5\.SI(\d)$/);if(m){SAF.wv.add(+m[1]);return}}const m=id.match(/^C5\.DI(\d+)$/);if(m)ST.DIw[m[1]-1]=true}
/* ---------- v23: lo que faltaba del software original ---------- */
/* ---- códigos de alarma: ids y significado de la tabla oficial de alarmas del controlador (el texto, traducido) ---- */
const ALC={'-2':[1,'Detección de colisión','Se ha detectado una colisión','Elimina la causa de la colisión, borra la alarma y vuelve a ejecutar.'],
 16:[5,'Planificación','El punto planificado está cerca de la singularidad de hombro','Elige otros puntos o usa movimientos articulares cerca de la singularidad.'],
 17:[5,'Planificación','Error de cinemática inversa: no hay solución','Elige otro punto de destino, lejos de singularidades y de puntos inalcanzables.'],
 19:[5,'Planificación','Los puntos de la orden Arc o Circle no son válidos (coinciden o están alineados)','Elige otros puntos que cumplan lo que pide la orden.'],
 26:[5,'Planificación','El punto planificado está cerca de la singularidad de muñeca','Elige otros puntos o usa movimientos articulares cerca de la singularidad.'],
 27:[5,'Planificación','El punto planificado está cerca de la singularidad de codo','Elige otros puntos o usa movimientos articulares cerca de la singularidad.'],
 116:[1,'Parada de emergencia','Se ha pulsado el botón de parada de emergencia','Suelta el botón; después se puede seguir con normalidad.'],
 132:[1,'Parada de emergencia','Se ha activado la señal de parada de emergencia del software','Restablece la señal; después se puede seguir con normalidad.'],
 133:[1,'Parada de emergencia','Se ha activado la señal de parada de emergencia del usuario','Restablece la señal de parada de emergencia del usuario; después se puede seguir.'],
 2050:[0,'Parada de protección','Parada de protección','Elimina la causa y restablece la señal de parada de protección.']};
for(let j=1;j<=6;j++){ALC[64+2*(j-1)]=[5,'Límite articular',`Alarma de límite positivo de la articulación ${j}`,'Comprueba el ángulo y el límite por software; sal del límite moviendo en sentido contrario o cambia el límite.'];ALC[65+2*(j-1)]=[5,'Límite articular',`Alarma de límite negativo de la articulación ${j}`,'Comprueba el ángulo y el límite por software; sal del límite moviendo en sentido contrario o cambia el límite.']}
function acode(m){if(/^Parada de emergencia del usuario/.test(m))return 133;if(/^Parada de emergencia/.test(m))return 132;if(/Detección de colisión|Colisión/.test(m))return -2;if(/singularidad de hombro/.test(m))return 16;if(/singularidad de muñeca/.test(m))return 26;if(/singularidad de codo|singularidad/.test(m))return 27;
 if(/alineados/.test(m))return 19;if(/no es alcanzable|cinemática inversa/.test(m))return 17;const j=m.match(/J(\d) fuera de su límite( negativo)?/);if(j)return 64+2*(j[1]-1)+(j[2]?1:0);if(/^Parada de protección/.test(m))return 2050;return null}
/* ---- E/S de seguridad ---- */
const SIN=['SI_02','SI_03','SI_04','SI_05','SI_10'],SON=['SO_03','SO_05'];
const SIF=[['none','Reservado'],['estop','Parada de emergencia del usuario'],['pstop','Parada de protección'],['prst','Rearme de la parada de protección'],['reduced','Modo reducido']];
const SOF=[['none','Reservado'],['estop','Estado de parada de emergencia'],['nonstop','Estado sin parada'],['reduced','Estado de modo reducido'],['running','Estado en marcha'],['home','Estado en posición inicial segura'],['pstop','Estado de parada de protección'],['sysestop','Estado de parada de emergencia del sistema'],['uestop','Estado de parada de emergencia del usuario']];
const SAF={ues:false,ps:false,psLatch:false,red:false,prstPrev:false,wired:new Set(),wv:new Set()},REDSPD=25;
const siVal=i=>SAF.wired.has(i)?SAF.wv.has(i):!!ST.SI[i];
const soVal=i=>{switch(ST.soFn[i]){case'estop':return ST.estop||SAF.ues;case'nonstop':return!(ST.estop||SAF.ues||SAF.ps);case'reduced':return SAF.red;case'running':return RUN.on&&!RUN.paused;case'home':return ST.q.every((v,k)=>Math.abs(v*r2d-ST.home[k])<1);case'pstop':return SAF.ps;case'sysestop':return ST.estop;case'uestop':return SAF.ues}return false};
function safeTick(){let ue=false,ps=false,red=false,rst=false,hasRst=false;
 ST.siFn.forEach((f,i)=>{const v=siVal(i);if(f==='estop'&&!v)ue=true;if(f==='pstop'&&!v)ps=true;if(f==='reduced'&&v)red=true;if(f==='prst'){hasRst=true;if(v)rst=true}});
 if(ue&&!SAF.ues){stopAll(true);ST.en=false;ST.drag=false;const m='Parada de emergencia del usuario (entrada de seguridad)';if(!ST.alarms.includes(m))ST.alarms.push(m);log(m,'err');renderTop();renderRun()}SAF.ues=ue;
 if(ps&&!SAF.psLatch){SAF.psLatch=true;jog=null;log('Parada de protección: el robot se detiene (entrada de seguridad)','err')}
 if(SAF.psLatch&&!ps&&(!hasRst||rst&&!SAF.prstPrev)){SAF.psLatch=false;log('Parada de protección rearmada: el robot sigue','ok')}
 SAF.prstPrev=rst;SAF.ps=SAF.psLatch;if(red!==SAF.red){SAF.red=red;log(red?`Modo reducido: velocidad limitada al ${REDSPD} %`:'Fin del modo reducido')}}
/* ---- control remoto: E/S remota, Modbus remoto y TCP/IP ---- */
const RDI=[['start','Inicio'],['pause','Pausa'],['resume','Reanudar'],['stop','Parada'],['clr','Borrar alarma'],['pwr','Encender']],
 RDO=[['stop','Estado de parada'],['pause','Estado de pausa'],['alarm','Estado de alarma'],['run','Estado en marcha'],['warn','Estado de aviso'],['pwr','Estado de alimentación'],['remote','Estado remoto'],['coll','Estado de colisión']];
const REM=()=>ST.remote.mode!=='online';let remPrev={};
function remAct(k){const R=ST.remote;
 if(k==='start'&&!RUN.on){const i=ST.projects.findIndex(p=>p.name===R.proj);if(i<0){log('Control remoto: no hay proyecto elegido','warn');return}if(i!==ST.pj){pjStore();pjLoad(i);if(ST.prog==='blocks')BL.reload()}log(`Control remoto: inicio del proyecto ${R.proj}`);runProg()}
 if(k==='pause'&&RUN.on&&!RUN.paused){RUN.paused=true;log('Control remoto: pausa');renderRun()}
 if(k==='resume'&&RUN.on&&RUN.paused){log('Control remoto: reanudar');runProg()}
 if(k==='stop'){if(RUN.on||busyQ())stopAll();ST.en=false;log('Control remoto: parada (robot deshabilitado)');renderTop();renderRun()}
 if(k==='clr'&&ST.alarms.length){ST.alarms=[];log('Control remoto: alarmas borradas');renderTop()}
 if(k==='pwr'&&!ST.en&&!ST.estop&&!SAF.ues&&!ST.alarms.length){ST.en=true;log('Control remoto: robot habilitado','ok');renderTop()}}
function remTick(){const R=ST.remote;if(R.mode!=='io'&&R.mode!=='modbus'){remPrev={};return}
 const io=R.mode==='io',map=io?R.io:R.mb,get=a=>io?(a>0&&(ST.DI[a-1]||ST.DIw[a-1])):(a>=0&&a<16&&!!ST.mbSelf.co[a]);
 for(const[k]of RDI){const v=get(map[k]),p=!!remPrev[k];remPrev[k]=v;if(R.trig==='fall'?(!v&&p):(v&&!p))remAct(k)}
 const st={stop:!RUN.on,pause:RUN.on&&RUN.paused,alarm:ST.alarms.length>0||ST.estop,run:RUN.on&&!RUN.paused,warn:SAF.red||SAF.ps,pwr:true,remote:true,coll:ST.alarms.some(a=>acode(a)===-2)};
 const out=io?R.ioOut:R.mbOut;for(const[k]of RDO){const a=out[k];if(io){if(a>0)ST.DO[a-1]=st[k]}else if(a>=0&&a<16)ST.mbSelf.di[a]=st[k]?1:0}}
/* Dashboard (puerto 29999 del controlador real): órdenes de texto como las que manda un PC o un PLC por TCP/IP */
const DASH=[];
function robotMode(){if(ST.alarms.length||ST.estop||SAF.ues)return 9;if(!ST.en)return 4;if(ST.drag)return 6;if(ST.hold||SAF.ps)return 11;if(RUN.on)return RUN.paused?10:7;if(busyQ()||jog)return 8;return 5}
function splitTop(s){const o=[];let d=0,q=null,c='';for(const ch of s){if(q){c+=ch;if(ch===q)q=null;continue}if(ch==='"'||ch==="'"){q=ch;c+=ch;continue}if('({['.includes(ch))d++;if(')}]'.includes(ch))d--;if(ch===','&&d===0){o.push(c);c='';continue}c+=ch}if(c.trim())o.push(c);return o.map(x=>x.trim())}
async function dashRun(line){const m=line.trim().match(/^([A-Za-z]\w*)\s*\(([\s\S]*)\)\s*;?$/);if(!m)return`-10000,{},${line};`;const name=m[1],echo=`${name}(${m[2]});`;
 const A=api(0),fmt=v=>v==null?'':Array.isArray(v)?v.map(x=>+(+x).toFixed(4)).join(','):typeof v==='object'?LUA.tostr(v):String(v),pose=()=>curPose().map(v=>+v.toFixed(4)),ang=()=>ST.q.map(v=>+(v*r2d).toFixed(4));
 const D={EnableRobot:()=>{if(ST.estop||SAF.ues)throw new Error('parada de emergencia');if(ST.alarms.length)throw new Error('alarmas sin borrar');ST.en=true;log('Dashboard: robot habilitado','ok');renderTop()},
  DisableRobot:()=>{stopAll();ST.en=false;log('Dashboard: robot deshabilitado');renderTop()},ClearError:()=>{ST.alarms=[];renderTop()},ResetRobot:()=>{stopAll()},Stop:()=>{stopAll()},PowerOn:()=>{},
  RunScript:n=>{const i=ST.projects.findIndex(p=>p.name===String(n));if(i<0)throw new Error('no existe el proyecto');if(RUN.on)throw new Error('ya hay un programa en marcha');pjStore();pjLoad(i);if(ST.prog==='blocks')BL.reload();runProg()},
  Pause:()=>{if(RUN.on){RUN.paused=true;renderRun()}},Continue:()=>{if(RUN.on&&RUN.paused)runProg()},EmergencyStop:v=>{const on=v==null||+v===1;if(on!==ST.estop)$('#crEs').click()},
  RobotMode:()=>robotMode(),GetPose:()=>pose(),GetAngle:()=>ang(),GetErrorID:()=>`[[${ST.alarms.map(acode).filter(x=>x!=null).join(',')}],[],[],[],[],[],[]]`,
  StartDrag:()=>setDrag(true),StopDrag:()=>setDrag(false),SpeedFactor:r=>A.SpeedFactor(r),User:i=>A.User(i),Tool:i=>A.Tool(i),SetPayload:(m,x,y,z)=>A.SetPayload(m,x,y,z),
  AccJ:r=>A.AccJ(r),AccL:r=>A.AccL(r),VelJ:r=>A.VelJ(r),VelL:r=>A.VelL(r),SpeedJ:r=>A.VelJ(r),SpeedL:r=>A.VelL(r),CP:r=>A.CP(r),SetCollisionLevel:l=>A.SetCollisionLevel(l),
  DO:(i,v)=>{A.DOInstant(i,v)},DOInstant:(i,v)=>A.DOInstant(i,v),DOExecute:(i,v)=>A.DOInstant(i,v),GetDO:i=>A.GetDO(i),ToolDO:(i,v)=>A.ToolDOInstant(i,v),ToolDOInstant:(i,v)=>A.ToolDOInstant(i,v),ToolDOExecute:(i,v)=>A.ToolDOInstant(i,v),GetToolDO:i=>A.GetToolDO(i),
  AO:(i,v)=>A.AOInstant(i,v),AOInstant:(i,v)=>A.AOInstant(i,v),AOExecute:(i,v)=>A.AOInstant(i,v),GetAO:i=>A.GetAO(i),DI:i=>A.DI(i),ToolDI:i=>A.ToolDI(i),AI:i=>A.AI(i),ToolAI:i=>A.ToolAI(i),
  PositiveKin:(J,o)=>arr6(A.PositiveKin(J,o).pose),InverseKin:(P,o)=>arr6(A.InverseKin(P,o).joint),Sync:async()=>{await sync()},
  GetInputBool:a=>A.GetInputBool(a),GetInputInt:a=>A.GetInputInt(a),GetInputFloat:a=>A.GetInputFloat(a),GetOutputBool:a=>A.GetOutputBool(a),GetOutputInt:a=>A.GetOutputInt(a),GetOutputFloat:a=>A.GetOutputFloat(a)};
 const MOV=['MovJ','MovL','JointMovJ','Arc','Circle','RelMovJUser','RelMovLUser','RelMovJTool','RelMovLTool','RelJointMovJ'];
 for(const k of MOV)D[k]=(...a)=>{if(RUN.on)throw new Error('hay un programa en marcha');return A[k](...a).then(()=>undefined)};
 if(!D[name])return`-10000,{},${echo}`;
 try{let src=m[2].trim();if(src){const parts=splitTop(src),pos=[],opt=[];let pt=null;for(const a of parts){const kv=a.match(/^([A-Za-z_]\w*)\s*=\s*([\s\S]+)$/);if(kv){if(kv[1]==='pose'||kv[1]==='joint')pt=`{${kv[1]}=${kv[2]}}`;else opt.push(`${kv[1]}=${kv[2]}`)}else pos.push(a)}
   if(MOV.includes(name)&&!pt&&pos.length>=6&&!/^Rel|Circle|Arc/.test(name)){pt=`{${name==='JointMovJ'?'joint':'pose'}={${pos.splice(0,6).join(',')}}}`}src=[...(pt?[pt]:[]),...pos,...(opt.length?[`{${opt.join(',')}}`]:[])].join(',')}
  const f=LUA.compile(`return __D(${src})`),env=new Proxy({},{get:(t,k)=>k==='__D'?D[name]:(k in D?D[k]:undefined),has:()=>true});
  const r=await f(env,{...LUA.rt,__L:async()=>{}});const v=LUA.isMR(r)?r.v[0]:r;return`0,{${fmt(v)}},${echo}`}
 catch(e){log('Dashboard: '+name+': '+e.message,'warn');return`-1,{},${echo}`}}
/* ---- bandejas (Tray): puntos de una matriz de 1, 2 o 3 dimensiones ---- */
const TRAYS=new Map();
function trayMake(name,dims,pts,fn='CreateTray'){name=String(name);const d=dims.map(v=>Math.round(+v));const need=d.length===1?2:d.length===2?4:d.length===3?8:0;
 if(!need)throw new Error(`${fn}: las dimensiones deben ser {n}, {filas, columnas} o {filas, columnas, capas}`);if(d.some(v=>!(v>=2&&v<=50)))throw new Error(`${fn}: cada dimensión debe estar entre 2 y 50`);
 if(pts.length!==need)throw new Error(`${fn}: hacen falta ${need} puntos para ${d.length} dimensión(es)`);if(/^\s*$|^\d+$/.test(name))throw new Error(`${fn}: nombre de bandeja no válido`);if(!TRAYS.has(name)&&TRAYS.size>=20)throw new Error(`${fn}: como máximo 20 bandejas`);
 TRAYS.set(name,{d,P:pts.map(p=>p.pose.slice()),tool:pts[0].tool??ST.tool,user:pts[0].user??ST.user})}
function trayN(t){return t.d.reduce((a,b)=>a*b,1)}
function trayPt(t,k){const n=trayN(t);k=Math.round(+k);if(!(k>=1&&k<=n))throw new Error(`GetTrayPoint: índice fuera de rango (1–${n})`);const d=t.d,P=t.P,i=k-1,lp=(a,b,u)=>a.map((v,j)=>v+(b[j]-v)*u);let p;
 if(d.length===1)p=lp(P[0],P[1],i/(d[0]-1));else{const r=d[0],c=d[1],u=(i%r)/(r-1),v=(Math.floor(i/r)%c)/(c-1),bil=(a,b,cc,dd)=>lp(lp(a,b,u),lp(dd,cc,u),v);p=bil(P[0],P[1],P[2],P[3]);if(d.length===3){const w=Math.floor(i/(r*c))/(d[2]-1);p=lp(p,bil(P[4],P[5],P[6],P[7]),w)}}
 return[...p.slice(0,3),...P[0].slice(3)]}
/* ---- bus de campo (registros que intercambia un PLC por PROFINET o EtherNet/IP) ---- */
/* ---- complemento de pinza eléctrica (Dobot+) ---- */
const GRW=0.07;
function gripMove(pos){pos=Math.max(0,Math.min(1000,Math.round(+pos)));ST.gpos=pos;const w=GRW*pos/1000,pc=ST.held?{e:ST.held.w||CUBE}:pieceAt(fk(ST.q)[6]);if(pc&&w<pc.e+0.002){if(!ST.held)ST.gw=Math.max(ST.gw,pc.e+0.001);gripSet(true)}else{gripSet(false);ST.gw=Math.max(0.012,w)}ST.TDO[0]=!!ST.grip;save()}
/* ---- estado de la máquina: tensión, corriente y temperatura (estimadas) ---- */
const KT=[10,10,10,6,6,6],TH={T:[25,25,25,25,25,25],I:[0,0,0,0,0,0],V:48,t:0};
function thermTick(dt){let tau=[0,0,0,0,0,0];if(ST.en){try{tau=dyn(ST.q,ST.qd||[0,0,0,0,0,0],(ST.qdd||[0,0,0,0,0,0]).map(v=>Math.max(-50,Math.min(50,v))))}catch{}}
 TH.I=tau.map((t,i)=>ST.en?Math.abs(t)/KT[i]+0.25:0);TH.V=48-0.04*TH.I.reduce((a,b)=>a+b,0);TH.T=TH.T.map((T,i)=>T+dt*(TH.I[i]**2*0.35-(T-25)*0.02)/8)}
/* ---- retroceso después de una colisión ---- */
const QH=[];let BACK=null;
function histTick(){const p=K.pos(fk(ST.q)[6]);const l=QH[QH.length-1];if(!l||Math.hypot(p[0]-l.p[0],p[1]-l.p[1],p[2]-l.p[2])>0.0005){QH.push({q:ST.q.slice(),p});if(QH.length>400)QH.shift()}}
function backStart(){const d=Math.max(0,Math.min(50,+ST.backD||0))/1000;if(d<=0)return;const p=K.pos(fk(ST.q)[6]);let tgt=null;for(let i=QH.length-1;i>=0;i--){const h=QH[i];if(Math.hypot(h.p[0]-p[0],h.p[1]-p[1],h.p[2]-p[2])>=d){tgt=h.q;break}}
 if(!tgt&&QH.length)tgt=QH[0].q;if(!tgt)return;BACK={q0:ST.q.slice(),q1:tgt.slice(),t:0,T:Math.max(0.3,d/0.05)};log(`Retroceso de ${(d*1000).toFixed(0)} mm por la trayectoria anterior`,'warn')}
function backTick(dt){if(!BACK)return;BACK.t=Math.min(BACK.T,BACK.t+dt);const u=BACK.t/BACK.T,s=u*u*(3-2*u);ST.q=BACK.q0.map((v,i)=>v+(BACK.q1[i]-v)*s);if(BACK.t>=BACK.T){BACK=null;QH.length=0}}
/* ---- identificación automática de la carga ---- */
let AUTOID=null;
function realLoad(){let m=0.35,cz=50;if(ST.held){const hc=ST.cubes.find(x=>x.id===ST.held.id),mh=hc?pzMass(hc):0.05;m+=mh;cz=(0.35*50+mh*(GRIP*1000))/(0.35+mh)}return{m:+m.toFixed(2),c:[0,0,+cz.toFixed(1)]}}
async function autoIdent(){if(AUTOID&&AUTOID.run)return;try{canMove();if(RUN.on||busyQ())throw new Error('El robot se está moviendo')}catch(e){log(e.message,'warn');return}
 AUTOID={run:true,res:null};renderSetPg();log('Identificación automática de la carga en marcha: J5 y J6 se mueven ±30°');const q0=ST.q.slice(),o={v:100,a:100};
 try{for(const dq of[[0,0,0,0,30,0],[0,0,0,0,-30,60],[0,0,0,0,0,-60],[0,0,0,0,0,0]]){const q=q0.map((v,i)=>v+dq[i]*d2r);const it=planJ(q,o);await enqueue(it);}await sync();AUTOID.res=realLoad();log(`Carga identificada: ${AUTOID.res.m} kg, centro de masas Z ${AUTOID.res.c[2]} mm`,'ok')}
 catch(e){log('Identificación automática interrumpida'+(e&&e.message&&e!==STOP?': '+e.message:''),'warn')}AUTOID.run=false;renderSetPg()}

const busG=(k,a,fn)=>{const A=ST.bus[k];a=Math.round(+a);if(!(a>=0&&a<A.length))throw new Error(`${fn}: dirección fuera de rango (0–${A.length-1})`);return A[a]};
const busS=(k,a,v,fn)=>{busG(k,a,fn);ST.bus[k][Math.round(+a)]=v;return 0};
const renderPlusL=()=>{try{renderPlus()}catch{}};
/* ---------- interfaz (sigue la organización del software de programación de estos cobots, sin logotipos) ---------- */
const CSS=`
.cr{position:fixed;inset:0;z-index:60;display:flex;flex-direction:column;background:#f2f4f7;color:#1f2733;font:13px/1.35 "Segoe UI",Archivo,system-ui,sans-serif;color-scheme:light}
.cr[hidden]{display:none}.cr input,.cr select{box-sizing:border-box;height:26px;margin:0}.cr input[type=checkbox]{height:auto}.cr .cr-tb input{width:86px;padding:1px 4px;height:24px}.cr .cr-tb input.nm{width:96px}.cr .cr-tb select{width:auto;height:24px;padding:0 4px}.cr button{font:inherit;color:inherit;cursor:pointer}.cr input,.cr select,.cr textarea{font:inherit;color:#1f2733;background:#fff;border:1px solid #c8d0da;border-radius:3px;padding:3px 6px}
.cr-top{display:flex;align-items:center;gap:8px;height:52px;padding:0 10px;background:linear-gradient(#2d86f0,#1c72dc);color:#fff;flex:none}
.cr-top .ttl{font-weight:600;font-size:18px;white-space:nowrap;margin:0 6px}.cr-top .sp{flex:1}
.cr-ib{background:none;border:0;color:#fff;width:36px;height:36px;border-radius:4px;display:inline-flex;align-items:center;justify-content:center;position:relative}.cr-ib:hover{background:#ffffff26}
.cr-ib svg{width:22px;height:22px;fill:none;stroke:currentColor;stroke-width:1.7;stroke-linecap:round;stroke-linejoin:round}
.cr-back{background:#ffffff26;border:1px solid #ffffff55;color:#fff;border-radius:4px;padding:4px 10px}
.cr-conn{display:flex;align-items:center;gap:8px;padding:0 10px;border-left:1px solid #ffffff40;border-right:1px solid #ffffff40;height:40px;white-space:nowrap}
.cr-conn .rb{font:700 10px/1 system-ui;text-align:center;width:28px}.cr-conn .rb b{display:block;font-size:17px}
.cr-conn .tx{display:flex;flex-direction:column;font-size:11px;line-height:1.25}.cr-conn .tx b{font-size:12px}.cr-conn .tx u{opacity:.9}
.cr-conn em{font-style:normal;font-size:11px;background:#fff;color:#1c72dc;border-radius:3px;padding:0 5px;align-self:flex-end;margin-bottom:2px}.cr-conn em::before{content:'';display:inline-block;width:6px;height:6px;border-radius:50%;background:#20c26a;margin-right:4px}
.cr-al b{position:absolute;top:2px;right:0;background:#ff4d4f;color:#fff;border-radius:8px;font-size:10px;padding:0 4px;line-height:14px}.cr-al b:empty{display:none}
.cr .cr-enb{width:34px;height:34px;border-radius:50%;border:0;background:#fff;color:#2d86f0;display:inline-flex;align-items:center;justify-content:center}.cr-enb svg{width:20px;height:20px;fill:none;stroke:currentColor;stroke-width:2.2;stroke-linecap:round}
.cr .cr-enb.on{color:#fff;background:#20b25a;box-shadow:0 0 0 2px #fff}.cr-enb.drag{animation:crfl 1s infinite}@keyframes crfl{50%{background:#9cc7ff}}
.cr-spd{display:flex;flex-direction:column;font-size:11px;gap:2px;width:170px}.cr-spd input{padding:0;width:100%;accent-color:#fff}
.cr .cr-es{width:40px;height:40px;flex:none;border-radius:50%;border:3px solid #fff7;background:#f5c518;color:#7a5600;font-weight:800;font-size:10px;padding:0;margin-left:6px}.cr .cr-es.on{background:#e02b2b;color:#fff;border-color:#fff}
.cr-menu{position:absolute;left:52px;top:50px;background:#fff;border:1px solid #d3dae3;border-radius:4px;box-shadow:0 8px 24px #0003;z-index:80;min-width:190px;padding:4px 0}.cr-menu[hidden]{display:none}
.cr-menu button{display:block;width:100%;text-align:left;background:none;border:0;padding:7px 16px}.cr-menu button:hover{background:#eaf3ff;color:#1c72dc}.cr-menu hr{border:0;border-top:1px solid #e6eaf0;margin:4px 0}.cr-menu .sel{color:#1c72dc;font-weight:600}
.cr-body{flex:1;display:flex;min-height:0}
.cr-main{flex:1;min-width:0;display:flex;flex-direction:column}
.cr-pg{flex:1;min-height:0;display:flex}.cr-pg[hidden]{display:none}
.cr-home{flex:1;display:flex;min-height:0}
.cr-recent{width:300px;flex:none;background:#fff;border-right:1px solid #e3e7ed;padding:18px;overflow:auto}
.cr-wel{background:#f5f7fa;border-radius:4px;padding:14px;margin-bottom:18px}.cr-wel h2{margin:0 0 8px;font-size:17px}.cr-wel h2 span{color:#1c72dc}.cr-wel p{margin:2px 0;color:#5d6b7c;font-size:12px}
.cr-recent h3{font-size:16px;font-weight:500;margin:6px 0 10px}
.cr-rp{display:grid;grid-template-columns:22px 1fr;gap:2px 8px;align-items:center;padding:10px 6px;border-radius:4px;cursor:pointer;width:100%;background:none;border:0;text-align:left}.cr-rp:hover{background:#eef5ff}
.cr-rp svg{width:20px;height:20px;fill:none;stroke:#5d6b7c;stroke-width:1.5}.cr-rp b{font-weight:500;font-size:14px}.cr-rp time{grid-column:2;color:#8794a3;font-size:11px}.cr-rp small{grid-column:2;color:#8794a3}
.cr-cards{flex:1;display:grid;grid-template-columns:repeat(2,minmax(180px,240px));grid-auto-rows:220px;gap:40px;align-content:center;justify-content:center;padding:30px}
.cr .cr-card{background:#fff;border:0;border-radius:8px;box-shadow:0 2px 10px #0000000f;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:16px;color:#5d6b7c;font-size:15px}.cr .cr-card:hover{box-shadow:0 4px 18px #1c72dc33;color:#1c72dc}
.cr-card svg{width:86px;height:86px}.cr-card:disabled{opacity:.5;cursor:default}
.cr-ph{display:flex;align-items:center;gap:6px;padding:6px 10px;background:#fff;border-bottom:1px solid #e3e7ed;flex:none;flex-wrap:wrap}
.cr-ph .pn{font-weight:600;font-size:14px;margin-right:4px}.cr-ph .pt{color:#8794a3;font-size:12px;margin-right:6px}.cr-ph .sp{flex:1}
.cr-b{border:1px solid #c8d0da;background:#fff;border-radius:3px;padding:4px 11px;display:inline-flex;align-items:center;gap:5px;white-space:nowrap}
.cr-b:hover{border-color:#2d86f0;color:#1c72dc}.cr-b.pri{background:#2d86f0;border-color:#2d86f0;color:#fff}.cr-b.pri:hover{background:#1c72dc;color:#fff}.cr-b:disabled{opacity:.45;cursor:default}.cr-b.on{background:#eaf3ff;border-color:#2d86f0;color:#1c72dc}
.cr-b svg{width:15px;height:15px;fill:none;stroke:currentColor;stroke-width:1.8;stroke-linecap:round;stroke-linejoin:round}
.cr-rb{height:28px;min-width:30px;border-radius:3px;border:1px solid #c8d0da;background:#fff;display:inline-flex;align-items:center;justify-content:center;gap:4px;padding:0 8px}
.cr-rb svg{width:14px;height:14px}.cr-rb.go{color:#fff;background:#20b25a;border-color:#20b25a}.cr-rb.ps{color:#e08e0b}.cr-rb.stp{color:#e02b2b}.cr-rb.db{color:#1c72dc}.cr-rb:disabled{opacity:.4;cursor:default}
.cr-ph .crst{color:#5d6b7c;margin-left:6px}
.cr-pop2{position:absolute;background:#fff;border:1px solid #d3dae3;border-radius:4px;box-shadow:0 8px 24px #0003;z-index:75;min-width:220px;padding:4px 0}.cr-pop2[hidden]{display:none}
.cr-pop2 button{display:block;width:100%;text-align:left;background:none;border:0;padding:6px 14px}.cr-pop2 button:hover{background:#eaf3ff}.cr-pop2 hr{border:0;border-top:1px solid #e6eaf0;margin:4px 0}.cr-pop2 h5{margin:6px 14px 2px;color:#8794a3;font-size:11px;font-weight:600}
.cr-work{flex:1;min-height:0;display:flex;position:relative;background:#fff}
.cr-api{width:210px;flex:none;border-right:1px solid #e3e7ed;overflow:auto;background:#fafbfc}
.cr-api details{border-bottom:1px solid #edf0f4}.cr-api summary{padding:7px 10px;font-weight:600;cursor:pointer;color:#344154}.cr-api summary:hover{color:#1c72dc}
.cr-api button{display:block;width:100%;text-align:left;background:none;border:0;padding:3px 10px 3px 22px;font:12px ui-monospace,Menlo,Consolas,monospace;color:#1c5fb8;overflow:hidden;text-overflow:ellipsis;white-space:nowrap}.cr-api button:hover{background:#eaf3ff}
.cr-ed{flex:1;min-width:0;display:flex;flex-direction:column}
.cr-tabs{display:flex;gap:0;padding:0 6px;border-bottom:1px solid #e3e7ed;background:#f5f7fa;flex:none;overflow:auto}
.cr-tabs button{border:0;border-right:1px solid #e3e7ed;background:none;padding:6px 12px;color:#5d6b7c;white-space:nowrap}.cr-tabs button[aria-pressed=true]{background:#fff;color:#1c72dc;box-shadow:inset 0 2px #2d86f0}.cr-tabs button i{font-style:normal;margin-left:8px;color:#a0aab6}.cr-tabs button i:hover{color:#e02b2b}
.cr-code{flex:1;min-height:0;display:flex;position:relative;overflow:hidden;font:13px/19px ui-monospace,Menlo,Consolas,monospace}
.cr-gut{width:44px;flex:none;background:#f5f7fa;color:#a0aab6;text-align:right;padding:6px 6px 0 0;overflow:hidden;white-space:pre;user-select:none}
.cr-gut .on{color:#fff;background:#2d86f0;border-radius:3px;padding:0 2px}.cr-gut .bad{color:#fff;background:#e02b2b;border-radius:3px;padding:0 2px}
.cr-code textarea{flex:1;border:0;outline:0;resize:none;padding:6px 8px 0;font:inherit;color:#1f2733;background:transparent;white-space:pre;overflow:auto;tab-size:2;position:relative;z-index:1;border-radius:0}
.cr-hl{position:absolute;left:44px;right:0;height:19px;background:#fff4c2;pointer-events:none;display:none}
.cr-logp{height:150px;flex:none;display:flex;flex-direction:column;border-top:1px solid #e3e7ed;background:#fff}
.cr-logh{display:flex;align-items:center;gap:6px;padding:3px 8px;background:#f5f7fa;border-bottom:1px solid #e3e7ed}.cr-logh b{font-weight:600;color:#344154;margin-right:auto}.cr-logh input{width:160px;padding:1px 6px}.cr-logh .cr-b{padding:1px 8px}
.cr-con{flex:1;overflow:auto;font:12px/1.45 ui-monospace,Menlo,Consolas,monospace;padding:4px 8px}
.cr-con div.err{color:#d0272c}.cr-con div.warn{color:#a15c00}.cr-con div.ok{color:#178046}.cr-con div.print{color:#1c5fb8}.cr-con time{color:#a0aab6;margin-right:6px}
.cr-blk{flex:1;min-width:0;position:relative}.cr-blk .msg{position:absolute;inset:0;display:flex;align-items:center;justify-content:center;color:#5d6b7c;padding:20px;text-align:center}
.cr-blk .blocklyToolboxDiv{background:#fff;border-right:1px solid #e3e7ed;padding:4px 0}
.cr-blk .blocklyToolboxCategory{margin:0}.cr-blk .blocklyTreeRow{height:auto!important;padding:6px 2px!important;margin:0!important;display:flex;flex-direction:column;align-items:center;border-left:0!important;width:64px}
.cr-blk .blocklyTreeRow .crdot{width:20px;height:20px;border-radius:50%;margin-bottom:3px;border:2px solid #fff;box-shadow:0 0 0 1px #0002}.cr-blk .blocklyTreeLabel{font-size:11px;color:#5d6b7c;white-space:normal;text-align:center;line-height:1.1}
.cr-blk .blocklyTreeSelected{background:#eaf3ff!important}.cr-blk .blocklyTreeSelected .blocklyTreeLabel{color:#1c72dc}.cr-blk .blocklyTreeIcon{display:none}
.cr-blk .blocklyFlyoutBackground{fill:#f7f9fb;fill-opacity:1}
.cr-ptsP{position:absolute;inset:0;background:#fff;z-index:5;display:flex;flex-direction:column}.cr-ptsP[hidden]{display:none}
.cr-ptb{display:flex;align-items:center;gap:4px;padding:6px 8px;border-bottom:1px solid #e3e7ed;flex-wrap:wrap}.cr-ptb .sp{flex:1}
.cr-scroll{flex:1;overflow:auto}
.cr-tb{border-collapse:collapse;width:100%;font-size:12px}.cr-tb th{background:#f5f7fa;text-align:left;padding:6px;border-bottom:1px solid #e3e7ed;white-space:nowrap;font-weight:600;color:#344154}
.cr-tb td{padding:3px 6px;border-bottom:1px solid #eef1f5;white-space:nowrap}.cr-tb input{width:74px;padding:2px 4px}.cr-tb input.nm{width:90px}.cr-tb tr.sel td{background:#eaf3ff}.cr-tb tbody tr{cursor:default}
.cr-tb td.n{font-family:ui-monospace,Menlo,Consolas,monospace;color:#4a5869}
.cr-side{display:flex;flex:none;border-left:1px solid #dfe4ea;background:#fff}
.cr-sp{width:400px;display:flex;flex-direction:column;min-height:0;background:#f7f9fb;border-right:1px solid #e3e7ed}.cr-sp[hidden]{display:none}
.cr-sph{display:flex;align-items:center;gap:4px;padding:6px 8px;flex:none}.cr-sph .pill{background:#2d86f0;color:#fff;border:0;border-radius:0 14px 14px 0;padding:3px 14px 3px 8px;margin-left:-8px;font-weight:600}.cr-sph .sp{flex:1}
.cr-sph .cr-ib{color:#2d86f0;width:30px;height:30px;background:#eaf3ff}.cr-sph .cr-ib:hover{background:#d5e7ff}.cr-sph .cr-ib.on{background:#2d86f0;color:#fff}.cr-sph .cr-ib svg{width:18px;height:18px}
.cr-spb{flex:1;overflow:auto;padding:0 10px 10px}
.cr-rail{width:64px;display:flex;flex-direction:column;background:#fff}
.cr-rail button{background:none;border:0;padding:9px 0;display:flex;flex-direction:column;align-items:center;gap:3px;font-size:11px;color:#5d6b7c;line-height:1.1}
.cr-rail button svg{width:24px;height:24px;fill:none;stroke:#2d86f0;stroke-width:1.5;stroke-linecap:round;stroke-linejoin:round}.cr-rail button[aria-selected=true]{background:#eaf3ff;color:#1c72dc}
.cr-fr{display:flex;gap:10px;align-items:center;margin:2px 0 6px;font-weight:600;font-size:12px}.cr-fr label{display:flex;align-items:center;gap:6px;flex:1}.cr-fr select{flex:1;min-width:0;font-weight:400}
.cr-pzr{display:flex;flex-wrap:wrap;align-items:center;gap:6px 10px;margin:6px 0}.cr-pzr label{display:flex;align-items:center;gap:4px}.cr-pzr input,.cr-pzr select{padding:2px 4px;height:26px;box-sizing:border-box}.cr-pzl .cr-ib{width:22px;height:22px;min-width:0;padding:0;font-size:15px;line-height:1}
.cr-pzc button{width:22px;height:22px;border-radius:50%;border:1px solid #9aa3ab;padding:0;cursor:pointer}.cr-pzc button[aria-pressed="true"]{outline:2px solid #1d6fe0;outline-offset:2px}
.cr-pzl>div{display:grid;grid-template-columns:14px 22px 1fr auto 24px;gap:6px;align-items:center;padding:1px 2px;border-bottom:1px solid #eef1f5;font-size:12px}.cr-pzl>div.held{background:#eaf3ff}.cr-pzl i{width:12px;height:12px;border-radius:3px;border:1px solid #0003}
.cr-v3{position:relative;height:240px;border:1px dashed #a9cdf7;background:#fff}.cr-v3 canvas{width:100%;height:100%;display:block;touch-action:none}
.cr-v3 .vb{position:absolute;left:4px;top:4px;display:flex;gap:3px}.cr-v3 .vb button{background:#fffd;border:1px solid #c8d0da;border-radius:3px;padding:1px 6px;font-size:11px}
.cr-sg{display:grid;grid-template-columns:64px 1fr;align-items:center;gap:6px;margin:8px 0;font-weight:600;font-size:12px}
.cr-seg{display:flex;background:#d5e7ff;border-radius:3px;overflow:hidden}.cr-seg button{flex:1;border:0;background:none;padding:4px 2px;color:#1c72dc}.cr-seg button[aria-pressed=true]{background:#2d86f0;color:#fff}.cr-seg button:disabled{opacity:.45}
.cr-seg.st{background:none;border:1px solid #e3e7ed}.cr-seg.st button{color:#5d6b7c}.cr-seg.st button[aria-pressed=true]{background:#eaf3ff;color:#1c72dc}
.cr-jg{display:grid;grid-template-columns:1fr 1fr;gap:6px 10px;margin-top:6px;border-top:1px solid #e3e7ed;padding-top:8px}
.cr-jr{display:grid;grid-template-columns:44px 1fr 44px;align-items:center;gap:4px}
.cr-jr output{text-align:right;font:12px ui-monospace,Menlo,Consolas,monospace;color:#5d6b7c;padding:0 4px}
.cr-jr button{height:32px;border-radius:16px;border:0;background:#eef1f5;color:#1f2733;font-weight:700;font-size:12px;touch-action:none;user-select:none}.cr-jr button:hover{background:#dde6f2}.cr-jr button:active,.cr-jr button.on{background:#2d86f0;color:#fff}
.cr-sh{font-weight:600;margin:10px 0 6px;color:#344154}
.cr-io2{display:grid;grid-template-columns:1fr 1fr;gap:4px 16px}.cr-io2 div{display:flex;align-items:center;justify-content:space-between;font-size:12px}
.cr-dot{width:30px;height:16px;border-radius:8px;background:#e3e7ed;border:0;position:relative}.cr-dot::after{content:'';position:absolute;left:10px;top:3px;width:10px;height:10px;border-radius:50%;background:#b5bec9}.cr-dot.on::after{background:#20c26a}.cr-dot.w{box-shadow:0 0 0 2px #f5c518}
.cr-oo{display:flex;border:1px solid #c8d0da;border-radius:3px;overflow:hidden}.cr-oo button{border:0;background:#fff;padding:1px 7px;font-size:11px}.cr-oo button.a{background:#2d86f0;color:#fff}
.cr-subt{display:flex;background:#d5e7ff;border-radius:4px;padding:3px;margin:4px 0 8px}.cr-subt button{flex:1;border:0;background:none;border-radius:3px;padding:4px;color:#1c72dc}.cr-subt button[aria-pressed=true]{background:#fff;font-weight:600}.cr-subt button:disabled{opacity:.45}
.cr-mbt input{width:64px;padding:1px 4px;border-color:#e3e7ed}.cr-mbt td{padding:2px 4px}.cr-mbt th{text-align:center}
.cr-term{height:150px;overflow:auto;border:1px solid #e3e7ed;border-radius:3px;padding:6px;font:12px/1.45 ui-monospace,Menlo,Consolas,monospace;background:#fbfcfe}.cr-term .out{color:#1c5fb8}
.cr-mut{color:#6b7787}.cr-row{display:flex;gap:6px;flex-wrap:wrap;margin:8px 0;align-items:center}
.cr-dlg{position:fixed;inset:0;background:#0005;z-index:90;display:flex;align-items:center;justify-content:center}.cr-dlg[hidden]{display:none}
.cr-dw{background:#fff;border-radius:6px;box-shadow:0 12px 40px #0004;width:min(980px,94vw);height:min(660px,90vh);display:flex;flex-direction:column;position:relative}
.cr-dw .x{position:absolute;right:10px;top:8px;background:none;border:0;font-size:20px;color:#8794a3}
.cr-set{flex:1;display:flex;min-height:0}.cr-sm{width:210px;flex:none;border-right:1px solid #e3e7ed;overflow:auto;padding:8px 0}
.cr-sm h2{display:flex;align-items:center;gap:8px;margin:6px 16px 14px;font-size:20px;font-weight:500}.cr-sm h2 svg{width:24px;height:24px;stroke:#2d86f0;fill:none;stroke-width:1.8}
.cr-sm .g{padding:8px 16px;font-size:15px;color:#344154}.cr-sm .g.crg{color:#1c72dc}
.cr-sm button{display:block;width:100%;text-align:left;background:none;border:0;padding:9px 16px 9px 30px;color:#344154}.cr-sm button[aria-selected=true]{background:#eaf3ff;color:#1c72dc}.cr-sm button:disabled{color:#a0aab6;cursor:default}
.cr-sc{flex:1;overflow:auto;padding:16px 22px}.cr-sc h3{font-size:16px;margin:14px 0 8px}.cr-sc h3:first-child{margin-top:4px}
.cr-stabs{display:flex;gap:18px;border-bottom:1px solid #e3e7ed;margin:0 0 14px}.cr-stabs button{background:none;border:0;padding:8px 2px;color:#344154}.cr-stabs button[aria-pressed=true]{color:#1c72dc;box-shadow:inset 0 -2px #2d86f0}
.cr-kv{display:grid;grid-template-columns:220px 1fr;gap:6px 12px;margin:4px 0 10px 10px}
.cr-jv{display:grid;grid-template-columns:repeat(3,auto 90px);gap:8px 10px;background:#f5f7fa;border-radius:4px;padding:12px 16px;width:max-content;align-items:center}
.cr-lv{display:flex;background:#f5f7fa;border-radius:3px}.cr-lv button{border:0;background:none;padding:5px 16px;color:#344154}.cr-lv button[aria-pressed=true]{background:#2d86f0;color:#fff;border-radius:3px}
.cr-sw{width:40px;height:22px;border-radius:11px;background:#c8d0da;border:0;position:relative}.cr-sw::after{content:'';position:absolute;top:3px;left:3px;width:16px;height:16px;border-radius:50%;background:#fff;transition:left .15s}.cr-sw.on{background:#2d86f0}.cr-sw.on::after{left:21px}
.cr-bar{height:8px;background:#e6ebf1;border-radius:4px;overflow:hidden;min-width:80px}.cr-bar i{display:block;height:100%;background:#20b25a}.cr-bar i.hi{background:#e08e0b}.cr-bar i.x{background:#e02b2b}
@media (max-width:1250px){.cr-sp{width:340px}.cr-api{width:170px}.cr-recent{width:240px}}`;
const svg=(d,c='')=>`<svg viewBox="0 0 24 24" ${c}>${d}</svg>`;
const IC={pz:'<rect x="3" y="12" width="8" height="8" rx="1"/><ellipse cx="17" cy="8" rx="4" ry="2"/><path d="M13 8v9a4 2 0 0 0 8 0V8"/><rect x="5" y="4" width="6" height="6" rx="1"/>',menu:'<path d="M4 7h16M4 12h16M4 17h16"/>',home:'<path d="M4 11l8-7 8 7M6 10v10h12V10"/>',log:'<rect x="5" y="3" width="14" height="18" rx="2"/><path d="M8 8h8M8 12h8M8 16h5"/>',
 pwr:'<path d="M12 4v8M7.5 7a7 7 0 1 0 9 0"/>',ctl:'<circle cx="12" cy="12" r="9"/><path d="M12 6l2 2h-4zM12 18l2-2h-4zM6 12l2-2v4zM18 12l-2-2v4z"/>',io:'<rect x="4" y="6" width="16" height="12" rx="3"/><path d="M8 10h3v4H8zM13 10h3v4h-3z"/>',
 mb:'<circle cx="12" cy="12" r="8"/><path d="M12 4v16M4 12h16M6.5 6.5l11 11M17.5 6.5l-11 11"/>',gv:'<rect x="4" y="5" width="16" height="14" rx="1"/><path d="M4 9h16M9 12l2 3M11 12l-2 3M13 12q2 1.5 0 3"/>',
 hand:'<path d="M8 12V6a1.5 1.5 0 0 1 3 0v5M11 11V4.5a1.5 1.5 0 0 1 3 0V11M14 11V6a1.5 1.5 0 0 1 3 0v7c0 4-2.5 7-6 7-2.5 0-4-1.5-5.5-4L4 13a1.5 1.5 0 0 1 2.5-1.5L8 13"/>',
 ini:'<path d="M12 21s-6-5.5-6-10a6 6 0 0 1 12 0c0 4.5-6 10-6 10z"/><circle cx="12" cy="11" r="2"/>',gear:'<circle cx="12" cy="12" r="3"/><path d="M12 2v3M12 19v3M2 12h3M19 12h3M5 5l2 2M17 17l2 2M5 19l2-2M17 7l2-2"/>',hide:'<rect x="4" y="4" width="16" height="16" rx="2"/><path d="M14 4v16M8 9l3 3-3 3"/>',
 file:'<path d="M6 3h8l4 4v14H6z"/><path d="M14 3v4h4M9 12h6M9 16h6"/>',pts:'<circle cx="7" cy="7" r="2.5"/><circle cx="17" cy="12" r="2.5"/><circle cx="8" cy="18" r="2.5"/><path d="M9 8l6 3M15 13l-5 4"/>',
 add:'<path d="M12 5v14M5 12h14"/>',del:'<path d="M5 7h14M9 7V4h6v3M7 7l1 13h8l1-13"/>',cover:'<path d="M4 20h16M7 16l9-9 2 2-9 9H7z"/>',run2:'<circle cx="12" cy="12" r="8"/><path d="M10 8.5l5 3.5-5 3.5z"/>',undo:'<path d="M9 14L4 9l5-5M4 9h10a6 6 0 0 1 0 12h-3"/>',redo:'<path d="M15 14l5-5-5-5M20 9H10a6 6 0 0 0 0 12h3"/>',
 blkC:'<rect x="14" y="10" width="52" height="64" rx="6" fill="#4b9cf5"/><path d="M24 24h32M24 34h32M24 44h20" stroke="#fff" stroke-width="4"/><rect x="30" y="50" width="26" height="14" rx="3" fill="#a9d1ff"/><path d="M4 44h14M11 37v14" stroke="#4b9cf5" stroke-width="5"/>',
 scrC:'<path d="M18 8h34l14 14v50H18z" fill="#4b9cf5"/><path d="M32 40l-7 7 7 7M48 40l7 7-7 7M43 36l-6 22" stroke="#fff" stroke-width="4" fill="none"/><path d="M64 10l10 10-26 26-12 3 3-12z" fill="#2d6fd0"/>',
 setC:'<circle cx="40" cy="40" r="26" fill="#2d86f0"/><circle cx="40" cy="40" r="11" fill="#fff"/><path d="M40 6v12M40 62v12M6 40h12M62 40h12M16 16l8 8M56 56l8 8M16 64l8-8M56 24l8-8" stroke="#2d86f0" stroke-width="9" stroke-linecap="round"/>',
 plus:'<circle cx="12" cy="12" r="8"/><circle cx="12" cy="12" r="3.5"/><path d="M12 4v4.5M12 15.5V20M4 12h4.5M15.5 12H20"/>',prcC:'<rect x="8" y="58" width="64" height="5" fill="#4b9cf5"/><rect x="14" y="44" width="14" height="14" rx="2" fill="#7ab6f8"/><path d="M21 44V26l24-10 14 8" stroke="#4b9cf5" stroke-width="7" fill="none" stroke-linecap="round"/><rect x="56" y="22" width="8" height="14" rx="2" fill="#2d6fd0"/>'};
const API=[['Movimiento',['Go(P1)','Go(P1, "CP=50 Speed=50 Accel=50")','Move(P1)','Move(P1, "CP=50 SpeedS=50 AccelS=50")','Move(P1, "STOP=3")','MoveJ({joint = {0, 0, 90, 0, -90, 0}})','Arc3(P1, P2)','Circle3(P1, P2, 1)','Go(P1, "User=1 Tool=1 SYNC=1")','GoIO(P1, {{0, 50, 2, 1}})','MoveIO(P1, {{1, 10, 2, 1}})','Sync()']],
 ['Movimiento relativo',['RP(P1, {0, 0, 50})','RJ(P1, {10, 0, 0, 0, 0, 0})','GoR({0, 0, 50})','MoveR({0, 0, 50})','MoveJR({10, 0, 0, 0, 0, 0})','GoUserR({0, 0, 50, 0, 0, 0}, 0)','MoveUserR({0, 0, 50, 0, 0, 0}, 0)','GoToolR({0, 0, 50, 0, 0, 0}, 1)','MoveToolR({0, 0, 50, 0, 0, 0}, 1)']],
 ['Parámetros de movimiento',['SpeedFactor(50)','Speed(50)','Accel(50)','SpeedS(50)','AccelS(50)','SpeedR(50)','AccelR(50)','CP(50)','TCPSpeed(100)','TCPSpeedEnd()','GetPose()','GetPose("User=0 Tool=1")','GetAngle()','CheckGo(P1)','CheckMove(P1)','InverseSolution({-400, 0, 250, 180, 0, 90}, 0, 1)','SetCollisionLevel(3)','SetBackDistance(20)','LoadSet(0.5, 0.01)','SetUser(1, {0, 0, 0, 0, 0, 0})','SetTool(1, {0, 0, 145, 0, 0, 0})','CalcUser(1, 1, {10, 0, 0, 0, 0, 0})']],
 ['E/S',['DO(1, ON)','DOExecute(1, OFF)','DOGroup({1, ON}, {2, OFF})','DI(1)','DIGroup(1, 2)','WaitDI(1, ON, 50)','AI(1)','AO(1, 5)','AOExecute(1, 5)']],
 ['Herramienta',['ToolDO(1, ON)','ToolDOExecute(1, OFF)','ToolDI(1)','ToolAnalogMode(11)','ToolAI(1)','SetToolPower(0)']],
 ['Control de programa',['Sleep(500)','Wait(500)','Pause()','print("hola")','ResetElapsedTime()','ElapsedTime()','Systime()']],
 ['TCP/UDP',['local err, s = TCPCreate(false, "192.168.1.30", 6001)','TCPStart(s, 0)','TCPWrite(s, "hola")','local err, msg = TCPRead(s, 0, "string")','TCPDestroy(s)','local err, u = UDPCreate(false, "192.168.1.30", 6001)','UDPWrite(u, "hola")','local err, r = UDPRead(u, 0, "string")']],
 ['Modbus',['local err, id = ModbusCreate("192.168.1.20", 502, 1)','local err, id = ModbusCreate()','GetHoldRegs(id, 0, 1)','SetHoldRegs(id, 0, 1, {123})','GetCoils(id, 0, 4)','SetCoils(id, 0, 1, {1})','GetInBits(id, 0, 4)','GetInRegs(id, 0, 1)','ModbusClose(id)']],
 ['Bandeja (solo simulador)',['CreateTray("t1", {3, 2}, {P1, P2, P3, P4})','GetTrayPoint("t1", 1)','GetTrayTotal("t1")']],
 ['Bus de campo (solo simulador)',['GetInputBool(0)','GetInputInt(0)','GetInputFloat(0)','SetOutputBool(0, 1)','SetOutputInt(0, 100)','SetOutputFloat(0, 1.5)','GetOutputBool(0)']],
 ['Pinza Dobot+ (solo simulador)',['GripperInit()','GripperMove(500, 50, 50)','GripperOpen()','GripperClose()','GripperState()']],
 ['Variables globales',['SetGlobalVariable("nombre", 1)']],
 ['Cadenas y tablas',['string.format("%.2f", 3.14159)','string.find(s, "abc")','string.sub(s, 1, 3)','string.gsub(s, "a", "b")','for w in string.gmatch(s, "%a+") do\n  \nend','table.insert(t, 1)','table.remove(t)','table.sort(t)','table.concat(t, ",")','local ok, err = pcall(f)']],
 ['Sintaxis básica',['if DI(1) == ON then\n  \nend','while true do\n  \nend','for i = 1, 10 do\n  \nend','repeat\n  \nuntil DI(1) == ON','local x = 0','function nombre()\n  \nend']]];
const root=document.createElement('div');root.className='cr';root.id='crEnv';root.hidden=true;root.setAttribute('role','dialog');root.setAttribute('aria-label','Entorno de programación del CR5');
const PB=(id,cls,ic,lab,t)=>`<button class="cr-rb ${cls}" id="${id}" title="${t}">${svg(ic,'fill="currentColor"')}${lab?`<span>${lab}</span>`:''}</button>`;
root.innerHTML=`<style>${CSS}</style>
<header class="cr-top"><button class="cr-back" id="crBack" title="Volver a la vista general de todos los equipos">← Vista general</button>
 <button class="cr-ib" id="crMenuB" title="Menú">${svg(IC.menu)}</button><button class="cr-ib" id="crHome" title="Página principal">${svg(IC.home)}</button><span class="ttl">Entorno CR</span><span class="sp"></span>
 <div class="cr-conn" title="Conexión simulada: el controlador está dentro del simulador"><span class="rb notr"><b>⚙</b>CR5</span><span class="tx"><b>Controlador virtual CR5</b><span class="notr">127.0.0.1</span><u>Conectado</u></span><em>En línea</em></div>
 <button class="cr-ib cr-al" id="crAl" title="Registro de alarmas">${svg(IC.log)}<b id="crAlN"></b></button>
 <button class="cr-enb" id="crEn" title="Habilitar el robot">${svg(IC.pwr)}</button>
 <label class="cr-spd"><span>Velocidad global (<b id="crSpdV" class="notr">30</b>%)</span><input type="range" id="crSpd" min="1" max="100" aria-label="Velocidad global"></label>
 <button class="cr-es" id="crEs" title="Parada de emergencia">STOP</button></header>
<div class="cr-menu" id="crMenu" hidden></div>
<div class="cr-body">
 <main class="cr-main">
  <section class="cr-pg cr-home" data-pg="home" hidden><div class="cr-recent"><div class="cr-wel"><h2>Bienvenido al entorno <span>CR</span></h2><p>- Programación por bloques y por script Lua</p><p>- Puntos, E/S, Modbus y variables globales</p><p>- Controlador simulado dentro del simulador de la célula</p></div>
   <h3>Proyectos recientes</h3><div id="crRecent"></div><button class="cr-b" id="crDsImp" style="margin-top:12px;width:100%">Importar proyecto de DobotStudio Pro…</button></div>
   <div class="cr-cards"><button class="cr-card" data-card="blocks"><svg viewBox="0 0 80 80">${IC.blkC}</svg>Programación por bloques</button><button class="cr-card" data-card="script"><svg viewBox="0 0 80 80">${IC.scrC}</svg>Script</button>
    <button class="cr-card" data-card="set"><svg viewBox="0 0 80 80">${IC.setC}</svg>Ajustes</button><button class="cr-card" data-card="proc"><svg viewBox="0 0 80 80">${IC.prcC}</svg>Procesos</button></div></section>
  <section class="cr-pg" data-pg="proc" hidden><div class="cr-proc"><nav class="cr-prn"><h3>Procesos</h3><button aria-selected="true">Paletizado</button><button disabled title="No se simula">Seguimiento de cinta</button><button disabled title="No se simula">Soldadura</button><button disabled title="No se simula">Pulido</button><button disabled title="No se simula">Control de fuerza</button></nav><div class="cr-prc" id="crProc"></div></div></section>
  <section class="cr-pg" data-pg="prog" hidden style="flex-direction:column">
   <div class="cr-ph"><span class="pt" id="crPT"></span><span class="pn notr" id="crPN"></span><button class="cr-b" id="crFile">${svg(IC.file)}Archivo ▾</button><button class="cr-b" id="crPtsB">${svg(IC.pts)}Puntos</button><span class="sp"></span>
    ${PB('crGo','go','<path d="M7 4l13 8-13 8z"/>','Ejecutar','Ejecutar el proyecto')}${PB('crPs','ps','<path d="M6 4h4v16H6zM14 4h4v16h-4z"/>','','Pausa')}${PB('crSp','stp','<rect x="5" y="5" width="14" height="14"/>','','Detener')}
    <button class="cr-rb db" id="crDb" title="Depurar: ejecuta línea a línea">${svg('<path d="M9 7h6M8 10h8v5a4 4 0 0 1-8 0zM12 15v5M5 12h3M16 12h3M6 8l2 2M18 8l-2 2" fill="none" stroke="currentColor" stroke-width="2"/>')}<span>Depurar</span></button>
    <button class="cr-rb" id="crStep" title="Ejecutar la siguiente línea" disabled>Paso</button><span class="crst" id="crRunSt">Detenido</span><span class="cr-remb" id="crRemB" hidden></span></div>
   <div class="cr-pop2" id="crFileM" hidden></div>
   <div class="cr-work">
    <div class="cr-blk notr" id="crBlk"><div class="msg" id="crBlkMsg">Cargando el editor de bloques…</div></div>
    <div class="cr-api" id="crApi">${API.map(([g,l],k)=>`<details${k<2?' open':''}><summary>${g}</summary>`+l.map(c=>`<button class="notr" data-ins="${esc(c)}" title="Insertar en el cursor">${esc(c.split('\n')[0])}</button>`).join('')+'</details>').join('')}</div>
    <div class="cr-ed" id="crEd"><div class="cr-tabs" id="crTabs"></div><div class="cr-code"><div class="cr-gut notr" id="crGut"></div><div class="cr-hl" id="crHl"></div><textarea id="crCode" spellcheck="false" aria-label="Programa en Lua"></textarea></div></div>
    <div class="cr-ptsP" id="crPtsP" hidden></div>
   </div>
   <div class="cr-logp"><div class="cr-logh"><b>Registro</b><input id="crLogQ" placeholder="Buscar" aria-label="Buscar en el registro"><button class="cr-b" id="crLogClr">Borrar</button></div><div class="cr-con" id="crCon" aria-label="Registro"></div></div>
  </section>
 </main>
 <aside class="cr-side"><div class="cr-sp" id="crSideP">
   <div class="cr-sph"><button class="pill notr" id="crSideT">› Control</button><span class="sp"></span><span id="crSideI"></span><button class="cr-ib" id="crSideH" title="Ocultar el panel">${svg(IC.hide)}</button></div>
   <div class="cr-spb" data-sp="ctl"><div class="cr-fr"><label>Usuario<select id="crUser"></select></label><label>Herramienta<select id="crTool"></select></label></div>
    <div class="cr-v3"><canvas id="crView" aria-label="Vista 3D del CR5"></canvas><div class="vb"><button data-cv="iso">3D</button><button data-cv="top">Planta</button><button data-cv="front">Frente</button><button data-cv="side">Lado</button></div></div>
    <div id="crJog"></div></div>
   <div class="cr-spb" data-sp="io" hidden id="crIO"></div>
   <div class="cr-spb" data-sp="mb" hidden id="crMB"></div>
   <div class="cr-spb" data-sp="gv" hidden id="crGV"></div>
   <div class="cr-spb" data-sp="plus" hidden id="crPlus"></div>
   <div class="cr-spb" data-sp="pz" hidden><div id="crPzV"></div><div id="crPz"></div></div>
  </div>
  <nav class="cr-rail" aria-label="Paneles">${[['ctl','ctl','Control'],['io','io','E/S'],['mb','mb','Modbus'],['gv','gv','Variable global'],['plus','plus','Dobot+'],['pz','pz','Piezas']].map(([k,i,l])=>`<button data-side="${k}" aria-selected="false">${svg(IC[i])}${l}</button>`).join('')}</nav></aside>
</div>
<div class="cr-dlg" id="crDlg" hidden><div class="cr-dw" id="crDw"></div></div>`;
document.body.appendChild(root);
/* ---- vista 3D (en el panel Control) ---- */
const view3=$('#crView'),R3=new THREE.WebGLRenderer({canvas:view3,antialias:true});R3.setPixelRatio(Math.min(devicePixelRatio,2));R3.shadowMap.enabled=true;R3.shadowMap.type=THREE.PCFSoftShadowMap;R3.outputEncoding=THREE.sRGBEncoding;R3.setClearColor(0xf4f7fb);
const cam3=new THREE.PerspectiveCamera(40,1,0.01,30);cam3.layers.enable(1);
const orb={th:2.2,ph:1.0,r:1.7,tg:new THREE.Vector3()};const V3={iso:[2.2,1.0,1.7],top:[PI,0.001,1.8],front:[PI,1.3,1.8],side:[PI/2,1.3,1.8]};
function tgW(){const v=new THREE.Vector3(-0.32,0,0.18);G.updateWorldMatrix(true,false);return G.localToWorld(v)}
function applyCam3(){const{th,ph,r,tg}=orb;cam3.position.set(tg.x+r*Math.sin(ph)*Math.sin(th),tg.y+r*Math.cos(ph),tg.z+r*Math.sin(ph)*Math.cos(th));cam3.lookAt(tg)}
orb.tg.copy(tgW());applyCam3();
$$('[data-cv]').forEach(b=>b.onclick=()=>{[orb.th,orb.ph,orb.r]=V3[b.dataset.cv];orb.tg.copy(tgW());applyCam3()});
{const pts=new Map();view3.addEventListener('contextmenu',e=>e.preventDefault());
 view3.addEventListener('pointerdown',e=>{view3.setPointerCapture(e.pointerId);if(ST.drag&&e.button===0&&dragStart(e)){pts.set(e.pointerId,{drag:1});return}pts.set(e.pointerId,{x:e.clientX,y:e.clientY,b:e.button,sh:e.shiftKey})});
 view3.addEventListener('pointermove',e=>{const p=pts.get(e.pointerId);if(!p)return;if(p.drag){dragMove(e);return}const dx=e.clientX-p.x,dy=e.clientY-p.y;p.x=e.clientX;p.y=e.clientY;
  if(p.b===2||p.sh){const rt=new THREE.Vector3().setFromMatrixColumn(cam3.matrix,0),up=new THREE.Vector3().setFromMatrixColumn(cam3.matrix,1),k=orb.r*0.0016;orb.tg.addScaledVector(rt,-dx*k).addScaledVector(up,dy*k)}
  else{orb.th-=dx*0.008;orb.ph=Math.max(0.001,Math.min(PI-0.05,orb.ph-dy*0.008))}applyCam3()});
 const up=e=>{const p=pts.get(e.pointerId);if(p&&p.drag){DRG=null;save()}pts.delete(e.pointerId)};view3.addEventListener('pointerup',up);view3.addEventListener('pointercancel',up);
 view3.addEventListener('wheel',e=>{e.preventDefault();orb.r=Math.max(0.3,Math.min(5,orb.r*Math.exp(e.deltaY*0.001)));applyCam3()},{passive:false})}
new ResizeObserver(()=>{const w=view3.clientWidth,h=view3.clientHeight;if(!w||!h)return;R3.setSize(w,h,false);cam3.aspect=w/h;cam3.updateProjectionMatrix()}).observe(view3);
/* modo arrastre: se arrastra el TCP en un plano paralelo a la pantalla; la orientación no cambia */
let DRG=null;const ray3=new THREE.Raycaster();
function ndc3(e){const b=view3.getBoundingClientRect();return new THREE.Vector2((e.clientX-b.left)/b.width*2-1,-(e.clientY-b.top)/b.height*2+1)}
function dragStart(e){ray3.setFromCamera(ndc3(e),cam3);if(!ray3.intersectObjects([...LINKS.map(o=>o.m),gg],true).length)return false;
 const T=tcpT(),w=G.localToWorld(new THREE.Vector3(...K.pos(T))),n=new THREE.Vector3();cam3.getWorldDirection(n);const pl=new THREE.Plane().setFromNormalAndCoplanarPoint(n,w),h=new THREE.Vector3();if(!ray3.ray.intersectPlane(pl,h))return false;DRG={pl,T,h0:G.worldToLocal(h)};return true}
function dragMove(e){if(!DRG||!ST.drag)return;ray3.setFromCamera(ndc3(e),cam3);const w=new THREE.Vector3();if(!ray3.ray.intersectPlane(DRG.pl,w))return;const l=G.worldToLocal(w),T=DRG.T.slice();T[3]+=l.x-DRG.h0.x;T[7]+=l.y-DRG.h0.y;T[11]+=l.z-DRG.h0.z;
 const q=ik(K.mul(T,K.inv(toolM(ST.tool))),ST.q);if(!q||q.some((v,i)=>Math.abs(v-ST.q[i])>20*d2r))return;if(physics(q))ST.q=q}
function render3(){if(view3.clientWidth&&ST.sideOn&&(ST.side==='ctl'||ST.side==='pz'))R3.render(U.scene,cam3)}
/* ---- barra superior ---- */
function renderTop(){$('#crSpd').value=ST.spd;$('#crSpdV').textContent=ST.spd;const en=$('#crEn');en.classList.toggle('on',ST.en&&!ST.drag);en.classList.toggle('drag',ST.drag);
 en.title=tr(ST.drag?'Modo arrastre (pulsa para salir)':ST.en?'Robot habilitado (pulsa para deshabilitar)':'Habilitar el robot');
 $('#crAlN').textContent=(ST.alarms.length+(ST.estop?1:0))||'';$('#crEs').classList.toggle('on',ST.estop);$('#crEs').setAttribute('aria-pressed',ST.estop);
 const d=$('#crDragB');if(d){d.classList.toggle('on',ST.drag);d.setAttribute('aria-pressed',ST.drag)}if(dlgK==='alarm')renderAlarm();renderHdr()}
$('#crSpd').oninput=e=>{ST.spd=+e.target.value;renderTop();save()};
$('#crEn').onclick=()=>{if(ST.drag){setDrag(false);renderTop();return}if(ST.en){ST.en=false;stopAll();log('Robot deshabilitado');}else{if(ST.estop){log('Suelta antes la parada de emergencia','warn');return}if(ST.alarms.length){log('Borra antes las alarmas','warn');return}ST.en=true;ST.sec.brake.fill(0);log('Robot habilitado','ok')}renderTop();renderRun()};
$('#crEs').onclick=()=>{ST.estop=!ST.estop;if(ST.estop){stopAll(true);ST.en=false;ST.drag=false;log('Parada de emergencia pulsada','err')}else log('Parada de emergencia liberada. Borra las alarmas y habilita el robot.');renderTop();renderRun()};
$('#crBack').onclick=()=>{close();if(window.LAYOUT)LAYOUT.open()};$('#crHome').onclick=()=>show('home');
/* menú principal */
$('#crMenuB').onclick=e=>{e.stopPropagation();const m=$('#crMenu');m.hidden=!m.hidden;if(m.hidden)return;const L=I18N.lang;
 m.innerHTML=`<button data-mn="set">Ajustes</button><hr><div class="cr-mut" style="padding:4px 16px;font-size:11px">Idioma</div>${[['es','Castellano'],['en','English'],['eu','Euskara']].map(([k,l])=>`<button data-lang="${k}" class="notr${L===k?' sel':''}">${l}</button>`).join('')}<hr><button data-mn="help">Ayuda</button><button data-mn="about">Acerca de</button><hr><button data-mn="back">Volver a la célula</button>`};
$('#crMenu').onclick=e=>{const b=e.target.closest('button');if(!b)return;$('#crMenu').hidden=true;if(b.dataset.lang){I18N.set(b.dataset.lang);const s=document.querySelector('#langSel,select[data-lang]');if(s)s.value=b.dataset.lang;return}
 const k=b.dataset.mn;if(k==='set')openSet();if(k==='back')close();if(k==='help')openInfo('Ayuda',`<p>1. Pulsa el botón de habilitar (arriba, a la derecha) para habilitar el robot.</p><p>2. Abre un proyecto de la lista o crea uno con «Programación por bloques» o «Script».</p><p>3. Guarda puntos con el panel Control (jog) y el botón «Puntos» del proyecto.</p><p>4. Ejecuta con «Ejecutar». «Depurar» va línea a línea.</p><p>Los comandos Lua son los de la controladora V3 de los cobots CR (CC162, DobotStudio Pro 2.8): Go, Move, MoveJ, Arc3, Circle3, RP, MoveR, DO, ToolDO, Wait, Sync, ModbusCreate, TCPCreate… Las órdenes de la V4 (MovJ, MovL, RelPointUser…) dan un error que dice cuál usar. La lista completa está a la izquierda del editor de script.</p>`);
 if(k==='about')openInfo('Acerca de',`<p>Entorno de programación simulado para un cobot CR5, hecho para practicar sin robot. Sigue la organización del software original del fabricante, pero no es ese programa ni usa su código ni sus gráficos.</p><p>Cinemática del modelo oficial (URDF). Lo que no se simula se indica en cada página.</p>`)};
document.addEventListener('click',e=>{if(!open)return;if(!e.target.closest('#crMenu,#crMenuB'))$('#crMenu').hidden=true;if(!e.target.closest('#crFileM,#crFile'))$('#crFileM').hidden=true});
/* ---- navegación: página principal / proyecto ---- */
function show(pg){if(pg==='blocks'||pg==='script'){if(ST.prog!==pg&&!RUN.on){const i=ST.projects.map((p,k)=>[p,k]).filter(([p])=>p.type===pg).sort((a,b)=>b[0].time-a[0].time)[0];if(i){pjStore();pjLoad(i[1])}else{newProject(pg);return}}pg='prog'}
 if(pg==='set'){openSet();return}page=pg==='prog'?(ST.prog==='blocks'?'blocks':'script'):pg;$$('.cr-pg').forEach(d=>d.hidden=d.dataset.pg!==pg);
 if(pg==='home')renderHome();if(pg==='prog')renderProg();if(pg==='proc')renderProc();else trMarkers();renderRun()}
function renderHome(){pjStore();$('#crRecent').innerHTML=ST.projects.map((p,i)=>[p,i]).sort((a,b)=>b[0].time-a[0].time).map(([p,i])=>`<button class="cr-rp" data-pj="${i}">${svg(IC.file)}<b class="notr">${esc(p.name)}</b><time class="notr">${new Date(p.time).toLocaleString()}</time><small>${p.type==='blocks'?'bloques':'script'}</small></button>`).join('')}
$('#crRecent').onclick=e=>{const b=e.target.closest('[data-pj]');if(!b||RUN.on)return;pjStore();pjLoad(+b.dataset.pj);save();show('prog')};
$$('[data-card]').forEach(b=>b.onclick=()=>show(b.dataset.card));
function renderProg(){const bl=ST.prog==='blocks';$('#crPN').textContent=ST.projects[ST.pj]?.name||'';$('#crPT').textContent=tr(bl?'Proyecto de bloques':'Proyecto de script');
 $('#crBlk').style.display=bl?'':'none';$('#crApi').style.display=bl?'none':'';$('#crEd').style.display=bl?'none':'';if(bl)BL.show();else renderTabs();if(!$('#crPtsP').hidden)renderPts()}
/* archivo: nuevo, abrir, guardar, guardar como, convertir, borrar */
let dlgK='';
function uniqName(b){let n=b,k=1;while(ST.projects.some(p=>p.name===n))n=b+'_'+(++k);return n}
function newProject(type){if(RUN.on)return;pjStore();const n=uniqName(type==='blocks'?'bloques':'script');ST.projects.push({name:n,type,threads:[type==='script'?'-- '+tr('Nuevo programa')+'\n':''],blocks:null,blocksLua:'',blocksThr:[],points:DEFPTS(),glob:'',time:Date.now()});
 if(type==='blocks')ST.projects[ST.projects.length-1].blocks={blocks:{languageVersion:0,blocks:[{type:'cr_start',x:30,y:30}]}};pjLoad(ST.projects.length-1);if(type==='blocks')BL.reload();save();log(`Proyecto ${n} creado`);show('prog')}
$('#crFile').onclick=e=>{e.stopPropagation();const m=$('#crFileM'),b=e.currentTarget.getBoundingClientRect(),r=root.getBoundingClientRect();m.style.left=(b.left-r.left)+'px';m.style.top=(b.bottom-r.top+2)+'px';m.hidden=!m.hidden;if(m.hidden)return;
 m.innerHTML=`<button data-fm="nb">Nuevo proyecto de bloques</button><button data-fm="ns">Nuevo proyecto de script</button><hr><h5>Abrir</h5>${ST.projects.map((p,i)=>`<button data-fo="${i}" class="notr">${i===ST.pj?'● ':''}${esc(p.name)} <span class="cr-mut">(${p.type==='blocks'?tr('bloques'):'script'})</span></button>`).join('')}<hr>
 <button data-fm="save">Guardar</button><button data-fm="saveas">Guardar como…</button><button data-fm="ren">Cambiar el nombre…</button>${ST.prog==='blocks'?'<button data-fm="conv">Convertir a script</button>':''}<button data-fm="exp">Exportar el script (.lua)</button><hr><button data-fm="dsx">Exportar a DobotStudio Pro (.zip)…</button><button data-fm="dsi">Importar proyecto de DobotStudio Pro…</button><hr><button data-fm="del">Borrar este proyecto</button>`};
$('#crFileM').onclick=e=>{const b=e.target.closest('button');if(!b)return;$('#crFileM').hidden=true;if(RUN.on){log('Detén antes el programa','warn');return}
 if(b.dataset.fo!=null){pjStore();pjLoad(+b.dataset.fo);BL.reload();save();show('prog');return}const k=b.dataset.fm;
 if(k==='nb')newProject('blocks');if(k==='ns')newProject('script');if(k==='save'){pjStore();ST.projects[ST.pj].time=Date.now();save();log(`Proyecto ${ST.projects[ST.pj].name} guardado`,'ok')}
 if(k==='saveas'||k==='ren')askName(k==='ren'?'Cambiar el nombre del proyecto':'Guardar como',ST.projects[ST.pj].name+(k==='saveas'?'_2':''),n=>{if(ST.projects.some(p=>p.name===n)){log('Ya hay un proyecto con ese nombre','warn');return false}
  pjStore();if(k==='ren')ST.projects[ST.pj].name=n;else{const c=JSON.parse(JSON.stringify(ST.projects[ST.pj]));c.name=n;c.time=Date.now();ST.projects.push(c);pjLoad(ST.projects.length-1)}save();renderProg();return true});
 if(k==='conv'){BL.gen();pjStore();const p=ST.projects[ST.pj],n=uniqName(p.name+'_script');ST.projects.push({name:n,type:'script',threads:[ST.blocksLua.replace(/^HL\('[^']*'\)\n/gm,''),...(ST.blocksThr||[]).map(t=>t.replace(/^HL\('[^']*'\)\n/gm,''))],points:JSON.parse(JSON.stringify(ST.points)),glob:'',time:Date.now()});pjLoad(ST.projects.length-1);save();log(`Proyecto ${n} creado a partir de los bloques`,'ok');show('prog')}
 if(k==='exp'){if(ST.prog==='blocks')BL.gen();const src=ST.prog==='blocks'?[ST.blocksLua,...(ST.blocksThr||[])].map(t=>t.replace(/^HL\('[^']*'\)\n/gm,'')):ST.threads;const txt=src.map((t,i)=>`-- src${i}.lua\n${t}`).join('\n')+(ST.glob?`\n-- global.lua\n${ST.glob}`:'');
  const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([txt],{type:'text/plain'}));a.download=ST.projects[ST.pj].name+'.lua';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),2000)}
 if(k==='dsx')DSP.exportDlg();if(k==='dsi')DSP.pick();
 if(k==='del'){if(ST.projects.length<2){log('Tiene que quedar al menos un proyecto','warn');return}askName('Escribe el nombre del proyecto para borrarlo','',n=>{if(n!==ST.projects[ST.pj].name)return false;const nm=n;ST.projects.splice(ST.pj,1);pjLoad(0);BL.reload();save();log(`Proyecto ${nm} borrado`);show('home');return true})}};
/* ventanas: nombre, información */
/* ---------- v26/v37: exportar / importar proyectos de DobotStudio Pro 2.8 (controladora V3, CC162) ----------
   Formato de un proyecto de script de la V3 (copiado de proyectos reales de CR con la V3):
   carpeta con prj.json {"cpus":["src0.lua",…],"global":"global.lua","teach_point":"point.json"}, src0.lua (hilo principal),
   src1.lua… (subhilos), global.lua, point.json [{id,alias,armOrientation[4],coordinate[6],name,tool,user,joint[6]}],
   point.json.lua (los mismos puntos como variables Lua, lo escribe el controlador) y fileCRCCode.json (CRC32 de cada archivo).
   En DobotStudio Pro 2.8: Script › Archivo › Importar proyecto y elegir la CARPETA. También se importan proyectos de la V4 (se convierten). */
const DSP=(()=>{
 const SIMONLY=/\b(GripperInit|GripperMove|GripperOpen|GripperClose|GripperState|GetTrayTotal|GetTrayPoint|CreateTray|GetInputBool|GetInputInt|GetInputFloat|GetOutputBool|GetOutputInt|GetOutputFloat|SetOutputBool|SetOutputInt|SetOutputFloat)\s*\(/g;
 const V4RE=new RegExp('\\b('+V4ONLY.map(x=>x[0]).join('|')+')\\s*\\(','g');
 const r4=v=>Math.round((+v||0)*1e4)/1e4,f6=v=>(+v||0).toFixed(6);
 const strip=t=>String(t||'').replace(/^HL\('[^']*'\)\n/gm,'').replace(/HL\('[^']*'\)\s*/g,'');
 const safe=n=>String(n||'proyecto').normalize('NFD').replace(/[\u0300-\u036f]/g,'').replace(/[^\w.\-]+/g,'_').replace(/^[._]+/,'').slice(0,60)||'proyecto';
 const CRCT=(()=>{const t=new Uint32Array(256);for(let n=0;n<256;n++){let c=n;for(let k=0;k<8;k++)c=c&1?0xEDB88320^(c>>>1):c>>>1;t[n]=c>>>0}return t})();
 const crc32=str=>{const b=new TextEncoder().encode(str);let c=0xFFFFFFFF;for(const x of b)c=CRCT[(c^x)&255]^(c>>>8);return(c^0xFFFFFFFF)>>>0};
 const LUAKW=/^(and|break|do|else|elseif|end|false|for|function|goto|if|in|local|nil|not|or|repeat|return|then|true|until|while)$/;
 const GLOB0='-- Global variable module is only used to define global variables and module functions. The motion command cannot be called here.\n-- Version: Lua 5.3.5';
 function build(){
  if(ST.prog==='blocks')BL.gen();pjStore();const p=ST.projects[ST.pj],bl=p.type==='blocks';
  let src=(bl?[ST.blocksLua,...(ST.blocksThr||[])]:ST.threads).map(strip).map(t=>bl?t.replace(/^\s*\n/,''):t);if(!src.length)src.push('');
  const cpus=src.map((_,i)=>`src${i}.lua`),glob=String(ST.glob||'').trim()?ST.glob:GLOB0,t0=Date.now();
  const pts=ST.points.map((q,k)=>{fixPoint(q);const j=q.joint?q.joint.map(r4):null;
   const o={id:/^\d+$/.test(String(q.id??''))?+q.id:t0+k,alias:q.alias||'',armOrientation:j?armOri(j):[1,1,1,-1],coordinate:q.pose.map(r4),name:q.name,tool:+q.tool||0,user:+q.user||0};if(j)o.joint=j;return o});
  const warn=[],all=[glob,...src].join('\n'),used=new Set();let m;SIMONLY.lastIndex=0;while((m=SIMONLY.exec(all)))used.add(m[1]);
  if(used.size)warn.push(['sim',[...used].join(', ')]);
  const v4=new Set();V4RE.lastIndex=0;while((m=V4RE.exec(all)))if(!/[.:]$/.test(all.slice(0,m.index)))v4.add(m[1]);if(v4.size)warn.push(['v4',[...v4].join(', ')]);
  /* en la V3 los puntos se llaman por su nombre (P1, P2…): si el programa usa los alias, se definen al principio de cada hilo */
  const al=ST.points.filter(q=>q.alias&&/^[A-Za-z_]\w*$/.test(q.alias)&&q.alias!==q.name&&!LUAKW.test(q.alias)&&!ST.points.some(o=>o.name===q.alias));
  const usedA=al.filter(q=>new RegExp('\\b'+q.alias+'\\b').test(all));
  if(usedA.length){const line=`local ${usedA.map(q=>q.alias).join(', ')} = ${usedA.map(q=>q.name).join(', ')}  -- alias de los puntos`;
   src=src.map(t=>usedA.some(q=>new RegExp('\\b'+q.alias+'\\b').test(t))?line+'\n'+t:t);warn.push(['alias',usedA.map(q=>q.alias+' = '+q.name).join(', ')]);
   if(usedA.some(q=>new RegExp('\\b'+q.alias+'\\b').test(glob)))warn.push(['galias'])}
  const tl=[...new Set(pts.map(q=>q.tool).filter(t=>t))],ul=[...new Set(pts.map(q=>q.user).filter(u=>u))];
  for(const t of tl){const f=ST.tools[t]||[0,0,0,0,0,0];warn.push(['tool',t,f.map(r4).join(', ')])}
  for(const u of ul){const f=ST.users[u]||[0,0,0,0,0,0];warn.push(['user',u,f.map(r4).join(', ')])}
  if(pts.some(q=>!q.joint))warn.push(['ik']);if(bl)warn.push(['bl']);
  const name=safe(p.name),prj=JSON.stringify({cpus,global:'global.lua',teach_point:'point.json'}),pj=JSON.stringify(pts);
  const plua=pts.map(q=>`${q.name}={coordinate={${q.coordinate.map(f6).join(', ')}}, tool=${q.tool}, user=${q.user}${q.joint?`,joint={${q.joint.map(f6).join(', ')}}`:''},armOrientation={${q.armOrientation.join(',')}}}\n`).join('');
  const F=[['global.lua',glob],['point.json',pj],['prj.json',prj],...src.map((t,i)=>[cpus[i],t])].sort((a,b)=>a[0]<b[0]?-1:a[0]>b[0]?1:0);
  const crc=JSON.stringify({fileName:F.map(f=>f[0]),crcCode:F.map(f=>crc32(f[1]))});
  const files=[...F,['point.json.lua',plua],['fileCRCCode.json',crc]].map(([n,t])=>[`${name}/${n}`,t]);
  return{name,files,warn,bl,np:pts.length,nt:src.length}}
 const WT={sim:'Funciones que solo existen en el simulador (cámbialas antes de ejecutar en el robot real): *',
  v4:'Órdenes de la V4 que la controladora V3 no tiene (cámbialas por las de la V3): *',
  alias:'En la V3 los puntos se llaman por su nombre; al principio de cada hilo se añade: *',
  galias:'global.lua usa alias de puntos: en la V3 usa allí los nombres (P1, P2…).',
  tool:'Los puntos usan la herramienta * (en el simulador X, Y, Z, Rx, Ry, Rz = *). Créala igual en el robot real (Ajustes > Sistema de coordenadas de herramienta) o los puntos no coincidirán.',
  user:'Los puntos usan el sistema de usuario * (en el simulador = *). Créalo igual en el robot real.',
  ik:'Algunos puntos no tienen ángulos articulares (el simulador no los alcanza); se exportan solo con la pose.',
  bl:'Es un proyecto de bloques: se exporta el Lua generado. En DobotStudio Pro hay que importarlo en un proyecto de Script (los bloques del simulador no son los de Dobot).'};
 const wtxt=w=>{let i=1;return esc(tr(WT[w[0]])).replace(/\*/g,()=>`<b class="notr">${esc(String(w[i++]??''))}</b>`)};
 function exportDlg(){if(RUN.on){log('Detén antes el programa','warn');return}let X;try{X=build()}catch(e){log('No se pudo exportar: '+(e.message||e),'err');return}
  dlg(`<div style="padding:22px;max-width:620px"><h3 style="margin:0 0 10px">Exportar a DobotStudio Pro</h3>
  <p>Proyecto <b class="notr">${esc(X.name)}</b>: <span class="notr">${X.nt}</span> <span>scripts</span> (src0…), global.lua <span>y</span> <span class="notr">${X.np}</span> <span>puntos</span>.</p>
  <ol style="padding-left:20px;line-height:1.5"><li>Descarga el .zip y descomprímelo: sale una carpeta con el nombre del proyecto.</li>
  <li>En DobotStudio Pro 2.8 (controladora V3) conectado al robot, abre Script.</li>
  <li>En el menú Archivo, pulsa Importar proyecto y elige esa carpeta (la que contiene prj.json).</li>
  <li>Guarda el proyecto. Revisa los puntos en la página Puntos con el robot real (vuelve a guardarlos si hace falta) y prueba primero a velocidad baja.</li></ol>
  ${X.warn.length?`<div style="background:#fff7e6;border:1px solid #f0c36d;border-radius:4px;padding:8px 12px;margin:10px 0"><b>Atención</b><ul style="margin:6px 0 0;padding-left:18px">${X.warn.map(w=>`<li>${wtxt(w)}</li>`).join('')}</ul></div>`:''}
  <div class="cr-row" style="justify-content:flex-end;margin-top:12px"><button class="cr-b" id="crDsC">Cerrar</button><button class="cr-b pri" id="crDsD">Descargar .zip</button></div></div>`,'dsx');$('#crDw').style.cssText='height:auto;width:min(660px,94vw)';
  $('#crDsC').onclick=closeDlg;$('#crDsD').onclick=async()=>{const Z=window.UR3SIM,files=X.files.slice();files.unshift(['LEEME.txt',readme(X)]);const blob=Z.zipFiles(files),fn=X.name+'_DobotStudioPro.zip';
   try{if(Z.DL)await Z.DL.save({filename:fn,data:blob});else{const a=document.createElement('a');a.href=URL.createObjectURL(blob);a.download=fn;document.body.appendChild(a);a.click();a.remove();setTimeout(()=>URL.revokeObjectURL(a.href),4000)}
    log(`Exportado ${fn} para DobotStudio Pro`,'ok');closeDlg()}catch(e){log('No se guardó el archivo: '+(e&&e.code||e),'warn')}}}
 function readme(X){const L=I18N.lang,T={
  es:`Proyecto "${X.name}" exportado desde el simulador para DobotStudio Pro 2.8 (robots CR con la controladora V3, CC162).\r\n\r\n1. Descomprime este .zip. La carpeta "${X.name}" es el proyecto (prj.json, src0.lua..., global.lua, point.json).\r\n2. En DobotStudio Pro, conectado al robot, abre Script.\r\n3. En el menú Archivo pulsa Importar proyecto y elige la carpeta "${X.name}".\r\n4. Guarda el proyecto, revisa los puntos con el robot real y prueba primero a velocidad baja (10 %).\r\n`,
  en:`Project "${X.name}" exported from the simulator for DobotStudio Pro 2.8 (CR robots with the V3 controller, CC162).\r\n\r\n1. Unzip this file. The folder "${X.name}" is the project (prj.json, src0.lua..., global.lua, point.json).\r\n2. In DobotStudio Pro, connected to the robot, open Script.\r\n3. In the File menu click Import Project and choose the folder "${X.name}".\r\n4. Save the project, check the points on the real robot and test at low speed first (10 %).\r\n`,
  eu:`"${X.name}" proiektua simulagailutik esportatua, DobotStudio Pro 2.8rako (V3 kontrolagailua duten CR robotak, CC162).\r\n\r\n1. Deskonprimatu .zip hau. "${X.name}" karpeta da proiektua (prj.json, src0.lua..., global.lua, point.json).\r\n2. DobotStudio Pro-n, robotera konektatuta, ireki Script.\r\n3. Fitxategia menuan sakatu Inportatu proiektua eta aukeratu "${X.name}" karpeta.\r\n4. Gorde proiektua, berrikusi puntuak benetako robotarekin eta probatu lehenik abiadura txikian (% 10).\r\n`};
  let t=T[L]||T.es;if(X.warn.length){const tmp=document.createElement('div');tmp.innerHTML=X.warn.map(w=>'- '+wtxt(w)).join('\n');t+='\r\n'+tmp.textContent.replace(/\n/g,'\r\n')+'\r\n'}return t}
 /* ---- importar: .zip de una carpeta de proyecto, o los archivos de la carpeta seleccionados a la vez ---- */
 async function unzip(buf){const u=new Uint8Array(buf),dv=new DataView(buf),out=new Map();let e=-1;
  for(let i=u.length-22;i>=Math.max(0,u.length-65558);i--)if(dv.getUint32(i,true)===0x06054b50){e=i;break}
  if(e<0)throw new Error('no es un .zip válido');let n=dv.getUint16(e+10,true),o=dv.getUint32(e+16,true);
  while(n--){if(dv.getUint32(o,true)!==0x02014b50)break;const meth=dv.getUint16(o+10,true),cs=dv.getUint32(o+20,true),nl=dv.getUint16(o+28,true),xl=dv.getUint16(o+30,true),cl=dv.getUint16(o+32,true),lo=dv.getUint32(o+42,true);
   const name=new TextDecoder().decode(u.subarray(o+46,o+46+nl));o+=46+nl+xl+cl;if(name.endsWith('/'))continue;
   const st=lo+30+dv.getUint16(lo+26,true)+dv.getUint16(lo+28,true),data=u.subarray(st,st+cs);let raw;
   if(meth===0)raw=data;else if(meth===8)raw=new Uint8Array(await new Response(new Blob([data]).stream().pipeThrough(new DecompressionStream('deflate-raw'))).arrayBuffer());else continue;
   out.set(name.replace(/\\/g,'/'),new TextDecoder().decode(raw))}return out}
 function pick(){if(RUN.on){log('Detén antes el programa','warn');return}const i=document.createElement('input');i.type='file';i.multiple=true;i.accept='.zip,.json,.lua';i.style.display='none';document.body.appendChild(i);
  i.onchange=async()=>{const fl=[...i.files];i.remove();if(!fl.length)return;try{let F=new Map(),base='';
   for(const f of fl){if(/\.zip$/i.test(f.name)){const z=await unzip(await f.arrayBuffer());z.forEach((v,k)=>F.set(k,v));base=base||f.name.replace(/\.zip$/i,'')}else F.set(f.name,await f.text())}
   imp(F,base)}catch(e){log('No se pudo importar: '+(e.message||e),'err')}};i.click()}
 function imp(F,base){const prjK=[...F.keys()].filter(k=>/(^|\/)prj\.json$/i.test(k)).sort((a,b)=>a.length-b.length)[0];
  let dir='';if(prjK)dir=prjK.slice(0,prjK.length-8);else{const s=[...F.keys()].find(k=>/(^|\/)src0\.lua$/i.test(k));if(!s)throw new Error('falta prj.json o src0.lua');dir=s.slice(0,s.length-8)}
  const get=n=>F.get(dir+n);let prj={};try{prj=prjK?JSON.parse(F.get(prjK)):{}}catch{throw new Error('prj.json no es JSON válido')}
  if(prj.type&&prj.type!=='Lua')throw new Error('es un proyecto de '+prj.type+'; solo se admiten proyectos Lua');
  const cpus=Array.isArray(prj.cpus)&&prj.cpus.length?prj.cpus:[...F.keys()].filter(k=>k.startsWith(dir)&&/src\d+\.lua$/i.test(k)).map(k=>k.slice(dir.length)).sort((a,b)=>parseInt(a.slice(3))-parseInt(b.slice(3)));
  const threads=cpus.map(c=>{const t=get(c);if(t==null)throw new Error('falta '+c);return t.replace(/\r\n/g,'\n')}).slice(0,6);
  const glob=(get(prj.global||'global.lua')||'').replace(/\r\n/g,'\n');let raw=[];const pj=get(prj.teach_point||'point.json');if(pj)try{raw=JSON.parse(pj||'[]')}catch{throw new Error('point.json no es JSON válido')}
  const warn=[];if(cpus.length>6)warn.push('Solo se importan 6 hilos (src0–src5)');if(get('scratch.xml')!=null)warn.push('Era un proyecto de bloques: se importa como script (el Lua generado por DobotStudio).');
  const points=(Array.isArray(raw)?raw:[]).map((q,k)=>{let pose=q.coordinate||q.pose;
   const o={name:String(q.name||('P'+(k+1))),alias:String(q.alias||''),pose:(pose||[0,0,0,0,0,0]).slice(0,6).map(Number),tool:+q.tool||0,user:+q.user||0,joint:Array.isArray(q.joint)&&q.joint.length>=6?q.joint.slice(0,6).map(Number):null};if(q.id!=null)o.id=String(q.id);
   if(!pose&&o.joint)o.pose=curPose(o.tool,o.user,o.joint.map(v=>v*d2r)).map(r4);return o});
  if((Array.isArray(raw)?raw:[]).some(q=>Array.isArray(q.coordinate)&&q.coordinate.length>=6&&(!Array.isArray(q.joint)||q.joint.length<6||q.joint.slice(4).every(v=>!+v)&&!q.coordinate.slice(4).some(v=>+v))&&q.armOrientation&&!Array.isArray(q.armOrientation)))warn.push('Los puntos parecen de un robot de 4 ejes (MG400/M1 Pro); revisa las poses.');
  const cv=threads.map(v4to3),gv=v4to3(glob);if(cv.some((t,i)=>t!==threads[i])||gv!==glob){threads.splice(0,threads.length,...cv);warn.push('Proyecto de la V4: las órdenes se han pasado a la V3 (revisa el programa).')}
  pjStore();const nm=uniqName(safe(base?(dir.replace(/\/$/,'').split('/').pop()||base):(dir.replace(/\/$/,'').split('/').pop()||'importado')));
  ST.projects.push({name:nm,type:'script',threads,points,glob:v4to3(glob),blocks:null,blocksLua:'',blocksThr:[],time:Date.now()});pjLoad(ST.projects.length-1);BL.reload();save();
  log(`Proyecto ${nm} importado de DobotStudio Pro (${threads.length} hilos, ${points.length} puntos)`,'ok');warn.forEach(w=>log(w,'warn'));show('prog')}
 return{build,exportDlg,pick,imp,unzip}})();
$('#crDsImp').onclick=()=>DSP.pick();
function dlg(html,k){dlgK=k||'';$('#crDw').innerHTML=`<button class="x" id="crDlgX" aria-label="Cerrar">×</button>`+html;$('#crDlg').hidden=false;$('#crDlgX').onclick=closeDlg}
function closeDlg(){$('#crDlg').hidden=true;dlgK='';$('#crDw').style.cssText=''}
function askName(title,val,ok){dlg(`<div style="padding:22px"><h3 style="margin:0 0 12px">${tr(title)}</h3><input id="crAsk" class="notr" style="width:100%" value="${esc(val)}"><div class="cr-row" style="justify-content:flex-end"><button class="cr-b" id="crAskC">Cancelar</button><button class="cr-b pri" id="crAskO">Aceptar</button></div></div>`,'ask');
 $('#crDw').style.cssText='height:auto;width:420px';const go=()=>{const n=$('#crAsk').value.trim();if(!/^[\w.\-]+$/.test(n)){log('El nombre solo puede tener letras, números, _ . y -','warn');return}if(ok(n)!==false)closeDlg()};$('#crAskO').onclick=go;$('#crAskC').onclick=closeDlg;$('#crAsk').onkeydown=e=>{if(e.key==='Enter')go()};$('#crAsk').focus()}
function openInfo(t,h){dlg(`<div style="padding:22px 26px;overflow:auto"><h3 style="margin:0 0 10px">${t}</h3>${h}</div>`,'info');$('#crDw').style.cssText='height:auto;width:560px'}
document.addEventListener('keydown',e=>{if(open&&e.key==='Escape'&&!$('#crDlg').hidden)closeDlg()});
/* ---- ejecución ---- */
function renderRun(){const on=RUN.on;$('#crGo').disabled=on&&!RUN.paused||on&&RUN.dbg;$('#crPs').disabled=!on||RUN.paused||RUN.dbg;$('#crSp').disabled=!on&&!busyQ();$('#crDb').disabled=on;$('#crStep').disabled=!(on&&RUN.dbg&&RUN.paused);
 $('#crRunSt').textContent=tr(!on?'Detenido':RUN.dbg?(RUN.paused?'Depuración: en pausa':'Depuración: ejecutando'):RUN.paused?'En pausa':'Ejecutando');$('#crGo').querySelector('span').textContent=tr(on&&RUN.paused&&!RUN.dbg?'Continuar':'Ejecutar')}
$('#crGo').onclick=()=>runProg(false);$('#crDb').onclick=()=>runProg(true);$('#crPs').onclick=()=>{if(RUN.on){RUN.paused=true;log('Programa en pausa');renderRun()}};
$('#crSp').onclick=()=>{stopAll();if(!RUN.on)log('Cola de movimiento vaciada')};$('#crStep').onclick=()=>{RUN.paused=false;renderRun()};
/* ---- script: src0.lua (hilo principal), global.lua y src1…src5 (subhilos) ---- */
const code=$('#crCode');
let badLine=0;
const tabSrc=()=>ST.tab<0?ST.glob:ST.threads[ST.tab];
function renderTabs(){if(ST.tab>=ST.threads.length)ST.tab=0;const T=(i,l)=>`<button data-tab="${i}" aria-pressed="${i===ST.tab}" class="notr" title="${tr(l)}">${i<0?'global.lua':`src${i}.lua`}${i>0?`<i data-tdel="${i}" title="${tr('Quitar el subhilo')}">✕</i>`:''}</button>`;
 $('#crTabs').innerHTML=T(0,'Hilo principal')+T(-1,'Variables y funciones globales, se ejecuta antes que los hilos')+ST.threads.slice(1).map((_,k)=>T(k+1,'Subhilo')).join('')+(ST.threads.length<=MAXSUB?`<button data-tab="add" title="${tr('Añadir un subhilo (en paralelo)')}">+</button>`:'');code.value=tabSrc()||'';gut()}
$('#crTabs').addEventListener('click',e=>{if(RUN.on)return;const d=e.target.closest('[data-tdel]');if(d){const i=+d.dataset.tdel;ST.threads.splice(i,1);ST.tab=Math.min(ST.tab,ST.threads.length-1);save();renderTabs();return}
 const b=e.target.closest('[data-tab]');if(!b)return;if(b.dataset.tab==='add'){ST.threads.push(DEFSUB);ST.tab=ST.threads.length-1}else ST.tab=+b.dataset.tab;badLine=0;save();renderTabs()});
function gut(){const n=code.value.split('\n').length,l=RUN.on&&RUN.prog==='script'?RUN.lines[ST.tab]||0:0;$('#crGut').innerHTML=Array.from({length:n},(_,i)=>i+1===l?`<span class="on">${i+1}</span>`:i+1===badLine?`<span class="bad">${i+1}</span>`:String(i+1)).join('\n');$('#crGut').scrollTop=code.scrollTop;
 const hl=$('#crHl');if(l){hl.style.display='block';hl.style.top=(6+(l-1)*19-code.scrollTop)+'px'}else hl.style.display='none'}
function markLine(l,bad){if(bad){badLine=l||0;if(page!=='script')show('script');renderTabs()}else if(l===0)badLine=0;if(page==='script')gut()}
code.addEventListener('input',()=>{if(ST.tab<0)ST.glob=code.value;else ST.threads[ST.tab]=code.value;badLine=0;gut();save()});code.addEventListener('scroll',gut);
code.addEventListener('keydown',e=>{if(e.key==='Tab'){e.preventDefault();code.setRangeText('  ',code.selectionStart,code.selectionEnd,'end');code.dispatchEvent(new Event('input'))}});
$('#crApi').onclick=e=>{const b=e.target.closest('[data-ins]');if(!b)return;const s=code.selectionStart,before=code.value.slice(0,s),ind=(before.split('\n').pop().match(/^\s*/)||[''])[0];
 const txt=b.dataset.ins.replace(/\n/g,'\n'+ind)+(before.trim()&&!before.endsWith('\n')?'':'\n');code.focus();code.setRangeText(txt,s,code.selectionEnd,'end');code.dispatchEvent(new Event('input'))};
/* ---- registro ---- */
function renderLog(){const q=($('#crLogQ').value||'').toLowerCase(),h=l=>`<div class="${l.k}"><time>${l.t}</time>${esc(l.m)}</div>`;const c=$('#crCon');c.innerHTML=logs.filter(l=>!q||tr(l.m).toLowerCase().includes(q)||l.m.toLowerCase().includes(q)).slice(-150).map(h).join('');c.scrollTop=c.scrollHeight}
$('#crLogQ').oninput=renderLog;$('#crLogClr').onclick=()=>{logs.length=0;renderLog()};
/* ---- puntos (del proyecto) ---- */
let selPt=-1,ptUndo=[],ptRedo=[];const opt10=v=>Array.from({length:NT},(_,k)=>`<option value="${k}"${+v===k?' selected':''}>${k}</option>`).join('');
const ptSnap=()=>{ptUndo.push(JSON.stringify(ST.points));if(ptUndo.length>40)ptUndo.shift();ptRedo=[]};
$('#crPtsB').onclick=()=>{const p=$('#crPtsP');p.hidden=!p.hidden;$('#crPtsB').classList.toggle('on',!p.hidden);if(!p.hidden)renderPts();else if(ST.prog==='blocks')BL.show()};
function renderPts(){const busy=RUN.on,f=(ST.ptFilter||'').toLowerCase();$('#crPtsP').innerHTML=`<div class="cr-ptb">
 <button class="cr-b" data-pa="add"${busy?' disabled':''} title="Añadir un punto con la posición actual">${svg(IC.add)}Añadir</button><button class="cr-b" data-pa="upd"${busy||selPt<0?' disabled':''} title="Sobrescribir el punto seleccionado con la posición actual">${svg(IC.cover)}Sobrescribir</button>
 <button class="cr-b" data-pa="go"${busy||selPt<0?' disabled':''} title="Mover el robot al punto seleccionado (MovJ)">${svg(IC.run2)}Ir al punto</button><button class="cr-b" data-pa="del"${busy||selPt<0?' disabled':''}>${svg(IC.del)}Borrar</button>
 <button class="cr-b" data-pa="undo"${ptUndo.length?'':' disabled'}>${svg(IC.undo)}Deshacer</button><button class="cr-b" data-pa="redo"${ptRedo.length?'':' disabled'}>${svg(IC.redo)}Rehacer</button><span class="sp"></span>
 <input id="crPtF" placeholder="Filtrar por alias" value="${esc(ST.ptFilter||'')}" style="width:140px"><button class="cr-b" data-pa="close">Cerrar</button></div>
 <div class="cr-scroll"><table class="cr-tb"><thead><tr><th>Nº</th><th>Alias</th><th>X</th><th>Y</th><th>Z</th><th>Rx</th><th>Ry</th><th>Rz</th><th>Herramienta</th><th>Usuario</th><th>J1…J6 (°)</th></tr></thead><tbody>
 ${ST.points.map((p,i)=>[p,i]).filter(([p])=>!f||(p.alias||'').toLowerCase().includes(f)||p.name.toLowerCase().includes(f)).map(([p,i])=>`<tr class="${i===selPt?'sel':''}" data-row="${i}"><td class="notr"><b>${esc(p.name)}</b></td><td><input class="nm notr" data-pf="alias" data-i="${i}" value="${esc(p.alias||'')}" aria-label="Alias de ${esc(p.name)}"></td>
 ${p.pose.map((v,k)=>`<td><input type="number" step="0.1" data-pf="${k}" data-i="${i}" value="${(+v).toFixed(4)}" aria-label="${['X','Y','Z','Rx','Ry','Rz'][k]} de ${esc(p.name)}"></td>`).join('')}
 <td><select data-pf="tool" data-i="${i}" aria-label="Herramienta de ${esc(p.name)}">${opt10(p.tool)}</select></td><td><select data-pf="user" data-i="${i}" aria-label="Usuario de ${esc(p.name)}">${opt10(p.user)}</select></td>
 <td class="n">${p.joint?p.joint.map(v=>v.toFixed(2)).join(' · '):'<span style="color:#d0272c">no alcanzable</span>'}</td></tr>`).join('')}</tbody></table></div>`;
 $('#crPtF').oninput=e=>{ST.ptFilter=e.target.value;const s=e.target.selectionStart;renderPts();const n=$('#crPtF');n.focus();n.setSelectionRange(s,s)}}
function teachPt(p){p.pose=curPose().map(v=>+v.toFixed(4));p.joint=ST.q.map(v=>+(v*r2d).toFixed(4));p.tool=ST.tool;p.user=ST.user}
$('#crPtsP').addEventListener('click',e=>{const r=e.target.closest('[data-row]');if(r&&!e.target.closest('input,select')){selPt=+r.dataset.row;renderPts();return}
 const b=e.target.closest('[data-pa]');if(!b)return;const a=b.dataset.pa,i=selPt;
 if(a==='close'){$('#crPtsB').click();return}
 if(a==='undo'&&ptUndo.length){ptRedo.push(JSON.stringify(ST.points));ST.points=JSON.parse(ptUndo.pop())}
 if(a==='redo'&&ptRedo.length){ptUndo.push(JSON.stringify(ST.points));ST.points=JSON.parse(ptRedo.pop())}
 if(a==='add'){ptSnap();let n=1;while(ST.points.some(p=>p.name==='P'+n))n++;const p={name:'P'+n,alias:''};teachPt(p);ST.points.push(p);selPt=ST.points.length-1;log(`Punto ${p.name} añadido`)}
 if(a==='upd'&&ST.points[i]){ptSnap();teachPt(ST.points[i]);log(`Punto ${ST.points[i].name} actualizado con la posición actual`)}
 if(a==='del'&&ST.points[i]){ptSnap();log(`Punto ${ST.points[i].name} borrado`);ST.points.splice(i,1);selPt=-1}
 if(a==='go'&&ST.points[i]){const p=ST.points[i];try{canMove();if(!p.joint)throw new Error('el punto no es alcanzable');if(RUN.on||busyQ())throw new Error('El robot se está moviendo');enqueue(planJ(p.joint.map(v=>v*d2r)))}catch(er){log(er.message,'err')}}
 pjStore();save();renderPts();if(BL.ws)BL.refreshPts()});
$('#crPtsP').addEventListener('change',e=>{const t=e.target,i=+t.dataset.i,p=ST.points[i];if(!p||!t.dataset.pf)return;const f=t.dataset.pf;ptSnap();
 if(f==='alias'){const v=t.value.trim();if(v&&!/^[A-Za-z_]\w*$/.test(v))log('El alias solo puede tener letras, números y _ (y no empezar por número) para usarlo en el código','warn');p.alias=v}
 else{if(f==='tool')p.tool=+t.value;else if(f==='user')p.user=+t.value;else p.pose[+f]=+t.value||0;p.joint=null;const q=ik(flangeOf(p),ST.q);p.joint=q?q.map(v=>+(v*r2d).toFixed(4)):null;if(!q)log(`${p.name}: la posición no es alcanzable`,'warn')}
 pjStore();save();renderPts()});
/* ---- panel lateral ---- */
const SIDE={ctl:'Control',io:'E/S',mb:'Modbus',gv:'Variable global',plus:'Dobot+',pz:'Piezas'};
function renderSide(){$('#crSideP').hidden=!ST.sideOn;$$('[data-side]').forEach(b=>b.setAttribute('aria-selected',ST.sideOn&&b.dataset.side===ST.side));$$('[data-sp]').forEach(d=>d.hidden=d.dataset.sp!==ST.side);
 $('#crSideT').textContent='› '+tr(SIDE[ST.side]);
 $('#crSideI').innerHTML=ST.side==='ctl'?`<button class="cr-ib" id="crDragB" title="${tr('Modo arrastre: mueve el brazo con el ratón en la vista 3D')}">${svg(IC.hand)}</button><button class="cr-ib" id="crIniB" title="${tr('Mantén pulsado para ir a la posición inicial')}">${svg(IC.ini)}</button><button class="cr-ib" id="crSetB" title="${tr('Ajustes')}">${svg(IC.gear)}</button>`:ST.side==='mb'?`<button class="cr-b pri" id="crMbC">${tr(mbView.on?'Desconectar':'Conectar')}</button>`:'';
 if(ST.side==='io')renderIO();if(ST.side==='mb')renderMB();if(ST.side==='gv')renderGV();if(ST.side==='plus')renderPlus();pzView();if(ST.side==='pz')renderPz();renderTop()}
$('.cr-rail').onclick=e=>{const b=e.target.closest('[data-side]');if(!b)return;if(ST.sideOn&&ST.side===b.dataset.side)ST.sideOn=false;else{ST.side=b.dataset.side;ST.sideOn=true}save();renderSide()};
$('#crSideH').onclick=$('#crSideT').onclick=()=>{ST.sideOn=false;save();renderSide()};
let iniT=0;$('#crSideI').addEventListener('click',e=>{const b=e.target.closest('button');if(!b)return;if(b.id==='crDragB')setDrag(!ST.drag);if(b.id==='crSetB')openSet();if(b.id==='crMbC'){mbView.on=!mbView.on;renderSide()}renderTop()});
$('#crSideI').addEventListener('pointerdown',e=>{if(!e.target.closest('#crIniB'))return;clearTimeout(iniT);iniT=setTimeout(()=>{try{canMove();if(RUN.on||busyQ())throw new Error('El robot se está moviendo');enqueue(planJ(ST.home.map(v=>v*d2r)));log('Movimiento a la posición inicial')}catch(er){log(er.message,'warn')}},600)});
window.addEventListener('pointerup',()=>clearTimeout(iniT));
/* ---- v37: panel «Piezas»: generar piezas (cubo, caja o cilindro; medidas, color, posición) para que el robot las manipule ---- */
const PZC=[['#3aa55d','Verde'],['#d64541','Rojo'],['#2f6fd0','Azul'],['#f2c12e','Amarillo'],['#f08a24','Naranja'],['#8e5bc9','Morado'],['#2a2c2f','Negro'],['#eef0f2','Blanco'],['#9aa3ab','Gris']];
const PZS=[['cube','Cubo'],['box','Caja'],['cyl','Cilindro']];
if(!ST.pzf)ST.pzf={sh:'cube',L:40,W:60,H:30,col:'#d64541',x:-420,y:0,a:0,n:1,lay:'stack',rn:6};
let pzPlace=false;
const pzName=c=>{const d=pzD(c),m=v=>Math.round(v*1000);return d.sh==='cyl'?`${tr('Cilindro')} Ø${m(d.L)} × ${m(d.H)}`:m(d.L)===m(d.W)&&m(d.W)===m(d.H)?`${tr('Cubo')} ${m(d.L)}`:`${tr('Caja')} ${m(d.L)} × ${m(d.W)} × ${m(d.H)}`};
/* dentro de la mesa y fuera de la base del robot (coordenadas de la base, m) */
const pzFree=(x,y,r)=>x-r>=-0.785&&x+r<=0.105&&Math.abs(y)+r<=0.445&&Math.hypot(x,y)>=0.1+r;
function pzSpec(){const f=ST.pzf,cl=(v,a,b)=>Math.max(a,Math.min(b,+v||a));const L=cl(f.L,10,200),W=f.sh==='box'?cl(f.W,10,200):L,H=f.sh==='box'||f.sh==='cyl'?cl(f.H,5,200):L;return{sh:f.sh==='cyl'?'cyl':'box',L:L/1000,W:W/1000,H:H/1000,col:f.col}}
function pzAdd(sp,x,y,a,zHint){if(ST.cubes.length>=60){log('Como máximo 60 piezas en la mesa','warn');return null}const id=Math.max(0,...ST.cubes.map(c=>+c.id||0))+1;
 const c={id,sh:sp.sh,L:sp.L,W:sp.W,H:sp.H,col:sp.col,x,y,z:5+(zHint||0),a:a||0};ST.cubes.push(c);return c}
/* añade la cantidad elegida en (x, y): apiladas o en fila (hacia +Y) */
function pzPut(x,y){const f=ST.pzf,sp=pzSpec(),n=Math.max(1,Math.min(10,Math.round(+f.n||1))),a=(+f.a||0)*d2r,tmp={...sp,a},r=Math.hypot(pzExt(tmp,1,0),pzExt(tmp,0,1));let k=0;
 for(let i=0;i<n;i++){const px=x,py=f.lay==='row'?y+i*(2*pzExt(tmp,0,1)+0.015):y;if(!pzFree(px,py,r*0.7)){log(`La pieza no cabe en (${Math.round(px*1000)}, ${Math.round(py*1000)}) mm: fuera de la mesa o sobre la base del robot`,'warn');break}if(pzAdd(sp,px,py,a,i))k++}
 if(k){settle();pzSync();save();renderPz();log(`${k} ${k===1?'pieza añadida':'piezas añadidas'}: ${pzName({...sp})} (${Math.round(x*1000)}, ${Math.round(y*1000)}) mm`,'ok')}}
function pzRandom(n){n=Math.max(1,Math.min(20,Math.round(+n||1)));let k=0;const cols=PZC.map(c=>c[0]);
 for(let i=0;i<n;i++){const sh=['cube','box','cyl'][Math.floor(Math.random()*3)],rnd=(a,b)=>Math.round(a+Math.random()*(b-a)),L=rnd(25,55),sp={sh:sh==='cyl'?'cyl':'box',L:L/1000,W:(sh==='box'?rnd(20,55):L)/1000,H:(sh==='cube'?L:rnd(15,55))/1000,col:cols[Math.floor(Math.random()*cols.length)]};
  let ok=false;for(let t=0;t<300&&!ok;t++){const x=-0.66+Math.random()*0.36,y=-0.36+Math.random()*0.72,a=sh==='cyl'?0:(Math.random()<0.5?0:Math.round(Math.random()*8)*15)*d2r,c={...sp,a},r=Math.hypot(pzExt(c,1,0),pzExt(c,0,1));
   if(!pzFree(x,y,r))continue;if(ST.cubes.some(o=>Math.hypot(o.x-x,o.y-y)<r+Math.hypot(pzExt(o,1,0),pzExt(o,0,1))+0.02))continue;if(pzAdd(sp,x,y,a)){k++;ok=true}}}
 settle();pzSync();save();renderPz();log(k<n?`${k} piezas al azar (no cabían más sin solaparse)`:`${k} piezas al azar añadidas`,k<n?'warn':'ok')}
function pzDel(id){if(ST.held&&!ST.held.mps&&ST.held.id===id){ST.held=null}ST.cubes=ST.cubes.filter(c=>c.id!==id);settle();pzSync();save();renderPz()}
function pzView(){const v=$('.cr-v3');if(!v)return;const want=ST.sideOn&&ST.side==='pz';if(want&&v.parentElement.id!=='crPzV')$('#crPzV').appendChild(v);else if(!want&&v.parentElement.id==='crPzV')$('#crJog').before(v)}
function renderPz(){if(!open||ST.side!=='pz'||!ST.sideOn)return;const f=ST.pzf,inp=(k,v,mn,mx,w=64,st=1)=>`<input type="number" data-pzf="${k}" value="${v}" min="${mn}" max="${mx}" step="${st}" style="width:${w}px">`;
 const dims=f.sh==='cube'?`<label>${tr('Arista')} ${inp('L',f.L,10,200)} mm</label>`:f.sh==='cyl'?`<label>${tr('Diámetro')} ${inp('L',f.L,10,200)}</label><label>${tr('Altura')} ${inp('H',f.H,5,200)} mm</label>`:`<label>${tr('Largo')} ${inp('L',f.L,10,200)}</label><label>${tr('Ancho')} ${inp('W',f.W,10,200)}</label><label>${tr('Altura')} ${inp('H',f.H,5,200)} mm</label>`;
 const sp=pzSpec(),e=Math.min(sp.L,sp.W)*1000,fit=e<=ST.gw*1000+0.5||sp.sh!=='cyl'&&Math.min(sp.L,sp.W)*1000<=GRW*1000;
 $('#crPz').innerHTML=`<h4 style="margin:8px 0 6px">${tr('Nueva pieza')}</h4>
 <div class="cr-pzr"><label>${tr('Forma')} <select data-pzf="sh">${PZS.map(([k,l])=>`<option value="${k}"${f.sh===k?' selected':''}>${tr(l)}</option>`).join('')}</select></label>${dims}</div>
 <div class="cr-pzr cr-pzc">${PZC.map(([c,l])=>`<button data-pzcol="${c}" title="${tr(l)}" aria-label="${tr(l)}" aria-pressed="${f.col===c}" style="background:${c}"></button>`).join('')}</div>
 <div class="cr-pzr"><label><span class="notr">X</span> ${inp('x',f.x,-785,105,70)}</label><label><span class="notr">Y</span> ${inp('y',f.y,-445,445,70)} mm</label><label>${tr('Giro')} ${inp('a',f.a,-180,180,56,5)}°</label></div>
 <div class="cr-pzr"><label>${tr('Cantidad')} ${inp('n',f.n,1,10,48)}</label><label><select data-pzf="lay"><option value="stack"${f.lay!=='row'?' selected':''}>${tr('apiladas')}</option><option value="row"${f.lay==='row'?' selected':''}>${tr('en fila (hacia +Y)')}</option></select></label></div>
 ${fit?'':`<p class="cr-mut" style="color:#b35c00">${tr('Más ancha que la apertura de la pinza (70 mm): el robot no la podrá coger.')}</p>`}
 <div class="cr-pzr"><button class="cr-b pri" data-pza="add">${tr('Añadir')}</button><button class="cr-b" data-pza="tcp" title="${tr('Pone X e Y bajo el TCP actual')}">${tr('Bajo la pinza')}</button><button class="cr-b${pzPlace?' pri':''}" data-pza="place" aria-pressed="${pzPlace}">${tr(pzPlace?'Haz clic en la mesa…':'Colocar con el ratón')}</button></div>
 <div class="cr-pzr"><button class="cr-b" data-pza="rnd">${tr('Piezas al azar')}</button>${inp('rn',f.rn,1,20,48)}<button class="cr-b" data-pza="def">${tr('3 cubos')}</button><button class="cr-b" data-pza="clr"${ST.cubes.length?'':' disabled'}>${tr('Borrar todas')}</button></div>
 <h4 style="margin:10px 0 4px">${tr('En la mesa')} <span class="cr-mut notr" id="crPzN"></span></h4>
 <p class="cr-mut" style="margin:0 0 4px">${tr('Coordenadas de la base del robot (usuario 0), en mm; Z = cara de abajo.')}</p>
 <div class="cr-pzl" id="crPzL"></div>`;pzLH='';renderPzL()}
let pzLH='';
function renderPzL(){const L=$('#crPzL');if(!L||!open||ST.side!=='pz'||!ST.sideOn)return;const h=`${ST.cubes.map(c=>`<div${ST.held&&!ST.held.mps&&ST.held.id===c.id?' class="held"':''}><i style="background:${esc(c.col||'#3aa55d')}"></i><b class="notr">${c.id}</b><span>${esc(pzName(c))}</span><span class="notr">${Math.round(c.x*1000)}, ${Math.round(c.y*1000)}, ${Math.round(c.z*1000)}</span><button class="cr-ib" data-pzdel="${c.id}" title="${tr('Borrar la pieza')}" aria-label="${tr('Borrar la pieza')}">×</button></div>`).join('')||`<p class="cr-mut">${tr('No hay piezas.')}</p>`}`;if(h!==pzLH){pzLH=h;L.innerHTML=h}$('#crPzN').textContent=`(${ST.cubes.length})`;const c=$('[data-pza="clr"]');if(c)c.disabled=!ST.cubes.length}
$('#crPz').addEventListener('change',e=>{const t=e.target,k=t.dataset.pzf;if(!k)return;ST.pzf[k]=k==='sh'||k==='lay'?t.value:+t.value;save();if(k==='sh'||k==='L'||k==='W')renderPz()});
$('#crPz').addEventListener('click',e=>{const b=e.target.closest('button');if(!b)return;const f=ST.pzf;
 if(b.dataset.pzcol){f.col=b.dataset.pzcol;save();renderPz();return}
 if(b.dataset.pzdel){pzDel(+b.dataset.pzdel);return}
 switch(b.dataset.pza){case'add':pzPut((+f.x||0)/1000,(+f.y||0)/1000);break;
  case'tcp':{const p=K.pos(K.mul(fk(ST.q)[6],K.tr(0,0,GRIP)));f.x=Math.round(p[0]*1000);f.y=Math.round(p[1]*1000);save();renderPz();break}
  case'place':pzPlace=!pzPlace;renderPz();break;
  case'rnd':pzRandom(f.rn);break;
  case'def':dropMps();ST.held=null;ST.grip=0;ST.TDO[0]=false;ST.cubes=DEFCUBES();pzSync();save();renderPz();log('Piezas restablecidas: 3 cubos verdes');break;
  case'clr':if(ST.held&&!ST.held.mps)ST.held=null;ST.cubes=[];pzSync();save();renderPz();log('Piezas borradas');break}});
/* colocar con el ratón: clic en la mesa de la vista 3D */
{const rc=new THREE.Raycaster(),nd=new THREE.Vector2();
 view3.addEventListener('pointerdown',e=>{if(!pzPlace||e.button!==0||ST.side!=='pz')return;const r=view3.getBoundingClientRect();nd.set((e.clientX-r.left)/r.width*2-1,-(e.clientY-r.top)/r.height*2+1);rc.setFromCamera(nd,cam3);
  const h=rc.intersectObject(top,false)[0];e.stopImmediatePropagation();e.preventDefault();if(!h){log('Haz clic sobre la mesa del CR5','warn');return}
  G.updateWorldMatrix(true,false);const p=G.worldToLocal(h.point.clone());ST.pzf.x=Math.round(p.x*1000);ST.pzf.y=Math.round(p.y*1000);pzPlace=false;pzPut(p.x,p.y)},{capture:true})}
/* ---- panel E/S ---- */
let ioTab='ctl';
function renderIO(){if(!open||ST.side!=='io'||!ST.sideOn)return;const di=(id,lab,on,w,t)=>`<div><span class="notr">${lab}</span><button class="cr-dot${on?' on':''}${w?' w':''}" data-io="${id}" title="${t}" aria-pressed="${!!on}"></button></div>`,
 dO=(id,lab,on)=>`<div><span class="notr">${lab}</span><span class="cr-oo"><button data-io="${id}" data-v="0" class="${on?'':'a'}">OFF</button><button data-io="${id}" data-v="1" class="${on?'a':''}">ON</button></span></div>`,n2=i=>String(i+1).padStart(2,'0');
 let h=`<div class="cr-subt">${[['ctl','E/S del controlador'],['tool','E/S de herramienta'],['safe','E/S de seguridad']].map(([k,l])=>`<button data-iot="${k}" aria-pressed="${ioTab===k}">${l}</button>`).join('')}</div>`;
 if(ioTab==='ctl')h+=`<div class="cr-sh">Entradas digitales</div><div class="cr-io2">${ST.DI.map((v,i)=>di('DI'+i,'DI_'+n2(i),v||ST.DIw[i],ST.DIw[i],tr(ST.DIw[i]?'Llega por el cableado de la célula':'Haz clic para forzar la entrada (simulación)'))).join('')}</div>
  <div class="cr-sh">Salidas digitales</div><div class="cr-io2">${ST.DO.map((v,i)=>dO('DO'+i,'DO_'+n2(i),v)).join('')}</div>
  <div class="cr-sh">Analógicas</div><div class="cr-io2">${ST.AI.map((v,i)=>`<div><span class="notr">AI_${i+1}</span><input type="number" step="0.1" data-ai="${i}" value="${v}" style="width:70px"></div>`).join('')}${ST.AO.map((v,i)=>`<div><span class="notr">AO_${i+1}</span><b class="notr">${(+v).toFixed(2)} V</b></div>`).join('')}</div>
  <p class="cr-mut">Para unir estas señales con los UR, los pulsadores o las luces, ve a Instalación › Escena › Cableado de E/S de la célula: aparecen como «CR5 · DO1»… y «CR5 · DI1»….</p>`;
 else if(ioTab==='safe')h+=safeHtml();
 else h+=`<div class="cr-sh">Entradas digitales</div><div class="cr-io2">${ST.TDI.map((v,i)=>di('TDI'+i,'DI_'+(i+1),v,0,tr('Haz clic para forzar la entrada (simulación)'))).join('')}</div>
  <div class="cr-sh">Salidas digitales</div><div class="cr-io2">${ST.TDO.map((v,i)=>dO('TDO'+i,'DO_'+(i+1),v)).join('')}</div><p class="cr-mut">DO_1 de la herramienta abre y cierra la pinza.</p>
  <div class="cr-sh">Analógica</div><div class="cr-io2"><div><span class="notr">AI_1</span><input type="number" step="0.1" data-tai="0" value="${ST.TAI[0]}" style="width:70px"></div></div>`;
 $('#crIO').innerHTML=h}
$('#crIO').addEventListener('click',e=>{const t=e.target.closest('[data-iot]');if(t){ioTab=t.dataset.iot;renderIO();return}const b=e.target.closest('[data-io]');if(!b)return;const m=b.dataset.io.match(/^([A-Z]+)(\d+)$/),k=m[1],i=+m[2],v=b.dataset.v;
 if(k==='DO')ST.DO[i]=v!=null?v==='1':!ST.DO[i];if(k==='DI')ST.DI[i]=!ST.DI[i];if(k==='TDO'){const on=v!=null?v==='1':!ST.TDO[i];if(i===0)gripSet(on);else ST.TDO[1]=on}if(k==='TDI')ST.TDI[i]=!ST.TDI[i];save();renderIO()});
$('#crIO').addEventListener('change',e=>{const t=e.target;if(t.dataset.ai!=null)ST.AI[+t.dataset.ai]=+t.value||0;if(t.dataset.tai!=null)ST.TAI[0]=+t.value||0});
/* ---- panel Modbus: registros del equipo simulado o del esclavo propio ---- */
const mbView={dev:'ext',area:'hr',on:false};
function renderMB(){if(!open||ST.side!=='mb'||!ST.sideOn)return;const d=mbView.dev==='ext'?ST.mb:ST.mbSelf,A=[['co','Bobinas','0'],['di','Entradas discretas','1'],['ir','Registros de entrada','3'],['hr','Registros de retención','4']],a=A.find(x=>x[0]===mbView.area),arr=d[a[0]],bit=a[0]==='co'||a[0]==='di';
 const cell=i=>bit?`<button class="cr-dot${arr[i]?' on':''}" data-mbb="${i}" aria-label="${i}"></button>`:`<input type="number" data-mbr="${i}" value="${arr[i]}">`;
 $('#crMB').innerHTML=`<div class="cr-fr"><label>Equipo<select id="crMbDev" class="notr"><option value="ext"${mbView.dev==='ext'?' selected':''}>${esc(tr(ST.mb.name))} (${esc(ST.mb.ip)}:${ST.mb.port})</option><option value="self"${mbView.dev==='self'?' selected':''}>${tr('Esclavo propio del controlador')} (127.0.0.1:502)</option></select></label></div>
 <div class="cr-subt">${A.map(([k,l])=>`<button data-mba="${k}" aria-pressed="${mbView.area===k}">${l}</button>`).join('')}</div>
 <p class="cr-mut">${mbView.on?tr('● conectado'):tr('Pulsa «Conectar» para leer el equipo.')}${[...COM.mb.values()].some(c=>c.dev.bank===d)?' · '+tr('el programa está conectado'):''}</p>
 ${mbView.on?`<table class="cr-tb cr-mbt"><thead><tr><th></th><th>Alias</th><th class="notr">${a[2]}0000</th><th>Alias</th><th class="notr">${a[2]}0008</th></tr></thead><tbody>${Array.from({length:8},(_,i)=>`<tr><td class="cr-mut">${i}</td><td></td><td style="text-align:center">${cell(i)}</td><td></td><td style="text-align:center">${cell(i+8)}</td></tr>`).join('')}</tbody></table>`:''}
 <p class="cr-mut">El navegador no puede abrir conexiones de red, así que los equipos son simulados. El programa los usa con las mismas funciones que con equipos reales (ModbusCreate, GetHoldRegs…, TCPCreate, TCPRead…).</p>`}
$('#crMB').addEventListener('click',e=>{const t=e.target.closest('[data-mba]');if(t){mbView.area=t.dataset.mba;renderMB();return}const b=e.target.closest('[data-mbb]');if(!b)return;const d=mbView.dev==='ext'?ST.mb:ST.mbSelf,a=d[mbView.area],i=+b.dataset.mbb;a[i]=a[i]?0:1;save();renderMB()});
$('#crMB').addEventListener('change',e=>{const t=e.target;if(t.id==='crMbDev'){mbView.dev=t.value;renderMB();return}if(t.dataset.mbr!=null){const d=mbView.dev==='ext'?ST.mb:ST.mbSelf;d[mbView.area][+t.dataset.mbr]=(+t.value||0)&0xffff;save()}});
function renderCom(){renderMB();if(dlgK==='set'&&setPg==='com')renderSetPg()}
/* ---- panel de variables globales ---- */
let gvSel=-1;
function renderGV(){if(!open||ST.side!=='gv'||!ST.sideOn)return;const live=ENV0;$('#crGV').innerHTML=`<p class="cr-mut">Se usan en los programas de bloques y de script por su nombre.</p>
 <div class="cr-row" style="justify-content:flex-end"><button class="cr-b" data-gv="del"${gvSel<0||RUN.on?' disabled':''}>${svg(IC.del)}Borrar</button><button class="cr-b" data-gv="add"${RUN.on?' disabled':''}>${svg(IC.add)}Añadir</button></div>
 <table class="cr-tb"><thead><tr><th>Nombre de la variable</th><th>Tipo</th><th>Mantener</th><th>Valor</th></tr></thead><tbody>${ST.gvars.length?ST.gvars.map((g,i)=>`<tr class="${i===gvSel?'sel':''}" data-gvr="${i}"><td><input class="nm notr" data-gf="name" data-i="${i}" value="${esc(g.name)}"></td>
  <td><select data-gf="type" data-i="${i}">${[['number','número'],['string','texto'],['bool','booleano']].map(([k,l])=>`<option value="${k}"${g.type===k?' selected':''}>${l}</option>`).join('')}</select></td><td><input type="checkbox" data-gf="hold" data-i="${i}"${g.hold?' checked':''} title="${tr('Conserva el valor que deja el programa')}"></td>
  <td>${g.type==='bool'?`<select data-gf="value" data-i="${i}"><option value="true"${String(g.value)==='true'?' selected':''}>true</option><option value="false"${String(g.value)!=='true'?' selected':''}>false</option></select>`:`<input class="nm notr" data-gf="value" data-i="${i}" value="${esc(live&&g.name in live?LUA.tostr(live[g.name]):g.value??'')}">`}</td></tr>`).join(''):`<tr><td colspan="4" class="cr-mut" style="text-align:center;padding:20px">${tr('Sin datos')}</td></tr>`}</tbody></table>`}
$('#crGV').addEventListener('click',e=>{const r=e.target.closest('[data-gvr]');if(r&&!e.target.closest('input,select')){gvSel=+r.dataset.gvr;renderGV();return}const b=e.target.closest('[data-gv]');if(!b)return;
 if(b.dataset.gv==='add'){let n=1;while(ST.gvars.some(g=>g.name==='var'+n))n++;ST.gvars.push({name:'var'+n,type:'number',hold:false,value:0});gvSel=ST.gvars.length-1}if(b.dataset.gv==='del'&&gvSel>=0){ST.gvars.splice(gvSel,1);gvSel=-1}save();renderGV()});
$('#crGV').addEventListener('change',e=>{const t=e.target,g=ST.gvars[+t.dataset.i];if(!g)return;const f=t.dataset.gf;if(f==='name'){const v=t.value.trim();if(!/^[A-Za-z_]\w*$/.test(v)){log('Nombre de variable no válido','warn');renderGV();return}g.name=v}
 if(f==='type'){g.type=t.value;g.value=g.type==='number'?0:g.type==='bool'?false:''}if(f==='hold')g.hold=t.checked;if(f==='value')g.value=g.type==='number'?+t.value||0:g.type==='bool'?t.value==='true':t.value;save();renderGV()});
/* ---- ajustes (ventana) ---- */
let setPg='basic',setTab='';const AXP=['X','Y','Z','Rx','Ry','Rz'];
const SETM=[['basic','Básico'],['com','Ajustes de comunicación'],['coord','Sistema de coordenadas'],['load','Parámetros de carga'],['motion','Parámetros de movimiento'],['safety','Ajustes de seguridad'],['remote','Control remoto']];
function openSet(pg){if(pg)setPg=pg;dlg(`<div class="cr-set"><div class="cr-sm"><h2>${svg(IC.gear)}Ajustes</h2><div class="g">Común</div><button data-sm="common"${setPg==='common'?' aria-selected="true"':''}>Interfaz</button><div class="g crg">CR</div>
 ${SETM.map(([k,l])=>`<button data-sm="${k}" aria-selected="${setPg===k}">${l}</button>`).join('')}<button data-sm="fw" aria-selected="${setPg==='fw'}">Actualización de firmware</button><button data-sm="homecal" aria-selected="${setPg==='homecal'}">Calibración del origen</button><button data-sm="autoid" aria-selected="${setPg==='autoid'}">Identificación automática</button></div><div class="cr-sc" id="crSc"></div></div>`,'set');
 $('.cr-sm').onclick=e=>{const b=e.target.closest('[data-sm]');if(!b)return;setPg=b.dataset.sm;setTab='';$$('.cr-sm [data-sm]').forEach(x=>x.setAttribute('aria-selected',x===b));renderSetPg()};renderSetPg()}
function frameTable(kind,arr){return`<table class="cr-tb" style="width:auto"><thead><tr><th>Nº</th>${AXP.map(a=>`<th>${a}</th>`).join('')}<th></th></tr></thead><tbody>${arr.map((r,i)=>`<tr><td>${i}</td>${r.map((v,k)=>`<td><input type="number" step="0.1" data-fr="${kind}" data-i="${i}" data-k="${k}" value="${(+v).toFixed(k<3?1:2)}"${i===0?' disabled':''} aria-label="${AXP[k]}" style="width:70px"></td>`).join('')}<td>${i?`<button class="cr-b" data-frset="${kind}" data-i="${i}" title="${kind==='tools'?tr('Pone el TCP de la pinza: Z 145 mm desde la brida'):tr('Poner el origen y la orientación en la posición actual del TCP')}">${kind==='tools'?tr('TCP de la pinza'):tr('Posición actual')}</button>`:''}</td></tr>`).join('')}</tbody></table>`}
const tabs=(L,cur)=>`<div class="cr-stabs">${L.map(([k,l])=>`<button data-st="${k}" aria-pressed="${cur===k}">${l}</button>`).join('')}</div>`;
function renderSetPg(){const sc=$('#crSc');if(!sc)return;let h='';
 if(setPg==='common')h=`<h3>Interfaz</h3><p>Idioma: ${[['es','Castellano'],['en','English'],['eu','Euskara']].map(([k,l])=>`<button class="cr-b${I18N.lang===k?' pri':''} notr" data-lang="${k}">${l}</button>`).join(' ')}</p>`;
 if(setPg==='basic')h=`<h3>Especificación</h3><div class="cr-kv"><span>Nombre del dispositivo</span><b>Controlador virtual CR5</b><span>Modelo</span><b class="notr">CR5 (5 kg, 900 mm)</b><span>Versión</span><b>simulador de la controladora V3 (CC162, DobotStudio Pro 2.8)</b></div>
  <h3 style="display:flex;align-items:center;gap:10px">Posición inicial <button class="cr-b" data-bs="go">Mover a la posición inicial</button><button class="cr-b" data-bs="set">Usar la posición actual</button><button class="cr-b" data-bs="def">Restablecer</button></h3>
  <div class="cr-jv notr">${ST.home.map((v,i)=>`<span>J${i+1}</span><input type="number" step="0.1" data-home="${i}" value="${(+v).toFixed(4)}" style="width:90px">`).join('')}</div>
  <p class="cr-mut">El botón con forma de chincheta del panel Control lleva el robot a esta posición si lo mantienes pulsado.</p>
  <h3>Escena del simulador</h3><div class="cr-row"><button class="cr-b" id="crCubes">Restablecer las piezas (3 cubos)</button><button class="cr-b" id="crReset">Restablecer el ejemplo (puntos y programas)</button></div>`;
 if(setPg==='com'&&setTab==='bus')h=tabs([['net','Red y equipos'],['bus','Bus de campo']],'bus')+busHtml();
 else if(setPg==='com'){const P=ST.tcpPeer,srv=[...COM.tcp.values()].find(c=>c.srv&&c.wait&&!c.on);h=tabs([['net','Red y equipos'],['bus','Bus de campo']],'net')+`<h3>Red del robot</h3><div class="cr-kv"><span>Dirección IP</span><input id="crIp" class="notr" value="${esc(ST.ip)}" style="width:150px"><span>Máscara</span><span class="notr">255.255.255.0</span></div>
  <p class="cr-mut">El navegador no puede abrir conexiones de red, así que los equipos son simulados. El programa los usa con las mismas funciones que con equipos reales (ModbusCreate, GetHoldRegs…, TCPCreate, TCPRead…).</p>
  <h3>Modbus TCP · ${esc(tr(ST.mb.name))}</h3><div class="cr-kv"><span>IP</span><input id="crMbIp" class="notr" value="${esc(ST.mb.ip)}" style="width:150px"><span>Puerto</span><input id="crMbPort" type="number" value="${ST.mb.port}" style="width:90px"></div>
  <p class="cr-mut">Sus registros se ven y se cambian en el panel Modbus (a la derecha).</p>
  <h3>TCP · equipo remoto simulado</h3><div class="cr-kv"><span>IP</span><input id="crTcpIp" class="notr" value="${esc(P.ip)}" style="width:150px"><span>Puerto</span><input id="crTcpPort" type="number" value="${P.port}" style="width:90px"><span>Responder con eco</span><input type="checkbox" id="crTcpEcho"${P.echo?' checked':''} style="justify-self:start"></div>
  <p><b>${COM.peerConn?tr('● conectado'):srv?tr(`el robot espera en el puerto ${srv.port}`):tr('sin conexión')}</b> ${srv?`<button class="cr-b pri" id="crTcpConn">${tr('Conectar con el robot')}</button>`:''}</p>
  <p class="cr-mut">Con TCPCreate(false, IP, puerto) el robot es cliente y se conecta a esta IP y puerto. Con TCPCreate(true, IP, puerto) el robot es servidor y espera a que pulses «Conectar con el robot».</p>
  <div class="cr-term notr" id="crTerm">${COM.peerLog.slice(-100).map(l=>`<div class="${l.d}">${l.d==='out'?'robot →':'→ robot'} ${esc(l.s)}</div>`).join('')||`<span class="cr-mut">${tr('Sin mensajes.')}</span>`}</div>
  <div class="cr-row"><input id="crTcpMsg" placeholder="${tr('Mensaje para el robot')}" style="flex:1"><button class="cr-b pri" id="crTcpSend"${COM.peerConn?'':' disabled'}>Enviar</button></div>`}
 if(setPg==='coord'){const t=setTab||'users';h=tabs([['users','Sistema de coordenadas de usuario'],['tools','Sistema de coordenadas de herramienta']],t)+(t==='users'?`<p class="cr-mut">Usuario 0 = base del robot (fijo). Un sistema de usuario es un origen X, Y, Z y un giro Rx, Ry, Rz respecto a la base.</p>${frameTable('users',ST.users)}`:`<p class="cr-mut">Herramienta 0 = brida (fija). La 1 es la pinza (TCP a 145 mm). Cada punto guarda su herramienta y su sistema de usuario; el jog y GetPose usan los que se eligen en el panel de jog o con Tool(n) y User(n).</p>${frameTable('tools',ST.tools)}`)}
 if(setPg==='load')h=`<h3>Parámetros de carga</h3><div class="cr-kv"><span>Carga (kg)</span><input type="number" id="crPl" step="0.1" min="0" max="5" value="${ST.payload}" style="width:90px">${['X','Y','Z'].map((a,i)=>`<span>${tr('Centro de masas')} ${a} (mm)</span><input type="number" data-pcom="${i}" value="${ST.pcom[i]}" style="width:90px">`).join('')}</div><p class="cr-mut">Máx. 5 kg. La carga entra en el cálculo de los pares (y por tanto en la detección de colisión). La pinza simulada pesa 0,35 kg y cada cubo 0,05 kg.</p>`;
 if(setPg==='motion')h=`<h3>Parámetros por defecto de los programas</h3><p class="cr-mut">Valores con los que empieza cada ejecución; el programa los cambia con Speed, Accel, SpeedS, AccelS y CP.</p><div class="cr-kv">${[['vj','Velocidad articular Speed (%)'],['aj','Aceleración articular Accel (%)'],['vl','Velocidad lineal SpeedS (%)'],['al','Aceleración lineal AccelS (%)'],['cp','Movimiento continuo CP (%)']].map(([k,l])=>`<span>${l}</span><input type="number" min="${k==='cp'?0:1}" max="100" data-md="${k}" value="${ST.mdef[k]}" style="width:90px">`).join('')}</div>
  <h3>Datos del brazo (hoja de datos del CR5)</h3><table class="cr-tb" style="width:auto"><thead><tr><th>Articulación</th><th>Rango</th><th>Velocidad máx.</th><th>Masa del eslabón (URDF)</th></tr></thead><tbody>${LIMD.map((l,i)=>`<tr><td>J${i+1}</td><td>±${l}°</td><td>180 °/s</td><td>${UM[i].toFixed(2)} kg</td></tr>`).join('')}</tbody></table>
  <p class="cr-mut">Alcance 900 mm, carga 5 kg, repetibilidad ±0,02 mm, 25 kg. Cinemática del modelo oficial del fabricante: d1 = 147, a2 = 427, a3 = 357, d4 = 141, d5 = 116, d6 = 105 mm. En el simulador MovL va como máximo a 2000 mm/s (al 100 % de velocidad global).</p>`;
 if(setPg==='safety'){const t=setTab||'coll';h=tabs([['coll','Detección de colisión'],['brake','Freno de las articulaciones'],['inst','Instalación'],['sens','Sensibilidad'],['adv','Funciones avanzadas'],['lim','Límites articulares']],t);
  if(t==='coll')h+=`<p style="display:flex;align-items:center;gap:12px"><b>Detección de colisión</b><button class="cr-sw${ST.collOn?' on':''}" id="crCollSw" aria-pressed="${ST.collOn}" aria-label="Detección de colisión"></button></p>
   <p><b>Sensibilidad de la detección de colisión</b></p><div class="cr-lv" style="width:max-content">${[1,2,3,4,5].map(l=>`<button data-lvl="${l}" aria-pressed="${ST.coll===l}"${ST.collOn?'':' disabled'}>${tr('Nivel')} ${l}</button>`).join('')}</div><p class="cr-mut">Mayor nivel, mayor sensibilidad.</p>
   <p style="display:flex;align-items:center;gap:12px"><b>Después de una colisión</b><select id="crCollAct">${[['stop','Detener'],['pause','Pausar'],['drag','Entrar en modo arrastre'],['back','Entrar en modo retroceso']].map(([k,l])=>`<option value="${k}"${ST.collAct===k?' selected':''}>${tr(l)}</option>`).join('')}</select>${ST.collAct==='back'?` <span>${tr('Distancia de retroceso (mm)')}</span> <input type="number" min="0" max="50" id="crBackD" value="${ST.backD}" style="width:70px">`:''}</p>
   <p class="cr-mut">El controlador compara los pares de las articulaciones con los del modelo dinámico; si la diferencia (par externo) pasa del umbral del nivel, para. Aquí el par externo sale de los contactos de la pinza con la mesa y con los cubos (rigidez 50 N/mm). Umbrales con el nivel actual: ${thr().map((v,i)=>`J${i+1} ${v.toFixed(0)}`).join(' · ')} N·m. Sin detección, el robot sigue hasta chocar de verdad.</p>`;
  else if(t!=='lim')h+=secHtml(t);
  else h+=`<p>Límites articulares por software (°):</p><div class="cr-jv">${ST.soft.map((v,i)=>`<span class="notr">J${i+1} ±</span><input type="number" data-soft="${i}" min="1" max="${LIMD[i]}" value="${v}" style="width:80px">`).join('')}</div>`}
 if(setPg==='remote')h=remoteHtml();if(setPg==='fw')h=fwHtml();if(setPg==='homecal')h=homeCalHtml();if(setPg==='autoid')h=autoIdHtml();
 sc.innerHTML=h;if($('#crTerm'))$('#crTerm').scrollTop=1e9;if($('#crDash'))$('#crDash').scrollTop=1e9}
$('#crDw').addEventListener('click',e=>{if(dlgK==='alarm'){alarmClick(e);return}if(dlgK!=='set')return;const t=e.target;const st=t.closest('[data-st]');if(st){setTab=st.dataset.st;renderSetPg();return}
 if(t.dataset.lang){I18N.set(t.dataset.lang);return}
 if(t.dataset.bs==='go'){try{canMove();if(RUN.on||busyQ())throw new Error('El robot se está moviendo');enqueue(planJ(ST.home.map(v=>v*d2r)))}catch(er){log(er.message,'warn')}}
 if(t.dataset.bs==='set'){ST.home=ST.q.map(v=>+(v*r2d).toFixed(4));save();renderSetPg()}if(t.dataset.bs==='def'){ST.home=READY.slice();save();renderSetPg()}
 if(t.id==='crCubes'&&!RUN.on){dropMps();ST.held=null;ST.grip=0;ST.TDO[0]=false;ST.cubes=DEFCUBES();pzSync();save();renderPz();log('Piezas restablecidas: 3 cubos verdes')}
 if(t.id==='crReset'&&!RUN.on){if(!t.dataset.ok){t.dataset.ok=1;t.textContent=tr('Pulsa otra vez para borrar los puntos y los programas');t.classList.add('pri');return}
  ST.tools=DEFTOOLS();ST.users=DEFUSERS();ST.tool=1;ST.user=0;ST.projects=null;ST.threads=[DEFSCRIPT];ST.blocks=null;ST.blocksLua='';ST.blocksThr=[];ST.points=DEFPTS().map(fixPoint);ST.glob='';
  const t0=Date.now();ST.projects=[{name:'ejemplo_script',type:'script',threads:[DEFSCRIPT],points:DEFPTS(),glob:'',time:t0},{name:'ejemplo_bloques',type:'blocks',blocks:null,points:DEFPTS(),glob:'',time:t0+1}];pjLoad(1);BL.reload();dropMps();ST.held=null;ST.grip=0;ST.TDO[0]=false;ST.cubes=DEFCUBES();pzSync();save();log('Ejemplo restablecido');closeDlg();show('prog')}
 if(t.id==='crCollSw'){ST.collOn=!ST.collOn;ST.coll=ST.collOn?(ST.collLv||3):0;if(ST.collOn)ST.collLv=ST.coll;save();renderSetPg()}
 if(t.dataset.lvl){ST.coll=ST.collLv=+t.dataset.lvl;save();renderSetPg()}
 const fs=t.closest('[data-frset]');if(fs){const i=+fs.dataset.i;if(fs.dataset.frset==='users'){ST.users[i]=m2p(tcpT()).map(v=>+v.toFixed(3));log(`Usuario ${i} = posición actual del TCP`)}else{ST.tools[i]=[0,0,Math.round(GRIP*1000),0,0,0];log(`Herramienta ${i} = TCP de la pinza`)}
  ST.points.forEach(p=>{p.joint=null;fixPoint(p)});save();renderSetPg();renderJog()}
 if(t.id==='crTcpConn'){const c=[...COM.tcp.values()].find(c=>c.srv&&c.wait&&!c.on);if(c){c.on=true;c.wait=false;COM.peerConn=true;log(`TCP: el equipo remoto se ha conectado al puerto ${c.port}`)}renderSetPg()}
 if(t.id==='crTcpSend'){const m=$('#crTcpMsg').value;if(m)peerSend(m)}
 if(t.id==='crRmMod'){if(!remEdit){remTmp=JSON.parse(JSON.stringify(ST.remote));remEdit=true}else{ST.remote=remTmp;remEdit=false;remTmp=null;save();log('Configuración del control remoto guardada')}renderSetPg()}
 if(t.id==='crRmApply'&&remPend!=null){const R=ST.remote;R.mode=remPend;if(R.mode!=='online'&&R.mode!=='tcp'&&!ST.projects.some(p=>p.name===R.proj)){R.mode='online';log('Elige el proyecto que se ejecuta en modo remoto','warn');return}remPend=null;if(RUN.on)stopAll();log(`Control remoto: modo ${tr(MODEL[R.mode])} aplicado`,'ok');remPrev={};save();renderSetPg();renderTop();renderRun()}
 if(t.id==='crDashGo'){const v=$('#crDashIn').value.trim();if(!v)return;DASH.push({d:'out',s:v});$('#crDashIn').value='';dashRun(v).then(r=>{DASH.push({d:'in',s:r});if(DASH.length>300)DASH.splice(0,100);if(dlgK==='set'&&setPg==='remote'){renderSetPg();const i=$('#crDashIn');if(i)i.focus()}})}
 if(t.id==='crFw'){$('#crFwR').textContent=tr('Ya tienes la última versión.')}
 if(t.id==='crHc'){if(ST.en)return;if(!t.dataset.ok){t.dataset.ok=1;t.textContent=tr('Pulsa otra vez para calibrar');return}log('Calibración del origen hecha: en el simulador los encoders no tienen desfase, así que el cero no cambia','ok');$('#crHcR').textContent=tr('Calibración completada.');t.textContent=tr('Calibrar el origen');delete t.dataset.ok}
 if(t.id==='crAid')autoIdent();if(t.id==='crAidOk'&&AUTOID&&AUTOID.res){ST.payload=AUTOID.res.m;ST.pcom=AUTOID.res.c.slice();save();log('Parámetros de carga actualizados con la identificación','ok');setPg='load';openSet()}
 if(t.dataset.brk!=null&&!ST.en){const i=+t.dataset.brk;ST.sec.brake[i]=ST.sec.brake[i]?0:1;log(`Freno de J${i+1} ${ST.sec.brake[i]?'abierto':'cerrado'}`,ST.sec.brake[i]?'warn':'');save();renderSetPg()}
 if(t.dataset.adv){ST.sec.adv[t.dataset.adv]=!ST.sec.adv[t.dataset.adv];save();renderSetPg()}
 if(t.id==='crMgrOk'){if($('#crMgrPw').value==='888888'){ST.mgr=true;renderSetPg()}else log('Contraseña incorrecta','warn')}
 if(t.dataset.bus){const[k,i]=t.dataset.bus.split('.');ST.bus[k][+i]=ST.bus[k][+i]?0:1;save();renderSetPg()}});

$('#crDw').addEventListener('keydown',e=>{if(e.key==='Enter'&&e.target.id==='crTcpMsg'){e.preventDefault();$('#crTcpSend').click()}if(e.key==='Enter'&&e.target.id==='crDashIn'){e.preventDefault();$('#crDashGo').click()}});
$('#crDw').addEventListener('change',e=>{if(dlgK!=='set')return;const t=e.target;
 if(t.dataset.fr){ST[t.dataset.fr][+t.dataset.i][+t.dataset.k]=+t.value||0;ST.points.forEach(p=>{p.joint=null;fixPoint(p)});save();renderJog()}
 if(t.dataset.soft!=null){const i=+t.dataset.soft;ST.soft[i]=Math.max(1,Math.min(LIMD[i],+t.value||LIMD[i]));save();renderSetPg()}
 if(t.dataset.home!=null){ST.home[+t.dataset.home]=+t.value||0;save()}if(t.dataset.md){const k=t.dataset.md;ST.mdef[k]=Math.max(k==='cp'?0:1,Math.min(100,+t.value||0));save()}
 if(t.dataset.pcom!=null){ST.pcom[+t.dataset.pcom]=+t.value||0;save()}if(t.id==='crPl'){ST.payload=Math.max(0,Math.min(5,+t.value||0));save()}
 if(t.id==='crCollAct'){ST.collAct=t.value;save();renderSetPg()}if(t.id==='crBackD'){ST.backD=Math.max(0,Math.min(50,+t.value||0));save()}
 if(t.dataset.rk){const R=remTmp||ST.remote,[a,b]=t.dataset.rk.split('.');if(b)R[a][b]=+t.value;else R[a]=t.value}
 if(t.id==='crRmMode'){remPend=t.value;renderSetPg()}if(t.id==='crRmProj'){(remEdit?remTmp:ST.remote).proj=t.value;save()}
 if(t.dataset.sec){ST.sec[t.dataset.sec]=+t.value||0;save()}if(t.dataset.sens!=null){ST.sec.sens[+t.dataset.sens]=Math.max(1,Math.min(100,+t.value||50));save()}
 if(t.dataset.busv){const[k,i]=t.dataset.busv.split('.');ST.bus[k][+i]=k==='inF'?+t.value||0:Math.trunc(+t.value||0);save()}
if(t.id==='crIp')ST.ip=t.value.trim();
 if(t.id==='crMbIp')ST.mb.ip=t.value.trim();if(t.id==='crMbPort')ST.mb.port=+t.value||502;if(t.id==='crTcpIp')ST.tcpPeer.ip=t.value.trim();if(t.id==='crTcpPort')ST.tcpPeer.port=+t.value||6001;if(t.id==='crTcpEcho')ST.tcpPeer.echo=t.checked;save()});
/* ---- registro de alarmas y estado de la máquina ---- */
let alTab='al';
$('#crAl').onclick=()=>{dlg('<div style="display:flex;flex-direction:column;height:100%;padding:8px 16px 14px" id="crAlW"></div>','alarm');renderAlarm()};
function alarmRows(){return[...(ST.estop?[['Parada de emergencia pulsada','Parada de emergencia']]:[]),...ST.alarms.map(a=>[a,/^Detección de colisión/.test(a)?'Detección de colisión':/^Colisión/.test(a)?'Colisión':/^Error/.test(a)?'Error del programa':'Controlador'])]}
function stHtml(){const q=ST.q,qd=ST.qd||[0,0,0,0,0,0],qdd=ST.qdd||[0,0,0,0,0,0];let tau;try{tau=dyn(q,qd,qdd.map(v=>Math.max(-50,Math.min(50,v))))}catch{tau=[0,0,0,0,0,0]}const te=ST.tauExt||[0,0,0,0,0,0],T=thr();
 return`<table class="cr-tb"><thead><tr><th>Articulación</th><th>Ángulo (°)</th><th>Velocidad (°/s)</th><th>Par del modelo (N·m)</th><th>Par externo (N·m)</th><th>Corriente (A)</th><th>Tensión (V)</th><th>Temperatura (°C)</th><th>Umbral de colisión</th></tr></thead><tbody>
  ${q.map((x,i)=>{const r=ST.coll?Math.min(1,Math.abs(te[i])/T[i]):0;return`<tr><td>J${i+1}</td><td class="n">${f1(x*r2d)}</td><td class="n">${f1(qd[i]*r2d)}</td><td class="n">${f1(tau[i])}</td><td class="n">${f1(te[i])}</td><td class="n">${TH.I[i].toFixed(2)}</td><td class="n">${TH.V.toFixed(1)}</td><td class="n">${TH.T[i].toFixed(1)}</td><td>${ST.coll?`<div class="cr-bar" title="${(r*100).toFixed(0)} %"><i class="${r>0.9?'x':r>0.6?'hi':''}" style="width:${(r*100).toFixed(0)}%"></i></div>`:tr('desactivada')}</td></tr>`}).join('')}</tbody></table>
  <p>${tr('Velocidad del TCP:')} <b>${(ST.vtcp||0).toFixed(0)} mm/s</b> ${tr('· Movimientos en cola:')} <b>${QU.length+ACT.length}</b> ${tr('· Carga útil:')} <b>${ST.payload} kg</b> ${tr('· Detección de colisión:')} <b>${ST.coll?tr('nivel '+ST.coll):tr('desactivada')}</b> ${tr('· Modo del robot (RobotMode):')} <b class="notr">${robotMode()}</b></p>`}
function renderAlarm(){const w=$('#crAlW');if(!w)return;let h=`<div class="cr-stabs">${[['al','Alarma'],['st','Estado de la máquina']].map(([k,l])=>`<button data-alt="${k}" aria-pressed="${alTab===k}">${l}</button>`).join('')}</div>`;
 if(alTab==='al'){const R=alarmRows();h+=`<div class="cr-scroll"><table class="cr-tb"><thead><tr><th></th><th>ID</th><th>Nivel</th><th>Tipo</th><th>Descripción</th><th>Solución</th></tr></thead><tbody>${R.length?R.map(([m,t])=>{const id=acode(m),c=id!=null?ALC[id]:null;return`<tr><td style="color:#e02b2b">⊗</td><td class="notr">${id??'—'}</td><td class="notr">${c?c[0]:'—'}</td><td>${tr(c?c[1]:t)}</td><td style="white-space:normal">${c?`<b>${esc(tr(c[2]))}</b><br>`:''}<span class="cr-mut">${esc(tr(m))}</span></td><td style="white-space:normal">${c?esc(tr(c[3])):''}</td></tr>`}).join(''):`<tr><td colspan="6" class="cr-mut" style="text-align:center;padding:24px">${tr('No hay alarmas.')}</td></tr>`}</tbody></table></div>
  <div class="cr-row" style="justify-content:center"><button class="cr-b pri" id="crClr"${ST.alarms.length?'':' disabled'}>Borrar alarma</button></div>`}
 else h+=`<div class="cr-scroll notr" id="crAlB">${stHtml()}</div><p class="cr-mut">Pares calculados con las masas y centros de masa del URDF oficial (gravedad + aceleración de los eslabones, sin rozamiento ni inercia de los motores). Las masas del URDF suman unos 12 kg, menos que los 25 kg del robot real, así que son valores aproximados.</p><p class="cr-mut">Corriente, tensión y temperatura son estimaciones del simulador: corriente = par / constante de par (10 N·m/A en J1–J3, 6 N·m/A en J4–J6) + 0,25 A en vacío; la temperatura sigue un modelo térmico sencillo desde 25 °C.</p>`;
 w.innerHTML=h}
function alarmClick(e){const t=e.target.closest('[data-alt]');if(t){alTab=t.dataset.alt;renderAlarm();return}if(e.target.id==='crClr'){ST.alarms=[];log('Alarmas borradas');renderTop()}}
const renderMon=()=>{if(dlgK==='alarm'&&alTab==='st'){const b=$('#crAlB');if(b)b.innerHTML=stHtml()}};
/* ---- panel Control (jog) ---- */
const AXJ=['J1','J2','J3','J4','J5','J6'],AXC=['X','Y','Z','RX','RY','RZ'],STEPS=[0.1,1,5,10];
function renderJog(){const o=(n,v,l)=>Array.from({length:NT},(_,k)=>`<option value="${k}"${v===k?' selected':''}>${k}${l(k)}</option>`).join('');
 $('#crUser').innerHTML=o('u',ST.user,k=>k===0?' · '+tr('base'):'');$('#crTool').innerHTML=o('t',ST.tool,k=>k===0?' · '+tr('brida'):k===1?' · '+tr('pinza'):'');
 const st=ST.jogMode==='step';$('#crJog').innerHTML=`<div class="cr-sg"><span>Coord.</span><div class="cr-seg">${[['user','Usuario'],['tool','Herramienta']].map(([k,l])=>`<button data-jf="${k}" aria-pressed="${ST.coordFr===k}">${l}</button>`).join('')}</div>
 <span>Modo</span><div class="cr-seg">${[['jog','Jog'],['step','Paso']].map(([k,l])=>`<button data-jm="${k}" aria-pressed="${ST.jogMode===k}">${l}</button>`).join('')}</div>
 <span>Valor del paso</span><div class="cr-seg st">${STEPS.map(s=>`<button data-js="${s}" aria-pressed="${st&&ST.stepV===s}"${st?'':' disabled'}>${String(s).replace('.',',')}</button>`).join('')}</div></div>
 <div class="cr-jg"><div>${AXC.map((a,i)=>`<div class="cr-jr" style="margin-bottom:6px"><button data-jg="${i}" data-fr="c" data-d="-1" aria-label="${a} menos" class="notr">${a}-</button><output id="crJc${i}" class="notr">0</output><button data-jg="${i}" data-fr="c" data-d="1" aria-label="${a} más" class="notr">${a}+</button></div>`).join('')}</div>
 <div>${AXJ.map((a,i)=>`<div class="cr-jr" style="margin-bottom:6px"><button data-jg="${i}" data-fr="j" data-d="-1" aria-label="${a} menos" class="notr">${a}-</button><output id="crJj${i}" class="notr">0</output><button data-jg="${i}" data-fr="j" data-d="1" aria-label="${a} más" class="notr">${a}+</button></div>`).join('')}</div></div>
 <div class="cr-row"><button class="cr-b" id="crGrip">Pinza: cerrar</button><button class="cr-b pri" id="crAddPt">Añadir punto</button></div><p class="cr-mut" id="crJogHint"></p>`;liveUI()}
$('#crUser').onchange=e=>{ST.user=+e.target.value;save()};$('#crTool').onchange=e=>{ST.tool=+e.target.value;save()};
$('#crJog').addEventListener('click',e=>{const t=e.target.closest('[data-jf],[data-jm],[data-js],#crGrip,#crAddPt');if(!t)return;
 if(t.dataset.jf){ST.coordFr=t.dataset.jf;renderJog()}else if(t.dataset.jm){ST.jogMode=t.dataset.jm;renderJog()}else if(t.dataset.js!=null){ST.stepV=+t.dataset.js;renderJog()}
 else if(t.id==='crGrip'){if(RUN.on)return;gripSet(!ST.TDO[0]);save();liveUI()}else if(t.id==='crAddPt'){if(page!=='blocks'&&page!=='script')show('prog');if($('#crPtsP').hidden)$('#crPtsB').click();$('[data-pa="add"]').click()}save()});
$('#crJog').addEventListener('pointerdown',e=>{const b=e.target.closest('[data-jg]');if(!b)return;e.preventDefault();
 if(!ST.en||ST.alarms.length||ST.estop){log(ST.estop?'Parada de emergencia pulsada':ST.alarms.length?'Hay alarmas sin borrar':'Habilita el robot para moverlo','warn');return}if(RUN.on||busyQ()){log('No se puede mover con jog mientras se ejecuta un programa','warn');return}if(ST.drag){log('Sal del modo arrastre para usar el jog','warn');return}
 jog={fr:b.dataset.fr==='j'?'joint':ST.coordFr,ax:+b.dataset.jg,dir:+b.dataset.d,step:ST.jogMode==='step'?ST.stepV:0};b.classList.add('on')});
const jogUp=()=>{if(jog&&!jog.step){jog=null;save()}$$('.cr-jr button.on').forEach(b=>b.classList.remove('on'))};window.addEventListener('pointerup',jogUp);window.addEventListener('pointercancel',jogUp);
let ioSig='';
function liveUI(){renderPzL();const p=curPose(),qd=ST.q.map(v=>v*r2d);for(let i=0;i<6;i++){const a=$('#crJc'+i),b=$('#crJj'+i);if(a)a.textContent=(Math.abs(p[i])<5e-5?0:p[i]).toFixed(4)+(i<3?'':'°');if(b)b.textContent=(Math.abs(qd[i])<5e-5?0:qd[i]).toFixed(4)+'°'}
 const g=$('#crGrip');if(g)g.textContent=tr(ST.TDO[0]?'Pinza: abrir':'Pinza: cerrar');
 const h=$('#crJogHint');if(h)h.textContent=tr(ST.estop?'Parada de emergencia pulsada.':ST.alarms.length?'Borra las alarmas para mover el robot.':!ST.en?'Pulsa el botón de habilitar (arriba) para mover el robot.':RUN.on?'Programa en marcha.':ST.drag?'Modo arrastre: arrastra el brazo en la vista 3D.':'Mantén pulsado un botón para mover.');
 const sig=ST.DO.join()+ST.DI.join()+ST.DIw.join()+ST.TDO.join()+ST.TDI.join()+ST.AO.join();if(sig!==ioSig){ioSig=sig;renderIO()}
 if(page==='script'&&RUN.on)gut();renderMon();if(RUN.on&&ST.side==='gv'&&!$('#crGV').contains(document.activeElement))renderGV()}

/* ---------- v23: interfaz de lo que faltaba (procesos, Dobot+, E/S de seguridad, control remoto, ajustes) ---------- */
(()=>{const st=document.createElement('style');st.textContent=`.cr-proc{flex:1;display:flex;min-height:0}.cr-prn{width:200px;flex:none;border-right:1px solid #e3e7ed;padding:10px 0;background:#fff}.cr-prn h3{margin:4px 16px 10px;font-size:15px}
.cr-prn button{display:block;width:100%;text-align:left;border:0;background:none;padding:9px 18px;font-size:13px;color:#344154}.cr-prn button[aria-selected=true]{background:#eaf3ff;color:#1c6fd8;border-right:3px solid #2d86f0}.cr-prn button:disabled{color:#a7b0bc}
.cr-prc{flex:1;overflow:auto;padding:12px 20px;background:#fff}.cr-prc h3{font-size:14px;margin:14px 0 6px}.cr-pre{background:#f6f8fb;border:1px solid #e3e7ed;border-radius:3px;padding:8px 10px;font:12px/1.5 ui-monospace,Menlo,Consolas,monospace;white-space:pre;overflow:auto}
.cr-plug{display:flex;align-items:center;gap:10px;padding:8px 4px;border-bottom:1px solid #eef1f5}.cr-plug .ic{width:30px;height:30px;border-radius:6px;background:#eaf3ff;display:grid;place-items:center;color:#2d86f0;flex:none}.cr-plug b{display:block;font-size:13px}.cr-plug small{color:#6b7787}.cr-plug .cr-b{margin-left:auto}
.cr-eb{display:flex;gap:10px;justify-content:center;margin:10px 0}.cr-eb button{width:74px;height:74px;border-radius:50%;border:3px solid #c9d6e6;background:#f4f8fd;font-size:12px;color:#344154}.cr-eb button:active{background:#d9e9ff}
.cr-rem{display:grid;grid-template-columns:1fr 1fr;gap:4px 28px;background:#f6f8fb;border-radius:4px;padding:10px 14px}.cr-rem h4{margin:2px 0 6px;font-size:13px}.cr-rem div{display:flex;justify-content:space-between;align-items:center;gap:8px;font-size:12px;padding:2px 0}
.cr-remb{background:#fff3d6;color:#8a5a00;border:1px solid #f0d28a;border-radius:3px;padding:2px 8px;font-size:12px}.cr .cr-cl{font-style:normal;font-size:10px;background:#ffffff33;border-radius:2px;padding:0 4px;margin-left:4px}
.cr-rem select{width:120px;flex:none}.cr-rem input{flex:none}.cr-prc .cr-kv select{width:150px}.cr-conn .cr-cl{align-self:center;color:#fff;white-space:nowrap}
.cr-sio{display:grid;grid-template-columns:60px 40px 1fr;gap:6px 8px;align-items:center;margin:6px 0}.cr-sio select{width:100%}
.cr-gbar{display:flex;align-items:center;gap:8px;margin:6px 0}.cr-gbar input[type=range]{flex:1}`;root.appendChild(st)})();
/* ---- cabecera: modo de control y nivel de colisión ---- */
const MODEL={online:'En línea',io:'E/S remota',modbus:'Modbus remoto',tcp:'TCP/IP'};
function renderHdr(){const em=$('.cr-conn em');if(em)em.innerHTML=`${tr(MODEL[ST.remote.mode])}`;const u=$('.cr-conn .tx');if(u){let c=$('#crCl');if(!c){c=document.createElement('i');c.id='crCl';c.className='cr-cl';em.before(c)}c.textContent=ST.coll?tr('Colisión')+' '+ST.coll:tr('Colisión desactivada')}
 const b=$('#crRemB');if(b){b.hidden=!REM();b.textContent=tr('Modo remoto')+': '+tr(MODEL[ST.remote.mode])+' · '+tr('solo funciona la parada de emergencia')}}
/* en los modos remotos solo funciona la parada de emergencia (como en el original) */
const REMBLK='#crEn,#crGo,#crDb,#crPs,#crSp,#crStep,.cr-jr button,#crDragB,#crIniB,#crGrip,[data-pa="go"],[data-tr="go"],[data-tgo],[data-gk],[data-gact]';
for(const ev of['click','pointerdown'])root.addEventListener(ev,e=>{if(!REM())return;const t=e.target.closest(REMBLK);if(!t)return;e.stopPropagation();e.preventDefault();if(ev==='click')log('Modo remoto activo: solo funciona la parada de emergencia. Cambia el modo en Ajustes › Control remoto.','warn')},true);
/* ---- procesos: paletizado (bandejas) ---- */
let trSel=0,trShow=true;const trM=new THREE.Group();G.add(trM);const trGeo=new THREE.SphereGeometry(0.006,10,8),trMat=new THREE.MeshBasicMaterial({color:0xff8c1a}),trMat1=new THREE.MeshBasicMaterial({color:0x2d86f0});
function trMarkers(){while(trM.children.length)trM.remove(trM.children[0]);const t=ST.trays[trSel];if(!t||!trShow||page!=='proc'||!open)return;let tt;try{tt={d:t.d,P:t.P,tool:t.tool,user:t.user};const n=trayN(tt);
  for(let k=1;k<=Math.min(n,400);k++){const p=trayPt(tt,k),T=K.mul(userM(t.user),p2m(p)),m=new THREE.Mesh(trGeo,k===1?trMat1:trMat);m.position.set(...K.pos(T));trM.add(m)}}catch{}}
function newTray(){const b=curPose().map(v=>+v.toFixed(2)),o=[[0,0,0],[80,0,0],[80,80,0],[0,80,0],[0,0,80],[80,0,80],[80,80,80],[0,80,80]];let n=1;while(ST.trays.some(t=>t.name==='bandeja'+n))n++;
 ST.trays.push({name:'bandeja'+n,d:[3,2],P:o.map(d=>[b[0]+d[0],b[1]+d[1],b[2]+d[2],b[3],b[4],b[5]]),tool:ST.tool,user:ST.user});trSel=ST.trays.length-1;save()}
function renderProc(){if(page!=='proc')return;const L=ST.trays;if(trSel>=L.length)trSel=L.length-1;if(trSel<0)trSel=0;const t=L[trSel];
 let h=`<h3>Paletizado · bandejas</h3><p class="cr-mut">Una bandeja es una matriz de puntos (1, 2 o 3 dimensiones) definida por sus esquinas. Las bandejas de esta página se crean solas al ejecutar cualquier proyecto; en el programa se usan con GetTrayPoint y GetTrayTotal o con los bloques de la categoría Bandeja. También se pueden crear desde el programa con CreateTray.</p>
 <div class="cr-row"><button class="cr-b" data-tr="add">${svg(IC.add)}Nueva bandeja</button><button class="cr-b" data-tr="del"${t?'':' disabled'}>${svg(IC.del)}Borrar</button></div>
 <table class="cr-tb"><thead><tr><th>Nombre</th><th>Tipo</th><th>Dimensiones</th><th>Puntos</th></tr></thead><tbody>${L.length?L.map((x,i)=>`<tr data-trr="${i}" class="${i===trSel?'sel':''}"><td class="notr">${esc(x.name)}</td><td class="notr">${x.d.length}D</td><td class="notr">${x.d.join(' × ')}</td><td class="notr">${trayN(x)}</td></tr>`).join(''):`<tr><td colspan="4" class="cr-mut" style="text-align:center;padding:16px">${tr('Sin datos')}</td></tr>`}</tbody></table>`;
 if(t){const need=t.d.length===1?2:t.d.length===2?4:8;
  h+=`<h3>${tr('Bandeja')} <span class="notr">${esc(t.name)}</span></h3><div class="cr-kv"><span>Nombre</span><input class="notr" data-tf="name" value="${esc(t.name)}" style="width:150px"><span>Tipo</span><select data-tf="type" class="notr">${[1,2,3].map(n=>`<option value="${n}"${t.d.length===n?' selected':''}>${n}D</option>`).join('')}</select>
  <span>${tr(t.d.length===1?'Número de puntos':'Filas (dirección P1→P2)')}</span><input type="number" min="2" max="50" data-tf="d0" value="${t.d[0]}" style="width:90px">
  ${t.d.length>1?`<span>${tr('Columnas (dirección P1→P4)')}</span><input type="number" min="2" max="50" data-tf="d1" value="${t.d[1]}" style="width:90px">`:''}
  ${t.d.length>2?`<span>${tr('Capas (dirección P1→P5)')}</span><input type="number" min="2" max="50" data-tf="d2" value="${t.d[2]}" style="width:90px">`:''}
  <span>${tr('Usuario / herramienta')}</span><span class="notr">${t.user} / ${t.tool}</span></div>
  <p class="cr-mut">${tr(t.d.length===1?'P1 = primer punto, P2 = último.':t.d.length===2?'P1 = primera esquina, P2 = final de la primera fila, P3 = esquina opuesta, P4 = final de la primera columna.':'P1–P4 = esquinas de la capa de abajo (en el mismo orden que en 2D), P5–P8 = las mismas esquinas en la capa de arriba.')} ${tr('La orientación de todos los puntos es la de P1.')}</p>
  <table class="cr-tb" style="width:auto"><thead><tr><th></th>${AXP.map(a=>`<th>${a}</th>`).join('')}<th></th></tr></thead><tbody>${t.P.slice(0,need).map((p,i)=>`<tr><td class="notr">P${i+1}</td>${p.map((v,k)=>`<td><input type="number" step="0.1" data-tp="${i}" data-k="${k}" value="${(+v).toFixed(2)}" style="width:76px"></td>`).join('')}<td style="white-space:nowrap"><button class="cr-b" data-tset="${i}">${tr('Posición actual')}</button> <button class="cr-b" data-tgo="${i}">${tr('Ir')}</button></td></tr>`).join('')}</tbody></table>
  <div class="cr-row"><span>${tr('Comprobar el punto')}</span><input type="number" min="1" max="${trayN(t)}" id="crTrK" value="1" style="width:70px"><span class="cr-mut notr">/ ${trayN(t)}</span><button class="cr-b pri" data-tr="go">${tr('Ir al punto (MovJ)')}</button><label class="cr-mut"><input type="checkbox" id="crTrShow"${trShow?' checked':''}> ${tr('Mostrar los puntos en 3D')}</label></div>
  <div class="cr-pre notr">-- ${esc(tr('Ejemplo de uso en un script'))}\nfor i = 1, GetTrayTotal("${esc(t.name)}") do\n  local P = GetTrayPoint("${esc(t.name)}", i)\n  Go(RP(P, {0, 0, 50}))\n  Move(P)\n  -- ${esc(tr('coger o dejar la pieza'))}\n  Move(RP(P, {0, 0, 50}))\nend</div>`}
 $('#crProc').innerHTML=h;trMarkers()}
const trGo=p=>{try{canMove();if(RUN.on||busyQ())throw new Error('El robot se está moviendo');const t=ST.trays[trSel];const q=ik(flangeOf({pose:p,tool:t.tool,user:t.user}),ST.q);if(!q)throw new Error('el punto no es alcanzable');enqueue(planJ(q))}catch(e){log(e.message,'warn')}};
$('#crProc').addEventListener('click',e=>{const t=ST.trays[trSel],b=e.target.closest('button,[data-trr]');if(!b)return;
 if(b.dataset.trr!=null){trSel=+b.dataset.trr;renderProc();return}const a=b.dataset.tr;
 if(a==='add'){newTray();renderProc();return}if(a==='del'&&t){ST.trays.splice(trSel,1);trSel=Math.max(0,trSel-1);save();renderProc();return}
 if(a==='go'&&t){const k=+$('#crTrK').value||1;try{trGo(trayPt({d:t.d,P:t.P},k))}catch(er){log(er.message,'warn')}return}
 if(b.dataset.tset!=null&&t){const i=+b.dataset.tset;t.P[i]=curPose(t.tool,t.user).map(v=>+v.toFixed(3));if(i===0){t.tool=ST.tool;t.user=ST.user;t.P[0]=curPose().map(v=>+v.toFixed(3))}save();renderProc();return}
 if(b.dataset.tgo!=null&&t)trGo(t.P[+b.dataset.tgo])});
$('#crProc').addEventListener('change',e=>{const t=ST.trays[trSel],x=e.target;if(x.id==='crTrShow'){trShow=x.checked;trMarkers();return}if(!t)return;const f=x.dataset.tf;
 if(f==='name'){const v=x.value.trim();if(!v||/^\d+$/.test(v)||ST.trays.some((o,i)=>i!==trSel&&o.name===v)){log('Nombre de bandeja no válido','warn')}else t.name=v}
 if(f==='type'){const n=+x.value;t.d=[t.d[0]||3,t.d[1]||2,t.d[2]||2].slice(0,n).map(v=>Math.max(2,v))}
 if(f&&/^d\d$/.test(f))t.d[+f[1]]=Math.max(2,Math.min(50,Math.round(+x.value)||2));
 if(x.dataset.tp!=null)t.P[+x.dataset.tp][+x.dataset.k]=+x.value||0;save();renderProc()});
/* ---- panel Dobot+: complemento de pinza eléctrica (genérica) y botones del extremo ---- */
let plusAdd=false;const GACT=[['none','Ninguna'],['open','Abrir la pinza'],['close','Cerrar la pinza'],['toggle','Abrir / cerrar la pinza'],['point','Añadir un punto']];
function renderPlus(){if(!open||ST.side!=='plus'||!ST.sideOn)return;let h='';
 if(plusAdd||!ST.plug.grip){h=`${ST.plug.grip?`<button class="cr-b" data-pl="back">‹ ${tr('Volver')}</button>`:''}<h4 style="margin:8px 0">Añadir complementos</h4>
  <div class="cr-plug"><span class="ic">${svg('<path d="M7 3v7l3 3v8M17 3v7l-3 3v8M7 10h10" fill="none" stroke="currentColor" stroke-width="2"/>')}</span><div><b>Pinza eléctrica (genérica)</b><small>Pinza de dos dedos con posición, fuerza y velocidad</small></div><button class="cr-b${ST.plug.grip?'':' pri'}" data-pl="grip">${tr(ST.plug.grip?'Desinstalar':'Instalar')}</button></div>
  <p class="cr-mut">En el software original aquí se instalan los complementos de los fabricantes de pinzas, sensores y procesos. El simulador trae solo un complemento de pinza genérico, sin marcas.</p>`}
 else{h=`<div class="cr-row" style="justify-content:space-between"><b>Pinza eléctrica (genérica)</b><button class="cr-b" data-pl="add">${svg(IC.add)}Añadir complementos</button></div>
  <p>${tr('Estado')}: <b>${tr(ST.ginit?(ST.held?'objeto agarrado':'inicializada'):'sin inicializar')}</b></p>
  <div class="cr-row"><button class="cr-b pri" data-gact="init">Inicializar</button><button class="cr-b" data-gact="open">Abrir</button><button class="cr-b" data-gact="close">Cerrar</button></div>
  <div class="cr-gbar"><span style="width:90px">${tr('Posición')}</span><input type="range" min="0" max="1000" id="crGp" value="${ST.gpos}"><b class="notr" style="width:40px">${ST.gpos}</b></div>
  <div class="cr-gbar"><span style="width:90px">${tr('Fuerza (%)')}</span><input type="range" min="20" max="100" id="crGf" value="${ST.gforce}"><b class="notr" style="width:40px">${ST.gforce}</b></div>
  <div class="cr-gbar"><span style="width:90px">${tr('Velocidad (%)')}</span><input type="range" min="1" max="100" id="crGs" value="${ST.gspeed}"><b class="notr" style="width:40px">${ST.gspeed}</b></div>
  <p class="cr-mut">1000 = abierta, 0 = cerrada. En el programa: GripperInit(), GripperMove(pos, fuerza, velocidad), GripperOpen(), GripperClose(), GripperState() o los bloques de la categoría «Pinza (Dobot+)».</p>
  <h4 style="margin:12px 0 4px">Botones del extremo</h4><p class="cr-mut">Los dos botones del extremo del brazo ejecutan la acción que se elija aquí.</p>
  <div class="cr-kv" style="grid-template-columns:120px 1fr"><span>${tr('Complemento')}</span><span>${tr('Pinza eléctrica (genérica)')}</span>${[0,1].map(i=>`<span>${tr('Botón')} ${i+1}</span><select data-gk="${i}">${GACT.map(([k,l])=>`<option value="${k}"${ST.keys[i]===k?' selected':''}>${tr(l)}</option>`).join('')}</select>`).join('')}</div>
  <div class="cr-eb"><button data-gkb="0">${tr('Botón')} 1</button><button data-gkb="1">${tr('Botón')} 2</button></div>`}
 $('#crPlus').innerHTML=h}
function gAct(a){if(a==='none')return;if(a==='point'){if($('#crPtsP').hidden&&(page==='blocks'||page==='script'))$('#crPtsB').click();const b=$('[data-pa="add"]');if(b)b.click();return}
 if(RUN.on){log('Hay un programa en marcha','warn');return}if(!ST.ginit){log('La pinza no está inicializada','warn');return}gripMove(a==='open'?1000:a==='close'?0:(ST.gpos>500?0:1000));renderPlus()}
$('#crPlus').addEventListener('click',e=>{const b=e.target.closest('button');if(!b)return;const p=b.dataset.pl;
 if(p==='grip'){ST.plug.grip=!ST.plug.grip;if(!ST.plug.grip)ST.ginit=false;plusAdd=false;log(ST.plug.grip?'Complemento instalado: pinza eléctrica':'Complemento desinstalado');save();BL.tb();renderPlus();return}
 if(p==='add'){plusAdd=true;renderPlus();return}if(p==='back'){plusAdd=false;renderPlus();return}
 const g=b.dataset.gact;if(g){if(RUN.on){log('Hay un programa en marcha','warn');return}if(g==='init'){ST.ginit=true;gripMove(1000);log('Pinza inicializada')}else gAct(g);renderPlus();return}
 if(b.dataset.gkb!=null)gAct(ST.keys[+b.dataset.gkb])});
$('#crPlus').addEventListener('change',e=>{const x=e.target;if(x.dataset.gk!=null){ST.keys[+x.dataset.gk]=x.value;save();return}
 if(x.id==='crGp'){if(!ST.ginit||RUN.on){log(RUN.on?'Hay un programa en marcha':'La pinza no está inicializada','warn');renderPlus();return}gripMove(+x.value)}if(x.id==='crGf')ST.gforce=+x.value;if(x.id==='crGs')ST.gspeed=+x.value;save();renderPlus()});
/* ---- E/S de seguridad (pestaña del panel E/S) ---- */
let sioMod=false;
function safeHtml(){return`<div class="cr-row" style="justify-content:space-between"><b>Entradas</b><button class="cr-b${sioMod?' pri':''}" data-sio="mod">${tr(sioMod?'Guardar':'Modificar')}</button></div>
 <div class="cr-sio">${SIN.map((n,i)=>`<span class="notr">${n}</span><button class="cr-dot${siVal(i)?' on':''}${SAF.wired.has(i)?' w':''}" data-si="${i}" title="${tr(SAF.wired.has(i)?'Llega por el cableado de la célula':'Haz clic para abrir o cerrar el contacto (simulación)')}"></button><select data-sif="${i}"${sioMod?'':' disabled'}>${SIF.map(([k,l])=>`<option value="${k}"${ST.siFn[i]===k?' selected':''}>${tr(l)}</option>`).join('')}</select>`).join('')}</div>
 <div class="cr-sh">Salidas</div><div class="cr-sio">${SON.map((n,i)=>`<span class="notr">${n}</span><span class="cr-dot${soVal(i)?' on':''}"></span><select data-sof="${i}"${sioMod?'':' disabled'}>${SOF.map(([k,l])=>`<option value="${k}"${ST.soFn[i]===k?' selected':''}>${tr(l)}</option>`).join('')}</select>`).join('')}</div>
 <p class="cr-mut">Parada de emergencia y parada de protección: contacto normalmente cerrado (actúan con la entrada en OFF). Modo reducido: actúa con la entrada en ON y limita la velocidad al ${REDSPD} %. Si hay una entrada de rearme, la parada de protección se rearma con su flanco de subida; si no, se rearma sola al cerrar el contacto.</p>
 <p class="cr-mut">En Instalación › Escena › Cableado de E/S de la célula aparecen como «CR5 · SI_02»… y «CR5 · SO_03»…, por ejemplo para unir el escáner láser con la parada de protección.</p>
 <p class="cr-mut">${tr('Estado:')} ${[SAF.ues&&tr('parada de emergencia del usuario'),SAF.ps&&tr('parada de protección'),SAF.red&&tr('modo reducido')].filter(Boolean).join(' · ')||tr('normal')}</p>`}
$('#crIO').addEventListener('click',e=>{const b=e.target.closest('[data-si],[data-sio]');if(!b)return;e.stopImmediatePropagation();if(b.dataset.sio){sioMod=!sioMod;if(!sioMod)save();renderIO();return}const i=+b.dataset.si;if(SAF.wired.has(i))return;ST.SI[i]=ST.SI[i]?0:1;save();renderIO()},true);
$('#crIO').addEventListener('change',e=>{const x=e.target;if(x.dataset.sif!=null){ST.siFn[+x.dataset.sif]=x.value;save();renderIO()}if(x.dataset.sof!=null){ST.soFn[+x.dataset.sof]=x.value;save();renderIO()}});
/* ---- ajustes: control remoto con la consola Dashboard ---- */
let remEdit=false,remTmp=null,remPend=null;
function remoteHtml(){const R=remEdit?remTmp:ST.remote,mode=remPend??ST.remote.mode,io=mode==='io',mb=mode==='modbus',dis=remEdit?'':' disabled';
 const sel=(k,v,isIn)=>io?`<select data-rk="${isIn?'io':'ioOut'}.${k}"${dis}><option value="0"${v?'':' selected'}>${tr('Reservado')}</option>${Array.from({length:16},(_,i)=>`<option value="${i+1}"${v===i+1?' selected':''}>${isIn?'DI':'DO'}_${String(i+1).padStart(2,'0')}</option>`).join('')}</select>`
  :`<input type="number" min="-1" max="15" data-rk="${isIn?'mb':'mbOut'}.${k}" value="${v}" style="width:60px"${dis}>`;
 let h=`<h3>Control remoto</h3><div class="cr-kv"><span>Modo actual</span><select id="crRmMode">${Object.entries(MODEL).map(([k,l])=>`<option value="${k}"${mode===k?' selected':''}>${tr(l)}</option>`).join('')}</select>
  ${io||mb?`<span>Proyecto que se ejecuta</span><select id="crRmProj" class="notr"><option value=""></option>${ST.projects.map(p=>`<option${p.name===R.proj?' selected':''}>${esc(p.name)}</option>`).join('')}</select>`:''}</div>`;
 if(io||mb){h+=`<div class="cr-row" style="justify-content:space-between"><b>${tr(io?'Configuración de E/S':'Configuración de Modbus')}</b><button class="cr-b${remEdit?' pri':''}" id="crRmMod">${tr(remEdit?'Guardar':'Modificar')}</button></div>
  <div class="cr-rem"><div style="display:block"><h4>${tr(io?'Configuración de DI':'Direcciones de bobinas (esclavo propio)')}</h4>${RDI.map(([k,l])=>`<div><span>${tr(l)}</span>${sel(k,io?R.io[k]:R.mb[k],true)}</div>`).join('')}
   <div><span>${tr('Modo de disparo')}</span><select data-rk="trig"${dis}><option value="rise"${R.trig!=='fall'?' selected':''}>${tr('Flanco de subida')}</option><option value="fall"${R.trig==='fall'?' selected':''}>${tr('Flanco de bajada')}</option></select></div></div>
   <div style="display:block"><h4>${tr(io?'Configuración de DO':'Direcciones de entradas discretas (esclavo propio)')}</h4>${RDO.map(([k,l])=>`<div><span>${tr(l)}</span>${sel(k,io?R.ioOut[k]:R.mbOut[k],false)}</div>`).join('')}</div></div>
  <p class="cr-mut">${tr(io?'Las entradas pueden venir del cableado de la célula (botones, robots UR) o forzarse en el panel E/S. «Parada» detiene el programa y deshabilita el robot.':'El maestro Modbus escribe las bobinas del esclavo propio del controlador (127.0.0.1:502) y lee el estado en sus entradas discretas. En el simulador puedes hacer de maestro desde el panel Modbus (equipo «Esclavo propio»). -1 = reservado.')}</p>`}
 if(mode==='tcp')h+=`<p class="cr-mut">En el robot real un PC o un PLC abre una conexión TCP con el puerto 29999 (Dashboard) y envía órdenes de texto; cada respuesta tiene la forma «ErrorID,{valores},Orden(...);». Aquí puedes escribir esas mismas órdenes.</p>
  <div class="cr-term notr" id="crDash">${DASH.slice(-120).map(l=>`<div class="${l.d}">${l.d==='out'?'→':'←'} ${esc(l.s)}</div>`).join('')||`<span class="cr-mut">EnableRobot() · GetPose() · MovJ(-400,0,250,180,0,90) · RobotMode() · DO(1,1) · RunScript(ejemplo_script)</span>`}</div>
  <div class="cr-row"><input id="crDashIn" class="notr" placeholder="EnableRobot()" style="flex:1"><button class="cr-b pri" id="crDashGo">Enviar</button></div>
  <p class="cr-mut">${tr('Órdenes disponibles')}: <span class="notr">EnableRobot, DisableRobot, ClearError, ResetRobot, Stop, PowerOn, RunScript, Pause, Continue, EmergencyStop, RobotMode, GetPose, GetAngle, GetErrorID, SpeedFactor, User, Tool, SetPayload, AccJ, AccL, VelJ, VelL, CP, SetCollisionLevel, DO, DOInstant, GetDO, ToolDO, GetToolDO, AO, GetAO, DI, ToolDI, AI, ToolAI, MovJ, MovL, JointMovJ, Arc, Circle, RelMovJUser, RelMovLUser, RelMovJTool, RelMovLTool, RelJointMovJ, Sync, PositiveKin, InverseKin, StartDrag, StopDrag, GetInputBool…</span></p>`;
 if(mode==='online')h+=`<p class="cr-mut">${tr('Modo por defecto: el robot se maneja desde este entorno.')}</p>`;
 h+=`<div class="cr-row" style="justify-content:flex-end"><button class="cr-b pri" id="crRmApply"${remEdit||remPend==null||remPend===ST.remote.mode?' disabled':''}>Aplicar</button></div><p class="cr-mut">Estado: <b>${tr(MODEL[ST.remote.mode])}</b>${REM()?' · '+tr('solo funciona la parada de emergencia'):''}</p>`;return h}
function busHtml(){const B=ST.bus,bits=(k,w)=>`<div class="cr-io2">${B[k].map((v,i)=>`<div><span class="notr">${i}</span><button class="cr-dot${v?' on':''}" ${w?`data-bus="${k}.${i}"`:'disabled'}></button></div>`).join('')}</div>`,
  nums=(k,w)=>`<div class="cr-io2">${B[k].map((v,i)=>`<div><span class="notr">${i}</span>${w?`<input type="number" step="${k==='inF'?'0.01':'1'}" data-busv="${k}.${i}" value="${v}" style="width:80px">`:`<b class="notr">${k==='outF'?(+v).toFixed(3):v}</b>`}</div>`).join('')}</div>`;
 return`<p class="cr-mut">El controlador real puede ser esclavo PROFINET o EtherNet/IP: el PLC escribe las entradas y lee las salidas. El programa las usa con GetInputBool/Int/Float, GetOutputBool/Int/Float y SetOutputBool/Int/Float (o con los bloques de la categoría Bus). Aquí tú haces de PLC: cambia las entradas y mira las salidas. No está unido al puente PLCSIM de los UR.</p>
 <div class="cr-sh">Entradas bool (0–63) · PLC → robot</div>${bits('inB',1)}<div class="cr-sh">Entradas int (0–23)</div>${nums('inI',1)}<div class="cr-sh">Entradas float (0–23)</div>${nums('inF',1)}
 <div class="cr-sh">Salidas bool (0–63) · robot → PLC</div>${bits('outB',0)}<div class="cr-sh">Salidas int (0–23)</div>${nums('outI',0)}<div class="cr-sh">Salidas float (0–23)</div>${nums('outF',0)}`}
/* ---- ajustes: firmware, calibración del origen e identificación automática ---- */
function fwHtml(){return`<h3>Actualización de firmware</h3><div class="cr-kv"><span>${tr('Controlador')}</span><b>${tr('Controlador virtual CR5')}</b><span>${tr('Versión')}</span><b>${tr('simulador CR5')} v37 · V3 (CC162)</b><span>${tr('Servos')}</span><b>${tr('simulados')}</b></div>
 <div class="cr-row"><button class="cr-b pri" id="crFw">Buscar actualizaciones</button></div><p class="cr-mut" id="crFwR"></p><p class="cr-mut">En el robot real se carga aquí el paquete de firmware del fabricante. El simulador no tiene firmware que actualizar.</p>`}
function homeCalHtml(){return`<h3>Calibración del origen</h3><p>${tr('Sirve para volver a fijar la posición cero de las articulaciones (por ejemplo después de cambiar un motor). Hay que deshabilitar el robot y llevar cada articulación a la marca de cero.')}</p>
 <div class="cr-row"><button class="cr-b pri" id="crHc"${ST.en?' disabled':''}>Calibrar el origen</button>${ST.en?`<span class="cr-mut">${tr('Deshabilita antes el robot.')}</span>`:''}</div><p class="cr-mut" id="crHcR"></p>`}
function autoIdHtml(){const r=AUTOID&&AUTOID.res;return`<h3>Identificación automática</h3><p>${tr('Identificación de la carga: el robot mueve J5 y J6 y calcula la masa y el centro de masas de lo que lleva en la brida. Deja espacio libre alrededor de la pinza.')}</p>
 <div class="cr-row"><button class="cr-b pri" id="crAid"${AUTOID&&AUTOID.run?' disabled':''}>${tr(AUTOID&&AUTOID.run?'Identificando…':'Empezar')}</button></div>
 ${r?`<div class="cr-kv"><span>${tr('Carga (kg)')}</span><b class="notr">${r.m}</b><span>${tr('Centro de masas')} X, Y, Z (mm)</span><b class="notr">${r.c.join(', ')}</b></div><div class="cr-row"><button class="cr-b pri" id="crAidOk">${tr('Aplicar a los parámetros de carga')}</button></div>`:''}
 <p class="cr-mut">${tr('En el simulador la carga real es la pinza (0,35 kg) más el cubo que lleve (0,05 kg).')}</p>`}
/* ---- ajustes de seguridad: pestañas que faltaban ---- */
function secHtml(t){const S=ST.sec;
 if(t==='brake')return`<p class="cr-mut" style="color:#b26a00">⚠ ${tr('Para soltar el freno hay que sujetar la articulación, porque cae por su peso.')}</p><div class="cr-jv">${S.brake.map((b,i)=>`<span class="notr">J${i+1}</span><button class="cr-sw${b?' on':''}" data-brk="${i}"${ST.en?' disabled':''} aria-pressed="${!!b}"></button>`).join('')}</div>
  <p class="cr-mut">${tr(ST.en?'Solo se puede con el robot deshabilitado.':'En el simulador la articulación no cae; el freno se vuelve a cerrar al habilitar el robot.')}</p>`;
 if(t==='inst')return`<div class="cr-kv"><span>${tr('Ángulo de inclinación (°)')}</span><input type="number" step="0.1" data-sec="slope" value="${S.slope}" style="width:90px"${ST.en?' disabled':''}><span>${tr('Ángulo de giro (°)')}</span><input type="number" step="0.1" data-sec="rot" value="${S.rot}" style="width:90px"${ST.en?' disabled':''}></div>
  <p class="cr-mut">${tr('Inclinación = giro alrededor del eje X del robot; giro = alrededor del eje Z. Solo con el robot deshabilitado. En el simulador el CR5 está siempre sobre la mesa; estos valores se guardan pero no cambian la escena.')}</p>`;
 if(t==='sens')return`<p>${tr('Sensibilidad de cada articulación en modo arrastre: cuanto más baja, más resistencia.')}</p><div class="cr-jv">${S.sens.map((v,i)=>`<span class="notr">J${i+1}</span><input type="number" min="1" max="100" data-sens="${i}" value="${v}" style="width:70px">`).join('')}</div><p class="cr-mut">${tr('En el simulador el arrastre se hace con el ratón y no depende de este valor.')}</p>`;
 if(t==='adv')return`<p class="cr-mut">⚠ TrueMotion: ${tr('con la función activada la trayectoria de transición entre órdenes cartesianas es igual a cualquier velocidad.')} DynamicsOptimal: ${tr('usa el par máximo de cada articulación para limitar la aceleración.')} Compensation: ${tr('mejora la precisión del TCP con cambios grandes de orientación.')}</p>
  ${ST.mgr?`<div class="cr-kv" style="grid-template-columns:160px 1fr">${[['tm','TrueMotion'],['dyn','DynamicsOptimal'],['comp','Compensation']].map(([k,l])=>`<b class="notr">${l}</b><button class="cr-sw${S.adv[k]?' on':''}" data-adv="${k}" aria-pressed="${!!S.adv[k]}"></button>`).join('')}</div><p class="cr-mut">${tr('En el simulador estas opciones se guardan pero no cambian el movimiento.')}</p>`
  :`<p>${tr('Hace falta la contraseña de administrador (por defecto 888888).')}</p><div class="cr-row"><input type="password" id="crMgrPw" style="width:140px"><button class="cr-b pri" id="crMgrOk">${tr('Aceptar')}</button></div>`}`;return''}

/* ---------- bloques (categorías como en el software original: Evento, Control, Operador, Cadena, Personalizado, E/S, Movimiento, Modbus, TCP) ---------- */
const BL=(()=>{const CDN='https://cdn.jsdelivr.net/npm/blockly@11.2.2/';let ld=null,ws=null,lang=null,busy=false,theme=null,cur=null;
 const loadJs=u=>new Promise((res,rej)=>{const s=document.createElement('script');s.src=u;s.onload=res;s.onerror=()=>rej(new Error(u));document.head.appendChild(s)});
 const T=s=>tr(s);
 const COL={ev:'#ffbf00',ct:'#ffab19',op:'#59c059',st:'#5cb1d6',cu:'#ff8c1a',io:'#2bb3a0',mv:'#4c97ff',mb:'#9966ff',tcp:'#0fbd8c',bus:'#5b67a5',tray:'#d65cd6',grip:'#e0603a'};
 const CATS=[['Evento','ev'],['Control','ct'],['Operador','op'],['Cadena','st'],['Personalizado','cu'],['E/S','io'],['Movimiento','mv'],['Modbus','mb'],['Bus','bus'],['TCP','tcp'],['Bandeja','tray'],['Pinza (Dobot+)','grip']];
 function ptOpts(){return ST.points.length?ST.points.map(p=>[p.alias?`${p.name} (${p.alias})`:p.name,p.name]):[['P1','P1']]}
 function defs(){const B=Blockly,L=window.lua.luaGenerator,O=window.lua.Order;const ON=[[T('ON'),'ON'],[T('OFF'),'OFF']],num=(v,mn,mx)=>new B.FieldNumber(v,mn,mx),txt=v=>new B.FieldTextInput(v),vr=n=>new B.FieldVariable(n);
  const mk=(type,col,fn,gen,shape='stmt')=>{B.Blocks[type]={init(){fn(this);this.setColour(col);if(shape==='stmt'){this.setPreviousStatement(true);this.setNextStatement(true)}else if(shape==='hat'){this.setNextStatement(true);this.hat='cap'}else this.setOutput(true,shape)}};L.forBlock[type]=gen};
  const V=b=>L.getVariableName(b.getFieldValue('V')),S=s=>JSON.stringify(String(s));
  const MV=COL.mv,IOC=COL.io,CT=COL.ct,EV=COL.ev,MB=COL.mb,TC=COL.tcp,nOpts=n=>Array.from({length:n},(_,i)=>[String(i+1),String(i+1)]);
  /* Evento */
  mk('cr_start',EV,b=>b.appendDummyInput().appendField(T('Iniciar')),()=>'','hat');
  mk('cr_thread',EV,b=>{b.appendDummyInput().appendField(T('Inicio de subhilo'));b.setTooltip(T('Se ejecuta a la vez que el programa principal. No puede mover el robot; sirve para E/S, cálculos y comunicación.'))},()=>'','hat');
  /* Control */
  mk('cr_sleep',CT,b=>b.appendDummyInput().appendField(T('esperar')).appendField(num(1000,0),'MS').appendField('ms'),b=>`Sleep(${+b.getFieldValue('MS')})\n`);
  mk('cr_wait_until',CT,b=>{b.appendValueInput('C').setCheck('Boolean').appendField(T('esperar hasta'));b.setInputsInline(true)},b=>`Sync()\nrepeat\n  Sleep(10)\nuntil ${L.valueToCode(b,'C',O.NONE)||'false'}\n`);
  mk('cr_forever',CT,b=>{b.appendDummyInput().appendField(T('repetir siempre'));b.appendStatementInput('DO');b.setNextStatement(false)},b=>`while true do\n${L.statementToCode(b,'DO')}end\n`);
  B.Blocks.cr_forever.init=(f=>function(){f.call(this);this.setNextStatement(false)})(B.Blocks.cr_forever.init);
  mk('cr_pause',CT,b=>b.appendDummyInput().appendField(T('pausar el programa')),()=>'Pause()\n');
  /* Cadena */
  mk('cr_log',COL.st,b=>{b.appendValueInput('X').appendField(T('escribir en el registro'));b.setInputsInline(true)},b=>`print(${L.valueToCode(b,'X',O.NONE)||'""'})\n`);
  /* E/S */
  mk('cr_do',IOC,b=>b.appendDummyInput().appendField(T('poner la salida digital')).appendField('DO').appendField(new B.FieldDropdown(nOpts(16)),'N').appendField(new B.FieldDropdown(ON),'V'),b=>`DO(${b.getFieldValue('N')}, ${b.getFieldValue('V')})\n`);
  mk('cr_dox',IOC,b=>b.appendDummyInput().appendField(T('poner la salida digital al momento')).appendField('DO').appendField(new B.FieldDropdown(nOpts(16)),'N').appendField(new B.FieldDropdown(ON),'V'),b=>`DOExecute(${b.getFieldValue('N')}, ${b.getFieldValue('V')})\n`);
  mk('cr_di',IOC,b=>b.appendDummyInput().appendField('DI').appendField(new B.FieldDropdown(nOpts(16)),'N').appendField('=').appendField(new B.FieldDropdown(ON),'V'),b=>[`DI(${b.getFieldValue('N')}) == ${b.getFieldValue('V')}`,O.RELATIONAL],'Boolean');
  mk('cr_wait_di',IOC,b=>b.appendDummyInput().appendField(T('esperar la entrada digital')).appendField('DI').appendField(new B.FieldDropdown(nOpts(16)),'N').appendField('=').appendField(new B.FieldDropdown(ON),'V'),b=>`Sync()\nWaitDI(${b.getFieldValue('N')}, ${b.getFieldValue('V')}, 10)\n`);
  mk('cr_tdo',IOC,b=>b.appendDummyInput().appendField(T('poner la salida de herramienta')).appendField('DO').appendField(new B.FieldDropdown([[T('1 (pinza)'),'1'],['2','2']]),'N').appendField(new B.FieldDropdown(ON),'V'),b=>`ToolDO(${b.getFieldValue('N')}, ${b.getFieldValue('V')})\n`);
  mk('cr_grip',IOC,b=>b.appendDummyInput().appendField(T('Pinza')).appendField(new B.FieldDropdown([[T('cerrar'),'ON'],[T('abrir'),'OFF']]),'V'),b=>`Sync()\nToolDO(1, ${b.getFieldValue('V')})\nWait(300)\n`);
  mk('cr_tdi',IOC,b=>b.appendDummyInput().appendField(T('entrada de herramienta')).appendField('DI').appendField(new B.FieldDropdown(nOpts(2)),'N').appendField('=').appendField(new B.FieldDropdown(ON),'V'),b=>[`ToolDI(${b.getFieldValue('N')}) == ${b.getFieldValue('V')}`,O.RELATIONAL],'Boolean');
  mk('cr_ai',IOC,b=>b.appendDummyInput().appendField(T('entrada analógica')).appendField('AI').appendField(new B.FieldDropdown(nOpts(2)),'N'),b=>[`AI(${b.getFieldValue('N')})`,O.HIGH],'Number');
  mk('cr_ao',IOC,b=>{b.appendValueInput('X').setCheck('Number').appendField(T('poner la salida analógica')).appendField('AO').appendField(new B.FieldDropdown(nOpts(2)),'N');b.setInputsInline(true)},b=>`AO(${b.getFieldValue('N')}, ${L.valueToCode(b,'X',O.NONE)||0})\n`);
  /* Movimiento */
  for(const k of['MovJ','MovL']){mk('cr_'+k.toLowerCase(),MV,b=>{b.appendDummyInput().appendField(k).appendField(T('al punto')).appendField(new B.FieldDropdown(ptOpts),'P');b.setTooltip(T(k==='MovJ'?'Movimiento articular hasta el punto':'Movimiento lineal hasta el punto'))},b=>`${k==='MovJ'?'Go':'Move'}(${b.getFieldValue('P')})\n`);
   mk('cr_'+k.toLowerCase()+'_off',MV,b=>{b.appendDummyInput().appendField(k).appendField(T('al punto')).appendField(new B.FieldDropdown(ptOpts),'P').appendField(T('desplazado')).appendField('X').appendField(num(0),'X').appendField('Y').appendField(num(0),'Y').appendField('Z').appendField(num(0),'Z').appendField('mm');b.setTooltip(T('Punto desplazado en el sistema de usuario (RP)'))},
    b=>`${k==='MovJ'?'Go':'Move'}(RP(${b.getFieldValue('P')}, {${+b.getFieldValue('X')}, ${+b.getFieldValue('Y')}, ${+b.getFieldValue('Z')}}))\n`)}
  mk('cr_arc',MV,b=>b.appendDummyInput().appendField('Arc3').appendField(T('pasando por')).appendField(new B.FieldDropdown(ptOpts),'P1').appendField(T('hasta')).appendField(new B.FieldDropdown(ptOpts),'P2'),b=>`Arc3(${b.getFieldValue('P1')}, ${b.getFieldValue('P2')})\n`);
  mk('cr_circle',MV,b=>b.appendDummyInput().appendField('Circle3').appendField(T('pasando por')).appendField(new B.FieldDropdown(ptOpts),'P1').appendField(T('y')).appendField(new B.FieldDropdown(ptOpts),'P2').appendField(T('vueltas')).appendField(num(1,1,999),'N'),b=>`Circle3(${b.getFieldValue('P1')}, ${b.getFieldValue('P2')}, ${+b.getFieldValue('N')})\n`);
  mk('cr_rel',MV,b=>b.appendDummyInput().appendField(T('desplazamiento lineal')).appendField(new B.FieldDropdown([[T('usuario'),'User'],[T('herramienta'),'Tool']]),'F').appendField('ΔX').appendField(num(0),'X').appendField('ΔY').appendField(num(0),'Y').appendField('ΔZ').appendField(num(0),'Z'),b=>b.getFieldValue('F')==='Tool'?`MoveToolR({${+b.getFieldValue('X')}, ${+b.getFieldValue('Y')}, ${+b.getFieldValue('Z')}, 0, 0, 0}, ${ST.tool})\n`:`MoveR({${+b.getFieldValue('X')}, ${+b.getFieldValue('Y')}, ${+b.getFieldValue('Z')}})\n`);
  mk('cr_relj',MV,b=>{const d=b.appendDummyInput().appendField(T('desplazamiento articular'));for(let i=1;i<=6;i++)d.appendField('J'+i).appendField(num(0),'J'+i)},b=>`MoveJR({${[1,2,3,4,5,6].map(i=>+b.getFieldValue('J'+i)).join(', ')}})\n`);
  mk('cr_speed',MV,b=>b.appendDummyInput().appendField(T('velocidad global')).appendField(num(50,1,100),'N').appendField('%'),b=>`SpeedFactor(${+b.getFieldValue('N')})\n`);
  mk('cr_cp',MV,b=>b.appendDummyInput().appendField(T('movimiento continuo CP')).appendField(num(50,0,100),'N').appendField('%'),b=>`CP(${+b.getFieldValue('N')})\n`);
  mk('cr_frame',MV,b=>b.appendDummyInput().appendField(T('sistema de usuario')).appendField(num(0,0,9),'U').appendField(T('herramienta')).appendField(num(1,0,9),'T'),b=>`-- V3: sistema de usuario ${+b.getFieldValue('U')} y herramienta ${+b.getFieldValue('T')} (se eligen en el panel o con "User=n Tool=n" en cada movimiento)\n`);
  mk('cr_sync',MV,b=>{b.appendDummyInput().appendField(T('esperar a que terminen los movimientos'));b.setTooltip('Sync()')},()=>'Sync()\n');
  mk('cr_pose',MV,b=>b.appendDummyInput().appendField(T('posición actual')).appendField(new B.FieldDropdown([['X','1'],['Y','2'],['Z','3'],['Rx','4'],['Ry','5'],['Rz','6']]),'A'),b=>[`GetPose().coordinate[${b.getFieldValue('A')}]`,O.HIGH],'Number');
  mk('cr_angle',MV,b=>b.appendDummyInput().appendField(T('ángulo actual')).appendField(new B.FieldDropdown([1,2,3,4,5,6].map(i=>['J'+i,String(i)])),'A'),b=>[`GetAngle().joint[${b.getFieldValue('A')}]`,O.HIGH],'Number');
  /* Modbus */
  mk('cr_mb_create',MB,b=>b.appendDummyInput().appendField(T('crear maestro Modbus')).appendField('IP').appendField(txt('192.168.1.20'),'IP').appendField(T('puerto')).appendField(num(502,1,65535),'PT').appendField(T('esclavo')).appendField(num(1,0,247),'ID').appendField('→').appendField(vr('modbus'),'V'),
   b=>`_err, ${V(b)} = ModbusCreate(${S(b.getFieldValue('IP'))}, ${+b.getFieldValue('PT')}, ${+b.getFieldValue('ID')})\n`);
  const AR=[[T('registro de retención'),'Hold'],[T('registro de entrada'),'In'],[T('bobina'),'Coil'],[T('entrada discreta'),'Bit']],RF={Hold:'GetHoldRegs',In:'GetInRegs',Coil:'GetCoils',Bit:'GetInBits'};
  mk('cr_mb_get',MB,b=>b.appendDummyInput().appendField(T('leer')).appendField(new B.FieldDropdown(AR),'K').appendField(T('dirección')).appendField(num(0,0,4095),'A').appendField(T('de')).appendField(vr('modbus'),'V'),b=>[`${RF[b.getFieldValue('K')]}(${V(b)}, ${+b.getFieldValue('A')}, 1)[1]`,O.HIGH],'Number');
  mk('cr_mb_set',MB,b=>{b.appendValueInput('X').appendField(T('escribir')).appendField(new B.FieldDropdown([[T('registro de retención'),'Hold'],[T('bobina'),'Coil']]),'K').appendField(T('dirección')).appendField(num(0,0,4095),'A').appendField(T('de')).appendField(vr('modbus'),'V').appendField('=');b.setInputsInline(true)},
   b=>`${b.getFieldValue('K')==='Hold'?'SetHoldRegs':'SetCoils'}(${V(b)}, ${+b.getFieldValue('A')}, 1, {${L.valueToCode(b,'X',O.NONE)||0}})\n`);
  mk('cr_mb_close',MB,b=>b.appendDummyInput().appendField(T('cerrar Modbus')).appendField(vr('modbus'),'V'),b=>`ModbusClose(${V(b)})\n`);
  /* TCP */
  mk('cr_tcp_create',TC,b=>b.appendDummyInput().appendField(T('crear socket')).appendField(new B.FieldDropdown([[T('cliente'),'false'],[T('servidor'),'true']]),'M').appendField('IP').appendField(txt('192.168.1.30'),'IP').appendField(T('puerto')).appendField(num(6001,1,65535),'PT').appendField('→').appendField(vr('socket'),'V'),
   b=>`_err, ${V(b)} = TCPCreate(${b.getFieldValue('M')}, ${S(b.getFieldValue('IP'))}, ${+b.getFieldValue('PT')})\n`);
  mk('cr_tcp_start',TC,b=>b.appendDummyInput().appendField(T('conectar')).appendField(vr('socket'),'V').appendField(T('tiempo máximo')).appendField(num(0,0),'TO').appendField('s'),b=>`TCPStart(${V(b)}, ${+b.getFieldValue('TO')})\n`);
  mk('cr_tcp_send',TC,b=>{b.appendValueInput('X').appendField(T('enviar por')).appendField(vr('socket'),'V');b.setInputsInline(true)},b=>`TCPWrite(${V(b)}, tostring(${L.valueToCode(b,'X',O.NONE)||'""'}))\n`);
  mk('cr_tcp_read',TC,b=>b.appendDummyInput().appendField(T('recibir de')).appendField(vr('socket'),'V').appendField(T('en la variable')).appendField(vr('mensaje'),'M').appendField(T('tiempo máximo')).appendField(num(0,0),'TO').appendField('s'),
   b=>`_err, ${L.getVariableName(b.getFieldValue('M'))} = TCPRead(${V(b)}, ${+b.getFieldValue('TO')}, "string")\n`);
  mk('cr_tcp_close',TC,b=>b.appendDummyInput().appendField(T('cerrar socket')).appendField(vr('socket'),'V'),b=>`TCPDestroy(${V(b)})\n`);
  /* Bus */
  const BT=[['bool','Bool'],['int','Int'],['float','Float']];
  mk('cr_bus_get',COL.bus,b=>b.appendDummyInput().appendField(T('leer bus')).appendField(new B.FieldDropdown([[T('entrada'),'Input'],[T('salida'),'Output']]),'D').appendField(new B.FieldDropdown(BT.map(([k,l])=>[l,l])),'K').appendField(T('dirección')).appendField(num(0,0,63),'A'),b=>[`Get${b.getFieldValue('D')}${b.getFieldValue('K')}(${+b.getFieldValue('A')})`,O.HIGH],'Number');
  mk('cr_bus_set',COL.bus,b=>{b.appendValueInput('X').appendField(T('escribir salida de bus')).appendField(new B.FieldDropdown(BT.map(([k,l])=>[l,l])),'K').appendField(T('dirección')).appendField(num(0,0,63),'A').appendField('=');b.setInputsInline(true)},b=>`SetOutput${b.getFieldValue('K')}(${+b.getFieldValue('A')}, ${L.valueToCode(b,'X',O.NONE)||0})\n`);
  /* Bandeja */
  const TR=COL.tray;
  mk('cr_tray_create',TR,b=>{b.appendDummyInput().appendField(T('crear bandeja')).appendField(txt('t1'),'N').appendField(new B.FieldDropdown([['1D','1'],['2D','2'],['3D','3']]),'D').appendField(num(3,2,50),'R').appendField('×').appendField(num(2,2,50),'C').appendField('×').appendField(num(2,2,50),'L');
   const d=b.appendDummyInput().appendField(T('esquinas'));for(let i=1;i<=8;i++)d.appendField('P'+i).appendField(new B.FieldDropdown(ptOpts),'P'+i);b.setTooltip(T('1D: P1–P2 · 2D: P1–P4 · 3D: P1–P8. Las demás esquinas no se usan.'))},
   b=>{const n=+b.getFieldValue('D'),dims=[b.getFieldValue('R'),b.getFieldValue('C'),b.getFieldValue('L')].slice(0,n).map(Number),np=n===1?2:n===2?4:8;return`CreateTray(${S(b.getFieldValue('N'))}, {${dims.join(', ')}}, {${Array.from({length:np},(_,i)=>b.getFieldValue('P'+(i+1))).join(', ')}})\n`});
  mk('cr_tray_total',TR,b=>b.appendDummyInput().appendField(T('número de puntos de la bandeja')).appendField(txt('t1'),'N'),b=>[`GetTrayTotal(${S(b.getFieldValue('N'))})`,O.HIGH],'Number');
  mk('cr_tray_move',TR,b=>{b.appendValueInput('I').setCheck('Number').appendField(new B.FieldDropdown([['MovJ','MovJ'],['MovL','MovL']]),'M').appendField(T('al punto de la bandeja')).appendField(txt('t1'),'N').appendField(T('desplazado Z')).appendField(num(0),'Z').appendField('mm').appendField(T('número'));b.setInputsInline(true)},
   b=>{const z=+b.getFieldValue('Z'),pt=`GetTrayPoint(${S(b.getFieldValue('N'))}, ${L.valueToCode(b,'I',O.NONE)||1})`;return`${b.getFieldValue('M')==='MovJ'?'Go':'Move'}(${z?`RP(${pt}, {0, 0, ${z}})`:pt})\n`});
  /* Pinza (Dobot+) */
  const GC=COL.grip;
  mk('cr_g_init',GC,b=>b.appendDummyInput().appendField(T('inicializar la pinza')),()=>'GripperInit()\n');
  mk('cr_g_move',GC,b=>b.appendDummyInput().appendField(T('mover la pinza a la posición')).appendField(num(500,0,1000),'P').appendField(T('fuerza')).appendField(num(50,20,100),'F').appendField('%').appendField(T('velocidad')).appendField(num(50,1,100),'V').appendField('%'),b=>`GripperMove(${+b.getFieldValue('P')}, ${+b.getFieldValue('F')}, ${+b.getFieldValue('V')})\n`);
  mk('cr_g_oc',GC,b=>b.appendDummyInput().appendField(T('pinza')).appendField(new B.FieldDropdown([[T('abrir'),'Open'],[T('cerrar'),'Close']]),'A'),b=>`Gripper${b.getFieldValue('A')}()\n`);
  mk('cr_g_state',GC,b=>{b.appendDummyInput().appendField(T('estado de la pinza'));b.setTooltip(T('0 = sin inicializar, 1 = en posición, 2 = objeto agarrado'))},()=>['GripperState()',O.HIGH],'Number');
  L.STATEMENT_PREFIX='HL(%1)\n';L.addReservedWords('HL,_err,Sync,CP,DOExecute,ToolDOExecute,WaitDI,Go,Move,MoveJ,Arc3,Circle3,RP,RJ,GoR,MoveR,MoveJR,GoUserR,MoveUserR,GoToolR,MoveToolR,Speed,Accel,SpeedS,AccelS,DOInstant,ToolDOInstant,Tool,User,ModbusCreate,ModbusClose,GetInBits,GetCoils,SetCoils,GetInRegs,GetHoldRegs,SetHoldRegs,TCPCreate,TCPStart,TCPRead,TCPWrite,TCPDestroy,CreateTray,GetTrayPoint,GetTrayTotal,GetInputBool,GetInputInt,GetInputFloat,GetOutputBool,GetOutputInt,GetOutputFloat,SetOutputBool,SetOutputInt,SetOutputFloat,GripperInit,GripperMove,GripperOpen,GripperClose,GripperState,SetCollisionLevel,MovJ,MovL,Arc,Circle,JointMovJ,RelMovLUser,RelMovLTool,RelJointMovJ,RelPointUser,RelPointTool,GetPose,GetAngle,DO,DI,ToolDO,ToolDI,AI,AO,Sleep,Wait,Pause,SpeedFactor,VelJ,VelL,AccJ,AccL,ON,OFF,'+ST.points.map(p=>p.name+(p.alias?','+p.alias:'')).join(','));
  const dk=c=>'#'+[1,3,5].map(i=>Math.round(parseInt(c.slice(i,i+2),16)*0.8).toString(16).padStart(2,'0')).join(''),bs=c=>({colourPrimary:c,colourSecondary:c,colourTertiary:dk(c)});
  theme=B.Theme.defineTheme('crpro',{base:B.Themes.Classic,blockStyles:{logic_blocks:bs(COL.op),math_blocks:bs(COL.op),loop_blocks:bs(COL.ct),text_blocks:bs(COL.st),variable_blocks:bs(COL.cu),variable_dynamic_blocks:bs(COL.cu),procedure_blocks:bs('#ff6680'),list_blocks:bs(COL.st)},
   componentStyles:{toolboxBackgroundColour:'#ffffff',flyoutBackgroundColour:'#f7f9fb',flyoutOpacity:1,workspaceBackgroundColour:'#ffffff'},fontStyle:{family:'"Segoe UI",system-ui,sans-serif',size:11}})}
 function toolbox(){const nb=v=>({shadow:{type:'math_number',fields:{NUM:v}}}),tb=v=>({shadow:{type:'text',fields:{TEXT:v}}}),blk=x=>typeof x==='string'?{kind:'block',type:x}:x,c=(k,b)=>{const[n,ck]=CATS.find(x=>x[1]===k);return{kind:'category',name:T(n),colour:COL[ck],contents:b.map(blk)}};
  return{kind:'categoryToolbox',contents:[c('ev',['cr_start','cr_thread']),
   c('ct',['cr_sleep','cr_wait_until',{kind:'block',type:'controls_repeat_ext',inputs:{TIMES:nb(10)}},'cr_forever','controls_if',{kind:'block',type:'controls_if',extraState:{hasElse:true}},'controls_whileUntil',{kind:'block',type:'controls_for',inputs:{FROM:nb(1),TO:nb(3),BY:nb(1)}},'controls_flow_statements','cr_pause']),
   c('op',['math_number',{kind:'block',type:'math_arithmetic',inputs:{A:nb(1),B:nb(1)}},{kind:'block',type:'math_random_int',inputs:{FROM:nb(1),TO:nb(10)}},'logic_compare','logic_operation','logic_negate','logic_boolean','math_round','math_modulo','math_single']),
   c('st',['text','text_join','text_length',{kind:'block',type:'text_print',inputs:{TEXT:tb('hola')}},'cr_log']),
   {kind:'category',name:T('Personalizado'),colour:COL.cu,custom:'CR_CUSTOM'},
   c('io',['cr_do','cr_dox','cr_di','cr_wait_di','cr_grip','cr_tdo','cr_tdi','cr_ai',{kind:'block',type:'cr_ao',inputs:{X:nb(5)}}]),
   c('mv',['cr_movj','cr_movl','cr_movj_off','cr_movl_off','cr_arc','cr_circle','cr_rel','cr_relj','cr_speed','cr_cp','cr_sync','cr_pose','cr_angle']),
   c('mb',['cr_mb_create',{kind:'block',type:'cr_mb_set',inputs:{X:nb(1)}},'cr_mb_get','cr_mb_close']),
   c('bus',[{kind:'block',type:'cr_bus_set',inputs:{X:nb(1)}},'cr_bus_get']),
   c('tcp',['cr_tcp_create','cr_tcp_start',{kind:'block',type:'cr_tcp_send',inputs:{X:tb('hola')}},'cr_tcp_read','cr_tcp_close']),
   c('tray',['cr_tray_create','cr_tray_total',{kind:'block',type:'cr_tray_move',inputs:{I:nb(1)}}]),
   ...(ST.plug.grip?[c('grip',['cr_g_init','cr_g_move','cr_g_oc','cr_g_state'])]:[])]}}
 function demo(){const s=(type,fields,next)=>({type,fields,...(next?{next:{block:next}}:{})});const chain=a=>a.reduceRight((n,b)=>({...b,...(n?{next:{block:n}}:{})}),null);
  const body=chain([s('cr_movj',{P:'P1'}),s('cr_movj_off',{P:'P2',X:0,Y:0,Z:160}),s('cr_movl_off',{P:'P2',X:0,Y:0,Z:80}),s('cr_grip',{V:'ON'}),s('cr_movl_off',{P:'P2',X:0,Y:0,Z:160}),
   s('cr_movj_off',{P:'P3',X:0,Y:0,Z:80}),s('cr_movl',{P:'P3'}),s('cr_grip',{V:'OFF'}),s('cr_movl_off',{P:'P3',X:0,Y:0,Z:80}),s('cr_movj',{P:'P1'})]);
  return{blocks:{languageVersion:0,blocks:[{type:'cr_start',x:30,y:30,next:{block:body}}]}}}
 async function load(){if(ld)return ld;ld=(async()=>{await loadJs(CDN+'blockly_compressed.js');await loadJs(CDN+'blocks_compressed.js');await loadJs(CDN+'lua_compressed.js')})();return ld}
 function dots(){try{ws.getToolbox().getToolboxItems().forEach((it,i)=>{const d=it.getDiv&&it.getDiv(),row=d&&d.querySelector('.blocklyTreeRow');if(!row||row.querySelector('.crdot'))return;const k=CATS[i];const s=document.createElement('span');s.className='crdot';s.style.background=k?COL[k[1]]:'#999';row.prepend(s)})}catch{}}
 async function inject(){const l=I18N.lang;if(lang!==l){await loadJs(CDN+`msg/${l}.js`);lang=l}const B=Blockly;defs();const st=ws?B.serialization.workspaces.save(ws):ST.blocks||demo();if(ws){ws.dispose();ws=null}$('#crBlkMsg').hidden=true;
  ws=B.inject($('#crBlk'),{toolbox:toolbox(),theme,renderer:'zelos',media:CDN+'media/',sounds:false,trashcan:true,zoom:{controls:true,wheel:true,startScale:0.75},grid:{spacing:24,length:2,colour:'#e8edf3',snap:true},move:{scrollbars:true,drag:true,wheel:false}});
  ws.registerToolboxCategoryCallback('CR_CUSTOM',w=>[...B.Variables.flyoutCategory(w),...B.Procedures.flyoutCategory(w)]);dots();
  try{B.serialization.workspaces.load(st,ws)}catch(e){log('No se pudo cargar el programa de bloques guardado: '+e.message,'warn');B.serialization.workspaces.load(demo(),ws)}
  ws.addChangeListener(ev=>{if(ev.isUiEvent||busy)return;ST.blocks=B.serialization.workspaces.save(ws);gen();save()});gen();ST.blocks=B.serialization.workspaces.save(ws);BLo.ws=ws;cur=ST.projects[ST.pj]}
 async function show(){if(busy)return;busy=true;try{await load();if(!ws||lang!==I18N.lang)await inject();if(cur!==ST.projects[ST.pj]){cur=ST.projects[ST.pj];reload()}Blockly.svgResize(ws)}catch(e){console.error('BLK',e);$('#crBlkMsg').hidden=false;$('#crBlkMsg').textContent=tr('No se pudo cargar el editor de bloques (necesita conexión a internet). Usa el script en Lua.')}finally{busy=false}}
 function gen(){if(!ws)return;const L=window.lua.luaGenerator;L.init(ws);const tops=ws.getTopBlocks(true),st=tops.filter(b=>b.type==='cr_start');let c='';
  const procs=()=>{let p='';for(const b of tops)if(b.type.startsWith('procedures_def')){const x=L.blockToCode(b);p+=Array.isArray(x)?'':x}return p};
  if(st.length){for(const b of tops)if(b.type==='cr_start'||b.type.startsWith('procedures_def')){const x=L.blockToCode(b);c+=Array.isArray(x)?'':x}c=L.finish(c)}else c=L.workspaceToCode(ws);
  const th=[];for(const b of tops)if(b.type==='cr_thread'){L.init(ws);let x=procs()+L.blockToCode(b);th.push(L.finish(x))}ST.blocksThr=th.slice(0,MAXSUB);ST.blocksLua=c}
 function reload(){if(!ws)return;cur=ST.projects[ST.pj];busy=true;try{ws.clear();Blockly.serialization.workspaces.load(ST.blocks||demo(),ws)}catch{}busy=false;gen()}
 function reset(){if(ws){busy=true;ws.clear();Blockly.serialization.workspaces.load(demo(),ws);busy=false;ST.blocks=Blockly.serialization.workspaces.save(ws);gen()}}
 const BLo={show,gen,reset,reload,tb:()=>{if(ws){try{ws.updateToolbox(toolbox());dots()}catch{}}},refreshPts:()=>{},ws:null,relang:()=>{if(ws&&page==='blocks'&&open)show()}};return BLo})();
const genLua=()=>BL.gen();
window.addEventListener('ur3lang',()=>{BL.relang();renderTop();renderJog();renderRun();if(open){renderSide();if(page==='home')renderHome();else if(page==='proc')renderProc();else renderProg()}if(dlgK==='set')renderSetPg();if(dlgK==='alarm')renderAlarm()});
window.addEventListener('resize',()=>{if(BL.ws&&open)Blockly.svgResize(BL.ws)});
/* ---------- abrir / cerrar ---------- */
function openEnv(){if(open)return;open=true;root.hidden=false;CG.updateMatrixWorld(true);orb.tg.copy(tgW());applyCam3();renderTop();renderJog();renderSide();renderLog();show(logs.length?(page==='home'?'home':'prog'):'home');if(!logs.length)log('Entorno del CR5 listo. Habilita el robot (botón de arriba a la derecha), abre un proyecto y pulsa «Ejecutar».')}
function close(){open=false;root.hidden=true;$('#crMenu').hidden=true;closeDlg()}
function hit(e,cam,el){const b=el.getBoundingClientRect(),rc=new THREE.Raycaster();rc.setFromCamera(new THREE.Vector2((e.clientX-b.left)/b.width*2-1,-(e.clientY-b.top)/b.height*2+1),cam);return rc.intersectObjects(hitObjs(),true)[0]||null}
draw();renderTop();renderJog();
const SNAPK=['q','en','estop','grip','gw','held','cubes','DO','TDO','DI','alarms'];
function salaSnap(){const o={};for(const k of SNAPK)o[k]=ST[k];return JSON.parse(JSON.stringify(o))}
function salaApply(o){if(!o||!Array.isArray(o.q)||o.q.length!==6)return;for(const k of SNAPK)if(k in o)ST[k]=o[k];pzSync()}
return{salaSnap,salaApply,heldM,baseW,gripSet,tick,open:openEnv,close,hit,src,dst,val,clearIn,setIn,DSP,get isOpen(){return open},ST,RUN,fk,ik,m2p,p2m,curPose,runProg,stopAll,LUA,BL,show,COM,get QN(){return QU.length+ACT.length},setDrag,dyn,thr,TRAYS,dashRun,SAF,TH,acode,robotMode,openSet,get BACK(){return BACK},CG,BASE,pzPut,pzRandom,pzDel,renderPz,v4to3,armOri,settle,pieceAt}})();
if(CR5&&window.UR3SIM){window.CR5=CR5;window.UR3SIM.CR5=CR5;if(window.UR3SIM.renderRSel)window.UR3SIM.renderRSel()}
