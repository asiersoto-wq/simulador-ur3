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
const READY=[0,0,90,0,-90,0];
const DEFPTS=()=>[{name:'P1',alias:'Inicio',pose:[-400,0,250,180,0,90]},{name:'P2',alias:'A',pose:[-420,-180,20,180,0,90]},{name:'P3',alias:'B',pose:[-420,180,20,180,0,90]}];
const DEFSCRIPT=`-- Ejemplo: trasladar la torre de 3 cubos del punto A al punto B
-- (P1 = Inicio, P2 = A, P3 = B; las alturas se suman con RelPointUser)
local h = 40          -- altura de un cubo (mm)
local sobre = 80      -- aproximación por encima (mm)
MovJ(Inicio)
for i = 1, 3 do
  local zA = (3 - i) * h
  local zB = (i - 1) * h
  MovJ(RelPointUser(A, {0, 0, zA + sobre, 0, 0, 0}))
  MovL(RelPointUser(A, {0, 0, zA, 0, 0, 0}))
  ToolDO(1, ON)        -- cerrar la pinza
  Sleep(300)
  MovL(RelPointUser(A, {0, 0, zA + sobre, 0, 0, 0}))
  MovJ(RelPointUser(B, {0, 0, zB + sobre, 0, 0, 0}))
  MovL(RelPointUser(B, {0, 0, zB, 0, 0, 0}))
  ToolDO(1, OFF)       -- abrir la pinza
  Sleep(300)
  MovL(RelPointUser(B, {0, 0, zB + sobre, 0, 0, 0}))
  print("Cubo " .. i .. " colocado")
end
MovJ(Inicio)
`;
const CUBE=0.04,DEFCUBES=()=>[0,1,2].map(i=>({id:i+1,x:-0.42,y:-0.18,z:i*CUBE,a:0}));
const ST={q:READY.map(v=>v*d2r),en:false,estop:false,alarms:[],spd:30,tool:1,tz:0.145,payload:0.5,points:DEFPTS(),script:DEFSCRIPT,blocks:null,blocksLua:'',prog:'script',
 cubes:DEFCUBES(),held:null,grip:0,gw:0.07,DO:Array(16).fill(false),DI:Array(16).fill(false),DIw:Array(16).fill(false),TDO:[false,false],TDI:[false,false],jogFr:'joint',jogStep:0,vj:100,aj:100,vl:100,al:100};
const RUN={on:false,paused:false,stop:false,dbg:false,line:0,cnt:0,ty:0,prog:'script',G:null};
let mo=null,waits=[],jog=null,open=false,page='script',logs=[];
function tcpT(q=ST.q,t=ST.tool){return K.mul(fk(q)[6],K.tr(0,0,t===1?ST.tz:0))}
const curPose=()=>m2p(tcpT());
function fixPoint(p){if(!p.joint){const q=ik(K.mul(p2m(p.pose),K.inv(K.tr(0,0,(p.tool??1)===1?ST.tz:0))),READY.map(v=>v*d2r));p.joint=q?q.map(v=>v*r2d):null}p.tool=p.tool??1;p.user=0;return p}
/* ---------- guardado ---------- */
const LS='ur3sim.cr5';let svT=0;
function save(){clearTimeout(svT);svT=setTimeout(()=>{try{localStorage.setItem(LS,JSON.stringify({v:1,q:ST.q,spd:ST.spd,tool:ST.tool,tz:ST.tz,payload:ST.payload,points:ST.points,script:ST.script,blocks:ST.blocks,blocksLua:ST.blocksLua,prog:ST.prog,cubes:ST.cubes,DO:ST.DO,TDO:ST.TDO,DIm:ST.DI}))}catch{}},300)}
function load(){try{const o=JSON.parse(localStorage.getItem(LS));if(!o)return;for(const k of['q','spd','tool','tz','payload','points','script','blocks','blocksLua','prog','cubes','DO','TDO'])if(o[k]!=null)ST[k]=o[k];if(o.DIm)ST.DI=o.DIm}catch{}}
load();ST.points.forEach(fixPoint);ST.grip=ST.TDO[0]?1:0;
/* ---------- escena 3D: mesa, brazo, pinza y cubos ---------- */
const BASE={x:0.2,y:0.86,a:-PI/2};
const M=(c,o={})=>new THREE.MeshStandardMaterial({color:c,roughness:0.5,metalness:0.08,...o});
const mW=M(0xf3f4f5,{roughness:0.38}),mJ=M(0x3c4148,{roughness:0.45}),mDk=M(0x24282d,{roughness:0.4,metalness:0.25}),mSt=M(0xa0a7ad,{metalness:0.6,roughness:0.3}),mTb=M(0xc3c9cf,{roughness:0.9,metalness:0}),mLg=M(0x8c9298),mCube=M(0x3aa55d,{roughness:0.45}),mRing=new THREE.MeshStandardMaterial({color:0x2f86c8,emissive:0x2f86c8,emissiveIntensity:0.9});
const geoC=new THREE.CylinderGeometry(1,1,1,40),Yv=new THREE.Vector3(0,1,0),va=new THREE.Vector3(),vb=new THREE.Vector3(),vd=new THREE.Vector3();
const bx=(w,d,h,m,x,y,z,par)=>{const o=new THREE.Mesh(new THREE.BoxGeometry(w,d,h),m);o.position.set(x,y,z);o.castShadow=o.receiveShadow=true;par.add(o);return o};
const TG=new THREE.Group();U.rg.add(TG);
const top=bx(1.0,0.9,0.04,mTb,0.2,1.2,-0.02,TG);top.castShadow=false;
for(const[x,y]of[[-0.27,0.78],[0.67,0.78],[-0.27,1.62],[0.67,1.62]])bx(0.05,0.05,0.72,mLg,x,y,-0.4,TG);
const G=new THREE.Group();G.position.set(BASE.x,BASE.y,0);G.rotation.z=BASE.a;U.rg.add(G);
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
const cubeM=new Map(),geoCube=new THREE.BoxGeometry(CUBE,CUBE,CUBE),edCube=new THREE.EdgesGeometry(geoCube),mEd=new THREE.LineBasicMaterial({color:0x1d5c31});
function cubeMesh(c){let m=cubeM.get(c.id);if(!m){m=new THREE.Mesh(geoCube,mCube);m.castShadow=m.receiveShadow=true;m.add(new THREE.LineSegments(edCube,mEd));G.add(m);cubeM.set(c.id,m)}return m}
const hitObjs=()=>[...LINKS.map(o=>o.m),gg,top];
let F=fk(ST.q);
function draw(){F=fk(ST.q);LINKS.forEach(o=>{const[a,b]=o.fn(F);placeCyl(o,a,b)});fl.matrix.set(...F[6]);fl.matrixWorldNeedsUpdate=true;tcpAx.position.z=ST.tz;
 const w=ST.held?CUBE+0.001:ST.grip?0.012:ST.gw;fing[0].position.x=-w/2-0.005;fing[1].position.x=w/2+0.005;
 const c=ST.alarms.length||ST.estop?0xe0393e:RUN.on&&!RUN.paused?0x2fbf6a:ST.en?0x35c46e:0x2f86c8;mRing.color.setHex(c);mRing.emissive.setHex(c);mRing.emissiveIntensity=RUN.on&&!RUN.paused?0.6+0.4*Math.sin(performance.now()/180):0.9;
 for(const c2 of ST.cubes){const m=cubeMesh(c2);if(ST.held&&ST.held.id===c2.id){m.matrixAutoUpdate=false;m.matrix.set(...K.mul(F[6],ST.held.rel));m.matrixWorldNeedsUpdate=true}else{m.matrixAutoUpdate=true;m.position.set(c2.x,c2.y,c2.z+CUBE/2);m.rotation.set(0,0,c2.a)}}}
/* colisiones: eslabones o pinza contra la mesa (la base está sobre el tablero, z = 0) */
function colChk(q){const F2=fk(q),f=F2[6],ap=v=>[f[0]*v[0]+f[1]*v[1]+f[2]*v[2]+f[3],f[4]*v[0]+f[5]*v[1]+f[6]*v[2]+f[7],f[8]*v[0]+f[9]*v[1]+f[10]*v[2]+f[11]];let d=1,m='';
 const t=(v,msg)=>{if(v<d){d=v;m=msg}};
 for(let i=2;i<=6;i++)t(F2[i][11]-0.04,'el brazo choca con la mesa');
 for(const v of[[0.03,0,0.16],[-0.03,0,0.16],[0.04,0.025,0.08],[-0.04,-0.025,0.08]])t(ap(v)[2]+0.001,'la pinza choca con la mesa');
 if(ST.held){const T=K.mul(f,ST.held.rel);for(const c of[[1,1],[1,-1],[-1,1],[-1,-1]])t(T[8]*c[0]*CUBE/2+T[9]*c[1]*CUBE/2-T[10]*CUBE/2+T[11]+0.002,'el cubo que lleva la pinza choca con la mesa')}
 return{d,m:d<0?m:''}}
/* choca si la holgura es negativa y además empeora (así se puede salir de una posición de choque) */
function colMsg(q,from=ST.q){const c=colChk(q);if(!c.m)return'';const c0=colChk(from);return c.d<c0.d-1e-6||!c0.m?c.m:''}
/* pinza: DO de herramienta 1. Al cerrar coge el cubo que está entre los dedos; al abrir lo suelta y cae sobre la mesa o sobre otro cubo */
function gripSet(on){if(!!ST.grip===on)return;ST.grip=on?1:0;const T=tcpT(ST.q,1),p=K.pos(T);
 if(on&&!ST.held){const z=K.col(T,2);if(z[2]<-0.9){let best=null;for(const c of ST.cubes){const d=Math.hypot(c.x-p[0],c.y-p[1]),dz=Math.abs(c.z+CUBE/2-p[2]);if(d<0.015&&dz<0.018&&(!best||d<best.d))best={c,d}}
   if(best){const c=best.c,cm=K.mul(K.tr(c.x,c.y,c.z+CUBE/2),K.rz(c.a));ST.held={id:c.id,rel:K.mul(K.inv(fk(ST.q)[6]),cm)};log(`Pinza: cubo ${c.id} cogido`)}}}
 else if(!on&&ST.held){const c=ST.cubes.find(x=>x.id===ST.held.id),T2=K.mul(fk(ST.q)[6],ST.held.rel);ST.held=null;c.x=T2[3];c.y=T2[7];c.a=Math.atan2(T2[4],T2[0]);
  let z=0;for(const o of ST.cubes)if(o!==c&&Math.abs(o.x-c.x)<CUBE*0.9&&Math.abs(o.y-c.y)<CUBE*0.9&&o.z+CUBE<=T2[11]-CUBE/2+0.02)z=Math.max(z,o.z+CUBE);c.z=z;log(`Pinza: cubo ${c.id} soltado`);save()}
 ST.TDO[0]=on}
/* ---------- registro y alarmas ---------- */
function log(m,k=''){const d=new Date();logs.push({t:d.toTimeString().slice(0,8),m,k});if(logs.length>300)logs.shift();renderLog()}
function alarm(m){if(!ST.alarms.includes(m))ST.alarms.push(m);log(m,'err');stopAll(true);renderTop()}
/* ---------- movimiento ---------- */
function trap(D,v,a){if(D<1e-9)return{T:0,f:()=>1};let ta=v/a;const da=0.5*a*ta*ta;let T,f;
 if(2*da>D){ta=Math.sqrt(D/a);T=2*ta;f=t=>t<ta?0.5*a*t*t/D:(D-0.5*a*(T-t)**2)/D}else{const tc=(D-2*da)/v;T=2*ta+tc;f=t=>t<ta?0.5*a*t*t/D:t<ta+tc?(da+v*(t-ta))/D:(D-0.5*a*(T-t)**2)/D}
 return{T,f:t=>Math.max(0,Math.min(1,f(Math.min(t,T))))}}
const gk=()=>ST.spd/100;
function canMove(){if(ST.estop)throw new Error('Parada de emergencia pulsada');if(ST.alarms.length)throw new Error('Hay alarmas sin borrar');if(!ST.en)throw new Error('El robot no está habilitado');}
function start(q0,qs,T,f){return new Promise((res,rej)=>{mo={t:0,T,f:u=>{const x=u*(qs.length-1),i=Math.min(qs.length-2,Math.floor(x)),k=x-i;return qs[i].map((v,j)=>v+(qs[i+1][j]-v)*k)},prof:f,res,rej}})}
function planJ(qt,o={}){canMove();const q0=ST.q.slice();for(let i=0;i<6;i++)if(Math.abs(qt[i])>LIM[i]+1e-9)throw new Error(`J${i+1} fuera de su límite (±${LIMD[i]}°)`);
 const D=Math.max(...qt.map((v,i)=>Math.abs(v-q0[i])));const pr=trap(D,VJ*(o.v??ST.vj)/100*gk(),AJ*(o.a??ST.aj)/100*gk());return start(q0,[q0,qt],pr.T,pr.f)}
function pathPlan(posAt,rotAt,L,ang,o,what){canMove();const N=Math.max(8,Math.min(800,Math.ceil(L/0.002+ang/(0.5*d2r))));const qs=[ST.q.slice()];
 for(let k=1;k<=N;k++){const u=k/N,T=K.q2m(rotAt(u),posAt(u)),q=ik(T,qs[k-1]);if(!q)throw new Error(`${what}: el punto o la trayectoria no es alcanzable (cinemática inversa)`);
  if(q.some((v,i)=>Math.abs(v-qs[k-1][i])>8*d2r))throw new Error(`${what}: la trayectoria pasa por una singularidad`);qs.push(q)}
 let vu=Math.min(L>1e-6?(o.speed?o.speed/1000:VL*(o.v??ST.vl)/100)*gk()/L:1e9,ang>1e-6?VR*(o.v??ST.vl)/100*gk()/ang:1e9),au=Math.min(L>1e-6?AL*(o.a??ST.al)/100*gk()/L:1e9,ang>1e-6?ARR*(o.a??ST.al)/100*gk()/ang:1e9);
 if(vu>1e8){vu=1;au=1}let mx=0;for(let k=1;k<=N;k++)for(let j=0;j<6;j++)mx=Math.max(mx,Math.abs(qs[k][j]-qs[k-1][j])*N);if(mx*vu>VJ){const s=VJ/(mx*vu);vu*=s;au*=s*s}
 const pr=trap(1,vu,au);return start(qs[0],qs,pr.T,pr.f)}
const flangeOf=pt=>K.mul(p2m(pt.pose),K.inv(K.tr(0,0,(pt.tool??ST.tool)===1?ST.tz:0)));
function planL(Tt,o={},what='MovL'){const T0=fk(ST.q)[6],p0=K.pos(T0),p1=K.pos(Tt),q0=K.m2q(T0),q1=K.m2q(Tt);const L=Math.hypot(p1[0]-p0[0],p1[1]-p0[1],p1[2]-p0[2]),d=Math.abs(q0[0]*q1[0]+q0[1]*q1[1]+q0[2]*q1[2]+q0[3]*q1[3]),ang=2*Math.acos(Math.min(1,d));
 return pathPlan(u=>p0.map((v,i)=>v+(p1[i]-v)*u),u=>K.slerp(q0,q1,u),L,ang,o,what)}
function planArc(T1,T2,o={}){const T0=fk(ST.q)[6],A=K.pos(T0),B=K.pos(T1),C=K.pos(T2),sub=(a,b)=>a.map((v,i)=>v-b[i]),dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2],cr=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
 const ab=sub(B,A),ac=sub(C,A),n=cr(ab,ac),nn=dot(n,n);if(nn<1e-10)throw new Error('Arc: los tres puntos están alineados');
 const ctr=A.map((v,i)=>v+(cr(n,ab)[i]*dot(ac,ac)+cr(ac,n)[i]*dot(ab,ab))/(2*nn)),r=Math.hypot(...sub(A,ctr)),e1=sub(A,ctr).map(v=>v/r),nu=n.map(v=>v/Math.sqrt(nn)),e2=cr(nu,e1);
 const angOf=P=>{const v=sub(P,ctr);let a=Math.atan2(dot(v,e2),dot(v,e1));if(a<0)a+=2*PI;return a},tC=angOf(C);
 const q0=K.m2q(T0),q2=K.m2q(T2),d=Math.abs(q0[0]*q2[0]+q0[1]*q2[1]+q0[2]*q2[2]+q0[3]*q2[3]);
 return pathPlan(u=>{const a=tC*u;return ctr.map((v,i)=>v+r*(Math.cos(a)*e1[i]+Math.sin(a)*e2[i]))},u=>K.slerp(q0,q2,u),r*tC,2*Math.acos(Math.min(1,d)),o,'Arc')}
function stopMotion(e){if(mo){const r=mo.rej;mo=null;r(e)}}
function tickMotion(dt){if(!mo||(RUN.on&&RUN.paused))return;for(let k=0;k<4&&mo;k++){mo.t+=dt/4;const u=mo.T>0?mo.prof(mo.t):1,q=mo.f(u),c=colMsg(q);
 if(c){stopMotion(STOP);alarm('Colisión: '+c);return}ST.q=q;if(mo.t>=mo.T){const r=mo.res;mo=null;r()}}}
/* ---------- jog ---------- */
function jogTick(dt){if(!jog)return;if(!ST.en||ST.alarms.length||ST.estop||RUN.on){jog=null;return}
 const g=gk(),st=jog.step,ax=jog.ax,dir=jog.dir;let q;
 if(jog.fr==='joint'){q=ST.q.slice();q[ax]+=dir*(st?st*d2r:dt*40*d2r*g);if(Math.abs(q[ax])>LIM[ax]){jog=null;log(`J${ax+1} en el límite de ±${LIMD[ax]}°`,'warn');return}}
 else{const Tt=tcpT();let D;if(ax<3){const dv=[0,0,0];dv[ax]=dir*(st?st/1000:dt*0.25*g);D=K.tr(...dv)}else D=[K.rx,Ry,K.rz][ax-3](dir*(st?st*d2r:dt*40*d2r*g));
  let Tn;if(jog.fr==='tool')Tn=K.mul(Tt,D);else if(ax<3)Tn=K.mul(D,Tt);else{const p=K.pos(Tt);Tn=K.mul(K.tr(...p),K.mul(D,K.mul(K.tr(-p[0],-p[1],-p[2]),Tt)))}
  q=ik(K.mul(Tn,K.inv(K.tr(0,0,ST.tool===1?ST.tz:0))),ST.q);if(!q||q.some((v,i)=>Math.abs(v-ST.q[i])>(st?Math.max(6,3*st):6)*d2r)){jog=null;log('Jog: posición no alcanzable o singularidad','warn');return}}
 const c=colMsg(q);if(c){jog=null;log('Jog detenido: '+c,'warn');return}ST.q=q;if(st){jog=null;save()}}
/* ---------- ejecución de programas ---------- */
const STOP=new Error('STOP');
const sleep=ms=>new Promise((res,rej)=>waits.push({left:Math.max(0,+ms||0)/1000,res,rej}));
function stopAll(silent){if(RUN.on){RUN.stop=true;RUN.paused=false}stopMotion(STOP);waits.forEach(w=>w.rej(STOP));waits=[];jog=null;if(!silent)renderRun()}
const pt2lua=(p,nm)=>({name:nm||p.name,alias:p.alias||'',pose:LUA.rt.__tab(p.pose.slice(),[]),joint:p.joint?LUA.rt.__tab(p.joint.slice(),[]):undefined,tool:p.tool??ST.tool,user:0});
const arr6=t=>t&&[1,2,3,4,5,6].map(i=>+t[i]);
function luaPt(P,fn){if(!P||typeof P!=='object')throw new Error(`${fn}: se esperaba un punto (por ejemplo P1)`);const pose=arr6(P.pose),joint=arr6(P.joint);if(pose&&pose.some(isNaN)||joint&&joint.some(isNaN)||(!pose&&!joint))throw new Error(`${fn}: punto no válido`);return{pose,joint,tool:P.tool??ST.tool}}
const opts=o=>o&&typeof o==='object'?{v:o.v,a:o.a,speed:o.speed}:{};
function api(){const ON=1,OFF=0,idx=(i,n,w)=>{i=Math.round(+i);if(!(i>=1&&i<=n))throw new Error(`${w}: índice fuera de rango (1–${n})`);return i-1};
 const tgtQ=(p,fn)=>{if(p.joint&&!p.dirty)return p.joint.map(v=>v*d2r);const q=ik(flangeOf(p),ST.q);if(!q)throw new Error(`${fn}: el punto no es alcanzable (cinemática inversa)`);return q};
 const tgtT=p=>p.pose?flangeOf(p):fk(p.joint.map(v=>v*d2r))[6];
 const rel=(P,o,fn,tool)=>{const p=luaPt(P,fn),d=arr6(o)||[0,0,0,0,0,0];if(d.some(isNaN))throw new Error(`${fn}: desplazamiento no válido`);const pose=p.pose||m2p(K.mul(fk(p.joint.map(v=>v*d2r))[6],K.tr(0,0,p.tool===1?ST.tz:0)));
  let np;if(tool){np=m2p(K.mul(p2m(pose),p2m(d)))}else np=pose.map((v,i)=>v+d[i]);return{name:'',alias:'',pose:LUA.rt.__tab(np,[]),tool:p.tool,user:0}};
 const cur=()=>pt2lua({pose:curPose(),joint:ST.q.map(v=>v*r2d),tool:ST.tool},'');
 const A={ON,OFF,
  MovJ:async(P,o)=>{const p=luaPt(P,'MovJ');p.dirty=!P.joint;await planJ(tgtQ(p,'MovJ'),opts(o))},
  MovL:async(P,o)=>{const p=luaPt(P,'MovL');await planL(tgtT(p),opts(o))},
  JointMovJ:async(P,o)=>{const p=luaPt(P,'JointMovJ');await planJ(tgtQ(p,'JointMovJ'),opts(o))},
  Arc:async(P1,P2,o)=>{const a=luaPt(P1,'Arc'),b=luaPt(P2,'Arc');await planArc(tgtT(a),tgtT(b),opts(o))},
  RelMovLUser:async(d,o)=>A.MovL(rel(cur(),d,'RelMovLUser'),o),RelMovLTool:async(d,o)=>A.MovL(rel(cur(),d,'RelMovLTool',true),o),
  RelMovJUser:async(d,o)=>A.MovJ(rel(cur(),d,'RelMovJUser'),o),RelMovJTool:async(d,o)=>A.MovJ(rel(cur(),d,'RelMovJTool',true),o),
  RelPointUser:(P,d)=>rel(P,d,'RelPointUser'),RelPointTool:(P,d)=>rel(P,d,'RelPointTool',true),
  GetPose:()=>cur(),GetAngle:()=>({joint:LUA.rt.__tab(ST.q.map(v=>v*r2d),[])}),
  DO:(i,v)=>{ST.DO[idx(i,16,'DO')]=LUA.rt.__T(v)&&v!==0;renderIO()},DOInstant:(i,v)=>A.DO(i,v),DI:i=>(ST.DI[idx(i,16,'DI')]||ST.DIw[i-1])?ON:OFF,
  ToolDO:(i,v)=>{const k=idx(i,2,'ToolDO'),on=LUA.rt.__T(v)&&v!==0;if(k===0)gripSet(on);else ST.TDO[k]=on;renderIO()},ToolDOInstant:(i,v)=>A.ToolDO(i,v),ToolDI:i=>ST.TDI[idx(i,2,'ToolDI')]?ON:OFF,
  GetDO:i=>ST.DO[idx(i,16,'GetDO')]?ON:OFF,GetToolDO:i=>ST.TDO[idx(i,2,'GetToolDO')]?ON:OFF,
  Sleep:ms=>sleep(ms),Wait:ms=>sleep(ms),Sync:()=>{},CP:()=>{},
  SpeedFactor:r=>{ST.spd=Math.max(1,Math.min(100,Math.round(+r)));renderTop()},VelJ:r=>{ST.vj=Math.max(1,Math.min(100,+r))},AccJ:r=>{ST.aj=Math.max(1,Math.min(100,+r))},VelL:r=>{ST.vl=Math.max(1,Math.min(100,+r))},AccL:r=>{ST.al=Math.max(1,Math.min(100,+r))},
  Tool:i=>{ST.tool=+i===0?0:1;renderJog()},User:()=>{},Systime:()=>Math.round(performance.now()),
  HL:async id=>{if(BL.ws)try{BL.ws.highlightBlock(id)}catch{}if(RUN.dbg&&RUN.prog==='blocks'){RUN.paused=true;renderRun();while(RUN.paused&&!RUN.stop)await new Promise(r=>setTimeout(r,30));if(RUN.stop)throw STOP}}};
 return A}
async function runProg(dbg){if(RUN.on){if(RUN.paused&&!RUN.dbg){RUN.paused=false;renderRun()}return}
 try{canMove()}catch(e){log(e.message,'err');renderRun();return}
 if(ST.prog==='blocks'&&BL.ws)genLua();const src=ST.prog==='blocks'?ST.blocksLua:ST.script;let f;
 try{f=LUA.compile(src)}catch(e){log(`Error de sintaxis en la línea ${e.line||'?'}: ${e.message}`,'err');markLine(e.line,true);return}
 const G={...LUA.stdlib(s=>log(s,'print')),...api()};ST.points.forEach(p=>{const o=pt2lua(p);G[p.name]=o;if(p.alias&&/^[A-Za-z_]\w*$/.test(p.alias)&&!(p.alias in G))G[p.alias]=o});
 Object.assign(RUN,{on:true,paused:false,stop:false,dbg:!!dbg,line:0,cnt:0,ty:performance.now(),prog:ST.prog,G});ST.vj=ST.aj=ST.vl=ST.al=100;renderRun();log(`Programa (${ST.prog==='blocks'?'bloques':'script'}) en marcha${dbg?' en modo depuración':''}`);
 const rt={...LUA.rt,__L:async ln=>{RUN.line=ln;if(RUN.stop)throw STOP;if(RUN.prog==='script'){markLine(ln);if(RUN.dbg){RUN.paused=true;renderRun()}}
   while(RUN.paused&&!RUN.stop)await new Promise(r=>setTimeout(r,30));if(RUN.stop)throw STOP;
   if(++RUN.cnt%150===0||performance.now()-RUN.ty>25){RUN.ty=performance.now();await new Promise(r=>setTimeout(r,0))}}};
 try{await f(G,rt);log('Programa terminado','ok')}catch(e){if(e===STOP||e.message==='STOP')log('Programa detenido','warn');else alarm(`Error en la línea ${RUN.line}: ${e.message}`)}
 finally{RUN.on=false;RUN.paused=false;RUN.dbg=false;markLine(0);if(BL.ws)try{BL.ws.highlightBlock(null)}catch{}renderRun();renderIO();save()}}
/* ---------- bucle (lo llama el bucle de dibujo del simulador) ---------- */
let last=performance.now();
function tick(now){const dt=Math.min(0.05,(now-last)/1000);last=now;
 if(!(RUN.on&&RUN.paused)){for(const w of waits)w.left-=dt;const done=waits.filter(w=>w.left<=0);waits=waits.filter(w=>w.left>0);done.forEach(w=>w.res())}
 tickMotion(dt);jogTick(dt);draw();if(open){render3();if(now-tUI>120){tUI=now;liveUI()}}}
let tUI=0;
/* ---------- E/S para el cableado de la célula ---------- */
const src=()=>[...ST.DO.map((_,i)=>['C5.DO'+(i+1),'CR5 · DO'+(i+1)]),['C5.TDO2','CR5 · ToolDO2'],['C5.run','CR5 · programa en marcha'],['C5.alarm','CR5 · alarma']];
const dst=()=>ST.DI.map((_,i)=>['C5.DI'+(i+1),'CR5 · DI'+(i+1)]);
function val(id){const m=id.match(/^C5\.([A-Za-z]+)(\d*)$/);if(!m)return false;switch(m[1]){case'DO':return!!ST.DO[m[2]-1];case'TDO':return!!ST.TDO[m[2]-1];case'run':return RUN.on;case'alarm':return ST.alarms.length>0||ST.estop}return false}
function clearIn(){ST.DIw.fill(false)}function setIn(id){const m=id.match(/^C5\.DI(\d+)$/);if(m)ST.DIw[m[1]-1]=true}
/* ---------- interfaz ---------- */
const CSS=`
.cr{position:fixed;inset:0;z-index:60;display:flex;flex-direction:column;background:#eef1f5;color:#1c2430;font:13px/1.35 Archivo,system-ui,sans-serif;color-scheme:light}
.cr[hidden]{display:none}.cr button{font:inherit;color:inherit;cursor:pointer}.cr input,.cr select{font:inherit;color:#1c2430;background:#fff;border:1px solid #c9d1db;border-radius:4px;padding:3px 6px}
.cr-top{display:flex;align-items:center;gap:10px;height:48px;padding:0 12px;background:#fff;border-bottom:1px solid #d8dee6;flex:none}
.cr-top .ttl{font-weight:700;font-size:15px;color:#1b4f9c;white-space:nowrap}.cr-top .sp{flex:1}
.cr-b{border:1px solid #c9d1db;background:#fff;border-radius:6px;padding:5px 11px;display:inline-flex;align-items:center;gap:6px;white-space:nowrap}
.cr-b:hover{background:#f2f6fb}.cr-b.pri{background:#1f6fd1;border-color:#1f6fd1;color:#fff}.cr-b.pri:hover{background:#185db2}.cr-b:disabled{opacity:.45;cursor:default}
.cr-conn{display:flex;align-items:center;gap:6px;color:#2f7d4f;font-weight:600;white-space:nowrap}.cr-conn i{width:9px;height:9px;border-radius:50%;background:#33b46a}
.cr-spd{display:flex;align-items:center;gap:6px;white-space:nowrap}.cr-spd input[type=range]{width:120px;padding:0}
.cr-en{border-radius:20px;padding:5px 14px;border:2px solid #1f6fd1;background:#fff;color:#1f6fd1;font-weight:700}.cr-en.on{background:#2fae62;border-color:#2fae62;color:#fff}
.cr-al{position:relative}.cr-al b{background:#9aa4b1;color:#fff;border-radius:9px;padding:0 6px;font-size:11px}.cr-al.on b{background:#e0393e}
.cr .cr-es{width:44px;height:44px;flex:none;border-radius:50%;border:3px solid #f2c230;background:#d42a2f;color:#fff;font-weight:800;font-size:9px;padding:0;letter-spacing:0}.cr .cr-es.on{box-shadow:0 0 0 3px #d42a2f55;background:#8e1418}
.cr-body{flex:1;display:flex;min-height:0}
.cr-nav{width:76px;flex:none;background:#17294a;display:flex;flex-direction:column;padding:6px 0;gap:2px}
.cr-nav button{background:none;border:0;color:#b9c6dc;padding:9px 2px;display:flex;flex-direction:column;align-items:center;gap:3px;font-size:11px;border-left:3px solid transparent}
.cr-nav button svg{width:22px;height:22px;fill:none;stroke:currentColor;stroke-width:1.7;stroke-linecap:round;stroke-linejoin:round}
.cr-nav button[aria-selected=true]{color:#fff;background:#22406f;border-left-color:#4ea0ff}.cr-nav button:hover{color:#fff}
.cr-3d{width:34%;min-width:260px;flex:none;position:relative;background:#dfe5ec;border-right:1px solid #d0d7e0}
.cr-3d canvas{width:100%;height:100%;display:block;touch-action:none}
.cr-3d .vb{position:absolute;left:8px;top:8px;display:flex;gap:4px}.cr-3d .vb button{background:#fffd;border:1px solid #c9d1db;border-radius:4px;padding:2px 8px;font-size:12px}
.cr-3d .hud{position:absolute;left:8px;bottom:8px;right:8px;background:#fffe;border:1px solid #d0d7e0;border-radius:6px;padding:6px 8px;font:12px/1.5 ui-monospace,Menlo,Consolas,monospace;display:grid;grid-template-columns:repeat(6,1fr);gap:0 8px}
.cr-3d .hud span{color:#66758a;font-family:Archivo,system-ui,sans-serif;font-size:11px}
.cr-main{flex:1;min-width:0;display:flex;flex-direction:column;background:#fff}
.cr-run{display:flex;align-items:center;gap:6px;padding:6px 10px;border-bottom:1px solid #e1e6ed;background:#f7f9fc;flex:none;flex-wrap:wrap}
.cr-run .crst{margin-left:8px;color:#4a5869;font-weight:600}.cr-run .prg{margin-left:auto;color:#66758a}
.cr-rb{width:34px;height:30px;border-radius:6px;border:1px solid #c9d1db;background:#fff;display:inline-flex;align-items:center;justify-content:center}
.cr-rb svg{width:16px;height:16px}.cr-rb.go{color:#22a35a}.cr-rb.ps{color:#e59b16}.cr-rb.sp{color:#d42a2f}.cr-rb.db{color:#1f6fd1}.cr-rb:disabled{opacity:.4;cursor:default}
.cr-pg{flex:1;min-height:0;display:flex;position:relative}.cr-pg[hidden]{display:none}
.cr-api{width:200px;flex:none;border-right:1px solid #e1e6ed;overflow:auto;padding:6px 0;background:#fbfcfe}
.cr-api h4{margin:8px 10px 3px;font-size:11px;text-transform:uppercase;letter-spacing:.05em;color:#66758a}
.cr-api button{display:block;width:100%;text-align:left;background:none;border:0;padding:3px 12px;font:12px ui-monospace,Menlo,Consolas,monospace;color:#1b4f9c}.cr-api button:hover{background:#e9f1fc}
.cr-ed{flex:1;min-width:0;display:flex;flex-direction:column}
.cr-tabs{display:flex;gap:2px;padding:4px 8px 0;border-bottom:1px solid #e1e6ed;background:#fbfcfe}.cr-tabs span{padding:4px 12px;border:1px solid #d6dde6;border-bottom:0;border-radius:5px 5px 0 0;background:#fff;font-weight:600}
.cr-code{flex:1;min-height:0;display:flex;position:relative;overflow:hidden;font:13px/19px ui-monospace,Menlo,Consolas,monospace}
.cr-gut{width:42px;flex:none;background:#f3f5f8;color:#9aa4b1;text-align:right;padding:6px 6px 0 0;overflow:hidden;white-space:pre;user-select:none}
.cr-gut .on{color:#fff;background:#1f6fd1;border-radius:3px;padding:0 2px}.cr-gut .bad{color:#fff;background:#d42a2f;border-radius:3px;padding:0 2px}
.cr-code textarea{flex:1;border:0;outline:0;resize:none;padding:6px 8px 0;font:inherit;color:#1c2430;background:transparent;white-space:pre;overflow:auto;tab-size:2;position:relative;z-index:1}
.cr-hl{position:absolute;left:42px;right:0;height:19px;background:#fff2b8;pointer-events:none;display:none}
.cr-con{height:120px;flex:none;border-top:1px solid #e1e6ed;overflow:auto;font:12px/1.45 ui-monospace,Menlo,Consolas,monospace;padding:4px 8px;background:#fbfcfe}
.cr-con div.err{color:#c62a2f}.cr-con div.warn{color:#9a5800}.cr-con div.ok{color:#18794e}.cr-con div.print{color:#1b4f9c}.cr-con time{color:#9aa4b1;margin-right:6px}
.cr-blk{flex:1;min-width:0;position:relative}.cr-blk .msg{position:absolute;inset:0;display:flex;align-items:center;justify-content:center;color:#66758a;padding:20px;text-align:center}
.cr-scroll{flex:1;overflow:auto;padding:12px 16px}
.cr-scroll h3{margin:4px 0 8px;font-size:15px}.cr-scroll p{margin:6px 0}.cr-mut{color:#66758a}
.cr-tb{border-collapse:collapse;width:100%;font-size:12px}.cr-tb th{background:#eef2f7;text-align:left;padding:5px 6px;border-bottom:1px solid #d6dde6;white-space:nowrap}
.cr-tb td{padding:3px 6px;border-bottom:1px solid #edf0f4;white-space:nowrap}.cr-tb input{width:72px;padding:2px 4px}.cr-tb input.nm{width:90px}.cr-tb tr.sel td{background:#e9f1fc}
.cr-tb td.n{font-family:ui-monospace,Menlo,Consolas,monospace;color:#4a5869}
.cr-io{display:grid;grid-template-columns:repeat(8,minmax(70px,1fr));gap:6px;margin:6px 0 14px}
.cr-io button{border:1px solid #c9d1db;border-radius:6px;background:#fff;padding:6px 4px;display:flex;flex-direction:column;align-items:center;gap:3px;font-size:12px}
.cr-io button i{width:14px;height:14px;border-radius:50%;background:#cfd6df;border:1px solid #aab4c0}.cr-io button.on i{background:#33b46a;border-color:#22894c}.cr-io button.w i{box-shadow:0 0 0 2px #f2c230}
.cr-jog{width:268px;flex:none;border-left:1px solid #d0d7e0;background:#f7f9fc;overflow:auto;padding:10px}
.cr-jog h4{margin:2px 0 8px;font-size:13px}.cr-jog label{display:block;margin:6px 0 2px;color:#4a5869;font-size:12px}.cr-jog select{width:100%}
.cr-seg{display:flex;border:1px solid #c9d1db;border-radius:6px;overflow:hidden;margin-bottom:6px}.cr-seg button{flex:1 1 auto;border:0;background:#fff;padding:5px 2px;font-size:12px}.cr-seg button[aria-pressed=true]{background:#1f6fd1;color:#fff}
.cr-jr{display:grid;grid-template-columns:38px 46px 1fr 46px;align-items:center;gap:4px;margin:4px 0}
.cr-jr b{font-size:12px}.cr-jr output{text-align:center;font:12px ui-monospace,Menlo,Consolas,monospace;background:#fff;border:1px solid #dde3ea;border-radius:4px;padding:4px 2px}
.cr-jr button{height:32px;border-radius:6px;border:1px solid #9fb6d6;background:#fff;color:#1f6fd1;font-size:18px;font-weight:700;touch-action:none;user-select:none}.cr-jr button:active,.cr-jr button.on{background:#1f6fd1;color:#fff}
.cr-pos{display:grid;grid-template-columns:auto 1fr auto 1fr;gap:2px 6px;font:12px ui-monospace,Menlo,Consolas,monospace;background:#fff;border:1px solid #dde3ea;border-radius:6px;padding:6px 8px;margin:8px 0}.cr-pos span{color:#66758a;font-family:Archivo,system-ui,sans-serif}
.cr-row{display:flex;gap:6px;flex-wrap:wrap;margin:8px 0}
.cr-pop{position:absolute;right:120px;top:46px;width:360px;max-height:50vh;overflow:auto;background:#fff;border:1px solid #c9d1db;border-radius:8px;box-shadow:0 8px 24px #0003;z-index:70;padding:10px}
.cr-pop[hidden]{display:none}.cr-pop li{color:#c62a2f;margin:4px 0}
@media (max-width:1100px){.cr-3d{width:28%;min-width:200px}.cr-api{width:160px}.cr-jog{width:230px}}`;
const IC={blk:'<path d="M4 4h7v5H4zM4 13h7v7H4zM13 4h7v7h-7zM13 15h7v5h-7z"/>',scr:'<path d="M8 7l-5 5 5 5M16 7l5 5-5 5M14 4l-4 16"/>',pts:'<circle cx="7" cy="7" r="2.5"/><circle cx="17" cy="12" r="2.5"/><circle cx="8" cy="18" r="2.5"/><path d="M9 8l6 3M15 13l-5 4"/>',
 io:'<circle cx="12" cy="12" r="8.5"/><path d="M7 10h9l-3-3M17 14H8l3 3"/>',set:'<circle cx="12" cy="12" r="3"/><path d="M12 2v3M12 19v3M2 12h3M19 12h3M5 5l2 2M17 17l2 2M5 19l2-2M17 7l2-2"/>',log:'<rect x="4" y="3" width="16" height="18" rx="2"/><path d="M8 8h8M8 12h8M8 16h5"/>'};
const svg=(d,c='')=>`<svg viewBox="0 0 24 24" ${c}>${d}</svg>`;
const API=[['Movimiento',['MovJ(P1)','MovL(P1)','MovJ(P1, {v = 50})','MovL(P1, {speed = 200})','Arc(P1, P2)','JointMovJ(P1)','RelMovLUser({0, 0, 50, 0, 0, 0})','RelMovLTool({0, 0, 50, 0, 0, 0})','RelPointUser(P1, {0, 0, 50, 0, 0, 0})','RelPointTool(P1, {0, 0, 50, 0, 0, 0})','GetPose()','GetAngle()']],
 ['E/S',['DO(1, ON)','DO(1, OFF)','DI(1)','ToolDO(1, ON)','ToolDO(1, OFF)','ToolDI(1)']],
 ['Control',['Sleep(1000)','SpeedFactor(50)','VelJ(50)','VelL(50)','AccJ(50)','AccL(50)','print("texto")']],
 ['Lua',['if DI(1) == ON then\n  \nend','while true do\n  \nend','for i = 1, 10 do\n  \nend','repeat\n  \nuntil DI(1) == ON','local x = 0','function nombre()\n  \nend']]];
const root=document.createElement('div');root.className='cr';root.id='crEnv';root.hidden=true;root.setAttribute('role','dialog');root.setAttribute('aria-label','Entorno de programación del CR5');
root.innerHTML=`<style>${CSS}</style>
<header class="cr-top"><button class="cr-b" id="crBack" title="Volver a la célula con los UR">← Célula</button><span class="ttl">CR5 · Entorno de programación</span>
 <span class="cr-conn" title="Conexión simulada con el controlador"><i></i>Conectado (simulado)</span><span class="sp"></span>
 <label class="cr-spd">Velocidad global <input type="range" id="crSpd" min="1" max="100" aria-label="Velocidad global"><b id="crSpdV" class="notr">30 %</b></label>
 <button class="cr-b cr-al" id="crAl" title="Alarmas">Alarmas <b id="crAlN">0</b></button>
 <button class="cr-en" id="crEn" title="Habilitar o deshabilitar el robot">Habilitar</button>
 <button class="cr-es" id="crEs" title="Parada de emergencia">PARO</button></header>
<div class="cr-pop" id="crPop" hidden></div>
<div class="cr-body">
 <nav class="cr-nav" aria-label="Funciones">${[['blocks','blk','Bloques'],['script','scr','Script'],['points','pts','Puntos'],['io','io','E/S'],['set','set','Ajustes'],['log','log','Registro']].map(([k,i,l])=>`<button data-cp="${k}" aria-selected="false">${svg(IC[i])}${l}</button>`).join('')}</nav>
 <section class="cr-3d"><canvas id="crView" aria-label="Vista 3D del CR5"></canvas><div class="vb"><button data-cv="iso">3D</button><button data-cv="top">Planta</button><button data-cv="front">Frente</button><button data-cv="side">Lado</button></div><div class="hud" id="crHud"></div></section>
 <main class="cr-main">
  <div class="cr-run" id="crRunBar"><button class="cr-rb go" id="crGo" title="Ejecutar">${svg('<path d="M7 4l13 8-13 8z" fill="currentColor"/>')}</button><button class="cr-rb ps" id="crPs" title="Pausa">${svg('<path d="M6 4h4v16H6zM14 4h4v16h-4z" fill="currentColor"/>')}</button>
   <button class="cr-rb sp" id="crSp" title="Detener">${svg('<rect x="5" y="5" width="14" height="14" fill="currentColor"/>')}</button><button class="cr-rb db" id="crDb" title="Depurar (paso a paso)">${svg('<path d="M9 7h6M8 10h8v5a4 4 0 0 1-8 0zM12 15v5M5 12h3M16 12h3M6 8l2 2M18 8l-2 2" fill="none" stroke="currentColor" stroke-width="2"/>')}</button>
   <button class="cr-b" id="crStep" title="Ejecutar la siguiente línea" disabled>Paso siguiente</button><span class="crst" id="crRunSt">Detenido</span><span class="prg" id="crProgLbl"></span></div>
  <div class="cr-pg" data-pg="blocks" hidden><div class="cr-blk notr" id="crBlk"><div class="msg" id="crBlkMsg">Cargando el editor de bloques…</div></div></div>
  <div class="cr-pg" data-pg="script" hidden><div class="cr-api" id="crApi">${API.map(([g,l])=>`<h4>${g}</h4>`+l.map(c=>`<button class="notr" data-ins="${esc(c)}" title="Insertar en el cursor">${esc(c.split('\n')[0])}</button>`).join('')).join('')}</div>
   <div class="cr-ed"><div class="cr-tabs"><span>src0.lua · Hilo principal</span></div><div class="cr-code"><div class="cr-gut notr" id="crGut"></div><div class="cr-hl" id="crHl"></div><textarea id="crCode" spellcheck="false" aria-label="Programa en Lua"></textarea></div></div></div>
  <div class="cr-pg" data-pg="points" hidden><div class="cr-scroll" id="crPts"></div></div>
  <div class="cr-pg" data-pg="io" hidden><div class="cr-scroll" id="crIO"></div></div>
  <div class="cr-pg" data-pg="set" hidden><div class="cr-scroll" id="crSet"></div></div>
  <div class="cr-pg" data-pg="log" hidden><div class="cr-scroll"><h3>Registro</h3><div class="cr-con" id="crLogAll" style="height:auto;border:0"></div></div></div>
  <div class="cr-con" id="crCon" aria-label="Consola"></div>
 </main>
 <aside class="cr-jog" id="crJog"></aside>
</div>`;
document.body.appendChild(root);
/* ---- vista 3D propia ---- */
const view3=$('#crView'),R3=new THREE.WebGLRenderer({canvas:view3,antialias:true});R3.setPixelRatio(Math.min(devicePixelRatio,2));R3.shadowMap.enabled=true;R3.shadowMap.type=THREE.PCFSoftShadowMap;R3.outputEncoding=THREE.sRGBEncoding;R3.setClearColor(0xdfe5ec);
const cam3=new THREE.PerspectiveCamera(40,1,0.01,30);cam3.layers.enable(1);
const orb={th:2.2,ph:1.0,r:2.4,tg:new THREE.Vector3()};const V3={iso:[2.2,1.0,2.4],top:[PI,0.001,2.2],front:[PI,1.3,2.2],side:[PI/2,1.3,2.2]};
function tgW(){const v=new THREE.Vector3(-0.32,0,0.18);G.updateWorldMatrix(true,false);return G.localToWorld(v)}
function applyCam3(){const{th,ph,r,tg}=orb;cam3.position.set(tg.x+r*Math.sin(ph)*Math.sin(th),tg.y+r*Math.cos(ph),tg.z+r*Math.sin(ph)*Math.cos(th));cam3.lookAt(tg)}
orb.tg.copy(tgW());applyCam3();
$$('[data-cv]').forEach(b=>b.onclick=()=>{[orb.th,orb.ph,orb.r]=V3[b.dataset.cv];orb.tg.copy(tgW());applyCam3()});
{const pts=new Map();view3.addEventListener('contextmenu',e=>e.preventDefault());
 view3.addEventListener('pointerdown',e=>{view3.setPointerCapture(e.pointerId);pts.set(e.pointerId,{x:e.clientX,y:e.clientY,b:e.button,sh:e.shiftKey})});
 view3.addEventListener('pointermove',e=>{const p=pts.get(e.pointerId);if(!p)return;const dx=e.clientX-p.x,dy=e.clientY-p.y;p.x=e.clientX;p.y=e.clientY;
  if(p.b===2||p.sh){const rt=new THREE.Vector3().setFromMatrixColumn(cam3.matrix,0),up=new THREE.Vector3().setFromMatrixColumn(cam3.matrix,1),k=orb.r*0.0016;orb.tg.addScaledVector(rt,-dx*k).addScaledVector(up,dy*k)}
  else{orb.th-=dx*0.008;orb.ph=Math.max(0.001,Math.min(PI-0.05,orb.ph-dy*0.008))}applyCam3()});
 const up=e=>pts.delete(e.pointerId);view3.addEventListener('pointerup',up);view3.addEventListener('pointercancel',up);
 view3.addEventListener('wheel',e=>{e.preventDefault();orb.r=Math.max(0.3,Math.min(5,orb.r*Math.exp(e.deltaY*0.001)));applyCam3()},{passive:false})}
new ResizeObserver(()=>{const w=view3.clientWidth,h=view3.clientHeight;if(!w||!h)return;R3.setSize(w,h,false);cam3.aspect=w/h;cam3.updateProjectionMatrix()}).observe(view3);
function render3(){if(view3.clientWidth)R3.render(U.scene,cam3)}
/* ---- barra superior ---- */
function renderTop(){$('#crSpd').value=ST.spd;$('#crSpdV').textContent=ST.spd+' %';const en=$('#crEn');en.classList.toggle('on',ST.en);en.textContent=ST.en?'Habilitado':'Habilitar';
 $('#crAlN').textContent=ST.alarms.length+(ST.estop?1:0);$('#crAl').classList.toggle('on',ST.alarms.length>0||ST.estop);$('#crEs').classList.toggle('on',ST.estop);$('#crEs').setAttribute('aria-pressed',ST.estop);if(!$('#crPop').hidden)renderPop()}
$('#crSpd').oninput=e=>{ST.spd=+e.target.value;renderTop();save()};
$('#crEn').onclick=()=>{if(ST.en){ST.en=false;stopAll();log('Robot deshabilitado');}else{if(ST.estop){log('Suelta antes la parada de emergencia','warn');return}if(ST.alarms.length){log('Borra antes las alarmas','warn');return}ST.en=true;log('Robot habilitado','ok')}renderTop();renderRun()};
$('#crEs').onclick=()=>{ST.estop=!ST.estop;if(ST.estop){stopAll(true);ST.en=false;log('Parada de emergencia pulsada','err')}else log('Parada de emergencia liberada. Borra las alarmas y habilita el robot.');renderTop();renderRun()};
function renderPop(){const p=$('#crPop'),l=[...(ST.estop?['Parada de emergencia pulsada']:[]),...ST.alarms];p.innerHTML=`<h4 style="margin:0 0 6px">Alarmas</h4>${l.length?'<ul style="margin:0;padding-left:18px">'+l.map(a=>`<li>${esc(a)}</li>`).join('')+'</ul>':'<p class="cr-mut">No hay alarmas.</p>'}
 <div class="cr-row"><button class="cr-b pri" id="crClr"${ST.alarms.length?'':' disabled'}>Borrar alarmas</button><button class="cr-b" id="crPopX">Cerrar</button></div>`;
 $('#crClr').onclick=()=>{ST.alarms=[];log('Alarmas borradas');renderTop()};$('#crPopX').onclick=()=>{p.hidden=true}}
$('#crAl').onclick=()=>{const p=$('#crPop');p.hidden=!p.hidden;if(!p.hidden)renderPop()};
$('#crBack').onclick=()=>close();
/* ---- navegación ---- */
function show(pg){page=pg;$$('.cr-nav [data-cp]').forEach(b=>b.setAttribute('aria-selected',b.dataset.cp===pg));$$('.cr-pg').forEach(d=>d.hidden=d.dataset.pg!==pg);
 const prog=pg==='blocks'||pg==='script';$('#crRunBar').style.display=prog?'':'none';$('#crCon').style.display=pg==='log'?'none':'';
 if(prog&&!RUN.on){ST.prog=pg;save()}if(pg==='blocks')BL.show();if(pg==='points')renderPts();if(pg==='io')renderIO();if(pg==='set')renderSet();if(pg==='log')renderLog();if(pg==='script')gut();renderRun()}
$$('.cr-nav [data-cp]').forEach(b=>b.onclick=()=>show(b.dataset.cp));
/* ---- ejecución ---- */
function renderRun(){const on=RUN.on;$('#crGo').disabled=on&&!RUN.paused||on&&RUN.dbg;$('#crPs').disabled=!on||RUN.paused||RUN.dbg;$('#crSp').disabled=!on;$('#crDb').disabled=on;$('#crStep').disabled=!(on&&RUN.dbg&&RUN.paused);
 $('#crRunSt').textContent=!on?'Detenido':RUN.dbg?(RUN.paused?'Depuración: en pausa':'Depuración: ejecutando'):RUN.paused?'En pausa':'Ejecutando';
 $('#crProgLbl').textContent=`Programa activo: ${(on?RUN.prog:ST.prog)==='blocks'?'Bloques':'Script'}`}
$('#crGo').onclick=()=>runProg(false);$('#crDb').onclick=()=>runProg(true);$('#crPs').onclick=()=>{if(RUN.on){RUN.paused=true;log('Programa en pausa');renderRun()}};
$('#crSp').onclick=()=>{stopAll()};$('#crStep').onclick=()=>{RUN.paused=false;renderRun()};
/* ---- script ---- */
const code=$('#crCode');code.value=ST.script;
function gut(){const n=code.value.split('\n').length,l=RUN.on&&RUN.prog==='script'?RUN.line:0;$('#crGut').innerHTML=Array.from({length:n},(_,i)=>i+1===l?`<span class="on">${i+1}</span>`:i+1===badLine?`<span class="bad">${i+1}</span>`:String(i+1)).join('\n');$('#crGut').scrollTop=code.scrollTop;
 const hl=$('#crHl');if(l){hl.style.display='block';hl.style.top=(6+(l-1)*19-code.scrollTop)+'px'}else hl.style.display='none'}
let badLine=0;function markLine(l,bad){if(bad){badLine=l||0;show('script')}else if(l===0)badLine=0;if(page==='script')gut()}
code.addEventListener('input',()=>{ST.script=code.value;badLine=0;gut();save()});code.addEventListener('scroll',gut);
code.addEventListener('keydown',e=>{if(e.key==='Tab'){e.preventDefault();code.setRangeText('  ',code.selectionStart,code.selectionEnd,'end');code.dispatchEvent(new Event('input'))}});
$('#crApi').onclick=e=>{const b=e.target.closest('[data-ins]');if(!b)return;const s=code.selectionStart,before=code.value.slice(0,s),ind=(before.split('\n').pop().match(/^\s*/)||[''])[0];
 const txt=b.dataset.ins.replace(/\n/g,'\n'+ind)+(before.trim()&&!before.endsWith('\n')?'':'\n');code.focus();code.setRangeText(txt,s,code.selectionEnd,'end');code.dispatchEvent(new Event('input'))};
/* ---- consola y registro ---- */
function renderLog(){const h=l=>`<div class="${l.k}"><time>${l.t}</time>${esc(l.m)}</div>`;const c=$('#crCon');if(c){c.innerHTML=logs.slice(-80).map(h).join('');c.scrollTop=c.scrollHeight}if(page==='log'&&$('#crLogAll'))$('#crLogAll').innerHTML=logs.slice().reverse().map(h).join('')}
/* ---- puntos ---- */
let selPt=-1;
function renderPts(){const busy=RUN.on;$('#crPts').innerHTML=`<h3>Puntos</h3><p class="cr-mut">Los puntos se usan en los programas por su nombre (P1, P2…) o por su alias si es un nombre válido. La posición es la del TCP de la herramienta de cada punto, en el sistema de usuario 0 (base), en mm y grados.</p>
 <div class="cr-row"><button class="cr-b pri" data-pa="add"${busy?' disabled':''}>Añadir punto (posición actual)</button></div>
 <table class="cr-tb"><thead><tr><th>Nº</th><th>Nombre</th><th>Alias</th><th>X</th><th>Y</th><th>Z</th><th>Rx</th><th>Ry</th><th>Rz</th><th>Herr.</th><th>J1…J6 (°)</th><th></th></tr></thead><tbody>
 ${ST.points.map((p,i)=>`<tr class="${i===selPt?'sel':''}"><td>${i+1}</td><td class="notr"><b>${esc(p.name)}</b></td><td><input class="nm notr" data-pf="alias" data-i="${i}" value="${esc(p.alias||'')}" aria-label="Alias de ${esc(p.name)}"></td>
 ${p.pose.map((v,k)=>`<td><input type="number" step="0.1" data-pf="${k}" data-i="${i}" value="${(+v).toFixed(k<3?1:2)}" aria-label="${['X','Y','Z','Rx','Ry','Rz'][k]} de ${esc(p.name)}"></td>`).join('')}
 <td><select data-pf="tool" data-i="${i}" aria-label="Herramienta de ${esc(p.name)}"><option value="0"${p.tool===0?' selected':''}>0</option><option value="1"${p.tool===1?' selected':''}>1</option></select></td>
 <td class="n">${p.joint?p.joint.map(v=>v.toFixed(1)).join(' · '):'<span style="color:#c62a2f">no alcanzable</span>'}</td>
 <td><button class="cr-b" data-pa="upd" data-i="${i}"${busy?' disabled':''} title="Guardar aquí la posición actual del robot">Actualizar</button> <button class="cr-b" data-pa="go" data-i="${i}"${busy?' disabled':''} title="Mover el robot al punto (MovJ)">Ir</button> <button class="cr-b" data-pa="del" data-i="${i}"${busy?' disabled':''}>Borrar</button></td></tr>`).join('')}</tbody></table>`}
function teachPt(p){p.pose=curPose().map(v=>+v.toFixed(3));p.joint=ST.q.map(v=>+(v*r2d).toFixed(4));p.tool=ST.tool;p.user=0}
$('#crPts').addEventListener('click',e=>{const b=e.target.closest('[data-pa]');if(!b)return;const a=b.dataset.pa,i=+b.dataset.i;
 if(a==='add'){let n=1;while(ST.points.some(p=>p.name==='P'+n))n++;const p={name:'P'+n,alias:''};teachPt(p);ST.points.push(p);selPt=ST.points.length-1;log(`Punto ${p.name} añadido`)}
 if(a==='upd'){teachPt(ST.points[i]);selPt=i;log(`Punto ${ST.points[i].name} actualizado con la posición actual`)}
 if(a==='del'){log(`Punto ${ST.points[i].name} borrado`);ST.points.splice(i,1);selPt=-1}
 if(a==='go'){const p=ST.points[i];selPt=i;try{if(!p.joint)throw new Error('el punto no es alcanzable');planJ(p.joint.map(v=>v*d2r)).catch(er=>{if(er!==STOP&&er.message!=='STOP')log(er.message,'err')})}catch(er){log(er.message,'err')}}
 save();renderPts()});
$('#crPts').addEventListener('change',e=>{const t=e.target,i=+t.dataset.i,p=ST.points[i];if(!p)return;const f=t.dataset.pf;
 if(f==='alias'){const v=t.value.trim();if(v&&!/^[A-Za-z_]\w*$/.test(v))log('El alias solo puede tener letras, números y _ (y no empezar por número) para usarlo en el código','warn');p.alias=v}
 else{if(f==='tool')p.tool=+t.value;else p.pose[+f]=+t.value||0;p.joint=null;const q=ik(flangeOf(p),ST.q);p.joint=q?q.map(v=>+(v*r2d).toFixed(4)):null;if(!q)log(`${p.name}: la posición no es alcanzable`,'warn')}
 save();renderPts()});
/* ---- E/S ---- */
function renderIO(){if(page!=='io'||!open)return;const btn=(id,lab,on,w,t)=>`<button class="${on?'on':''}${w?' w':''}" data-io="${id}" title="${t}"><i></i>${lab}</button>`;
 $('#crIO').innerHTML=`<h3>E/S digitales del controlador</h3><p class="cr-mut">Haz clic en una salida para cambiarla a mano. Las entradas se pueden forzar con un clic (simulación); las que llegan por el cableado de la célula se marcan con un borde amarillo.</p>
 <h4>Salidas DO</h4><div class="cr-io">${ST.DO.map((v,i)=>btn('DO'+i,'DO'+(i+1),v,0,'Cambiar la salida')).join('')}</div>
 <h4>Entradas DI</h4><div class="cr-io">${ST.DI.map((v,i)=>btn('DI'+i,'DI'+(i+1),v||ST.DIw[i],ST.DIw[i],'Forzar la entrada')).join('')}</div>
 <h4>E/S de la herramienta</h4><div class="cr-io">${btn('TDO0','ToolDO1 (pinza)',ST.TDO[0],0,'Abrir o cerrar la pinza')}${btn('TDO1','ToolDO2',ST.TDO[1],0,'Cambiar la salida')}${btn('TDI0','ToolDI1',ST.TDI[0],0,'Forzar la entrada')}${btn('TDI1','ToolDI2',ST.TDI[1],0,'Forzar la entrada')}</div>
 <p class="cr-mut">Para unir estas señales con los UR, los pulsadores o las luces, ve a Instalación › Escena › Cableado de E/S de la célula: aparecen como «CR5 · DO1»… y «CR5 · DI1»….</p>`}
let ioSig='';
$('#crIO').addEventListener('click',e=>{const b=e.target.closest('[data-io]');if(!b)return;const m=b.dataset.io.match(/^([A-Z]+)(\d+)$/),k=m[1],i=+m[2];
 if(k==='DO')ST.DO[i]=!ST.DO[i];if(k==='DI')ST.DI[i]=!ST.DI[i];if(k==='TDO'){if(i===0)gripSet(!ST.TDO[0]);else ST.TDO[1]=!ST.TDO[1]}if(k==='TDI')ST.TDI[i]=!ST.TDI[i];save();renderIO()});
/* ---- ajustes ---- */
function renderSet(){$('#crSet').innerHTML=`<h3>Ajustes</h3>
 <h4>Herramienta</h4><p><label>Herramienta 1 (pinza): TCP en Z <input type="number" id="crTz" step="1" value="${Math.round(ST.tz*1000)}" style="width:80px"> mm desde la brida</label></p>
 <p class="cr-mut">Herramienta 0 = brida. Los puntos guardan su herramienta; el jog y GetPose usan la herramienta seleccionada en el panel de jog.</p>
 <p><label>Carga útil <input type="number" id="crPl" step="0.1" min="0" max="5" value="${ST.payload}" style="width:80px"> kg (máx. 5 kg; solo informativo)</label></p>
 <h4>Datos del brazo (hoja de datos del CR5)</h4><table class="cr-tb" style="width:auto"><thead><tr><th>Articulación</th><th>Rango</th><th>Velocidad máx.</th></tr></thead><tbody>${LIMD.map((l,i)=>`<tr><td>J${i+1}</td><td>±${l}°</td><td>180 °/s</td></tr>`).join('')}</tbody></table>
 <p class="cr-mut">Alcance 900 mm, carga 5 kg, repetibilidad ±0,02 mm, 25 kg. Cinemática del modelo oficial del fabricante: d1 = 147, a2 = 427, a3 = 357, d4 = 141, d5 = 116, d6 = 105 mm. En el simulador MovL va como máximo a 2000 mm/s (al 100 % de velocidad global).</p>
 <h4>Escena</h4><div class="cr-row"><button class="cr-b" id="crCubes">Recolocar los cubos</button><button class="cr-b" id="crReset">Restablecer el ejemplo (puntos y programas)</button></div>`;
 $('#crTz').onchange=e=>{ST.tz=Math.max(0,Math.min(400,+e.target.value||0))/1000;ST.points.forEach(p=>{p.joint=null;fixPoint(p)});save()};$('#crPl').onchange=e=>{ST.payload=Math.max(0,Math.min(5,+e.target.value||0));save()};
 $('#crCubes').onclick=()=>{if(RUN.on)return;ST.held=null;ST.grip=0;ST.TDO[0]=false;ST.cubes=DEFCUBES();save();log('Cubos recolocados')};
 $('#crReset').onclick=e=>{if(RUN.on)return;const b=e.currentTarget;if(!b.dataset.ok){b.dataset.ok=1;b.textContent='Pulsa otra vez para borrar los puntos y los programas';b.classList.add('pri');return}ST.points=DEFPTS().map(fixPoint);ST.script=DEFSCRIPT;code.value=ST.script;ST.blocks=null;ST.blocksLua='';BL.reset();ST.held=null;ST.grip=0;ST.TDO[0]=false;ST.cubes=DEFCUBES();save();log('Ejemplo restablecido')}}
/* ---- jog ---- */
const AXJ=['J1','J2','J3','J4','J5','J6'],AXC=['X','Y','Z','Rx','Ry','Rz'],STEPS=[0,0.1,1,5,10];
function renderJog(){const fr=ST.jogFr,ax=fr==='joint'?AXJ:AXC;$('#crJog').innerHTML=`<h4>Jog</h4>
 <label>Sistema de coordenadas</label><div class="cr-seg">${[['joint','Articular'],['user','Usuario'],['tool','Herramienta']].map(([k,l])=>`<button data-jf="${k}" aria-pressed="${fr===k}">${l}</button>`).join('')}</div>
 <label>Paso</label><div class="cr-seg">${STEPS.map(s=>`<button data-js="${s}" aria-pressed="${ST.jogStep===s}">${s?String(s).replace('.',','):'Continuo'}</button>`).join('')}</div>
 <label>Herramienta</label><select id="crTool"><option value="0"${ST.tool===0?' selected':''}>Herramienta 0 (brida)</option><option value="1"${ST.tool===1?' selected':''}>Herramienta 1 (pinza)</option></select>
 ${ax.map((a,i)=>`<div class="cr-jr"><b class="notr">${a}</b><button data-jg="${i}" data-d="-1" aria-label="${a} menos">−</button><output id="crJo${i}" class="notr">0</output><button data-jg="${i}" data-d="1" aria-label="${a} más">+</button></div>`).join('')}
 <div class="cr-pos notr" id="crPos"></div>
 <div class="cr-row"><button class="cr-b" id="crGrip">Pinza: cerrar</button><button class="cr-b pri" id="crAddPt">Añadir punto</button></div>
 <p class="cr-mut" id="crJogHint"></p>`;
 $('#crTool').onchange=e=>{ST.tool=+e.target.value;save()};liveUI()}
$('#crJog').addEventListener('click',e=>{const t=e.target.closest('[data-jf],[data-js],#crGrip,#crAddPt');if(!t)return;
 if(t.dataset.jf){ST.jogFr=t.dataset.jf;renderJog()}else if(t.dataset.js!=null){ST.jogStep=+t.dataset.js;renderJog()}
 else if(t.id==='crGrip'){if(RUN.on)return;gripSet(!ST.TDO[0]);save();liveUI()}else if(t.id==='crAddPt'){show('points');$('[data-pa="add"]').click()}});
$('#crJog').addEventListener('pointerdown',e=>{const b=e.target.closest('[data-jg]');if(!b)return;e.preventDefault();
 if(!ST.en||ST.alarms.length||ST.estop){log(ST.estop?'Parada de emergencia pulsada':ST.alarms.length?'Hay alarmas sin borrar':'Habilita el robot para moverlo','warn');return}if(RUN.on){log('No se puede mover con jog mientras se ejecuta un programa','warn');return}
 jog={fr:ST.jogFr,ax:+b.dataset.jg,dir:+b.dataset.d,step:ST.jogStep};b.classList.add('on')});
const jogUp=()=>{if(jog&&!jog.step){jog=null;save()}$$('.cr-jr button.on').forEach(b=>b.classList.remove('on'))};window.addEventListener('pointerup',jogUp);window.addEventListener('pointercancel',jogUp);
function liveUI(){const p=curPose(),qd=ST.q.map(v=>v*r2d);const fr=ST.jogFr;for(let i=0;i<6;i++){const o=$('#crJo'+i);if(o)o.textContent=f1(fr==='joint'?qd[i]:p[i])}
 const pos=$('#crPos');if(pos)pos.innerHTML=AXC.map((a,i)=>`<span>${a}</span><b>${f1(p[i])}</b>`).join('')+AXJ.map((a,i)=>`<span>${a}</span><b>${f1(qd[i])}</b>`).join('');
 const g=$('#crGrip');if(g)g.textContent=ST.TDO[0]?'Pinza: abrir':'Pinza: cerrar';
 const h=$('#crJogHint');if(h)h.textContent=ST.estop?'Parada de emergencia pulsada.':ST.alarms.length?'Borra las alarmas para mover el robot.':!ST.en?'Pulsa «Habilitar» (arriba) para mover el robot.':RUN.on?'Programa en marcha.':'Mantén pulsado + o − para mover.';
 $('#crHud').innerHTML=AXC.map((a,i)=>`<div><span>${a}</span><br>${f1(p[i])}</div>`).join('');
 const sig=ST.DO.join()+ST.DI.join()+ST.DIw.join()+ST.TDO.join()+ST.TDI.join();if(sig!==ioSig){ioSig=sig;renderIO()}
 if(page==='script'&&RUN.on)gut()}
/* ---------- bloques ---------- */
const BL=(()=>{const CDN='https://cdn.jsdelivr.net/npm/blockly@11.2.2/';let ld=null,ws=null,lang=null,busy=false;
 const loadJs=u=>new Promise((res,rej)=>{const s=document.createElement('script');s.src=u;s.onload=res;s.onerror=()=>rej(new Error(u));document.head.appendChild(s)});
 const T=s=>tr(s);
 function ptOpts(){return ST.points.length?ST.points.map(p=>[p.alias?`${p.name} (${p.alias})`:p.name,p.name]):[['P1','P1']]}
 function defs(){const B=Blockly,L=window.lua.luaGenerator,O=window.lua.Order;const ON=[[T('ON'),'ON'],[T('OFF'),'OFF']],num=(v,mn,mx)=>new B.FieldNumber(v,mn,mx);
  const mk=(type,col,fn,gen,shape='stmt')=>{B.Blocks[type]={init(){fn(this);this.setColour(col);if(shape==='stmt'){this.setPreviousStatement(true);this.setNextStatement(true)}else if(shape==='hat'){this.setNextStatement(true);this.hat='cap'}else this.setOutput(true,shape)}};L.forBlock[type]=gen};
  const MV=210,IOC=20,CT=120,EV=45;
  mk('cr_start',EV,b=>b.appendDummyInput().appendField(T('Al iniciar el programa')),()=>'','hat');
  for(const k of['MovJ','MovL']){mk('cr_'+k.toLowerCase(),MV,b=>{b.appendDummyInput().appendField(k).appendField(T('al punto')).appendField(new B.FieldDropdown(ptOpts),'P');b.setTooltip(T(k==='MovJ'?'Movimiento articular hasta el punto':'Movimiento lineal hasta el punto'))},b=>`${k}(${b.getFieldValue('P')})\n`);
   mk('cr_'+k.toLowerCase()+'_off',MV,b=>{b.appendDummyInput().appendField(k).appendField(T('al punto')).appendField(new B.FieldDropdown(ptOpts),'P').appendField(T('desplazado')).appendField('X').appendField(num(0),'X').appendField('Y').appendField(num(0),'Y').appendField('Z').appendField(num(0),'Z').appendField('mm');b.setTooltip(T('Punto desplazado en el sistema de usuario (RelPointUser)'))},
    b=>`${k}(RelPointUser(${b.getFieldValue('P')}, {${+b.getFieldValue('X')}, ${+b.getFieldValue('Y')}, ${+b.getFieldValue('Z')}, 0, 0, 0}))\n`)}
  mk('cr_arc',MV,b=>b.appendDummyInput().appendField('Arc').appendField(T('pasando por')).appendField(new B.FieldDropdown(ptOpts),'P1').appendField(T('hasta')).appendField(new B.FieldDropdown(ptOpts),'P2'),b=>`Arc(${b.getFieldValue('P1')}, ${b.getFieldValue('P2')})\n`);
  mk('cr_rel',MV,b=>b.appendDummyInput().appendField(T('Mover en línea recta')).appendField('X').appendField(num(0),'X').appendField('Y').appendField(num(0),'Y').appendField('Z').appendField(num(0),'Z').appendField('mm'),b=>`RelMovLUser({${+b.getFieldValue('X')}, ${+b.getFieldValue('Y')}, ${+b.getFieldValue('Z')}, 0, 0, 0})\n`);
  mk('cr_speed',MV,b=>b.appendDummyInput().appendField(T('Velocidad global')).appendField(num(50,1,100),'N').appendField('%'),b=>`SpeedFactor(${+b.getFieldValue('N')})\n`);
  mk('cr_pose',MV,b=>b.appendDummyInput().appendField(T('posición actual')).appendField(new B.FieldDropdown([['X','1'],['Y','2'],['Z','3'],['Rx','4'],['Ry','5'],['Rz','6']]),'A'),b=>[`GetPose().pose[${b.getFieldValue('A')}]`,O.HIGH],'Number');
  const nOpts=n=>Array.from({length:n},(_,i)=>[String(i+1),String(i+1)]);
  mk('cr_do',IOC,b=>b.appendDummyInput().appendField(T('Poner la salida')).appendField('DO').appendField(new B.FieldDropdown(nOpts(16)),'N').appendField('=').appendField(new B.FieldDropdown(ON),'V'),b=>`DO(${b.getFieldValue('N')}, ${b.getFieldValue('V')})\n`);
  mk('cr_tdo',IOC,b=>b.appendDummyInput().appendField(T('Salida de herramienta')).appendField(new B.FieldDropdown([[T('1 (pinza)'),'1'],['2','2']]),'N').appendField('=').appendField(new B.FieldDropdown(ON),'V'),b=>`ToolDO(${b.getFieldValue('N')}, ${b.getFieldValue('V')})\n`);
  mk('cr_grip',IOC,b=>b.appendDummyInput().appendField(T('Pinza')).appendField(new B.FieldDropdown([[T('cerrar'),'ON'],[T('abrir'),'OFF']]),'V'),b=>`ToolDO(1, ${b.getFieldValue('V')})\nSleep(300)\n`);
  mk('cr_di',IOC,b=>b.appendDummyInput().appendField('DI').appendField(new B.FieldDropdown(nOpts(16)),'N').appendField('=').appendField(new B.FieldDropdown(ON),'V'),b=>[`DI(${b.getFieldValue('N')}) == ${b.getFieldValue('V')}`,O.RELATIONAL],'Boolean');
  mk('cr_wait_di',IOC,b=>b.appendDummyInput().appendField(T('Esperar hasta que')).appendField('DI').appendField(new B.FieldDropdown(nOpts(16)),'N').appendField('=').appendField(new B.FieldDropdown(ON),'V'),b=>`while DI(${b.getFieldValue('N')}) ~= ${b.getFieldValue('V')} do\n  Sleep(10)\nend\n`);
  mk('cr_sleep',CT,b=>b.appendDummyInput().appendField(T('Esperar')).appendField(num(1000,0),'MS').appendField('ms'),b=>`Sleep(${+b.getFieldValue('MS')})\n`);
  L.STATEMENT_PREFIX='HL(%1)\n';L.addReservedWords('HL,MovJ,MovL,Arc,JointMovJ,RelMovLUser,RelMovLTool,RelPointUser,RelPointTool,GetPose,GetAngle,DO,DI,ToolDO,ToolDI,Sleep,Wait,SpeedFactor,VelJ,VelL,AccJ,AccL,ON,OFF,'+ST.points.map(p=>p.name+(p.alias?','+p.alias:'')).join(','))}
 function toolbox(){const c=(name,colour,b)=>({kind:'category',name:T(name),colour,contents:b.map(x=>typeof x==='string'?{kind:'block',type:x}:x)}),nb=v=>({shadow:{type:'math_number',fields:{NUM:v}}});
  return{kind:'categoryToolbox',contents:[c('Eventos',45,['cr_start']),c('Movimiento',210,['cr_movj','cr_movl','cr_movj_off','cr_movl_off','cr_arc','cr_rel','cr_speed','cr_pose']),c('E/S',20,['cr_grip','cr_do','cr_tdo','cr_di','cr_wait_di']),
   c('Control',120,['cr_sleep','controls_if',{kind:'block',type:'controls_repeat_ext',inputs:{TIMES:nb(3)}},'controls_whileUntil',{kind:'block',type:'controls_for',inputs:{FROM:nb(1),TO:nb(3),BY:nb(1)}},'controls_flow_statements']),
   c('Operadores',230,['logic_compare','logic_operation','logic_negate','logic_boolean','math_number','math_arithmetic',{kind:'block',type:'math_random_int',inputs:{FROM:nb(1),TO:nb(10)}},'math_round','math_modulo']),
   c('Texto',160,['text','text_join','text_print']),{kind:'category',name:T('Variables'),colour:330,custom:'VARIABLE'},{kind:'category',name:T('Funciones'),colour:290,custom:'PROCEDURE'}]}}
 function demo(){const s=(type,fields,next)=>({type,fields,...(next?{next:{block:next}}:{})});const chain=a=>a.reduceRight((n,b)=>({...b,...(n?{next:{block:n}}:{})}),null);
  const body=chain([s('cr_movj',{P:'P1'}),s('cr_movj_off',{P:'P2',X:0,Y:0,Z:160}),s('cr_movl_off',{P:'P2',X:0,Y:0,Z:80}),s('cr_grip',{V:'ON'}),s('cr_movl_off',{P:'P2',X:0,Y:0,Z:160}),
   s('cr_movj_off',{P:'P3',X:0,Y:0,Z:80}),s('cr_movl',{P:'P3'}),s('cr_grip',{V:'OFF'}),s('cr_movl_off',{P:'P3',X:0,Y:0,Z:80}),s('cr_movj',{P:'P1'})]);
  return{blocks:{languageVersion:0,blocks:[{type:'cr_start',x:30,y:30,next:{block:body}}]}}}
 async function load(){if(ld)return ld;ld=(async()=>{await loadJs(CDN+'blockly_compressed.js');await loadJs(CDN+'blocks_compressed.js');await loadJs(CDN+'lua_compressed.js')})();return ld}
 async function inject(){const l=I18N.lang;if(lang!==l){await loadJs(CDN+`msg/${l}.js`);lang=l}const B=Blockly;defs();const st=ws?B.serialization.workspaces.save(ws):ST.blocks||demo();if(ws){ws.dispose();ws=null}$('#crBlkMsg').hidden=true;
  ws=B.inject($('#crBlk'),{toolbox:toolbox(),renderer:'zelos',media:CDN+'media/',sounds:false,trashcan:true,zoom:{controls:true,wheel:true,startScale:0.8},grid:{spacing:24,length:2,colour:'#e3e8ef',snap:true},move:{scrollbars:true,drag:true,wheel:false}});
  try{B.serialization.workspaces.load(st,ws)}catch(e){log('No se pudo cargar el programa de bloques guardado: '+e.message,'warn');B.serialization.workspaces.load(demo(),ws)}
  ws.addChangeListener(ev=>{if(ev.isUiEvent||busy)return;ST.blocks=B.serialization.workspaces.save(ws);genLua();save()});genLua();ST.blocks=B.serialization.workspaces.save(ws);BLo.ws=ws}
 async function show(){if(busy)return;busy=true;try{await load();if(!ws||lang!==I18N.lang)await inject();Blockly.svgResize(ws)}catch(e){$('#crBlkMsg').hidden=false;$('#crBlkMsg').textContent=tr('No se pudo cargar el editor de bloques (necesita conexión a internet). Usa el script en Lua.')}finally{busy=false}}
 function gen(){if(!ws)return;const L=window.lua.luaGenerator;L.init(ws);const tops=ws.getTopBlocks(true),st=tops.filter(b=>b.type==='cr_start');let c='';
  if(st.length){for(const b of tops)if(b.type==='cr_start'||b.type.startsWith('procedures_def')){const x=L.blockToCode(b);c+=Array.isArray(x)?'':x}c=L.finish(c)}else c=L.workspaceToCode(ws);ST.blocksLua=c;const pre=$('#crBlkLua');if(pre)pre.textContent=c}
 function reset(){if(ws){busy=true;ws.clear();Blockly.serialization.workspaces.load(demo(),ws);busy=false;ST.blocks=Blockly.serialization.workspaces.save(ws);gen()}}
 const BLo={show,gen,reset,ws:null,relang:()=>{if(ws&&page==='blocks'&&open)show()}};return BLo})();
const genLua=()=>BL.gen();
window.addEventListener('ur3lang',()=>{BL.relang();renderTop();renderJog();renderRun()});
window.addEventListener('resize',()=>{if(BL.ws&&open)Blockly.svgResize(BL.ws)});
/* ---------- abrir / cerrar ---------- */
function openEnv(){if(open)return;open=true;root.hidden=false;renderTop();renderJog();renderRun();renderLog();show(page==='script'&&ST.prog==='blocks'&&!logs.length?'blocks':page);if(!logs.length)log('Entorno del CR5 listo. Pulsa «Habilitar» y después ▶ para ejecutar el ejemplo.')}
function close(){open=false;root.hidden=true;$('#crPop').hidden=true}
document.addEventListener('keydown',e=>{if(open&&e.key==='Escape'&&!$('#crPop').hidden)$('#crPop').hidden=true});
function hit(e,cam,el){const b=el.getBoundingClientRect(),rc=new THREE.Raycaster();rc.setFromCamera(new THREE.Vector2((e.clientX-b.left)/b.width*2-1,-(e.clientY-b.top)/b.height*2+1),cam);return rc.intersectObjects(hitObjs(),true)[0]||null}
draw();renderTop();renderJog();
return{tick,open:openEnv,close,hit,src,dst,val,clearIn,setIn,get isOpen(){return open},ST,RUN,fk,ik,m2p,p2m,curPose,runProg,stopAll,LUA,BL,show}})();
if(CR5&&window.UR3SIM){window.CR5=CR5;window.UR3SIM.CR5=CR5;if(window.UR3SIM.renderRSel)window.UR3SIM.renderRSel()}
