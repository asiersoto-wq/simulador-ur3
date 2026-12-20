{
const $=s=>document.querySelector(s),$$=s=>[...document.querySelectorAll(s)];
const PI=Math.PI,d2r=PI/180,r2d=180/PI;
if(!window.THREE){$('#loading').textContent='No se pudo cargar el motor 3D (three.js). Recarga la página.';throw new Error('THREE')}
$('#loading').remove();
const CAM_Z=0.0135,SENS=[0,0.0357,0.0135],HFOV=2*Math.atan(180/347),VFOV=2*Math.atan(135/347);
const PW=0.05,PD=0.03,PH=0.025,SNAP_C=[-0.31,0.06,0.29],PAL0={x:-0.10,y:-0.22};
/* formas y colores de pieza (Instalación > Piezas); las medidas coinciden con las formas del método paramétrico de Cam Locate */
const PSH={rect:{L:0.05,W:0.03,r:0},sq:{L:0.04,W:0.04,r:0},cyl:{L:0.04,W:0.04,r:0.02},ring:{L:0.04,W:0.04,r:0.02,ri:0.01}},PSHN={rect:'Rectángulo 50 × 30',sq:'Cuadrado 40 × 40',cyl:'Cilindro Ø40',ring:'Anillo Ø40/Ø20'};
const PCOL={nar:0xf08a24,roj:0xc62828,neg:0x2a2c2f,pla:0xb4bac0},PCOLN={nar:'Naranja',roj:'Rojo',neg:'Negro',pla:'Plateado'};
const pdim=p=>PSH[p&&p.sh]||PSH.rect;
const DEF_PARTS=[{x:0.32,y:-0.08,a:15*d2r},{x:0.25,y:-0.03,a:-30*d2r},{x:0.365,y:-0.035,a:60*d2r}];
const HOME=[0,-90,0,-90,0,0].map(v=>v*d2r),READY=[0,-90,90,-90,-90,0].map(v=>v*d2r);
const JN=['Base','Hombro','Codo','Muñeca 1','Muñeca 2','Muñeca 3'];
const SH={parts:[],pid:1,cone:true,trail:true};
const S0=()=>({q:READY.slice(),tcpZ:0.15,grip:true,gw:0.085,held:null,parts:[],pid:1,tilt:0,payload:0.3,frame:'base',jog:null,jj:null,jogV:50,running:false,paused:false,step:false,speed:0.6,power:false,pw:'off',manual:false,estop:false,sgStop:false,recov:false,cone:true,trail:true,det:null,err:'',warn:'',col:false,DO:Array(8).fill(false),DI:Array(8).fill(false),CI:Array(8).fill(false),CO:Array(8).fill(false),TDO:[false,false],AI:[0,0],AIm:['V','V'],AO:[4,4],AOm:['I','I'],TAI:[0,0],home:null,ivars:[],inst:{},t0:0,tRun:0});
let S,CUR=null,UIR=null;const ROBOTS=[];
/* piezas vistas desde la base de cada robot (el robot 1 está en el origen del mundo) */
const RAW=Symbol('raw');
/* MNT: el marco Base de PolyScope (= DH 0, como get_forward_kin de URSim) está girado 180° respecto al montaje r.base de la escena */
const MNT=PI,ma=r=>r.base.a+MNT;
function w2l(r,p){const c=Math.cos(ma(r)),n=Math.sin(ma(r)),dx=p.x-r.base.x,dy=p.y-r.base.y,a=p.a-ma(r);return{x:c*dx+n*dy,y:-n*dx+c*dy,a:Math.atan2(Math.sin(a),Math.cos(a))}}
function l2w(r,l){const c=Math.cos(ma(r)),n=Math.sin(ma(r));return{x:r.base.x+c*l.x-n*l.y,y:r.base.y+n*l.x+c*l.y,a:l.a+ma(r)}}
function pxy(r,p){let x=r.pxc.get(p);if(x)return x;x=new Proxy(p,{get(t,k){if(k===RAW)return t;if(k==='x'||k==='y'||k==='a')return w2l(r,t)[k];return t[k]},
 set(t,k,v){if(k==='x'||k==='y'||k==='a'){const l=w2l(r,t);l[k]=v;Object.assign(t,l2w(r,l));return true}t[k]=v;return true}});r.pxc.set(p,x);return x}
const unpx=p=>(p&&p[RAW])||p;
function makeS(r){const o=S0();delete o.parts;delete o.pid;delete o.cone;delete o.trail;
 for(const k of['pid','cone','trail'])Object.defineProperty(o,k,{get:()=>SH[k],set:v=>{SH[k]=v},enumerable:true});
 Object.defineProperty(o,'parts',{get:()=>SH.parts.map(p=>pxy(r,p)),set:v=>{SH.parts=v.map(p=>p[RAW]||{...p,...l2w(r,p)})},enumerable:true});
 o.DIw=Array(8).fill(false);o.CIw=Array(8).fill(false);return o}
let V={},CAMX={};
const tcpM=()=>K.tr(0,0,S.tcpZ);
const ad=(p,z,s)=>[p[0]+z[0]*s,p[1]+z[1]*s,p[2]+z[2]*s];
const apply=(T,v)=>[T[0]*v[0]+T[1]*v[1]+T[2]*v[2]+T[3],T[4]*v[0]+T[5]*v[1]+T[6]*v[2]+T[7],T[8]*v[0]+T[9]*v[1]+T[10]*v[2]+T[11]];
const down=(x,y,z,yaw)=>K.mul(K.tr(x,y,z),K.mul(K.rz(yaw),K.rx(PI)));
const partT=p=>K.mul(K.tr(p.x,p.y,0),K.rz(p.a));
const wrapH=a=>((a+PI/2)%PI+PI)%PI-PI/2;
const esc=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const mm=v=>(v*1000).toFixed(1),f1=v=>v.toFixed(1).replace('.',',');

/* ================= escena 3D ================= */
const stage=$('#stage'),view=$('#view');
const R=new THREE.WebGLRenderer({canvas:view,antialias:true});
R.setPixelRatio(Math.min(devicePixelRatio,2));R.shadowMap.enabled=true;R.shadowMap.type=THREE.PCFSoftShadowMap;R.outputEncoding=THREE.sRGBEncoding;
const R2=new THREE.WebGLRenderer({canvas:$('#camView'),antialias:true});R2.setPixelRatio(1);R2.setSize(320,240,false);R2.outputEncoding=THREE.sRGBEncoding;R2.setClearColor(0x30353a);
const scene=new THREE.Scene();
const cam=new THREE.PerspectiveCamera(38,1,0.01,30);cam.layers.enable(1);
scene.add(new THREE.HemisphereLight(0xffffff,0x6f757b,0.55));
const sun=new THREE.DirectionalLight(0xffffff,0.62);sun.position.set(1.0,2.4,1.4);sun.castShadow=true;sun.shadow.mapSize.set(2048,2048);
Object.assign(sun.shadow.camera,{left:-2.6,right:2.6,top:2.6,bottom:-2.6,near:0.5,far:9});sun.position.set(1.6,3.8,2.2);sun.shadow.mapSize.set(3072,3072);sun.shadow.bias=-0.0004;scene.add(sun);
// wg: mundo (Z hacia arriba, suelo de la nave); rg: célula de los UR (mesa, brazos, piezas), que se puede mover en la vista general
const wg=new THREE.Group();wg.rotation.x=-PI/2;scene.add(wg);const rg=new THREE.Group();wg.add(rg);
const CELL={x:0,y:0,z:0,a:0};
function cellM(){const c=Math.cos(CELL.a),s=Math.sin(CELL.a);return[c,-s,0,CELL.x,s,c,0,CELL.y,0,0,1,CELL.z,0,0,0,1]}
// punto o dirección en las coordenadas de la escena con la célula en su sitio original → mundo (cámara de la consola)
const cellW=v=>{const c=Math.cos(CELL.a),s=Math.sin(CELL.a);return new THREE.Vector3(v.x*c+v.z*s+CELL.x,v.y+CELL.z,-v.x*s+v.z*c-CELL.y)};
const cellD=(v,inv)=>{const a=inv?-CELL.a:CELL.a,c=Math.cos(a),s=Math.sin(a);return v.set(v.x*c+v.z*s,v.y,-v.x*s+v.z*c)};
function setCell(p){Object.assign(CELL,p);rg.position.set(CELL.x,CELL.y,CELL.z);rg.rotation.set(0,0,CELL.a);rg.updateMatrixWorld(true);if(typeof applyCam==='function')applyCam()}
const M=(c,o={})=>new THREE.MeshStandardMaterial({color:c,roughness:0.55,metalness:0.12,...o});
const mGray=M(0xd3d7da),mBlue=M(0x2f86c8,{roughness:0.4}),mDark=M(0x34393f),mBlack=M(0x17191c,{roughness:0.35,metalness:0.3}),mLens=M(0x0f2a40,{roughness:0.08,metalness:0.7}),mTable=M(0xc8cbc4,{roughness:0.9,metalness:0}),mLeg=M(0x8c9298),mPart=M(0xf08a24,{roughness:0.5}),mSteel=M(0xa0a7ad,{metalness:0.6,roughness:0.3});
const box=(w,d,h,mat,x,y,z,par=rg)=>{const m=new THREE.Mesh(new THREE.BoxGeometry(w,d,h),mat);m.position.set(x,y,z);m.castShadow=m.receiveShadow=true;par.add(m);return m};
box(1.1,1.2,0.04,mTable,0.2,0,-0.02).castShadow=false;
for(const[x,y]of[[-0.3,-0.55],[0.7,-0.55],[-0.3,0.55],[0.7,0.55]])box(0.05,0.05,0.72,mLeg,x,y,-0.4);
const grid=new THREE.GridHelper(1.0,20,0x9aa0a6,0xb9bec2);grid.rotation.x=PI/2;grid.position.set(0.2,0,0.0006);grid.material.transparent=true;grid.material.opacity=0.45;rg.add(grid);
const geoC=new THREE.CylinderGeometry(1,1,1,40),Yv=new THREE.Vector3(0,1,0),va=new THREE.Vector3(),vb=new THREE.Vector3(),vd=new THREE.Vector3();
const L1=0.12,L2=0.027,P=(F,i)=>K.pos(F[i]),Z=(F,i)=>K.col(F[i],2);
function placeCyl(o,a,b){va.fromArray(a);vb.fromArray(b);vd.subVectors(vb,va);const L=vd.length();o.m.position.addVectors(va,vb).multiplyScalar(0.5);o.m.quaternion.setFromUnitVectors(Yv,vd.normalize());o.m.scale.set(o.r,L,o.r)}
function setTilt(t){S.tilt=t;cm.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(new THREE.Vector3(1,0,0),new THREE.Vector3(0,-Math.cos(t),-Math.sin(t)),new THREE.Vector3(0,Math.sin(t),-Math.cos(t))))}
const partMeshes=new Map(),geoP=new THREE.BoxGeometry(PW,PD,PH),edP=new THREE.EdgesGeometry(geoP),mEd=new THREE.LineBasicMaterial({color:0x6b3200}),mEdL=new THREE.LineBasicMaterial({color:0x8a9096});
const CALB={on:false,mesh:null,x:0,y:0,a:0,rob:null};/* placa de calibración de la Wrist Camera */
const pGeo={},pMat={};
function partGeo(sh){if(pGeo[sh])return pGeo[sh];const d=PSH[sh]||PSH.rect;let g;
 if(sh==='cyl')g=new THREE.CylinderGeometry(d.r,d.r,PH,40).rotateX(PI/2);
 else if(sh==='ring'){const o=new THREE.Shape();o.absarc(0,0,d.r,0,2*PI,false);const h=new THREE.Path();h.absarc(0,0,d.ri,0,2*PI,true);o.holes.push(h);g=new THREE.ExtrudeGeometry(o,{depth:PH,bevelEnabled:false,curveSegments:40});g.translate(0,0,-PH/2)}
 else g=sh==='rect'||!PSH[sh]?geoP:new THREE.BoxGeometry(d.L,d.W,PH);
 return pGeo[sh]={g,e:g===geoP?edP:new THREE.EdgesGeometry(g,30)}}
const partMat=c=>!PCOL[c]||c==='nar'?mPart:pMat[c]||(pMat[c]=M(PCOL[c],c==='pla'?{roughness:0.3,metalness:0.6}:{roughness:0.5}));
function partMesh(p){p=unpx(p);const key=(p.sh||'rect')+'/'+(p.col||'nar');let g=partMeshes.get(p.id);if(g&&g.userData.k!==key){rg.remove(g);partMeshes.delete(p.id);g=null}
 if(!g){g=new THREE.Group();g.userData.k=key;const G=partGeo(p.sh||'rect'),b=new THREE.Mesh(G.g,partMat(p.col||'nar'));b.position.z=PH/2;b.castShadow=b.receiveShadow=true;b.add(new THREE.LineSegments(G.e,p.col==='neg'?mEdL:mEd));g.add(b);rg.add(g);partMeshes.set(p.id,g)}g.visible=!CALB.on;return g}
function syncMeshes(){for(const[id,g]of partMeshes)if(!SH.parts.some(p=>p.id===id)){rg.remove(g);partMeshes.delete(id)}}
function trail(p){if(!S.trail)return;if(trLast&&Math.hypot(p[0]-trLast[0],p[1]-trLast[1],p[2]-trLast[2])<0.002)return;if(trN>=TN)trN=0;trG.attributes.position.array.set(p,trN*3);trN++;trG.setDrawRange(0,trN);trG.attributes.position.needsUpdate=true;trLast=p}
const clearTrail=()=>{trN=0;trLast=null;trG.setDrawRange(0,0)};
const TN=4000;
function build3D(G){
const baseAx=new THREE.AxesHelper(0.15);baseAx.position.z=0.002;baseAx.layers.set(1);G.add(baseAx);
const palG=new THREE.Group();G.add(palG);
const LINKS=[
 [mGray,0.064,F=>[P(F,0),ad(P(F,0),Z(F,0),0.07)]],[mBlue,0.065,F=>[ad(P(F,0),Z(F,0),0.07),ad(P(F,0),Z(F,0),0.078)]],[mGray,0.046,F=>[ad(P(F,0),Z(F,0),0.078),ad(P(F,1),Z(F,0),0.046)]],
 [mGray,0.046,F=>[ad(P(F,1),Z(F,1),-0.05),ad(P(F,1),Z(F,1),L1+0.045)]],[mBlue,0.047,F=>[ad(P(F,1),Z(F,1),L1+0.045),ad(P(F,1),Z(F,1),L1+0.055)]],[mGray,0.034,F=>[ad(P(F,1),Z(F,1),L1),ad(P(F,2),Z(F,1),L1)]],
 [mGray,0.038,F=>[ad(P(F,2),Z(F,2),L2-0.04),ad(P(F,2),Z(F,2),L1+0.04)]],[mBlue,0.039,F=>[ad(P(F,2),Z(F,2),L2-0.05),ad(P(F,2),Z(F,2),L2-0.04)]],[mGray,0.028,F=>[ad(P(F,2),Z(F,2),L2),ad(P(F,3),Z(F,2),L2)]],
 [mGray,0.032,F=>[ad(P(F,3),Z(F,3),L2-0.035),ad(P(F,4),Z(F,3),0.035)]],[mBlue,0.033,F=>[ad(P(F,4),Z(F,3),0.035),ad(P(F,4),Z(F,3),0.043)]],
 [mGray,0.032,F=>[ad(P(F,4),Z(F,4),-0.035),ad(P(F,5),Z(F,4),0.035)]],[mBlue,0.033,F=>[ad(P(F,4),Z(F,4),-0.043),ad(P(F,4),Z(F,4),-0.035)]],
 [mGray,0.032,F=>[ad(P(F,5),Z(F,5),-0.035),ad(P(F,6),Z(F,5),-0.008)]],[mSteel,0.031,F=>[ad(P(F,6),Z(F,5),-0.008),P(F,6)]]
].map(([mat,r,fn])=>{const m=new THREE.Mesh(geoC,mat);m.castShadow=m.receiveShadow=true;G.add(m);return{m,r,fn}});
const fl=new THREE.Group();fl.matrixAutoUpdate=false;G.add(fl);
const zc=(mat,r,z0,z1,x=0,y=0,par=fl)=>{const m=new THREE.Mesh(geoC,mat);m.rotation.x=PI/2;m.scale.set(r,z1-z0,r);m.position.set(x,y,(z0+z1)/2);m.castShadow=true;par.add(m);return m};
zc(mBlack,0.0375,-0.0089,CAM_Z);zc(mDark,0.0125,CAM_Z,0.0152,0,SENS[1]);zc(mLens,0.0085,CAM_Z,0.0168,0,SENS[1]);box(0.012,0.014,0.012,mDark,0,-0.042,0.0,fl);
const gg=new THREE.Group();fl.add(gg);
zc(mDark,0.031,CAM_Z,0.0235,0,0,gg);box(0.082,0.04,0.064,mDark,0,0,0.0555,gg);box(0.084,0.042,0.008,mBlack,0,0,0.08,gg);
const fing=[-1,1].map(s=>{const g=new THREE.Group();gg.add(g);box(0.012,0.022,0.0755,mSteel,s*0.006,0,0.12575,g);return g});
const tcpAx=new THREE.AxesHelper(0.05);tcpAx.layers.set(1);fl.add(tcpAx);
const wc=new THREE.PerspectiveCamera(VFOV*r2d,4/3,0.005,4);const cm=new THREE.Group();cm.position.set(...SENS);fl.add(cm);cm.add(wc);
const frG=new THREE.BufferGeometry();frG.setAttribute('position',new THREE.BufferAttribute(new Float32Array(48),3));
const frL=new THREE.LineSegments(frG,new THREE.LineBasicMaterial({color:0x0B63A6}));frL.layers.set(1);frL.frustumCulled=false;scene.add(frL);
const fpG=new THREE.BufferGeometry();fpG.setAttribute('position',new THREE.BufferAttribute(new Float32Array(12),3));fpG.setIndex([0,1,2,0,2,3]);
const fpM=new THREE.Mesh(fpG,new THREE.MeshBasicMaterial({color:0x2f86c8,transparent:true,opacity:0.18,side:THREE.DoubleSide,depthWrite:false}));fpM.layers.set(1);fpM.frustumCulled=false;scene.add(fpM);
const featAx=new THREE.AxesHelper(0.06);featAx.layers.set(1);featAx.visible=false;G.add(featAx);
const TN=4000,trG=new THREE.BufferGeometry();trG.setAttribute('position',new THREE.BufferAttribute(new Float32Array(TN*3),3));trG.setDrawRange(0,0);
const trL=new THREE.Line(trG,new THREE.LineBasicMaterial({color:0xf08a24}));trL.layers.set(1);trL.frustumCulled=false;G.add(trL);
const ring=new THREE.Mesh(new THREE.RingGeometry(0.085,0.1,48),new THREE.MeshBasicMaterial({color:0x2f86c8,transparent:true,opacity:0.85,side:THREE.DoubleSide,depthWrite:false}));ring.position.z=0.0015;ring.visible=false;G.add(ring);
return{baseAx,palG,LINKS,fl,gg,fing,tcpAx,wc,cm,frG,frL,fpG,fpM,featAx,trG,trL,ring}}
let baseAx,palG,LINKS,fl,gg,fing,tcpAx,wc,cm,frG,frL,fpG,fpM,featAx,trG,trL,ring,RG,trN=0,trLast=null;


/* ================= robots ================= */
let FK,mo=null,waits=[],root,sel='n0',cur=null,undoS=[],redoS=[],events=[],evPrev=new Map(),pendEv=[],timers={},untilHit=null,PN,JA,JI,qPrev=null,ctlT=24;
const SW={S:[()=>S,v=>S=v],V:[()=>V,v=>V=v],CAMX:[()=>CAMX,v=>CAMX=v],FK:[()=>FK,v=>FK=v],mo:[()=>mo,v=>mo=v],waits:[()=>waits,v=>waits=v],root:[()=>root,v=>root=v],sel:[()=>sel,v=>sel=v],cur:[()=>cur,v=>cur=v],undoS:[()=>undoS,v=>undoS=v],redoS:[()=>redoS,v=>redoS=v],
 events:[()=>events,v=>events=v],evPrev:[()=>evPrev,v=>evPrev=v],pendEv:[()=>pendEv,v=>pendEv=v],timers:[()=>timers,v=>timers=v],untilHit:[()=>untilHit,v=>untilHit=v],PN:[()=>PN,v=>PN=v],JA:[()=>JA,v=>JA=v],JI:[()=>JI,v=>JI=v],qPrev:[()=>qPrev,v=>qPrev=v],ctlT:[()=>ctlT,v=>ctlT=v],
 trN:[()=>trN,v=>trN=v],trLast:[()=>trLast,v=>trLast=v],RG:[()=>RG,v=>RG=v],baseAx:[()=>baseAx,v=>baseAx=v],palG:[()=>palG,v=>palG=v],LINKS:[()=>LINKS,v=>LINKS=v],fl:[()=>fl,v=>fl=v],gg:[()=>gg,v=>gg=v],fing:[()=>fing,v=>fing=v],tcpAx:[()=>tcpAx,v=>tcpAx=v],wc:[()=>wc,v=>wc=v],cm:[()=>cm,v=>cm=v],
 frG:[()=>frG,v=>frG=v],frL:[()=>frL,v=>frL=v],fpG:[()=>fpG,v=>fpG=v],fpM:[()=>fpM,v=>fpM=v],featAx:[()=>featAx,v=>featAx=v],trG:[()=>trG,v=>trG=v],trL:[()=>trL,v=>trL=v],ring:[()=>ring,v=>ring=v]};
function activate(r){if(!r||CUR===r)return;if(CUR)for(const k in SW)CUR.v[k]=SW[k][0]();CUR=r;for(const k in SW)SW[k][1](r.v[k])}
function withRobot(r,fn){const p=CUR;activate(r);try{return fn()}finally{activate(p)}}
const baseM=r=>K.mul(K.tr(r.base.x,r.base.y,0),K.rz(ma(r)));
function placeBase(r){r.v.RG.position.set(r.base.x,r.base.y,0);r.v.RG.rotation.set(0,0,ma(r))}
function createRobot(base){const i=ROBOTS.length,r={i,name:'Robot '+(i+1),base:{...base},pxc:new WeakMap(),last:performance.now(),heldId:null,heldM:null,g:null,st:null};
 const G=new THREE.Group();rg.add(G);const o=build3D(G);
 r.v={...o,RG:G,S:null,V:{},CAMX:{},FK:null,mo:null,waits:[],root:fill({id:0,t:'root',name:'programa_robot'+(i+1)}),sel:'n0',cur:null,undoS:[],redoS:[],events:[],evPrev:new Map(),pendEv:[],timers:{},untilHit:null,
  PN:makePN(i),JA:[25.5,25,24.5,24,23.5,23],JI:[0,0,0,0,0,0],qPrev:null,ctlT:24,trN:0,trLast:null};
 r.v.S=makeS(r);ROBOTS.push(r);placeBase(r);withRobot(r,()=>{setTilt(0);FK=K.fk(S.q,tcpM())});return r}
const heldElse=id=>ROBOTS.some(r=>r!==CUR&&r.heldId===id);
/* ================= cinemática ================= */
function check(q){const{F,tool}=K.fk(q,tcpM());const f=F[6];const pts=[apply(f,[0,0,CAM_Z])];if(S.grip)pts.push(apply(f,[0.045,0,0.16]),apply(f,[-0.045,0,0.16]),apply(f,[0,0,0.163]));
 let col=pts.some(p=>p[2]<-0.001)||[2,3,4,5,6].some(i=>F[i][11]<0.03);
 if(S.held){const T=K.mul(f,S.held.rel),hd=pdim(S.held.mps?null:S.parts.find(x=>x.id===S.held.id));for(const c of[[1,1],[1,-1],[-1,1],[-1,-1]])if(apply(T,[c[0]*hd.L/2,c[1]*hd.W/2,0])[2]<-0.002)col=true}
 return{F,tool,col,saf:safV(q,F)}}
function setQ(q,strict){const c=check(q);if(strict&&c.col)throw new Error('Parada de protección: colisión con la mesa');if(strict&&!S.recov&&K.clampGap(q)<0.028&&K.clampGap(q)<K.clampGap(S.q))throw new Error('Parada de protección C403A0: peligro de pinzamiento entre el brazo inferior y la brida de la herramienta del robot');if(strict&&c.saf&&safW(S.q,q))throw new Error('Parada de protección: '+c.saf);S.q=q;FK=c;S.col=c.col;if(S.recov&&!c.saf){S.recov=false;log('Brazo dentro de los límites: fin del modo de recuperación','o')}}
function sing(q){const w=[];if(Math.abs(Math.sin(q[4]))<0.035)w.push('muñeca');if(Math.abs(Math.sin(q[2]))<0.035)w.push('codo');const p=K.pos(FK.F[5]);if(Math.abs(Math.hypot(p[0],p[1])-K.D[3])<0.02)w.push('hombro');return w}
function ikAny(T,seeds){for(const s of seeds){const r=K.ik(T,s,tcpM());if(r.ok)for(const q of r.sols)if(!check(q).col&&K.clampGap(q)>=0.028)return q}return null}
const toolOf=(q,tcp)=>K.fk(q,tcp||tcpM()).tool;

/* ================= movimiento ================= */
function trap(D,v,a){D=Math.abs(D);if(D<1e-9||v<=0)return{T:0.05,f:()=>1};a=Math.max(a,1e-6);const ta=v/a,da=0.5*a*ta*ta;
 if(2*da>=D){const tp=Math.sqrt(D/a),T=2*tp;return{T,f:t=>{t=Math.min(Math.max(t,0),T);return(t<tp?0.5*a*t*t:D-0.5*a*(T-t)**2)/D}}}
 const tc=(D-2*da)/v,T=2*ta+tc;return{T,f:t=>{t=Math.min(Math.max(t,0),T);return(t<ta?0.5*a*t*t:t<ta+tc?da+v*(t-ta):D-0.5*a*(T-t)**2)/D}}}
const cosP=T=>({T,f:t=>0.5-0.5*Math.cos(PI*Math.min(1,t/T))});
function tween(pr,step,o={}){return new Promise((res,rej)=>{mo={T:Math.max(pr.T,0.05),f:pr.f,t:0,step,res,rej,real:o.real,until:o.until}})}
function stopMotion(msg){if(mo){const r=mo.rej;mo=null;r(new Error(msg))}}
function waitSec(sec,ifw){return new Promise((res,rej)=>waits.push({left:+sec||0,res,rej,ifw}))}
/* URControl limita cada articulación a (límite de seguridad de velocidad − 0,2 rad/s): con 191 °/s el codo no pasa de π rad/s (medido en URSim 5.26) */
function jCap(){const C=safCur(),red=isRed();return(red?C.jvR:C.jvN).map(v=>Math.max(0.05,v*d2r-0.2))}
const JLIM=6.3355451848;/* ±363°, joint_size*_eseries.conf */
function moveJ(qt,v=60,a=80,until){const q0=S.q.slice();qt.forEach((x,i)=>{if(Math.abs(x)>JLIM)throw new Error(`Argumento de entrada no válido: movej: la posición ${x.toFixed(4)} de la articulación ${i} está fuera de los límites de la articulación`)});
 const Dq=qt.map((x,i)=>Math.abs(x-q0[i])),D=Math.max(...Dq),cap=jCap();let vv=v*d2r;if(D>1e-9)Dq.forEach((d,i)=>{if(d>1e-9)vv=Math.min(vv,cap[i]*D/d)});
 const at=s=>q0.map((x,i)=>x+(qt[i]-x)*s);let pr=trap(D,vv,a*d2r);for(let it=0;it<3;it++){const k=momScale(pr,at);if(k<=1.0001)break;vv/=k*1.003;pr=trap(D,vv,a*d2r)}return tween(pr,s=>setQ(at(s),true),{until})}
function lineProf(dist,ang,v,a){const p1=trap(dist,v,a),p2=trap(ang,1.05,1.4);return p1.T>=p2.T?p1:p2}
/* ===== dinámica (pares, corrientes, momento, potencia, fuerza) como URControl ===== */
const PART_KG=0.05;/* masa de cada pieza naranja */
const toolKg=()=>(S.grip?0.3:0.1)+(S.held?PART_KG:0);/* carga real: pinza+cámara (0,3 kg) o solo cámara, más la pieza agarrada */
const cogM=()=>[0,1,2].map(i=>(+(S.inst['cog'+i]??(i===2?60:0))||0)/1000);
const momCap=()=>{const L=limVals(safCur(),isRed());return Math.max(0.5,L.mo-2.2)};/* URSim: con límite 4 → 1,8; con 8 → 5,6 kg·m/s */
function dynTick(dt){if(!(dt>0))return;const q=S.q,D0=S.dy||(S.dy={qp:q.slice(),qd:[0,0,0,0,0,0],qdd:[0,0,0,0,0,0]});
 const qd=q.map((v,i)=>(v-D0.qp[i])/dt),qdd=qd.map((v,i)=>(v-D0.qd[i])/dt);D0.qp=q.slice();
 D0.qdd=D0.qdd.map((a,i)=>a+(qdd[i]-a)*0.35);D0.qd=qd;if(!S.power){Object.assign(D0,{tau:[0,0,0,0,0,0],cur:[0,0,0,0,0,0],mom:0,pmec:0,pelec:0,force:0});return}
 const r=K.dyn(q,qd,D0.qdd,S.payload,cogM());Object.assign(D0,r);D0.force=Math.abs(toolKg()-S.payload)*9.82;D0.momMax=Math.max(D0.momMax||0,r.mom);D0.powMax=Math.max(D0.powMax||0,r.pmec)}
/* escala de tiempo para no pasar del tope de momento (el momento es proporcional a la velocidad) */
/* como URControl, se baja la velocidad de crucero (no se estira el perfil entero) */
function momScale(pr,qAt){const cap=momCap(),N=Math.min(120,Math.max(16,Math.ceil(pr.T*40)));let k=1,qa=qAt(0);
 for(let n=1;n<=N;n++){const t=pr.T*n/N,qb=qAt(pr.f(t));if(!qb)break;const dt=pr.T/N,qd=qb.map((v,i)=>(v-qa[i])/dt);const m=K.momentum(qb,qd,S.payload,cogM());if(m>cap)k=Math.max(k,m/cap);qa=qb}
 return k}
const SING_MSG='Parada de protección C154A0: posición en singularidad. El robot no puede realizar un movimiento lineal cerca de una singularidad; use MoverJ o cambie el movimiento';
function ikStep(T,tcp){const r=K.ik(T,S.q,tcp);if(!r.ok)throw new Error('MoveL: el robot no puede alcanzar esta posición (sin solución de cinemática inversa)');
 if(K.singOf(r.q).length&&!K.singOf(S.q).length||Math.max(...r.q.map((x,i)=>Math.abs(x-S.q[i])))>0.3)throw new Error(SING_MSG);setQ(r.q,true)}
/* perfil de MoverL estirado si alguna articulación superaría su tope (como el planificador de URControl) */
function capLine(mk,v,pathAt,tcp){let pr=mk(v);for(let it=0;it<3;it++){const cap=jCap();let qa=S.q.slice(),k=1;const N=Math.min(200,Math.max(20,Math.ceil(pr.T*50)));
 for(let n=1;n<=N;n++){const t=pr.T*n/N,r=K.ik(pathAt(pr.f(t)),qa,tcp);if(!r.ok)break;const dt=pr.T/N;r.q.forEach((x,i)=>{const w=Math.abs(x-qa[i])/dt;if(w>cap[i])k=Math.max(k,w/cap[i])});qa=r.q}
 let qs=S.q.slice();k=Math.max(k,momScale(pr,s=>{const r=K.ik(pathAt(s),qs,tcp);if(!r.ok)return null;qs=r.q;return r.q}));if(k<=1.0001)break;v/=k*1.003;pr=mk(v)}return pr}
function moveL(Tt,v=0.25,a=1.2,until,tcp=tcpM()){const T0=K.fk(S.q,tcp).tool,p0=K.pos(T0),p1=K.pos(Tt),q0=K.m2q(T0),q1=K.m2q(Tt);const dist=Math.hypot(p1[0]-p0[0],p1[1]-p0[1],p1[2]-p0[2]);const dot=Math.min(1,Math.abs(q0.reduce((s,x,i)=>s+x*q1[i],0))),ang=2*Math.acos(dot);
 const at=s=>K.q2m(K.slerp(q0,q1,s),p0.map((x,i)=>x+(p1[i]-x)*s));return tween(capLine(vv=>lineProf(dist,ang,vv,a),v,at,tcp),s=>ikStep(at(s),tcp),{until})}
function graspable(){if(!S.grip)return null;const T=FK.tool,p=K.pos(T),z=K.col(T,2),x=K.col(T,0);if(z[2]>-0.95||p[2]<0.003||p[2]>PH+0.004)return null;
 return S.parts.find(c=>{if(heldElse(c.id)||Math.hypot(p[0]-c.x,p[1]-c.y)>=0.012)return false;if(pdim(c).r)return true;const cy=Math.abs(x[0]*-Math.sin(c.a)+x[1]*Math.cos(c.a));return cy>Math.cos(12*d2r)||c.sh==='sq'&&cy<Math.sin(12*d2r)})||null}
function gripper(close){const g0=S.gw;let g1=0.085;
 if(close){const p=graspable();const m=!p&&S.grip&&window.MPS?MPS.grab('R'+(CUR.i+1),K.mul(cellM(),K.mul(baseM(CUR),FK.tool))):null;if(p){g1=pdim(p).W;S.held={id:p.id,rel:K.mul(K.inv(FK.F[6]),partT(p))};log(`Pinza cerrada: pieza ${p.id} agarrada`,'o')}else if(m){g1=m.w;S.held={id:m.id,mps:1,rel:K.mul(K.inv(FK.F[6]),K.mul(K.inv(K.mul(cellM(),baseM(CUR))),m.M))};log(`Pinza cerrada: pieza MPS ${m.id.slice(1)} agarrada`,'o')}else{g1=0;log('Pinza cerrada sin pieza')}}
 else if(S.held){const id=S.held.id;release();log(`Pinza abierta: pieza ${id} soltada`)}
 return tween(cosP(0.6),s=>{S.gw=g0+(g1-g0)*s},{real:true})}
function release(){const T=K.mul(FK.F[6],S.held.rel);if(S.held.mps){const id=S.held.id;S.held=null;if(window.MPS){const w=MPS.release(id,K.mul(cellM(),K.mul(baseM(CUR),T)));if(w==='mag')log('Pieza MPS metida en el almacén');else if(w==='belt')log('Pieza MPS dejada en la cinta')}if(window.MPS)MPS.save();return}const p=S.parts.find(x=>x.id===S.held.id);S.held=null;if(p){p.x=T[3];p.y=T[7];p.a=Math.atan2(T[4],T[0])}save()}
function contact(){const f=FK.F[6],tip=apply(f,[0,0,S.grip?0.1635:CAM_Z]);let surf=0;for(const p of S.parts){if(S.held&&S.held.id===p.id||heldElse(p.id))continue;const dx=tip[0]-p.x,dy=tip[1]-p.y,c=Math.cos(p.a),s=Math.sin(p.a),d=pdim(p);if(d.r?Math.hypot(dx,dy)<d.r:Math.abs(dx*c+dy*s)<d.L/2&&Math.abs(-dx*s+dy*c)<d.W/2)surf=PH}return tip[2]<=surf+0.0008}
/* trayectorias con mezcla (blend) */
const lerpV=(a,b,t)=>a.map((v,i)=>v+(b[i]-v)*t),d3=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1],a[2]-b[2]);
function buildPieces(P,X,R,Qs){const L=[];let st=P[0],qs=Qs&&Qs[0];
 for(let i=1;i<P.length;i++){const last=i===P.length-1;let end=P[i],qe=Qs&&Qs[i],cn=null;
  if(!last&&R[i]>0){const fi=Math.min(0.5,R[i]/Math.max(d3(X[i-1],X[i]),1e-6)),fo=Math.min(0.5,R[i]/Math.max(d3(X[i],X[i+1]),1e-6));
   end=lerpV(P[i],P[i-1],fi);qe=Qs&&K.slerp(Qs[i-1],Qs[i],1-fi);cn={k:'b',a:end,c:P[i],b:lerpV(P[i],P[i+1],fo),qa:qe,qb:Qs&&K.slerp(Qs[i],Qs[i+1],fo),wp:i}}
  L.push({k:'l',a:st,b:end,qa:qs,qb:qe,wp:i});if(cn){L.push(cn);st=cn.b;qs=cn.qb}else{st=end;qs=qe}}return L}
const evalPiece=(p,t)=>p.k==='l'?lerpV(p.a,p.b,t):p.a.map((v,i)=>(1-t)*(1-t)*v+2*(1-t)*t*p.c[i]+t*t*p.b[i]);
/* ================= cámara ================= */
const vo=new THREE.Vector3(),vc=new THREE.Vector3(),hitP=[0,0,0,0].map(()=>new THREE.Vector3()),endP=[0,0,0,0].map(()=>new THREE.Vector3());
function camGeom(){scene.updateMatrixWorld();vo.setFromMatrixPosition(wc.matrixWorld);const tx=Math.tan(HFOV/2),ty=Math.tan(VFOV/2);let ok=true;
 [[-tx,-ty],[tx,-ty],[tx,ty],[-tx,ty]].forEach(([a,b],i)=>{vc.set(a,b,-1).applyMatrix4(wc.matrixWorld).sub(vo);if(vc.y<-1e-6){hitP[i].copy(vo).addScaledVector(vc,(CELL.z-vo.y)/vc.y)}else ok=false;endP[i].copy(vo).addScaledVector(vc.normalize(),0.3)});
 vc.set(0,0,-1).applyMatrix4(wc.matrixWorld).sub(vo).normalize();const ang=Math.acos(Math.min(1,-vc.y)),dist=vc.y<-1e-6?(CELL.z-vo.y)/vc.y:Infinity;if(dist>1.2)ok=false;
 const fw=ok?(hitP[0].distanceTo(hitP[1])+hitP[3].distanceTo(hitP[2]))/2:0,fh=ok?(hitP[1].distanceTo(hitP[2])+hitP[0].distanceTo(hitP[3]))/2:0;
 const E=ok?hitP:endP,a=frG.attributes.position.array;let k=0;const put=v=>{a[k++]=v.x;a[k++]=v.y;a[k++]=v.z};for(let i=0;i<4;i++){put(vo);put(E[i])}for(let i=0;i<4;i++){put(E[i]);put(E[(i+1)%4])}frG.attributes.position.needsUpdate=true;
 if(ok){const b=fpG.attributes.position.array;hitP.forEach((h,i)=>{b[i*3]=h.x;b[i*3+1]=h.y+0.0012;b[i*3+2]=h.z});fpG.attributes.position.needsUpdate=true}
 fpM.visible=ok&&S.cone;frL.visible=S.cone;return{ok,dist,ang,fw,fh}}
function camState(g){if(!g.ok)return{ok:false,msg:'la cámara no apunta a la mesa'};if(g.ang>20*d2r)return{ok:false,msg:`la cámara está inclinada ${(g.ang*r2d).toFixed(0)}° respecto a la vertical (máx. 20°)`};
 if(g.dist<0.07)return{ok:false,msg:'demasiado cerca: por debajo del enfoque mínimo de 70 mm'};if(g.dist>0.37)return{ok:false,msg:'demasiado lejos: fuera del rango útil con UR3 (≈347 mm)'};return{ok:true,msg:'lista para localizar'}}
const corners=p=>{const d=pdim(p);return[[1,1],[1,-1],[-1,-1],[-1,1]].map(([a,b])=>RG.localToWorld(new THREE.Vector3(...apply(partT(p),[a*d.L/2,b*d.W/2,PH]))))};
/* contorno que dibuja la cámara: rectángulo o círculo (24 puntos) */
const outl=p=>{const d=pdim(p);if(!d.r)return corners(p);const T=partT(p);return[...Array(24).keys()].map(i=>{const t=i/24*2*PI;return RG.localToWorld(new THREE.Vector3(...apply(T,[d.r*Math.cos(t),d.r*Math.sin(t),PH])))})};
const ndcC=n=>[n.reduce((a,v)=>a+v.x,0)/n.length,n.reduce((a,v)=>a+v.y,0)/n.length];
const freeParts=()=>S.parts.filter(p=>!(S.held&&S.held.id===p.id)&&!heldElse(p.id));
/* puntuación simulada: baja si cambia la distancia respecto a la enseñada, si la cámara se inclina, cerca del borde o con otra pieza pegada */
const rc=new THREE.Raycaster();
/* parecido entre una pieza y el modelo enseñado (automático: forma y aspecto de la pieza enseñada; paramétrico: forma 2D, medidas y altura h) */
const pcls=sh=>sh==='cyl'||sh==='ring'?'r':'p';
function modelFit(p,g,m){if(!m)return 0;const sh=p.sh||'rect',col=p.col||'nar',d=pdim(p);let s=0;
 if(m.meth!=='par'){if(sh!==m.sh)s-=pcls(sh)!==pcls(m.sh)?0.6:0.3;if(!m.cv&&col!==m.col)s-=0.15}
 else{if(pcls(sh)!==pcls(m.sh))s-=0.6;else{if(sh!==m.sh&&pcls(sh)==='r')s-=0.3;
  const k=(g.dist-(+m.h||0)/1000)/Math.max(0.01,g.dist-PH),pd=(d.r?[d.r*2000]:[d.L*1000,d.W*1000]).sort((a,b)=>b-a),md=(m.sh==='cyl'||m.sh==='ring'?[+m.D]:m.sh==='sq'?[+m.l,+m.l]:[+m.l,+m.w]).sort((a,b)=>b-a);
  let e=0;for(let i=0;i<Math.min(pd.length,md.length);i++)e=Math.max(e,Math.abs(pd[i]*k-md[i])/Math.max(1,md[i]));if(sh==='ring'&&m.sh==='ring')e=Math.max(e,Math.abs(d.ri*2000*k-(+m.d))/Math.max(1,+m.d));s-=e*2.5}}
 if(m.cv&&m.col)s+=col===m.col?0.02:-0.6;return s}
function scoreParts(g,refD,noise,model){const fp=CALB.on?[]:freeParts(),rd=refD||g.dist;
 const vis=fp.map(p=>{const w=corners(p);return{p,w,n:w.map(v=>v.clone().project(wc)),o:outl(p).map(v=>v.project(wc))}}).filter(o=>o.n.every(v=>Math.abs(v.x)<0.97&&Math.abs(v.y)<0.97&&v.z<1));
 const cp=new THREE.Vector3().setFromMatrixPosition(wc.matrixWorld);
 vis.forEach(o=>{const[cx,cy]=ndcC(o.n),m=Math.max(Math.abs(cx),Math.abs(cy));let s=0.93-Math.abs(g.dist-rd)*1.2-g.ang*r2d*0.005-Math.max(0,m-0.55)*0.35;
  const nb=fp.reduce((mn,q)=>q===o.p?mn:Math.min(mn,Math.hypot(q.x-o.p.x,q.y-o.p.y)),1);if(nb<0.07)s-=(0.07-nb)*2.5;
  const pts=[...o.w,o.w.reduce((a,v)=>a.add(v),new THREE.Vector3()).multiplyScalar(0.25)];let hid=0;for(const v of pts){const d=v.distanceTo(cp);rc.set(cp,v.clone().sub(cp).normalize());rc.far=d-0.002;if(gg.visible&&rc.intersectObject(gg,true).length)hid++}o.hid=hid/pts.length;s-=o.hid*0.45;
  s+=modelFit(o.p,g,model);if(noise)s+=(Math.random()*2-1)*0.02;o.s=Math.max(0,Math.min(0.99,s));o.c=Math.hypot(cx,cy)});return vis}
function detect(thr,refD,model,acc){thr=(thr==null?75:thr)/100;const g=camGeom(),st=camState(g);if(!st.ok){S.det=null;featAx.visible=false;return st}
 const c=scoreParts(g,refD,true,model);if(!c.length){S.det=null;featAx.visible=false;return{ok:false,msg:'no hay ninguna pieza completa en la imagen',count:0}}
 c.sort((a,b)=>b.s-a.s);S.det={pose:null,sel:null,score:c[0].s,list:c.map(o=>({id:o.p.id,x:o.p.x,y:o.p.y,a:o.p.a,sh:o.p.sh,s:o.s,ok:o.s>=thr})),t:performance.now()};
 if(c[0].s<thr){featAx.visible=false;return{ok:false,msg:`ninguna pieza llega al umbral de detección (${Math.round(thr*100)} %; la mejor da ${Math.round(c[0].s*100)} %)`,best:c[0].s,count:c.length}}
 const p=c[0].p,n=()=>Math.random()*2-1,e=(acc||2)/1000,round=model&&pcls(model.sh)==='r',pose={x:p.x+n()*e,y:p.y+n()*e,a:round?0:p.a+n()*0.5*d2r};
 Object.assign(S.det,{pose,sel:p.id,psh:p.sh});featAx.visible=true;featAx.position.set(pose.x,pose.y,PH+0.001);featAx.rotation.z=pose.a;
 return{ok:true,pose,id:p.id,count:c.length,score:c[0].s,dist:g.dist}}

/* ================= expresiones ================= */
const truthy=v=>Array.isArray(v)?v.length>0:!!v;
const num=v=>{if(typeof v==='number')return v;if(typeof v==='boolean')return v?1:0;if(DRY)return 0;throw new Error('Se esperaba un número')};
const eqv=(a,b)=>JSON.stringify(a)===JSON.stringify(b);
function lex(s){const T=[];let i=0;while(i<s.length){const c=s[i];if(/\s/.test(c)){i++;continue}
 if(/[0-9.]/.test(c)){let j=i;while(j<s.length&&/[0-9.eE]/.test(s[j]))j++;T.push({t:'n',v:parseFloat(s.slice(i,j))});i=j;continue}
 if(/[A-Za-z_]/.test(c)){let j=i;while(j<s.length&&/\w/.test(s[j]))j++;T.push({t:'id',v:s.slice(i,j)});i=j;continue}
 if(c==='"'||c==="'"){let j=i+1;while(j<s.length&&s[j]!==c)j++;T.push({t:'s',v:s.slice(i+1,j)});i=j+1;continue}
 if(SYM[c]){T.push({t:'op',v:SYM[c]});i++;continue}const two=s.substr(i,2);if(['==','!=','<=','>='].includes(two)){T.push({t:'op',v:two});i+=2;continue}if(c==='='){T.push({t:'op',v:'='});i++;continue}
 if('+-*/%<>()[],'.includes(c)){T.push({t:'op',v:c});i++;continue}throw new Error('Carácter no válido en la expresión: '+c)}return T}
function getVar(n){{const ls=V[SLOC];if(ls&&ls.length){const l=ls[ls.length-1];if(n in l.v&&!l.g.has(n))return l.v[n]}}if(n==='pieza_en_pinza')return!!S.held;if(n==='piezas_en_mesa')return S.parts.length-(S.held?1:0);if(PINB[n])return{__pin:n};{const al=aliasMap()[n];if(al)return pinGet(al)}if(n in V)return V[n];if(DRY&&okName(n))return 0;throw new Error(`Variable «${n}» no definida`)}
function callFn(f,a){if(DRY)return 0;if(V[SFN]&&V[SFN][f])return scrCallSync(f,a);const M1={floor:Math.floor,ceil:Math.ceil,round:Math.round,sqrt:Math.sqrt,abs:Math.abs,sin:Math.sin,cos:Math.cos,tan:Math.tan,d2r:x=>x*d2r,r2d:x=>x*r2d};
 if(M1[f])return M1[f](num(a[0]));if(f==='str'||f==='to_str')return fmtV(a[0]);if(f==='get_standard_digital_out')return S.DO[num(a[0])]||false;if(f==='get_standard_digital_in')return!!(S.DI[num(a[0])]||S.DIw[num(a[0])]);if(f==='get_configurable_digital_in')return!!(S.CI[num(a[0])]||S.CIw[num(a[0])]);if(f==='get_configurable_digital_out')return S.CO[num(a[0])]||false;if(f==='get_tool_digital_out')return S.TDO[num(a[0])]||false;if(f==='get_tool_digital_in')return num(a[0])===0?S.gw<0.08:!!S.held;if(f==='get_standard_analog_in')return S.AI[num(a[0])]||0;if(REGF[f])return REGF[f](a[0]);
 if(f==='get_actual_tcp_pose'){const T=FK.tool;return[T[3],T[7],T[11],...K.q2rv(K.m2q(T))]}if(f==='get_actual_joint_positions')return S.q.slice();
 if(f==='pose_add'){const[p,q]=a;return[p[0]+q[0],p[1]+q[1],p[2]+q[2],...K.q2rv(K.qmul(K.rv2q(q.slice(3)),K.rv2q(p.slice(3))))]}
 if(f==='norm')return Array.isArray(a[0])?Math.hypot(...a[0].slice(0,3)):Math.abs(num(a[0]));
 {const pm=p=>{if(!Array.isArray(p)||p.length!==6)throw new Error(f+': se esperaba una pose');return K.q2m(K.rv2q(p.slice(3)),p.slice(0,3))},mp=T=>[T[3],T[7],T[11],...K.q2rv(K.m2q(T))],qc=q=>[q[0],-q[1],-q[2],-q[3]];
  if(f==='pose_trans')return mp(K.mul(pm(a[0]),pm(a[1])));if(f==='pose_inv')return mp(K.inv(pm(a[0])));
  if(f==='pose_sub'){const[p,q]=a;pm(p);pm(q);return[p[0]-q[0],p[1]-q[1],p[2]-q[2],...K.q2rv(K.qmul(K.rv2q(p.slice(3)),qc(K.rv2q(q.slice(3)))))]}
  if(f==='pose_dist'){const[p,q]=a;pm(p);pm(q);return Math.hypot(p[0]-q[0],p[1]-q[1],p[2]-q[2])}
  if(f==='interpolate_pose'){const[p,q,t]=a;pm(p);pm(q);const u=num(t);return[0,1,2].map(i=>p[i]+(q[i]-p[i])*u).concat(K.q2rv(K.slerp(K.rv2q(p.slice(3)),K.rv2q(q.slice(3)),u)))}
  if(f==='get_target_tcp_pose'){const T=FK.tool;return mp(T)}if(f==='get_target_joint_positions')return S.q.slice();if(f==='get_target_tcp_speed')return[0,0,0,0,0,0];if(f==='get_target_joint_speeds'||f==='get_actual_joint_speeds')return S.dy?S.dy.qd.slice():[0,0,0,0,0,0];if(f==='force')return(S.dy&&S.power)?Math.abs(toolKg()-S.payload)*9.82:0;
  if(f==='get_inverse_kin'||f==='get_inverse_kin_has_solution'){const qn=Array.isArray(a[1])&&a[1].length===6?a[1].map(num):S.q,tc=Array.isArray(a[4])?pm(a[4]):tcpM(),r=K.ik(pm(a[0]),qn,tc);
   if(f==='get_inverse_kin_has_solution')return r.ok;if(!r.ok)throw new Error('El robot no puede alcanzar esta posición. La función de script get_inverse_kin no puede encontrar una solución de la cinemática inversa');return r.q}
  if(f==='get_tcp_force'){const fz=-((S.dy&&S.power)?(toolKg()-S.payload)*9.82:0);return[0,0,fz,0,0,0]}
  if(f==='get_joint_torques')return[0,0,0,0,0,0];/* como URSim: par externo (sin gravedad ni inercia) */
  if(f==='get_forward_kin'){const q=Array.isArray(a[0])?a[0].map(num):S.q,tc=Array.isArray(a[1])?pm(a[1]):tcpM();return mp(K.fk(q,tc).tool)}
  if(f==='integer_to_binary_list'){const n=Math.round(num(a[0]));return[...Array(32).keys()].map(i=>!!(n>>>i&1))}if(f==='binary_list_to_integer'){if(!Array.isArray(a[0]))throw new Error('binary_list_to_integer: se esperaba una lista');return a[0].reduce((s,b,i)=>s|(truthy(b)?1<<i:0),0)}
  if(f==='get_standard_analog_out')return S.AO[num(a[0])]||0;if(f==='get_tool_analog_in')return S.TAI[num(a[0])]||0}
 throw new Error(`Función no disponible en el simulador: ${f}()`)}
/* las poses p[...] (y lo que devuelven las funciones de pose) se marcan para que movej/movel sepan si es pose o ángulos */
const POSEF=new Set(['get_actual_tcp_pose','get_target_tcp_pose','pose_trans','pose_inv','pose_add','pose_sub','interpolate_pose','get_forward_kin']);
const markPose=a=>{try{Object.defineProperty(a,'__pose',{value:true})}catch{}return a};
function evalExpr(src){const T=lex(String(src));let k=0;const is=v=>T[k]&&(T[k].t==='op'||T[k].t==='id')&&T[k].v===v,ex=v=>{if(!is(v))throw new Error(`Se esperaba «${v}» en la expresión`);k++};
 const or=()=>{let a=and();while(is('or')||is('xor')){const o=T[k++].v,b=and();a=o==='or'?truthy(a)||truthy(b):truthy(a)!==truthy(b)}return a},and=()=>{let a=not();while(is('and')){k++;const b=not();a=truthy(a)&&truthy(b)}return a},
 not=()=>{if(is('not')){k++;return!truthy(not())}return cmp()},
 cmp=()=>{let a=add();while(T[k]&&T[k].t==='op'&&['==','!=','<','>','<=','>='].includes(T[k].v)){const o=T[k++].v,b=add();a=o==='=='?eqv(a,b):o==='!='?!eqv(a,b):o==='<'?num(a)<num(b):o==='>'?num(a)>num(b):o==='<='?num(a)<=num(b):num(a)>=num(b)}return a},
 add=()=>{let a=mul();while(is('+')||is('-')){const o=T[k++].v,b=mul();a=o==='+'?(typeof a==='string'||typeof b==='string'?fmtV(a)+fmtV(b):num(a)+num(b)):num(a)-num(b)}return a},
 mul=()=>{let a=un();while(is('*')||is('/')||is('%')){const o=T[k++].v,b=un();a=o==='*'?num(a)*num(b):o==='/'?num(a)/num(b):num(a)%num(b)}return a},
 un=()=>{if(is('-')){k++;return-num(un())}return post()},
 post=()=>{let a=prim();while(is('[')){k++;const i=num(or());ex(']');if(a&&a.__pin){const id=`${a.__pin}[${Math.round(i)}]`;if(!pinP(id))throw new Error('Señal fuera de rango: '+id);a=pinGet(id);continue}if(!Array.isArray(a)){if(DRY){a=0;continue}throw new Error('Índice sobre algo que no es una lista')}a=a[i]}if(a&&a.__pin)throw new Error(`Falta el número de la señal: ${a.__pin}[n]`);return a},
 list=()=>{const L=[];if(!is(']')){L.push(or());while(is(',')){k++;L.push(or())}}ex(']');return L},
 prim=()=>{const t=T[k++];if(!t)throw new Error('Expresión incompleta');if(t.t==='n'||t.t==='s')return t.v;
  if(t.t==='op'&&t.v==='('){const v=or();ex(')');return v}if(t.t==='op'&&t.v==='[')return list();
  if(t.t==='id'){if(t.v==='True')return true;if(t.v==='False')return false;if(t.v==='p'&&is('[')){k++;return markPose(list())}
   if(is('(')){k++;const a=[],nm={};const arg=()=>{if(T[k]&&T[k].t==='id'&&T[k+1]&&T[k+1].t==='op'&&T[k+1].v==='='){const nn=T[k].v;k+=2;nm[nn]=or()}else a.push(or())};if(!is(')')){arg();while(is(',')){k++;arg()}}ex(')');const r=callFn(t.v,a,nm);if(POSEF.has(t.v)&&Array.isArray(r))markPose(r);return r}return getVar(t.v)}
  throw new Error('Expresión no válida')};
 const v=or();if(k<T.length)throw new Error('Sobra texto al final de la expresión');return v}
function fmtV(v){if(Array.isArray(v))return'['+v.map(x=>typeof x==='number'?+x.toFixed(4):fmtV(x)).join(', ')+']';if(typeof v==='boolean')return v?'True':'False';if(typeof v==='number')return String(+v.toFixed(4));return String(v)}
const okName=s=>/^[A-Za-z_]\w*$/.test(s)&&!['True','False','and','or','not','xor','p'].includes(s);
/* ================= E/S como en PolyScope 5: señales, nombres, acciones ================= */
// Cada señal se identifica por su nombre por defecto de PolyScope (digital_in[0], config_out[3], GP_bool_in[7]…), igual que
// en los .urp (<pin referencedName="digital_in[1]"/>). La instalación guarda los nombres del usuario (S.inst.ioN), las acciones
// (S.inst.ioAct, mismos códigos que default.installation) y el control desde la pestaña E/S (S.inst.ioTab).
// Las expresiones se guardan con los nombres por defecto y se muestran con los nombres del usuario.
const PING=[{g:'DI',b:'digital_in',n:8,io:'in',k:'d',v:'dig'},{g:'TI',b:'tool_in',n:2,io:'in',k:'d',v:'tool'},{g:'CI',b:'config_in',n:8,io:'in',k:'d',v:'conf'},{g:'AI',b:'analog_in',n:4,io:'in',k:'a',v:'an'},
 {g:'GPbi',b:'GP_bool_in',n:128,io:'in',k:'b',v:'bool'},{g:'GPii',b:'GP_int_in',n:48,io:'in',k:'i',v:'int'},{g:'GPfi',b:'GP_float_in',n:48,io:'in',k:'f',v:'float'},
 {g:'DO',b:'digital_out',n:8,io:'out',k:'d',v:'dig'},{g:'TO',b:'tool_out',n:2,io:'out',k:'d',v:'tool'},{g:'CO',b:'config_out',n:8,io:'out',k:'d',v:'conf'},{g:'AO',b:'analog_out',n:2,io:'out',k:'a',v:'an'},
 {g:'GPbo',b:'GP_bool_out',n:128,io:'out',k:'b',v:'bool'},{g:'GPio',b:'GP_int_out',n:48,io:'out',k:'i',v:'int'},{g:'GPfo',b:'GP_float_out',n:48,io:'out',k:'f',v:'float'}];
const PINB=Object.fromEntries(PING.map(g=>[g.b,g])),PING_G=Object.fromEntries(PING.map(g=>[g.g,g]));
const PIN_RE=new RegExp(`\\b(${PING.map(g=>g.b).join('|')})\\[(\\d+)\\]`,'g');
const pinP=id=>{const m=/^(\w+)\[(\d+)\]$/.exec(id||'');if(!m||!PINB[m[1]])return null;const g=PINB[m[1]],i=+m[2];return i<g.n?{g,i,id:`${g.b}[${i}]`}:null};
const pinsG=(gg,f)=>{const g=PING_G[gg];return[...Array(g.n).keys()].filter(i=>!f||f(i)).map(i=>`${g.b}[${i}]`)};
// funciones de seguridad de las entradas/salidas configurables (por defecto en URSim: CI0 y CI1 = reinicio de salvaguarda)
const ciSafe=i=>i<2?'Safeguard Reset':'';
const ACT_IN=[['NONE','Ninguna',''],['START','Iniciar programa','Start-Prog'],['STOP','Detener programa','Stop-Prog'],['PAUSE','Pausar programa','Pause-Prog'],['FREEDRIVE','Freedrive','Freedrive']];
const ACT_OUT=[['NONE','Ninguna',''],['LOW_WHEN_PROGRAM_STOPPED','Bajo si no está en marcha','Prog-Stop-LO'],['HIGH_WHEN_PROGRAM_STOPPED','Alto si no está en marcha','Prog-Stop-HI'],['PROGRAM_RUNNING','Alto en marcha, bajo detenido','Prog-Running'],
 ['LOW_WHEN_PROGRAM_ABORTED','Bajo en parada imprevista','Prog-abort-LO'],['LOW_WHEN_PROGRAM_ABORTED_HIGH_WHEN_NOT','Bajo en parada imprevista; si no, alto','Prog-abort'],['CONTINUOUS_PULSE','Pulso continuo en marcha','Cont-Pulse'],
 ['DRIVE_POWER_INDICATOR','Alto con alimentación de los motores; si no, bajo','Drive-Power-HI'],['DRIVE_POWER_INDICATOR_HIGH_WHEN_NOT','Bajo con alimentación de los motores; si no, alto','Drive-Power-LO']];
const actShort=a=>{const x=[...ACT_IN,...ACT_OUT].find(o=>o[0]===a);return x?x[2]:''};
const pinHasAct=p=>p.g.io==='in'?['DI','TI','CI','GPbi'].includes(p.g.g)&&!(p.g.g==='CI'&&ciSafe(p.i)):['DO','TO','CO','AO','GPbo'].includes(p.g.g);
function ioInst(){const I=S.inst;if(!I.ioV2){const o=I.ioN||{},n={};for(const k in o){const m=/^(DI|DO)(\d)$/.exec(k);if(m&&o[k])n[`${m[1]==='DI'?'digital_in':'digital_out'}[${m[2]}]`]=o[k];else if(pinP(k)&&o[k])n[k]=o[k]}
  I.ioN=n;I.ioAct=I.ioAct||{};const RA={start:'START',stop:'STOP',pause:'PAUSE',fd:'FREEDRIVE'};for(const i in I.regAct||{})if(RA[I.regAct[i]])I.ioAct[`GP_bool_in[${i}]`]=RA[I.regAct[i]];delete I.regAct;I.ioTab=I.ioTab||{};I.ioV2=1}
 return I}
const pinAlias=id=>ioInst().ioN[id]||'';
const pinName=id=>pinAlias(id)||id;
const pinCode=id=>{const p=pinP(id);return p?`${p.g.g}[${p.i}]`:id};
const pinLbl=id=>pinAlias(id)||pinCode(id);
const pinAct=id=>ioInst().ioAct[id]||'NONE';
// la pestaña E/S no puede cambiar una salida con acción o con el control deshabilitado
const pinTabOff=id=>{const p=pinP(id);if(!p||p.g.io!=='out')return false;return pinAct(id)!=='NONE'||ioInst().ioTab[id]===false};
function aliasMap(){const o={},N=ioInst().ioN;for(const k in N)if(N[k])o[N[k]]=k;return o}
function pinGet(id){const p=pinP(id);if(!p)throw new Error('Señal desconocida: '+id);const{g,i}=p;switch(g.g){
 case'DI':return!!(S.DI[i]||S.DIw[i]);case'TI':return i===0?S.gw<0.08:!!S.held;case'CI':return!!(S.CI[i]||S.CIw[i]);case'AI':return i<2?+S.AI[i]:+S.TAI[i-2];
 case'GPbi':return!!PN.bi[i];case'GPii':return PN.ii[i]|0;case'GPfi':return+PN.fi[i];
 case'DO':return!!S.DO[i];case'TO':return!!S.TDO[i];case'CO':return!!S.CO[i];case'AO':return+S.AO[i];case'GPbo':return!!PN.bo[i];case'GPio':return PN.io[i]|0;case'GPfo':return+PN.fo[i]}}
function pinSet(id,v){const p=pinP(id);if(!p||p.g.io!=='out')throw new Error(`«${id}» no es una salida`);const{g,i}=p;switch(g.g){
 case'DO':S.DO[i]=truthy(v);break;case'TO':S.TDO[i]=truthy(v);break;case'CO':S.CO[i]=truthy(v);break;
 case'AO':{const x=num(v);S.AO[i]=S.AOm[i]==='I'?Math.max(4,Math.min(20,x)):Math.max(0,Math.min(10,x));break}
 case'GPbo':PN.bo[i]=truthy(v);break;case'GPio':PN.io[i]=Math.max(-2147483648,Math.min(2147483647,Math.round(num(v))));break;case'GPfo':PN.fo[i]=num(v);break}lastIO=''}
const anU=id=>{const p=pinP(id);if(!p||p.g.k!=='a')return'';if(p.g.g==='AO')return S.AOm[p.i]==='I'?'mA':'V';return p.i<2?(S.AIm[p.i]==='I'?'mA':'V'):((S.inst.tioA||'V')==='I'?'mA':'V')};
/* expresiones: nombres por defecto ⇄ nombres del usuario ⇄ URScript */
const splitQ=s=>String(s==null?'':s).split(/("[^"]*"|'[^']*')/);
const exprShow=s=>splitQ(s).map((x,j)=>j%2?x:x.replace(PIN_RE,m=>pinAlias(m)||m)).join('');
function exprStore(s){const A=aliasMap();if(!Object.keys(A).length)return String(s==null?'':s);return splitQ(s).map((x,j)=>j%2?x:x.replace(/[A-Za-z_]\w*/g,(w,o,str)=>A[w]&&str[o+w.length]!=='['&&str[o+w.length]!=='('&&str[o-1]!=='.'?A[w]:w)).join('')}
const PSCR={DI:'get_standard_digital_in',TI:'get_tool_digital_in',CI:'get_configurable_digital_in',DO:'get_standard_digital_out',TO:'get_tool_digital_out',CO:'get_configurable_digital_out',GPbi:'read_input_boolean_register',GPii:'read_input_integer_register',GPfi:'read_input_float_register',GPbo:'read_output_boolean_register',GPio:'read_output_integer_register',GPfo:'read_output_float_register'};
const pinScr=id=>{const{g,i}=pinP(id);if(g.g==='AI')return i<2?`get_standard_analog_in(${i})`:`get_tool_analog_in(${i-2})`;if(g.g==='AO')return`get_standard_analog_out(${i})`;return`${PSCR[g.g]}(${i})`};
const SYM={'≟':'==','≠':'!=','≤':'<=','≥':'>='};
const exprScr=s=>splitQ(exprStore(s)).map((x,j)=>j%2?x:x.replace(PIN_RE,m=>pinScr(m)).replace(/[≟≠≤≥]/g,c=>SYM[c])).join('');
const LEGF={get_standard_digital_in:'digital_in',get_standard_digital_out:'digital_out',get_configurable_digital_in:'config_in',get_configurable_digital_out:'config_out',get_tool_digital_in:'tool_in',get_tool_digital_out:'tool_out',get_standard_analog_in:'analog_in',
 read_input_boolean_register:'GP_bool_in',read_input_integer_register:'GP_int_in',read_input_float_register:'GP_float_in',read_output_boolean_register:'GP_bool_out',read_output_integer_register:'GP_int_out',read_output_float_register:'GP_float_out'};
const LEG_RE=new RegExp(`\\b(${Object.keys(LEGF).join('|')})\\(\\s*(\\d+)\\s*\\)`,'g');
const exprLegacy=s=>typeof s!=='string'?s:splitQ(s).map((x,j)=>j%2?x:x.replace(LEG_RE,(m,f,i)=>{const p=pinP(`${LEGF[f]}[${i}]`);return p&&!(f==='get_standard_analog_in'&&+i>1)?p.id:m})).join('');
let DRY=false;
function exprErr(s){if(!String(s==null?'':s).trim())return'Expresión vacía';try{DRY=true;evalExpr(exprStore(s));return''}catch(e){return e.message}finally{DRY=false}}
/* migración de nodos antiguos (Ajustar con k/ch, expresiones con get_standard_digital_in(n)…) */
function migIO(n){if(typeof n.expr==='string')n.expr=exprLegacy(n.expr);if(typeof n.val==='string'&&n.t==='case')n.val=exprLegacy(n.val);
 if(n.t==='set'&&n.sk===undefined){const k=n.k||'do',ch=+n.ch||0;if(k==='do')Object.assign(n,{sk:'do',pin:`digital_out[${ch}]`});else{const b={bo:'GP_bool_out',io:'GP_int_out',fo:'GP_float_out'}[k];Object.assign(n,{sk:'expr',pin:`${b}[${ch}]`,expr:k==='bo'?(n.on?'True':'False'):String(n.expr||'0')})}delete n.k;delete n.ch}
 if(n.t==='until'&&n.ut==='io'&&!n.pin)n.pin=`digital_out[${+n.ch||0}]`}
/* acciones de las entradas y salidas (Instalación › Configuración de E/S): se evalúan cada 40 ms en cada robot */
function ioTick(){const I=ioInst(),A=I.ioAct,rn=S.running,now=performance.now(),P=S.ioPrev||(S.ioPrev={});
 for(const id in A){const a=A[id],p=pinP(id);if(!p||a==='NONE')continue;
  if(p.g.io==='in'){if(!pinHasAct(p))continue;const v=!!pinGet(id),pv=P[id];P[id]=v;if(pv===undefined||v===pv)continue;const nm=pinName(id);
   if(a==='FREEDRIVE'){if(v)log(`${nm}: Freedrive por entrada (en el simulador, usa el botón Freedrive de Mover)`,'w');continue}
   if(!v)continue;
   if(a==='START'){if(!S.running||S.paused){log(`${nm}: iniciar programa`,'o');run(false,null,true)}}
   else if(a==='STOP'){if(S.running){stopRun();log(`${nm}: detener programa`,'w')}}
   else if(a==='PAUSE'){if(S.running&&!S.paused){S.paused=true;log(`${nm}: pausar programa`,'w')}}}
  else{let v=null;switch(a){case'LOW_WHEN_PROGRAM_STOPPED':if(!rn)v=false;break;case'HIGH_WHEN_PROGRAM_STOPPED':if(!rn)v=true;break;case'PROGRAM_RUNNING':v=rn;break;
    case'LOW_WHEN_PROGRAM_ABORTED':if(S.abortEdge)v=false;break;case'LOW_WHEN_PROGRAM_ABORTED_HIGH_WHEN_NOT':v=!S.aborted;break;
    case'CONTINUOUS_PULSE':if(rn)v=Math.floor((now-S.t0)/500)%2===0;else if(P[id+'#'])v=false;P[id+'#']=rn;break;
    case'DRIVE_POWER_INDICATOR':v=!!S.power;break;case'DRIVE_POWER_INDICATOR_HIGH_WHEN_NOT':v=!S.power}
   if(v===null)continue;if(p.g.k==='a')v=v?(S.AOm[p.i]==='I'?20:10):(S.AOm[p.i]==='I'?4:0);if(pinGet(id)!==v)pinSet(id,v)}}
 S.abortEdge=false}
/* ================= nodos Esperar / Ajustar y editor de expresiones f(x) como en PolyScope ================= */
const DIW=()=>[...pinsG('DI'),...pinsG('TI'),...pinsG('CI',i=>!ciSafe(i))];
const DOW=()=>[...pinsG('DO'),...pinsG('TO'),...pinsG('CO')];
const REGO=()=>[...pinsG('GPbo'),...pinsG('GPio'),...pinsG('GPfo')],REGI=()=>[...pinsG('GPbi'),...pinsG('GPii'),...pinsG('GPfi')];
const pinOpt=(id,v)=>`<option class="notr" value="${id}"${id===v?' selected':''}>${esc(pinName(id))}</option>`;
const pinOpts=(L,v,ph,regs)=>`<option value="">${esc(ph)}</option>${L.map(id=>pinOpt(id,v)).join('')}${regs&&regs.length?`<optgroup label="Registros (PROFINET)">${regs.map(id=>pinOpt(id,v)).join('')}</optgroup>`:''}`;
const fxBtn=(k,v,dis)=>{const s=String(v==null?'':v).trim();return`<button type="button" class="fx${s?'':' emp'}" data-fx="${k}"${dis?' disabled':''}><span class="notr">${s?esc(exprShow(s)):'f(x)'}</span></button>`};
const exprF=(lb,k,v)=>`<label class="f fxr"><span>${lb}</span>${fxBtn(k,v)}</label>`;
const f1v=v=>(+v||0).toFixed(1);
function ioWaitLbl(n){switch(n.wt){case'none':return'Esperar: 0';case'time':return`Esperar: ${+n.sec}`;case'di':return n.pin?`Esperar ${pinLbl(n.pin)}=${n.on?'HI':'LO'}`:'Esperar';
 case'ai':return n.pin?`Esperar ${pinLbl(n.pin)}${n.cmp==='<'?'<':'>'}${f1v(n.val)}`:'Esperar';case'expr':return String(n.expr||'').trim()?`Esperar ${exprShow(n.expr)}`:'Esperar'}return'Esperar'}
function ioSetLbl(n){if(!n.pin&&n.sk!=='inc')return'Ajustar';const l=n.pin?pinLbl(n.pin):'';switch(n.sk){case'do':return`Ajustar ${l}=${n.on?'On':'Off'}`;case'ao':return`Ajustar ${l}=${f1v(n.val)}`;
 case'expr':return`Ajustar ${l}= ${exprShow(n.expr)}`;case'pulse':return`Ajustar ${l}=HI:Pulso ${+n.pw}`;case'inc':return n.ivar?`Ajustar ${n.ivar}+=1`:'Ajustar'}return'Ajustar'}
// nodos sin definir (amarillos en el árbol): no se puede ejecutar el programa
function ioUndef(n){const e=x=>!String(x==null?'':x).trim();switch(n.t){
 case'wait':return!n.wt||(n.wt==='di'||n.wt==='ai')&&!pinP(n.pin)||n.wt==='expr'&&e(n.expr);
 case'set':return!n.sk||['do','ao','expr','pulse'].includes(n.sk)&&!pinP(n.pin)||n.sk==='expr'&&e(n.expr)||n.sk==='inc'&&!n.ivar;
 case'if':case'elif':return e(n.expr);case'loop':return n.mode==='expr'&&e(n.expr);case'until':return n.ut==='expr'&&e(n.expr)}return false}
function waitPanel(n){const r=(v,t)=>`<label class="chk"><input type="radio" name="wt" data-k="wt" value="${v}"${n.wt===v?' checked':''}> ${t}</label>`,ai=n.wt==='ai'&&pinP(n.pin);
 return`<p>Elige qué tiene que pasar para que el robot siga con la siguiente acción:</p><div class="iow">
 <div>${r('none','Sin espera')}</div>
 <div>${r('time','Esperar')}<input type="number" class="sm" data-k="sec" value="${n.sec}" min="0" step="0.01" aria-label="Segundos"><span>segundos</span></div>
 <div>${r('di','Esperar entrada digital')}<select data-k="pin" data-w="di" aria-label="Entrada digital">${pinOpts(DIW(),n.wt==='di'?n.pin:'','<Ent. digital>')}</select><select data-k="on" aria-label="Valor"${n.wt==='di'&&n.pin?'':' disabled'}><option value="0"${n.on?'':' selected'}>Bajo</option><option value="1"${n.on?' selected':''}>Alto</option></select></div>
 <div>${r('ai','Esperar')}<select data-k="pin" data-w="ai" aria-label="Entrada analógica">${pinOpts(pinsG('AI'),n.wt==='ai'?n.pin:'','<Ent. analógica>')}</select><select data-k="cmp" class="sm" aria-label="Comparación"${ai?'':' disabled'}><option value="&gt;"${n.cmp!=='<'?' selected':''}>&gt;</option><option value="&lt;"${n.cmp==='<'?' selected':''}>&lt;</option></select><input type="number" class="sm" data-k="val" value="${f1v(n.val)}" step="0.1" aria-label="Valor"${ai?'':' disabled'}><span>${ai?(anU(n.pin)==='mA'?'mA':'voltios'):'mA'}</span></div>
 <div>${r('expr','Esperar')}${fxBtn('expr',n.wt==='expr'?n.expr:'')}</div></div>
 <p class="mut">Las entradas y su nombre se configuran en Instalación › Configuración de E/S. Esperar entrada digital solo ofrece las entradas que no tienen función de seguridad (como en PolyScope).</p>`}
function setPanel(n){const r=(v,t)=>`<label class="chk"><input type="radio" name="sk" data-k="sk" value="${v}"${n.sk===v?' checked':''}> ${t}</label>`,is=k=>n.sk===k&&pinP(n.pin),ao=is('ao');
 return`<p>Elige la acción que hace el robot en este punto del programa.</p><div class="iow">
 <div>${r('none','Sin acción')}</div>
 <div>${r('do','Ajustar salida digital')}<select data-k="pin" data-s="do" aria-label="Salida digital">${pinOpts(DOW(),n.sk==='do'?n.pin:'','<Sal. digital>')}</select><select data-k="on" aria-label="Valor"${is('do')?'':' disabled'}><option value="0"${n.on?'':' selected'}>Bajo</option><option value="1"${n.on?' selected':''}>Alto</option></select></div>
 <div>${r('ao','Ajustar salida analógica')}<select data-k="pin" data-s="ao" aria-label="Salida analógica">${pinOpts(pinsG('AO'),n.sk==='ao'?n.pin:'','<Sal. analógica>')}</select><input type="number" class="sm" data-k="val" value="${f1v(n.val)}" step="0.1" aria-label="Valor"${ao?'':' disabled'}><span>${ao?anU(n.pin):'mA'}</span></div>
 <div>${r('expr','Ajustar')}<select data-k="pin" data-s="expr" aria-label="Salida">${pinOpts([...DOW(),...pinsG('AO')],n.sk==='expr'?n.pin:'','<Salida>',REGO())}</select>${fxBtn('expr',n.sk==='expr'?n.expr:'')}</div>
 <div>${r('pulse','Ajustar pulso único')}<select data-k="pin" data-s="pulse" aria-label="Salida digital">${pinOpts(DOW(),n.sk==='pulse'?n.pin:'','<Sal. digital>')}</select><input type="number" class="sm" data-k="pw" value="${n.pw}" min="0.01" step="0.1" aria-label="Duración"${is('pulse')?'':' disabled'}><span>s</span></div>
 <div>${r('inc','Incrementar en uno la variable de instalación:')}<select data-k="ivar" data-s="inc" aria-label="Variable de instalación"><option value="">&lt;Variable&gt;</option>${S.ivars.map(v=>`<option class="notr" value="${esc(v.name)}"${v.name===n.ivar?' selected':''}>${esc(v.name)}</option>`).join('')}</select></div></div>
 <div class="row end">${btn('setTest','Probar','',ioUndef(n)||n.sk==='none'?'disabled':'')}</div>
 <p class="mut">Las salidas que tienen una acción en Instalación › Configuración de E/S las controla el robot; los registros GP_*_out los lee el PLC por PROFINET.</p>`}
async function execWait(n,ctx){switch(n.wt){case'none':break;case'time':await waitSec(+n.sec,ctx.ifw);break;
 case'di':while(pinGet(n.pin)!==!!n.on){await nextFrame();await gate(ctx)}break;
 case'ai':{const ok=()=>{const v=pinGet(n.pin);return n.cmp==='<'?v<+n.val:v>+n.val};while(!ok()){await nextFrame();await gate(ctx)}break}
 default:while(!truthy(evalExpr(n.expr))){await nextFrame();await gate(ctx)}}leaf(ctx)}
function doSet(n){switch(n.sk){case'none':return;case'do':pinSet(n.pin,!!n.on);log(`${pinLbl(n.pin)} = ${n.on?'On':'Off'}`);break;
 case'ao':pinSet(n.pin,+n.val);log(`${pinLbl(n.pin)} = ${f1v(n.val)} ${anU(n.pin)}`);break;
 case'expr':{const v=evalExpr(n.expr);pinSet(n.pin,v);log(`${pinLbl(n.pin)} = ${fmtV(v)}`);break}
 case'pulse':{const id=n.pin,me=CUR,ms=Math.max(10,(+n.pw||0.5)*1000);pinSet(id,true);log(`${pinLbl(id)}: pulso de ${+n.pw} s`);setTimeout(()=>{const was=CUR;activate(me);try{pinSet(id,false)}finally{activate(was)}},ms);break}
 case'inc':{const k=n.ivar,x=S.ivars.find(v=>v.name===k);V[k]=num(V[k]??(x?evalExpr(x.expr):0))+1;if(x){x.expr=fmtV(V[k]);save()}log(`${k} = ${fmtV(V[k])}`);break}}}
/* URScript */
const SETF={DO:'set_standard_digital_out',TO:'set_tool_digital_out',CO:'set_configurable_digital_out',AO:'set_standard_analog_out',GPbo:'write_output_boolean_register',GPio:'write_output_integer_register',GPfo:'write_output_float_register'};
const setScr=(id,val)=>{const p=pinP(id);return`${SETF[p.g.g]}(${p.i}, ${val})`};
const aoRatio=(id,v)=>{const p=pinP(id);return+(S.AOm[p.i]==='I'?(v-4)/16:v/10).toFixed(4)};
function waitScr(n,ind,J,L){switch(n.wt){case'none':return;case'time':L.push(`${ind}sleep(${+n.sec})`);return;
 case'di':L.push(`${ind}while (${pinScr(n.pin)} == ${n.on?'False':'True'}):`,`${J}sync()`,`${ind}end`);return;
 case'ai':{const v=anU(n.pin)==='mA'?+n.val/1000:+n.val;L.push(`${ind}while not (${pinScr(n.pin)} ${n.cmp==='<'?'<':'>'} ${v}):`,`${J}sync()`,`${ind}end`);return}
 default:L.push(`${ind}while not (${exprScr(n.expr)}):`,`${J}sync()`,`${ind}end`)}}
function setScrL(n,ind,L){switch(n.sk){case'do':L.push(ind+setScr(n.pin,n.on?'True':'False'));break;case'ao':L.push(ind+setScr(n.pin,aoRatio(n.pin,+n.val)));break;
 case'expr':L.push(ind+setScr(n.pin,exprScr(n.expr)));break;
 case'pulse':L.push(ind+setScr(n.pin,'True'),`${ind}sleep(${+n.pw})  # pulso único (en PolyScope no bloquea el programa)`,ind+setScr(n.pin,'False'));break;
 case'inc':L.push(`${ind}${n.ivar} = ${n.ivar} + 1`);break}}
/* editor de expresiones (teclado de PolyScope) */
const FXFN=['pose_add(<pose1>,<pose2>)','pose_sub(<pose_to>,<pose_from>)','pose_trans(<pose_from>,<pose_to>)','pose_inv(<pose>)','interpolate_pose(<pose_from>,<pose_to>,<alpha>)','pose_dist(<pose_from>,<pose_to>)',0,
 'get_actual_tcp_pose()','get_actual_joint_positions()','get_inverse_kin(<pose>)','get_target_tcp_pose()','get_target_tcp_speed()','get_target_joint_positions()','get_target_joint_speeds()',0,'force()','get_tcp_force()',0,
 'integer_to_binary_list(<integer>)','binary_list_to_integer(<list>)','d2r(<deg>)','r2d(<rad>)',0,'read_port_bit(<address>)','read_port_register(<address>)'];
function fxVars(){const s=new Set(['pieza_en_pinza','piezas_en_mesa']);root.vars.forEach(v=>s.add(v.name));S.ivars.forEach(v=>s.add(v.name));
 const w=n=>{if(n.t==='assign'&&n.var)s.add(n.var);if(n.t==='loop'&&n.mode==='n')s.add('bucle_'+n.id);if(n.t==='timer'&&n.var)s.add(n.var);if(n.t==='pal'&&n.cnt)s.add(n.cnt);(n.kids||[]).forEach(w)};w(root);if(root.pre)w(root.pre);return[...s].filter(x=>okName(x))}
let FX=null;
function fxOpen(k){const f=sel==='n0'?{n:root}:selNode();if(!f)return;FX={id:f.n.id,k};let d=$('#fxEd');
 if(!d){d=document.createElement('div');d.id='fxEd';d.className='fxed';d.setAttribute('role','dialog');d.setAttribute('aria-label','Editor de expresiones');document.body.appendChild(d);
  d.addEventListener('click',fxClick);d.addEventListener('change',fxPick);d.addEventListener('input',e=>{if(e.target.id==='fxIn')fxCheck()});
  d.addEventListener('keydown',e=>{if(e.key==='Enter'&&e.target.id==='fxIn'){e.preventDefault();fxOk()}if(e.key==='Escape'){e.preventDefault();fxClose()}})}
 const sel1=(lb,key,opts)=>`<label><span>${lb}</span><select data-fxs="${key}"><option value="">&lt;${lb}&gt;</option>${opts}</select></label>`,po=L=>L.map(id=>`<option class="notr" value="${esc(pinName(id))}">${esc(pinName(id))}</option>`).join('');
 const og=(lb,L)=>L.length?`<optgroup label="${lb}">${po(L)}</optgroup>`:'';
 const B=(v,t,c='')=>`<button type="button" class="${c}" data-fxk="${esc(v)}">${t||esc(v)}</button>`;
 d.innerHTML=`<input id="fxIn" class="notr" spellcheck="false" autocomplete="off" aria-label="Expresión"><p id="fxErr" class="fxerr"></p><div class="fxb">
  <div class="fxl">${sel1('Entrada','in',po([...pinsG('DI'),...pinsG('TI'),...pinsG('CI'),...pinsG('AI')])+og('Registros (PROFINET)',REGI()))}${sel1('Salida','out',po([...DOW(),...pinsG('AO')])+og('Registros (PROFINET)',REGO()))}
   ${sel1('Variable','var',fxVars().map(v=>`<option class="notr">${esc(v)}</option>`).join(''))}${sel1('Pose','pose',[...camFvs(),...palNames()].map(v=>`<option class="notr">${esc(v)}</option>`).join(''))}
   ${sel1('Función','fn',FXFN.map(x=>x?`<option class="notr">${esc(x)}</option>`:'<option disabled>──────────</option>').join(''))}</div>
  <div class="fxm">${B(' True ','True (HI)','w2')}${B(' False ','False (LO)','w2')}${B(' and ','and')}${B(' or ','or')}${B(' xor ','xor')}${B(' not ','not')}
   ${['≟','≠','(',')','<','>','/','*','_','"','[',']','≤','≥',',','+'].map(c=>B(c,'','ch')).join('')}${B('ABC','ABC ⌨','w1')}${B(' ','␣','ch sp')}${B('◀','◀','ch')}${B('▶','▶','ch')}</div>
  <div class="fxk">${B('ESC','✕ Esc','esc')}${B('BS','⟵ Retroceso','w3 bs')}${['7','8','9','-','4','5','6'].map(c=>B(c,'','ch n')).join('')}${B('OK','✔ Aceptar','ok')}${['1','2','3','0','.'].map(c=>B(c,'','ch n'+(c==='0'?' w2':''))).join('')}</div></div>`;
 d.hidden=false;document.body.classList.add('fxon');const inp=$('#fxIn');inp.value=exprShow(f.n[k]||'');inp.focus();inp.setSelectionRange(inp.value.length,inp.value.length);fxCheck()}
function fxClose(){const d=$('#fxEd');if(d)d.hidden=true;document.body.classList.remove('fxon');FX=null}
function fxIns(t){const i=$('#fxIn'),a=i.selectionStart??i.value.length,b=i.selectionEnd??a;i.value=i.value.slice(0,a)+t+i.value.slice(b);const c=a+t.length;i.focus();i.setSelectionRange(c,c);fxCheck()}
function fxCheck(){const i=$('#fxIn'),er=fxErrOf(i.value);i.classList.toggle('bad',!!er&&!!i.value.trim());$('#fxErr').textContent=i.value.trim()?er:'';const ok=$('#fxEd [data-fxk="OK"]');if(ok)ok.disabled=!!er}
const fxErrOf=s=>exprErr(s);
function fxClick(e){const b=e.target.closest('[data-fxk]');if(!b)return;const v=b.dataset.fxk,i=$('#fxIn');
 if(v==='ESC')return fxClose();if(v==='OK')return fxOk();if(v==='ABC'){i.focus();return}
 if(v==='BS'){const a=i.selectionStart,z=i.selectionEnd;if(a!==z)fxIns('');else if(a>0){i.value=i.value.slice(0,a-1)+i.value.slice(a);i.focus();i.setSelectionRange(a-1,a-1);fxCheck()}return}
 if(v==='◀'||v==='▶'){const c=Math.max(0,Math.min(i.value.length,(i.selectionStart||0)+(v==='◀'?-1:1)));i.focus();i.setSelectionRange(c,c);return}
 fxIns(v)}
function fxPick(e){const s=e.target.closest('[data-fxs]');if(!s||!s.value)return;fxIns(s.value);s.value=''}
function fxOk(){if(!FX)return;const i=$('#fxIn'),v=i.value.trim();if(exprErr(v))return;const{id,k}=FX;const g=id===0?{n:root}:find(id);fxClose();if(!g)return;
 mutate(()=>{const n=g.n;n[k]=exprStore(v);if(n.t==='wait')n.wt='expr';if(n.t==='set'&&n.sk!=='expr'){n.sk='expr';if(!pinP(n.pin)||!['DO','TO','CO','AO','GPbo','GPio','GPfo'].includes(pinP(n.pin).g.g))n.pin=''}if(n.t==='loop')n.mode='expr';if(n.t==='until')n.ut='expr'})}
document.addEventListener('click',e=>{const b=e.target.closest('[data-fx]');if(b&&!b.disabled&&b.closest('#cmd')){if(S.running){log('Detén el programa antes de editarlo','e');return}fxOpen(b.dataset.fx)}});
/* Instalación › Configuración de E/S (como en PolyScope 5.26) */
let ioSel='';
const IOVIEWS=[['all','Todo'],['dig','Digital'],['an','Analógica'],['tool','Herramienta'],['conf','Configurable'],['bool','Registro booleano'],['int','Registro entero'],['float','Registro flotante']];
function iosPanel(){const I=ioInst(),vw=I.iosV2||'all',grp=io=>PING.filter(g=>g.io===io&&(vw==='all'||g.v===vw));
 const rows=io=>grp(io).map(g=>`<div class="iogg">${[...Array(g.n).keys()].map(i=>{const id=`${g.b}[${i}]`,a=pinAct(id),sf=g.g==='CI'&&ciSafe(i);
   return`<button type="button" class="ior${ioSel===id?' sel':''}" data-ios="${id}"><span class="iopc">${io==='out'&&a!=='NONE'?'%':''}</span><span class="iocd notr">${pinCode(id)}</span><span class="ionm notr">${esc(pinName(id))}</span><span class="ioac${sf?'':' notr'}">${sf?'Reinicio de salvaguarda':actShort(a)}</span></button>`}).join('')}</div>`).join('');
 let sp='<p class="iosh">Elige una E/S para configurarla</p>';const p=pinP(ioSel);
 if(p){const out=p.g.io==='out',sf=p.g.g==='CI'&&ciSafe(p.i),a=pinAct(ioSel),can=pinHasAct(p),A=out?ACT_OUT:ACT_IN,off=pinTabOff(ioSel);
  sp=`<div class="iosd"><div><p class="iosel"><span>E/S seleccionada:</span><b class="notr">${ioSel}</b></p>
   <label class="f"><span>Cambiar nombre</span><span class="fu"><input data-ion="1" value="${esc(pinAlias(ioSel))}" maxlength="40" spellcheck="false" aria-label="Nombre"><button type="button" class="btn" data-ia="ionClr">Borrar</button></span></label><p class="ioerr" id="ionErr"></p>
   <label class="f"><span>${out?'Acción en el programa':'Acción'}</span><select data-ioa="1"${can?'':' disabled'}>${sf?'<option>Reinicio de salvaguarda</option>':can?A.map(([v,t])=>`<option value="${v}"${v===a?' selected':''}>${t}</option>`).join(''):'<option>Ninguna</option>'}</select></label></div>
   ${out?`<div><label class="f"><span>Control desde la pestaña E/S</span><select data-iot="1"${a!=='NONE'||!can?' disabled':''}><option value="1"${off?'':' selected'}>Habilitado</option><option value="0"${off?' selected':''}>Deshabilitado</option></select></label></div>`:''}</div>`}
 return`<h2>Configuración de E/S</h2><label class="f" style="max-width:340px"><span>Vista</span><select data-iosv2="1">${IOVIEWS.map(([v,t])=>`<option value="${v}"${v===vw?' selected':''}>${t}</option>`).join('')}</select></label>
  <div class="iosw"><div><h3>Entrada</h3><div class="iol" data-iol="in">${rows('in')||'<p class="mut">—</p>'}</div></div><div><h3>Salida</h3><div class="iol" data-iol="out">${rows('out')||'<p class="mut">—</p>'}</div></div></div>${sp}
  <p class="mut">El nombre sustituye al número en la pestaña E/S, en los nodos y en el editor de expresiones. Las acciones de entrada se disparan con el flanco de subida (los registros GP_bool_in los escribe el PLC por PROFINET).</p>`}
function ioRenderKeep(){const sc=$$('#icont .iol').map(x=>x.scrollTop);renderInst();$$('#icont .iol').forEach((x,i)=>{x.scrollTop=sc[i]||0})}
function ioRename(id,name){name=String(name||'').trim();const I=ioInst();if(!name){delete I.ioN[id];return''}
 if(!okName(name)||name.length>40)return'Nombre no válido: usa letras, números y _ y empieza por una letra';
 if(PINB[name]||pinP(name)||LEGF[name]||PSCR[name])return'Ese nombre está reservado';
 for(const k in I.ioN)if(k!==id&&I.ioN[k]===name)return'Ya existe una E/S con ese nombre';
 if(root.vars.some(v=>v.name===name)||S.ivars.some(v=>v.name===name))return'Ya existe una variable con ese nombre';
 I.ioN[id]=name;return''}
$('#icont').addEventListener('click',e=>{const r=e.target.closest('[data-ios]');if(r){ioSel=r.dataset.ios;ioRenderKeep();return}
 const b=e.target.closest('[data-ia="ionClr"]');if(b&&pinP(ioSel)){ioRename(ioSel,'');save();lastIO='';ioRenderKeep();renderTree()}});
$('#icont').addEventListener('change',e=>{const t=e.target,I=ioInst();
 if(t.dataset.iosv2){I.iosV2=t.value;save();renderInst();return}if(!pinP(ioSel))return;
 if(t.dataset.ion){const er=ioRename(ioSel,t.value);if(er){$('#ionErr').textContent=er;return}save();lastIO='';ioRenderKeep();renderTree();return}
 if(t.dataset.ioa){if(t.value==='NONE')delete I.ioAct[ioSel];else{I.ioAct[ioSel]=t.value;delete I.ioTab[ioSel]}if(S.ioPrev)delete S.ioPrev[ioSel];save();lastIO='';ioRenderKeep();return}
 if(t.dataset.iot){if(t.value==='0')I.ioTab[ioSel]=false;else delete I.ioTab[ioSel];save();lastIO='';ioRenderKeep()}});

/* ================= programa: modelo ================= */
let nid=1,clip=null;
const DEF={root:{name:'sin_nombre',loop:false,preOn:false,pre:null,vars:[],kids:[]},
 move:{mt:'J',feat:'base',tcp:'active',vj:60,aj:80,vl:250,al:1200,br:20,useJ:false,kids:[]},
 wp:{name:'',wt:'fixed',q:null,rel:null,vname:'',stop:true,r:10,par:'shared',v:60,a:80,kids:[]},
 dir:{fr:'base',ax:2,sg:-1,kids:[]},until:{ut:'dist',dist:50,expr:'True',ch:0,on:true,kids:[]},
 wait:{wt:'',sec:1,expr:'',pin:'',on:false,cmp:'>',val:4},set:{sk:'',pin:'',on:true,val:4,expr:'',pw:0.5,ivar:''},popup:{text:'Revisa la célula',kind:'msg'},halt:{},comment:{text:'Comentario'},folder:{name:'Carpeta',kids:[]},payload:{kg:0.3},
 loop:{mode:'n',n:3,expr:'True',kids:[]},sub:{name:'SubProg',kids:[]},call:{sub:''},assign:{var:'var_1',expr:'0'},
 if:{expr:'',kids:[]},elif:{expr:'',kids:[]},else:{kids:[]},script:{code:'textmsg("Hola")'},
 event:{expr:'digital_out[0]',kids:[]},thread:{name:'Hilo',kids:[]},switch:{expr:'var_1',kids:[]},case:{val:'1',kids:[]},default:{kids:[]},
 timer:{act:'start',var:'temporizador_1'},home:{},seek:{fr:'base',ax:2,sg:-1,max:200,v:50,kids:[]},force:{fz:10,kids:[]},conveyor:{vel:50,kids:[]},screw:{torque:1.0,sec:1.5},
 pallet:{rows:2,cols:3,dx:70,dy:50,ox:PAL0.x,oy:PAL0.y,kids:[]},pal:{name:'Pallet_1',depal:false,h:0,cnt:'Pallet_1_cnt',rem:false,bef:false,aft:false,uid:'',kids:[]},palbef:{kids:[]},palaft:{kids:[]},palpats:{sep:false,sepH:1,kids:[]},palpat:{pt:'grid',name:'',rows:4,cols:3,n:3,uid:'',kids:[]},palitem:{name:'',q:null,role:'item'},pallay:{layers:[]},paleach:{wz:null,done:false,ref:null,kids:[]},palgen:{kids:[]},palsep:{wz:null,done:false,ref:null,kids:[]},cam:{snap:null,ref:null,thr:75,kids:[]},grip:{close:true},pre:{kids:[]}};
function fill(n){const d=DEF[n.t]||{};for(const k in d)if(!(k in n))n[k]=Array.isArray(d[k])?[]:d[k];(n.kids||[]).forEach(fill);if(n.pre)fill(n.pre);return n}
function mk(t,o={}){const n=fill({id:nid++,t,...o});if(t==='wp'&&!n.name)n.name='Punto_'+n.id;if(t==='cam'){if(!n.snap)n.snap=S.q.slice();if(!n.fv)n.fv=uniqueFv()}if((t==='sub'||t==='thread')&&!o.name)n.name+='_'+n.id;if(t==='pal'&&!o.kids)Object.assign(n,newPal());return n}
const camFvs=()=>{const a=[];const w=n=>{if(n.t==='cam'&&n.fv&&!a.includes(n.fv))a.push(n.fv);(n.kids||[]).forEach(w)};if(root){w(root);if(root.pre)w(root.pre)}return a};
function uniqueFv(){const h=camFvs();let i=1;while(h.includes('snapshot_'+i))i++;return'snapshot_'+i}
function setFeat(n,o,v){(n.kids||[]).forEach(k=>{if(k.t==='move'&&k.feat===o)k.feat=v;if(k.t!=='cam')setFeat(k,o,v)})}
const wp=(name,q,o={})=>mk('wp',{name,q:q.slice(),...o});
const mv=(mt,kids,o={})=>mk('move',{mt,kids,...o});
function find(id,n=root,par=null,i=-1){if(n.id===id)return{n,par,i};const L=n.kids||[];for(let j=0;j<L.length;j++){const r=find(id,L[j],n,j);if(r)return r}if(n===root&&root.pre){const r=find(id,root.pre,null,-1);if(r)return r}return null}
const selNode=()=>sel&&sel[0]==='n'?find(+sel.slice(1)):null;
const snapshot=()=>JSON.stringify(root);
function mutate(fn){if(S.running){log('Detén el programa antes de editarlo','e');return false}undoS.push(snapshot());if(undoS.length>60)undoS.shift();redoS=[];fn();save();renderTree();return true}
function reid(n){n.id=nid++;if(n.t==='cam'){const o=n.fv;n.fv=uniqueFv();setFeat(n,o,n.fv)}if(n.t==='wp'&&/^Punto_\d+$/.test(n.name))n.name='Punto_'+n.id;(n.kids||[]).forEach(reid);if(n.t==='pal'){n.uid=uid();const pats=kidOf(n,'palpats'),lay=kidOf(n,'pallay'),mp={};if(pats)pats.kids.forEach(x=>{if(x.t==='palpat'){const o=x.uid;x.uid=uid();mp[o]=x.uid}});if(lay)lay.layers.forEach(L=>{if(mp[L.pat])L.pat=mp[L.pat]});if(root&&palNames().includes(n.name)){const o=n.name,v='Pallet_'+freeNo('Pallet','pal');setFeat(n,o,v);if(n.cnt===o+'_cnt')n.cnt=v+'_cnt';n.name=v}}return n}
function demo(){if(S.held&&S.held.mps&&window.MPS)MPS.lost(S.held.id);nid=1;S.tcpZ=0.15;S.grip=true;SH.parts=DEF_PARTS.map((p,i)=>({id:i+1,...p}));S.pid=4;S.held=null;S.gw=0.085;syncMeshes();
 let s=READY;const go=T=>{const q=ikAny(T,[s,READY,HOME]);if(!q)throw new Error('IK demo');s=q;return q};
 const P0={...w2l(CUR,DEF_PARTS[0])},ya=P0.a+PI/2;
 const qSnap=go(down(SNAP_C[0],SNAP_C[1]+SENS[1],SNAP_C[2]-(S.tcpZ-CAM_Z),0));
 const qA=go(down(P0.x,P0.y,0.09,ya)),qG=go(down(P0.x,P0.y,0.02,ya));s=qA;const qU=go(down(P0.x,P0.y,0.12,ya));
 s=READY;const qPA=go(down(PAL0.x,PAL0.y,0.12,PI/2)),C=[[0,0],[0,0.05],[0.14,0.05],[0.14,0]].map(([dx,dy])=>{s=qPA;return go(down(PAL0.x+dx,PAL0.y+dy,0.0205,PI/2))});
 root=fill({id:0,t:'root',name:'cam_locate_paletizado',loop:true,vars:[{name:'piezas_cogidas',expr:'0'}],kids:[]});
 const pal=mk('pal'),pats=kidOf(pal,'palpats'),pt=newPattern('grid');pt.rows=2;pt.cols=3;pt.kids.forEach((k,i)=>{k.q=C[i]});pats.kids.push(pt);kidOf(pal,'pallay').layers=[{pat:pt.uid,sep:false}];pal.h=20;
 const each=kidOf(pal,'paleach');each.app=qPA;each.ex=qPA;palGenerate(each,pal,false);each.kids[0].kids[2].kids.push(mk('grip',{close:false}));
 root.kids=[mk('comment',{text:'Coge las piezas que ve la cámara y las deja en un palé de 3 × 2 (un elemento en cada vuelta del programa)'}),mv('J',[wp('Inicio',READY)]),
  mk('cam',{fv:'snapshot_1',snap:qSnap,ref:{...P0},thr:75,model:{meth:'auto',sh:'rect',col:'nar',cv:false},kids:[mv('J',[wp('Aproximación',qA)],{feat:'snapshot_1'}),mv('L',[wp('Agarre',qG)],{vl:100,feat:'snapshot_1'}),mk('grip',{close:true}),mk('assign',{var:'piezas_cogidas',expr:'piezas_cogidas + 1'}),mv('L',[wp('Subida',qU)],{feat:'snapshot_1'})]}),
  pal];
 S.inst.cams=[...(S.inst.cams||[]).filter(c=>c.fv!=='snapshot_1'),{fv:'snapshot_1',q:qSnap.slice(),dist:0.29,ang:0,acc:1.3,err:[1.1,0.8,1.2,0.9,0.6,1.0,1.3,0.9,1.1],tilt:S.tilt,t:Date.now()}];
 sel='n0';undoS=[];redoS=[]}
const INMOVE_NO=new Set(['move','sub','thread','event','pallet','pal']);
function targetOf(t){const r=targetOf0(t),bad=x=>x&&(PALLOCK.has(x.t)||(x.lk&&x.t==='move'));if(bad(r.target)){let g=find(r.target.id);while(g&&g.n.t!=='pal')g=g.par?find(g.par.id):null;if(g&&g.par)return{target:g.par,idx:g.i+1};return{target:root,idx:root.kids.length}}return r}
function targetOf0(t){if(sel[0]==='e')return{target:find(+sel.slice(1)).n,idx:0};
 let f=selNode();if(!f||f.n.t==='root')return{target:root,idx:root.kids.length};if(f.n.t==='pre')return{target:f.n,idx:f.n.kids.length};
 if(f.n.t==='move'&&t==='wp')return{target:f.n,idx:f.n.kids.length};
 while(f.par&&['wp','dir','switch'].includes(f.par.t))f=find(f.par.id);if(!f.par)return{target:root,idx:root.kids.length};return{target:f.par,idx:f.i+1}}
function insert(t){if(S.running){log('Detén el programa antes de editarlo','e');return}let focus;
 mutate(()=>{const n=mk(t);focus=n;if(t==='move')n.kids.push(mk('wp'));if(t==='dir')n.kids.push(mk('until'));if(t==='switch')n.kids.push(mk('case'),mk('default'));
  if(t==='thread'||t==='event'){root.kids.push(n);sel='n'+n.id;return}
  let item=n;if(t==='sub'){root.kids.push(n);item=mk('call',{sub:n.name});focus=item}
  let{target,idx}=targetOf(t);
  if((t==='wp'||t==='dir')&&target.t!=='move')item=mk('move',{mt:t==='dir'?'L':'J',kids:[n]});
  if(target.t==='move'&&INMOVE_NO.has(item.t)){const g=find(target.id);target=g.par;idx=g.i+1}
  target.kids.splice(idx,0,item);sel='n'+focus.id});
 setRT('cmd');if(focus)log(`Añadido: ${label(focus)}`)}
$$('[data-add]').forEach(b=>b.onclick=()=>insert(b.dataset.add));
$$('.acc>button').forEach(b=>b.onclick=()=>b.parentElement.toggleAttribute('open'));
function moveSel(d){const f=selNode();if(!f||!f.par||f.n.lk)return;const L=f.par.kids,j=f.i+d;if(j<0||j>=L.length)return;mutate(()=>{L.splice(f.i,1);L.splice(j,0,f.n)})}
$('#bUp').onclick=()=>moveSel(-1);$('#bDn').onclick=()=>moveSel(1);
$('#bUndo').onclick=()=>{if(S.running||!undoS.length)return;redoS.push(snapshot());root=JSON.parse(undoS.pop());save();renderTree()};
$('#bRedo').onclick=()=>{if(S.running||!redoS.length)return;undoS.push(snapshot());root=JSON.parse(redoS.pop());save();renderTree()};
$('#bCopy').onclick=()=>{const f=selNode();if(f&&f.par&&!f.n.lk){clip=JSON.stringify(f.n);log('Copiado: '+label(f.n));renderTree()}};
$('#bCut').onclick=()=>{const f=selNode();if(f&&f.par&&!f.n.lk){clip=JSON.stringify(f.n);mutate(()=>{f.par.kids.splice(f.i,1);sel=f.par.kids[f.i]?'n'+f.par.kids[f.i].id:'n'+f.par.id})}};
$('#bPaste').onclick=()=>{if(!clip)return;const n=reid(JSON.parse(clip));mutate(()=>{const{target,idx}=targetOf(n.t);target.kids.splice(idx,0,n);sel='n'+n.id})};
$('#bDel').onclick=()=>{const f=selNode();if(f&&f.par&&!f.n.lk)mutate(()=>{f.par.kids.splice(f.i,1);const nx=f.par.kids[f.i]||f.par.kids[f.i-1];sel='n'+(nx?nx.id:f.par.id)})};
$('#bSup').onclick=()=>{const f=selNode();if(f&&f.par&&!f.n.lk)mutate(()=>{f.n.off=!f.n.off})};
$('#search').oninput=()=>renderTree();
/* etiquetas */
const AX='XYZ',dirTxt=n=>`${n.fr==='base'?'Base':'Herramienta'} ${AX[n.ax]}${n.sg>0?'+':'−'}`;
function label(n){switch(n.t){case'pal':case'palpat':case'palitem':return n.name;case'palbef':return'Acción antes de paletizar';case'palaft':return'Acción después de paletizar';case'palsep':return'Acción del separador';case'palpats':return'Patrones';case'pallay':return'Capas';case'paleach':return'En cada elemento';case'palgen':return'Movimientos generados';case'root':return'Programa del robot';case'pre':return'Secuencia previa al inicio';case'move':return'Move'+n.mt;case'wp':return n.name;case'dir':return'Dirección: '+dirTxt(n);
 case'until':return'Hasta: '+(n.ut==='dist'?`distancia ${n.dist} mm`:n.ut==='contact'?'contacto de la herramienta':n.ut==='io'?`${pinLbl(`digital_out[${n.ch}]`)} = ${n.on?'On':'Off'}`:exprShow(n.expr));
 case'wait':return ioWaitLbl(n);case'set':return ioSetLbl(n);case'popup':return'Mensaje: '+n.text;case'halt':return'Detener';case'comment':return'# '+n.text;case'folder':return n.name;case'payload':return`Ajustar carga: ${n.kg} kg`;
 case'loop':return n.mode==='always'?'Bucle siempre':n.mode==='n'?`Bucle ${n.n} veces`:'Bucle mientras '+exprShow(n.expr);case'sub':return'SubProg: '+n.name;case'call':return'Llamar '+(n.sub||'?');case'assign':return`${n.var} ≔ ${exprShow(n.expr)}`;
 case'if':return'Si '+exprShow(n.expr);case'elif':return'Sino si '+exprShow(n.expr);case'else':return'Sino';case'script':return'Script: '+String(n.code).split('\n')[0];case'event':return'Evento: '+exprShow(n.expr);case'thread':return n.name;
 case'switch':return'Switch '+exprShow(n.expr);case'case':return'Caso '+n.val;case'default':return'Por defecto';case'timer':return`Temporizador: ${{start:'iniciar',stop:'parar',reset:'reiniciar'}[n.act]} ${n.var}`;case'home':return'Home';
 case'seek':return`Buscar: ${dirTxt(n)} hasta contacto`;case'force':return`Fuerza: ${n.fz} N (no simulada)`;case'conveyor':return'Seguimiento de cinta (no simulado)';case'screw':return'Atornillado (no simulado)';
 case'pallet':return`Paletizado (versión anterior) ${n.cols} × ${n.rows}`;case'cam':return'Cam Locate';case'grip':return'Pinza: '+(n.close?'cerrar':'abrir')}return n.t}
const ICON={pal:'t-pallet',palbef:'t-root',palaft:'t-root',palsep:'t-root',palpats:'t-folder',palpat:'t-pat',palitem:'t-item',pallay:'t-layers',paleach:'t-each',palgen:'t-folder',root:'t-root',pre:'t-root',move:'t-move',wp:'t-wp',dir:'t-dir',until:'t-until',wait:'t-wait',set:'t-set',popup:'t-popup',halt:'t-halt',comment:'t-comment',folder:'t-folder',payload:'t-payload',loop:'t-loop',sub:'t-sub',call:'t-call',assign:'t-assign',if:'t-if',elif:'t-if',else:'t-if',script:'t-script',event:'t-event',thread:'t-thread',switch:'t-switch',case:'t-case',default:'t-case',timer:'t-timer',home:'t-home',seek:'t-seek',force:'t-force',conveyor:'t-conv',screw:'t-screw',pallet:'t-pallet',cam:'t-cam',grip:'t-grip'};
const NOEMPTY=new Set(['wp','dir','switch']);
function renderTree(){if(CUR!==UIR)return withRobot(UIR,renderTree);if((sel[0]==='n'||sel[0]==='e')&&!find(+sel.slice(1)))sel='n0';const q=$('#search').value.trim().toLowerCase();const out=[];let ln=1;
 const row=(k,d,ic,lb,cls)=>out.push(`<div class="tr ${cls}" data-k="${k}" role="treeitem"><span class="ln">${ln++}</span><span class="in" style="--d:${d}"></span><svg class="ic${ic==='t-root'||ic==='t-emp'?' y':''}"><use href="#${ic}"/></svg><span class="lb">${lb&&lb.h!=null?lb.h:esc(lb)}</span></div>`);
 row('vars',0,'t-vars','Configuración de variables',sel==='vars'?'sel':'');
 const walk=(n,d)=>{const k='n'+n.id,lb0=label(n),lb=(n.t==='wp'||n.t==='pal'||n.t==='palpat'||n.t==='palitem')?{h:`<span class="notr">${esc(n.name)}</span>`,toLowerCase:()=>lb0.toLowerCase()}:lb0;row(k,d,ICON[n.t],lb,[sel===k&&'sel',cur===n.id&&'cur',n.off&&'off',(n.t==='wp'&&n.wt==='fixed'&&!n.q||n.t==='palitem'&&!n.q||ioUndef(n)||n.t==='pallay'&&n.layers.some(L=>!L.pat)||(n.t==='paleach'||n.t==='palsep')&&!n.done)&&'und',(n.t==='root'||n.t==='pre')&&'root',q&&lb.toLowerCase().includes(q)&&'hit'].filter(Boolean).join(' '));
  if(n.kids){n.kids.forEach(c=>walk(c,d+1));if(!n.kids.length&&!NOEMPTY.has(n.t))row('e'+n.id,d+1,'t-emp','<vacío>',(sel==='e'+n.id?'sel ':'')+'emp')}};
 if(root.preOn&&root.pre)walk(root.pre,0);walk(root,0);$('#rows').innerHTML=out.join('');$('#pname').textContent=root.name;
 const f=selNode();['bUp','bDn','bCut','bCopy','bDel','bSup'].forEach(id=>$('#'+id).disabled=!f||!f.par||!!f.n.lk);$('#bPaste').disabled=!clip;$('#bUndo').disabled=!undoS.length;$('#bRedo').disabled=!redoS.length;
 renderCmd();drawPallets()}
$('#rows').addEventListener('click',e=>{const r=e.target.closest('.tr');if(!r)return;sel=r.dataset.k;renderTree()});
/* panel Comando */
const fld=(lb,k,v,type='text',x='',u='')=>`<label class="f"><span>${lb}</span><span class="fu"><input type="${type}" data-k="${k}" value="${esc(v)}" ${x}>${u?`<em>${u}</em>`:''}</span></label>`;
const sl=(lb,k,v,opts,x='')=>`<label class="f"><span>${lb}</span><select data-k="${k}" ${x}>${opts.map(([a,b])=>`<option value="${esc(a)}"${String(a)===String(v)?' selected':''}>${esc(b)}</option>`).join('')}</select></label>`;
const btn=(a,t,c='',x='')=>`<button class="btn ${c}" data-act="${a}" ${x}>${t}</button>`;
const ph=(t,sel2='')=>`<div class="ph"><h2>${t}</h2>${sel2}</div>`;
function poseTxt(q,tcp){const T=toolOf(q,tcp),r=K.rvShow(K.q2rv(K.m2q(T)));return`X ${mm(T[3])} · Y ${mm(T[7])} · Z ${mm(T[11])} mm<br>RX ${r[0].toFixed(3)} · RY ${r[1].toFixed(3)} · RZ ${r[2].toFixed(3)} rad`}
const featOpts=v=>{const o=[['base','Base'],['tool','Herramienta'],...camFvs().map(x=>[x,x+' (Cam Locate)']),...palNames().map(x=>[x,x+' (Paletizado)'])];if(!o.some(x=>x[0]===v))o.push([v,v+' (no existe)']);return o};
const camOf=f=>{let p=f.par;while(p){if(p.t==='cam')return p;const g=find(p.id);p=g&&g.par}return null};
function featNote(f,n){const c=camOf(f);if(camFvs().includes(n.feat))return`<p class="mut">Los puntos se mueven con la pieza que localice el Cam Locate de <b>${esc(n.feat)}</b>.${c&&c.fv===n.feat?'':' Este Move no está dentro de ese Cam Locate: usa la última pieza que localizó.'}</p>`;
 if(c)return`<p class="mut">Está dentro de Cam Locate pero con Característica ${n.feat==='tool'?'Herramienta':'Base'}: <b>no</b> sigue a la pieza. Elige ${esc(c.fv)} para movimientos relativos al objeto.</p>`;return''}
const moveOf=f=>{let p=f.par;while(p){if(p.t==='move')return p;const g=find(p.id);p=g&&g.par}return null};
function renderCmd(){const C=$('#cmd');if(sel==='vars'){C.innerHTML=`${ph('Configuración de variables')}<p>Variables del programa y su valor inicial (se calcula al pulsar ▶). Se pueden usar en Asignación, Si, Bucle, Switch, Esperar y Script.</p><div class="vlist">${root.vars.map((v,i)=>`<div class="vi"><input type="text" data-vi="${i}" data-vk="name" value="${esc(v.name)}" aria-label="Nombre"><span>=</span><input type="text" data-vi="${i}" data-vk="expr" value="${esc(v.expr)}" aria-label="Valor inicial"><input type="text" data-vi="${i}" data-vk="desc" value="${esc(v.desc||'')}" maxlength="120" placeholder="Descripción" aria-label="Descripción"><label class="chk"><input type="checkbox" data-vi="${i}" data-vk="fav"${v.fav?' checked':''}> Variable favorita</label><button data-act="vdel" data-i="${i}" aria-label="Quitar">✕</button></div>`).join('')||'<p class="mut">No hay variables.</p>'}</div><div class="row">${btn('vadd','+ Añadir variable')}</div><h3>Valores actuales</h3><table class="vars"><tbody>${varRows()}</tbody></table>`;return}
 if(sel[0]==='e'){C.innerHTML=`${ph('Nodo vacío')}<p>Elige un nodo en la lista de la izquierda para colocarlo aquí.</p>`;return}
 const f=sel==='n0'?{n:root}:selNode();if(!f){C.innerHTML='';return}const n=f.n;let h=ph(esc(label(n)));const m=moveOf(f);
 if(PALT.has(n.t))h=palPanel(f);else switch(n.t){
 case'root':h=`${ph('Programa')}<p>Para programar el robot, elige nodos en la <b>lista de nodos</b> y aparecerán en el <b>árbol del programa</b>, debajo de la línea seleccionada. Para meter un nodo dentro de otro, selecciona su línea <i>&lt;vacío&gt;</i>.</p>${fld('Nombre del programa','name',n.name)}<div class="box"><label class="chk"><input type="checkbox" data-k="preOn"${n.preOn?' checked':''}> Añadir secuencia previa al inicio</label><label class="chk"><input type="checkbox" data-k="loop"${n.loop?' checked':''}> El programa se repite indefinidamente</label></div><div class="row">${btn('expUR','Exportar para el robot UR (.urp)…','pri')}</div><details><summary>Ver como URScript</summary><div class="row">${btn('copyScr','Copiar')}</div><pre>${esc(urscript())}</pre></details>`;break;
 case'pre':h+='<p>Se ejecuta una sola vez al pulsar ▶, antes del programa del robot (aunque el programa se repita).</p>';break;
 case'move':h=ph('Mover',`<select data-k="mt" aria-label="Tipo de movimiento">${[['J','MoveJ'],['L','MoveL'],['P','MoveP']].map(([a,b])=>`<option value="${a}"${n.mt===a?' selected':''}>${b}</option>`).join('')}</select>`)+`<p>Indica cómo se mueve el robot entre los puntos de paso. Los valores se aplican a todos los puntos de dentro y dependen del tipo de movimiento.</p>
  <div class="cols"><div><h3>Posición</h3>${sl('Característica','feat',n.feat,featOpts(n.feat))}${featNote(f,n)}${sl('Fijar TCP','tcp',n.tcp,[['active','Usar TCP activo'],['flange','Ignorar TCP (brida)']])}<label class="chk"><input type="checkbox" data-k="useJ"${n.useJ?' checked':''}${n.mt!=='J'?' disabled':''}> Usar ángulos articulares</label></div>
  <div><h3>Movimiento</h3>${sl('Controles de movimiento','mc','classic',[['classic','Clásico']])}${n.mt==='J'?fld('Velocidad articular','vj',n.vj,'number','min="1" max="180"','°/s')+fld('Aceleración articular','aj',n.aj,'number','min="1" max="800"','°/s²'):fld('Velocidad herramienta','vl',n.vl,'number','min="1" max="1000"','mm/s')+fld('Aceleración herramienta','al',n.al,'number','min="1" max="5000"','mm/s²')}${n.mt==='P'?fld('Radio de mezcla','br',n.br,'number','min="0" max="100"','mm'):''}</div></div>
  <p class="mut">${n.mt==='J'?'MoveJ: cada articulación va de su ángulo inicial al final; la herramienta describe una curva. «Usar ángulos articulares» ignora Cam Locate y Paletizado.':n.mt==='L'?'MoveL: el TCP va en línea recta entre puntos.':'MoveP: velocidad constante del TCP y mezcla circular en todos los puntos.'} Con Base o Herramienta, «Característica» solo cambia el sistema de los nodos Dirección; con una variable de Cam Locate, los puntos siguen a la pieza localizada.</p><div class="row end">${btn('reset','Restablecer')}</div>`;break;
 case'wp':{const mt=m?m.mt:'J',sh=m?(mt==='J'?[m.vj,m.aj,'°/s','°/s²']:[m.vl,m.al,'mm/s','mm/s²']):[60,80,'°/s','°/s²'],own=n.par==='own';
  h=ph('Punto de paso',`<select data-k="wt" aria-label="Tipo de punto"${isLinked(n)?' disabled':''}>${[['fixed','Posición fija'],['rel','Posición relativa'],['var','Posición variable']].map(([a,b])=>`<option value="${a}"${n.wt===a?' selected':''}>${b}</option>`).join('')}</select>`)+`<div class="wpg"><div>${wpNameRow(n)}`;
  if(n.wt==='fixed')h+=`<div class="col">${btn('set','Fijar punto de paso','pri')}${btn('editPose','Editar pose','',n.q&&!isHome(n)?'':'disabled')}</div></div><div class="prev${isHome(n)?' hm':''}">${isHome(n)?'<b>?</b><p class="mut">Usa la posición Home de la instalación (Instalación › Home).</p>':n.q?`<p>${poseTxt(n.q)}</p>`:'<b>?</b>'}${btn('goto','Mover aquí','',n.q&&!isHome(n)?'':'disabled')}</div></div>`;
  if(n.wt==='rel')h+=`<div class="col">${btn('relFrom','Fijar punto de origen')}${btn('relTo','Fijar punto de destino','pri')}</div></div><div class="prev">${n.rel&&n.rel.to?`<p>Desplazamiento: ${relTxt(n.rel)}</p>`:'<b>?</b>'}<p class="mut">Se mueve esa distancia desde donde esté el robot.</p></div></div>`;
  if(n.wt==='var')h+=`${fld('Variable de pose','vname',n.vname,'text','placeholder="p. ej. destino"')}</div><div class="prev"><p class="mut">La variable debe valer una pose p[x, y, z, rx, ry, rz] en metros y radianes, por ejemplo con Asignación.</p></div></div>`;
  h+=`<hr><div class="cols"><div>${mt==='P'?`<p class="mut">MoveP: mezcla de ${m.br} mm en todos los puntos (se cambia en el nodo MoveP).</p>`:`<label class="chk"><input type="radio" name="stp" data-k="stop" value="1"${n.stop?' checked':''}> Parar en este punto</label><label class="chk"><input type="radio" name="stp" data-k="stop" value="0"${n.stop?'':' checked'}> Mezclar con radio</label>${fld('Radio','r',n.r,'number',`min="0" max="200"${n.stop?' disabled':''}`,'mm')}`}</div>
   <div>${sl('Parámetros','par',n.par,[['shared','Parámetros compartidos'],['own','Parámetros propios']])}${fld(mt==='J'?'Velocidad articular':'Velocidad herramienta','v',own?n.v:sh[0],'number',own?'min="1"':'disabled',sh[2])}${fld(mt==='J'?'Aceleración articular':'Aceleración herramienta','a',own?n.a:sh[1],'number',own?'min="1"':'disabled',sh[3])}</div></div>
   <div class="row">${btn('addUntil','+ Añadir Hasta')}</div>${f.par&&camOf(f)?(()=>{const m=moveOf(f),c=camOf(f);return m&&m.feat===c.fv?`<p class="mut">Relativo al objeto (${esc(c.fv)}): se desplaza y gira con la pieza localizada.</p>`:'<p class="mut">Dentro de Cam Locate, pero su Move usa Base: no sigue a la pieza.</p>'})():''}${f.par&&parentOf(f,'pallet')?'<p class="mut">Está dentro de Paletizado: enséñalo en la primera posición del palé.</p>':''}`;break}
 case'dir':h+=`<p>Mueve el TCP en línea recta en esta dirección hasta que se cumpla uno de sus nodos «Hasta» (como máximo 400 mm).</p>${sl('Sistema','fr',n.fr,[['base','Base'],['tool','Herramienta']])}${sl('Eje','ax',n.ax,[[0,'X'],[1,'Y'],[2,'Z']])}${sl('Sentido','sg',n.sg,[[1,'+'],[-1,'−']])}<p class="mut">Velocidad y aceleración del nodo Mover que la contiene.</p><div class="row">${btn('addUntil','+ Añadir Hasta')}</div>`;break;
 case'until':h+=`<p>Condición que para el movimiento del nodo padre. Al cumplirse, el robot se detiene y ejecuta lo que haya dentro de este nodo.</p>${sl('Tipo','ut',n.ut,[['dist','Distancia'],['contact','Contacto de la herramienta'],['expr','Expresión'],['io','Salida digital']])}${n.ut==='dist'?fld('Distancia','dist',n.dist,'number','min="0"','mm'):n.ut==='expr'?exprF('Expresión','expr',n.expr):n.ut==='io'?sl('Salida','ch',n.ch,[0,1,2,3,4,5,6,7].map(i=>[i,'DO['+i+']']))+sl('Valor','on',n.on?1:0,[[1,'On'],[0,'Off']]):'<p class="mut">Contacto: la punta de la herramienta toca la mesa o la cara superior de una pieza.</p>'}`;break;
 case'wait':h+=waitPanel(n);break;
 case'set':h+=setPanel(n);break;
 case'popup':h+=sl('Tipo','kind',n.kind,[['msg','Mensaje'],['warn','Advertencia'],['err','Error (detiene)']])+fld('Texto','text',n.text);break;
 case'halt':h+='<p>Detiene el programa al llegar a esta línea.</p>';break;
 case'comment':h+=fld('Comentario','text',n.text);break;
 case'folder':h+=fld('Nombre','name',n.name)+'<p class="mut">Agrupa líneas para ordenar el programa. No cambia cómo se ejecutan.</p>';break;
 case'payload':h+=fld('Carga','kg',n.kg,'number','min="0" max="3" step="0.05"','kg')+'<p class="mut">El UR3 admite hasta 3 kg. La cámara pesa 160 g.</p>';break;
 case'loop':h+=`<label class="chk"><input type="radio" name="lm" data-k="mode" value="always"${n.mode==='always'?' checked':''}> Repetir siempre</label><label class="chk"><input type="radio" name="lm" data-k="mode" value="n"${n.mode==='n'?' checked':''}> Repetir un número de veces</label>${n.mode==='n'?fld('Veces','n',n.n,'number','min="1"'):''}<label class="chk"><input type="radio" name="lm" data-k="mode" value="expr"${n.mode==='expr'?' checked':''}> Repetir mientras se cumpla la expresión</label>${n.mode==='expr'?exprF('Expresión','expr',n.expr):''}<p class="mut">Si dentro hay un Cam Locate que ya no encuentra piezas, el bucle termina. El contador está en la variable bucle_${n.id}.</p>`;break;
 case'sub':h+=fld('Nombre','name',n.name)+'<p>Definición de subprograma. No se ejecuta en orden: se ejecuta desde los nodos «Llamar».</p>';break;
 case'call':{const subs=root.kids.filter(k=>k.t==='sub');h+=subs.length?sl('Subprograma','sub',n.sub,subs.map(s=>[s.name,s.name])):'<p>No hay ningún subprograma definido.</p>';break}
 case'assign':h+=fld('Variable','var',n.var)+exprF('Expresión','expr',n.expr)+'<p class="mut">Ejemplos: <code>contador + 1</code>, <code>p[0.3, -0.1, 0.2, 0, 3.14, 0]</code>, <code>get_actual_tcp_pose()</code>.</p>';break;
 case'if':h+=exprF('Condición','expr',n.expr)+`<label class="chk"><input type="checkbox" data-k="cc"${n.cc?' checked':''}> Comprobar la expresión continuamente</label><div class="row">${btn('addElif','+ Añadir Sino si')}${btn('addElse','+ Añadir Sino')}</div>`;break;
 case'elif':h+=exprF('Condición','expr',n.expr)+`<label class="chk"><input type="checkbox" data-k="cc"${n.cc?' checked':''}> Comprobar la expresión continuamente</label>`+'<p class="mut">Solo se evalúa si el «Si» anterior no se cumplió.</p>';break;
 case'else':h+='<p>Se ejecuta si no se cumplió ninguna condición anterior.</p>';break;
 case'script':h+=`<label class="f"><span>Código</span><textarea data-k="code" rows="6" spellcheck="false">${esc(n.code)}</textarea></label><p class="scrchk" id="scrChk">${scrChk(n.code)}</p><p class="mut">El simulador entiende este URScript: <code>def f(a): … return … end, if / elif / else, while, break, local, global, x = 3, sleep(s), sync(), set_standard_digital_out(n, True), textmsg(...), popup("..."), halt, movej(q o p[...], a=, v=), movel(p[...], a=, v=)</code>. Las funciones definidas en un Script se pueden usar después en otros nodos y expresiones. movej usa a y v en rad/s² y rad/s; movel, en m/s² y m/s.</p>`;break;
 case'event':h+=exprF('Cuando','expr',n.expr)+'<p>Cuando la expresión pasa a ser verdadera, se ejecuta su contenido antes de la siguiente línea del programa.</p>';break;
 case'thread':h+=fld('Nombre','name',n.name)+'<p>Se ejecuta en paralelo al programa principal y en bucle mientras el programa funciona. No puede mover el robot ni la pinza.</p>';break;
 case'switch':h+=exprF('Valor','expr',n.expr)+`<div class="row">${btn('addCase','+ Añadir caso')}${n.kids.some(k=>k.t==='default')?'':btn('addDef','+ Añadir por defecto')}</div>`;break;
 case'case':h+=fld('Si el valor es','val',n.val)+'<p class="mut">Se ejecuta el primer caso que coincide.</p>';break;
 case'default':h+='<p>Se ejecuta si no coincide ningún caso.</p>';break;
 case'timer':h+=sl('Acción','act',n.act,[['start','Iniciar'],['stop','Parar'],['reset','Reiniciar']])+fld('Variable','var',n.var)+'<p class="mut">La variable cuenta segundos mientras el temporizador está en marcha.</p>';break;
 case'home':h+=`<p>Mueve el robot a la posición de inicio de la instalación (brazo vertical) con MoveJ.</p><div class="row">${btn('goHome','Mover aquí')}</div>`;break;
 case'seek':h+=`<p>Baja (o avanza) en línea recta hasta tocar algo y entonces ejecuta su contenido. Útil para apilar y desapilar.</p>${sl('Sistema','fr',n.fr,[['base','Base'],['tool','Herramienta']])}${sl('Eje','ax',n.ax,[[0,'X'],[1,'Y'],[2,'Z']])}${sl('Sentido','sg',n.sg,[[1,'+'],[-1,'−']])}${fld('Distancia máxima','max',n.max,'number','min="1"','mm')}${fld('Velocidad','v',n.v,'number','min="1" max="250"','mm/s')}`;break;
 case'force':h+=fld('Fuerza en Z','fz',n.fz,'number','','N')+'<p class="mut">El simulador no tiene sensor de fuerza: ejecuta el contenido como movimientos normales y lo indica en el registro.</p>';break;
 case'conveyor':h+=fld('Velocidad de la cinta','vel',n.vel,'number','','mm/s')+'<p class="mut">No hay cinta en la célula simulada: se ejecuta el contenido sin seguimiento.</p>';break;
 case'screw':h+=fld('Par','torque',n.torque,'number','step="0.1"','N·m')+fld('Tiempo','sec',n.sec,'number','step="0.1"','s')+'<p class="mut">No hay atornillador simulado: espera el tiempo indicado.</p>';break;
 case'pallet':h+=`<p>Repite su contenido en cada posición del palé. Los puntos de paso de dentro se enseñan en la posición 1 y se desplazan para las demás. Termina cuando Cam Locate no encuentra más piezas.</p>${fld('Columnas (eje X)','cols',n.cols,'number','min="1" max="6"')}${fld('Filas (eje Y)','rows',n.rows,'number','min="1" max="6"')}${fld('Separación X','dx',n.dx,'number','','mm')}${fld('Separación Y','dy',n.dy,'number','','mm')}<p class="mut">Posición 1 dibujada en X ${mm(n.ox)}, Y ${mm(n.oy)} mm.</p><div class="row">${btn('palOrg','Posición 1 = TCP actual')}</div>`;break;
 case'cam':{const cal=camCal(n.fv);h+=`<p>Va a la posición de foto, toma una imagen y localiza el objeto enseñado. Los Move de dentro con Característica <b>${esc(n.fv)}</b> se desplazan y giran con la pieza; los que usan Base, no.</p>
  <div class="cols"><div><h3>Posición de foto</h3><p><b class="notr">${esc(n.fv)}</b> · ${cal?(calBad(cal)?`<span class="noc">⚠ ${esc(calBad(cal))}</span>`:`calibrada, ±${(+cal.acc).toFixed(1)} mm${cal.auto?' (aproximada)':''}`):'<span class="noc">sin calibrar</span>'}</p>
  <h3>Objeto</h3><p>${n.ref?`${esc(modelTxt(n.model||{meth:'auto',sh:'rect',col:'nar'}))}<br>Referencia en X ${mm(n.ref.x)}, Y ${mm(n.ref.y)} mm, ${(n.ref.a*r2d).toFixed(1)}°${n.ref.d?`, a ${Math.round(n.ref.d*1000)} mm`:''}`:'<b>Sin enseñar</b>: abre el asistente.'}</p><p>Umbral de detección: <b>${n.thr} %</b></p>
  <label class="chk"><input type="checkbox" data-k="noRot"${n.noRot?' checked':''}> Ignorar la orientación del objeto (solo posición)</label></div>
  <div class="col">${btn('wizard',n.ref?'Probar / Modificar':'Enseñar objeto','pri')}${btn('gosnap','Ir a la posición de foto')}${n.ref?btn('camReset','Restablecer'):''}</div></div>
  <p class="mut">Al ejecutarse va a la posición de foto con MoveJ, espera 0,5 s y localiza la pieza con mayor puntuación que supere el umbral. Deja la pose en la variable <code>object_location</code> (y en <code>${esc(n.fv)}</code>). Tras fijar la referencia no muevas la pieza hasta enseñar los movimientos relativos.</p>`;break}
 case'grip':h+=sl('Acción','close',n.close?1:0,[[1,'Cerrar'],[0,'Abrir']]);break}
 if(f.par&&!n.lk&&!(PALT.has(n.t)&&n.t!=='pal'))h+=`<div class="row" style="margin-top:18px">${btn('sup',n.off?'Activar línea':'Suprimir línea')}</div>`;C.innerHTML=h}
const parentOf=(f,t)=>{let p=f.par;while(p){if(p.t===t)return true;if(p.t==='cam'&&t==='pallet')return false;const g=find(p.id);p=g&&g.par}return false};
function relTxt(r){const a=K.pos(toolOf(r.from)),b=K.pos(toolOf(r.to));return`ΔX ${mm(b[0]-a[0])} · ΔY ${mm(b[1]-a[1])} · ΔZ ${mm(b[2]-a[2])} mm`}
const NUMK=['vj','aj','vl','al','br','r','v','a','sec','kg','n','rows','cols','dx','dy','dist','max','fz','vel','torque','val','pw'];
$('#cmd').addEventListener('change',e=>{const t=e.target;
 if(t.dataset.vk){const i=+t.dataset.vi,k=t.dataset.vk,v=t.type==='checkbox'?t.checked:t.value.trim();if(k==='name'&&!okName(v)){log('Nombre de variable no válido: usa letras, números y _','e');renderCmd();return}mutate(()=>{root.vars[i][k]=v});return}
 const k=t.dataset.k;if(!k)return;const f=sel==='n0'?{n:root}:selNode();if(!f)return;if(PALT.has(f.n.t)&&palChange(f,k,t))return;let v=t.type==='checkbox'?t.checked:t.value;
 if(NUMK.includes(k))v=Math.max(0,+v||0);if(['rows','cols','n'].includes(k))v=Math.max(1,Math.round(v));if(['ax','sg','ch'].includes(k))v=+v;if(k==='on'||k==='close'||k==='stop')v=v==='1';
 if((f.n.t==='wait'||f.n.t==='set')&&(t.dataset.w||t.dataset.s||k==='wt'||k==='sk')){mutate(()=>{const n=f.n;if(t.dataset.w)n.wt=t.dataset.w;if(t.dataset.s)n.sk=t.dataset.s;n[k]=v;const ok=n.t==='wait'?{di:DIW(),ai:pinsG('AI')}[n.wt]:{do:DOW(),ao:pinsG('AO'),pulse:DOW(),expr:[...DOW(),...pinsG('AO'),...REGO()]}[n.sk];if(ok&&n.pin&&!ok.includes(n.pin))n.pin='';if(k==='pin'&&n.t==='wait'&&n.wt==='ai'&&n.pin)n.val=anU(n.pin)==='mA'?4:+n.val||0});return}
 if(k==='lnk'){linkPick=null;if(!v||(v===f.n.name&&isLinked(f.n))){renderCmd();return}if(v===f.n.name){renderCmd();return}linkWp(f.n,v);return}
 if(k==='var'&&!okName(v)){log('Nombre de variable no válido','e');renderCmd();return}
 if(k==='fv'){v=v.trim();if(!okName(v)||(v!==f.n.fv&&camFvs().includes(v))){log('Nombre de característica no válido o repetido','e');renderCmd();return}const o=f.n.fv;mutate(()=>{f.n.fv=v;const w=x=>{if(x.t==='move'&&x.feat===o)x.feat=v;(x.kids||[]).forEach(w)};w(root);if(root.pre)w(root.pre)});return}
 mutate(()=>{const n=f.n;if(k==='name'&&n.t==='sub'){const old=n.name;const w=x=>{if(x.t==='call'&&x.sub===old)x.sub=v;(x.kids||[]).forEach(w)};w(root)}n[k]=v;if(k==='name'&&n.t==='wp'){const o=allWps().find(x=>x!==n&&x.name===v&&x.wt==='fixed'&&x.q);if(o){n.wt='fixed';n.q=o.q.slice()}}if(k==='preOn'&&v&&!root.pre)root.pre=mk('pre');if(k==='par'&&v==='own'){const m=moveOf(f);if(m){n.v=m.mt==='J'?m.vj:m.vl;n.a=m.mt==='J'?m.aj:m.al}}})});
$('#cmd').addEventListener('click',e=>{const ch=e.target.closest('[data-chip]');if(ch){const inp=$(`#cmd [data-k="${ch.dataset.ck}"]`);if(inp){const s=inp.value.trim(),c=ch.dataset.chip;inp.value=s?s+' '+c:c;inp.dispatchEvent(new Event('change',{bubbles:true}))}return}
 const b=e.target.closest('[data-act]');if(!b)return;const a=b.dataset.act;
 if(a==='setTest'){const f=selNode();if(f&&f.n.t==='set'){if(S.running){log('Detén el programa para probar','e');return}try{doSet(f.n)}catch(er){log(er.message,'e')}lastIO='';renderIO()}return}
 if(a==='expUR'){exportUR();return}if(a==='unlink'||a==='link'||a==='ren'){const f=selNode();if(!f||f.n.t!=='wp')return;const n=f.n;
  if(a==='ren'){renameWp(n);return}
  if(a==='unlink'||isLinked(n)){linkPick=null;mutate(()=>{n.name=freeWpName(n.id)});return}
  linkPick=linkPick===n.id?null:n.id;renderCmd();if(linkPick){const s=$('#cmd [data-k="lnk"]');if(s){s.focus();try{s.showPicker()}catch(_){}}}return}if(a==='copyScr'){navigator.clipboard.writeText(urscript()).then(()=>log('URScript copiado','o'),()=>log('No se pudo copiar; selecciona el texto','e'));return}
 if(a==='vadd'){let i=1;while(root.vars.some(v=>v.name==='var_'+i))i++;mutate(()=>root.vars.push({name:'var_'+i,expr:'0'}));return}
 if(a==='vdel'){mutate(()=>root.vars.splice(+b.dataset.i,1));return}
 const f=selNode();if(!f)return;const n=f.n;
 if(PALACTS.has(a)&&PALT.has(n.t)){palAct(a,b,f);return}
 if(a==='set'||a==='relFrom'||a==='relTo'){teach(a,n);return}if(a==='setsnap')mutate(()=>{n.snap=S.q.slice()});if(a==='sup')mutate(()=>{n.off=!n.off});
 if(a==='palOrg')mutate(()=>{n.ox=FK.tool[3];n.oy=FK.tool[7]});
 if(a==='reset')mutate(()=>{Object.assign(n,{vj:60,aj:80,vl:250,al:1200,br:20,feat:'base',tcp:'active',useJ:false})});
 if(a==='addUntil')mutate(()=>{const u=mk('until');n.kids.push(u);sel='n'+u.id});
 if(a==='addElif'||a==='addElse')mutate(()=>{let j=f.i+1;while(f.par.kids[j]&&f.par.kids[j].t==='elif')j++;if(a==='addElse'&&f.par.kids[j]&&f.par.kids[j].t==='else')return;const x=mk(a==='addElif'?'elif':'else');f.par.kids.splice(j,0,x);sel='n'+x.id});
 if(a==='addCase')mutate(()=>{const c=mk('case',{val:String(n.kids.filter(k=>k.t==='case').length+1)});const d=n.kids.findIndex(k=>k.t==='default');n.kids.splice(d<0?n.kids.length:d,0,c)});
 if(a==='addDef')mutate(()=>{n.kids.push(mk('default'))});
 if(a==='wizard'){if(S.running){log('Detén el programa antes de abrir el asistente','e');return}openWizard(n)}
 if(a==='camReset')mutate(()=>{n.ref=null;log('Cam Locate restablecido: vuelve a enseñar el objeto')})
 if(a==='goto')manual(()=>moveJ(n.q,60,80));if(a==='gosnap'){const c=camCal(n.fv);manual(()=>moveJ(c?c.q:n.snap,60,80))}if(a==='goHome')manual(()=>moveJ(S.home||HOME,60,80));
 if(a==='editPose')editPose(n)});
function editPose(n){const T=toolOf(n.q),r=K.rvShow(K.q2rv(K.m2q(T))),v=[T[3]*1000,T[7]*1000,T[11]*1000,...r];$('#mT').textContent='Editar pose: '+n.name;
 $('#mB').innerHTML=`<div class="pose">${['X (mm)','Y (mm)','Z (mm)','RX (rad)','RY (rad)','RZ (rad)'].map((l,i)=>`<label>${l}<input type="number" step="${i<3?1:0.01}" id="ep${i}" value="${v[i].toFixed(i<3?1:3)}"></label>`).join('')}</div>`;
 $('#mA').innerHTML='<button class="btn pri" data-m="ep">Aceptar</button><button class="btn" data-m="0">Cancelar</button>';$('#modal').hidden=false;
 mRes=null;editing=n}
let editing=null;
/* ================= paletizado (como la plantilla Palletizing de PolyScope 5) ================= */
// Estructura: Pallet_N › [Acción antes] · Patrones (Línea / Cuadrícula / Irregular + Separador) · Capas · En cada elemento
// (asistente → Movimientos generados) · [Acción del separador] · [Acción después]. Cada vez que se ejecuta el nodo
// trata UN elemento (como en PolyScope): el contador Pallet_N_cnt avanza y el programa (en bucle) repite.
const PALACTS=new Set(['palRen','palCnt','addPat','patRen','itRen','patDel','patDup','addItem','itDel','itSet','layAdd','layDel','pwNext','pwPrev','pwCancel','pwRedo','pwManual','pwFin','pwSet','pwGo','pwTree']);
const PALT=new Set(['pal','palbef','palaft','palpats','palpat','palitem','pallay','paleach','palgen','palsep']);
const PALLOCK=new Set(['pal','palpats','palpat','pallay','paleach','palgen']);
const kidOf=(n,t)=>(n.kids||[]).find(k=>k.t===t);
const palNames=()=>{const a=[];const w=n=>{if(n.t==='pal')a.push(n.name);(n.kids||[]).forEach(w)};if(root){w(root);if(root.pre)w(root.pre)}return a};
const uid=()=>(crypto.randomUUID?crypto.randomUUID():'xxxxxxxx-xxxx-4xxx-yxxx-xxxxxxxxxxxx'.replace(/[xy]/g,c=>{const r=Math.random()*16|0;return(c==='x'?r:(r&3|8)).toString(16)}));
function allNamesOf(t){const a=[];const w=n=>{if(n.t===t&&n.name)a.push(n.name);(n.kids||[]).forEach(w)};if(root){w(root);if(root.pre)w(root.pre)}return a}
function freeNo(base,t,taken=[]){const h=new Set([...allNamesOf(t),...taken]);let i=1;while(h.has(base+'_'+i))i++;return i}
function palOf(id){let g=find(id);while(g&&g.n.t!=='pal')g=g.par?find(g.par.id):null;return g&&g.n}
function newItems(pt,taken){const it=(b)=>{const i=freeNo(b,'palitem',taken);taken.push(b+'_'+i);return mk('palitem',{name:b+'_'+i,q:null,lk:1})};
 if(pt==='grid')return[0,1,2,3].map(()=>it('CornerItem'));if(pt==='line')return[it('StartItem'),it('EndItem')];return[it('Item'),it('Item'),it('Item')]}
function newPattern(pt,taken=[]){const b={grid:'Grid_Pattern',line:'Line_Pattern',irreg:'Irreg_Pattern'}[pt],nm=b+'_'+freeNo(b,'palpat',taken);taken.push(nm);
 return mk('palpat',{pt,name:nm,uid:uid(),rows:4,cols:3,n:3,lk:1,kids:newItems(pt,taken)})}
function newPal(){const i=freeNo('Pallet','pal'),name='Pallet_'+i;
 return{name,cnt:name+'_cnt',uid:uid(),kids:[mk('palpats',{lk:1,kids:[]}),mk('pallay',{lk:1,layers:[{pat:'',sep:false}]}),mk('paleach',{lk:1,kids:[]})]}}
/* posiciones de los elementos */
function patPoses(p,tcp){const it=p.kids.filter(k=>k.t==='palitem');const miss=it.find(k=>!k.q);if(miss)return{err:`falta fijar ${miss.name} (${p.name})`};
 const T=it.map(k=>toolOf(k.q,tcp)),P=T.map(K.pos),at=(R,x)=>{const M=R.slice();M[3]=x[0];M[7]=x[1];M[11]=x[2];return M},out=[];
 if(p.pt==='grid'){const R=Math.max(1,Math.round(p.rows)),C=Math.max(1,Math.round(p.cols));
  for(let c=0;c<C;c++)for(let r=0;r<R;r++){const u=R>1?r/(R-1):0,v=C>1?c/(C-1):0,w=[(1-u)*(1-v),u*(1-v),u*v,(1-u)*v];out.push(at(T[0],[0,1,2].map(j=>w[0]*P[0][j]+w[1]*P[1][j]+w[2]*P[2][j]+w[3]*P[3][j])))}}
 else if(p.pt==='line'){const N=Math.max(1,Math.round(p.n));for(let i=0;i<N;i++){const u=N>1?i/(N-1):0;out.push(at(T[0],[0,1,2].map(j=>P[0][j]+u*(P[1][j]-P[0][j]))))}}
 else T.forEach(x=>out.push(x));return{T:out}}
function palSeq(n){const tcp=tcpM(),pats=kidOf(n,'palpats'),lay=kidOf(n,'pallay');if(!pats||!lay)return{err:'estructura incompleta',items:[]};
 const P=new Map(pats.kids.filter(k=>k.t==='palpat').map(p=>[p.uid,p])),sepH=pats.sep?(+pats.sepH||0)/1000:0,items=[],sepZ=[];let z=0,err=null;
 lay.layers.forEach((L,li)=>{const p=P.get(L.pat);if(!p){err=err||`Capa ${li+1}: elige un patrón`;return}
  sepZ[li]=z;if(pats.sep&&L.sep)z+=sepH;const r=patPoses(p,tcp);if(r.err){err=err||r.err;return}
  r.T.forEach((T,i)=>items.push({T:K.mul(K.tr(0,0,z),T),layer:li,i,nl:r.T.length}));z+=(+n.h||0)/1000});
 if(!err&&!items.length)err='no hay elementos';return{err,items,sepZ,pats,lay}}
const palRefQ=(n,each)=>{if(each&&each.t==='palsep'){const s=kidOf(kidOf(n,'palpats')||{},'palitem');return s&&s.role==='sep'?s.q:null}
 const pats=kidOf(n,'palpats'),lay=kidOf(n,'pallay');if(!pats||!lay||!lay.layers[0])return null;const p=pats.kids.find(k=>k.t==='palpat'&&k.uid===lay.layers[0].pat);const it=p&&p.kids.find(k=>k.t==='palitem');return it&&it.q};
const sepItem=n=>{const p=kidOf(n,'palpats');return p&&p.kids.find(k=>k.t==='palitem'&&k.role==='sep')};
let PALMEM={};try{PALMEM=JSON.parse(localStorage.getItem('ur3sim.palmem')||'{}')}catch(_){}
const poseV=T=>{const p=K.pos(T);return[...p.map(x=>+x.toFixed(4)),...K.q2rv(K.m2q(T)).map(x=>+x.toFixed(4))]};
async function execPal(n,ctx){const sq=palSeq(n);if(sq.err)throw new Error(`${n.name}: ${sq.err}`);const each=kidOf(n,'paleach');
 if(!each||!each.kids.length)throw new Error(`${n.name}: completa «En cada elemento» con su asistente`);
 const N=sq.items.length,cv=n.cnt||n.name+'_cnt',tcp=tcpM();if(V[cv]==null)V[cv]=n.rem&&PALMEM[n.uid]||1;
 let i=Math.round(num(V[cv]))-1;if(!(i>=0&&i<N))i=0;const it=sq.items[n.depal?N-1-i:i],L=sq.lay.layers[it.layer],sep=kidOf(n,'palsep'),si=sepItem(n);
 Object.assign(V,{[n.name+'_tct']:N,[n.name+'_lno']:it.layer+1,[n.name+'_lct']:it.i+1});
 if(i===0&&n.bef){const b=kidOf(n,'palbef');if(b)await execList(b.kids,ctx)}
 const doSep=async()=>{if(!sep||!si||!si.q)return;if(!sep.kids.length)throw new Error(`${n.name}: completa «Acción del separador» con su asistente`);
  const Ts=K.mul(K.tr(0,0,sq.sepZ[it.layer]||0),toolOf(si.q,tcp)),ref=toolOf(sep.ref||si.q,tcp);CAMX[n.name]={M:K.mul(Ts,K.inv(ref)),da:0};V[n.name+'_sep']=true;
  log(`${n.name}: separador de la capa ${it.layer+1}`);await execList(sep.kids,ctx);V[n.name+'_sep']=false};
 const sepHere=sq.pats.sep&&L.sep&&it.i===0;if(sepHere&&!n.depal)await doSep();
 const ref=each.ref?toolOf(each.ref,tcp):sq.items[0].T;CAMX[n.name]={M:K.mul(it.T,K.inv(ref)),da:0};V[n.name]=poseV(it.T);
 log(`${n.name}: elemento ${i+1} de ${N} (capa ${it.layer+1})`);await execList(each.kids,ctx);
 if(sepHere&&n.depal)await doSep();
 i++;if(i>=N){if(n.aft){const a=kidOf(n,'palaft');if(a)await execList(a.kids,ctx)}log(`${n.name}: ${n.depal?'palé vacío':'palé completo'} (${N} elementos)`,'o');i=0}
 V[cv]=i+1;if(n.rem){PALMEM[n.uid]=V[cv];try{localStorage.setItem('ur3sim.palmem',JSON.stringify(PALMEM))}catch(_){}}}
/* dibujo en la escena: contorno de cada elemento enseñado */
function drawPallets(){palG.clear();const mat=new THREE.LineBasicMaterial({color:0x0B63A6}),box=(x,y,z,a,b)=>palG.add(new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints([[-1,-1],[1,-1],[1,1],[-1,1]].map(([u,v])=>new THREE.Vector3(x+u*a,y+v*b,z))),mat));
 const walk=n=>{if(n.off)return;if(n.t==='pallet')for(let r=0;r<n.rows;r++)for(let c=0;c<n.cols;c++)box(n.ox+c*n.dx/1000,n.oy+r*n.dy/1000,0.001,0.03,0.022);
  if(n.t==='pal'){const s=palSeq(n);s.items.forEach(it=>{const p=K.pos(it.T);box(p[0],p[1],Math.max(0.001,p[2]-(S.grip?0.02:0)),0.025,0.025)});return}(n.kids||[]).forEach(walk)};walk(root)}
/* ---- dibujos propios (SVG) ---- */
const cubeSvg=(cells,w=150,h=90,hi=new Set())=>{const s=14,o=[];cells.forEach(([x,y,z],i)=>{const X=20+x*s*1.6+y*s*0.9,Y=h-18-y*s*0.55-(z||0)*s,c=hi.has(i)?'#2f80c8':'#79aee0';
 o.push(`<g><path d="M${X} ${Y}l${s} ${-s*.35}l${s} ${s*.35}l${-s} ${s*.35}z" fill="${hi.has(i)?'#5aa0e0':'#a9cdef'}"/><path d="M${X} ${Y}v${s*.9}l${s} ${s*.35}v${-s*.9}z" fill="${c}"/><path d="M${X+s} ${Y+s*.35}v${s*.9}l${s} ${-s*.35}v${-s*.9}z" fill="#4d86bf"/></g>`)});
 return`<svg class="palsvg" viewBox="0 0 ${w} ${h}" aria-hidden="true">${o.join('')}</svg>`};
const PATSVG={line:()=>cubeSvg([[0,0],[1,0],[2,0]],120,60),grid:()=>cubeSvg([[0,2],[1,2],[2,2],[0,1],[1,1],[2,1],[0,0],[1,0],[2,0]],150,90),irreg:()=>cubeSvg([[0,1],[1.4,1.2],[0.3,0],[1.8,0]],130,70)};
function gridSvg(R,C,mark){R=Math.min(Math.max(1,R|0),12);C=Math.min(Math.max(1,C|0),12);const s=Math.min(36,220/Math.max(R,C)),o=[];
 for(let c=0;c<C;c++)for(let r=0;r<R;r++){const x=8+c*s,y=8+r*s,cn=r===0&&c===0?1:r===R-1&&c===0?2:r===R-1&&c===C-1?3:r===0&&c===C-1?4:0;
  o.push(`<rect x="${x}" y="${y}" width="${s-3}" height="${s-3}" rx="2" fill="${cn?(mark==null||mark===cn?'#2f80c8':'#9fc3e6'):'#d4d8dc'}"/>`+(cn?`<text x="${x+(s-3)/2}" y="${y+(s-3)/2+4}" text-anchor="middle" font-size="13" fill="#fff" font-weight="700">${cn}</text>`:''))}
 return`<svg class="palsvg" viewBox="0 0 ${C*s+16} ${R*s+16}" style="max-width:${C*s+16}px" aria-hidden="true">${o.join('')}</svg>`}
function lineSvg(N,mark){N=Math.min(Math.max(1,N|0),14);const s=22,o=[];for(let i=0;i<N;i++){const e=i===0||i===N-1,on=e&&(mark==null||mark===(i===0?1:2));o.push(`<rect x="${8+i*s}" y="8" width="${s-3}" height="${s-3}" rx="2" fill="${e?(on?'#2f80c8':'#9fc3e6'):'#d4d8dc'}"/>`)}
 return`<svg class="palsvg" viewBox="0 0 ${N*s+16} ${s+16}" style="max-width:${N*s+16}px" aria-hidden="true">${o.join('')}</svg>`}
const stackSvg=k=>`<svg class="palsvg" viewBox="0 0 150 ${40+k*16}" aria-hidden="true"><rect x="8" y="${24+k*16}" width="134" height="6" fill="#333"/>${Array.from({length:k},(_,i)=>`<g>${[0,1,2,3].map(j=>`<rect x="${12+j*32}" y="${10+(k-1-i)*16+8}" width="30" height="14" fill="${i%2?'#b9bec4':'#d0d4d8'}" stroke="#8a9096"/>`).join('')}</g>`).join('')}</svg>`;
const wizSvg=k=>{const arrow=k==='app'?'<path d="M14 10v22m-5-6 5 6 5-6" stroke="#777" stroke-width="2.5" fill="none"/>':k==='ex'?'<path d="M14 34V12m-5 6 5-6 5 6" stroke="#777" stroke-width="2.5" fill="none"/>':'';
 const gy=k==='tap'?48:30;return`<svg class="wzsvg" viewBox="0 0 110 90" aria-hidden="true">${arrow}<rect x="44" y="${gy-24}" width="22" height="16" rx="3" fill="#5aa0d6"/><path d="M40 ${gy-8}h30v4H40z" fill="#5aa0d6"/><path d="M40 ${gy-4}v10M70 ${gy-4}v10" stroke="#5aa0d6" stroke-width="3"/><circle cx="55" cy="${gy+6}" r="3" fill="none" stroke="#5aa0d6" stroke-width="2"/>${[0,1,2].map(i=>`<rect x="${26+i*20}" y="66" width="18" height="12" fill="#c9cdd1" stroke="#8a9096"/>`).join('')}</svg>`};
const TRASH='<svg viewBox="0 0 24 24"><path d="M5 7h14M9 7V4h6v3M7 7l1 13h8l1-13M10 10v7M14 10v7"/></svg>';
/* ---- paneles ---- */
const REMEMBER='<p class="c"><b>Recuerda:</b> todas las posiciones del palé se enseñan en la parte inferior del palé.</p>';
function palPanel(f){const n=f.n,pal=n.t==='pal'?n:palOf(n.id);let h='';
 switch(n.t){
 case'pal':h=ph(n.depal?'Despaletizado':'Paletizado')+`<p>El paletizado permite al robot hacer tareas de paletizado y despaletizado, como coger y dejar piezas en zonas y repetir las mismas acciones para distintos elementos en varias capas.</p>
  <div class="palhd"><div><label class="chk"><input type="radio" name="pdp" data-k="depal" value="0"${n.depal?'':' checked'}> Paletizado</label><label class="chk"><input type="radio" name="pdp" data-k="depal" value="1"${n.depal?' checked':''}> Despaletizado</label></div>${cubeSvg([[0,0],[1,0],[2,0],[0.5,0,1.6]],120,80,new Set([3]))}</div>
  <div class="gh">Propiedades del palé</div><div class="pprops"><span>Nombre</span><b class="notr">${esc(n.name)}</b><button class="ib" data-act="palRen" title="Cambiar el nombre">${PEN}</button>
  <span>Característica</span><select data-k="pfeat" aria-label="Característica"><option value="base" selected>Base</option></select><i></i>
  <span>Altura del objeto</span><span class="fu"><input type="number" data-k="h" value="${n.h||''}" min="0" step="0.1" class="${n.h>0?'':'need'}"><em>mm</em></span><i></i>
  <span>Contador de elementos</span><b class="notr">${esc(n.cnt)}</b><button class="ib" data-act="palCnt" title="Cambiar el nombre">${PEN}</button></div>
  <label class="chk"><input type="checkbox" data-k="rem"${n.rem?' checked':''}> Recordar la última posición del elemento</label>
  <div class="gh">Acciones</div><label class="chk"><input type="checkbox" data-k="bef"${n.bef?' checked':''}> Añadir acción antes de paletizar</label><label class="chk"><input type="checkbox" data-k="aft"${n.aft?' checked':''}> Añadir acción después de paletizar</label>`;
  {const s=palSeq(n);h+=`<p class="mut">${s.err?'Falta: '+esc(s.err)+'.':`${s.items.length} elementos en ${s.lay.layers.length} capa${s.lay.layers.length>1?'s':''}. Cada vez que se ejecuta este nodo trata un elemento; pon el programa en bucle para hacer el palé entero.`}</p>`}break;
 case'palpats':h=ph('Patrones')+`<p>Un patrón de elementos en secuencia. Hay tres tipos de patrones:</p><div class="palopts">${[['line','Línea'],['grid','Cuadrícula'],['irreg','Irregular']].map(([k,t])=>`<button class="palopt" data-act="addPat" data-pt="${k}"><span>${t}</span>${PATSVG[k]()}</button>`).join('')}</div>
  <div class="palsep"><div><label class="chk"><input type="checkbox" data-k="psep"${n.sep?' checked':''}> Separador</label>${fld('Altura del separador','sepH',n.sepH,'number',`min="0" step="0.1"${n.sep?'':' disabled'}`,'mm')}</div>${cubeSvg([[0,0],[0,0,1.25]],70,70)}</div>`;break;
 case'palpat':{const t=n.pt;h=ph('Patrón')+`<p>${t==='irreg'?'Selecciona cada elemento en el árbol del programa para enseñar al robot su posición en el patrón. Pulsa «Añadir elemento» para añadir un elemento nuevo a la secuencia.':t==='line'?'Selecciona cada elemento en el árbol del programa para enseñar al robot su posición en el patrón. Después, usa la casilla de abajo para fijar el número de elementos del patrón.':'Selecciona cada elemento en el árbol del programa para enseñar al robot su posición en el patrón. Después, usa las casillas de abajo para fijar el número de filas y columnas del patrón.'}</p>${REMEMBER}
  <div class="wpn pn"><button class="ib" data-act="patRen" title="Cambiar el nombre">${PEN}</button><b class="notr">${esc(n.name)}</b><button class="ib" data-act="patDel" title="Eliminar el patrón">${TRASH}</button>${btn('patDup','Duplicar patrón')}</div>
  <div class="patb"><div>${t==='grid'?fld('Filas','rows',n.rows,'number','min="1" max="30"')+fld('Columnas','cols',n.cols,'number','min="1" max="30"'):t==='line'?fld('Elementos','n',n.n,'number','min="2" max="50"'):btn('addItem','Añadir elemento')}</div>${t==='grid'?gridSvg(n.rows,n.cols):t==='line'?lineSvg(n.n):PATSVG.irreg()}</div>`;break}
 case'palitem':{const p=f.par,sep=n.role==='sep',idx=p.kids.indexOf(n);h=ph(sep?'Separador':'Elemento')+REMEMBER+`<div class="wpg"><div><div class="wpn"><button class="ib" data-act="itRen" title="Cambiar el nombre">${PEN}</button><b class="notr">${esc(n.name)}</b></div>
  <div class="col">${btn('itSet','Fijar '+n.name,'pri')}</div><p class="mut sm"><b>Nota:</b> la vista previa de «Mover aquí» usa el TCP activo.</p>${p.t==='palpat'&&p.pt==='irreg'&&p.kids.length>1?btn('itDel','Eliminar elemento'):''}</div>
  <div class="prev">${n.q?`<p>${poseTxt(n.q)}</p>`:'<b>?</b>'}${btn('goto','Mover aquí','',n.q?'':'disabled')}</div></div><div class="patb">${sep?cubeSvg([[0,0],[0,0,1.25]],70,70):p.pt==='grid'?gridSvg(p.rows,p.cols,idx+1):p.pt==='line'?lineSvg(p.n,idx+1):cubeSvg(p.kids.map((k,i)=>[i%3*1.3,Math.floor(i/3)]),130,80,new Set([idx]))}</div>`;break}
 case'pallay':{const pats=kidOf(pal,'palpats'),P=pats.kids.filter(k=>k.t==='palpat'),L=n.layers;
  h=ph('Capas')+`<div class="laytop"><div><p>Las capas se apilan en la dirección del eje Z de la característica <i>Base</i>.<br>Recuerda: la capa 1 está siempre en la parte inferior del palé.</p><div class="lays">${L.map((x,i)=>[x,i]).reverse().map(([x,i])=>`<label class="chk sm${pats.sep?'':' dis'}"><input type="checkbox" data-k="laysep" data-li="${i}"${x.sep?' checked':''}${pats.sep?'':' disabled'}> Separador</label><div class="layr"><span>Capa ${i+1}</span><select data-k="lay" data-li="${i}" aria-label="Patrón de la capa ${i+1}"><option value="">Elegir patrón</option>${P.map(p=>`<option class="notr" value="${p.uid}"${p.uid===x.pat?' selected':''}>${esc(p.name)}</option>`).join('')}</select><button class="ib" data-act="layDel" data-li="${i}" title="Eliminar la capa"${L.length<2?' disabled':''}>${TRASH}</button></div>`).join('')}</div></div>
  <div class="laysd">${stackSvg(Math.min(L.length,6))}${btn('layAdd','Añadir capa','pri')}</div></div>`;break}
 case'paleach':case'palsep':h=palWizPanel(n,pal);break;
 case'palgen':h=ph('Movimientos generados')+`<p>Movimientos creados por el asistente. Se repiten en cada elemento, relativos al elemento (característica <b class="notr">${esc(pal.name)}</b>). Añade las acciones de la pinza en la carpeta «Acción de herramienta».</p>`;break;
 case'palbef':h=ph('Acción antes de paletizar')+'<p>Se ejecuta una vez, antes del primer elemento del palé.</p>';break;
 case'palaft':h=ph('Acción después de paletizar')+'<p>Se ejecuta una vez, después del último elemento del palé.</p>';break}
 return h}
const WZT=[null,'Inicio','Ir al punto de referencia','Enseñar aproximación','Ir al punto de referencia','Enseñar salida','Asistente terminado'],WZS=[null,'Inicio','Ir al punto del separador','Enseñar aproximación','Ir al punto del separador','Enseñar salida','Asistente terminado'];
const atQ=q=>q&&S.q.every((v,i)=>Math.abs(v-q[i])<0.01);
function palWizPanel(n,pal){const sep=n.t==='palsep',title=sep?'Acción del separador':'En cada elemento',ref=palRefQ(pal,n);
 if(!n.wz&&n.done)return ph(title)+`<div class="pwz"><p>Pulsa «Manual» si quieres configurar la secuencia a mano en el árbol del programa.<br>Pulsa «Repetir asistente» si quieres empezar de nuevo el asistente.</p><div class="row c">${btn('pwTree','Manual')}${btn('pwRedo','Repetir asistente')}</div></div>`;
 const st=n.wz||1,T=sep?WZS:WZT;let body='',ok=false;
 if(st===1){body=sep?'<p>Este asistente ayuda a definir las acciones que se hacen con cada separador del palé.</p><p>Define las acciones en el punto del separador y el programa las repite cada vez que se pone o se quita un separador.</p><p>Al terminar el asistente, las acciones se pueden editar desde el árbol del programa.</p>':'<p>Este asistente ayuda a definir las acciones que se hacen en cada elemento del palé.</p><p>Define las acciones en el primer elemento de la primera capa de la secuencia (el punto de referencia) y el programa repite esas acciones en cada elemento del palé.</p><p>Al terminar el asistente, las acciones se pueden editar desde el árbol del programa.</p>';
  body+=`<div class="wzimgs"><figure>${wizSvg('app')}<figcaption>Punto de aproximación</figcaption></figure><figure>${wizSvg('tap')}<figcaption>${sep?'Punto del separador':'Punto de acción'}</figcaption></figure><figure>${wizSvg('ex')}<figcaption>Punto de salida</figcaption></figure></div>`;ok=!!ref}
 else if(st===2||st===4){body=`<p class="c">${st===2?'Antes de definir el punto de aproximación':'Antes de definir el punto de salida'}, mueve el robot ${sep?'al separador':'al punto de referencia'}.</p><div class="wzrow">${wizSvg('tap')}<div class="col">${btn('pwSet','Fijar punto de paso','','disabled')}${btn('pwGo','Mover aquí',atQ(ref)?'':'pri')}</div></div>`;ok=atQ(ref)}
 else if(st===3||st===5){const k=st===3?'app':'ex',q=n[k];body=`<p>${st===3?'Punto de aproximación: la posición sin colisiones y la dirección hacia':'Punto de salida: la posición sin colisiones y la dirección para alejarse de'} ${sep?'el separador':'el punto de referencia'}.</p><div class="wzrow">${wizSvg(k)}<div class="col"><div class="prev sm">${q?`<p>${poseTxt(q)}</p>`:'<b>?</b>'}</div>${btn('pwSet','Fijar punto de paso',q?'':'pri')}${btn('pwGo','Mover aquí','',q?'':'disabled')}</div></div>`;ok=!!q}
 else body=`<p>La secuencia «${title}» está completa.</p><p>Añade los nodos de la pinza en la carpeta «Acción de herramienta» del árbol del programa.</p>`;
 const warn=st===1&&!ref?`<p class="wzw">⚠ ${sep?'Fija la posición del separador (en Patrones) antes de continuar con el asistente':'Define la primera capa antes de continuar con el asistente'}</p>`:'';
 return ph(title)+`<h3 class="wzh">${T[st]} (${st} / 6)</h3><div class="pwz">${body}</div>${warn}<div class="row wznav">${btn('pwPrev','◀ Anterior','',st>1?'':'disabled')}${btn('pwNext','Siguiente ▶',ok&&st<6?'pri':'',ok&&st<6?'':'disabled')}${st===6?btn('pwFin','✔ Terminar','pri'):st>1?btn('pwFin','✔ Terminar','','disabled'):''}${st===1?btn('pwManual','Configuración manual'):btn('pwCancel','Cancelar')}</div>`}
function wpUnique(b){const h=new Set(allWps().map(w=>w.name));if(!h.has(b))return b;let i=2;while(h.has(b+'_'+i))i++;return b+'_'+i}
function palGenerate(n,pal,manualCfg){const sep=n.t==='palsep',ref=palRefQ(pal,n),F={feat:pal.name,lk:1};
 const nA=wpUnique(sep?'Sep_Approach':'Approach'),nT=wpUnique(sep?'Sep_Action':'ToolActionPoint'),nE=wpUnique(sep?'Sep_Exit':'Exit_1');
 const w=(name,q)=>mk('wp',{name,q:q?q.slice():null,lk:1});
 n.ref=ref?ref.slice():null;if(sep){n.kids=[mk('folder',{name:'Coger separador',lk:1,kids:[]}),mv('J',[w(nA,manualCfg?null:n.app)],F),mv('L',[w(nT,ref)],F),mk('folder',{name:'Acción de herramienta',lk:1,kids:[]}),mv('L',[w(nE,manualCfg?null:n.ex)],F)]}else n.kids=[mk('palgen',{lk:1,kids:[mv('J',[w(nA,manualCfg?null:n.app)],F),mv('L',[w(nT,ref)],F),mk('folder',{name:'Acción de herramienta',lk:1,kids:[]}),mv('L',[w(nE,manualCfg?null:n.ex)],F)]})];
 n.done=true;n.wz=null;delete n.app;delete n.ex}
async function palAct(a,b,f){const n=f.n,pal=n.t==='pal'?n:palOf(n.id);if(!pal)return false;
 const ask=async(t,def)=>{const me=UIR,v=await promptName(t,def,'Nombre','Aceptar',true);activate(me);return v};
 const clash=v=>{popup('Nombre','Ya existe una variable con ese nombre.','err',true)};
 switch(a){
 case'palRen':{const v=await ask('Nombre del palé',n.name);if(!v||v===n.name)return true;if(palNames().includes(v)||allWps().some(w=>w.name===v)){clash();return true}
  mutate(()=>{const o=n.name;const w=x=>{if(x.t==='move'&&x.feat===o)x.feat=v;(x.kids||[]).forEach(w)};w(root);if(root.pre)w(root.pre);if(n.cnt===o+'_cnt')n.cnt=v+'_cnt';n.name=v});return true}
 case'palCnt':{const v=await ask('Contador de elementos',n.cnt);if(v&&v!==n.cnt)mutate(()=>{n.cnt=v});return true}
 case'addPat':mutate(()=>{const pats=n,p=newPattern(b.dataset.pt);const si=pats.kids.findIndex(k=>k.t==='palitem');pats.kids.splice(si<0?pats.kids.length:si,0,p);const lay=kidOf(pal,'pallay');if(lay&&lay.layers.length&&!lay.layers[0].pat&&!pats.kids.some(k=>k!==p&&k.t==='palpat'))lay.layers[0].pat=p.uid;sel='n'+p.id});return true;
 case'patRen':case'itRen':{const v=await ask(a==='patRen'?'Nombre del patrón':'Nombre del elemento',n.name);if(!v||v===n.name)return true;if(allNamesOf(n.t).includes(v)){clash();return true}mutate(()=>{n.name=v});return true}
 case'patDel':mutate(()=>{f.par.kids.splice(f.i,1);const lay=kidOf(pal,'pallay');lay.layers.forEach(L=>{if(L.pat===n.uid)L.pat=''});sel='n'+f.par.id});return true;
 case'patDup':mutate(()=>{const c=JSON.parse(JSON.stringify(n)),taken=[];reid(c);c.uid=uid();const b0=n.name.replace(/_\d+$/,'');c.name=b0+'_'+freeNo(b0,'palpat');c.kids.forEach(k=>{const bb=k.name.replace(/_\d+$/,'');k.name=bb+'_'+freeNo(bb,'palitem',taken);taken.push(k.name)});f.par.kids.splice(f.i+1,0,c);sel='n'+c.id});return true;
 case'addItem':mutate(()=>{const it=mk('palitem',{name:'Item_'+freeNo('Item','palitem'),q:null,lk:1});n.kids.push(it);sel='n'+it.id});return true;
 case'itDel':mutate(()=>{f.par.kids.splice(f.i,1);sel='n'+f.par.id});return true;
 case'itSet':teach('itSet',n);return true;
 case'layAdd':mutate(()=>{n.layers.push({pat:'',sep:false})});return true;
 case'layDel':mutate(()=>{n.layers.splice(+b.dataset.li,1)});return true;
 case'pwNext':mutate(()=>{n.wz=Math.min(6,(n.wz||1)+1)});return true;
 case'pwPrev':mutate(()=>{n.wz=Math.max(1,(n.wz||1)-1)});return true;
 case'pwCancel':mutate(()=>{n.wz=null;delete n.app;delete n.ex});return true;
 case'pwRedo':mutate(()=>{n.wz=1});return true;
 case'pwTree':{const g=n.kids[0];if(g){sel='n'+g.id;renderTree()}return true}
 case'pwManual':mutate(()=>palGenerate(n,pal,true));return true;
 case'pwFin':mutate(()=>{palGenerate(n,pal,false);const g=n.kids[0];if(g)sel='n'+g.id});log(`${n.t==='palsep'?'Acción del separador':'En cada elemento'}: movimientos generados`,'o');return true;
 case'pwSet':teach(n.wz===5?'pwEx':'pwApp',n);return true;
 case'pwGo':{const st=n.wz||1,q=st===3?n.app:st===5?n.ex:palRefQ(pal,n);if(q)manual(()=>moveJ(q,60,80)).then(()=>renderCmd());return true}}
 return false}
function palChange(f,k,t){const n=f.n,pal=n.t==='pal'?n:palOf(n.id);let v=t.type==='checkbox'?t.checked:t.value;
 switch(k){
 case'depal':mutate(()=>{n.depal=v==='1'});return true;
 case'h':mutate(()=>{n.h=Math.max(0,+v||0)});return true;
 case'rem':mutate(()=>{n.rem=v});return true;
 case'pfeat':return true;
 case'bef':case'aft':mutate(()=>{n[k]=v;const t2=k==='bef'?'palbef':'palaft',i=n.kids.findIndex(x=>x.t===t2);if(v&&i<0){const x=mk(t2,{lk:1,kids:[]});if(k==='bef')n.kids.unshift(x);else n.kids.push(x)}if(!v&&i>=0)n.kids.splice(i,1)});return true;
 case'psep':mutate(()=>{n.sep=v;const si=n.kids.findIndex(x=>x.t==='palitem'&&x.role==='sep'),pi=pal.kids.findIndex(x=>x.t==='palsep');
  if(v){if(si<0)n.kids.push(mk('palitem',{name:'Separator',role:'sep',q:null,lk:1}));if(pi<0){const a=pal.kids.findIndex(x=>x.t==='palaft');pal.kids.splice(a<0?pal.kids.length:a,0,mk('palsep',{lk:1,kids:[]}))}}
  else{if(si>=0)n.kids.splice(si,1);if(pi>=0)pal.kids.splice(pi,1)}});return true;
 case'sepH':mutate(()=>{n.sepH=Math.max(0,+v||0)});return true;
 case'lay':mutate(()=>{n.layers[+t.dataset.li].pat=v});return true;
 case'laysep':mutate(()=>{n.layers[+t.dataset.li].sep=v});return true}
 return false}
/* ---- URScript ---- */
const psM=(M,f4)=>{const T=M.slice(),s=[-1,-1,1];for(let i=0;i<3;i++){for(let j=0;j<3;j++)T[i*4+j]*=s[i]*s[j];T[i*4+3]*=s[i]}return`p[${[T[3],T[7],T[11],...K.q2rv(K.m2q(T))].map(f4).join(', ')}]`};
function palScript(n,ind,L,kids,f4){const sq=palSeq(n),J=ind+'  ',cv=n.cnt||n.name+'_cnt',nm=n.name,each=kidOf(n,'paleach');
 if(sq.err||!each){L.push(`${ind}# ${nm}: ${sq.err||'sin «En cada elemento»'}`);return}
 const tcp=tcpM(),N=sq.items.length,ref=each.ref?toolOf(each.ref,tcp):sq.items[0].T,sep=kidOf(n,'palsep'),si=sepItem(n);
 L.push(`${ind}# ${nm}: ${n.depal?'despaletizado':'paletizado'} de ${N} elementos (un elemento cada vez)`,`${ind}if ${cv} < 1 or ${cv} > ${N}:`,`${J}${cv} = 1`,`${ind}end`,`${ind}${nm}_k = ${n.depal?`${N} - ${cv}`:`${cv} - 1`}`);
 if(n.bef){L.push(`${ind}if ${cv} == 1:`);kids(kidOf(n,'palbef'),J,null,null);L.push(`${ind}end`)}
 const sepLayers=sq.pats.sep&&sep&&si&&si.q?sq.lay.layers.map((x,i)=>x.sep?i:-1).filter(i=>i>=0):[];
 const sepBlock=()=>{if(!sepLayers.length)return;const sref=toolOf(sep.ref||si.q,tcp);sepLayers.forEach((li,j)=>{const k0=sq.items.findIndex(it=>it.layer===li&&it.i===0);if(k0<0)return;
  L.push(`${ind}${j?'elif':'if'} ${nm}_k == ${k0}:`,`${J}${nm} = ${psM(K.mul(K.mul(K.tr(0,0,sq.sepZ[li]||0),toolOf(si.q,tcp)),K.inv(sref)),f4)}  # separador capa ${li+1}`);kids(sep,J,null,null)});L.push(`${ind}end`)};
 if(!n.depal)sepBlock();
 sq.items.forEach((it,k)=>L.push(`${ind}${k?'elif':'if'} ${nm}_k == ${k}:`,`${J}${nm} = ${psM(K.mul(it.T,K.inv(ref)),f4)}`));L.push(`${ind}end`);
 kids(each,ind,null,null);if(n.depal)sepBlock();
 L.push(`${ind}${cv} = ${cv} + 1`,`${ind}if ${cv} > ${N}:`);if(n.aft)kids(kidOf(n,'palaft'),J,null,null);L.push(`${J}${cv} = 1`,`${ind}end`)}


/* ================= ejecución ================= */
const STOP='stop';
class NoPart extends Error{}
const nextFrame=()=>{const me=CUR;return new Promise(r=>requestAnimationFrame(()=>{activate(me);r()}))};

function pollEvents(){for(const e of events){let v=false;try{v=truthy(evalExpr(e.expr))}catch{}if(v&&!evPrev.get(e.id))pendEv.push(e);evPrev.set(e.id,v)}}
async function gate(ctx){if(S.running)pollEvents();while(S.paused&&S.running)await nextFrame();if(!S.running)throw new Error(STOP);if(ctx.ifw){const d=ctx.ifw.find(w=>w.dead);if(d)throw d}
 if(!ctx.thread&&!ctx.inEv)while(pendEv.length){const e=pendEv.shift();log('Evento: '+e.expr);await execList(e.kids,{...ctx,inEv:true})}}
function mark(n,ctx){if(ctx&&ctx.thread)return;cur=n.id;if(CUR!==UIR)return;const r=$(`#rows .tr[data-k="n${n.id}"]`);$$('#rows .tr.cur').forEach(x=>x!==r&&x.classList.remove('cur'));if(r){r.classList.add('cur');if(!$('#pg-program').hidden)r.scrollIntoView({block:'nearest'})}$('#runLine').textContent='Línea actual: '+label(n)}
const leaf=ctx=>{if(S.step&&!ctx.thread)S.paused=true};
const MOTION=new Set(['move','wp','dir','home','seek','pallet','pal','cam','grip','force','conveyor','screw']);
async function execList(L,ctx){let chain=null;for(const n of L){if(n.off)continue;
 if(n.t==='elif'||n.t==='else'){if(chain!==false)continue;await gate(ctx);mark(n,ctx);const c=n.t==='else'||truthy(evalExpr(n.expr));if(c){chain=true;if(await ifBody(n,ctx))chain=false}continue}
 if(n.t==='sub'||n.t==='thread'||n.t==='event'||n.t==='until'||n.t==='case'||n.t==='default'){chain=null;continue}
 if(n.t==='if'){await gate(ctx);mark(n,ctx);chain=truthy(evalExpr(n.expr));if(chain&&await ifBody(n,ctx))chain=false;continue}
 chain=null;await execNode(n,ctx)}}
/* «Comprobar la expresión continuamente»: como PolyScope, el cuerpo corre en un hilo que se mata si la expresión deja de cumplirse; entonces se evalúan los Sino si / Sino siguientes */
async function ifBody(n,ctx){if(!n.cc||n.t==='else'||ctx.thread){await execList(n.kids,ctx);return false}const w={expr:n.expr,dead:false};S.ifw=(S.ifw||[]).concat(w);
 try{await execList(n.kids,{...ctx,ifw:(ctx.ifw||[]).concat(w)});return false}catch(e){if(e!==w)throw e;log(`${label(n)}: la expresión ya no se cumple`);return true}finally{S.ifw=S.ifw.filter(x=>x!==w)}}
function ifwTick(){const L=S.ifw;if(!L||!L.length)return;let hit=false;for(const w of L)if(!w.dead){let v=true;try{v=truthy(evalExpr(w.expr))}catch{}if(!v)w.dead=hit=true}
 if(!hit)return;if(mo){const rs=mo.res;mo=null;rs('until')}waits=waits.filter(x=>{if(x.ifw&&x.ifw.some(w=>w.dead)){x.res();return false}return true})}
function untilFn(n){const U=(n.kids||[]).filter(k=>k.t==='until'&&!k.off);if(!U.length)return null;const p0=K.pos(FK.tool);untilHit=null;
 return()=>{for(const u of U){let c=false;if(u.ut==='dist')c=d3(K.pos(FK.tool),p0)>=u.dist/1000;else if(u.ut==='contact')c=contact();else if(u.ut==='io')c=S.DO[u.ch]===u.on;else c=truthy(evalExpr(u.expr));if(c){untilHit=u;return true}}return false}}
async function afterUntil(res,n,ctx){if(res==='until'&&untilHit){const u=untilHit;untilHit=null;log(`${label(n)}: se cumple «${label(u)}»`);await execList(u.kids,ctx);return true}return false}
const spdOf=(n,m)=>n&&n.par==='own'?{v:n.v,a:n.a}:m.mt==='J'?{v:m.vj,a:m.aj}:{v:m.vl,a:m.al};
const blendR=(w,m)=>m.mt==='P'?m.br:(w.stop?0:w.r);
async function wpTarget(n,ctx,m,tcp){
 if(n.wt==='rel'){if(!n.rel||!n.rel.to)throw new Error(`${n.name}: punto relativo sin definir`);const A=toolOf(n.rel.from,tcp),B=toolOf(n.rel.to,tcp),T=K.fk(S.q,tcp).tool,R=K.qmul(K.m2q(B),K.qc(K.m2q(A)));return{T:K.q2m(K.qmul(R,K.m2q(T)),K.pos(T).map((x,i)=>x+K.pos(B)[i]-K.pos(A)[i]))}}
 if(n.wt==='var'){const p=getVar(n.vname);if(!Array.isArray(p)||p.length!==6)throw new Error(`${n.name}: la variable «${n.vname}» no es una pose`);return{T:K.q2m(K.rv2q(p.slice(3)),p.slice(0,3))}}
 if(!n.q)throw new Error(`${n.name}: punto de paso sin definir`);
 if(m.mt==='J'&&(!ctx.M||m.useJ))return{q:n.q};let T=toolOf(n.q,tcp);if(ctx.M&&!(m.mt==='J'&&m.useJ))T=K.mul(ctx.M,T);return{T,seed:n.q}}
function jointsFor(t,ctx,tcp){if(t.q)return t.q;const da=ctx.da||0,s1=(t.seed||S.q).slice(),s2=s1.slice();s1[5]+=da;s2[5]-=da;for(const s of[s1,s2,S.q,t.seed||S.q]){const r=K.ik(t.T,s,tcp);if(r.ok&&!check(r.q).col)return r.q}throw new Error('La pose corregida no es alcanzable')}
async function execWp(n,ctx){const m=ctx.move||fill({t:'move'}),tcp=m.tcp==='flange'?K.I():tcpM(),{v,a}=spdOf(n,m),t=await wpTarget(n,ctx,m,tcp),until=untilFn(n);let res;
 if(m.mt==='J'){const q=jointsFor(t,ctx,tcp);res=await moveJ(q,v,a,until)}else{const T=t.T||toolOf(t.q,tcp);res=await moveL(T,v/1000,a/1000,until,tcp)}
 await afterUntil(res,n,ctx);leaf(ctx)}
async function blendRun(run,ctx,m){const tcp=m.tcp==='flange'?K.I():tcpM(),{v,a}=spdOf(run[0],m),R=[0];
 const tg=[];for(const w of run)tg.push(await wpTarget(w,ctx,m,tcp));run.forEach((w,i)=>R[i+1]=i<run.length-1?blendR(w,m)/1000:0);
 let P,X,Qs=null,cost;
 if(m.mt==='J'){P=[S.q.slice()];let s=S.q;for(const t of tg){const q=jointsFor(t.q?t:{...t,seed:t.seed||s},ctx,tcp);P.push(q);s=q}X=P.map(q=>K.pos(toolOf(q,tcp)));cost=p=>(p.k==='l'?Math.max(...p.a.map((x,i)=>Math.abs(p.b[i]-x))):0.85*(Math.max(...p.a.map((x,i)=>Math.abs(p.c[i]-x)))+Math.max(...p.c.map((x,i)=>Math.abs(p.b[i]-x)))))/(v*d2r)}
 else{const Ts=[K.fk(S.q,tcp).tool,...tg.map(t=>t.T||toolOf(t.q,tcp))];P=Ts.map(K.pos);X=P;Qs=Ts.map(K.m2q);
  const len=p=>{if(p.k==='l')return d3(p.a,p.b);let L=0,pr=p.a;for(let i=1;i<=8;i++){const c=evalPiece(p,i/8);L+=d3(pr,c);pr=c}return L};
  cost=p=>{const dot=Math.min(1,Math.abs(p.qa.reduce((s,x,i)=>s+x*p.qb[i],0)));return Math.max(len(p)/(v/1000),2*Math.acos(dot)/1.05)}}
 const PC=buildPieces(P,X,R,Qs);const cs=PC.map(cost),Tc=cs.reduce((s,x)=>s+x,0)||0.01,pr=trap(Tc,1,m.mt==='J'?a/v:a/v);let lastWp=-1;
 const res=await tween(pr,s=>{let u=s*Tc,i=0;while(i<PC.length-1&&u>cs[i]){u-=cs[i];i++}const p=PC[i],t=cs[i]>0?Math.min(1,u/cs[i]):1;
  if(p.wp!==lastWp){lastWp=p.wp;mark(run[p.wp-1],ctx)}
  if(m.mt==='J')setQ(evalPiece(p,t),true);else ikStep(K.q2m(K.slerp(p.qa,p.qb,t),evalPiece(p,t)),tcp)});
 leaf(ctx)}
async function execMove(n,ctx){const c={...ctx,move:n};if(n.feat!=='base'&&n.feat!=='tool'){const x=CAMX[n.feat];if(!x)throw new Error(palNames().includes(n.feat)?`La característica «${n.feat}» solo tiene valor dentro de su nodo de paletizado`:`La característica «${n.feat}» aún no tiene valor: su Cam Locate no ha localizado ninguna pieza`);c.M=x.M;c.da=x.da}const L=n.kids.filter(k=>!k.off);let i=0;
 while(i<L.length){const k=L[i];
  if(k.t==='wp'&&!k.kids.some(x=>x.t==='until'&&!x.off)&&blendR(k,n)>0){const run=[k];let j=i+1;
   while(j<L.length&&blendR(run[run.length-1],n)>0&&L[j].t==='wp'&&!L[j].kids.some(x=>x.t==='until'&&!x.off)&&L[j].par===k.par&&(k.par!=='own'||(L[j].v===k.v&&L[j].a===k.a))){run.push(L[j]);j++}
   if(run.length>1){await gate(c);mark(k,c);await blendRun(run,c,n);i=j;continue}}
  if(k.t==='wp'){await gate(c);mark(k,c);await execWp(k,c)}else await execList([k],c);i++}}
function dirVec(n){const T=FK.tool;return n.fr==='base'?[0,1,2].map(i=>i===n.ax?n.sg:0):K.col(T,n.ax).map(x=>x*n.sg)}
async function execDir(n,ctx){const m=ctx.move||fill({t:'move',mt:'L'}),until=untilFn(n);if(!until)throw new Error('Dirección: añade al menos un nodo «Hasta»');const d=dirVec(n),T=FK.tool.slice();T[3]+=d[0]*0.4;T[7]+=d[1]*0.4;T[11]+=d[2]*0.4;
 const res=await moveL(T,(m.mt==='J'?250:m.vl)/1000,(m.mt==='J'?1200:m.al)/1000,until);if(!await afterUntil(res,n,ctx))throw new Error('Dirección: se recorrieron 400 mm sin cumplirse ningún «Hasta»');leaf(ctx)}
function scrChk(code){if(!String(code||'').trim())return'';try{const p=scrParse(code),f=p.filter(x=>x.k==='def').map(x=>x.name+'()');return`<span class="okc">✓ Sintaxis correcta</span>${f.length?' · funciones: <span class="notr">'+esc(f.join(', '))+'</span>':''}`}catch(e){return`<span class="noc">✗ ${esc(e.message)}</span>`}}
document.addEventListener('input',e=>{const t=e.target;if(t.matches&&t.matches('textarea[data-k="code"]')){const c=$('#scrChk');if(c)c.innerHTML=scrChk(t.value)}});
/* Script: mini intérprete de URScript con bloques (def/if/elif/else/while/return/local/global), como el nodo Script de PolyScope */
const SFN=Symbol('fn'),SLOC=Symbol('loc');const ufn=()=>V[SFN]||(V[SFN]={}),locs=()=>V[SLOC]||(V[SLOC]=[]);
class ScrRet{constructor(v){this.v=v}}const SCR_BRK={brk:1},SCR_CNT={cnt:1};
function scrStrip(t){let q='';for(let i=0;i<t.length;i++){const c=t[i];if(q){if(c===q)q=''}else if(c==='"'||c==="'")q=c;else if(c==='#')return t.slice(0,i)}return t}
function scrSplit(src){const out=[];let d=0,q='',b='';for(const c of src){if(q){b+=c;if(c===q)q='';continue}if(c==='"'||c==="'"){q=c;b+=c;continue}if('([{'.includes(c))d++;if(')]}'.includes(c))d--;if(c===','&&!d){out.push(b.trim());b='';continue}b+=c}if(b.trim())out.push(b.trim());return out}
function scrParse(code){const L=[];String(code).split('\n').forEach((x,i)=>{const t=scrStrip(x).trim();if(t)L.push({t,n:i+1})});let k=0;
 const err=(n,m)=>{const e=new Error(`línea ${n}: ${m}`);e.scr=1;throw e};
 const head=(l,kw)=>{const m=l.t.match(new RegExp('^'+kw+'\\b\\s*(.*)$'));let r=m[1].trim();if(!r.endsWith(':'))err(l.n,`falta «:» al final de «${l.t}»`);return r.slice(0,-1).trim()};
 function block(ends){const out=[];while(k<L.length){const l=L[k],kw=(l.t.match(/^([A-Za-z_]\w*)/)||[])[1]||'';if(ends.includes(kw))return out;k++;let m;
  if(kw==='end'||kw==='elif'||kw==='else')err(l.n,`«${kw}» sin bloque abierto`);
  if(kw==='def'){const h=head(l,'def');m=h.match(/^([A-Za-z_]\w*)\s*\((.*)\)$/);if(!m)err(l.n,'se esperaba def nombre(argumentos):');
   const args=m[2].trim()?scrSplit(m[2]).map(a=>{const x=a.match(/^([A-Za-z_]\w*)\s*(?:=\s*(.+))?$/);if(!x)err(l.n,'argumento no válido: '+a);return{name:x[1],def:x[2]}}):[];
   const body=block(['end']);if(k>=L.length)err(l.n,`falta «end» para def ${m[1]}`);k++;out.push({k:'def',name:m[1],args,body,n:l.n});continue}
  if(kw==='if'){const br=[{c:head(l,'if'),n:l.n,body:block(['elif','else','end'])}];let els=null;
   while(k<L.length){const x=L[k],w=(x.t.match(/^(\w+)/)||[])[1];if(w==='elif'){k++;br.push({c:head(x,'elif'),n:x.n,body:block(['elif','else','end'])});continue}
    if(w==='else'){k++;if(!/^else\s*:$/.test(x.t))err(x.n,'se esperaba «else:»');els=block(['end']);continue}break}
   if(k>=L.length)err(l.n,'falta «end» para if');k++;out.push({k:'if',br,els,n:l.n});continue}
  if(kw==='while'){const c=head(l,'while'),body=block(['end']);if(k>=L.length)err(l.n,'falta «end» para while');k++;out.push({k:'while',c,body,n:l.n});continue}
  if(kw==='thread'||kw==='run'||kw==='join'||kw==='kill')err(l.n,`«${kw}» (hilos) no se simula en el nodo Script: usa el nodo Hilo`);
  if(kw==='return'){out.push({k:'ret',e:l.t.slice(6).trim(),n:l.n});continue}
  if(l.t==='break'||l.t==='continue'||l.t==='halt'){out.push({k:l.t,n:l.n});continue}
  if((m=l.t.match(/^(local|global)\s+([A-Za-z_]\w*)\s*(?:=(?!=)\s*(.+))?$/))){out.push({k:'set',mode:m[1],v:m[2],e:m[3],n:l.n});continue}
  if((m=l.t.match(/^([A-Za-z_]\w*)\s*(\[.+\])?\s*=(?!=)\s*(.+)$/))){if(!okName(m[1]))err(l.n,'nombre no válido '+m[1]);out.push({k:'set',v:m[1],idx:m[2]?m[2].slice(1,-1):null,e:m[3],n:l.n});continue}
  if(/:$/.test(l.t))err(l.n,`«${l.t}»: solo def, if, elif, else y while terminan en «:»`);
  out.push({k:'x',t:l.t,n:l.n})}
  return out}
 const prog=block([]);return prog}
function scrAssign(s,val){const ls=locs(),l=ls[ls.length-1];if(s.idx!=null){const tgt=l&&s.v in l.v&&!l.g.has(s.v)?l.v:V;const a=tgt[s.v];if(!Array.isArray(a))throw new Error(`«${s.v}» no es una lista`);a[Math.round(num(evalExpr(s.idx)))]=val;return}
 if(!l||s.mode==='global'||l.g.has(s.v)&&s.mode!=='local'){if(l&&s.mode==='global')l.g.add(s.v);V[s.v]=val;return}
 if(s.mode==='local'||s.v in l.v||!(s.v in V))l.v[s.v]=val;else V[s.v]=val}
function* scrCallG(f,args){const fn=ufn()[f];if(args.length>fn.args.length)throw new Error(`${f}() recibe ${fn.args.length} argumentos y se le pasan ${args.length}`);
 const v={};fn.args.forEach((a,i)=>{if(i<args.length)v[a.name]=args[i];else if(a.def!=null)v[a.name]=evalExpr(a.def);else throw new Error(`${f}(): falta el argumento ${a.name}`)});
 const ls=locs();if(ls.length>60)throw new Error(`${f}(): demasiadas llamadas anidadas`);ls.push({v,g:new Set()});
 try{yield* scrRun(fn.body);return null}catch(e){if(e instanceof ScrRet)return e.v;throw e}finally{ls.pop()}}
function* scrRun(list){for(const s of list){yield{gate:1};try{switch(s.k){
 case'def':ufn()[s.name]=s;break;
 case'set':if(s.e==null){const l=locs()[locs().length-1];if(l&&s.mode==='global')l.g.add(s.v);else if(l)l.v[s.v]=l.v[s.v]??0;else if(!(s.v in V))V[s.v]=0;break}scrAssign(s,yield* scrEval(s.e));break;
 case'if':{let done=false;for(const b of s.br)if(truthy(yield* scrEval(b.c))){yield* scrRun(b.body);done=true;break}if(!done&&s.els)yield* scrRun(s.els);break}
 case'while':{let it=0;while(truthy(yield* scrEval(s.c))){if(++it%2000===0)yield{spin:1};try{yield* scrRun(s.body)}catch(e){if(e===SCR_BRK)break;if(e===SCR_CNT)continue;throw e}}break}
 case'ret':throw new ScrRet(s.e?yield* scrEval(s.e):null);
 case'break':throw SCR_BRK;case'continue':throw SCR_CNT;
 case'halt':{const e=new Error('Programa detenido por halt en el Script');e.halt=true;throw e}
 case'x':yield* scrStmt(s.t);break}}
 catch(e){if(e instanceof ScrRet||e===SCR_BRK||e===SCR_CNT||e.halt||e.message===STOP||e.scr)throw e;const x=new Error(`línea ${s.n}: ${e.message}`);x.scr=1;throw x}}}
/* expresión que puede llamar a funciones del Script (con sleep dentro solo si es una sentencia) */
const scrWhole=a=>{let d=0,q='';for(const c of a){if(q){if(c===q)q='';continue}if(c==='"'||c==="'"){q=c;continue}if(c==='(')d++;if(c===')'){d--;if(d<0)return false}}return d===0};
function* scrEval(src){const m=String(src).trim().match(/^([A-Za-z_]\w*)\s*\(([\s\S]*)\)$/);if(m&&ufn()[m[1]]&&scrWhole(m[2])){const a=m[2].trim()?evalExpr('['+m[2]+']'):[];return yield* scrCallG(m[1],a)}return evalExpr(src)}
function* scrStmt(line){let mt;
 if((mt=line.match(/^([A-Za-z_]\w*)\s*\(([\s\S]*)\)$/))&&ufn()[mt[1]]){yield* scrEval(line);return}
 if((mt=line.match(/^sleep\((.*)\)$/))){yield{wait:num(evalExpr(mt[1]))};return}
 if((mt=line.match(/^(movej|movel|movep)\s*\(([\s\S]*)\)$/))){const parts=scrSplit(mt[2]),pos=[],nm={};for(const p of parts){const x=p.match(/^([A-Za-z_]\w*)\s*=(?!=)\s*([\s\S]+)$/);if(x)nm[x[1]]=evalExpr(x[2]);else pos.push(evalExpr(p))}
  const tg=pos[0];if(!Array.isArray(tg)||tg.length!==6)throw new Error(mt[1]+'(): se esperaba una pose p[x, y, z, rx, ry, rz] o una lista de 6 ángulos');
  const isP=!!tg.__pose||/^\s*p\s*\[/.test(parts[0]),pm=p=>K.q2m(K.rv2q(p.slice(3).map(num)),p.slice(0,3).map(num));
  if(mt[1]==='movej'){let q=tg.map(num);if(isP){const r=K.ik(pm(tg),S.q,tcpM());if(!r.ok)throw new Error('movej(): el robot no puede alcanzar esa pose');q=r.q}const v=nm.v!=null?num(nm.v)*r2d:60,a=nm.a!=null?num(nm.a)*r2d:80;yield{run:()=>moveJ(q,v,a)}}
  else{const T=isP?pm(tg):K.fk(tg.map(num),tcpM()).tool;const v=nm.v!=null?num(nm.v):0.25,a=nm.a!=null?num(nm.a):1.2;yield{run:()=>moveL(T,v,a)}}return}
 if(/^sync\(\s*\)$/.test(line)){yield{wait:0.008};return}
 if((mt=line.match(/^set_standard_digital_out\((.*),(.*)\)$/))){S.DO[num(evalExpr(mt[1]))]=truthy(evalExpr(mt[2]));return}if((mt=line.match(/^(write_output_(?:boolean|integer|float)_register)\((.*),(.*)\)$/))){regWrite(mt[1],evalExpr(mt[2]),evalExpr(mt[3]));return}if((mt=line.match(/^set_configurable_digital_out\((.*),(.*)\)$/))){S.CO[num(evalExpr(mt[1]))]=truthy(evalExpr(mt[2]));return}if((mt=line.match(/^set_tool_digital_out\((.*),(.*)\)$/))){S.TDO[num(evalExpr(mt[1]))]=truthy(evalExpr(mt[2]));return}if((mt=line.match(/^set_standard_analog_out\((.*),(.*)\)$/))){const k=num(evalExpr(mt[1])),f=num(evalExpr(mt[2]));S.AO[k]=S.AOm[k]==='I'?4+16*f:10*f;return}
 if((mt=line.match(/^textmsg\((.*)\)$/))){const a=scrSplit(mt[1]).map(x=>fmtV(evalExpr(x)));log('Script: '+a.join(''));return}
 if((mt=line.match(/^popup\((.*?)(,.*)?\)$/))){yield{popup:fmtV(evalExpr(mt[1]))};return}
 log('Script: «'+line+'» = '+fmtV(evalExpr(line)))}
/* llamada desde una expresión (sin esperas posibles) */
function scrCallSync(f,a){const g=scrCallG(f,a);let r=g.next(),n=0;while(!r.done){const y=r.value;if(y.wait!=null||y.popup!=null||y.run)throw new Error(`${f}() usa sleep(), popup() o un movimiento: llámala como sentencia, no dentro de una expresión`);if(++n>200000)throw new Error(`${f}() no termina (¿bucle infinito?)`);r=g.next()}return r.value}
async function runScript(code,ctx){let prog;try{prog=scrParse(code)}catch(e){throw new Error('Script, '+e.message)}
 const g=scrRun(prog);let r=g.next(),busy=0;
 try{while(!r.done){const y=r.value;if(y.gate){if(++busy>20000)throw new Error('el Script lleva demasiadas instrucciones sin sleep() ni sync(): el controlador real lo pararía');await gate(ctx)}else if(y.spin){await nextFrame()}else if(y.run){busy=0;if(ctx.thread)throw new Error('Los hilos no pueden mover el robot');await y.run()}else if(y.wait!=null){busy=0;await waitSec(y.wait)}else if(y.popup!=null){busy=0;const ok=await popup('Mensaje',y.popup,'msg');if(!ok)throw new Error(STOP)}r=g.next()}}
 catch(e){if(e.message===STOP||e.halt)throw e;throw new Error('Script, '+e.message.replace(/^Script, /,''))}}
async function execNode(n,ctx){await gate(ctx);mark(n,ctx);if(ctx.thread&&MOTION.has(n.t))throw new Error(`Los hilos no pueden mover el robot («${label(n)}»)`);
 switch(n.t){
 case'move':await execMove(n,ctx);break;
 case'wp':await execWp(n,ctx);break;
 case'dir':await execDir(n,ctx);break;
 case'wait':await execWait(n,ctx);break;
 case'set':doSet(n);leaf(ctx);break;
 case'popup':{const ok=await popup(n.kind==='err'?'Error':n.kind==='warn'?'Advertencia':'Mensaje',n.text,n.kind);if(!ok)throw new Error(STOP);break}
 case'halt':{const e=new Error('Programa detenido por el nodo Detener');e.halt=true;throw e}
 case'payload':S.payload=+n.kg;log(`Carga útil: ${n.kg} kg`);break;
 case'folder':case'pre':case'palgen':case'palbef':case'palaft':case'paleach':case'palsep':await execList(n.kids,ctx);break;
 case'pal':await execPal(n,ctx);break;case'palpats':case'palpat':case'pallay':case'palitem':break;
 case'loop':{const k='bucle_'+n.id;try{for(let i=0;n.mode==='always'||(n.mode==='n'?i<n.n:truthy(evalExpr(n.expr)));i++){V[k]=i+1;await nextFrame();await execList(n.kids,ctx)}}catch(e){if(e instanceof NoPart)log(`Bucle terminado: ${e.message}`,'o');else throw e}break}
 case'call':{const s=root.kids.find(k=>k.t==='sub'&&k.name===n.sub);if(!s)throw new Error(`Llamar: no existe el subprograma «${n.sub}»`);await execList(s.kids,ctx);break}
 case'assign':V[n.var]=evalExpr(n.expr);leaf(ctx);break;
 case'script':await runScript(n.code,ctx);leaf(ctx);break;
 case'switch':{const v=evalExpr(n.expr);const c=n.kids.find(k=>k.t==='case'&&!k.off&&eqv(evalExpr(k.val),v))||n.kids.find(k=>k.t==='default'&&!k.off);if(c){mark(c,ctx);await execList(c.kids,ctx)}break}
 case'timer':{const t=timers[n.var]||(timers[n.var]={run:false,t:0});if(n.act==='start')t.run=true;if(n.act==='stop')t.run=false;if(n.act==='reset')t.t=0;V[n.var]=+t.t.toFixed(2);break}
 case'home':await moveJ(S.home||HOME,60,80);leaf(ctx);break;
 case'seek':{const d=dirVec(n),T=FK.tool.slice(),L=n.max/1000;T[3]+=d[0]*L;T[7]+=d[1]*L;T[11]+=d[2]*L;const res=await moveL(T,n.v/1000,1.2,contact);if(res!=='until')throw new Error(`Buscar: no hay contacto en ${n.max} mm`);log('Buscar: contacto a Z '+mm(FK.tool[11])+' mm');await execList(n.kids,ctx);break}
 case'force':log('Fuerza: modo fuerza no simulado; se ejecuta el contenido como movimiento normal');await execList(n.kids,ctx);break;
 case'conveyor':log('Seguimiento de cinta no simulado; se ejecuta el contenido');await execList(n.kids,ctx);break;
 case'screw':log(`Atornillado no simulado: espera ${n.sec} s`);await waitSec(n.sec);leaf(ctx);break;
 case'pallet':{const N=n.rows*n.cols;let i=0;try{for(;i<N;i++){V.palet_posicion=i+1;const off=K.tr((i%n.cols)*n.dx/1000,Math.floor(i/n.cols)*n.dy/1000,0);await execList(n.kids,{...ctx,M:off,da:0})}log(`Paletizado: palé completo (${N} posiciones)`,'o')}
  catch(e){if(e instanceof NoPart)log(`Paletizado terminado tras ${i} pieza${i===1?'':'s'}: ${e.message}`,'o');else throw e}break}
 case'cam':{let cal=camCal(n.fv);if(!cal&&n.ref&&n.snap){cal={fv:n.fv,q:n.snap.slice(),dist:n.ref.d||0.29,ang:0,acc:2,err:null,tilt:S.tilt,t:Date.now(),auto:true};cams().push(cal);save();log(`La posición de foto ${n.fv} no estaba calibrada: se usa una calibración aproximada (±2 mm). Calíbrala en Instalación > Cámara`,'w')}
  if(!cal)throw new Error(`Cam Locate: la posición de foto «${n.fv}» no está calibrada (Instalación > Cámara > Posiciones de foto)`);if(calBad(cal))throw new Error(`Cam Locate: ${calBad(cal)}; vuelve a calibrar «${n.fv}»`);
  await moveJ(cal.q,60,80);await waitSec(0.5);if(!n.ref)throw new Error('Cam Locate: falta enseñar el objeto (abre el asistente)');const r=detect(n.thr,n.ref.d,n.model,cal.acc);if(r.ok&&n.noRot)r.pose.a=n.ref.a;
  if(!r.ok){V.cam_encontrada=false;V.cam_puntuacion=r.best?Math.round(r.best*100):0;throw new NoPart('Cam Locate no encuentra piezas ('+r.msg+')')}
  const da=wrapH(r.pose.a-n.ref.a),a1=n.ref.a+da;const Mx=K.mul(K.mul(K.tr(r.pose.x,r.pose.y,0),K.rz(a1)),K.mul(K.rz(-n.ref.a),K.tr(-n.ref.x,-n.ref.y,0)));
  CAMX[n.fv]={M:Mx,da};V[n.fv]=[+r.pose.x.toFixed(4),+r.pose.y.toFixed(4),0,0,0,+r.pose.a.toFixed(4)];V.object_location=[+r.pose.x.toFixed(4),+r.pose.y.toFixed(4),+(n.model&&n.model.meth==='par'?n.model.h/1000:PH).toFixed(4),0,0,+r.pose.a.toFixed(4)];Object.assign(V,{cam_puntuacion:Math.round(r.score*100),cam_encontrada:true,cam_x:+(r.pose.x*1000).toFixed(1),cam_y:+(r.pose.y*1000).toFixed(1),cam_rz:+(r.pose.a*r2d).toFixed(1),cam_visibles:r.count});
  log(`Cam Locate: pieza ${r.id} en X ${mm(r.pose.x)}, Y ${mm(r.pose.y)} mm, ${(r.pose.a*r2d).toFixed(1)}°, puntuación ${Math.round(r.score*100)} % (${r.count} a la vista)`,'o');leaf(ctx);
  await execList(n.kids,ctx);break}
 case'grip':await gripper(n.close);leaf(ctx);break}}
function validate(){let bad=null;const w=n=>{if(bad||n.off)return;if(n.t==='wp'&&n.wt==='fixed'&&!n.q||n.t==='palitem'&&!n.q||ioUndef(n))bad=n;(n.kids||[]).forEach(w)};w(root);if(root.preOn&&root.pre)w(root.pre);return bad}
function runThread(th){(async()=>{try{while(S.running){await nextFrame();await execList(th.kids,{thread:true})}}catch(e){if(e.message!==STOP&&S.running){S.err='Hilo '+th.name+': '+e.message;log(S.err,'e');stopRun();popup('Parada',S.err+'.','err',true)}}})()}
async function run(step,fs,remote){if(S.estop||S.sgStop||!S.power&&!S.running){if(remote)log('Arranque remoto rechazado: el robot no está en Normal','e');else cantProceed();return}if(S.running){S.step=!!step;S.paused=false;return}
 if(mo)return;if(!root.kids.some(k=>!['sub','thread','event','comment'].includes(k.t))){log('El programa está vacío','e');return}
 const bad=validate();if(bad){sel='n'+bad.id;renderTree();popup('No se puede ejecutar',bad.t==='palitem'?`El elemento «${bad.name}» del palé no está definido.`:bad.t==='wp'?`El punto de paso «${bad.name}» no está definido.`:`El nodo «${label(bad)}» no está definido.`,'err',true);return}
 if(S.recov){popup('Modo de recuperación','No se pueden ejecutar programas en modo de recuperación. Mueve el brazo dentro de los límites de seguridad desde Mover o con Freedrive.','err',true);return}
 if(!fs&&!remote&&!await moveIntoPos(firstQ()))return;if(S.running||mo)return;
 for(const k in V)delete V[k];V[SFN]={};V[SLOC]=[];for(const k in CAMX)delete CAMX[k];timers={};
 try{for(const v of S.ivars)V[v.name]=evalExpr(v.expr)}catch(e){popup('Variables de instalación',`Error en ${e.message}.`,'err',true);return}
 try{for(const v of root.vars)V[v.name]=evalExpr(v.expr)}catch(e){popup('Variables',`Error en el valor inicial: ${e.message}.`,'err',true);return}
 syncHome();S.running=true;S.paused=false;S.step=!!step;S.err='';S.aborted=false;S.ifw=[];S.t0=performance.now();clearTrail();log('Programa iniciado');
 events=root.kids.filter(k=>k.t==='event'&&!k.off);evPrev=new Map();pendEv=[];root.kids.filter(k=>k.t==='thread'&&!k.off).forEach(runThread);
 if(CUR===UIR&&!$('#pg-program').hidden&&!$('#cmd').hidden)setRT('gfx');
 try{if(fs){log('Ejecución desde la selección: '+label(fs.at(-1)));await nextFrame();await execFrom(root.kids,fs,0)}else{if(root.preOn&&root.pre&&!root.pre.off)await execList(root.pre.kids,{});do{await nextFrame();await execList(root.kids,{})}while(root.loop&&S.running)}log('Programa terminado','o')}
 catch(e){if(e.message===STOP)log('Programa detenido');else if(e.halt)log(e.message);else if(e instanceof NoPart&&root.loop)log('Programa terminado: '+e.message,'o');else{S.err=e.message;S.aborted=true;S.abortEdge=true;log(e.message,'e');popup(e instanceof NoPart?'Cam Locate':/^Parada de protección/.test(e.message)?'Parada de protección':'Parada',e.message+'.','err',true)}}
 S.running=false;S.paused=false;S.step=false;cur=null;renderTree()}
function stopRun(){S.running=false;S.paused=false;S.step=false;stopMotion(STOP);waits.forEach(w=>w.rej(new Error(STOP)));waits=[];closePopup(false)}
$('#play').onclick=()=>{if(S.running&&!S.paused&&!S.step){S.paused=true;return}run(false)};$('#stepB').onclick=()=>run(true);$('#stop').onclick=stopRun;
async function manual(fn){if(S.running||mo)return;if(!S.power){cantProceed();return}S.err='';try{await fn()}catch(e){if(e.message!==STOP){S.err=e.message;log(e.message,'e')}}}
function urscript(sub,sm){const f4=v=>v.toFixed(4),L=['def '+root.name.replace(/\W/g,'_')+'():',`  set_tcp(p[0, 0, ${f4(S.tcpZ)}, 0, 0, 0])`,...root.vars.map(v=>`  ${v.name} = ${v.expr}`)];{const wv=n=>{if(n.t==='pal'&&!n.off)L.push(`  ${n.cnt||n.name+'_cnt'} = 1`);(n.kids||[]).forEach(wv)};wv(root)}
 const ps=q=>{const T=toolOf(q).slice();return`p[${[T[3],T[7],T[11],...K.q2rv(K.m2q(T))].map(f4).join(', ')}]`};
 let NX=null,CA=null;const SKIP=new Set(),seq=(a,ind,m,rel)=>(a||[]).forEach((k,i)=>{let j=i+1;while(a[j]&&a[j].off)j++;NX=a[j]||null;CA=a;w(k,ind,m,rel)}),kids=(n,ind,m,rel)=>seq(n.kids,ind,m,rel);
 const w=(n,ind,m,rel)=>{if(n.off)return;const r=x=>rel?`pose_trans(${rel}, ${x})`:x,J=ind+'  ';switch(n.t){
  case'move':kids(n,ind,n,camFvs().includes(n.feat)||palNames().includes(n.feat)?n.feat:(rel==='palet'?rel:null));break;
  case'pal':palScript(n,ind,L,kids,f4);break;case'palgen':case'palbef':case'palaft':case'paleach':case'palsep':kids(n,ind,m,rel);break;case'palpats':case'pallay':case'palpat':case'palitem':break;
  case'wp':{const mt=m?m.mt:'J',sp=spdOf(n,m||fill({t:'move'})),br=m?blendR(n,m)/1000:0,tail=`${mt==='J'?`a=${(sp.a*d2r).toFixed(3)}, v=${(sp.v*d2r).toFixed(3)}`:`a=${(sp.a/1000).toFixed(3)}, v=${(sp.v/1000).toFixed(3)}`}${br?`, r=${f4(br)}`:''})  # ${n.name}`;
   const tgt=n.wt==='var'?n.vname:n.wt==='rel'?`pose_add(get_actual_tcp_pose(), ${n.rel&&n.rel.to?`p[${[0,1,2].map(i=>f4((i<2?-1:1)*(K.pos(toolOf(n.rel.to))[i]-K.pos(toolOf(n.rel.from))[i]))).join(', ')}, 0, 0, 0]`:'?'})`:n.q?(!rel?`[${n.q.map(f4).join(', ')}]`:r(`get_forward_kin([${n.q.map(f4).join(', ')}])`)):null;
   if(!tgt){L.push(`${ind}# ${n.name}: sin definir`);break}const U=n.kids.filter(k=>k.t==='until');if(U.length)L.push(`${ind}# Hasta: ${U.map(label).join(' / ')} (se vigila durante el movimiento)`);
   L.push(mt==='J'?`${ind}movej(${tgt.startsWith('[')?tgt:`get_inverse_kin(${tgt})`}, ${tail}`:`${ind}move${mt==='P'?'p':'l'}(${tgt}, ${tail}`);kids(n,ind,m,rel);break}
  case'dir':L.push(`${ind}# Dirección ${dirTxt(n)} hasta: ${n.kids.map(label).join(' / ')}`,`${ind}movel(${n.fr==='base'?'pose_add':'pose_trans'}(get_actual_tcp_pose(), p[${[0,1,2].map(i=>i===n.ax?f4((n.fr==='base'&&i<2?-1:1)*n.sg*0.4):'0').join(', ')}, 0, 0, 0]))`);kids(n,ind,m,rel);break;
  case'until':kids(n,ind,m,rel);break;
  case'wait':waitScr(n,ind,J,L);break;
  case'set':setScrL(n,ind,L);break;
  case'popup':L.push(`${ind}popup("${n.text.replace(/"/g,"'")}", ${n.kind==='err'?'error=True, ':n.kind==='warn'?'warning=True, ':''}blocking=True)`);break;case'halt':L.push(`${ind}halt`);break;case'comment':L.push(`${ind}# ${n.text}`);break;
  case'payload':L.push(`${ind}set_payload(${n.kg})`);break;case'folder':case'pre':L.push(`${ind}# ${label(n)}`);kids(n,ind,m,rel);break;
  case'loop':if(n.mode==='n'){L.push(`${ind}${'bucle_'+n.id} = 0`,`${ind}while ${'bucle_'+n.id} < ${n.n}:`);kids(n,J,m,rel);L.push(`${J}${'bucle_'+n.id} = ${'bucle_'+n.id} + 1`,`${ind}end`)}else{L.push(`${ind}while ${n.mode==='always'?'True':exprScr(n.expr)}:`);kids(n,J,m,rel);L.push(`${ind}end`)}break;
  case'sub':break;case'call':L.push(`${ind}${n.sub}()`);break;case'assign':L.push(`${ind}${n.var} = ${exprScr(n.expr)}`);break;
  case'if':case'elif':case'else':{if(SKIP.has(n))break;if(n.t==='if'){const ch=[n];for(let j=CA.indexOf(n)+1;j<CA.length;j++){const x=CA[j];if(x.off)continue;if(x.t!=='elif'&&x.t!=='else')break;ch.push(x);if(x.t==='else')break}
   if(ch.some(x=>x.cc&&x.t!=='else')){ch.slice(1).forEach(x=>SKIP.add(x));const g=(k,ind)=>{const c=ch[k];if(!c)return;if(c.t==='else'){kids(c,ind,m,rel);return}const J=ind+'  ',J2=J+'  ',J3=J2+'  ',e=exprScr(c.expr);
    if(!c.cc){L.push(`${ind}if ${e}:`);kids(c,J,m,rel);if(ch[k+1]){L.push(`${ind}else:`);g(k+1,J)}L.push(`${ind}end`);return}
    const f=`thread_flag_${c.id}`,h=`thread_handler_${c.id}`,T=`Thread_if_${c.id}`;
    L.push(`${ind}global ${f} = 0`,`${ind}thread ${T}():`);kids(c,J,m,rel);L.push(`${J}${f} = 1`,`${ind}end`,`${ind}if ${e}:`,`${J}global ${h} = run ${T}()`,`${J}while (${f} == 0):`,`${J2}if not(${e}):`,`${J3}kill ${h}`,`${J3}${f} = 2`,`${J2}else:`,`${J3}sync()`,`${J2}end`,`${J}end`,`${ind}else:`,`${J}${f} = 2`,`${ind}end`);
    if(ch[k+1]){L.push(`${ind}if (${f} == 2):`);g(k+1,J);L.push(`${ind}end`)}};g(0,ind);break}}
   const go=NX&&(NX.t==='elif'||NX.t==='else')&&n.t!=='else';L.push(n.t==='else'?`${ind}else:`:`${ind}${n.t==='if'?'if':'elif'} ${exprScr(n.expr)}:`);kids(n,J,m,rel);if(!go)L.push(`${ind}end`);break}
  case'script':String(n.code).split('\n').forEach(x=>L.push(ind+x));break;case'event':case'thread':break;
  case'switch':L.push(`${ind}sw_${n.id} = ${exprScr(n.expr)}`);n.kids.forEach((c,i)=>{if(c.t==='case'){L.push(`${ind}${i?'elif':'if'} sw_${n.id} == ${c.val}:`);kids(c,J,m,rel)}else{L.push(`${ind}else:`);kids(c,J,m,rel)}});L.push(`${ind}end`);break;
  case'timer':L.push(`${ind}# Temporizador ${n.var}: ${n.act}`);break;case'home':L.push(`${ind}movej([${(S.home||HOME).map(f4).join(', ')}], a=1.396, v=1.047)  # Home`);break;
  case'seek':L.push(`${ind}# Buscar ${dirTxt(n)} hasta contacto (máx. ${n.max} mm)`);kids(n,ind,m,rel);break;case'force':L.push(`${ind}force_mode(tool_pose(), [0, 0, 1, 0, 0, 0], [0, 0, ${n.fz}, 0, 0, 0], 2, [0.1, 0.1, 0.15, 0.35, 0.35, 0.35])`);kids(n,ind,m,rel);L.push(`${ind}end_force_mode()`);break;
  case'conveyor':L.push(`${ind}# Seguimiento de cinta`);kids(n,ind,m,rel);break;case'screw':L.push(`${ind}# Atornillado ${n.torque} N·m`);break;
  case'pallet':L.push(`${ind}# Paletizado ${n.cols} x ${n.rows}`,`${ind}pos = 0`,`${ind}while pos < ${n.rows*n.cols}:`,`${J}palet = p[(pos % ${n.cols}) * ${f4(-n.dx/1000)}, floor(pos / ${n.cols}) * ${f4(-n.dy/1000)}, 0, 0, 0, 0]`);kids(n,J,m,'palet');L.push(`${J}pos = pos + 1`,`${ind}end`);break;
  case'cam':L.push(`${ind}# Cam Locate (URCap de Robotiq), umbral ${n.thr} %`,`${ind}movej([${n.snap.map(f4).join(', ')}], a=1.396, v=1.047)  # posición de foto`,`${ind}${n.fv} = localizar_objeto(${(n.thr/100).toFixed(2)})  # pose de la pieza localizada`,`${ind}if objeto_localizado:`);kids(n,J,m,rel);L.push(`${ind}end`);break;
  case'grip':L.push(`${ind}${n.close?'rq_close_and_wait()':'rq_open_and_wait()'}`);break}};
 if(sub){const L0=L.length;seq(sub,'',sm||null,null);return L.slice(L0)}
 root.kids.filter(k=>k.t==='sub'&&!k.off).forEach(s=>{L.push(`  def ${s.name}():`);seq(s.kids,'    ',null,null);L.push('  end')});
 root.kids.filter(k=>k.t==='thread'&&!k.off).forEach(t=>{L.push(`  thread ${t.name}():`,'    while True:');seq(t.kids,'      ',null,null);L.push('      sync()','    end','  end',`  run ${t.name}()`)});
 root.kids.filter(k=>k.t==='event'&&!k.off).forEach(e=>{L.push(`  thread Evento_${e.id}():`,'    while True:',`      if ${exprScr(e.expr)}:`);seq(e.kids,'        ',null,null);L.push('      end','      sync()','    end','  end',`  run Evento_${e.id}()`)});
 if(root.preOn&&root.pre)w(root.pre,'  ',null,null);
 const start=L.length;seq(root.kids,root.loop?'    ':'  ',null,null);if(root.loop){L.splice(start,0,'  while True:');L.push('  end')}
 L.push('end');return L.join('\n')}
/* ================= exportar para PolyScope (.urp / .script) ================= */
// Un .urp es XML (formato XStream de PolyScope 5) comprimido con gzip. Nodos nativos: Move/Waypoint fijo, Wait,
// Set DO, Popup, Halt, Comment, Folder, Loop, Assignment, If/ElseIf/Else, Script, BeforeStart, SubProgram y Thread.
// Lo que PolyScope no tiene sin URCaps (Cam Locate, pinza, paletizado simulado…) se exporta como Script con su URScript.
function urpXml(){
 const f=v=>String(+(+v).toFixed(10)),E=(tag,a={},kids=[],text=null)=>({tag,a,kids,text,par:null}),xe=s=>String(s).replace(/&/g,'&amp;').replace(/</g,'&lt;').replace(/>/g,'&gt;').replace(/"/g,'&quot;');
 const exprE=s=>{const o=[],str=exprStore(s==null?'':s),chs=t=>{for(const c of t)o.push(E('ExpressionChar',{character:c}))};let last=0;
  str.replace(PIN_RE,(m,b,i,off)=>{chs(str.slice(last,off));const p=pinP(m);if(!p||/^GP/.test(p.g.g))chs(p?pinScr(m):m);else o.push(E('ExpressionIO',{},[E('pin',{referencedName:p.id})]));last=off+m.length;return m});chs(str.slice(last));return E('expression',{},o)};
 const pinE=id=>E('pin',{referencedName:id});
 const R=new Map(),ref=(key,make)=>{if(R.has(key)){const e=E(make().tag);e.ref=R.get(key);return e}const e=make();R.set(key,e);return e};
 const ident=s=>{let x=String(s||'').normalize('NFD').replace(/[̀-ͯ]/g,'').replace(/\W/g,'_');if(!/^[A-Za-z]/.test(x))x='n_'+x;return x.slice(0,40)};
 const used=new Set(),uniq=b=>{let x=ident(b),i=2;while(used.has(x))x=ident(b)+'_'+i++;used.add(x);return x};
 let nLoop=0,nScr=0;const notes=[],WPN=new Map(),wpName=b=>{if(!WPN.has(b))WPN.set(b,uniq(b));return WPN.get(b)};
 const tcp=`0.0, 0.0, ${f(S.tcpZ)}, 0.0, 0.0, 0.0`,feat=()=>ref('feat:base',()=>E('feature',{class:'GeomFeatureReference',referencedName:'Joint_0_name'}));
 const scrNode=(lines,why)=>{lines=lines.filter(l=>l.trim()!=='');if(!lines.length)return null;if(why)notes.push(why);
  if(lines.length===1&&!/:\s*(#.*)?$/.test(lines[0]))return E('Script',{type:'Line'},[exprE(lines[0].trim())]);
  return E('Script',{type:'File'},[E('cachedContents',{},[],lines.join('\n')+'\n'),E('file',{},[],`/programs/${ident(root.name)}_script_${++nScr}.script`)])};
 const scrOf=(n,m,why)=>scrNode(urscriptOf([n],m),why);
 const wpE=(n,m)=>{const mt=m?m.mt:'J',mp={};if(n.par==='own')Object.assign(mp,mt==='J'?{jointSpeed:f(n.v*d2r),jointAcceleration:f(n.a*d2r),cartesianSpeed:'0.25',cartesianAcceleration:'1.2'}:{jointSpeed:'1.0471975511965976',jointAcceleration:'1.3962634015954636',cartesianSpeed:f(n.v/1000),cartesianAcceleration:f(n.a/1000)});
  const br=m?blendR(n,m):0;if(br>0||n.par==='own')mp.blendRadius=f(br/1000);
  return E('Waypoint',{type:'Fixed',name:wpName(n.name||'Waypoint'),kinematicsFlags:'4'},[E('motionParameters',mp),E('position',{},[E('JointAngles',{angles:n.q.map(f).join(', ')}),E('TCPOffset',{pose:tcp}),kinE('Kinematics')]),E('BaseToFeature',{pose:'0.0, 0.0, 0.0, 0.0, 0.0, 0.0'})])};
 const wpU=n=>E('Waypoint',{type:'Fixed',name:wpName(n.name||'Waypoint'),kinematicsFlags:'-1'},[E('motionParameters',{})]);
 const kinE=t=>E(t,{status:'NOT_INITIALIZED',validChecksum:'false'},[E('deltaTheta',{value:'0.0, 0.0, 0.0, 0.0, 0.0, 0.0'}),E('a',{value:'0.0, -0.24355, -0.2132, 0.0, 0.0, 0.0'}),E('d',{value:'0.15185, 0.0, 0.0, 0.13105, 0.08535, 0.0921'}),E('alpha',{value:'1.570796327, 0.0, 0.0, 1.570796327, -1.570796327, 0.0'}),E('jointChecksum',{value:'-1, -1, -1, -1, -1, -1'})]);
 const moveE=(mt,v,a,kids)=>E('Move',{motionType:'Move'+mt,speed:f(v),acceleration:f(a),useActiveTCP:'true',positionType:'CartesianPose',optimoveEnabled:'false',optiMoveSpeed:'0.3',optiMoveAcceleration:'0.09'},[feat(),E('children',{},kids.length?kids:[E('Placeholder')])]);
 const list=(L,m)=>{const o=[];L.forEach(n=>{const e=node(n,m);if(e)o.push(...[].concat(e))});return o},ch=(L,m)=>E('children',{},(x=>x.length?x:[E('Placeholder')])(list(L,m)));
 const subDef=s=>E('subprogram',{name:uniq(s.name),keepHidden:'false',keepSynchronizedWithDisk:'false'},[ch(s.kids,null)]);
 const node=(n,m)=>{if(n.off)return null;switch(n.t){
  case'move':{if(camFvs().includes(n.feat))notes.push('Move con característica de Cam Locate exportado con las posiciones enseñadas (absolutas)');
   const kids=[];n.kids.forEach(k=>{const e=k.t==='wp'?(k.wt==='fixed'&&k.q?wpE(k,n):k.wt==='fixed'?wpU(k):scrOf(k,n,'Punto de paso relativo o variable exportado como Script')):node(k,n);if(e)kids.push(...[].concat(e));
    if(k.t==='wp'&&k.kids&&k.kids.some(u=>u.t==='until'&&!u.off))notes.push('Las condiciones «Hasta» no se exportan');});
   return moveE(n.mt,n.mt==='J'?n.vj*d2r:n.vl/1000,n.mt==='J'?n.aj*d2r:n.al/1000,kids)}
  case'wp':return n.wt==='fixed'&&n.q?moveE('J',1.0471975511965976,1.3962634015954636,[wpE(n,null)]):scrOf(n,m);
  case'home':return moveE('J',1.0471975511965976,1.3962634015954636,[wpE({name:'Home',q:S.home||HOME,par:'shared'},null)]);
  case'wait':return n.wt==='none'?E('Wait',{type:'NoWait'}):n.wt==='time'?E('Wait',{type:'Sleep'},[E('waitTime',{},[],f(n.sec))]):n.wt==='di'&&pinP(n.pin)?E('Wait',{type:'DigitalInput'},[pinE(n.pin),E('digitalValue',{},[],n.on?'1':'0')])
   :n.wt==='ai'&&pinP(n.pin)?E('Wait',{type:'AnalogInput'},[pinE(n.pin),E('analogComparison',{},[],n.cmp==='<'?'1':'0'),E('analogValue',{},[],f(n.val))]):E('Wait',{type:'Condition'},[exprE(n.expr)]);
  case'set':{const p=pinP(n.pin);if(n.sk==='none'||!n.sk)return E('Set',{type:'NoAction'});if(n.sk==='inc'||!p||/^GP/.test(p.g.g))return scrOf(n,m);
   if(n.sk==='do')return E('Set',{type:'DigitalOutput'},[pinE(p.id),E('digitalValue',{},[],n.on?'1':'0')]);if(n.sk==='ao')return E('Set',{type:'AnalogOutput'},[pinE(p.id),E('analogValue',{},[],f(n.val))]);
   if(n.sk==='pulse')return E('Set',{type:'SingleDigitalPulseActionState'},[E('SingleDigitalPulseActionState',{hiPulseInSeconds:f(n.pw)},[pinE(p.id)])]);return E('Set',{type:'ExpressionOutput'},[pinE(p.id),exprE(n.expr)])}
  case'popup':return E('Popup',{type:n.kind==='err'?'Error':n.kind==='warn'?'Warning':'Message',haltProgram:n.kind==='err'?'true':'false',message:n.text,inputType:'Text'});
  case'halt':return E('Halt');case'comment':return E('Comment',{comment:n.text});
  case'folder':return E('Folder',{name:n.name,keepHidden:'false'},[ch(n.kids,m)]);
  case'loop':{if(n.mode==='always')return E('Loop',{type:'Forever'},[ch(n.kids,m)]);if(n.mode==='n')return E('Loop',{type:'Counting',count:String(Math.max(1,Math.round(+n.n)||1))},[E('loopVariable',{name:'Loop_'+ ++nLoop,prefersPersistentValue:'false',favourite:'false'},[E('initializeExpression')]),ch(n.kids,m)]);
   return E('Loop',{type:'While',checkContinuously:'false'},[exprE(n.expr),ch(n.kids,m)])}
  case'assign':return E('Assignment',{valueSource:'Expression'},[ref('var:'+n.var,()=>E('variable',{name:n.var,prefersPersistentValue:'false',favourite:'false'},[E('initializeExpression')])),exprE(n.expr)]);
  case'if':return E('If',{type:'If',checkContinuously:n.cc?'true':'false'},[exprE(n.expr),ch(n.kids,m)]);
  case'elif':return E('If',{type:'ElseIf',checkContinuously:n.cc?'true':'false'},[exprE(n.expr),ch(n.kids,m)]);
  case'else':return E('If',{type:'Else',checkContinuously:'false'},[E('expression'),ch(n.kids,m)]);
  case'script':return scrNode(String(n.code).split('\n'));
  case'call':{const s=root.kids.find(k=>k.t==='sub'&&k.name===n.sub);if(!s)return E('Comment',{comment:'Llamar: '+(n.sub||'?')+' (no existe)'});return E('CallSubProgram',{},[ref('sub:'+s.id,()=>subDef(s))])}
  case'payload':return scrNode([`set_target_payload(${f(n.kg)}, [0.0, 0.0, 0.0])`]);
  case'grip':notes.push('La pinza se exporta como rq_open_and_wait()/rq_close_and_wait(): necesita el URCap de la pinza Robotiq en el robot');return scrOf(n,m);
  case'cam':notes.push('Cam Locate necesita el URCap de Robotiq: se exporta como carpeta; añade el nodo Cam Locate real y mete dentro sus movimientos');
   return E('Folder',{name:'Cam Locate '+n.fv,keepHidden:'false'},[ch([fill({id:-1,t:'comment',text:`Cam Locate (Robotiq): enseñar de nuevo y mover aquí dentro los nodos. Foto en [${n.snap.map(x=>(x*r2d).toFixed(1)).join(', ')}] grados`}),...n.kids],m)]);
  case'pal':return palUrp(n);
  case'sub':case'thread':case'event':case'until':case'case':case'default':return null;
  default:return scrOf(n,m,label(n)+': exportado como Script')}};
 const palUrp=n=>{const CA=(cls,type,dm,kids,lock)=>E('Contributed',{strategyClass:cls,strategyProgramNodeType:type,strategyURCapDeveloper:'Universal Robots',strategyURCapName:'polyscope-pallet-impl'},[E('dataModel',{},dm),...(lock?[E('state',{isChildrenLocked:'true'})]:[]),...(kids?[E('children',{},kids.length?kids:[E('Placeholder')])]:[])]);
  const D=(k,v)=>E('data',{key:k,value:String(v)}),xch=t=>[...String(t)].map(c=>E('ExpressionChar',{character:c}));
  const VE=(key,name,init)=>E('Variable',{key},[E('variable',{name,prefersPersistentValue:'false',favourite:'false'},[E('initializeExpression',{},init||[])])]);
  const JP=(key,q)=>E('JointPositions',{key},q.map((a,i)=>E('JointPosition',{key:`[${i+1}]`},[E('Angle',{key:'pos',value:f(a),unit:'RAD'})])));
  const zero='[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]',cal=p=>[D(p+'calibrationDeltaTheta',zero),D(p+'calibrationA','[0.0, -0.24355, -0.2132, 0.0, 0.0, 0.0]'),D(p+'calibrationD','[0.15185, 0.0, 0.0, 0.13105, 0.08535, 0.0921]'),D(p+'calibrationAlpha','[1.570796327, 0.0, 0.0, 1.570796327, -1.570796327, 0.0]'),D(p+'calibrationJointChecksum','[-1, -1, -1, -1, -1, -1]'),D(p+'calibrationStatus','0'),D(p+'calibrationValidChecksum','false'),D(p+'baseToFeature',zero),D(p+'TCPOffset',`[0.0, 0.0, ${f(S.tcpZ)}, 0.0, 0.0, 0.0]`)];
  const psPose=q=>{const T=toolOf(q).slice();return[T[3],T[7],T[11],...K.q2rv(K.m2q(T))]};
  const PoseE=(key,p)=>E('Pose',{key},[E('Position',{key:'posePosition'},['X','Y','Z'].map((a,i)=>E('Length',{key:a,value:f(p[i]),unit:'M'}))),E('Rotation',{key:'poseRotation'},['RX','RY','RZ'].map((a,i)=>E('Angle',{key:a,value:f(p[3+i]),unit:'RAD'})))]);
  const pats=kidOf(n,'palpats'),lay=kidOf(n,'pallay'),each=kidOf(n,'paleach'),sep=kidOf(n,'palsep'),bef=kidOf(n,'palbef'),aft=kidOf(n,'palaft'),PT={grid:'GRID',line:'LINE',irreg:'IRREGULAR'},IU=new Map(),nm=ident(n.name);
  const itemE=(k,pt,i)=>{const u=uid();IU.set(k,u);return CA('PositionNode','Item',[D('UUID',u),D('patternType',pt),D('index',i),...cal(''),VE('variable',ident(k.name)),...(k.q?[JP('jointpositions',k.q)]:[])],null)};
  const patE=p=>CA('PatternNode','Pattern',[D('UUID',p.uid),D('patternType',PT[p.pt]),...(p.pt==='grid'?[D('rows',Math.round(p.rows)),D('columns',Math.round(p.cols))]:p.pt==='line'?[D('objects',Math.round(p.n))]:[]),VE('nameVariable',ident(p.name))],p.kids.map((k,i)=>itemE(k,PT[p.pt],i)),true);
  const refVar=E('variable',{featureName:'referencePoint'}),sepVar=E('variable',{featureName:'separatorPoint'});
  const genMoves=(x,refQ)=>{const g=x.t==='palsep'?x:kidOf(x,'palgen');if(!g)return list(x.kids,null);const isS=x.t==='palsep',rN=isS?'separatorPoint':'referencePoint',rV=isS?sepVar:refVar;const rp=refQ?psPose(refQ).map(f).join(', '):'0.0, 0.0, 0.0, 0.0, 0.0, 0.0';let first=true;
   const mvE=m=>{const fe=first?E('feature',{class:'GeomFeatureReference',referencedName:rN}):Object.assign(E('feature',{class:'GeomFeatureVariable'}),{ref:rV});first=false;
    const wps=m.kids.filter(k=>k.t==='wp'&&!k.off).map(k=>{if(!k.q)return wpU(k);const w=wpE(k,m);const b=w.kids.find(y=>y.tag==='BaseToFeature');if(b)b.a.pose=rp;return w});
    return E('Move',{motionType:'Move'+m.mt,speed:f(m.mt==='J'?m.vj*d2r:m.vl/1000),acceleration:f(m.mt==='J'?m.aj*d2r:m.al/1000),useActiveTCP:'true',positionType:'CartesianPose',optimoveEnabled:'false',optiMoveSpeed:'0.3',optiMoveAcceleration:'0.09'},[fe,E('children',{},wps.length?wps:[E('Placeholder')])])};
   const kids=[];g.kids.filter(k=>!k.off).forEach(k=>{const e=k.t==='move'&&k.feat===n.name?mvE(k):k.t==='folder'&&k.lk?E('Folder',{name:k.name==='Coger separador'?'Pick Up Separator':'Tool action',keepHidden:'false'},[ch(k.kids,null)]):node(k,null);if(e)kids.push(...[].concat(e))});
   return isS?kids:[CA('GeneratedMovementNode','Generated Movements',[],kids,true)]};
  const wDM=x=>{const g=kidOf(x,'palgen'),W=[];const w=y=>{if(y.t==='wp')W.push(y);(y.kids||[]).forEach(w)};if(g)w(g);const A=W[0],X=W[W.length-1];
   return[...cal('Approach_'),...cal('Exit_'),D('currentWizardState',x.done?'LANDING':'SHOW_INFO'),...(x.t==='paleach'?[D('selectedPattern',(lay.layers[0]||{}).pat||''),D('selectedPosition',firstU())]:[]),...(A&&A.q?[JP('Approach_jointpositions',A.q)]:[]),...(X&&X.q?[JP('Exit_jointpositions',X.q)]:[]),...(x.ref?[PoseE('refBaseToFeature',[0,0,0,0,0,0]),PoseE('refPose',psPose(x.ref))]:[])]};
  const firstU=()=>{const p0=pats.kids.find(k=>k.t==='palpat'&&k.uid===(lay.layers[0]||{}).pat);return p0&&p0.kids[0]?IU.get(p0.kids[0])||'':''};
  const pk=[];if(n.bef&&bef)pk.push(CA('ActionBeforeNode','Action before palletizing',[],list(bef.kids,null)));
  pk.push(CA('PatternsNode','Patterns',[D('separator',!!pats.sep),E('Length',{key:'separatorHeight',value:f((+pats.sepH||0)/1000),unit:'M'})],pats.kids.map(k=>k.t==='palpat'?patE(k):itemE(k,'SEPARATOR',0)),true));
  pk.push(CA('LayersNode','Layers',[D('selectedPatterns','['+lay.layers.map(L=>L.pat).join(', ')+']'),D('separators','['+lay.layers.map(L=>!!L.sep).join(', ')+']')],null));
  pk.push(CA('AtEachPositionNode','At Each Item',wDM(each),each.kids.length?genMoves(each,each.ref):[]));
  if(sep&&pats.sep)pk.push(CA('SeparatorActionNode','Separator Action',[D('currentWizardState',sep.done?'LANDING':'SHOW_INFO')],sep.kids.length?genMoves(sep,sep.ref):[]));
  if(n.aft&&aft)pk.push(CA('ActionAfterNode','Action after palletizing',[],list(aft.kids,null)));
  const dm=[D('palletFeature','Base'),D('isPalletizing',!n.depal),D('beforeSelected',!!n.bef),D('afterSelected',!!n.aft),E('Variable',{key:'referencePoint'},[refVar]),E('Variable',{key:'separatorPoint'},[sepVar]),VE('qNearApproach','qNearApproach',xch('[0,0,0,0,0,0]')),VE('name',nm),VE('globalCountingVariable',ident(n.cnt||n.name+'_cnt'),xch('1')),VE('layerNumberVariable',nm+'_lno',xch('1')),VE('layerCountingVariable',nm+'_lct',xch('1')),VE('handleSeparatorVariable',nm+'_sep',[E('ExpressionToken',{token:'False'})]),VE('totalCountVariable',nm+'_tct',xch('1')),E('Length',{key:'objectHeight',value:f((+n.h||0)/1000),unit:'M'})];
  notes.push('Paletizado exportado como nodo Paletizado de PolyScope (patrones, capas, En cada elemento)');if(n.rem)notes.push('«Recordar la última posición» no se exporta: márcalo en PolyScope');
  return CA('PalletNode','Palletizing',dm,pk,true)};
 const top=[E('InitVariablesNode')];
 const pre=[...root.vars.map(v=>fill({id:-1,t:'assign',var:v.name,expr:v.expr})),...(root.preOn&&root.pre?root.pre.kids:[])];
 const evs=root.kids.filter(k=>k.t==='event'&&!k.off);if(evs.length)notes.push('Los nodos Evento se exportan como un hilo de Script');
 if(pre.length)top.push(E('SpecialSequence',{type:'BeforeStart'},[ch(pre,null)]));
 top.push(E('MainProgram',{runOnlyOnce:root.loop?'false':'true',InitVariablesNode:'true'},[ch(root.kids.filter(k=>!['sub','thread','event'].includes(k.t)),null)]));
 root.kids.filter(k=>k.t==='sub'&&!k.off).forEach(s=>{const e=ref('sub:'+s.id,()=>subDef(s));if(e.ref){const t=E('SubProgram');t.ref=e.ref;top.push(t)}else{e.tag='SubProgram';top.push(e)}});
 root.kids.filter(k=>k.t==='thread'&&!k.off).forEach(t=>top.push(E('Thread',{name:uniq(t.name),runOnlyOnce:'false'},[ch(t.kids,null)])));
 evs.forEach(ev=>{const L=urscriptOf(ev.kids,null);top.push(E('Thread',{name:uniq('Evento_'+ev.id),runOnlyOnce:'false'},[ch([fill({id:-1,t:'script',code:[`if ${ev.expr}:`,...L.map(l=>'  '+l),'end','sync()'].join('\n')})],null)]))});
 const doc=E('URProgram',{name:root.name,installation:'default',installationRelativePath:'default',directory:'/programs',createdIn:'5.26.3',lastSavedIn:'5.26.3',createdInPolyscopeProgramVersion:'2',lastSavedInPolycopeProgramVersion:'2'},[kinE('kinematics'),E('children',{},top)]);
 // rutas XStream (relativas) para las referencias repetidas
 const path=new Map(),walk=(e,p)=>{path.set(e,p);const cnt={};e.kids.forEach(k=>{k.par=e;cnt[k.tag]=(cnt[k.tag]||0)+1;walk(k,p.concat(cnt[k.tag]>1?`${k.tag}[${cnt[k.tag]}]`:k.tag))})};walk(doc,['URProgram']);
 const rel=(a,b)=>{const A=path.get(a),B=path.get(b);let i=0;while(i<A.length&&i<B.length&&A[i]===B[i])i++;return[...Array(A.length-i).fill('..'),...B.slice(i)].join('/')};
 const out=['<?xml version="1.0" encoding="UTF-8"?>'],ser=(e,d)=>{const ind='  '.repeat(d),at=Object.entries(e.a).map(([k,v])=>` ${k}="${xe(v)}"`).join('');
  if(e.ref){out.push(`${ind}<${e.tag}${at} reference="${rel(e,e.ref)}"/>`);return}
  if(e.text!=null){out.push(`${ind}<${e.tag}${at}>${xe(e.text)}</${e.tag}>`);return}
  if(!e.kids.length){out.push(`${ind}<${e.tag}${at}/>`);return}out.push(`${ind}<${e.tag}${at}>`);e.kids.forEach(k=>ser(k,d+1));out.push(`${ind}</${e.tag}>`)};
 ser(doc,0);return{xml:out.join('\n')+'\n',notes:[...new Set(notes)]}}
function urscriptOf(nodes,m){return urscript(nodes,m)}
function urpTxt(){const L=['Program','  Robot Program'],w=(n,d)=>{if(n.off)return;L.push('  '.repeat(d)+label(n));(n.kids||[]).forEach(k=>w(k,d+1))};root.kids.forEach(k=>w(k,2));return L.join('\n')+'\n'}
async function gzipBytes(s){const cs=new CompressionStream('gzip'),b=new Blob([s]).stream().pipeThrough(cs);return new Uint8Array(await new Response(b).arrayBuffer())}
const CRCT=(()=>{const t=new Uint32Array(256);for(let n=0;n<256;n++){let c=n;for(let k=0;k<8;k++)c=c&1?0xEDB88320^(c>>>1):c>>>1;t[n]=c>>>0}return t})();
function crc32(b){let c=0xFFFFFFFF;for(let i=0;i<b.length;i++)c=CRCT[(c^b[i])&255]^(c>>>8);return(c^0xFFFFFFFF)>>>0}
function zipFiles(files){const enc=new TextEncoder(),parts=[],cen=[];let off=0;const d=new Date(),dt=((d.getHours()<<11)|(d.getMinutes()<<5)|(d.getSeconds()>>1)),dd=(((d.getFullYear()-1980)<<9)|((d.getMonth()+1)<<5)|d.getDate());
 for(const[name,data]of files){const nb=enc.encode(name),b=typeof data==='string'?enc.encode(data):data,c=crc32(b),h=new DataView(new ArrayBuffer(30));
  [[0,0x04034b50,4],[4,20,2],[6,0x0800,2],[8,0,2],[10,dt,2],[12,dd,2],[14,c,4],[18,b.length,4],[22,b.length,4],[26,nb.length,2],[28,0,2]].forEach(([o,v,n])=>n===4?h.setUint32(o,v,true):h.setUint16(o,v,true));
  const ce=new DataView(new ArrayBuffer(46));[[0,0x02014b50,4],[4,20,2],[6,20,2],[8,0x0800,2],[10,0,2],[12,dt,2],[14,dd,2],[16,c,4],[20,b.length,4],[24,b.length,4],[28,nb.length,2],[30,0,2],[32,0,2],[34,0,2],[36,0,2],[38,0,4],[42,off,4]].forEach(([o,v,n])=>n===4?ce.setUint32(o,v,true):ce.setUint16(o,v,true));
  parts.push(new Uint8Array(h.buffer),nb,b);cen.push(new Uint8Array(ce.buffer),nb);off+=30+nb.length+b.length}
 const cl=cen.reduce((s,x)=>s+x.length,0),e=new DataView(new ArrayBuffer(22));[[0,0x06054b50,4],[4,0,2],[6,0,2],[8,files.length,2],[10,files.length,2],[12,cl,4],[16,off,4],[20,0,2]].forEach(([o,v,n])=>n===4?e.setUint32(o,v,true):e.setUint16(o,v,true));
 return new Blob([...parts,...cen,new Uint8Array(e.buffer)],{type:'application/zip'})}
function dlBlob(name,blob){const a=document.createElement('a');a.href=URL.createObjectURL(blob);a.download=name;document.body.appendChild(a);a.click();a.remove();setTimeout(()=>URL.revokeObjectURL(a.href),4000)}
async function exportUR(){const me=UIR;if(validate()){activate(me);popup('Exportar para el robot','Hay puntos de paso sin definir: fíjalos antes de exportar.','err',true);return}
 const nm=ident0(root.name),{xml,notes}=urpXml(),scr=urscript(),txt=urpTxt();let gz;
 try{gz=await gzipBytes(xml)}catch{activate(me);popup('Exportar para el robot','Este navegador no puede comprimir el archivo .urp (falta CompressionStream).','err',true);return}
 activate(me);const files=[[nm+'.urp',gz],[nm+'.script',scr+'\n'],[nm+'.txt',txt]];
 $('#mT').textContent='Exportar para el robot UR';$('#mB').innerHTML=`<p>Se generan <b>${esc(nm)}.urp</b> (programa de PolyScope 5) y <b>${esc(nm)}.script</b> (URScript). Cópialos en una memoria USB y ábrelos en el robot con <i>Abrir… › Programa</i>.</p>${notes.length?`<p><b>Atención:</b></p><ul>${notes.map(x=>`<li>${esc(x)}</li>`).join('')}</ul>`:''}<p class="mut">Comprueba los puntos de paso en el robot real a velocidad reducida antes de ejecutar el programa. La instalación (TCP, carga, seguridad) no se exporta: el programa usa la instalación activa del robot.</p>`;
 $('#mA').innerHTML=(DL?'<button class="btn pri" data-x="zip">Descargar (.zip)</button>':'<button class="btn pri" data-x="urp">Descargar .urp</button><button class="btn" data-x="scr">Descargar .script</button><button class="btn" data-x="zip">Todo en .zip</button>')+'<button class="btn" data-m="0">Cerrar</button>';
 $('#modal').hidden=false;mOwn=CUR;
 $$('#mA [data-x]').forEach(b=>b.onclick=async()=>{const k=b.dataset.x;
  if(k==='zip'){const z=zipFiles(files);if(DL){try{await DL.save({filename:nm+'.zip',data:z});log(`Exportado ${nm}.zip para el robot`,'o')}catch(e){log('No se guardó el archivo: '+(e&&e.code||e),'w')}}else{dlBlob(nm+'.zip',z);log(`Exportado ${nm}.zip para el robot`,'o')}return}
  if(k==='urp'){dlBlob(nm+'.urp',new Blob([gz],{type:'application/octet-stream'}));log(`Exportado ${nm}.urp`,'o')}else{dlBlob(nm+'.script',new Blob([scr+'\n'],{type:'text/plain'}));log(`Exportado ${nm}.script`,'o')}});
 return new Promise(r=>{mRes=r})}
function ident0(s){let x=String(s||'programa').normalize('NFD').replace(/[̀-ͯ]/g,'').replace(/[^\w\-]/g,'_');return x||'programa'}
/* ================= importar .urp de PolyScope 5 ================= */
function urpImport(xmlText){
 const doc=new DOMParser().parseFromString(xmlText,'application/xml'),R=doc.documentElement;
 if(!R||R.nodeName!=='URProgram')throw new Error('El archivo no es un programa de PolyScope (.urp)');
 const kidsOf=e=>e?[...e.children]:[],ch=(e,t)=>kidsOf(e).find(c=>c.nodeName===t),chs=e=>kidsOf(ch(e,'children'));
 const deref=e=>{if(!e||!e.hasAttribute('reference'))return e;let x=e;for(const s of e.getAttribute('reference').split('/')){if(s==='..'){x=x.parentElement;continue}const m=/^(.+?)(?:\[(\d+)\])?$/.exec(s);x=kidsOf(x).filter(c=>c.nodeName===m[1])[(+m[2]||1)-1];if(!x)return null}return deref(x)};
 const expr=e=>{const x=ch(e,'expression');return x?exprLegacy(kidsOf(x).map(c=>{if(c.nodeName==='ExpressionChar')return c.getAttribute('character')||'';if(c.nodeName==='ExpressionToken')return c.getAttribute('token')||'';
   const y=deref(c.firstElementChild);return y?(y.getAttribute('referencedName')||y.getAttribute('name')||''):''}).join('').trim()):''};
 const pinOf=e=>{const p=deref(ch(e,'pin'));const r=p&&p.getAttribute('referencedName');return pinP(r)?pinP(r).id:''};
 const num=(v,d=0)=>{const x=parseFloat(v);return isFinite(x)?x:d};
 const skipped={},subs=new Map(),warn=n=>{skipped[n]=(skipped[n]||0)+1};
 const subOf=e=>{e=deref(e);if(!e)return null;let s=subs.get(e);if(!s){s=mk('sub',{name:e.getAttribute('name')||'SubProgram'});subs.set(e,s);s.kids=list(chs(e),null)}return s};
 const list=(L,m)=>{const o=[];for(const e of L){const n=node(e,m);if(n)o.push(...[].concat(n))}return o};

 const palIn=e=>{const dm=x=>ch(x,'dataModel'),dk=x=>kidsOf(dm(x)),dv=(x,k)=>{const d=dk(x).find(c=>c.nodeName==='data'&&c.getAttribute('key')===k);return d?d.getAttribute('value'):null};
  const vname=(x,k)=>{const v=dk(x).find(c=>c.nodeName==='Variable'&&c.getAttribute('key')===k);const w=v&&deref(ch(v,'variable'));return w&&w.getAttribute('name')};
  const jq=(x,k)=>{const J=dk(x).find(c=>c.nodeName==='JointPositions'&&c.getAttribute('key')===k);if(!J)return null;const q=kidsOf(J).map(j=>{const a=ch(j,'Angle');return num(a&&a.getAttribute('value'))});return q.length===6?q:null};
  const len=(x,k)=>{const L=dk(x).find(c=>c.nodeName==='Length'&&c.getAttribute('key')===k);return L?num(L.getAttribute('value'))*1000:0},sc=x=>x.getAttribute('strategyClass'),PTi={GRID:'grid',LINE:'line',IRREGULAR:'irreg'};
  const name=vname(e,'name')||'Pallet_1',n=mk('pal',{name,cnt:vname(e,'globalCountingVariable')||name+'_cnt',uid:uid(),depal:dv(e,'isPalletizing')==='false',bef:dv(e,'beforeSelected')==='true',aft:dv(e,'afterSelected')==='true',h:+len(e,'objectHeight').toFixed(2),kids:[]});
  for(const c of chs(e)){const s=sc(c);
   if(s==='ActionBeforeNode'||s==='ActionAfterNode'){const x=mk(s==='ActionBeforeNode'?'palbef':'palaft',{lk:1});x.kids=list(chs(c),null);n.kids.push(x)}
   else if(s==='PatternsNode'){const P=mk('palpats',{lk:1,sep:dv(c,'separator')==='true',sepH:+len(c,'separatorHeight').toFixed(2)||1,kids:[]});
    for(const p of chs(c)){if(sc(p)==='PatternNode'){const pp=mk('palpat',{lk:1,pt:PTi[dv(p,'patternType')]||'irreg',uid:dv(p,'UUID')||uid(),name:vname(p,'nameVariable')||'Pattern',rows:+dv(p,'rows')||4,cols:+dv(p,'columns')||3,n:+dv(p,'objects')||3,kids:[]});
      pp.kids=chs(p).filter(i=>sc(i)==='PositionNode').map(i=>mk('palitem',{lk:1,name:vname(i,'variable')||'Item',q:jq(i,'jointpositions')}));P.kids.push(pp)}
     else if(sc(p)==='PositionNode')P.kids.push(mk('palitem',{lk:1,role:'sep',name:vname(p,'variable')||'Separator',q:jq(p,'jointpositions')}))}
    n.kids.push(P)}
   else if(s==='LayersNode'){const a=(dv(c,'selectedPatterns')||'').replace(/[\[\]\s]/g,'').split(',').filter(Boolean),b=(dv(c,'separators')||'').replace(/[\[\]\s]/g,'').split(',');n.kids.push(mk('pallay',{lk:1,layers:a.length?a.map((u,i)=>({pat:u,sep:b[i]==='true'})):[{pat:'',sep:false}]}))}
   else if(s==='AtEachPositionNode'||s==='SeparatorActionNode'){const x=mk(s==='AtEachPositionNode'?'paleach':'palsep',{lk:1,kids:[]}),g=chs(c).find(k=>sc(k)==='GeneratedMovementNode');
    const sepI=s==='SeparatorActionNode'&&!g&&chs(c).some(k=>k.nodeName==='Move');
    if(g||sepI){const gen=mk('palgen',{lk:1,kids:[]});for(const k of chs(g||c)){if(k.nodeName==='dataModel')continue;if(k.nodeName==='Move'){const mv=node(k,null);if(mv){mv.feat=name;mv.lk=1;mv.kids.forEach(w=>{w.lk=1});gen.kids.push(mv)}}
      else if(k.nodeName==='Folder'){const fo=mk('folder',{name:k.getAttribute('name')==='Pick Up Separator'?'Coger separador':'Acción de herramienta',lk:1});fo.kids=list(chs(k),null);gen.kids.push(fo)}else{const o=node(k,null);if(o)gen.kids.push(...[].concat(o))}}
     const W=[];gen.kids.forEach(m=>{if(m.t==='move')m.kids.forEach(w=>{if(w.t==='wp')W.push(w)})});x.kids=sepI?gen.kids:[gen];x.done=true;x.ref=W[1]&&W[1].q?W[1].q.slice():null}
    n.kids.push(x)}
   else{warn('Palletizing: '+s)}}
  if(!kidOf(n,'palpats'))n.kids.push(mk('palpats',{lk:1,kids:[]}));if(!kidOf(n,'pallay'))n.kids.push(mk('pallay',{lk:1,layers:[{pat:'',sep:false}]}));if(!kidOf(n,'paleach'))n.kids.push(mk('paleach',{lk:1,kids:[]}));
  const ord=['palbef','palpats','pallay','paleach','palsep','palaft'];n.kids.sort((a,b)=>ord.indexOf(a.t)-ord.indexOf(b.t));return n};
 const node=(e,m)=>{const t=e.nodeName;switch(t){
  case'Placeholder':return null;
  case'Contributed':{const sc=e.getAttribute('strategyClass'),ty=e.getAttribute('strategyProgramNodeType')||sc;if(sc==='PalletNode')return palIn(e);warn('URCap: '+ty);return mk('comment',{text:'Nodo de URCap no importado: '+ty})}
  case'Move':{const mt=({MoveJ:'J',MoveL:'L',MoveP:'P'})[e.getAttribute('motionType')]||'J',v=num(e.getAttribute('speed'),mt==='J'?1.047:0.25),a=num(e.getAttribute('acceleration'),mt==='J'?1.396:1.2);
   const n=mk('move',mt==='J'?{mt,vj:+(v*r2d).toFixed(1),aj:+(a*r2d).toFixed(1)}:{mt,vl:+(v*1000).toFixed(0),al:+(a*1000).toFixed(0)});n.kids=list(chs(e),n);return n}
  case'Waypoint':{const nm=e.getAttribute('name')||'Waypoint',ty=e.getAttribute('type')||'Fixed',pos=ch(e,'position'),ja=pos&&ch(pos,'JointAngles');
   if(ty==='Fixed'&&!pos)return mk('wp',{name:nm,wt:'fixed',q:null,stop:true,r:10,par:'shared'});
   if(ty!=='Fixed'||!ja){warn('Waypoint '+ty);return mk('comment',{text:`Punto de paso ${nm} (${ty}): no importado`})}
   const q=ja.getAttribute('angles').split(',').map(x=>num(x));if(q.length!==6)return mk('comment',{text:`Punto de paso ${nm}: sin ángulos`});
   const mp=ch(e,'motionParameters'),o={name:nm,wt:'fixed',q,stop:true,r:10,par:'shared'};
   if(mp){if(mp.hasAttribute('blendRadius')){const r=num(mp.getAttribute('blendRadius'))*1000;if(r>0){o.stop=false;o.r=+r.toFixed(1)}}
    if(mp.hasAttribute('jointSpeed')&&m){o.par='own';if(m.mt==='J'){o.v=+(num(mp.getAttribute('jointSpeed'))*r2d).toFixed(1);o.a=+(num(mp.getAttribute('jointAcceleration'))*r2d).toFixed(1)}else{o.v=+(num(mp.getAttribute('cartesianSpeed'))*1000).toFixed(0);o.a=+(num(mp.getAttribute('cartesianAcceleration'))*1000).toFixed(0)}}}
   const n=mk('wp',o);if(!m)return Object.assign(mk('move',{mt:'J'}),{kids:[n]});return n}
  case'Wait':{const ty=e.getAttribute('type'),pn=pinOf(e),dv=ch(e,'digitalValue'),av=ch(e,'analogValue'),ac=ch(e,'analogComparison');
   if(ty==='Sleep'){const w=ch(e,'waitTime');return mk('wait',{wt:'time',sec:num(w&&w.textContent,1)})}if(ty==='NoWait')return mk('wait',{wt:'none'});
   if(ty==='Condition')return mk('wait',{wt:'expr',expr:expr(e)||'True'});
   if(ty==='DigitalInput'&&pn)return mk('wait',{wt:'di',pin:pn,on:!(dv&&dv.textContent.trim()==='0')});
   if(ty==='AnalogInput'&&pn)return mk('wait',{wt:'ai',pin:pn,cmp:ac&&ac.textContent.trim()==='1'?'<':'>',val:num(av&&av.textContent,4)});
   warn('Wait '+ty);return mk('comment',{text:'Esperar ('+ty+'): no importado'})}
  case'Set':{const ty=e.getAttribute('type'),pn=pinOf(e),dv=ch(e,'digitalValue'),av=ch(e,'analogValue');
   if(ty==='NoAction')return mk('set',{sk:'none',pin:''});if(ty==='DigitalOutput'&&pn)return mk('set',{sk:'do',pin:pn,on:!(dv&&dv.textContent.trim()==='0')});
   if(ty==='AnalogOutput'&&pn)return mk('set',{sk:'ao',pin:pn,val:num(av&&av.textContent,4)});if(ty==='ExpressionOutput'&&pn)return mk('set',{sk:'expr',pin:pn,expr:expr(e)||'True'});
   if(ty==='SingleDigitalPulseActionState'){const x=ch(e,'SingleDigitalPulseActionState'),pp=x&&pinOf(x);if(pp)return mk('set',{sk:'pulse',pin:pp,pw:num(x.getAttribute('hiPulseInSeconds'),0.5)})}
   warn('Set '+ty);return mk('comment',{text:'Ajustar ('+ty+'): no importado'})}
  case'Popup':{const ty=e.getAttribute('type');return mk('popup',{text:e.getAttribute('message')||'',kind:ty==='Error'?'err':ty==='Warning'?'warn':'msg'})}
  case'Halt':return mk('halt');
  case'Comment':return mk('comment',{text:e.getAttribute('comment')||''});
  case'Folder':{const n=mk('folder',{name:e.getAttribute('name')||'Carpeta'});n.kids=list(chs(e),m);return n}
  case'Loop':{const ty=e.getAttribute('type'),n=ty==='Counting'?mk('loop',{mode:'n',n:Math.max(1,num(e.getAttribute('count'),1))}):ty==='While'?mk('loop',{mode:'expr',expr:expr(e)||'True'}):mk('loop',{mode:'always'});n.kids=list(chs(e),m);return n}
  case'Assignment':{const v=deref(ch(e,'variable'));const nm=v&&v.getAttribute('name');if(!nm){warn('Assignment');return mk('comment',{text:'Asignación: no importada'})}return mk('assign',{var:nm,expr:expr(e)||'0'})}
  case'If':{const ty=e.getAttribute('type'),n=mk(ty==='ElseIf'?'elif':ty==='Else'?'else':'if',ty==='Else'?{}:{expr:expr(e)||'True',cc:e.getAttribute('checkContinuously')==='true'});n.kids=list(chs(e),m);return n}
  case'Script':{if(e.getAttribute('type')==='Line')return mk('script',{code:expr(e)});const c=ch(e,'cachedContents');return mk('script',{code:(c?c.textContent:'').replace(/\n$/,'')||'# script vacío'})}
  case'CallSubProgram':{const s=subOf(ch(e,'subprogram'));return s?mk('call',{sub:s.name}):null}
  case'Thread':{const n=mk('thread',{name:e.getAttribute('name')||'Hilo'});n.kids=list(chs(e),null);return n}
  default:warn(t);return mk('comment',{text:'Nodo de PolyScope no importado: '+t})}};
 const top=chs(R),nr=fill({id:0,t:'root',name:(R.getAttribute('name')||'importado'),loop:false,preOn:false,pre:null,vars:[],kids:[]});
 for(const e of top){const t=e.nodeName;
  if(t==='SpecialSequence'&&e.getAttribute('type')==='BeforeStart'){nr.preOn=true;nr.pre=mk('pre');nr.pre.kids=list(chs(e),null)}
  else if(t==='MainProgram'){nr.loop=e.getAttribute('runOnlyOnce')==='false';nr.kids.push(...list(chs(e),null))}
  else if(t==='SubProgram')subOf(e);
  else if(t==='Thread')nr.kids.push(node(e,null))}
 subs.forEach(s=>nr.kids.push(s));
 return{root:nr,skipped}}
async function inflateZipUrp(buf){const u=new Uint8Array(buf),dv=new DataView(buf);let i=0;
 while(i+30<=u.length&&dv.getUint32(i,true)===0x04034b50){const meth=dv.getUint16(i+8,true),cs=dv.getUint32(i+18,true),nl=dv.getUint16(i+26,true),xl=dv.getUint16(i+28,true),name=new TextDecoder().decode(u.subarray(i+30,i+30+nl)),st=i+30+nl+xl,data=u.subarray(st,st+cs);
  if(/\.urp$/i.test(name)){if(meth===0)return data.slice().buffer;if(meth===8)return await new Response(new Blob([data]).stream().pipeThrough(new DecompressionStream('deflate-raw'))).arrayBuffer();throw new Error('Compresión ZIP no soportada')}i=st+cs}
 throw new Error('El .zip no contiene ningún .urp')}
async function urpFromFile(f){let buf=await f.arrayBuffer();const b=new Uint8Array(buf);if(b[0]===0x50&&b[1]===0x4b)buf=await inflateZipUrp(buf);const g=new Uint8Array(buf);
 if(g[0]===0x1f&&g[1]===0x8b)return await new Response(new Blob([buf]).stream().pipeThrough(new DecompressionStream('gzip'))).text();return new TextDecoder().decode(buf)}
function importURP(){if(S.running)return;const me=UIR,i=document.createElement('input');i.type='file';i.accept='.urp,.zip';i.style.display='none';document.body.appendChild(i);
 i.onchange=async()=>{const f=i.files&&i.files[0];i.remove();if(!f)return;activate(me);
  try{const txt=await urpFromFile(f),{root:nr,skipped}=urpImport(txt);activate(me);undoS.push(snapshot());adopt(nr);sel='n0';save();renderTree();renderCmd();goPage('program');
   const sk=Object.entries(skipped);log(`Programa importado: ${f.name}`,'o');
   popup('Importar programa de UR',sk.length?`Programa «${nr.name}» importado. Algunos nodos no existen en el simulador y se han cambiado por comentarios: ${sk.map(([k,v])=>v>1?k+' ×'+v:k).join(', ')}.`:`Programa «${nr.name}» importado. Comprueba los puntos de paso antes de ejecutarlo.`,'msg',true)}
  catch(err){activate(me);popup('Importar programa de UR','No se pudo importar: '+(err&&err.message||err),'err',true)}};
 i.click()}
/* ================= ventanas ================= */
let mRes=null,mOwn=null;
function popup(title,text,kind,info){$('#mT').textContent=title;$('#mB').innerHTML=`<p>${esc(text)}</p>`;$('#mA').innerHTML=info?'<button class="btn pri" data-m="1">Aceptar</button>':(kind==='err'?'':'<button class="btn pri" data-m="1">Continuar</button>')+(info?'':'<button class="btn dan" data-m="0">Detener programa</button>');
 $('#modal').hidden=false;$('#mA button').focus();mOwn=CUR;if(ROBOTS.length>1)$('#mT').textContent=CUR.name+' · '+title;return new Promise(r=>{mRes=r})}
function closePopup(v){if(!$('#modal').hidden){$('#modal').hidden=true;$('#modal').classList.remove('wide','init');W=null;if(CW){CW.stop=true;CW=null;placeBoard(false)}const r=mRes;mRes=null;if(mOwn)activate(mOwn);mOwn=null;r&&r(v)}}
$('#mA').addEventListener('click',e=>{const b=e.target.closest('[data-m]');if(b)closePopup(b.dataset.m==='1')});
function confirmBox(title,text,yes){$('#mT').textContent=title;$('#mB').innerHTML=`<p>${esc(text)}</p>`;$('#mA').innerHTML=`<button class="btn pri" data-m="1">${yes}</button><button class="btn" data-m="0">Cancelar</button>`;$('#modal').hidden=false;mOwn=CUR;return new Promise(r=>{mRes=r})}
$('#fNew').onclick=async()=>{if(S.running)return;if(await confirmBox('Nuevo programa','Se vaciará el programa actual. Puedes deshacerlo con la flecha de deshacer.','Crear nuevo'))mutate(()=>{root=fill({id:0,t:'root',name:'sin_nombre'});sel='n0'})};
$('#fOpen').onclick=async()=>{if(S.running)return;$('#mT').textContent='Abrir programa';let saved=null;try{saved=JSON.parse(localStorage.getItem('ur3sim.saved'))}catch{}
 $('#mB').innerHTML='<p>Elige qué abrir. El ejemplo también vuelve a colocar las tres piezas.</p>';$('#mA').innerHTML=`<button class="btn pri" data-m="ex">Ejemplo: Cam Locate + paletizado</button>${saved?`<button class="btn" data-m="sv">Guardado: ${esc(saved.root.name)}</button>`:''}<button class="btn" data-m="0">Cancelar</button>`;$('#modal').hidden=false;
 const v=await new Promise(r=>{mRes=r});};
$('#mA').addEventListener('click',e=>{const b=e.target.closest('[data-m]');if(!b)return;const m=b.dataset.m;
 if(m==='ep'&&editing){const v=[0,1,2,3,4,5].map(i=>+$('#ep'+i).value);const T=K.q2m(K.rv2q(v.slice(3)),v.slice(0,3).map(x=>x/1000));const q=ikAny(T,[editing.q,S.q,READY]);$('#modal').hidden=true;mRes=null;const n=editing;editing=null;if(q)mutate(()=>{n.q=q;syncLink(n)});else popup('Editar pose','Esa pose no es alcanzable o choca con la mesa.','err',true);return}
 if(m==='0'&&editing){editing=null}
 if(m==='ex'){$('#modal').hidden=true;mRes=null;undoS.push(snapshot());const u=undoS;demo();undoS=u;setQ(READY,false);save();renderTree();renderInst();log('Abierto el programa de ejemplo')}
 if(m==='sv'){$('#modal').hidden=true;mRes=null;try{const o=JSON.parse(localStorage.getItem('ur3sim.saved'));undoS.push(snapshot());adopt(o.root);save();renderTree();log('Programa guardado abierto')}catch{}}},true);
$('#fSave').onclick=()=>{try{localStorage.setItem('ur3sim.saved',JSON.stringify({root}));log(`Programa «${root.name}» guardado en este navegador`,'o');popup('Guardar',`Programa «${root.name}» guardado en este navegador.`,'msg',true)}catch{popup('Guardar','Este navegador no permite guardar.','err',true)}};
document.addEventListener('keydown',e=>{if(e.key==='Escape'&&!$('#modal').hidden)closePopup(false)});

/* ================= registro y guardado ================= */
const LOG=[];let logN=0;const hms=t=>[t.getHours(),t.getMinutes(),t.getSeconds()].map(x=>String(x).padStart(2,'0')).join(':');
function log(m,c=''){if(ROBOTS.length>1&&CUR)m=CUR.name+': '+m;const t=new Date(),k=c==='e'?'e':c==='w'?'w':c==='v'?'v':'i',e={id:++logN,t,m,k,ok:c==='o'};LOG.push(e);if(LOG.length>300)LOG.shift();const d=document.createElement('div');d.className=(k==='i'?'ii':k)+(c==='o'?' o':'');d.dataset.li=e.id;d.textContent=`${hms(t)}  ${k==='v'?'Seguridad':'PolyScope'} · ${m}`;const L=$('#log');L.prepend(d);while(L.children.length>300)L.lastChild.remove()}
$('#log').addEventListener('click',e=>{const d=e.target.closest('[data-li]');if(!d)return;const x=LOG.find(l=>l.id===+d.dataset.li);if(!x)return;$$('#log .sel').forEach(z=>z.classList.remove('sel'));d.classList.add('sel');
 $('#lgDet').innerHTML=`<p><b>${{i:'Información',w:'Aviso',v:'Infracción',e:'Fallo'}[x.k]}</b></p><p>${esc(x.m)}</p><p class="mut">${x.t.toLocaleDateString('es-ES')} ${hms(x.t)} · Programa: ${esc(root.name)}</p>`});
$$('.lf').forEach(b=>b.onclick=()=>{const on=b.getAttribute('aria-pressed')!=='true';b.setAttribute('aria-pressed',on);$('#log').classList.toggle('h'+b.dataset.lf,!on)});
$('#lgClr').onclick=()=>{LOG.length=0;$('#log').innerHTML='';$('#lgDet').innerHTML='<p class="mut">Selecciona un evento del registro para ver más información.</p>'};
$('#lgSup').onclick=()=>{const txt=['Simulador UR3 + Wrist Camera: archivo de soporte',new Date().toLocaleString('es-ES'),'Programa: '+root.name,'Articulaciones (°): '+S.q.map(q=>(q*r2d).toFixed(2)).join(', '),'',...LOG.map(l=>`${l.t.toLocaleDateString('es-ES')} ${hms(l.t)} [${l.k.toUpperCase()}] ${l.m}`)].join('\n');
 const fn='soporte_simulador.txt',plain=()=>{const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([txt],{type:'text/plain'}));a.download=fn;a.click();setTimeout(()=>URL.revokeObjectURL(a.href),2000)};
 if(DL)DL.save({filename:fn,data:txt}).then(()=>log('Archivo de soporte guardado','o'),()=>log('No se guardó el archivo de soporte','w'));else plain()};
let DL=null;if(window.claude&&window.claude.use)window.claude.use('downloads').then(d=>{DL=d},()=>{});
function rData(r){return withRobot(r,()=>({root,tcpZ:S.tcpZ,grip:S.grip,tilt:S.tilt,payload:S.payload,home:S.home,ivars:S.ivars,inst:S.inst,base:r.base,q:S.q}))}
function save(){if(!ROBOTS.length)return;try{localStorage.setItem('ur3sim.v2',JSON.stringify({v:3,k17:1,robots:ROBOTS.map(rData),parts:SH.parts,pid:SH.pid,wires:WIRE,scan:SCAN}))}catch{}}
function fixIds(){let mx=0;const w=n=>{mx=Math.max(mx,n.id);(n.kids||[]).forEach(w)};w(root);if(root.pre)w(root.pre);nid=mx+1}
let MIGK=false;/* datos de antes de v17: la Base del simulador estaba girada 180° respecto a la de PolyScope */
function migK(n){if(n.t==='cam'&&n.ref&&n.ref.x!=null){n.ref={...n.ref,x:-n.ref.x,y:-n.ref.y,a:(n.ref.a||0)+PI}}if(n.t==='pallet'){for(const k of['ox','oy','dx','dy'])if(typeof n[k]==='number')n[k]=-n[k]}}
function migrate(n){migIO(n);if(MIGK)migK(n);if(n.t==='cam'&&!n.fv){n.fv=uniqueFv();setFeat(n,'base',n.fv)}if(n.t==='cam'&&n.thr==null)n.thr=75;if(n.t==='if'&&n.cond){n.expr={held:'pieza_en_pinza',free:'not pieza_en_pinza',don:`get_standard_digital_out(${n.ch})`,doff:`not get_standard_digital_out(${n.ch})`}[n.cond]||'True';delete n.cond}
 if(n.t==='move'&&n.v!==undefined&&n.vj===undefined)n.vj=n.v;if(n.t==='dir'&&n.dist!==undefined&&!(n.kids&&n.kids.length))n.kids=[{id:nid++,t:'until',ut:'dist',dist:n.dist}];(n.kids||[]).forEach(migrate)}
function adopt(r){root=r;fixIds();migrate(root);fill(root)}
function applyR(d){adopt(d.root);if(MIGK&&d.inst&&d.inst.saf&&d.inst.saf.tdir)d.inst.saf.tdir.pan=((+d.inst.saf.tdir.pan||0)+180)%360;S.tcpZ=+d.tcpZ||0.15;S.grip=d.grip!==false;setTilt(+d.tilt||0);S.payload=+d.payload||0.3;S.home=Array.isArray(d.home)?d.home:null;S.ivars=Array.isArray(d.ivars)?d.ivars:[];S.inst=d.inst||{}}
function load(){const r=load0();MIGK=false;return r}
function load0(){try{const o=JSON.parse(localStorage.getItem('ur3sim.v2'));if(!o)return false;MIGK=!o.k17;
 if(o.v===3&&Array.isArray(o.robots)&&o.robots.length){SH.parts=Array.isArray(o.parts)?o.parts:[];SH.pid=o.pid||SH.parts.reduce((m,p)=>Math.max(m,p.id),0)+1;if(o.wires)Object.assign(WIRE,o.wires);if(o.scan&&typeof o.scan==='object'){const sc=o.scan;Object.assign(SCAN,sc,{man:{...SCAN.man,...sc.man},A:{...SCAN.A,...sc.A},B:{...SCAN.B,...sc.B}})}
  o.robots.forEach((d,k)=>{const r=ROBOTS[k]||createRobot(d.base||R2BASE);if(k>0&&d.base)r.base={...d.base},placeBase(r);activate(r);applyR(d);setQ(Array.isArray(d.q)&&d.q.length===6?d.q:READY,false);drawPallets()});activate(ROBOTS[0]);return true}
 if(!o.root||o.root.t!=='root')return false;applyR(o);SH.parts=Array.isArray(o.parts)?o.parts:[];SH.pid=o.pid||SH.parts.reduce((m,p)=>Math.max(m,p.id),0)+1;return true}catch(e){console.error(e);return false}}

/* ================= páginas ================= */
const SLOT={run:'#slot-run',move:'#slot-move',install:'#slot-inst'};
function placeStage(){const pg=$$('.tt button').find(b=>b.getAttribute('aria-selected')==='true').dataset.page;let s=SLOT[pg];if(pg==='program')s=$('#slot-prog').hidden?null:'#slot-prog';
 if(s){$(s).appendChild(stage);stage.hidden=false}else{document.body.appendChild(stage);stage.hidden=true}}
$$('.tt button').forEach(b=>b.onclick=()=>{if(b.dataset.page!=='move'&&PEND&&!b.dataset.back)endTeach(false);delete b.dataset.back;$$('.tt button').forEach(x=>x.setAttribute('aria-selected',x===b));$$('.page').forEach(p=>p.hidden=p.id!=='pg-'+b.dataset.page);document.body.classList.toggle('pg-run',b.dataset.page==='run');placeStage();if(b.dataset.page==='install')renderInst()});
function setRT(k){$$('.rt button').forEach(x=>x.setAttribute('aria-selected',x.dataset.rt===k));$('#cmd').hidden=k!=='cmd';$('#slot-prog').hidden=k!=='gfx';$('#varP').hidden=k!=='var';placeStage()}
$$('.rt button').forEach(b=>b.onclick=()=>setRT(b.dataset.rt));
/* instalación */
let im='tcp';
$$('.acm').forEach(m=>m.addEventListener('click',e=>{const h=e.target.closest('.ah');if(!h)return;const op=h.getAttribute('aria-expanded')!=='true';if(op&&m.id==='imenu')m.querySelectorAll('.ah').forEach(o=>{if(o!==h){o.setAttribute('aria-expanded','false');const gg=m.querySelector(`[data-gg="${o.dataset.g}"]`);if(gg)gg.hidden=true}});h.setAttribute('aria-expanded',op);const g=m.querySelector(`[data-gg="${h.dataset.g}"]`);if(g)g.hidden=!op}));
$('#imenu').addEventListener('click',e=>{const b=e.target.closest('[data-im]');if(!b)return;im=b.dataset.im;$$('#imenu [data-im]').forEach(x=>x.setAttribute('aria-selected',x===b));renderInst()});
function renderInst(){if(CUR!==UIR)return withRobot(UIR,renderInst);const C=$('#icont');let h='';
 const dis=(l,v,u)=>`<span>${l}</span><input type="number" value="${v}" disabled><span>${u}</span>`;
 const H=t=>`<h2>${t}</h2>`;
 if(im==='tcp')h=H('Punto central de la herramienta')+`<div class="row"><button class="btn ib" disabled title="Renombrar" aria-label="Renombrar"><svg viewBox="0 0 24 24"><path d="M4 20l4-1L19 8l-3-3L5 16zM14 7l3 3"/></svg></button><select aria-label="TCP activo" style="width:auto;flex:1;min-width:140px"><option>✓ TCP</option></select><button class="btn ib" disabled title="Fijar como predeterminado" aria-label="Fijar como predeterminado"><svg viewBox="0 0 24 24"><path d="M6 3h12v18l-6-5-6 5z"/></svg></button><button class="btn ib" disabled title="Añadir TCP" aria-label="Añadir TCP"><svg viewBox="0 0 24 24"><path d="M12 4v16M4 12h16"/></svg></button><button class="btn ib" disabled title="Borrar TCP" aria-label="Borrar TCP"><svg viewBox="0 0 24 24"><path d="M4 7h16M9 7V4h6v3M6 7l1 13h10l1-13"/></svg></button></div>
  <div class="tcpw"><div><h3>Posición</h3><div class="tg">${dis('X','0.0','mm')}${dis('Y','0.0','mm')}<span>Z</span><input type="number" data-k="tcpZ" step="0.5" value="${(S.tcpZ*1000).toFixed(1)}" aria-label="Z del TCP en mm"><span>mm</span></div></div><button class="btn meas" data-ia="measure">Medir</button></div>
  <h3>Orientación</h3><label class="f"><span>Unidades</span><select data-k="in_rotU">${[['rv','Vector de rotación [rad]'],['rv_d','Vector de rotación [°]'],['rpy','RPY [rad]'],['rpy_d','RPY [°]']].map(([a,b])=>`<option value="${a}"${(S.inst.rotU||'rv')===a?' selected':''}>${b}</option>`).join('')}</select></label>
  <div class="tcpw"><div class="tg">${['RX','RY','RZ'].map(l=>dis(l,(S.inst.rotU||'rv').endsWith('_d')?'0.00':'0.0000','')).join('')}</div><button class="btn meas" data-ia="measure">Medir</button></div>
  <p class="mut">La cámara añade 13,5 mm a la brida; con la pinza simplificada el TCP queda entre los dedos (150 mm). En el simulador solo se cambia Z: X, Y y los giros son 0.</p>`;
 if(im==='payload')h=H('Carga útil')+`${fld('Masa','payload',S.payload,'number','step="0.05" min="0" max="3"','kg')}<h3>Centro de gravedad</h3><div class="tg">${['CX','CY','CZ'].map((l,i)=>`<span>${l}</span><input type="number" data-k="in_cog${i}" value="${S.inst['cog'+i]??(i===2?60:0)}"><span>mm</span>`).join('')}</div><p class="mut">Cámara 160 g + pinza. El simulador no calcula dinámica: la carga solo cambia las corrientes que se ven en Registro.</p>`;
 if(im==='mount')h=H('Montaje')+'<p>Robot sobre mesa, base horizontal. Sistema Base como en la consola: coincide con el marco DH del UR3e (el mismo que get_forward_kin de URSim).</p><label class="f"><span>Inclinación</span><input type="range" min="0" max="180" value="0" disabled></label><label class="f"><span>Giro de la base</span><input type="range" min="0" max="360" value="0" disabled></label><table><thead><tr><th>Art.</th><th>d (m)</th><th>a (m)</th><th>α</th></tr></thead><tbody>'+[0,1,2,3,4,5].map(i=>`<tr><td>${i+1}</td><td class="n">${K.D[i]}</td><td class="n">${K.A[i]}</td><td class="n">${['π/2','0','0','π/2','−π/2','0'][i]}</td></tr>`).join('')+'</tbody></table>';
 if(im==='iosetup')h=iosPanel();
 if(im==='toolio')h=H('E/S de herramienta')+`${sl('Controlada por','in_tioCtl',S.inst.tioCtl||'urcap',[['user','Usuario'],['urcap','Pinza (URCap)']])}${sl('Tensión de salida','in_tioV',S.inst.tioV||'24',[['0','0 V'],['12','12 V'],['24','24 V']])}${sl('Entradas analógicas','in_tioA',S.inst.tioA||'V',[['V','Tensión'],['I','Corriente']])}<p class="mut">Simulación: la entrada digital de herramienta 0 indica pinza cerrada y la 1, pieza en la pinza.</p>`;
 if(im==='ivars')h=H('Variables de instalación')+`<p>Se guardan con la instalación y están disponibles en todos los programas. Se cargan al pulsar ▶.</p><div class="vlist">${S.ivars.map((v,i)=>`<div class="vi"><input data-iv="${i}" data-ivk="name" value="${esc(v.name)}" aria-label="Nombre"><input data-iv="${i}" data-ivk="expr" value="${esc(v.expr)}" aria-label="Valor"><input data-iv="${i}" data-ivk="desc" value="${esc(v.desc||'')}" maxlength="120" placeholder="Descripción" aria-label="Descripción"><label class="chk"><input type="checkbox" data-iv="${i}" data-ivk="fav"${v.fav?' checked':''}> Variable favorita</label><button class="btn" data-ia="ivdel" data-i="${i}" aria-label="Borrar variable">✕</button></div>`).join('')||'<p class="mut">No hay variables de instalación.</p>'}</div><div class="row"><button class="btn pri" data-ia="ivadd">Añadir variable</button></div>`;
 if(im==='startup')h=H('Inicio')+`<label class="chk"><input type="checkbox" data-k="in_suLoad"${S.inst.suLoad?' checked':''}> Cargar el programa por defecto al arrancar</label><label class="chk"><input type="checkbox" data-k="in_suRun"${S.inst.suRun?' checked':''}> Arrancar el programa automáticamente</label><label class="chk"><input type="checkbox" data-k="in_suInit"${S.inst.suInit?' checked':''}> Inicializar el robot automáticamente</label><p class="mut">Ajustes informativos: en el simulador el programa siempre se arranca con ▶.</p>`;
 if(im==='smooth')h=H('Transición suave')+`<div class="seg"><label><input type="radio" name="smt" data-k="in_smooth" value="0"${S.inst.smooth===false?' checked':''}> Dura</label><label><input type="radio" name="smt" data-k="in_smooth" value="1"${S.inst.smooth!==false?' checked':''}> Suave</label></div><p>Define cómo cambia la velocidad al pasar entre modo Normal y Reducido, al cambiar el control deslizante de velocidad o al parar. <b>Dura</b>: el cambio es rápido. <b>Suave</b>: el cambio es progresivo y el robot sufre menos.</p><p class="mut">En el simulador el robot siempre frena con la aceleración de cada movimiento.</p>`;
 if(im==='mver')h=H('Versión de movimiento')+`<div class="seg"><label><input type="radio" name="mv" data-k="in_mver" value="5.10"${S.inst.mver!=='5.0'?' checked':''}> 5.10 y posteriores</label><label><input type="radio" name="mv" data-k="in_mver" value="5.0"${S.inst.mver==='5.0'?' checked':''}> Anterior a 5.10</label></div><p>Elige el planificador de trayectorias. Las versiones nuevas cambian un poco las trayectorias con radio de transición; la opción antigua sirve para programas hechos con versiones anteriores.</p><p class="mut">El simulador usa siempre el mismo planificador: la opción solo se guarda con la instalación.</p>`;
 if(im==='mlim'){const ml=S.inst.mlim||{};h=H('Límites de movimiento')+`<label class="chk"><input type="checkbox" data-k="in_mlimOn"${S.inst.mlimOn?' checked':''}> Limitar la aceleración de la herramienta</label><p>Limita la aceleración y la deceleración del TCP en los movimientos del programa, por debajo de los límites de seguridad. Útil para piezas sueltas o líquidos.</p><div class="tg"><span>Aceleración máx. de la herramienta</span><input type="number" data-k="in_mlimA" value="${S.inst.mlimA??5000}" min="100" max="15000"${S.inst.mlimOn?'':' disabled'}><span>mm/s²</span></div><p class="mut">El simulador aplica la aceleración de cada movimiento, sin este tope.</p>`}
 if(im==='home'){const q=S.home||HOME;h=H('Home')+`<p>Posición Home del robot. La usan el nodo Home y el botón Home de la pestaña Mover.</p><table><tbody>${JN.map((n,i)=>`<tr><td>${n}</td><td class="n">${(q[i]*r2d).toFixed(1)}°</td></tr>`).join('')}</tbody></table><div class="row"><button class="btn pri" data-ia="homeSet">Fijar posición</button><button class="btn" data-ia="homeGo">Mover el robot a Home</button><button class="btn" data-ia="homeRst">Restablecer (brazo vertical)</button></div>`}
 if(im==='conveyor')h=H('Seguimiento de cinta')+`${sl('Cinta','in_cv',S.inst.cv||'0',[['0','Sin configurar'],['1','Cinta 1 (encoder)']])}<p class="mut">No hay cinta en la célula simulada: el nodo Seguimiento de cinta ejecuta su contenido sin seguir nada.</p>`;
 if(im==='screw')h=H('Atornillado')+`${sl('Atornillador','in_sw',S.inst.sw||'0',[['0','Sin configurar'],['1','Atornillador genérico']])}<p class="mut">No hay atornillador simulado: el nodo Atornillado solo espera el tiempo indicado.</p>`;
 if(SAF_IM.includes(im))h=safPanel(im);
 if(im==='features')h=H('Características')+`<table><thead><tr><th>Nombre</th><th>Tipo</th><th>Pose</th></tr></thead><tbody><tr><td>Base</td><td>Fija</td><td class="mut">origen del robot</td></tr><tr><td>Herramienta</td><td>Variable</td><td class="mut">TCP actual</td></tr>${(()=>{const a=[];const w=n=>{if(n.t==='cam')a.push(n);(n.kids||[]).forEach(w)};w(root);return a.map(c=>`<tr><td>${esc(c.fv)}</td><td>Cam Locate</td><td class="mut">${CAMX[c.fv]?'actualizada en la última ejecución':c.ref?`referencia X ${mm(c.ref.x)}, Y ${mm(c.ref.y)} mm`:'sin enseñar'}</td></tr>`).join('')})()}</tbody></table><p class="mut">Cada Cam Locate del programa crea una característica. Úsala en «Característica» de un Move para que sus puntos sigan a la pieza.</p>`;
 if(im==='fieldbus')h=H('PROFINET')+pnPanel();
 if(im==='camera'){const L=cams(),tb=(t,l)=>`<button class="ctab" data-ia="ctab" data-t="${t}" aria-selected="${CAMTAB===t}">${l}</button>`;h=`<h2>Wrist Camera</h2><div class="ctabs">${tb('snap','Posiciones de foto')}${tb('cam','Cámara')}</div>`;
  if(CAMTAB==='snap')h+=`<p>Cada posición de foto es una característica (variable) con la calibración de su plano de trabajo. Cam Locate solo puede usar posiciones calibradas.</p>
  ${L.length?`<table class="calt"><thead><tr><th>Característica</th><th>Distancia</th><th>Precisión</th><th>Estado</th><th></th></tr></thead><tbody>${L.map((c,i)=>`<tr><td class="notr"><b>${esc(c.fv)}</b></td><td>${Math.round(c.dist*1000)} mm</td><td>±${(+c.acc).toFixed(1)} mm</td><td>${calBad(c)?'<span class="noc">⚠ recalibrar</span>':c.auto?'aproximada':'<span class="okc">calibrada</span>'}</td><td class="calb"><button class="btn" data-ia="calGo" data-i="${i}">Ir</button><button class="btn" data-ia="calRe" data-i="${i}">Definir de nuevo</button><button class="btn" data-ia="calCp" data-i="${i}">Copiar</button><button class="btn" data-ia="calDel" data-i="${i}" aria-label="Borrar ${esc(c.fv)}">✕</button></td></tr>`).join('')}</tbody></table>`:'<p class="mut">Todavía no hay posiciones de foto.</p>'}
  <div class="row"><label class="f sm"><span>Nueva característica</span><input id="calNew" class="notr" value="${newCalName()}"></label><button class="btn pri" data-ia="calDef">Definir</button></div>
  <p class="mut">Definir: colocas la cámara (paso 1) y calibras con la placa (paso 2): el robot toma 27 imágenes y valida en 9 poses. Precisión esperada con UR3: ±2 mm; si es peor que ±4 mm hay que volver a calibrar. «Copiar» reutiliza la calibración para otra característica del mismo plano. Si cambias la inclinación de la cámara, hay que calibrar de nuevo.</p>`;
  else h+=`<div class="stats"><div class="st"><small>Distancia a la mesa</small><b id="cDist">—</b></div><div class="st"><small>Campo sobre la mesa</small><b id="cFov">—</b></div><div class="st"><small>Ángulo con la vertical</small><b id="cAng">—</b></div><div class="st"><small>Cam Locate</small><b id="cOk">—</b></div></div>
  <h3>Vista de la cámara</h3><canvas id="ivC" class="ivc" width="480" height="360" aria-label="Vista en directo de la Wrist Camera con la puntuación de cada pieza"></canvas><p class="mut">Verde: la pieza que elegiría Cam Locate con umbral 75 %. Blanco: supera el umbral. Rojo discontinuo: no llega. La puntuación baja cerca del borde, con la cámara inclinada, si la pinza tapa parte de la pieza o si hay otra pieza pegada.</p><div class="row"><button class="btn pri" data-ia="snap">Tomar foto y localizar</button></div><p class="mut" id="snapRes"></p>
  <h3>Montaje del sensor</h3><label class="f"><span>Inclinación del eje óptico: <output id="tiltO">${Math.round(S.tilt*r2d)}°</output></span><input type="range" id="tilt" min="0" max="30" value="${Math.round(S.tilt*r2d)}"></label>
  <p class="mut">Sensor a 35,7 mm del centro de la brida. Campo con UR3 según el manual: 100 × 75 mm (a 70 mm) a 360 × 270 mm (a 347 mm), ±2 mm.</p>`}
 if(im==='gripper')h=`<h2>Pinza</h2><label class="chk"><input type="checkbox" id="gripC"${S.grip?' checked':''}> Pinza de 2 dedos montada (simplificada, apertura 85 mm)</label><div class="row"><button class="btn" data-ia="open">Abrir</button><button class="btn" data-ia="close">Cerrar</button></div><p class="mut">Al cerrar, agarra la pieza si el TCP está centrado en ella (±12 mm), a su altura y con los dedos a lo ancho (30 mm).</p>`;
 if(im==='parts')h=`<h2>Piezas</h2><p>Piezas de 25 mm de alto sobre la mesa: rectángulo 50 × 30, cuadrado 40 × 40, cilindro Ø40 o anillo Ø40/Ø20, en varios colores. Sirven para probar los métodos automático y paramétrico de Cam Locate y la validación de color.</p><div class="row"><select id="pNewSh" aria-label="Forma de la nueva pieza">${Object.keys(PSH).map(k=>`<option value="${k}"${PNEW.sh===k?' selected':''}>${PSHN[k]}</option>`).join('')}</select><select id="pNewCol" aria-label="Color de la nueva pieza">${Object.keys(PCOL).map(k=>`<option value="${k}"${PNEW.col===k?' selected':''}>${PCOLN[k]}</option>`).join('')}</select><button class="btn pri" data-ia="add">Añadir pieza</button><button class="btn" data-ia="shuffle">Repartir al azar</button><button class="btn" data-ia="reset">Restablecer 3 piezas</button></div>
  <div class="plist pl2"><div class="pi mut"><span>Pieza</span><span>Forma</span><span>Color</span><span>X (mm)</span><span>Y (mm)</span><span>Giro (°)</span><span></span></div>${S.parts.map(p=>`<div class="pi" data-p="${p.id}"><b>${p.id}${S.held&&S.held.id===p.id?' ✋':''}</b><select data-pk="sh" aria-label="Forma">${Object.keys(PSH).map(k=>`<option value="${k}"${(p.sh||'rect')===k?' selected':''}>${PSHN[k]}</option>`).join('')}</select><select data-pk="col" aria-label="Color">${Object.keys(PCOL).map(k=>`<option value="${k}"${(p.col||'nar')===k?' selected':''}>${PCOLN[k]}</option>`).join('')}</select><input type="number" data-pk="x" value="${Math.round(p.x*1000)}"><input type="number" data-pk="y" value="${Math.round(p.y*1000)}"><input type="number" data-pk="a" value="${Math.round(p.a*r2d)}"><button data-ia="del" aria-label="Quitar pieza ${p.id}">✕</button></div>`).join('')||'<p class="mut">No hay piezas.</p>'}</div><p class="mut">Máximo 10 piezas. Las nuevas se colocan dentro del campo de la cámara en la posición de foto, sin solaparse.</p>`;
 if(im==='robots')h=robotsPanel();if(im==='wires')h=wiresPanel();if(im==='scan')h=scanPanel();
 C.innerHTML=h;$('#pg-install').classList.toggle('iowide',im==='iosetup');$('#flange').hidden=im!=='tcp';$('#ivT').textContent=im==='tcp'?'Visualización del TCP':'Vista del robot';const t=$('#tilt');if(t)t.oninput=()=>{setTilt(t.value*d2r);$('#tiltO').textContent=t.value+'°';save()};const gc=$('#gripC');if(gc)gc.onchange=()=>{if(S.held){gc.checked=true;return}S.grip=gc.checked;S.tcpZ=S.grip?0.15:CAM_Z;setQ(S.q,false);save();renderTree()}}
$('#icont').addEventListener('change',e=>{const k=e.target.dataset.k,pk=e.target.dataset.pk,t=e.target;
 if(k&&k.startsWith('in_')){S.inst[k.slice(3)]=t.type==='checkbox'?t.checked:t.type==='range'?+t.value:t.value;if(k==='in_smooth')S.inst.smooth=t.value==='1';if(k==='in_mlimA')S.inst.mlimA=+t.value;save();if(['rotU','lim','mlimOn'].includes(k.slice(3)))renderInst();return}
 if(k&&k.startsWith('ion_')){(S.inst.ioN=S.inst.ioN||{})[k.slice(4)]=t.value.trim();save();lastIO='';return}
 if(t.dataset.iv){const i=+t.dataset.iv,f=t.dataset.ivk,v=t.type==='checkbox'?t.checked:t.value.trim();if(f==='name'&&!okName(v)){log('Nombre de variable no válido','e');renderInst();return}S.ivars[i][f]=v;save();return}
 if(k==='tcpZ'){S.tcpZ=Math.max(0,Math.min(400,+e.target.value||0))/1000;setQ(S.q,false);save();renderTree()}
 if(k==='payload'){S.payload=Math.max(0,+e.target.value||0);save()}
 if(e.target.id==='pNewSh'){PNEW.sh=e.target.value;return}if(e.target.id==='pNewCol'){PNEW.col=e.target.value;return}
 if(pk){if(S.running)return;const p=S.parts.find(x=>x.id===+e.target.closest('[data-p]').dataset.p);if(!p||(S.held&&S.held.id===p.id))return;if(pk==='sh'||pk==='col'){unpx(p)[pk]=e.target.value;S.det=null;featAx.visible=false;save();return}p[pk]=pk==='a'?(+e.target.value||0)*d2r:(+e.target.value||0)/1000;S.det=null;featAx.visible=false;save()}});
let PNEW={sh:'rect',col:'nar'};
function freeSpot(){const c=[SNAP_C[0],SNAP_C[1]];for(let t=0;t<400;t++){const x=c[0]+(Math.random()*2-1)*0.09,y=c[1]+(Math.random()*2-1)*0.055;if(S.parts.every(p=>Math.hypot(p.x-x,p.y-y)>0.062))return{x,y,a:(Math.random()*2-1)*70*d2r}}return null}
$('#icont').addEventListener('click',e=>{const b=e.target.closest('[data-ia]');if(!b)return;const a=b.dataset.ia;
 if(a==='measure'){popup('Medir TCP','La medición del TCP con 4 puntos no está simulada. Escribe Z directamente.','msg',true);return}
 if(a==='ivadd'){let i=1;while(S.ivars.some(v=>v.name==='inst_'+i))i++;S.ivars.push({name:'inst_'+i,expr:'0'});save();renderInst();return}
 if(a==='ivdel'){S.ivars.splice(+b.dataset.i,1);save();renderInst();return}
 if(a==='homeSet'){teach('home',null);return}if(a==='homeGo'){manual(()=>moveJ(S.home||HOME,60,80));return}if(a==='homeRst'){S.home=null;syncHome();save();renderInst();return}
 if(a==='ctab'){CAMTAB=b.dataset.t;renderInst();return}
 if(a==='calDef'||a==='calRe'){if(S.running)return;let fv;if(a==='calDef'){fv=($('#calNew').value||'').trim();if(!okName(fv)){log('Nombre de característica no válido','e');return}if(camCal(fv)){log(`Ya existe la posición de foto ${fv}: usa «Definir de nuevo»`,'e');return}}else fv=cams()[+b.dataset.i].fv;openCal(fv,null);if(a==='calDef')CW.fv=fv;drawCal();return}
 if(a==='calGo'){const c=cams()[+b.dataset.i];if(c)manual(()=>moveJ(c.q,60,80));return}
 if(a==='calCp'){const c=cams()[+b.dataset.i];if(c){const fv=newCalName();cams().push({...JSON.parse(JSON.stringify(c)),fv,t:Date.now()});log(`Calibración de ${c.fv} copiada en ${fv}`);save();renderInst()}return}
 if(a==='calDel'){const c=cams()[+b.dataset.i];if(c){S.inst.cams=cams().filter(x=>x!==c);log(`Posición de foto ${c.fv} borrada`);save();renderInst()}return}
 if(a==='snap'){const r=detect();$('#snapRes').textContent=r.ok?`Pieza ${r.id} localizada con ${Math.round(r.score*100)} %: X ${mm(r.pose.x)} mm, Y ${mm(r.pose.y)} mm, ${(r.pose.a*r2d).toFixed(1)}° (${r.count} a la vista, error simulado ±2 mm).`:'No se localiza ninguna pieza: '+r.msg+'.';return}
 if(a==='open')manual(()=>gripper(false));if(a==='close')manual(()=>gripper(true));
 if(S.running)return;
 if(a==='add'){if(S.parts.length>=10){log('Máximo 10 piezas','e');return}const s=freeSpot();if(!s){popup('Piezas','No cabe otra pieza en el campo de la cámara. Muévelas o quita alguna.','msg',true);return}SH.parts.push({id:S.pid++,...l2w(CUR,s),sh:PNEW.sh,col:PNEW.col});log('Pieza añadida')}
 if(a==='shuffle'){const keep=S.parts.filter(p=>S.held&&S.held.id===p.id),list=S.parts.filter(p=>!(S.held&&S.held.id===p.id));S.parts=keep;for(const p of list){const s=freeSpot();if(s){const w={...unpx(p),...l2w(CUR,s)};SH.parts.push(w)}}log('Piezas repartidas al azar')}
 if(a==='reset'){if(S.held)return;SH.parts=DEF_PARTS.map((p,i)=>({id:i+1,...p}));S.pid=4;log('Tres piezas en su posición inicial')}
 if(a==='del'){const id=+b.closest('[data-p]').dataset.p;if(S.held&&S.held.id===id)return;S.parts=S.parts.filter(p=>p.id!==id)}
 S.det=null;featAx.visible=false;syncMeshes();save();renderInst()});
/* ================= asistente Cam Locate (como el URCap de Robotiq: seleccionar calibración → método automático o paramétrico → configurar modelo → probar y guardar) ================= */
let W=null;const wb=(a,t,c='',x='')=>`<button class="btn ${c}" data-w="${a}"${x}>${t}</button>`;
const snapDefault=()=>ikAny(down(SNAP_C[0],SNAP_C[1]+SENS[1],SNAP_C[2]-(S.tcpZ-CAM_Z),0),[S.q,READY]);
const cams=()=>S.inst.cams||(S.inst.cams=[]),camCal=fv=>(S.inst.cams||[]).find(c=>c.fv===fv);
const calBad=c=>c&&Math.abs((c.tilt||0)-S.tilt)>1e-3?'la cámara se ha inclinado desde la calibración':'';
const atQc=q=>!!q&&S.q.every((x,i)=>Math.abs(x-q[i])<2e-3);
const PARDEF={sh:'cyl',D:40,d:20,l:50,w:30,h:25},SHN={cyl:'Círculo',ring:'Anillo',rect:'Rectángulo',sq:'Cuadrado'};
const parModel=()=>W&&W.par?{meth:'par',...W.par,cv:false}:null;
const colHex=c=>'#'+(PCOL[c]||PCOL.nar).toString(16).padStart(6,'0');
function modelTxt(m){if(!m)return'—';const cv=m.cv&&m.col?` · validación de color: ${PCOLN[m.col]}`:'';if(m.meth!=='par')return`Automático · ${PSHN[m.sh]||PSHN.rect} (${(PCOLN[m.col]||'').toLowerCase()})`+cv;
 const d=m.sh==='cyl'?`D ${m.D} mm`:m.sh==='ring'?`D ${m.D} mm, d ${m.d} mm`:m.sh==='sq'?`l ${m.l} mm`:`l ${m.l} mm, w ${m.w} mm`;return`Paramétrico · ${SHN[m.sh]} ${d}, h ${m.h} mm`+cv}
function shSvg(k){const st='fill="none" stroke="currentColor" stroke-width="3"';return`<svg viewBox="0 0 60 44" class="shs" aria-hidden="true">${k==='cyl'?`<circle cx="30" cy="22" r="17" ${st}/>`:k==='ring'?`<circle cx="30" cy="22" r="17" ${st}/><circle cx="30" cy="22" r="8" ${st}/>`:k==='sq'?`<rect x="13" y="5" width="34" height="34" ${st}/>`:`<rect x="5" y="10" width="50" height="26" ${st}/>`}</svg>`}
function openWizard(n){const m=n.model||(n.ref?{meth:'auto',sh:'rect',col:'nar',cv:false}:null);
 W={id:n.id,thr:n.thr||75,ref:n.ref?{...n.ref}:null,fv:n.fv,snap:(n.snap||S.q).slice(),model:m?{...m}:null,par:{...PARDEF,...(m&&m.meth==='par'?{sh:m.sh,D:m.D,d:m.d,l:m.l,w:m.w,h:m.h}:{})},step:n.ref&&m?'test':'cal',res:null,pick:null,confirm:false,busy:false};
 if(!camCal(W.fv)&&cams().length){W.fv=cams()[0].fv;W.snap=cams()[0].q.slice()}else if(camCal(W.fv))W.snap=camCal(W.fv).q.slice();
 S.det=null;$('#modal').classList.add('wide');$('#modal').hidden=false;mRes=null;drawWizard()}
function drawWizard(){if(!W)return;const f=find(W.id);if(!f){closePopup(false);return}const n=f.n,R=W.res,cal=camCal(W.fv);let side='',foot='';
 if(W.step==='cal'){const L=cams();
  side=`<p class="wst">1 · Seleccionar calibración</p><p>Elige la posición de foto desde la que la cámara buscará el objeto. Cada posición de foto tiene su calibración del plano de trabajo (Instalación > Cámara > Posiciones de foto).</p>
  ${L.length?`<div class="calsel">${L.map(c=>`<button class="calc${c.fv===W.fv?' on':''}" data-w="wCal" data-fv="${esc(c.fv)}"><b class="notr">${esc(c.fv)}</b><small>${Math.round(c.dist*1000)} mm · ±${(+c.acc).toFixed(1)} mm${calBad(c)?' · ⚠ recalibrar':''}</small></button>`).join('')}</div>`:'<div class="warnb"><p>No hay ninguna posición de foto calibrada. Defínela y calíbrala primero.</p></div>'}
  <div class="col">${wb('wNewCal','Definir y calibrar una posición de foto nueva',L.length?'':'pri')}</div>
  ${cal?(calBad(cal)?`<p class="noc">⚠ ${esc(calBad(cal))}: vuelve a calibrar esta posición.</p>`:atQc(cal.q)?'<p class="okc">✓ El robot está en la posición de foto.</p>':`<p>El robot no está en la posición de foto.</p><div class="col">${wb('wGoCal','Mover el robot a la posición de foto','pri')}</div>`):''}`;
  foot=wb('wNext','Siguiente',cal&&atQc(cal.q)&&!calBad(cal)?'pri':'',cal&&atQc(cal.q)&&!calBad(cal)?'':' disabled')}
 if(W.step==='meth'){side=`<p class="wst">2 · Método de enseñanza</p><div class="meth"><button class="methb" data-w="wAuto"><b>Automático</b><small>La cámara aprende la pieza tal como la ve: contorno, aspecto y color. Para piezas de forma compleja.</small></button><button class="methb" data-w="wPar"><b>Paramétrico</b><small>Describes la pieza con una forma 2D sencilla (círculo, anillo, rectángulo o cuadrado) y sus medidas. Rápido y robusto con piezas simples.</small></button></div><p class="mut">Posición de foto: <b class="notr">${esc(W.fv)}</b></p>`;foot=wb('wBack','Atrás')}
 if(W.step==='pick'){side=`<p class="wst">3 · Automático · Seleccionar objeto</p><p>Haz clic en la imagen sobre la pieza que quieres enseñar. Tiene que verse entera.</p><p id="wzPick">${W.pick?`<b>Pieza ${W.pick}</b> seleccionada.`:'<b>Ninguna pieza seleccionada.</b>'}</p><p class="mut">Mejor una pieza aislada, con buen contraste y lejos del borde de la imagen. Al enseñarla se guarda su posición: será la referencia de los movimientos relativos.</p>`;foot=wb('wTeach','Enseñar objeto','pri')+wb('wBack','Atrás')}
 if(W.step==='par'){const p=W.par,F=(k,t)=>`<label class="f sm"><span>${t}</span><input type="number" data-wp="${k}" value="${p[k]}" min="1" max="${k==='h'?200:300}" step="0.5"></label>`;
  side=`<p class="wst">3 · Paramétrico · Forma y medidas</p><div class="shp">${['cyl','ring','rect','sq'].map(k=>`<button class="shb${p.sh===k?' on':''}" data-w="wSh" data-sh="${k}">${shSvg(k)}<span>${SHN[k]}</span></button>`).join('')}</div>
  <div class="pdims">${p.sh==='cyl'?F('D','Diámetro D (mm)'):p.sh==='ring'?F('D','Diámetro exterior D (mm)')+F('d','Diámetro interior d (mm)'):p.sh==='sq'?F('l','Lado l (mm)'):F('l','Largo l (mm)')+F('w','Ancho w (mm)')}${F('h','Altura h (mm)')}</div>
  <p class="mut">h es la distancia del plano de trabajo (donde se calibró) a la cara de la pieza que ve la cámara. Si no es correcta, la pieza parece más grande o más pequeña y la puntuación baja. En la imagen ves la puntuación de cada pieza con este modelo.</p>`;foot=wb('wDef','Definir','pri')+wb('wBack','Atrás')}
 if(W.step==='test'){const m=W.model||{};
  side=`<p class="wst">${W.ref&&!W.fresh?'Probar / Modificar':'4 · Configurar modelo'}</p><p class="mut">Modelo: <span>${esc(modelTxt(m))}</span></p>
  <h3>Validación de color</h3><div class="thr">${wb('wCv',m.cv?'ON':'OFF',m.cv?'pri':'')}${m.cv?`<span class="swc" style="background:${colHex(m.col)}"></span><span>${m.col?PCOLN[m.col]:'—'}</span>`:''}</div><p class="mut">${m.cv?'Haz clic en una pieza de la imagen para tomar su color. Solo se aceptan piezas de ese color.':'Desactivada: la pieza se reconoce solo por su contorno.'}</p>
  <div class="col">${wb('wTest','Probar localización del objeto','pri')}</div>
  <h3>Umbral de detección</h3><div class="thr">${wb('wM','−')}<b>${W.thr} %</b>${wb('wP','+')}</div>
  <h3>Puntuación de detección</h3><div class="thr"><b>${R&&(R.score||R.best)!=null?Math.round((R.score||R.best)*100)+' %':'—'}</b>${R?`<span class="${R.ok?'okc':'noc'}">${R.ok?'✓ Objeto localizado':'✗ Objeto no localizado'}</span>`:''}</div>${R&&!R.ok?`<p class="mut">${esc(R.msg)}.</p>`:''}
  ${!W.ref?`<div class="col">${wb('wRef','Fijar posición de referencia',R&&R.ok?'pri':'')}</div><p class="mut">Deja la pieza quieta, pruébala y fija aquí su posición: es la referencia de los movimientos relativos que enseñarás dentro del Cam Locate.</p>`
   :`<div class="col">${wb('wNew','Definir nueva posición')}</div>${W.confirm?`<div class="warnb"><p>Si defines una nueva posición del objeto, habrá que volver a enseñar los movimientos relativos.</p><div class="row">${wb('wNewOk','Definir','pri')}${wb('wNewNo','Cancelar')}</div></div>`:''}`}
  <p class="mut">Pon el umbral lo más alto posible dejando algo de margen: así no confunde la pieza con otros objetos. Prueba con la pieza en varias posiciones y giros por todo el campo.</p>`;
  foot=wb('wSave','Guardar y terminar',W.ref?'pri':'',W.ref?'':' disabled')+wb('wRe','Volver a enseñar el objeto')}
 $('#mT').textContent='Cam Locate · '+(W.step==='test'&&W.ref&&!W.fresh?'Probar / Modificar':'Enseñar objeto');
 $('#mB').innerHTML=`<div class="wz"><div><canvas id="wzC" width="480" height="360" aria-label="Imagen de la Wrist Camera"${W.step==='pick'||W.step==='test'&&W.model&&W.model.cv?' class="pick"':''}></canvas><p class="mut">Posición de foto: <span class="notr">${esc(W.fv)}</span>${cal?` · ±${(+cal.acc).toFixed(1)} mm`:''}${W.busy?' · moviendo…':''}</p><p class="mut" id="wzSt">—</p></div><div class="wzs">${side}</div></div>`;
 $('#mA').innerHTML=foot+wb('wCancel','Cancelar')}
async function wzMove(q){if(!q){log('No se alcanza esa posición','e');return}W.busy=true;drawWizard();await manual(()=>moveJ(q,60,80));if(W){W.busy=false;drawWizard()}}
function wzTest(){const c=camCal(W.fv),r=detect(W.thr,W.ref&&W.ref.d,W.model,c&&c.acc);W.res=r;W.confirm=false;log(r.ok?`Prueba Cam Locate: pieza ${r.id}, puntuación ${Math.round(r.score*100)} %`:'Prueba Cam Locate: '+r.msg,r.ok?'o':'e');drawWizard()}
function wzHit(e,cv){const b=cv.getBoundingClientRect(),x=(e.clientX-b.left)/b.width*2-1,y=1-(e.clientY-b.top)/b.height*2,g=camGeom();
 const hit=scoreParts(g,null,false).find(o=>{let ins=false;const n=o.n;for(let i=0,j=3;i<4;j=i++)if((n[i].y>y)!==(n[j].y>y)&&x<(n[j].x-n[i].x)*(y-n[i].y)/(n[j].y-n[i].y)+n[i].x)ins=!ins;return ins});return hit&&hit.p}
$('#modal').addEventListener('input',e=>{if(!W)return;const t=e.target;if(t.dataset.wp){const v=+t.value;if(v>0)W.par[t.dataset.wp]=v}});
$('#modal').addEventListener('click',async e=>{if(!W)return;const cv=e.target.closest('#wzC');
 if(cv&&W.step==='pick'){const p=wzHit(e,cv);W.pick=p?p.id:null;drawWizard();return}
 if(cv&&W.step==='test'&&W.model&&W.model.cv){const p=wzHit(e,cv);if(p){W.model.col=p.col||'nar';W.res=null;log(`Color tomado de la pieza ${p.id}: ${PCOLN[W.model.col]}`);drawWizard()}return}
 const b=e.target.closest('[data-w]');if(!b||b.disabled)return;const a=b.dataset.w;if(W.busy&&a!=='wCancel')return;
 if(a==='wCancel'){closePopup(false);return}
 if(a==='wCal'){const c=camCal(b.dataset.fv);if(c){W.fv=c.fv;W.snap=c.q.slice()}drawWizard();return}
 if(a==='wGoCal'){const c=camCal(W.fv);if(c)return wzMove(c.q);return}
 if(a==='wNewCal'){const id=W.id;closePopup(false);openCal(null,id);return}
 if(a==='wNext'){W.step='meth';drawWizard();return}
 if(a==='wAuto'){const g=camGeom(),c=scoreParts(g,null,false).sort((p,q)=>p.c-q.c);W.pick=c.length?c[0].p.id:null;W.step='pick';drawWizard();return}
 if(a==='wPar'){W.step='par';drawWizard();return}
 if(a==='wSh'){W.par.sh=b.dataset.sh;drawWizard();return}
 if(a==='wBack'){W.step=W.step==='meth'?'cal':'meth';drawWizard();return}
 if(a==='wTeach'){const p=S.parts.find(x=>x.id===W.pick),g=camGeom();if(!p){popupInline('Selecciona una pieza en la imagen.');return}const n=()=>Math.random()*2-1,c=camCal(W.fv),e=((c&&c.acc)||2)/1000;
  W.model={meth:'auto',sh:p.sh||'rect',col:p.col||'nar',cv:false};W.ref={x:p.x+n()*e,y:p.y+n()*e,a:p.a+n()*0.5*d2r,d:g.dist};W.fresh=true;
  const sc=scoreParts(g,g.dist,false,W.model).find(o=>o.p.id===p.id);if(sc&&sc.s*100<W.thr+5)W.thr=Math.max(40,Math.floor(sc.s*100/5)*5-10);
  W.step='test';log(`Objeto enseñado: pieza ${p.id}`,'o');wzTest();return}
 if(a==='wDef'){const p=W.par,need=p.sh==='cyl'?['D','h']:p.sh==='ring'?['D','d','h']:p.sh==='sq'?['l','h']:['l','w','h'];if(need.some(k=>!(+p[k]>0))){popupInline('Escribe todas las medidas.');return}if(p.sh==='ring'&&+p.d>=+p.D){popupInline('El diámetro interior tiene que ser menor que el exterior.');return}
  W.model={meth:'par',sh:p.sh,D:+p.D,d:+p.d,l:+p.l,w:+p.w,h:+p.h,cv:false,col:null};W.ref=null;W.fresh=true;W.step='test';log('Modelo paramétrico definido: '+modelTxt(W.model),'o');wzTest();return}
 if(a==='wCv'){W.model.cv=!W.model.cv;if(W.model.cv&&!W.model.col){const r=W.res&&W.res.ok?S.parts.find(x=>x.id===W.res.id):null;W.model.col=r?r.col||'nar':(W.model.meth!=='par'&&W.model.col)||'nar'}W.res=null;drawWizard();return}
 if(a==='wRe'){W.step='meth';W.res=null;W.confirm=false;drawWizard();return}
 if(a==='wTest'){if(!atQc(W.snap)){await wzMove(W.snap);if(!W)return}wzTest();return}
 if(a==='wM'||a==='wP'){W.thr=Math.max(10,Math.min(99,W.thr+(a==='wP'?1:-1)));drawWizard();return}
 if(a==='wRef'){if(!(W.res&&W.res.ok)){popupInline('Primero prueba la localización: tiene que encontrar la pieza.');return}W.ref={...W.res.pose,d:W.res.dist};log('Posición de referencia del objeto fijada','o');drawWizard();return}
 if(a==='wNew'){if(!(W.res&&W.res.ok)){popupInline('Primero prueba la localización: tiene que encontrar la pieza en la nueva posición.');return}W.confirm=true;drawWizard();return}
 if(a==='wNewNo'){W.confirm=false;drawWizard();return}
 if(a==='wNewOk'){W.ref={...W.res.pose,d:W.res.dist};W.confirm=false;log('Nueva posición del objeto definida: revisa los movimientos relativos','o');drawWizard();return}
 if(a==='wSave'){if(!W.ref)return;const f=find(W.id),c=camCal(W.fv),v={snap:c?c.q.slice():W.snap,ref:W.ref,thr:W.thr,model:W.model,fv:W.fv};closePopup(false);
  if(f)mutate(()=>{const o=f.n.fv;Object.assign(f.n,v);if(o!==v.fv)setFeat(f.n,o,v.fv)});log(`Cam Locate guardado (umbral ${v.thr} %)`,'o')}});
/* ================= posiciones de foto y calibración con placa (Instalación > Cámara) ================= */
let CW=null,CAMTAB='snap';
function boardMesh(){if(CALB.mesh)return CALB.mesh;const c=document.createElement('canvas');c.width=560;c.height=420;const X=c.getContext('2d');X.fillStyle='#fff';X.fillRect(0,0,560,420);X.fillStyle='#111';
 for(let i=0;i<11;i++)for(let j=0;j<8;j++){const big=(i===2&&j===2)||(i===8&&j===2)||(i===2&&j===5);X.beginPath();X.arc(40+i*48,42+j*48,big?13:8,0,2*PI);X.fill()}X.strokeStyle='#111';X.lineWidth=6;X.strokeRect(3,3,554,414);
 const t=new THREE.CanvasTexture(c);const m=new THREE.Mesh(new THREE.PlaneGeometry(0.14,0.105),new THREE.MeshStandardMaterial({map:t,roughness:0.8}));m.receiveShadow=true;CALB.mesh=m;return m}
const boardT=()=>K.mul(K.tr(CALB.x,CALB.y,0.0015),K.rz(CALB.a));
function boardCorners(){const T=boardT();return[[1,1],[1,-1],[-1,-1],[-1,1]].map(([a,b])=>RG.localToWorld(new THREE.Vector3(...apply(T,[a*0.07,b*0.0525,0]))))}
function boardSeen(){if(!CALB.on||CALB.rob!==CUR)return false;return boardCorners().every(v=>{const p=v.project(wc);return Math.abs(p.x)<0.96&&Math.abs(p.y)<0.96&&p.z<1})}
function placeBoard(on){const m=boardMesh();if(m.parent)m.parent.remove(m);CALB.on=on;CALB.rob=on?CUR:null;if(!on){S.det=null;return}
 const g=camGeom();if(!g.ok){CALB.on=false;return false}const vo2=new THREE.Vector3().setFromMatrixPosition(wc.matrixWorld),dir=new THREE.Vector3(0,0,-1).transformDirection(wc.matrixWorld),hit=vo2.addScaledVector(dir,g.dist);
 const L=RG.worldToLocal(hit.clone()),ax=new THREE.Vector3(1,0,0).transformDirection(wc.matrixWorld),o=RG.worldToLocal(new THREE.Vector3().setFromMatrixPosition(wc.matrixWorld)),ax2=RG.worldToLocal(new THREE.Vector3().setFromMatrixPosition(wc.matrixWorld).add(ax)).sub(o);
 CALB.x=L.x;CALB.y=L.y;CALB.a=Math.atan2(ax2.y,ax2.x);{const pr=(dx,dy)=>RG.localToWorld(new THREE.Vector3(CALB.x+dx,CALB.y+dy,0)).project(wc),p0=pr(0,0),p1=pr(0.05*Math.cos(CALB.a),0.05*Math.sin(CALB.a));if(Math.abs(p1.y-p0.y)*120>Math.abs(p1.x-p0.x)*160)CALB.a+=PI/2}/* lado largo de la placa a lo ancho de la imagen (apaisada) */m.position.set(CALB.x,CALB.y,0.0015);m.rotation.set(0,0,CALB.a);RG.add(m);S.det=null;return true}
function newCalName(){const h=[...cams().map(c=>c.fv),...camFvs()];let i=1;while(h.includes('snapshot_'+i))i++;return'snapshot_'+i}
function openCal(fv,ret){if(S.running){log('Detén el programa antes de calibrar la cámara','e');return}const old=fv&&camCal(fv);CW={fv:fv||newCalName(),q:old?old.q.slice():null,step:'pos',grid:true,busy:false,i:0,n:0,phase:'',res:null,ret:ret||null,stop:false};
 $('#modal').classList.add('wide');$('#modal').hidden=false;mRes=null;drawCal()}
function closeCal(){placeBoard(false);CW=null;closePopup(false)}
function drawCal(){if(!CW)return;let side='',foot='';const cb=(a,t,c='',x='')=>`<button class="btn ${c}" data-c="${a}"${x}>${t}</button>`;
 if(CW.step==='pos'){side=`<p class="wst">Paso 1 de 2 · Definir posición de foto</p><p>Coloca la cámara sobre el plano de trabajo, a la altura a la que buscará las piezas y casi perpendicular a la mesa (menos de 20°). La pieza tiene que ocupar más que una celda de la cuadrícula.</p>
  <label class="chk"><input type="checkbox" data-cg="1"${CW.grid?' checked':''}> Mostrar cuadrícula</label>
  <div class="jogc"><span>Mover (Freedrive)</span><div class="jg">${cb('jx-','X−')}${cb('jx+','X+')}${cb('jy-','Y−')}${cb('jy+','Y+')}${cb('jz+','Subir')}${cb('jz-','Bajar')}${cb('jr-','Girar −')}${cb('jr+','Girar +')}</div><small class="mut">Pasos de 10 mm o 5°, en la base del robot.</small></div>
  <div class="col">${cb('cAlign','Poner la cámara perpendicular a la mesa')}${cb('cSug','Ir a una posición de foto sugerida')}</div>`;
  foot=cb('cSave','Guardar posición','pri')}
 if(CW.step==='cal'){const seen=boardSeen();side=`<p class="wst">Paso 2 de 2 · Calibrar</p><p>Pon la placa de calibración del UR3 sobre el plano de trabajo, en horizontal (apaisada) y entera en la imagen. El robot se moverá solo: deja libre la zona y ten a mano la parada de emergencia.</p>
  <div class="col">${CALB.on?cb('cBoardOff','Quitar la placa'):cb('cBoardOn','Colocar la placa de calibración','pri')}</div><p id="cbSt" class="${seen?'okc':'noc'}">${CALB.on?(seen?'✓ Placa entera en la imagen':'✗ La placa no se ve entera'):'Placa no colocada'}</p>
  <p class="mut">Las piezas se ocultan mientras la placa está en la mesa. La calibración toma 27 imágenes desde poses distintas y luego comprueba la precisión en 9 poses de validación.</p>`;
  foot=cb('cCal','Calibrar',seen?'pri':'',seen?'':' disabled')+cb('cBack','Atrás')}
 if(CW.step==='run'){side=`<p class="wst">Calibrando…</p><p id="cwProg">${CW.phase} ${CW.i} de ${CW.n}</p><div class="pbar"><i style="width:${CW.n?Math.round(CW.i/CW.n*100):0}%"></i></div><p class="mut">El robot se mueve alrededor de la placa. Pulsa Cancelar para detenerlo.</p>`;foot=''}
 if(CW.step==='res'){const r=CW.res,col=e=>e<1?'#1d3f9e':e<2?'#2f86c8':e<3?'#e0a020':e<4?'#e06a20':'#a31515',bad=r.acc>4;
  side=`<p class="wst">Resultado de la calibración</p><p>${r.ok} de 27 poses de calibración correctas${r.fail?` (${r.fail} no alcanzables)`:''}. Precisión en las 9 poses de validación:</p>
  <div class="accg">${r.err.map(e=>`<span style="background:${col(e)}">±${e.toFixed(1)}</span>`).join('')}</div><div class="accl"><span style="background:#1d3f9e"></span>±0 mm<span style="background:#a31515"></span>±4 mm o más</div>
  <p class="${bad?'noc':'okc'}">${bad?`Precisión ±${r.acc.toFixed(1)} mm: peor que ±4 mm. Vuelve a calibrar (acerca la cámara o ponla más perpendicular).`:`Precisión ±${r.acc.toFixed(1)} mm (UR3: ±2 mm típico).`}</p>`;
  foot=cb('cAcc','Aceptar',bad?'':'pri',bad?' disabled':'')+cb('cRe','Volver a calibrar')}
 $('#mT').textContent='Posición de foto · '+CW.fv;
 $('#mB').innerHTML=`<div class="wz"><div><canvas id="wzC" width="480" height="360" aria-label="Imagen de la Wrist Camera"></canvas><p class="mut" id="wzSt">—</p></div><div class="wzs">${side}</div></div>`;
 $('#mA').innerHTML=foot+cb('cCancel','Cancelar')}
async function cwMove(q,v=60,a=80){if(!q){log('No se alcanza esa posición','e');return false}await manual(()=>moveJ(q,v,a));return true}
function jogQ(k){const T=FK.tool,st=k[1]==='r'?5*d2r:0.01,sg=k[2]==='+'?1:-1;let Tn;
 if(k[1]==='r')Tn=K.mul(T,K.rz(sg*st));else{const d=[0,0,0];d['xyz'.indexOf(k[1])]=sg*st;Tn=K.mul(K.tr(...d),T)}return ikAny(Tn,[S.q])}
async function calRun(){const q0=CW.q,T0=K.fk(q0,tcpM()).tool,C=[CALB.x,CALB.y],ry=t=>K.mul(K.rz(PI/2),K.mul(K.rx(t),K.rz(-PI/2))),about=(R,dz)=>K.mul(K.tr(C[0],C[1],dz),K.mul(R,K.mul(K.tr(-C[0],-C[1],0),T0)));
 const P=[];for(const dz of[0,-0.03,0.03])for(const ax of[-1,0,1])for(const ay of[-1,0,1])P.push(about(K.mul(K.rx(ax*8*d2r),ry(ay*8*d2r)),dz));
 const Vp=[];for(const dy of[0.02,0,-0.02])for(const dx of[-0.02,0,0.02])Vp.push(K.mul(K.tr(dx,dy,0),T0));
 let ok=0,fail=0,seen=0;CW.step='run';CW.stop=false;
 await manual(async()=>{CW.phase='Pose de calibración';CW.n=27;for(let i=0;i<27;i++){if(!CW||CW.stop)throw new Error(STOP);CW.i=i+1;cwProg();const q=ikAny(P[i],[S.q,q0]);if(!q){fail++;continue}await moveJ(q,120,300);if(boardSeen())ok++;else fail++}
  CW.phase='Pose de validación';CW.n=9;for(let i=0;i<9;i++){if(!CW||CW.stop)throw new Error(STOP);CW.i=i+1;cwProg();const q=ikAny(Vp[i],[S.q,q0]);if(!q)continue;await moveJ(q,120,300);if(boardSeen())seen++}
  await moveJ(q0,120,300)});
 if(!CW)return;if(CW.stop||ok+fail<27){CW.step='cal';drawCal();return}
 const g=camGeom(),base=0.45+Math.max(0,g.dist-0.07)*2.6+g.ang*r2d*0.06+fail*0.12+(9-seen)*0.2;
 const err=[...Array(9).keys()].map(i=>{const edge=i===4?0.75:[0,2,6,8].includes(i)?1.15:1;return Math.max(0.1,base*edge*(0.75+Math.random()*0.5))});
 CW.res={ok,fail,err,acc:Math.max(...err),dist:g.dist,ang:g.ang};CW.step='res';drawCal()}
function cwProg(){if(!CW)return;const p=$('#cwProg');if(p){p.textContent=tr(`${CW.phase} ${CW.i} de ${CW.n}`);const b=$('.pbar i');if(b)b.style.width=Math.round(CW.i/CW.n*100)+'%'}else drawCal()}
$('#modal').addEventListener('change',e=>{if(CW&&e.target.dataset.cg){CW.grid=e.target.checked}});
$('#modal').addEventListener('click',async e=>{if(!CW)return;const b=e.target.closest('[data-c]');if(!b||b.disabled)return;const a=b.dataset.c;
 if(a==='cCancel'){if(CW.step==='run'){CW.stop=true;return}const r=CW.ret;closeCal();if(r!=null){const f=find(r);if(f)openWizard(f.n)}return}
 if(CW.busy||mo)return;
 if(a[0]==='j'){CW.busy=true;await cwMove(jogQ(a),40,120);if(CW)CW.busy=false;return}
 if(a==='cAlign'){const T=FK.tool,p=K.pos(T);CW.busy=true;await cwMove(ikAny(down(p[0],p[1],p[2],Math.atan2(T[4],T[0])),[S.q]));if(CW)CW.busy=false;return}
 if(a==='cSug'){CW.busy=true;await cwMove(snapDefault());if(CW)CW.busy=false;return}
 if(a==='cSave'){const g=camGeom(),st=camState(g);if(!st.ok){popupInline('La cámara no sirve en esta pose: '+st.msg+'.');return}CW.q=S.q.slice();CW.step='cal';log(`Posición de foto ${CW.fv} guardada`);drawCal();return}
 if(a==='cBoardOn'){if(placeBoard(true)===false){popupInline('La cámara no apunta a la mesa.');return}drawCal();return}
 if(a==='cBoardOff'){placeBoard(false);drawCal();return}
 if(a==='cBack'){CW.step='pos';drawCal();return}
 if(a==='cCal'){if(!atQc(CW.q)){await cwMove(CW.q);if(!CW)return}if(!boardSeen()){drawCal();return}drawCal();await calRun();return}
 if(a==='cRe'){CW.step='cal';CW.res=null;drawCal();return}
 if(a==='cAcc'){const r=CW.res,L=cams().filter(c=>c.fv!==CW.fv);L.push({fv:CW.fv,q:CW.q,dist:r.dist,ang:r.ang,acc:+r.acc.toFixed(2),err:r.err.map(x=>+x.toFixed(2)),tilt:S.tilt,t:Date.now()});S.inst.cams=L;
  const fv=CW.fv,ret=CW.ret;log(`Posición de foto ${fv} calibrada: ±${r.acc.toFixed(1)} mm`,'o');save();closeCal();
  if(ret!=null){const f=find(ret);if(f){openWizard(f.n);W.fv=fv;W.snap=camCal(fv).q.slice();drawWizard()}}else renderInst()}});
function popupInline(t){const m=$('#wzMsg')||Object.assign(document.createElement('p'),{id:'wzMsg',className:'noc'});m.textContent=t;$('.wzs').appendChild(m)}
/* fijar punto de paso: ir a Mover y confirmar con OK / Cancelar */
let PEND=null;const goPage=pg=>{const b=$(`.tt button[data-page="${pg}"]`);if(!PEND)b.dataset.back='1';b.click()};
const TEACH_T={itSet:'Fijar elemento',pwApp:'Fijar aproximación',pwEx:'Fijar salida',home:'Fijar posición Home',set:'Fijar punto de paso',relFrom:'Fijar punto de origen',relTo:'Fijar punto de destino'};
function allWps(){const a=[];const w=n=>{if(n.t==='wp')a.push(n);(n.kids||[]).forEach(w)};w(root);if(root.pre)w(root.pre);return a}
const linkedTo=n=>n&&n.t==='wp'&&n.wt==='fixed'?allWps().filter(x=>x!==n&&x.wt==='fixed'&&x.name===n.name):[];
function syncLink(n){if(n&&n.q)linkedTo(n).forEach(x=>{x.q=n.q.slice()})}
/* Puntos de paso enlazados, como en PolyScope: mismo nombre = misma posición; «Home» = posición Home de la instalación */
let linkPick=null;
const isHome=n=>!!n&&n.t==='wp'&&n.wt==='fixed'&&n.name==='Home';
const isLinked=n=>isHome(n)||linkedTo(n).length>0;
function syncHome(){const q=S.home||HOME;allWps().forEach(x=>{if(isHome(x))x.q=q.slice()})}
function freeWpName(i){let x='Punto_'+i;while(allWps().some(w=>w.name===x))x='Punto_'+(++i);return x}
const PEN='<svg viewBox="0 0 24 24"><path d="M4 20l1-5L16 4l4 4L9 19z M13.5 6.5l4 4"/></svg>',CHAIN='<svg viewBox="0 0 24 24"><path d="M10 14l4-4"/><rect x="2.6" y="11.1" width="10" height="6" rx="3" transform="rotate(-45 7.6 14.1)"/><rect x="11.4" y="6.9" width="10" height="6" rx="3" transform="rotate(-45 16.4 9.9)"/></svg>';
function wpNameRow(n){const fx=n.wt==='fixed',lk=fx&&isLinked(n),pk=fx&&!lk&&linkPick===n.id;
 const nm=['Home',...new Set(allWps().filter(x=>x.wt==='fixed'&&x.name!=='Home'&&(x.q||x===n)).map(x=>x.name))];
 const mid=lk||pk?`<select data-k="lnk" aria-label="Punto de paso enlazado">${pk?'<option value="" selected>— elige un punto de paso —</option>':''}${nm.map(x=>`<option class="notr" value="${esc(x)}"${lk&&x===n.name?' selected':''}>${esc(x)}</option>`).join('')}</select>`:`<b class="notr">${esc(n.name)}</b>`;
 return`<div class="wpn"><button class="ib" data-act="ren" title="Cambiar el nombre">${PEN}</button>${mid}${fx?`<button class="ib lk${lk||pk?' on':''}" data-act="link" title="${lk?'Desenlazar el punto de paso':'Enlazar con otro punto de paso'}" aria-pressed="${lk}">${CHAIN}</button>`:''}</div>${lk?`<p class="lkinf">El punto de paso está enlazado con: <b class="notr">${esc(n.name)}</b></p>`:''}`}
function linkWp(n,v){mutate(()=>{n.wt='fixed';n.name=v;if(v==='Home'){n.q=(S.home||HOME).slice();return}const o=allWps().find(x=>x!==n&&x.name===v&&x.wt==='fixed'&&x.q);if(o)n.q=o.q.slice();else syncLink(n)});log(`Punto de paso enlazado con «${v}»`,'o')}
async function renameWp(n){const me=UIR,v=await promptName('Nombre del punto de paso',n.name,'Nombre','Aceptar',true);activate(me);if(!v||v===n.name)return;
 if(v==='Home'||allWps().some(x=>x!==n&&x.name===v)||(root.vars||[]).some(x=>x.name===v)){popup('Nombre del punto de paso','Ya existe una variable con ese nombre. Para usar la misma posición en otro punto de paso, pulsa el botón de enlace y elige el punto.','err',true);return}
 mutate(()=>{n.name=v})}
function teach(a,n){if(S.running){log('Detén el programa antes de fijar puntos','e');return}PEND={a,id:n&&n.id,sel,back:n?'program':'install'};goPage('move');
 $('#tchT').textContent=n?`${TEACH_T[a]}: ${n.name||label(n)}`:TEACH_T[a];$('#tchBar').hidden=false;$('#tchOk').focus()}
function endTeach(ok){const P=PEND;PEND=null;$('#tchBar').hidden=true;if(!P)return;if(P.a==='home'){if(ok){S.home=S.q.slice();syncHome();save();log('Posición Home fijada','o')}goPage('install');return}const f=find(P.id);
 if(ok&&f){const n=f.n,q=S.q.slice();mutate(()=>{if(P.a==='itSet')n.q=q;else if(P.a==='pwApp')n.app=q;else if(P.a==='pwEx')n.ex=q;else if(P.a==='set'){if(isHome(n)){S.home=q.slice();syncHome()}else{n.q=q;syncLink(n)}}else if(P.a==='relFrom')n.rel={from:q,to:null};else n.rel={from:n.rel&&n.rel.from||q,to:q}});log(`${TEACH_T[P.a]}: ${n.name||label(n)}`,'o')}
 else if(!ok)log('Punto de paso sin cambios');sel=P.sel;goPage('program');renderTree()}
$('#tchOk').onclick=()=>{if(mo)return;endTeach(true)};$('#tchNo').onclick=()=>endTeach(false);
/* mover */
$('#joints').innerHTML=JN.map((n,i)=>`<div class="jr"><button class="jb jjb" data-j="${i}" data-s="-1" aria-label="${n} menos"><svg viewBox="0 0 24 24" style="transform:rotate(-90deg)"><use href="#ar"/></svg></button><span>${n}</span><input type="number" step="0.1" id="jn${i}" aria-label="${n} en grados"><span>°</span><button class="jb jjb" data-j="${i}" data-s="1" aria-label="${n} más"><svg viewBox="0 0 24 24" style="transform:rotate(90deg)"><use href="#ar"/></svg></button><span></span><div class="jbar" aria-hidden="true"><i id="jm${i}"></i></div></div>`).join('');
JN.forEach((_,i)=>{$('#jn'+i).onchange=e=>{if(S.running||mo||!S.power)return;const q=S.q.slice();q[i]=Math.max(-360,Math.min(360,+e.target.value||0))*d2r;S.err='';setQ(q,false)}});
function holdBtns(sel,on){$$(sel).forEach(b=>{const st=e=>{e.preventDefault();if(S.running||mo)return;if(!S.power){cantProceed();return}S.err='';on(b);b.classList.add('on')},off=()=>{S.jog=null;S.jj=null;b.classList.remove('on')};
 b.addEventListener('pointerdown',st);['pointerup','pointerleave','pointercancel','blur'].forEach(t=>b.addEventListener(t,off));b.addEventListener('keydown',e=>{if(e.key===' '||e.key==='Enter')st(e)});b.addEventListener('keyup',off)})}
holdBtns('.jb[data-a]',b=>S.jog={a:+b.dataset.a,s:+b.dataset.s});holdBtns(".jb.jjb",b=>S.jj={i:+b.dataset.j,s:+b.dataset.s});
$('#home').onclick=()=>manual(()=>moveJ(S.home||HOME,60,80));$('#ready').onclick=()=>manual(()=>moveJ(READY,60,80));
$('#toSnap').onclick=()=>{const c=(function f(n){if(n.t==='cam')return n;for(const k of n.kids||[]){const r=f(k);if(r)return r}})(root);const q=c?c.snap:ikAny(down(SNAP_C[0],SNAP_C[1]+SENS[1],SNAP_C[2]-(S.tcpZ-CAM_Z),0),[S.q,READY]);if(q)manual(()=>moveJ(q,60))};
const poseIn=()=>{const v=[0,1,2,3,4,5].map(i=>+$('#p'+i).value);if(v.some(isNaN))return null;return K.q2m(K.rv2q(v.slice(3)),v.slice(0,3).map(x=>x/1000))};
$('#goJ').onclick=()=>{const T=poseIn();const q=T&&ikAny(T,[S.q,READY,HOME]);if(!q){log('Pose no alcanzable o en colisión con la mesa','e');return}manual(()=>moveJ(q,60))};
$('#goL').onclick=()=>{const T=poseIn();if(T)manual(()=>moveL(T,0.25))};
$('#gOpen').onclick=()=>manual(()=>gripper(false));$('#gClose').onclick=()=>manual(()=>gripper(true));
$('#feat').onchange=e=>{S.frame=e.target.value};
$('#mvMore').onclick=()=>{const x=$('#mvX'),o=x.hidden;x.hidden=!o;$('#mvMore').setAttribute('aria-expanded',o);$('#mvMore').textContent=o?'‹':'›'};
$('#align').onclick=()=>{const T=FK.tool,p=K.pos(T),yaw=Math.atan2(T[4],T[0]);manual(()=>moveL(down(p[0],p[1],p[2],yaw),0.1))};
$('#free').onclick=()=>{const p=$('#fdP');p.hidden=!p.hidden;$('#free').classList.toggle('on',!p.hidden);if(!p.hidden)fdMode(FD.mode)};
const jv=$('#jogV');jv.oninput=()=>{S.jogV=+jv.value;$('#jogVo').textContent=jv.value+' mm/s'};
function jogStep(dt){if(S.jog.dl&&performance.now()>S.jog.dl){S.jog=null;return}if(spdF()<=0){S.warn=stLbl();return}const{a,s}=S.jog,T=FK.tool,p=K.pos(T),k=a%3,dir=S.frame==='base'?[0,1,2].map(i=>i===k?1:0):S.frame==='view'?viewAx()[k]:K.col(T,k);let Tn;
 if(a<3){const st=S.jogV/1000*dt*s;Tn=T.slice();Tn[3]+=dir[0]*st;Tn[7]+=dir[1]*st;Tn[11]+=dir[2]*st}
 else{const g=S.jogV*0.6*d2r*dt*s,h=Math.sin(g/2);Tn=K.q2m(K.qmul([Math.cos(g/2),dir[0]*h,dir[1]*h,dir[2]*h],K.m2q(T)),p)}
 const r=K.ik(Tn,S.q,tcpM(),30);if(!r.ok||Math.max(...r.q.map((v,i)=>Math.abs(v-S.q[i])))>0.15){S.warn='Límite de alcance o singularidad';return}
 const cc=check(r.q);if(cc.col){S.warn='Movimiento bloqueado: colisión con la mesa';return}if(cc.saf&&safW(S.q,r.q)){S.warn='Límite de seguridad: '+cc.saf;return}S.warn='';setQ(r.q,false)}
function jointStep(dt){if(spdF()<=0){S.warn=stLbl();return}const{i,s}=S.jj,q=S.q.slice();q[i]=Math.max(-2*PI,Math.min(2*PI,q[i]+s*S.jogV*0.6*d2r*dt));const cc=check(q);if(cc.col){S.warn='Movimiento bloqueado: colisión con la mesa';return}if(cc.saf&&safW(S.q,q)){S.warn='Límite de seguridad: '+cc.saf;return}S.warn='';setQ(q,false)}
/* E/S y barra inferior */
/* E/S */
let lastIO='';const sigN=k=>(S.inst.ioN||{})[k]||'';
function dgrid(arr,pre,lbl,dis){const B={DI:'digital_in',DO:'digital_out',CI:'config_in',CO:'config_out'}[pre];
 const L=(i,r)=>{const id=`${B}[${i}]`,al=pinAlias(id),a=pinAct(id),off=pinTabOff(id),t=al?esc(al):lbl&&lbl[i]?lbl[i]:a!=='NONE'?actShort(a):String(i);return`<span class="${r?'lr':'lb'}${off?' off':''}${al||a!=='NONE'&&!(lbl&&lbl[i])?' notr':''}">${t}</span>`};
 const c=i=>{const id=`${B}[${i}]`;return`<button class="cb" data-sig="${pre}:${i}" aria-pressed="${!!arr[i]}"${dis||pinTabOff(id)?' disabled':''} title="${esc(id)}" aria-label="${esc(pinName(id))}"></button>`};
 return`<div class="dg">${[0,1,2,3].map(i=>`${L(i)}${c(i)}${c(i+4)}${L(i+4,1)}`).join('')}</div>`}
const BX=(t,b,c='')=>`<div class="bx ${c}"><h4>${t}</h4><div class="bxc">${b}</div></div>`;
const bar=(f,t)=>`<div class="bar"><i style="width:${Math.max(0,Math.min(100,f*100)).toFixed(1)}%"></i><span>${t}</span></div>`;
function anIn(i,arr,m,key){const I=m==='I',v=arr[i];return`<div class="an"><span class="notr">${esc(pinName(`analog_in[${key}]`))}</span><input type="range" min="${I?4:0}" max="${I?20:10}" step="0.01" value="${v}" data-an="${key}" aria-label="Entrada analógica ${key}"><select data-anm="${key}" aria-label="Modo de analog_in ${key}"><option value="V"${I?'':' selected'}>Tensión</option><option value="I"${I?' selected':''}>Corriente</option></select><small><span>${I?'4 mA':'0 V'}</span><b>${v.toFixed(2)} ${I?'mA':'V'}</b><span>${I?'20 mA':'10 V'}</span></small></div>`}
function renderIO(){if($('#pg-io').hidden||lastIO==='ext'||lastIO==='panel')return;const tdi=[S.gw<0.08,!!S.held],cur=S.grip?(mo&&mo.grip?600:40):0;
 const h=BX('Entrada configurable',dgrid(S.CI.map((v,i)=>v||S.CIw[i]),'CI',['Reinicio prot.','Reinicio prot.'],false),'yl')+BX('Salida configurable',dgrid(S.CO,'CO'),'yl')+BX('Entrada digital'+(PN.st==='on'?' (PLC)':''),dgrid(S.DI.map((v,i)=>v||S.DIw[i]),'DI',null,PN.st==='on'))+BX('Salida digital',dgrid(S.DO,'DO'))
  +BX('Entrada analógica',anIn(0,S.AI,S.AIm[0],0)+anIn(1,S.AI,S.AIm[1],1),'s2 gr')+BX('Entrada digital de herramienta',`<div class="dg"><span class="lb">0</span><button class="cb" aria-pressed="${tdi[0]}" disabled aria-label="Entrada de herramienta 0: pinza cerrada"></button><button class="cb" aria-pressed="${tdi[1]}" disabled aria-label="Entrada de herramienta 1: pieza en la pinza"></button><span>1</span></div><p class="mut">0: pinza cerrada · 1: pieza en la pinza</p>`)
  +BX('Salida digital de herramienta',`<div class="dg"><span class="lb">0</span><button class="cb" data-sig="TDO:0" aria-pressed="${S.TDO[0]}" aria-label="Salida de herramienta 0"${pinTabOff('tool_out[0]')?' disabled':''}></button><button class="cb" data-sig="TDO:1" aria-pressed="${S.TDO[1]}" aria-label="Salida de herramienta 1"${pinTabOff('tool_out[1]')?' disabled':''}></button><span>1</span></div><p>Corriente</p>${bar(cur/600,cur+' mA')}`)
  +BX('Salida analógica',[0,1].map(i=>{const I=S.AOm[i]==='I';return`<div class="an"><span class="notr">${esc(pinName(`analog_out[${i}]`))}</span><input type="range" min="${I?4:0}" max="${I?20:10}" step="0.01" value="${S.AO[i]}" data-ao="${i}" aria-label="Salida analógica ${i}"${pinTabOff(`analog_out[${i}]`)?' disabled':''}><select data-aom="${i}" aria-label="Modo de analog_out ${i}"><option value="I"${I?' selected':''}>Corriente</option><option value="V"${I?'':' selected'}>Tensión</option></select><small><span></span><b>${S.AO[i].toFixed(2)} ${I?'mA':'V'}</b><span></span></small></div>`}).join(''),'s2 gr')
  +BX('Entrada analógica de herramienta',[0,1].map(i=>`<div class="an"><span class="notr">${esc(pinName(`analog_in[${i+2}]`))}</span>${bar(S.TAI[i]/10,S.TAI[i].toFixed(2)+' V')}<span>Tensión</span><small><span>0 V</span><span>10 V</span></small></div>`).join(''),'s2');
 if(h!==lastIO){lastIO=h;const ae=document.activeElement,ak=ae&&(ae.dataset.an||ae.dataset.ao);if(ak!=null&&ae.type==='range'&&ae.closest('#iog'))return;$('#iog').innerHTML=h}}
$('#iog').addEventListener('click',e=>{const b=e.target.closest('[data-sig]');if(!b||b.disabled)return;const[k,i]=b.dataset.sig.split(':');S[k][+i]=!S[k][+i];renderIO()});
$('#iog').addEventListener('input',e=>{const t=e.target;if(t.dataset.an!=null)S.AI[+t.dataset.an]=+t.value;if(t.dataset.ao!=null)S.AO[+t.dataset.ao]=+t.value;const b=t.parentNode.querySelector('small b');if(b)b.textContent=(+t.value).toFixed(2)+' '+((t.dataset.an!=null?S.AIm[+t.dataset.an]:S.AOm[+t.dataset.ao])==='I'?'mA':'V')});
$('#iog').addEventListener('change',e=>{const t=e.target;if(t.dataset.anm!=null){const i=+t.dataset.anm;S.AIm[i]=t.value;S.AI[i]=t.value==='I'?4:0}if(t.dataset.aom!=null){const i=+t.dataset.aom;S.AOm[i]=t.value;S.AO[i]=t.value==='I'?4:0}lastIO='';t.blur();renderIO()});
$('#iomenu').addEventListener('click',e=>{const b=e.target.closest('[data-iom]');if(!b)return;$$('#iomenu [data-iom]').forEach(x=>x.setAttribute('aria-selected',x===b));if(b.dataset.iom==='panel'){$('#iog').innerHTML=BX('Pulsadores y luces',panelHTML(),'s2')+BX('Conexiones',wiresTxt(),'s2');lastIO='panel'}else if(b.dataset.iom==='ext'){$('#iog').innerHTML=BX('PROFINET',pnPanel(),'s2')+BX('Mapa de datos',pnTables(),'s2');lastIO='ext'}else{lastIO='';renderIO()}});
/* ================= PROFINET (dispositivo E/S como el de PolyScope, módulos del GSDML de UR) ================= */
/* T2O = robot → PLC (entradas %I del PLC), O2T = PLC → robot (salidas %Q). Big-endian (S7), REAL de 32 bits. */
const PNT=[['T2O State',32,1],['T2O IO',68,2],['T2O Joints',104,3],['T2O TCP',76,4],['T2O Bit Registers',8,5],['T2O Int Registers',96,6],['T2O Float Registers',96,7]],
 PNO=[['O2T IO',24,8],['O2T Reg 1',100,9],['O2T Reg 2',100,10]],PNL_T=480,PNL_O=224;
function makePN(i){return{url:localStorage.getItem('ur3sim.pn'+i)||'ws://127.0.0.1:'+(8765+i),ws:null,st:'off',msg:'Deshabilitado',info:'',plc:false,dev:'',
 inB:new Uint8Array(PNL_O),outB:new Uint8Array(PNL_T),bi:Array(128).fill(false),ii:Array(48).fill(0),fi:Array(48).fill(0),bo:Array(128).fill(false),io:Array(48).fill(0),fo:Array(48).fill(0),
 tx:0,lastTx:0,rx:0,qPrev:null,tPrev:0,t0:performance.now(),lost:false,prevBi:Array(128).fill(false)}}
const DV=b=>new DataView(b.buffer,b.byteOffset,b.byteLength);
const bits=a=>a.reduce((s,v,i)=>s|(v?1<<i:0),0);
const pnOn=()=>PN.st==='on'||PN.st==='wait'||PN.st==='err'&&PN.want;
function safetyMode(){if(S.estop)return 6;if(S.err&&/infracci/i.test(S.err))return 8;if(S.col)return 3;if(S.sgStop)return 5;if(S.recov)return 4;return isRed()?2:1}
function pnOut(){const b=new Uint8Array(PNL_T),d=DV(b),f=(o,v)=>d.setFloat32(o,+v||0,false),now=performance.now();
 const up=(now-PN.t0)/1000,rm={off:3,boot:2,idle:5,rel:5,on:7}[S.pw]??3,sm=safetyMode();
 b[0]=5;b[1]=26;b[4]=rm;b[5]=Math.floor(up)%60;d.setUint16(6,Math.floor((up%1)*1000),false);b[8]=Math.floor(up/60)%60;b[9]=Math.floor(up/3600)%24;d.setUint16(10,Math.floor(up/86400),false);
 const cur=JI.reduce((s,v)=>s+Math.abs(v),0);f(12,S.power?cur*0.6+0.3:0);b[16]=bits([S.power,S.running&&!S.paused,!!(FD&&FD.drag),false]);f(20,S.speed);
 b[24]=sm;b[28]=bits([sm===1,sm===2,sm===3,sm===4,sm===5,sm===6,sm===7,sm===6||sm===7]);b[29]=bits([sm===8,sm===9,sm>=3]);
 /* IO (32) */b[32]=bits(S.DI.map((v,i)=>v||S.DIw[i]));b[33]=bits(S.CI.map((v,i)=>v||S.CIw[i]));b[34]=bits(S.DO);b[35]=bits(S.CO);
 b[36]=bits([S.AIm&&S.AIm[0]==='V',S.AIm&&S.AIm[1]==='V',S.AOm[0]==='V',S.AOm[1]==='V']);f(40,S.AI[0]);f(44,S.AI[1]);f(48,S.AO[0]);f(52,S.AO[1]);f(56,0.1+0.05*bits(S.DO).toString(2).replace(/0/g,'').length);f(68,24);f(72,0);
 b[76]=S.power?253:239;b[80]=bits([S.gw<0.08,!!S.held]);b[81]=bits(S.TDO||[]);f(92,S.power?24:0);f(96,S.power?0.08:0);
 /* Joints (100) */const dt=(now-(PN.tPrev||now))/1000,qd=PN.qPrev&&dt>0?S.q.map((q,i)=>(q-PN.qPrev[i])/dt):[0,0,0,0,0,0];PN.qPrev=S.q.slice();PN.tPrev=now;
 for(let i=0;i<6;i++){f(100+4*i,S.q[i]);f(124+4*i,qd[i]);f(148+4*i,JI[i]);f(172+4*i,JA[i]);b[196+i]={off:239,boot:247,idle:255,rel:255,on:253}[S.pw]??239}
 /* TCP (204) */const T=FK.tool,rv=K.q2rv(K.m2q(T)),P=[T[3],T[7],T[11]];if(!PN.pPrev)PN.pPrev=P;for(let i=0;i<3;i++){f(204+4*i,P[i]);f(216+4*i,rv[i]);f(228+4*i,dt>0?(P[i]-PN.pPrev[i])/dt:0)}PN.pPrev=P;f(276,0);
 /* Registros de salida (280, 288, 384) */for(let k=0;k<8;k++)b[280+k]=bits(PN.bo.slice(8*k,8*k+8));for(let i=0;i<24;i++){d.setInt32(288+4*i,PN.io[i]|0,false);f(384+4*i,PN.fo[i])}
 return b}
function pnIn(b){PN.inB=b;PN.rx=performance.now();PN.lost=false;const d=DV(b),g=o=>d.getFloat32(o,false);
 /* O2T IO */const dm=b[8],cm=b[9],tm=b[14];for(let i=0;i<8;i++){if(dm>>i&1)S.DO[i]=!!(b[10]>>i&1);if(cm>>i&1)S.CO[i]=!!(b[11]>>i&1)}
 if(S.TDO)for(let i=0;i<2;i++)if(tm>>i&1)S.TDO[i]=!!(b[15]>>i&1);
 for(let i=0;i<2;i++)if(b[12]>>i&1){S.AOm[i]=(b[13]>>i&1)?'V':'I';const v=g(16+4*i);S.AO[i]=S.AOm[i]==='V'?Math.max(0,Math.min(10,v*10)):Math.max(4,Math.min(20,4+v*16))}
 if(b[0]&1){const v=Math.max(0,Math.min(1,g(4)));if(Math.abs(v-S.speed)>0.004){S.speed=v;if(CUR===UIR){$('#spd').value=Math.round(v*100);spdLbl()}}}
 /* registros de entrada */for(let k=0;k<4;k++)for(let j=0;j<8;j++)PN.bi[8*k+j]=!!(b[24+k]>>j&1);for(let k=0;k<4;k++)for(let j=0;j<8;j++)PN.bi[32+8*k+j]=!!(b[124+k]>>j&1);
 for(let i=0;i<12;i++){PN.ii[i]=d.getInt32(28+4*i,false);PN.fi[i]=g(76+4*i);PN.ii[12+i]=d.getInt32(128+4*i,false);PN.fi[12+i]=g(176+4*i)}
 regActions()}
/* acciones de los registros booleanos de entrada (Instalación > Configuración de E/S) */
function regActions(){}
function pnSet(st,msg){PN.st=st;PN.msg=msg;lastIO='';if(CUR!==UIR)return;if(!$('#pg-install').hidden&&im==='fieldbus')renderInst()}
function pnDisable(){PN.want=false;if(PN.ws){PN.ws.onclose=null;PN.ws.close();PN.ws=null}PN.plc=false;pnSet('off','Deshabilitado');log('PROFINET deshabilitado')}
function pnEnable(){PN.want=true;S.inst.pnOn=true;save();const url=($('#pnUrl')&&$('#pnUrl').value.trim())||PN.url;if(!/^wss?:\/\//.test(url)){pnSet('err','La dirección del puente tiene que empezar por ws://');return}PN.url=url;try{localStorage.setItem('ur3sim.pn'+CUR.i,url)}catch{}
 let ws;try{ws=new WebSocket(url)}catch(e){pnSet('err','No se puede abrir la conexión: '+e.message);return}PN.ws=ws;pnSet('wait','Conectando con el puente…');
 const me=CUR;ws.onopen=()=>{activate(me);pnSet('wait','En ejecución: esperando al controlador PROFINET (PLC)');ws.send(JSON.stringify({t:'hola',app:'simulador-ur3',ver:2,t2o:PNL_T,o2t:PNL_O,ib:pnAddr().ib,qb:pnAddr().qb,dev:S.inst.pnName||('ur3-sim'+(me.i?'-'+(me.i+1):''))}))};
 ws.onmessage=e=>{activate(me);let m;try{m=JSON.parse(e.data)}catch{return}
  if(m.t==='info'){PN.info=String(m.txt||'');const was=PN.plc;PN.plc=!!m.ok;if(m.dev)PN.dev=String(m.dev);if(m.ok){pnSet('on','Conectado');if(!was)log('PROFINET: conectado al controlador ('+PN.info+')','o')}else pnSet('wait','En ejecución: '+PN.info)}
  if(m.t==='in'&&Array.isArray(m.b))pnIn(Uint8Array.from(m.b.slice(0,PNL_O)));
  if(m.t==='err'){pnSet('err',String(m.txt||'Error en el puente'));log('PROFINET: '+m.txt,'e')}};
 ws.onerror=()=>{};ws.onclose=()=>{activate(me);const was=PN.st;PN.ws=null;PN.plc=false;pnSet('err',was==='on'?'Error: se perdió la conexión con el puente':'Error: no hay puente en '+url+'. Abre el Puente PLCSIM y pulsa «Iniciar puente».');if(was==='on'){log('PROFINET: conexión perdida','e');pnWatch(true)}}}
/* vigilancia: acción del programa al perder la entrada PROFINET */
function pnWatch(force){if(!S.running)return;const W=S.inst.pnWd||{};const acts=[W.io,W.r1,W.r2].filter(a=>a&&a!=='none');if(!acts.length)return;
 const lost=force||PN.st==='on'&&performance.now()-PN.rx>500;if(!lost||PN.lost)return;PN.lost=true;
 if(acts.includes('stop')){stopRun();log('PROFINET: se perdió la entrada del PLC. Programa detenido','e')}else if(!S.paused){S.paused=true;log('PROFINET: se perdió la entrada del PLC. Programa en pausa','w')}}
setInterval(()=>{for(const r of ROBOTS){activate(r);pnTick();pnWatch(false);try{ioTick()}catch(e){console.error(e)}}activate(UIR)},40);
function pnTick(){if(!PN.ws||PN.ws.readyState!==1)return;const b=pnOut(),now=performance.now();
 if(now-PN.lastTx>=40){PN.outB=b;PN.lastTx=now;PN.tx++;PN.ws.send(JSON.stringify({t:'out',b:Array.from(b)}))}}
/* registros para URScript y los nodos */
function regIdx(n,max,what){n=Math.round(num(n));if(!(n>=0&&n<max))throw new Error(`${what}: dirección ${n} fuera de rango (0 a ${max-1})`);return n}
const REGF={read_input_boolean_register:a=>PN.bi[regIdx(a,128,'Registro booleano')],read_input_integer_register:a=>PN.ii[regIdx(a,48,'Registro entero')],read_input_float_register:a=>PN.fi[regIdx(a,48,'Registro flotante')],
 read_output_boolean_register:a=>PN.bo[regIdx(a,128,'Registro booleano')],read_output_integer_register:a=>PN.io[regIdx(a,48,'Registro entero')],read_output_float_register:a=>PN.fo[regIdx(a,48,'Registro flotante')]};
function regWrite(f,a,v){if(f==='write_output_boolean_register')PN.bo[regIdx(a,128,'Registro booleano')]=truthy(v);
 else if(f==='write_output_integer_register'){const x=Math.round(num(v));PN.io[regIdx(a,48,'Registro entero')]=Math.max(-2147483648,Math.min(2147483647,x))}
 else if(f==='write_output_float_register')PN.fo[regIdx(a,48,'Registro flotante')]=num(v)}
/* tablas de datos (vista en vivo) */
const PNMAP={out:[[0,'State','Versión del controlador (USInt 5, 26)','u8'],[4,'State','Modo del robot (USInt: 3 apagado, 5 inactivo, 7 en marcha)','u8'],[12,'State','Corriente del robot [A] (Real)','f'],[16,'State','Bits: PW encendido, PR programa en marcha, TB freedrive, PB','bits'],[20,'State','Fracción de velocidad (Real 0–1)','f'],[24,'State','Modo de seguridad (USInt: 1 normal, 2 reducido, 3 parada de protección, 5 parada de salvaguarda, 6 parada de emergencia)','u8'],[28,'State','Bits: NO, RD, PS, RC, SS, SES, RES, ES','bits'],
  [32,'IO','Entradas digitales estándar DI0–DI7','bits'],[33,'IO','Entradas configurables CI0–CI7','bits'],[34,'IO','Salidas digitales estándar DO0–DO7','bits'],[35,'IO','Salidas configurables CO0–CO7','bits'],[48,'IO','Salida analógica 0 (Real)','f'],[80,'IO','Entradas digitales de herramienta','bits'],[81,'IO','Salidas digitales de herramienta','bits'],
  [100,'Joints','Base [rad] (Real)','f'],[104,'Joints','Hombro [rad]','f'],[108,'Joints','Codo [rad]','f'],[112,'Joints','Muñeca 1 [rad]','f'],[116,'Joints','Muñeca 2 [rad]','f'],[120,'Joints','Muñeca 3 [rad]','f'],[196,'Joints','Modo de la articulación 0 (USInt: 253 en marcha, 255 inactiva, 239 apagada)','u8'],
  [204,'TCP','TCP X [m] (Real)','f'],[208,'TCP','TCP Y [m]','f'],[212,'TCP','TCP Z [m]','f'],[216,'TCP','TCP RX [rad]','f'],[220,'TCP','TCP RY [rad]','f'],[224,'TCP','TCP RZ [rad]','f'],
  [280,'Bit Registers','Registros booleanos de salida 0–7','bits'],[281,'Bit Registers','Registros booleanos de salida 8–15','bits'],[288,'Int Registers','Registro entero de salida 0 (DInt)','i32'],[292,'Int Registers','Registro entero de salida 1 (DInt)','i32'],[296,'Int Registers','Registro entero de salida 2 (DInt)','i32'],[384,'Float Registers','Registro flotante de salida 0 (Real)','f'],[388,'Float Registers','Registro flotante de salida 1 (Real)','f']],
 inp:[[0,'IO','Bit 0: SSM, usar la fracción de velocidad','bits'],[4,'IO','Fracción de velocidad (Real 0–1)','f'],[8,'IO','Máscara de salidas digitales estándar','bits'],[9,'IO','Máscara de salidas configurables','bits'],[10,'IO','Salidas digitales estándar DO0–DO7','bits'],[11,'IO','Salidas configurables CO0–CO7','bits'],[14,'IO','Máscara de salidas de herramienta','bits'],[15,'IO','Salidas de herramienta','bits'],
  [24,'Reg 1','Registros booleanos de entrada 0–7','bits'],[25,'Reg 1','Registros booleanos de entrada 8–15','bits'],[28,'Reg 1','Registro entero de entrada 0 (DInt)','i32'],[32,'Reg 1','Registro entero de entrada 1 (DInt)','i32'],[36,'Reg 1','Registro entero de entrada 2 (DInt)','i32'],[76,'Reg 1','Registro flotante de entrada 0 (Real)','f'],[80,'Reg 1','Registro flotante de entrada 1 (Real)','f'],[124,'Reg 2','Registros booleanos de entrada 32–39','bits'],[128,'Reg 2','Registro entero de entrada 12 (DInt)','i32']]};
const bn=v=>v.toString(2).padStart(8,'0');
function pnVal(b,o,k){const d=DV(b);return k==='f'?(+d.getFloat32(o,false).toFixed(4)).toString():k==='i32'?String(d.getInt32(o,false)):k==='bits'?bn(b[o]):String(b[o])}
function pnAddr(){const A=S.inst.pnAddr||{};return{ib:+(A.ib??100),qb:+(A.qb??100)}}
function pnTables(){const a=pnAddr(),tb=(rows,b,pre,base)=>`<table class="pnt"><thead><tr><th>Dirección</th><th>Módulo</th><th>Dato</th><th>Valor</th></tr></thead><tbody>${rows.map(([o,m,t,k])=>`<tr><td>${pre}${base+o}</td><td class="mut">${m}</td><td>${t}</td><td class="n" id="pv${pre[1]}${o}">${pnVal(b,o,k)}</td></tr>`).join('')}</tbody></table>`;
 return`<h3>Robot → PLC (UR_T2O, ${PNL_T} bytes de entradas del PLC)</h3>${tb(PNMAP.out,PN.outB,'%IB',a.ib)}<h3>PLC → robot (UR_O2T, ${PNL_O} bytes de salidas del PLC)</h3>${tb(PNMAP.inp,PN.inB,'%QB',a.qb)}<p class="mut">Solo se muestran los datos principales; el mapa completo está en plcsim/README.md. Bits: el bit 0 es el de la derecha.</p>`}
function pnModTable(){const a=pnAddr();let ib=a.ib,qb=a.qb;const r=[];for(const[n,l,s]of PNT){r.push(`<tr><td>${s}</td><td>UR_${s}_${n.replace(/ /g,'_')}</td><td>%IB${ib}…%IB${ib+l-1}</td><td>${l}</td></tr>`);ib+=l}
 for(const[n,l,s]of PNO){r.push(`<tr><td>${s}</td><td>UR_${s}_${n.replace(/ /g,'_')}</td><td>%QB${qb}…%QB${qb+l-1}</td><td>${l}</td></tr>`);qb+=l}
 return`<table class="pnt"><thead><tr><th>Slot</th><th>Módulo (GSDML)</th><th>Direcciones en el PLC</th><th>Bytes</th></tr></thead><tbody>${r.join('')}</tbody></table>`}
function pnPanel(){const st=PN.st,led=st==='on'?'on':st==='wait'?'idle':st==='err'?'err':'',stT=st==='on'?'Conectado':st==='wait'?'En ejecución':st==='err'?'Error':'Deshabilitado',W=S.inst.pnWd||{},a=pnAddr();
 const wd=(k,l)=>`<label class="f"><span>${l}</span><select data-pnw="${k}"${st==='off'?' disabled':''}>${[['none','Nada'],['pause','Pausar'],['stop','Detener']].map(([v,t])=>`<option value="${v}"${(W[k]||'none')===v?' selected':''}>${t}</option>`).join('')}</select></label>`;
 return`<div class="pnh"><span class="led ${led}"></span><b>Dispositivo PROFINET E/S:</b> <span>${stT}</span></div>
 <p>Nombre del dispositivo E/S: <b>${st==='on'?esc(PN.dev||S.inst.pnName||'ur3-sim'):''}</b></p>
 <div class="row pnb"><button class="btn" data-pn="en"${st!=='off'?' disabled':''}>Habilitar</button><button class="btn" data-pn="dis"${st==='off'?' disabled':''}>Deshabilitar</button></div>
 ${st==='err'||st==='wait'?`<p class="${st==='err'?'noc':'mut'}">${esc(PN.msg)}</p>`:''}
 <p>El LED indica el estado de la conexión a un controlador PROFINET E/S:</p><ul><li>El gris indica que la función PROFINET está deshabilitada</li><li>El amarillo indica que el robot no está conectado a ningún controlador</li><li>El verde indica que el robot está conectado a un controlador</li></ul>
 <p>Acción del programa tras la pérdida de la conexión <b>PROFINET entrada</b>:</p><div class="pnw">${wd('io','Módulo del robot E/S')}${wd('r1','Módulo de registros 1')}${wd('r2','Módulo de registros 2')}</div>
 <h3>Simulación con PLCSIM Advanced</h3><p class="mut">El navegador no puede hablar PROFINET: el programa <b>Puente PLCSIM</b> (<a href="https://github.com/asiersoto-wq/simulador-ur3/releases/download/puente-latest/PuentePLCSIM.exe" target="_blank" rel="noopener">PuentePLCSIM.exe</a>, en las Releases del repositorio; no necesita Python) hace de robot en PLCSIM Advanced. Copia los ${PNL_T} bytes del robot en las entradas del PLC y lee los ${PNL_O} bytes de salidas, con el mismo formato que el robot real.</p>
 <div class="tg pnad"><span>Dirección del puente</span><input type="text" id="pnUrl" value="${esc(PN.url)}"${st!=='off'?' disabled':''}><span></span><span>Nombre del dispositivo</span><input type="text" data-pna="name" value="${esc(S.inst.pnName||('ur3-sim'+(CUR.i?'-'+(CUR.i+1):'')))}" maxlength="40"${st!=='off'?' disabled':''}><span></span><span>Primera entrada (%IB)</span><input type="number" data-pna="ib" value="${a.ib}" min="0"${st!=='off'?' disabled':''}><span></span><span>Primera salida (%QB)</span><input type="number" data-pna="qb" value="${a.qb}" min="0"${st!=='off'?' disabled':''}><span></span></div>
 ${pnModTable()}<p class="mut">Pon en TIA Portal las mismas direcciones a los módulos (en orden, sin huecos). Después abre el Puente PLCSIM y pulsa «Iniciar puente»: toma estas direcciones del simulador. Usa la página de GitHub Pages o el index.html descargado: dentro de Claude no se puede abrir la conexión con tu PC.</p>${$('#pg-io').hidden?pnTables():''}`}
document.addEventListener('click',e=>{const b=e.target.closest('[data-pn]');if(!b)return;if(b.dataset.pn==='en')pnEnable();if(b.dataset.pn==='dis'){S.inst.pnOn=false;save();pnDisable()}});
document.addEventListener('change',e=>{const t=e.target;if(t.dataset.pnw){S.inst.pnWd=Object.assign({},S.inst.pnWd,{[t.dataset.pnw]:t.value});save()}
 if(t.dataset.pna){if(t.dataset.pna==='name')S.inst.pnName=t.value.trim().toLowerCase().replace(/[^a-z0-9.-]/g,'-');else S.inst.pnAddr=Object.assign({},S.inst.pnAddr,{[t.dataset.pna]:Math.max(0,+t.value|0)});save();renderInst()}});
function pnLive(){if(!$('#pvI0')&&!$('#pvQ0'))return;for(const[o,,,k]of PNMAP.out){const e=$('#pvI'+o);if(e)e.textContent=pnVal(PN.outB,o,k)}for(const[o,,,k]of PNMAP.inp){const e=$('#pvQ'+o);if(e)e.textContent=pnVal(PN.inB,o,k)}}
/* Registro: lecturas y carga de articulaciones (valores simulados) */
const JT=[25.5,25,24.5,24,23.5,23];let tPrev=0;
function readings(now){const dt=tPrev?(now-tPrev)/1000:0;tPrev=now;const F=FK.F,tp=K.pos(FK.tool),hz=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1]),pl=S.payload+0.2;
 const qd=qPrev&&dt>0?S.q.map((q,i)=>Math.abs(q-qPrev[i])/dt):[0,0,0,0,0,0];qPrev=S.q.slice();
 const st=[0,1.1*hz(K.pos(F[1]),tp)*(1+pl)+0.25,0.9*hz(K.pos(F[2]),tp)*(1+pl)+0.1,0.6*hz(K.pos(F[3]),tp)*(1+pl)+0.05,0.02,0.01];
 const DY=S.dy||{};for(let i=0;i<6;i++){const tgt=S.power&&DY.cur?DY.cur[i]:0;JI[i]+=(tgt-JI[i])*0.5;JA[i]+=((JT[i]+6*JI[i]*JI[i])-JA[i])*Math.min(1,dt*0.02)}
 const tot=S.power?(DY.pelec||45.5)/48:0,io=0.02*S.DO.filter(Boolean).length+0.02*S.CO.filter(Boolean).length,tool=S.grip&&S.power?(mo&&mo.grip?600:40):0;ctlT+=((24+tot*2)-ctlT)*Math.min(1,dt*0.01);
 if($('#pg-log').hidden)return;
 $('#rd').innerHTML=[['Temp. del controlador',ctlT.toFixed(1)+' °C'],['Tensión principal',(S.power?48:0).toFixed(1)+' V'],['Potencia media del robot',Math.round(S.power?tot*48:0)+' W'],['Corriente',tot.toFixed(1)+' A'],['Momento',(DY.mom||0).toFixed(2)+' kg·m/s (tope '+momCap().toFixed(1)+')'],['Potencia mecánica de las articulaciones',(Math.round(DY.pmec||0)+0).toFixed(0)+' W'],['Fuerza estimada en el TCP',(DY.force||0).toFixed(1)+' N'],['Corriente de E/S',io.toFixed(1)+' A'],['Corriente de herramienta',tool+' mA']].map(([a,b])=>`<tr><td>${a}</td><td class="n">${b}</td></tr>`).join('');
 $('#jl').innerHTML=JN.map((n,i)=>`<tr><td class="nm"><b>${i}</b>${n}</td><td>${S.col?'<span style="color:var(--bad)">Colisión</span>':'OK'}</td><td class="bars">${bar(Math.abs(JI[i])/3,JI[i].toFixed(2)+' A')}${bar(Math.abs((DY.tau||[])[i]||0)/K.TMAX[i],((DY.tau||[])[i]||0).toFixed(2)+' N·m')}${bar((JA[i]-15)/40,JA[i].toFixed(1)+' °C')}</td><td class="n">${(S.power?48:0).toFixed(1)} V</td></tr>`).join('');
 const t=new Date();$('#lgDate').textContent=`${t.getFullYear()}-${String(t.getMonth()+1).padStart(2,'0')}-${String(t.getDate()).padStart(2,'0')} ${hms(t)}`}
$('#power').onclick=()=>openInit();
const spd=$('#spd');spd.oninput=()=>{S.speed=spd.value/100;spdLbl()};
/* ===== Manual UR3e 5.21: inicialización, modos, seguridad, archivos, menú, Ejecutar, Mover ===== */
const PWL={off:'Apagado',boot:'Arrancando',idle:'Inactivo',rel:'Liberando frenos',on:'Normal'};
function stLbl(){if(S.estop)return'Parada de emergencia';if(S.sgStop)return'Parada de protección';if(S.pw==='on'&&S.recov)return'Recuperación';return PWL[S.pw]||'Apagado'}
function updPw(){const p=$('#power');p.classList.toggle('on',S.pw==='on'&&!S.estop);p.classList.toggle('idle',S.pw==='idle'||S.pw==='rel');p.classList.toggle('boot',S.pw==='boot');$('#powerL').textContent=stLbl()}
function setPw(v){S.pw=v;S.power=v==='on';if(v!=='on'){if(S.running)stopRun();S.jog=S.jj=null}
 if(v==='on'&&safM(S.q)>0){S.recov=true;log('Hay un límite de seguridad superado: el robot arranca en modo de recuperación. Muévelo a mano dentro de los límites.','v')}
 if(CUR===UIR){updPw();if($('#initP'))initRender()}}
function initRender(){const st=S.pw,busy=st==='boot'||st==='rel',lk=SAFU&&SAFU.r===CUR,blk=lk||(S.estop&&st!=='on');
 const ord=['off','boot','idle','rel','on'],k=ord.indexOf(st),done=st==='on'?5:k;
 const STP=[['Apagado','Encendido'],['Arrancando','Arranque completo'],['Robot inactivo','Robot activo'],['Liberación de frenos','Frenos liberados'],['Robot operativo','Robot en modo Normal']];
 const steps=STP.map(([a,b],i)=>{const c=i<done?'ok':(i===done&&st!=='off'&&!S.estop)?'cur':'';return`<div class="ist ${c}"><span class="isc">${c==='ok'?'✓':''}</span><small>${i<done?b:a}</small></div>`}).join('<span class="isl"></span>');
 const main=st==='off'||st==='boot'?'ENCENDER':'INICIAR',mainDis=busy||st==='on'||(blk&&st!=='on');
 const msg=lk?'La configuración de seguridad está desbloqueada: el robot no se puede encender hasta que la apliques o la bloquees.':S.estop?'Parada de emergencia activa: suelta la seta (entrada de seguridad a nivel alto) y vuelve a liberar los frenos.':st==='off'?'Confirma que la instalación y la carga útil son correctas y pulsa ENCENDER para arrancar.':st==='idle'?'Brazo con tensión y frenos puestos. Comprueba la carga útil y pulsa INICIAR para liberar los frenos.':st==='on'?(S.recov?'Modo de recuperación: hay un límite de seguridad superado. Mueve el brazo dentro de los límites con Mover o Freedrive.':'Frenos liberados: el robot está listo.'):'Espera…';
 $('#mB').innerHTML=`<div class="initp" id="initP"><div class="ibx"><h4>Estado del robot</h4><div class="ibc"><div class="isteps">${steps}</div>
 <div class="ibtn"><button class="btn huge" data-pwa="main"${mainDis?' disabled':''}><span class="led on"></span>${main}</button><button class="btn huge" data-pwa="off"${st==='off'||busy?' disabled':''}><span class="led"></span>APAGAR</button></div>
 <p class="imsg">${msg}</p>${st!=='on'?'<p class="imsg"><span class="wtri">!</span> ¡Atención! Mantente alejado del robot al arrancarlo.</p>':''}<p class="mut" style="text-align:center;margin:0">Estado: <b>${stLbl()}</b></p></div></div>
 <div class="irow"><div class="ibx"><h4>Carga útil</h4><div class="ibc"><p class="iwarn"><span class="wtri">!</span> <i>La carga útil activa sustituye temporalmente a la carga útil de la instalación.</i></p>
 <label class="f"><span>Carga útil activa</span><select disabled><option>Carga útil</option></select></label><label class="f"><span>Carga útil (kg)</span><input type="number" id="initPl" class="yel" step="0.05" min="0" max="3" value="${S.payload}"></label></div></div>
 <div class="ibx"><h4>Robot</h4><div class="ibc"><p>${ROBOTS.length>1?esc(CUR.name)+' · ':''}Instalación <b>${esc(instName())}</b></p><p class="mut">Suma de control de seguridad ${sumOf(safCur()).replace(/(.{4})/,'$1 ')}</p>${st==='off'?'<p class="mut">Enciende primero el robot.</p>':''}</div></div></div></div>`;
 $('#initPl').onchange=e=>{S.payload=Math.max(0,Math.min(3,+e.target.value||0));save()}}
function openInit(){const me=UIR;activate(me);$('#mT').textContent=(ROBOTS.length>1?me.name+' · ':'')+'Inicializar';$('#modal').classList.add('wide','init');initRender();$('#mA').innerHTML='<button class="btn" data-m="0">Salir</button>';$('#modal').hidden=false;mOwn=me;new Promise(r=>{mRes=r})}
$('#mB').addEventListener('click',e=>{const b=e.target.closest('[data-pwa]');if(!b)return;const me=mOwn||UIR;activate(me);const st=S.pw;
 if(b.dataset.pwa==='off'){if(st!=='off'){setPw('off');log('Robot apagado')}return}if(st==='on')return;
 if(st==='off'){setPw('boot');log('Encendiendo el robot');setTimeout(()=>withRobot(me,()=>{if(S.pw==='boot'){setPw('idle');log('Robot encendido: Inactivo')}}),1300);return}
 if(st==='idle'){setPw('rel');setTimeout(()=>withRobot(me,()=>{if(S.pw==='rel'){setPw('on');log('Frenos liberados: Normal','o')}}),1000)}});
async function cantProceed(){$('#mT').textContent='No se puede continuar';$('#mB').innerHTML=`<p>${S.estop?'Hay una parada de emergencia activa.':S.sgStop?'Hay una parada de protección activa.':`El robot está en estado «${stLbl()}».`} Para moverlo tiene que estar en Normal: enciéndelo y libera los frenos en la pantalla de inicialización.</p>`;
 $('#mA').innerHTML='<button class="btn pri" data-m="1">Ir a la pantalla de inicialización</button><button class="btn" data-m="0">Cancelar</button>';$('#modal').hidden=false;mOwn=CUR;const ok=await new Promise(r=>{mRes=r});if(ok)openInit()}
const instName=()=>S.inst.name||(CUR&&CUR.i?'default_robot'+(CUR.i+1):'default');
function spdF(){if(S.estop||S.sgStop)return 0;let c=S.speed;const C=safCur(),red=isRed();
 if(S.manual){c=Math.min(c,0.25);if(sioOn('3pe')&&!sioHigh('3pe'))return 0}
 const L=limVals(C,red);c=Math.min(c,L.ts/1000);if(S.recov)c=Math.min(c,0.25);return c}
function spdLbl(){const v=Math.round(S.speed*100),e=Math.round(spdF()*100);$('#spdo').textContent=`Velocidad ${v} %`+(S.manual?' · Manual':'')+(isRed()?' · Reducido':'')+(S.recov?' · Recuperación':'')+(e<v?` (real ${e} %)`:'')}
/* contraseñas y modo de funcionamiento */
let PWD={};try{PWD=JSON.parse(localStorage.getItem('ur3sim.pwd'))||{}}catch{}
const savePwd=()=>{try{localStorage.setItem('ur3sim.pwd',JSON.stringify(PWD))}catch{}};
function promptPw(title,text,two){$('#mT').textContent=title;$('#mB').innerHTML=`<p>${esc(text)}</p><label class="f"><span>${two?'Nueva contraseña':'Contraseña'}</span><input type="password" id="pwIn" autocomplete="off"></label>${two?'<label class="f"><span>Confirmar nueva contraseña</span><input type="password" id="pwIn2" autocomplete="off"></label>':''}`;
 $('#mA').innerHTML=`<button class="btn pri" data-m="1">${two?'Aplicar':'Desbloquear'}</button><button class="btn" data-m="0">Cancelar</button>`;$('#modal').hidden=false;mOwn=CUR;setTimeout(()=>$('#pwIn')&&$('#pwIn').focus(),30);
 return new Promise(r=>{mRes=v=>{const a=($('#pwIn')||{}).value||'',b=two?($('#pwIn2')||{}).value||'':a;r(v?{a,b}:null)}})}
$('#opMode').onclick=async()=>{const me=UIR;if(sioOn('opm')){popup('Modo de funcionamiento','El modo lo fija la entrada de seguridad «Modo de funcionamiento» (alta = Manual).','msg',true);return}
 if(S.running){popup('Modo de funcionamiento','Detén el programa antes de cambiar de modo.','msg',true);return}
 if(S.manual&&PWD.mode){const p=await promptPw('Modo automático','Introduce la contraseña de modo para pasar a Automático.');activate(me);if(!p)return;if(p.a!==PWD.mode){popup('Contraseña','Contraseña incorrecta.','err',true);return}}
 S.manual=!S.manual;log(S.manual?'Modo de funcionamiento: Manual (velocidad reducida)':'Modo de funcionamiento: Automático')};
/* ---------- seguridad ---------- */
const SAF_IM=['limits','jlim','planes','tpos','tdir','sio','shw','psafe','shome','s3p'];
const PRESET=[[80,5,300,300,750,100,750,100],[150,10,400,500,1000,150,1000,150],[300,25,400,500,1500,150,1500,150],[1000,100,1000,1500,5000,250,5000,250]],PRED=[200,10,300,300,750,120,750,120];
const LIMK=[['pw','Potencia','W'],['mo','Momento','kg·m/s'],['st','Tiempo de parada','ms'],['sd','Distancia de parada','mm'],['ts','Velocidad de la herramienta','mm/s'],['tf','Fuerza de la herramienta','N'],['es','Velocidad del codo','mm/s'],['ef','Fuerza del codo','N']];
const pv=a=>Object.fromEntries(LIMK.map(([k],i)=>[k,a[i]]));
const SAFD=()=>({lm:'pre',pre:2,ln:pv(PRESET[2]),lr:pv(PRED),jvN:[191,191,191,371,371,371],jvR:[191,191,191,371,371,371],jminN:[-363,-363,-363,-363,-363,-363],jmaxN:[363,363,363,363,363,363],jminR:[-363,-363,-363,-363,-363,-363],jmaxR:[363,363,363,363,363,363],w3free:true,
 planes:[],tools:[],tdir:{mode:'dis',feat:'undef',ang:45,tilt:0,pan:0},sin:['sgr','none','none','none'],sout:['none','none','none','none'],ossd:[false,false,false,false],tp:true,tp3:false,home:null});
let SAFU=null;const safCur=()=>Object.assign(SAFD(),S.inst.saf||{});
function sumOf(c){const t=JSON.stringify(c);let h=2166136261;for(let i=0;i<t.length;i++){h^=t.charCodeAt(i);h=Math.imul(h,16777619)}return(h>>>0).toString(16).toUpperCase().padStart(8,'0')}
const limVals=(C,red)=>C.lm==='pre'?pv(red?(C.pre===0?PRESET[0]:PRED):PRESET[C.pre]):(red?C.lr:C.ln);
const ciEff=i=>!!(S.CI[i]||(S.CIw&&S.CIw[i]));
const sioOn=f=>{const C=S.inst.saf;return!!(C&&C.sin&&C.sin.includes(f))};
const sioHigh=f=>{const C=Object.assign(SAFD(),S.inst.saf);const i=C.sin.indexOf(f);return ciEff(2*i)&&ciEff(2*i+1)};
const sioLow=f=>!sioHigh(f);/* basta un canal bajo */
function plDist(p,P){return(P.side==='down'?-1:1)*(p[2]*1000-P.off)}/* >0 = lado restringido */
const plAct=(P,red)=>P.feat==='base'&&(P.mode==='nr'||(P.mode==='n'&&!red)||(P.mode==='r'&&red));
function spheres(F){const C=S.inst.saf,f=F[6],L=[{p:[f[3],f[7],f[11]],r:0}];for(const t of(C&&C.tools)||[]){const p=apply(f,[t.x/1000,t.y/1000,t.z/1000]);L.push({p,r:t.r/1000,n:t.name})}return L}
function isRed(q){const C0=S.inst&&S.inst.saf;if(!C0)return false;const C=Object.assign(SAFD(),C0);if(C.sin&&C.sin.includes('red')&&sioLow('red'))return true;
 const tp=C.planes.filter(P=>P.feat==='base'&&P.mode==='trig');if(!tp.length)return false;const F=q?K.fk(q,tcpM()).F:FK.F;return spheres(F).some(s=>tp.some(P=>plDist(s.p,P)+s.r*1000>0))}
function safEx(q,F){const c=S.inst&&S.inst.saf;if(!c)return[0,''];const C=Object.assign(SAFD(),c),red=isRed(q);let m=0,msg='';const add=(v,t)=>{if(v>1e-6){m+=v;if(!msg)msg=t}};
 for(let i=0;i<6;i++){if(i===5&&C.w3free)continue;const d=q[i]*r2d,lo=red?C.jminR[i]:C.jminN[i],hi=red?C.jmaxR[i]:C.jmaxN[i];add(Math.max(0,lo-d,d-hi),'límite de posición de '+JN[i])}
 const sp=spheres(F),el=F[2]?[F[2][3],F[2][7],F[2][11]]:null;
 for(const P of C.planes){if(!plAct(P,red))continue;const ss=P.flange?sp:sp.slice(1);for(const s of ss)add(plDist(s.p,P)+s.r*1000,'plano de seguridad «'+P.name+'»');if(P.elbow&&el)add(plDist(el,P)+100,'plano de seguridad «'+P.name+'» (codo)')}
 const T=C.tdir;if(T.feat!=='undef'&&(T.mode==='nr'||(T.mode==='n'&&!red)||(T.mode==='r'&&red))){const f=F[6],t=T.tilt*d2r,pn=T.pan*d2r,vl=[Math.sin(t)*Math.cos(pn),Math.sin(t)*Math.sin(pn),Math.cos(t)],v=[0,1,2].map(r=>f[4*r]*vl[0]+f[4*r+1]*vl[1]+f[4*r+2]*vl[2]),cz=T.feat==='basei'?-1:1;add(Math.acos(Math.max(-1,Math.min(1,v[2]*cz)))*r2d-T.ang,'dirección de la herramienta')}
 return[m,msg]}
function safV(q,F){return safEx(q,F)[1]}
function safM(q){if(!(S.inst&&S.inst.saf))return 0;return safEx(q,K.fk(q,tcpM()).F)[0]}
const safW=(qo,qn)=>!S.recov&&safM(qn)>safM(qo)+1e-6;
const SINF={none:'Sin asignar',estop:'Parada de emergencia',red:'Reducido',opm:'Modo de funcionamiento',sg:'Parada de protección',sgr:'Reinicio de protección',asg:'Parada de protección en modo automático',asgr:'Reinicio de protección en modo automático','3pe':'Dispositivo de habilitación de 3 posiciones',fd:'Freedrive en el robot'};
const SOUTF={none:'Sin asignar',sys:'Parada del sistema',mov:'Robot en movimiento',nst:'Robot no se está deteniendo',red:'Reducido',nred:'No reducido',home:'Inicio seguro'};
const MODEL={dis:'Desactivado',n:'Normal',r:'Reducido',nr:'Normal y reducido',trig:'Activar modo reducido'};
function safPanel(im){const u=SAFU&&SAFU.r===UIR,c=u?SAFU.c:safCur(),dis=u?'':' disabled';const trig=c.planes.some(P=>P.feat==='base'&&P.mode==='trig')||c.sin.includes('red');
 const T={limits:'Límites del robot',jlim:'Límites articulares',planes:'Planos',tpos:'Posición de la herramienta',tdir:'Dirección de la herramienta',sio:'E/S',shw:'Hardware',psafe:'PROFIsafe',shome:'Inicio seguro',s3p:'Tres posiciones'}[im];
 const lockI='<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><path d="M8 10V7a4 4 0 0 1 8 0v3"/><rect x="5" y="10" width="14" height="11"/></svg>';
 const lock=`<div class="slock bot"><span class="lk" title="${u?'Desbloqueado':'Bloqueado'}">${lockI}</span>${u&&sumOf(c)!==sumOf(safCur())?'<span class="mut sck">Cambios sin aplicar</span>':''}<span style="flex:1"></span><label class="spw">Contraseña de seguridad <input type="password" id="sPw" autocomplete="off"${u?' disabled':''}></label><button class="btn" data-sa="unlock"${u?' disabled':''}>Desbloquear</button><button class="btn" data-sa="lock"${u?'':' disabled'}>Bloquear</button><span style="flex:1"></span><button class="btn pri" data-sa="apply"${u?'':' disabled'}>Aplicar</button></div>`;
 const num=(k,v,a='')=>`<input type="number" data-sf="${k}" value="${v}"${a}>`;let b='';
 if(im==='limits'){const pre=c.lm==='pre',vn=limVals(c,false),vr=limVals(c,true);
  b=`<div class="dng"><h4><span class="wtri">!</span> PELIGRO</h4><p>Usar parámetros de la configuración de seguridad distintos de los que define la evaluación de riesgos puede provocar peligros que no se eliminan razonablemente o riesgos que no se reducen lo suficiente.</p></div><div class="seg"><label><input type="radio" name="lm" data-sf="lm" value="pre"${pre?' checked':''}> Valores de fábrica</label><label><input type="radio" name="lm" data-sf="lm" value="cus"${pre?'':' checked'}> Personalizado</label></div>
  ${pre?`<label class="f"><span>Más restringido ← → Menos restringido</span><input type="range" min="0" max="3" value="${c.pre}" data-sf="pre" aria-label="Valores de fábrica"></label>`:''}
  <table class="jlt"><thead><tr><th>Límite</th><th>Normal</th><th>Reducido</th><th></th></tr></thead><tbody>${LIMK.map(([k,n,un])=>`<tr><td>${n}</td><td>${pre?`<span class="n">${vn[k]}</span>`:num('ln.'+k,vn[k],' min="0"')}</td><td>${pre?`<span class="n">${vr[k]}</span>`:num('lr.'+k,vr[k],' min="0"'+(trig?'':' disabled'))}</td><td class="mut">${un}</td></tr>`).join('')}</tbody></table>
  <p class="mut">Los valores de fábrica son solo sugerencias y no sustituyen la evaluación de riesgos. Los campos de Reducido solo se usan si un plano o una entrada de seguridad activa el modo reducido. El simulador calcula como URSim los pares, el momento (Σ masa·velocidad de cada eslabón y de la carga) y la potencia de las articulaciones (Σ par·velocidad). Aplica la velocidad de la herramienta y, como URSim, ralentiza los movimientos para que el momento no pase de su tope (unos 2,2 kg·m/s por debajo del límite). La potencia y la fuerza se muestran en el Registro: igual que en URSim, en movimiento libre no frenan el robot. Tiempo y distancia de parada solo se guardan.</p>`}
 if(im==='jlim')b=`<table class="jlt"><thead><tr><th rowspan="2">Articulación</th><th colspan="2">Velocidad máx. (°/s)</th><th colspan="2">Rango de posición Normal (°)</th><th colspan="2">Rango de posición Reducido (°)</th></tr><tr><th>Normal</th><th>Reducido</th><th>Mín.</th><th>Máx.</th><th>Mín.</th><th>Máx.</th></tr></thead><tbody>${JN.map((n,i)=>{const w=i===5&&c.w3free,rd=trig?'':' disabled';return`<tr><td>${n}</td><td>${num('jvN.'+i,c.jvN[i],' min="0" max="360"')}</td><td>${num('jvR.'+i,c.jvR[i],' min="0" max="360"'+rd)}</td><td>${num('jminN.'+i,c.jminN[i],' min="-363" max="363"'+(w?' disabled':''))}</td><td>${num('jmaxN.'+i,c.jmaxN[i],' min="-363" max="363"'+(w?' disabled':''))}</td><td>${num('jminR.'+i,c.jminR[i],' min="-363" max="363"'+(w?' disabled':rd))}</td><td>${num('jmaxR.'+i,c.jmaxR[i],' min="-363" max="363"'+(w?' disabled':rd))}</td></tr>`}).join('')}</tbody></table>
  <label class="chk"><input type="checkbox" data-sf="w3free"${c.w3free?' checked':''}> Rango sin restricción para la muñeca 3</label><p class="mut">Si hay cables hacia la herramienta, quita el rango sin restricción de la muñeca 3. Al superar un rango de posición el robot hace una parada; en la pestaña Mover el rango aparece en rojo en la barra de cada articulación. La velocidad máxima solo se guarda.</p>`;
 if(im==='planes'){const s=u?Math.min(SAFU.sel||0,c.planes.length-1):0,P=c.planes[s];
  b=`<div class="row"><b style="flex:1">Planos (${c.planes.length}/8)</b><button class="btn" data-sa="padd"${dis}${c.planes.length>=8?' disabled':''}>Añadir plano</button></div>
  <table class="plt"><tbody>${c.planes.map((p,i)=>`<tr class="${i===s?'sel':''}" data-ps="${i}"><td><span class="ssw ${p.mode==='trig'?'trg':p.mode==='dis'||p.feat!=='base'?'dsb':'nrm'}"></span> ${esc(p.name)}</td><td class="mut">${MODEL[p.mode]}</td><td><button class="btn ib" data-sa="pshow" data-i="${i}" title="Mostrar u ocultar" aria-pressed="${p.show}">${p.show?'Ocultar':'Mostrar'}</button></td><td><button class="btn ib" data-sa="pdel" data-i="${i}" title="Borrar"${dis}>✕</button></td></tr>`).join('')||'<tr><td class="mut">No hay planos de seguridad.</td></tr>'}</tbody></table>
  ${P?`<h3>Propiedades</h3><label class="f"><span>Nombre</span><input type="text" data-sf="planes.${s}.name" value="${esc(P.name)}" maxlength="20"></label>
  <label class="f"><span>Copiar característica</span><select data-sf="planes.${s}.feat"><option value="undef"${P.feat==='undef'?' selected':''}>Indefinido</option><option value="base"${P.feat==='base'?' selected':''}>Base</option></select></label>
  <label class="f"><span>Desplazamiento en Z (mm)</span>${num(`planes.${s}.off`,P.off,' step="5"')}</label>
  <label class="f"><span>Zona restringida (sentido del eje Z del plano)</span><select data-sf="planes.${s}.side"><option value="up"${P.side!=='down'?' selected':''}>Por encima (plano como la Base)</option><option value="down"${P.side==='down'?' selected':''}>Por debajo (plano girado 180°)</option></select></label>
  <div class="seg modes">${Object.entries(MODEL).map(([k,l])=>`<label><input type="radio" name="pm" data-sf="planes.${s}.mode" value="${k}"${P.mode===k?' checked':''}> ${l}</label>`).join('')}</div>
  <label class="chk"><input type="checkbox" data-sf="planes.${s}.elbow"${P.elbow?' checked':''}> Restringir el codo</label><label class="chk"><input type="checkbox" data-sf="planes.${s}.flange"${P.flange?' checked':''}> Restringir la brida de la herramienta</label>`:''}
  <p class="mut">Los planos se basan en características: aquí solo están Indefinido y Base (plano XY de la Base desplazado en Z). Amarillo y negro: plano Normal; azul y verde: plano que activa el modo reducido; gris: desactivado. Limitan las esferas de herramienta y el codo, no todo el brazo.</p>`}
 if(im==='tpos')b=`${c.tools.length?'':'<p class="warn">⚠ Solo está la brida (Tool_1). Añade una herramienta para que los planos tengan en cuenta la pinza.</p>'}
  <table class="jlt"><thead><tr><th>Herramienta</th><th>X</th><th>Y</th><th>Z</th><th>Radio</th><th></th></tr></thead><tbody><tr><td>Tool_1 (brida)</td><td>0</td><td>0</td><td>0</td><td>0</td><td></td></tr>${c.tools.map((t,i)=>`<tr><td><input type="text" data-sf="tools.${i}.name" value="${esc(t.name)}" maxlength="16"></td><td>${num(`tools.${i}.x`,t.x)}</td><td>${num(`tools.${i}.y`,t.y)}</td><td>${num(`tools.${i}.z`,t.z)}</td><td>${num(`tools.${i}.r`,t.r,' min="0" max="300"')}</td><td><button class="btn ib" data-sa="tdel" data-i="${i}"${dis}>✕</button></td></tr>`).join('')}</tbody></table>
  <div class="row"><button class="btn" data-sa="tadd"${dis}${c.tools.length>=2?' disabled':''}>Añadir herramienta</button><label class="f" style="flex:1"><span>Copiar TCP en la última herramienta</span><select data-sa2="tcopy"${dis}${c.tools.length?'':' disabled'}><option value="">—</option><option value="fl">Brida de la herramienta</option><option value="tcp">TCP (Z ${Math.round(S.tcpZ*1000)} mm)</option></select></label></div>
  <p class="mut">Posición en mm respecto a la brida; radio de 0 a 300 mm. Ningún punto de la esfera puede cruzar un plano de seguridad.</p>`;
 if(im==='tdir'){const t=c.tdir;b=`<div class="seg modes">${['dis','n','r','nr'].map(k=>`<label><input type="radio" name="tdm" data-sf="tdir.mode" value="${k}"${t.mode===k?' checked':''}> ${MODEL[k]}</label>`).join('')}</div>
  <h3>Propiedades del límite</h3><label class="f"><span>Centro del cono</span><select data-sf="tdir.feat"><option value="undef"${t.feat==='undef'?' selected':''}>Indefinido</option><option value="base"${t.feat==='base'?' selected':''}>Base (Z hacia arriba)</option><option value="basei"${t.feat==='basei'?' selected':''}>Base girada 180° (Z hacia abajo)</option></select></label><div class="tg"><span>Ángulo del cono</span>${num('tdir.ang',t.ang,' min="0" max="180"')}<span>°</span></div>
  <h3>Propiedades de la herramienta</h3><div class="tg"><span>Inclinación</span>${num('tdir.tilt',t.tilt,' min="-180" max="180"')}<span>°</span><span>Giro</span>${num('tdir.pan',t.pan,' min="-180" max="180"')}<span>°</span></div>
  <p class="mut">Por defecto la herramienta apunta como el eje Z de la brida. La inclinación gira ese eje hacia X de la brida y el giro lo rota alrededor del Z original.</p>`}
 if(im==='sio')b=`<h3>Señales de entrada</h3><table class="jlt"><tbody>${[0,1,2,3].map(i=>`<tr><td>config_in[${2*i}], config_in[${2*i+1}]</td><td><select data-sf="sin.${i}">${Object.entries(SINF).map(([a,l])=>`<option value="${a}"${c.sin[i]===a?' selected':''}${(a==='asg'||a==='asgr')&&!c.tp3?' disabled':''}>${l}</option>`).join('')}</select></td></tr>`).join('')}</tbody></table>
  <h3>Señales de salida</h3><table class="jlt"><tbody>${[0,1,2,3].map(i=>`<tr><td>config_out[${2*i}], config_out[${2*i+1}]</td><td><select data-sf="sout.${i}">${Object.entries(SOUTF).map(([a,l])=>`<option value="${a}"${c.sout[i]===a?' selected':''}>${l}</option>`).join('')}</select></td><td><label class="chk"><input type="checkbox" data-sf="ossd.${i}"${c.ossd[i]?' checked':''}${c.sout[i]==='none'?' disabled':''}> OSSD</label></td></tr>`).join('')}</tbody></table>
  <p class="mut">Las E/S de seguridad son dobles: la parada actúa en cuanto un canal está a nivel bajo; Modo de funcionamiento y 3PE actúan con los dos a nivel alto. En el simulador funcionan Parada de emergencia, Parada de protección, Reinicio de protección, Reducido, Modo de funcionamiento y 3PE, y todas las salidas. Puedes activarlas desde E/S o con los pulsadores del cableado.</p>`;
 if(im==='shw')b=`<label class="chk"><input type="checkbox" data-sf="tp"${c.tp?' checked':''}> Consola de programación conectada</label><label class="chk"><input type="checkbox" data-sf="tp3"${c.tp3?' checked':''}> Consola con dispositivo de habilitación de 3 posiciones (3PE)</label><label class="f"><span>Interfaz de máquina de inyección</span><select disabled><option>Ninguna</option></select></label><p class="mut">Sin consola hay que definir otra fuente de parada de emergencia. Con 3PE, en modo Manual hay que mantener el pulsador a media presión para mover el robot.</p>`;
 if(im==='psafe')b=`<label class="chk"><input type="checkbox" disabled> Activar PROFIsafe</label><p class="mut">PROFIsafe es la versión de seguridad de PROFINET: un PLC de seguridad envía las paradas y el modo de funcionamiento al robot. El simulador no lo implementa; el enlace con PLCSIM (Instalación > Bus de campo) es PROFINET normal, sin funciones de seguridad.</p>`;
 if(im==='s3p')b=`<label class="chk"><input type="checkbox" data-sf="tp3"${c.tp3?' checked':''}> Usar un dispositivo de habilitación de 3 posiciones</label><p>En modo Manual el robot solo se mueve con el pulsador de 3 posiciones a media presión. Si lo sueltas o lo aprietas a fondo, el robot se detiene.</p><p class="mut">Para un dispositivo externo asigna «Dispositivo de habilitación de 3 posiciones» a una entrada en Seguridad > E/S. Con la consola estándar se usa el botón de la propia consola.</p>`;
 if(im==='shome')b=`<p>${c.home?'Posición de inicio seguro: '+c.home.map(v=>v.toFixed(1)+'°').join(', '):'Sin definir.'}</p>${c.home&&S.home&&c.home.some((v,i)=>Math.abs(v-S.home[i]*r2d)>0.05)?'<p class="warn">⚠ La posición de inicio segura no está sincronizada con la posición Home.</p>':''}<div class="row"><button class="btn" data-sa="homeSync"${dis}>Sincronizar desde Home</button><button class="btn" data-sa="homeDel"${dis}${c.home?'':' disabled'}>Borrar</button><button class="btn" data-sa="homeGo"${c.home?'':' disabled'}>Mover aquí</button></div><p class="mut">Copia la posición de Instalación > General > Inicio. La salida «Inicio seguro» se activa cuando el robot está parado en esta posición (o en un múltiplo de 360°).</p>`;
 return`<h2>${T}</h2><fieldset class="sfs"${dis}>${b}</fieldset>`+lock}
$('#icont').addEventListener('change',e=>{const t=e.target;if(t.dataset.sa2==='tcopy'&&SAFU){const tl=SAFU.c.tools.at(-1);if(tl){if(t.value==='fl')Object.assign(tl,{x:0,y:0,z:0});if(t.value==='tcp')Object.assign(tl,{x:0,y:0,z:Math.round(S.tcpZ*1000)})}renderInst();return}
 const k=t.dataset.sf;if(!k||!SAFU||SAFU.r!==UIR)return;const p=k.split('.');let o=SAFU.c;for(let i=0;i<p.length-1;i++)o=o[p[i]];
 o[p.at(-1)]=t.type==='checkbox'?t.checked:(t.type==='number'||t.type==='range')?+t.value:t.value;renderInst()});
async function applySafety(me){const c=SAFU.c;for(let i=0;i<6;i++)if(c.jminN[i]>=c.jmaxN[i]||c.jminR[i]>=c.jmaxR[i]){popup('Seguridad',`Rango de ${JN[i]}: el mínimo debe ser menor que el máximo.`,'err',true);return}
 $('#mT').textContent='Aplicar configuración de seguridad';$('#mB').innerHTML='<p>El robot se reinicia con la nueva configuración. También puedes deshacer los cambios.</p>';$('#mA').innerHTML='<button class="btn pri" data-m="1">Aplicar y reiniciar</button><button class="btn" data-m="rv">Revertir cambios</button><button class="btn" data-m="0">Cancelar</button>';$('#modal').hidden=false;mOwn=me;
 const r=await new Promise(res=>{mRes=res;$('#mA [data-m="rv"]').onclick=()=>{SAFU.c=JSON.parse(JSON.stringify(safCur()));closePopup(false);renderInst();log('Cambios de seguridad revertidos')}});activate(me);if(!r)return;
 const L=limVals(c,false),rows=[['Velocidad de la herramienta',(L.ts/1000).toFixed(2)+' m/s'],['Fuerza de la herramienta',L.tf+' N'],['Potencia',L.pw+' W'],['Momento',L.mo+' kg·m/s'],['Tiempo de parada',(L.st/1000).toFixed(2)+' s'],['Distancia de parada',(L.sd/1000).toFixed(2)+' m'],...JN.map((n,i)=>[n+' (posición)',i===5&&c.w3free?'sin restricción':`${(c.jminN[i]*d2r).toFixed(3)} … ${(c.jmaxN[i]*d2r).toFixed(3)} rad`]),...c.planes.map(P=>['Plano '+P.name,`${MODEL[P.mode]}, ${P.feat==='base'?'z = '+(P.off/1000).toFixed(3)+' m':'indefinido'}`]),['Dirección de la herramienta',c.tdir.feat==='undef'||c.tdir.mode==='dis'?'desactivada':`${MODEL[c.tdir.mode]}, ${(c.tdir.ang*d2r).toFixed(3)} rad`]];
 $('#mT').textContent='Confirmar configuración de seguridad';$('#mB').innerHTML=`<p>Revisa la configuración (en unidades SI). Nueva suma de control: <b>${sumOf(c)}</b>.</p><table class="jlt"><tbody>${rows.map(([a,b])=>`<tr><td>${a}</td><td class="n">${b}</td></tr>`).join('')}</tbody></table>`;
 $('#mA').innerHTML='<button class="btn pri" data-m="1">Confirmar configuración de seguridad</button><button class="btn" data-m="0">Cancelar</button>';$('#modal').hidden=false;mOwn=me;if(!await new Promise(res=>{mRes=res}))return;activate(me);
 S.inst.saf=c;SAFU=null;save();setPw('off');S.recov=false;log('Configuración de seguridad aplicada. Suma de control '+sumOf(c)+'. Robot reiniciado: vuelve a inicializarlo.','o');renderInst()}
$('#icont').addEventListener('keydown',e=>{if(e.key==='Enter'&&e.target.id==='sPw'){const b=$('[data-sa="unlock"]');b&&b.click()}});
$('#icont').addEventListener('click',async e=>{const ps=e.target.closest('[data-ps]');if(ps&&SAFU&&!e.target.closest('button')){SAFU.sel=+ps.dataset.ps;renderInst();return}
 const b=e.target.closest('[data-sa]');if(!b)return;const a=b.dataset.sa,me=UIR;
 if(a==='unlock'){if(!PWD.saf){const p=await promptPw('Contraseña de seguridad','No hay contraseña de seguridad. Tienes que crear una para desbloquear la configuración.',true);activate(me);if(!p)return;if(!p.a||p.a!==p.b){popup('Contraseña','Las contraseñas no coinciden o están vacías.','err',true);return}PWD.saf=p.a;savePwd();log('Contraseña de seguridad creada')}
  else{const f=$('#sPw'),v=f?f.value:'';let pa=v;if(!v){const p=await promptPw('Seguridad','Introduce la contraseña de seguridad.');activate(me);if(!p)return;pa=p.a}if(pa!==PWD.saf){popup('Contraseña','Contraseña de seguridad incorrecta.','err',true);return}}
  SAFU={r:me,c:JSON.parse(JSON.stringify(safCur())),sel:0};if(S.pw!=='off'){setPw('off');log('Seguridad desbloqueada: el robot se apaga mientras cambias la configuración','w')}renderInst();return}
 if(a==='lock'){SAFU=null;log('Seguridad bloqueada sin aplicar cambios');renderInst();return}
 if(a==='pshow'){const i=+b.dataset.i;if(SAFU&&SAFU.r===me)SAFU.c.planes[i].show=!SAFU.c.planes[i].show;else{const C=S.inst.saf;if(C&&C.planes[i]){C.planes[i].show=!C.planes[i].show;save()}}renderInst();return}
 if(!SAFU||SAFU.r!==me){if(a==='homeGo'){const h=safCur().home;if(h)manual(()=>moveJ(h.map(v=>v*d2r),60,80))}return}
 const c=SAFU.c;
 if(a==='padd'&&c.planes.length<8){let n=1;while(c.planes.some(p=>p.name==='Plano_'+n))n++;c.planes.push({name:'Plano_'+n,feat:'base',off:0,side:'down',mode:'n',elbow:true,flange:true,show:true});SAFU.sel=c.planes.length-1}
 if(a==='pdel')c.planes.splice(+b.dataset.i,1);
 if(a==='tadd'&&c.tools.length<2)c.tools.push({name:'Tool_'+(c.tools.length+2),x:0,y:0,z:Math.round(S.tcpZ*1000),r:40});
 if(a==='tdel')c.tools.splice(+b.dataset.i,1);
 if(a==='homeDel')c.home=null;
 if(a==='homeSync')c.home=(S.home||HOME).map(v=>+(v*r2d).toFixed(2));
 if(a==='homeGo'){if(c.home)manual(()=>moveJ(c.home.map(v=>v*d2r),60,80));return}
 if(a==='apply'){await applySafety(me);return}
 renderInst()});
document.addEventListener('click',e=>{if(!SAFU)return;const t=e.target.closest('.tt button[data-page],#imenu [data-im]');if(!t)return;if(t.dataset.page&&t.dataset.page!=='install'||t.dataset.im&&!SAF_IM.includes(t.dataset.im)){SAFU=null;log('Has salido de Seguridad: configuración bloqueada sin aplicar cambios','w')}},true);
/* E/S de seguridad en cada ciclo */
function safIO(){for(const r of ROBOTS)withRobot(r,()=>{const C0=S.inst.saf;if(!C0)return;const C=Object.assign(SAFD(),C0);const at=i=>C.sin[i];
 const es=C.sin.includes('estop')&&sioLow('estop');if(es&&!S.estop){S.estop=true;if(S.running)stopRun();S.jog=S.jj=null;if(S.pw==='on'){S.pw='idle';S.power=false}log('Parada de emergencia (entrada de seguridad)','v')}else if(!es&&S.estop){S.estop=false;log('Parada de emergencia liberada: libera los frenos para continuar')}
 const sg=C.sin.includes('sg')&&sioLow('sg');if(sg&&!S.sgStop){S.sgStop=true;S.sgLatch=true;if(S.running&&!S.paused){S.paused=true;S.sgPause=true}S.jog=S.jj=null;log('Parada de protección (entrada de seguridad)','v')}
 if(!sg&&S.sgStop){const needR=C.sin.includes('sgr');const rh=needR&&sioHigh('sgr');if(!needR||(rh&&!S.sgrPrev)){S.sgStop=false;if(S.sgPause&&S.running){S.paused=false;log('Parada de protección restablecida: el programa continúa')}else log('Parada de protección restablecida');S.sgPause=false}}
 if(C.sin.includes('sgr'))S.sgrPrev=sioHigh('sgr');
 if(C.sin.includes('opm'))S.manual=sioHigh('opm');
 const moving=!!(mo||S.jog||S.jj||(FD.drag&&r===UIR)),red=isRed(),home=C.home&&!moving&&C.home.every((v,i)=>{const d=((S.q[i]*r2d-v)%360+540)%360-180;return Math.abs(d)<1.7});
 C.sout.forEach((f,i)=>{if(f==='none')return;const v=f==='sys'?!S.estop:f==='mov'?!moving:f==='nst'?!!(S.estop||S.sgStop):f==='red'?!red:f==='nred'?red:f==='home'?!!home:false;S.CO[2*i]=v;S.CO[2*i+1]=v})})}
/* ---------- archivos: programa e instalación ---------- */
let INSTS={};try{INSTS=JSON.parse(localStorage.getItem('ur3sim.insts'))||{}}catch{}
const saveInsts=()=>{try{localStorage.setItem('ur3sim.insts',JSON.stringify(INSTS))}catch{}};
const instData=()=>JSON.parse(JSON.stringify({tcpZ:S.tcpZ,grip:S.grip,tilt:S.tilt,payload:S.payload,home:S.home,ivars:S.ivars,inst:S.inst}));
function fmenu(btn,items){const m=$('#fmenu');m.innerHTML=items.map(([l],i)=>`<button data-fi="${i}" role="menuitem">${l}</button>`).join('');const r=btn.getBoundingClientRect();m.style.left=Math.min(innerWidth-220,r.left)+'px';m.hidden=false;m.onclick=e=>{const b=e.target.closest('[data-fi]');if(!b)return;m.hidden=true;items[+b.dataset.fi][1]()}}
document.addEventListener('click',e=>{const m=$('#fmenu');if(!m.hidden&&!e.target.closest('#fmenu,#fNew,#fOpen,#fSave'))m.hidden=true});
function promptName(title,def,lb='Nombre del archivo',ok='Guardar',wp=false){$('#mT').textContent=title;$('#mB').innerHTML=`<label class="f"><span>${lb}</span><input type="text" id="fnIn" value="${esc(def)}" maxlength="40"></label>`;$('#mA').innerHTML=`<button class="btn pri" data-m="1">${ok}</button><button class="btn" data-m="0">Cancelar</button>`;$('#modal').hidden=false;mOwn=CUR;setTimeout(()=>{const i=$('#fnIn');i&&i.select()},30);return new Promise(r=>{mRes=v=>{const s=(($('#fnIn')||{}).value||'').trim().replace(/[^\w\-]/g,'_');const w=(($('#fnIn')||{}).value||'').trim().replace(/[^\p{L}\p{N}_]/gu,'_');r(v&&(wp?w:s)?(wp?w:s):null)}})}
async function loadInstDlg(){const me=UIR,names=Object.keys(INSTS);$('#mT').textContent='Cargar instalación del robot';$('#mB').innerHTML=names.length?`<div class="flist">${names.map(n=>`<button class="btn" data-m="i:${esc(n)}">${esc(n)}</button>`).join('')}</div>`:'<p class="mut">No hay instalaciones guardadas en este navegador.</p>';$('#mA').innerHTML='<button class="btn" data-m="0">Cancelar</button>';$('#modal').hidden=false;mOwn=me;
 const v=await new Promise(r=>{mRes=r;$$('#mB [data-m]').forEach(b=>b.onclick=()=>{const n=b.dataset.m.slice(2);mRes=null;$('#modal').hidden=true;r(n)})});activate(me);if(typeof v!=='string')return;const d=INSTS[v];if(!d)return;
 if(!await confirmBox('Configuración de seguridad',`La instalación «${v}» tiene la suma de control ${sumOf(Object.assign(SAFD(),d.inst.saf||{}))}. El robot se reinicia para aplicarla.`,'Aplicar y reiniciar'))return;activate(me);
 S.tcpZ=d.tcpZ;S.grip=d.grip;setTilt(d.tilt||0);S.payload=d.payload;S.home=d.home;S.ivars=d.ivars||[];S.inst=d.inst||{};S.inst.name=v;setPw('off');setQ(S.q,false);save();renderInst();renderTree();log(`Instalación «${v}» cargada`,'o')}
async function newInst(){const me=UIR;if(S.running)return;if(!await confirmBox('Nueva instalación','Se crea una instalación con los valores por defecto (TCP, carga, variables y seguridad). Confirma la configuración de seguridad por defecto: el robot se reinicia.','Confirmar configuración de seguridad'))return;activate(me);
 S.tcpZ=S.grip?0.15:CAM_Z;S.payload=0.3;S.home=null;S.ivars=[];S.inst={name:'sin_nombre'};setPw('off');setQ(S.q,false);save();renderInst();log('Nueva instalación creada')}
async function saveInstAs(){const me=UIR,n=await promptName('Guardar instalación como',S.inst.name||instName());activate(me);if(!n)return;S.inst.name=n;INSTS[n]=instData();saveInsts();save();log(`Instalación guardada como «${n}»`,'o')}
const oldNew=$('#fNew').onclick,oldOpen=$('#fOpen').onclick,oldSave=$('#fSave').onclick;
$('#fNew').onclick=e=>fmenu(e.currentTarget,[['Programa',()=>oldNew()],['Instalación',newInst]]);
$('#fOpen').onclick=e=>fmenu(e.currentTarget,[['Programa',()=>oldOpen()],['Instalación',loadInstDlg],['Importar programa de UR (.urp)…',importURP]]);
$('#fSave').onclick=e=>fmenu(e.currentTarget,[['Guardar todo',()=>{const n=S.inst.name||instName();INSTS[n]=instData();saveInsts();oldSave()}],['Guardar programa como…',async()=>{const me=UIR,n=await promptName('Guardar programa como',root.name);activate(me);if(!n)return;root.name=n;renderTree();oldSave()}],['Guardar instalación como…',saveInstAs],['Exportar para el robot UR (.urp / .script)…',exportUR]]);
/* ---------- primeros pasos (como al arrancar PolyScope) ---------- */
function gsDlg(){try{if(localStorage.getItem('ur3sim.nogs'))return}catch{}if(!$('#modal').hidden)return;
 $('#mT').textContent='Primeros pasos';$('#mB').innerHTML=`<div class="gs"><h3>¿Qué quieres hacer primero?</h3><button class="btn" data-gs="run">EJECUTAR UN PROGRAMA</button><button class="btn" data-gs="program">PROGRAMAR EL ROBOT</button><button class="btn" data-gs="install">CONFIGURAR LA INSTALACIÓN DEL ROBOT</button><label class="chk"><input type="checkbox" id="gsNo"> No volver a mostrar este mensaje</label></div>`;
 $('#mA').innerHTML='<button class="btn" data-m="0" id="gsClose">Cerrar</button>';$('#modal').hidden=false;mOwn=CUR;
 new Promise(r=>{mRes=r});$('#gsClose').addEventListener('click',()=>{try{if($('#gsNo').checked)localStorage.setItem('ur3sim.nogs','1')}catch{}},true);
 $$('#mB [data-gs]').forEach(b=>b.onclick=()=>{const no=$('#gsNo').checked;try{if(no)localStorage.setItem('ur3sim.nogs','1')}catch{}closePopup(false);const t=$(`.tt button[data-page="${b.dataset.gs}"]`);t&&t.click()})}
/* ---------- menú ---------- */
const bm=$('#bmenu');$('#burger').onclick=e=>{e.stopPropagation();bm.hidden=!bm.hidden;$('#burger').setAttribute('aria-expanded',!bm.hidden)};document.addEventListener('click',e=>{if(!bm.hidden&&!e.target.closest('#bmenu'))bm.hidden=true});
bm.addEventListener('click',async e=>{const b=e.target.closest('[data-bm]');if(!b)return;bm.hidden=true;const a=b.dataset.bm;
 if(a==='help'){$('#modal').classList.add('wide');popup('Ayuda','1) Pulsa el botón redondo de abajo a la izquierda: ENCENDER (Inactivo) e INICIAR (Normal). 2) En Programa añade nodos y fija los puntos de paso desde Mover. 3) Pulsa Ejecutar: si el robot no está en la posición inicial, mantén pulsado «Mover robot a». En modo Manual, ▶ también permite ejecutar desde el nodo seleccionado. En Instalación > Seguridad se desbloquea con contraseña, se cambia y se aplica; la suma de control de arriba cambia con cada configuración aplicada.','msg',true)}
 if(a==='about')openAbout('gen');if(a==='settings')openSettings('pref');
 if(a==='shutdown'){if(!await confirmBox('Apagar robot','Se paran los programas y se apagan todos los brazos.','Apagar'))return;for(const r of ROBOTS)withRobot(r,()=>setPw('off'));activate(UIR);log('Robot apagado desde el menú')}});
function openAbout(tab){const T={gen:'General',ver:'Versión',leg:'Legal'};const c=tab==='gen'?`<table><tbody><tr><td>Software</td><td>5.21 (simulado)</td></tr><tr><td>Brazos</td><td>${ROBOTS.length}</td></tr><tr><td>Número de serie</td><td>SIM-${String(1000+UIR.i).padStart(6,'0')}</td></tr><tr><td>Red</td><td>Sin conexión (puente PROFINET local: ${ROBOTS.map(r=>8765+r.i).join(', ')})</td></tr></tbody></table>`:tab==='ver'?'<p>Interfaz de consola simulada según el manual de usuario del software 5.21. Modelo cinemático de un brazo de 6 ejes y 500 mm de alcance, Wrist Camera y pinza de 2 dedos simplificada.</p>':'<p>Simulador didáctico. No es software del fabricante del robot y no sustituye a la consola real ni a la formación de seguridad. Usa three.js (licencia MIT).</p>';
 $('#mT').textContent='Acerca de';$('#modal').classList.add('wide');$('#mB').innerHTML=`<div class="setw"><nav>${Object.entries(T).map(([k,l])=>`<button data-ab="${k}" aria-selected="${k===tab}">${l}</button>`).join('')}</nav><div>${c}</div></div>`;$('#mA').innerHTML='<button class="btn pri" data-m="0">Cerrar</button>';$('#modal').hidden=false;mOwn=CUR;if(!mRes)new Promise(r=>{mRes=r})}
function openSettings(tab){const T={pref:'Preferencias',pwm:'Contraseña · Modo',pws:'Contraseña · Seguridad',sys:'Sistema'};let c='';
 if(tab==='pref')c=`<label class="f"><span>Idioma</span><select id="prefLang">${Object.entries(I18N.LN).map(([k,v])=>`<option value="${k}"${I18N.lang===k?' selected':''}>${v}</option>`).join('')}</select></label><label class="f"><span>Unidades</span><select disabled><option>Métricas (mm, kg, °)</option></select></label><p class="mut">El idioma también se cambia con el selector de la barra superior. Los nombres que pones tú (programa, puntos de paso, variables) no se traducen.</p>`;
 if(tab==='pwm'||tab==='pws'){const k=tab==='pwm'?'mode':'saf';c=`<h3>${tab==='pwm'?'Contraseña de modo':'Contraseña de seguridad'}</h3><p class="mut">${tab==='pwm'?'Se pide para pasar de Manual a Automático.':'Se pide para desbloquear la configuración de seguridad.'} Estado: ${PWD[k]?'definida':'sin definir'}.</p>${PWD[k]?'<label class="f"><span>Contraseña actual</span><input type="password" id="pwO" autocomplete="off"></label>':''}<label class="f"><span>Nueva contraseña</span><input type="password" id="pwN" autocomplete="off"></label><label class="f"><span>Confirmar nueva contraseña</span><input type="password" id="pwC" autocomplete="off"></label><div class="row"><button class="btn pri" data-pws="${k}">Aplicar</button></div><p class="mut">Se guardan solo en este navegador y sin cifrar: no uses contraseñas reales.</p>`}
 if(tab==='sys')c=`<table><tbody><tr><td>Control remoto</td><td>Desactivado</td></tr><tr><td>Puertos del puente PROFINET</td><td>${ROBOTS.map(r=>8765+r.i).join(', ')}</td></tr></tbody></table>`;
 $('#mT').textContent='Ajustes';$('#modal').classList.add('wide');$('#mB').innerHTML=`<div class="setw"><nav>${Object.entries(T).map(([k,l])=>`<button data-st="${k}" aria-selected="${k===tab}">${l}</button>`).join('')}<span style="flex:1"></span><button data-m0="1">Salir</button></nav><div>${c}</div></div>`;$('#mA').innerHTML='';$('#modal').hidden=false;mOwn=CUR;if(!mRes)new Promise(r=>{mRes=r})}
$('#mB').addEventListener('click',e=>{const ab=e.target.closest('[data-ab]');if(ab){openAbout(ab.dataset.ab);return}if(e.target.closest('[data-m0]')){closePopup(false);return}const t=e.target.closest('[data-st]');if(t){openSettings(t.dataset.st);return}
 const p=e.target.closest('[data-pws]');if(p){const k=p.dataset.pws,o=$('#pwO'),n=$('#pwN').value,c2=$('#pwC').value,msg=$('#mB .row');if(o&&o.value!==PWD[k]){msg.insertAdjacentHTML('beforeend','<span class="warn">Contraseña actual incorrecta</span>');return}if(n!==c2){msg.insertAdjacentHTML('beforeend','<span class="warn">Las contraseñas no coinciden</span>');return}if(n)PWD[k]=n;else delete PWD[k];savePwd();log(n?'Contraseña cambiada':'Contraseña quitada');openSettings(k==='mode'?'pwm':'pws')}});
/* ---------- cabecera, Ejecutar y barra inferior ---------- */
let descOn=true;
function uiX(){$('#iname').textContent=instName();const om=$('#opMode');om.classList.toggle('man',!!S.manual);$('#opModeL').textContent=S.manual?'Manual':'Automático';const sm=sumOf(safCur()),sb=$('#safSumT');if(sb.dataset.s!==sm){sb.dataset.s=sm;sb.innerHTML=sm.slice(0,4)+'<br>'+sm.slice(4)}
 const rp=$('#rPlayL');rp.textContent=!S.running?'Ejecutar':S.paused?'Reanudar':'Pausa';$('#rPlayI').innerHTML=S.running&&!S.paused?'<path d="M6 4h4v16H6zM14 4h4v16h-4z"/>':'<path d="M7 4l13 8-13 8z"/>';$('#rStop').disabled=!S.running;updPw();spdLbl();
 const C=safCur(),sk=sumOf(C)+(isRed()?'r':'');if(sk!==lastJB){lastJB=sk;const red=isRed();JN.forEach((_,i)=>{const b=$('#jm'+i).parentElement;if(i===5&&C.w3free||!S.inst.saf){b.style.background='';return}const lo=((red?C.jminR[i]:C.jminN[i])+360)/7.2,hi=((red?C.jmaxR[i]:C.jmaxN[i])+360)/7.2;b.style.background=`linear-gradient(90deg,#f3b4b4 0 ${lo}%,transparent ${lo}% ${hi}%,#f3b4b4 ${hi}% 100%)`})}
 if(!$('#fdP').hidden){const near=sing(S.q).length||S.q.some((q,i)=>{if(i===5&&C.w3free)return false;const d=q*r2d;return d-C.jminN[i]<10||C.jmaxN[i]-d<10});$('#fdLed').classList.toggle('w',!!near||!!S.warn);if(!FD.drag)$('#fdSt').textContent=near?'Cerca de un límite articular o de una singularidad: el brazo pesa más':S.warn||'Listo'}
 drawSafety()}
let lastJB='';
function varRowsRun(){const only=$('#favOnly').checked,meta={};root.vars.forEach(v=>meta[v.name]={d:v.desc||'',f:!!v.fav});S.ivars.forEach(v=>meta[v.name]={d:v.desc||'',f:!!v.fav});
 const rows=Object.entries(V).filter(([k])=>meta[k]).map(([k,v])=>[k,fmtV(v),meta[k].d,meta[k].f]).concat(root.vars.concat(S.ivars).filter(v=>!(v.name in V)).map(v=>[v.name,'—',v.desc||'',!!v.fav]));
 return rows.filter(r=>!only||r[3]).map(([k,v,d,f])=>`<tr><td>${f?'<span class="favm" title="Favorita">★</span> ':''}${esc(k)}</td><td class="n">${esc(v)}</td><td class="d">${descOn?esc(d):''}</td></tr>`).join('')||`<tr><td colspan="3" class="mut">${only?'No hay variables favoritas. Se marcan en Programa > Configuración de variables o en Instalación > Variables.':'No hay variables. Se muestran al ejecutar el programa.'}</td></tr>`}
$('#favOnly').onchange=()=>{lastBadge=''};$('#descT').onclick=()=>{descOn=!descOn;$('#descT').textContent=descOn?'«':'»';$('#descT').setAttribute('aria-label',descOn?'Contraer descripción':'Expandir descripción');lastBadge=''};
$('#runLoad').onclick=()=>oldOpen();$('#rPlay').onclick=()=>{if(!S.running||S.paused)run(false);else S.paused=true};$('#rStop').onclick=stopRun;
/* Ejecutar desde la selección (modo Manual) */
function pathTo(id){const p=[];const w=L=>{for(const n of L){p.push(n);if(n.id===id)return true;if(n.kids&&w(n.kids))return true;p.pop()}return false};return w(root.kids)?p:null}
async function execFrom(L,path,d){const n=path[d],i=L.indexOf(n);if(d<path.length-1&&['folder','loop','if','elif','else','sub'].includes(n.t)){await execFrom(n.kids,path,d+1);if(n.t==='sub'&&d===0)return;await execList(L.slice(i+1).filter(x=>x.t!=='elif'&&x.t!=='else'),{})}else await execList(L.slice(i),{})}
function playSel(){const id=+String(sel).slice(1),p=String(sel)[0]==='n'&&pathTo(id);if(!p){popup('Ejecutar desde la selección','Selecciona un nodo del árbol del programa.','msg',true);return}if(p.some(n=>n.t==='thread')){popup('Ejecutar desde la selección','No se puede empezar dentro de un hilo: los hilos siempre empiezan desde el principio.','err',true);return}
 let k=p.length;for(let j=0;j<p.length-1;j++)if(!['folder','loop','if','elif','else','sub'].includes(p[j].t)){k=j+1;break}run(false,p.slice(0,k))}
const pmenu=$('#pmenu');
$('#play').addEventListener('click',e=>{if(!S.manual||S.running)return;e.stopImmediatePropagation();const r=$('#play').getBoundingClientRect();pmenu.style.left=(r.left-60)+'px';pmenu.hidden=!pmenu.hidden},true);
pmenu.addEventListener('click',e=>{const b=e.target.closest('[data-pm]');if(!b)return;pmenu.hidden=true;if(b.dataset.pm==='all')run(false);else playSel()});
document.addEventListener('click',e=>{if(!pmenu.hidden&&!e.target.closest('#pmenu,#play'))pmenu.hidden=true});
/* Mover robot a posición */
function firstQ(){let q=null;const w=n=>{if(q||n.off)return;if(n.t==='wp'){if(n.wt==='fixed'&&n.q)q=n.q;return}if(['sub','thread','event','cam','pallet','pal','comment','if','switch'].includes(n.t))return;(n.kids||[]).forEach(w)};if(root.preOn&&root.pre)w(root.pre);root.kids.forEach(w);return q}
function moveIntoPos(qt,lbl='Mover robot a'){if(!qt)return Promise.resolve(true);const q0=S.q.slice(),D0=Math.max(...qt.map((x,i)=>Math.abs(x-q0[i])));if(D0<0.002)return Promise.resolve(true);const me=CUR;
 $('#mT').textContent=(ROBOTS.length>1?me.name+' · ':'')+'Mover robot a posición';$('#modal').classList.add('wide');
 $('#mB').innerHTML=`<p>Mantén pulsado <b>${lbl}</b> para llevar el brazo a la posición de inicio. La animación (sombra azul en la vista 3D) muestra el movimiento: compárala con el robot real para que no choque con nada. Si sueltas el botón, el brazo se para.</p><div class="mrp"><button class="btn pri" id="autoMv">${lbl}</button><div class="mrb"><i id="mrBar"></i></div><span class="mut" id="mrSt">0 %</span></div>`;
 $('#mA').innerHTML='<button class="btn" id="mrMan">Manual</button><button class="btn" data-m="0">Cancelar</button>';$('#modal').hidden=false;mOwn=me;
 const pr=new Promise(r=>{mRes=r});let hold=false,tl=performance.now();const b=$('#autoMv');
 const on=e=>{e.preventDefault();hold=true;b.classList.add('on');try{b.setPointerCapture(e.pointerId)}catch{}},off=()=>{hold=false;b.classList.remove('on')};
 b.addEventListener('pointerdown',on);['pointerup','pointercancel','lostpointercapture'].forEach(t=>b.addEventListener(t,off));
 $('#mrMan').onclick=()=>{closePopup(false);goPage('move');log('Mueve el robot desde la pestaña Mover (flechas o posición de la herramienta y de las articulaciones)')};
 const tick=now=>{if($('#modal').hidden||!$('#autoMv'))return;const dt=Math.min(0.05,(now-tl)/1000);tl=now;
  if(hold){activate(me);if(!S.power||spdF()<=0){off();$('#mrSt').textContent='El robot no puede moverse ('+stLbl()+')'}else{const rem=Math.max(...qt.map((x,i)=>Math.abs(x-S.q[i])));const st=40*d2r*Math.max(0.1,spdF())*dt;
   if(rem<=st){setQ(qt.slice(),false);$('#mrBar').style.width='100%';closePopup(true);log('Robot en posición');return}
   const k=st/rem,q=S.q.map((x,i)=>x+(qt[i]-x)*k),c=check(q);if(c.col||(c.saf&&safW(S.q,q))){off();$('#mrSt').textContent='Bloqueado: '+(c.col?'colisión con la mesa':c.saf)+'. Usa Manual.'}else{setQ(q,false);const pc=Math.round((1-rem/D0)*100);$('#mrBar').style.width=pc+'%';$('#mrSt').textContent=pc+' %'}}}
  requestAnimationFrame(tick)};requestAnimationFrame(tick);
 return pr.then(v=>{activate(me);return!!v})}
$('#home').onclick=()=>{if(S.running||mo)return;if(!S.power){cantProceed();return}moveIntoPos(S.home||HOME,'Auto')};
/* editor de pose */
const ROTU=[['rv','Vector de rotación [rad]'],['rvd','Vector de rotación [°]'],['rpy','RPY [rad]'],['rpyd','RPY [°]']];let PE=null;
function rotOut(T,u){if(u.startsWith('rv')){const r=K.rvShow(K.q2rv(K.m2q(T)));return u==='rvd'?r.map(x=>x*r2d):r}const b=Math.asin(Math.max(-1,Math.min(1,-T[8]))),a=Math.atan2(T[4],T[0]),g=Math.atan2(T[9],T[10]),r=[g,b,a];return u==='rpyd'?r.map(x=>x*r2d):r}
function rotIn(v,u){if(u.startsWith('rv'))return K.rv2q(u==='rvd'?v.map(x=>x*d2r):v);const[g,b,a]=u==='rpyd'?v.map(x=>x*d2r):v,ca=Math.cos(a),sa=Math.sin(a),cb=Math.cos(b),sb=Math.sin(b),cg=Math.cos(g),sg=Math.sin(g);
 return K.m2q([ca*cb,ca*sb*sg-sa*cg,ca*sb*cg+sa*sg,0,sa*cb,sa*sb*sg+ca*cg,sa*sb*cg-ca*sg,0,-sb,cb*sg,cb*cg,0,0,0,0,1])}
function peRender(){const T=PE.T,r=rotOut(T,PE.u),v=[T[3]*1000,T[7]*1000,T[11]*1000,...r],deg=PE.u.endsWith('d');
 const fld2=(id,lab,val,st,un)=>`<div class="pef"><span>${lab}</span><button class="btn ib" data-pe="${id}" data-d="-${st}" aria-label="Restar">−</button><input type="number" id="${id}" value="${val}" step="${st}"><button class="btn ib" data-pe="${id}" data-d="${st}" aria-label="Sumar">+</button><span class="mut">${un}</span></div>`;
 $('#mB').innerHTML=`<p class="mut">Esta pantalla no mueve el brazo hasta que pulses OK. Si lo último que cambias es la posición de la herramienta, el brazo va con MoveL; si es una articulación, con MoveJ.</p><div class="pew"><div><h3>Posición de la herramienta <span class="mut">(Base, ${esc('TCP')})</span></h3>${['X','Y','Z'].map((l,i)=>fld2('pe'+i,l,v[i].toFixed(1),1,'mm')).join('')}
 <label class="f"><span>Orientación</span><select id="peU">${ROTU.map(([a,b])=>`<option value="${a}"${PE.u===a?' selected':''}>${b}</option>`).join('')}</select></label>${['RX','RY','RZ'].map((l,i)=>fld2('pe'+(i+3),PE.u.startsWith('rpy')?['R','P','Y'][i]:l,v[i+3].toFixed(deg?2:4),deg?1:0.01,deg?'°':'rad')).join('')}</div>
 <div><h3>Posiciones de las articulaciones</h3>${JN.map((n,i)=>fld2('pj'+i,n,(PE.q[i]*r2d).toFixed(2),1,'°')).join('')}</div></div><p class="warn" id="peMsg"></p>`;
 $('#peU').onchange=e=>{PE.u=e.target.value;peRender()}}
function openPoseEd(){if(S.running)return;const me=UIR;PE={q:S.q.slice(),T:FK.tool.slice(),u:S.inst.rotU==='rv_d'?'rvd':S.inst.rotU==='rpy'?'rpy':S.inst.rotU==='rpy_d'?'rpyd':'rv',last:null,me};$('#mT').textContent='Editor de pose';$('#modal').classList.add('wide');peRender();
 $('#mA').innerHTML='<button class="btn pri" data-m="1">OK</button><button class="btn" data-m="0">Cancelar</button>';$('#modal').hidden=false;mOwn=me;
 new Promise(r=>{mRes=r}).then(ok=>{activate(me);const P=PE;PE=null;if(!ok||!P.last)return;if(P.last==='j'){manual(()=>moveJ(P.q,60,80))}else manual(()=>moveL(P.T,0.25,1.2))})}
function peRead(src){const v=[0,1,2,3,4,5].map(i=>+$('#pe'+i).value);if(src==='j'){const q=[0,1,2,3,4,5].map(i=>Math.max(-360,Math.min(360,+$('#pj'+i).value||0))*d2r);PE.q=q;PE.T=K.fk(q,tcpM()).tool.slice();PE.last='j'}
 else{const T=K.q2m(rotIn(v.slice(3),PE.u),v.slice(0,3).map(x=>x/1000)),q=ikAny(T,[PE.q,S.q,READY]);PE.T=T;PE.last='t';if(q)PE.q=q;else{peRender();$('#peMsg').textContent='Esa pose no es alcanzable o choca con la mesa.';return}}peRender()}
$('#mB').addEventListener('click',e=>{const b=e.target.closest('[data-pe]');if(!b||!PE)return;const i=$('#'+b.dataset.pe);i.value=(+i.value+ +b.dataset.d).toFixed(4);peRead(b.dataset.pe[1]==='j'?'j':'t')});
$('#mB').addEventListener('change',e=>{if(!PE)return;const id=e.target.id||'';if(/^p[ej]\d$/.test(id))peRead(id[1]==='j'?'j':'t')});
$('#editPose').onclick=openPoseEd;$$('.tp input').forEach(i=>{i.readOnly=true;i.onclick=openPoseEd});
/* característica Vista */
function viewAx(){const m=new THREE.Matrix4().copy(RG.matrixWorld).invert(),r=new THREE.Vector3().setFromMatrixColumn(cam.matrixWorld,0).transformDirection(m),f=new THREE.Vector3().setFromMatrixColumn(cam.matrixWorld,2).transformDirection(m).negate(),u=new THREE.Vector3().setFromMatrixColumn(cam.matrixWorld,1).transformDirection(m);
 const nx=Math.hypot(r.x,r.y)||1,x=[r.x/nx,r.y/nx,0];let y=[f.x,f.y,0],ny=Math.hypot(f.x,f.y);if(ny<0.2){y=[u.x,u.y,0];ny=Math.hypot(u.x,u.y)||1}return[x,[y[0]/ny,y[1]/ny,0],[0,0,1]]}
/* planos de seguridad en 3D */
const stripeTex=(a,b)=>{const c=document.createElement('canvas');c.width=c.height=64;const g=c.getContext('2d');g.fillStyle=a;g.fillRect(0,0,64,64);g.fillStyle=b;for(let i=-64;i<64;i+=16){g.beginPath();g.moveTo(i,64);g.lineTo(i+8,64);g.lineTo(i+72,0);g.lineTo(i+64,0);g.fill()}const t=new THREE.CanvasTexture(c);t.wrapS=t.wrapT=THREE.RepeatWrapping;t.repeat.set(8,8);return t};
const PLM={n:null,trig:null,dis:null};
function drawSafety(){for(const r of ROBOTS){const G=r.v.RG;if(!G)continue;if(!G.userData.sp){G.userData.sp=new THREE.Group();G.add(G.userData.sp)}const sp=G.userData.sp,C=r===UIR?(SAFU&&SAFU.r===r?SAFU.c:safCur()):null;
 const want=C?C.planes.filter(P=>P.show&&P.feat==='base'):[];while(sp.children.length>want.length)sp.remove(sp.children.at(-1));
 want.forEach((P,i)=>{const kind=P.mode==='trig'?'trig':P.mode==='dis'?'dis':'n';if(!PLM[kind])PLM[kind]=new THREE.MeshBasicMaterial({map:kind==='n'?stripeTex('#f2d21b','#222'):kind==='trig'?stripeTex('#3a8ee6','#39b54a'):stripeTex('#aaa','#777'),transparent:true,opacity:0.3,side:THREE.DoubleSide,depthWrite:false});
  let m=sp.children[i];if(!m){m=new THREE.Mesh(new THREE.PlaneGeometry(0.9,0.9),PLM[kind]);sp.add(m)}m.material=PLM[kind];m.position.set(0.15,0,P.off/1000+0.0015);m.visible=!$('#pg-install').hidden||spheres(FK.F).some(s=>Math.abs(plDist(s.p,P))<100+s.r*1000)})}}
/* Freedrive */
const FD={mode:'all',drag:null};
function fdMode(m){FD.mode=m;$$('[data-fd]').forEach(b=>b.setAttribute('aria-pressed',b.dataset.fd===m));$('#fdZ').hidden=m==='plane';
 $('#fdPadL').innerHTML='<b>Freedrive</b>: mantén pulsado y arrastra<br><small>'+(m==='rot'?'↔ gira RY · ↕ gira RX (alrededor del TCP)':m==='plane'?'solo X e Y':'→ X · ↑ Y')+'</small>';$('#fdZL').textContent=m==='rot'?'RZ':'Z'}
$$('[data-fd]').forEach(b=>b.onclick=()=>fdMode(b.dataset.fd));
function cartMove(d,rot){const T=FK.tool,p=K.pos(T);const ax=S.frame==='base'?[[1,0,0],[0,1,0],[0,0,1]]:S.frame==='view'?viewAx():[0,1,2].map(k=>K.col(T,k));const v=[0,1,2].map(j=>d[0]*ax[0][j]+d[1]*ax[1][j]+d[2]*ax[2][j]);let Tn;
 if(!rot){Tn=T.slice();Tn[3]+=v[0];Tn[7]+=v[1];Tn[11]+=v[2]}else{const g=Math.hypot(...v);if(g<1e-9)return true;const h=Math.sin(g/2);Tn=K.q2m(K.qmul([Math.cos(g/2),v[0]/g*h,v[1]/g*h,v[2]/g*h],K.m2q(T)),p)}
 const r=K.ik(Tn,S.q,tcpM(),30);if(!r.ok||Math.max(...r.q.map((x,i)=>Math.abs(x-S.q[i])))>0.15){S.warn='Cerca de un límite de alcance o singularidad';return false}
 const c=check(r.q);if(c.col){S.warn='Bloqueado: colisión con la mesa';return false}if(c.saf&&safW(S.q,r.q)){S.warn='Límite de seguridad: '+c.saf;return false}S.warn='';setQ(r.q,false);return true}
function fdBind(el,z){el.addEventListener('pointerdown',e=>{e.preventDefault();if(S.running||mo)return;if(!S.power||spdF()<=0){cantProceed();return}FD.drag={x:e.clientX,y:e.clientY,z};el.classList.add('on');try{el.setPointerCapture(e.pointerId)}catch{}});
 el.addEventListener('pointermove',e=>{if(!FD.drag||FD.drag.z!==z)return;const dx=e.clientX-FD.drag.x,dy=e.clientY-FD.drag.y;FD.drag.x=e.clientX;FD.drag.y=e.clientY;if(!dx&&!dy)return;const m=FD.mode;let ok;
  if(m==='rot')ok=z?cartMove([0,0,-dy*0.006],true):cartMove([dy*0.006,dx*0.006,0],true);else ok=z?cartMove([0,0,-dy*0.0007],false):cartMove([dx*0.0007,-dy*0.0007,0],false);
  $('#fdLed').classList.toggle('w',!ok);$('#fdSt').textContent=ok?'Moviendo':S.warn});
 const end=()=>{if(FD.drag&&FD.drag.z===z){FD.drag=null;el.classList.remove('on')}};['pointerup','pointercancel','lostpointercapture'].forEach(t=>el.addEventListener(t,end))}
fdBind($('#fdPad'),false);fdBind($('#fdZ'),true);
/* vista */
$('#tgCone').onclick=e=>{S.cone=!S.cone;e.target.setAttribute('aria-pressed',S.cone)};$('#tgTrail').onclick=e=>{S.trail=!S.trail;trL.visible=S.trail;e.target.setAttribute('aria-pressed',S.trail);if(!S.trail)clearTrail()};
const orb={th:0.75,ph:1.1,r:1.55,tg:new THREE.Vector3(0.16,0.12,-0.05)};
const VIEWS={iso:[0.75,1.1,1.55],top:[0,0.001,1.5],front:[PI/2,1.35,1.4],side:[0,1.35,1.4]};
function applyCam(){const{th,ph,r,tg}=orb;cam.position.copy(cellW(new THREE.Vector3(tg.x+r*Math.sin(ph)*Math.sin(th),tg.y+r*Math.cos(ph),tg.z+r*Math.sin(ph)*Math.cos(th))));cam.lookAt(cellW(tg))}
$$('[data-view]').forEach(b=>b.onclick=()=>{[orb.th,orb.ph,orb.r]=VIEWS[b.dataset.view];orb.tg.set(0.16,0.12,-0.05);applyCam()});
{const pts=new Map();let pinch=0;view.addEventListener('contextmenu',e=>e.preventDefault());
 view.addEventListener('pointerdown',e=>{if(e.button===0&&(panelHit(e)||scanHit(e)))return;view.setPointerCapture(e.pointerId);pts.set(e.pointerId,{x:e.clientX,y:e.clientY,x0:e.clientX,y0:e.clientY,b:e.button,sh:e.shiftKey})});
 view.addEventListener('pointermove',e=>{const p=pts.get(e.pointerId);if(!p)return;const dx=e.clientX-p.x,dy=e.clientY-p.y;p.x=e.clientX;p.y=e.clientY;
  if(pts.size===2){const[a,b]=[...pts.values()],d=Math.hypot(a.x-b.x,a.y-b.y);if(pinch)orb.r=Math.max(0.3,Math.min(5,orb.r*pinch/d));pinch=d}
  else if(p.b===2||p.sh){const rt=new THREE.Vector3().setFromMatrixColumn(cam.matrix,0),up=new THREE.Vector3().setFromMatrixColumn(cam.matrix,1),k=orb.r*0.0016;orb.tg.addScaledVector(cellD(rt,1),-dx*k).addScaledVector(cellD(up,1),dy*k)}
  else{orb.th-=dx*0.008;orb.ph=Math.max(0.001,Math.min(PI-0.05,orb.ph-dy*0.008))}applyCam()});
 const up=e=>{const p=pts.get(e.pointerId);pts.delete(e.pointerId);pinch=0;panelUp();if(p&&e.type==='pointerup'&&p.b===0&&Math.hypot(e.clientX-p.x0,e.clientY-p.y0)<5)pickRobot(e)};view.addEventListener('pointerup',up);view.addEventListener('pointercancel',up);
 view.addEventListener('wheel',e=>{e.preventDefault();orb.r=Math.max(0.3,Math.min(5,orb.r*Math.exp(e.deltaY*0.001)));applyCam()},{passive:false})}
function bg(){R.setClearColor(new THREE.Color(getComputedStyle(document.body).backgroundColor))}
const themeObs=new MutationObserver(bg);themeObs.observe(document.documentElement,{attributes:true,attributeFilter:['data-theme']});matchMedia('(prefers-color-scheme: dark)').addEventListener('change',bg);
const ro=new ResizeObserver(()=>{const w=stage.clientWidth,h=stage.clientHeight;if(!w||!h)return;R.setSize(w,h,false);cam.aspect=w/h;cam.updateProjectionMatrix()});ro.observe(stage);

/* ================= bucle de dibujo ================= */
const ov=$('#camOver').getContext('2d');
function drawRobot(){const F=FK.F;LINKS.forEach(o=>{const[a,b]=o.fn(F);placeCyl(o,a,b)});fl.matrix.set(...F[6]);fl.matrixWorldNeedsUpdate=true;tcpAx.position.z=S.tcpZ;gg.visible=S.grip;
 fing[0].position.x=-S.gw/2;fing[1].position.x=S.gw/2;
 ring.visible=CUR===UIR&&ROBOTS.length>1;const R0=ROBOTS[CUR.i];R0.heldId=S.held?S.held.id:null;R0.heldM=S.held?K.mul(baseM(R0),K.mul(F[6],S.held.rel)):null}
function drawParts(){for(const p of SH.parts){const g=partMesh(p),h=ROBOTS.find(r=>r.heldId===p.id&&r.heldM);if(h){g.matrixAutoUpdate=false;g.matrix.set(...h.heldM)}else{g.matrixAutoUpdate=true;g.position.set(p.x,p.y,0);g.rotation.set(0,0,p.a)}}}
function poly(c,col,w,X=ov,dash){if(!c.every(v=>v.z<1))return;X.strokeStyle=col;X.lineWidth=w;X.setLineDash(dash?[4,3]:[]);X.beginPath();c.forEach((v,i)=>{const x=(v.x+1)*160,y=(1-v.y)*120;i?X.lineTo(x,y):X.moveTo(x,y)});X.closePath();X.stroke();X.setLineDash([])}
function tag(c,txt,col,X=ov){txt=tr(txt);const[x,y]=ndcC(c);X.font='600 11px Archivo,sans-serif';const w=X.measureText(txt).width+8,px=(x+1)*160-w/2,py=(1-y)*120-8;X.fillStyle='rgba(0,0,0,.6)';X.fillRect(px,py,w,16);X.fillStyle=col;X.fillText(txt,px+4,py+12)}
function cross(X){X.strokeStyle='rgba(255,255,255,.55)';X.lineWidth=1;X.beginPath();X.moveTo(150,120);X.lineTo(170,120);X.moveTo(160,110);X.lineTo(160,130);X.stroke()}
function banner(X,txt,col){txt=tr(txt);X.fillStyle='rgba(0,0,0,.55)';X.fillRect(0,0,320,24);X.fillStyle=col;X.font='600 12px Archivo,sans-serif';X.fillText(txt.length>48?txt.slice(0,47)+'…':txt,8,16)}
function drawOverlay(st){ov.clearRect(0,0,320,240);cross(ov);
 if(S.det&&performance.now()-S.det.t<6000){S.det.list.forEach(o=>{if(o.id===S.det.sel)return;const c=outl(o).map(v=>v.project(wc));poly(c,o.ok?'rgba(255,255,255,.75)':'#ff8a80',1,ov,!o.ok);tag(c,Math.round(o.s*100)+' %',o.ok?'#fff':'#ff8a80')});
  if(S.det.pose){const c=outl({...S.det.pose,sh:S.det.psh}).map(v=>v.project(wc));poly(c,'#4cff9a',2);tag(c,Math.round(S.det.score*100)+' %','#4cff9a');banner(ov,'Objeto localizado','#4cff9a')}else banner(ov,'Objeto no localizado','#ff8a80')}
 else if(!st.ok)banner(ov,st.msg,'#ffd27a')}
/* vista en directo (Instalación y asistente): contornos y puntuación de cada pieza visible */
function gridOv(X){X.strokeStyle='rgba(120,220,255,.55)';X.lineWidth=1;X.beginPath();for(let i=1;i<8;i++){X.moveTo(i*40,0);X.lineTo(i*40,240)}for(let j=1;j<6;j++){X.moveTo(0,j*40);X.lineTo(320,j*40)}X.stroke()}
function boardOv(X){const c=boardCorners().map(v=>v.project(wc)),ok=c.every(p=>Math.abs(p.x)<0.96&&Math.abs(p.y)<0.96&&p.z<1);poly(c,ok?'#4cff9a':'#ffd27a',2,X,!ok);
 if(ok){const T=boardT();X.fillStyle='rgba(76,255,154,.9)';for(let i=0;i<11;i+=2)for(let j=0;j<8;j+=2){const v=RG.localToWorld(new THREE.Vector3(...apply(T,[-0.07+(40+i*48)/4000,0.0525-(42+j*48)/4000,0]))).project(wc);X.fillRect((v.x+1)*160-1.5,(1-v.y)*120-1.5,3,3)}}
 banner(X,ok?'Placa de calibración detectada':'La placa no se ve entera',ok?'#4cff9a':'#ffd27a')}
/* vista en directo (Instalación y asistentes): contornos y puntuación de cada pieza visible */
function liveOverlay(X,g,st,o={}){X.save();X.scale(X.canvas.width/320,X.canvas.height/240);if(o.grid)gridOv(X);cross(X);
 if(!st.ok){banner(X,st.msg,'#ffd27a');X.restore();return}if(CALB.on&&CALB.rob===CUR){boardOv(X);X.restore();return}if(o.cal){banner(X,'Cámara lista: '+Math.round(g.dist*1000)+' mm de la mesa','#fff');X.restore();return}
 const thr=(o.thr||75)/100,c=scoreParts(g,o.refD,false,o.model);let best=null;
 if(o.pick==null){for(const x of c)if(x.s>=thr&&(!best||x.s>best.s))best=x}
 c.forEach(x=>{const n=x.o,sel=o.pick!=null?x.p.id===o.pick:x===best;poly(n,sel?'#4cff9a':x.s>=thr?'rgba(255,255,255,.8)':'#ff8a80',sel?2.5:1,X,!sel&&x.s<thr);tag(n,o.pick!=null?'Pieza '+x.p.id:Math.round(x.s*100)+' %',sel?'#4cff9a':x.s>=thr?'#fff':'#ff8a80',X)});
 banner(X,!c.length?'Ninguna pieza completa en la imagen':o.pick!=null?'Haz clic en la pieza que quieres enseñar':best?`Cam Locate elegiría la pieza ${best.p.id}`:'Ninguna pieza supera el umbral',c.length?'#fff':'#ffd27a');X.restore()}
function varRows(){const all={...Object.fromEntries(Object.entries(V).map(([k,v])=>[k,fmtV(v)])),pieza_en_pinza:S.held?'True':'False',piezas_en_mesa:S.parts.length-(S.held?1:0),carga_kg:S.payload,...Object.fromEntries(S.DO.map((v,i)=>['DO'+i,v?'On':'Off']))};return Object.entries(all).map(([k,v])=>`<tr><td>${esc(k)}</td><td class="n">${esc(v)}</td></tr>`).join('')}
let tUI=0,last=performance.now(),lastBadge='',lastDO='',lastTIO='';
function ui(g,st){const T=FK.tool,r=K.rvShow(K.q2rv(K.m2q(T)));[T[3]*1000,T[7]*1000,T[11]*1000,...r].forEach((x,i)=>{const el=$('#p'+i);if(document.activeElement!==el)el.value=(Math.abs(x)<5e-4?0:x).toFixed(i<3?1:3)});
 S.q.forEach((q,i)=>{const n1=$('#jn'+i);if(document.activeElement!==n1)n1.value=(Math.abs(q*r2d)<0.005?0:q*r2d).toFixed(2);$('#jm'+i).style.left=((q*r2d+360)/7.2).toFixed(1)+'%'});
 if(CW&&$('#cbSt')&&CW.step==='cal'){const sn=boardSeen(),el=$('#cbSt');el.className=sn?'okc':'noc';el.textContent=tr(CALB.on?(sn?'✓ Placa entera en la imagen':'✗ La placa no se ve entera'):'Placa no colocada');const cc=$('[data-c="cCal"]');if(cc){cc.disabled=!sn;cc.classList.toggle('pri',sn)}}
 if((W||CW)&&$('#wzSt'))$('#wzSt').textContent=st.ok?`Cámara lista: ${Math.round(g.dist*1000)} mm de la mesa, ${(g.ang*r2d).toFixed(0)}° con la vertical.`:'No válida: '+st.msg+'.';
 $('#camCap').innerHTML=g.ok?`<b>${Math.round(g.dist*1000)} mm</b> · ${Math.round(g.fw*1000)}×${Math.round(g.fh*1000)} mm`:'sin mesa a la vista';
 if($('#cDist')){$('#cDist').textContent=g.ok?Math.round(g.dist*1000)+' mm':'—';$('#cFov').textContent=g.ok?`${Math.round(g.fw*1000)} × ${Math.round(g.fh*1000)} mm`:'—';$('#cAng').textContent=(g.ang*r2d).toFixed(1)+'°';$('#cOk').textContent=st.ok?'Lista':'No válida';$('#cOk').style.color=st.ok?'var(--ok)':'var(--bad)'}
 const sg=sing(S.q);const state=S.running?(S.paused?'En pausa':'Ejecutando'):(S.err?'Parada':'Detenido');$('#runState').textContent=state+(S.col?' · colisión con la mesa':'')+(sg.length?' · cerca de singularidad: '+sg.join(', '):'')+(S.jog||S.jj?(S.warn?' · '+S.warn:''):'');
 $('#mvSt').textContent=$('#runState').textContent;$('#runState').style.color=S.err||S.col?'var(--bad)':S.running?'var(--blueD)':'';$('#runName').textContent=root.name;if(S.running)S.tRun=(performance.now()-S.t0)/1000;$('#runTime').textContent=f1(S.tRun)+' s';$('#runParts').textContent=S.parts.length-(S.held?1:0);
 if(!S.running&&!S.err)$('#runLine').textContent='—';if(S.err&&!S.running)$('#runLine').textContent=S.err;
 const vr=varRows(),vrr=varRowsRun();if(vr+vrr!==lastBadge){lastBadge=vr+vrr;$('#varsRun').innerHTML=vrr;$('#varsProg').innerHTML=vr}uiX();
 renderIO();readings(performance.now());pnLive();panelLive();
 const pi=$('#playIc');const showPause=S.running&&!S.paused&&!S.step;pi.innerHTML=showPause?'<path d="M6 4h4v16H6zM14 4h4v16h-4z"/>':'<path d="M7 4l13 8-13 8z"/>';$('#stop').disabled=!S.running}
function stepRobot(r,now){activate(r);const dt=Math.min(0.05,(now-r.last)/1000);r.last=now;
 // sala (v35): este brazo lo simula el navegador de otro alumno; aquí solo se dibuja con el estado que llega
 if(window.SALA&&SALA.on&&!SALA.mine('R'+(r.i+1))){FK=K.fk(S.q,tcpM());drawRobot();r.g=camGeom();r.st=camState(r.g);return}
 if(!(S.running&&S.paused)){if(waits.length){for(const w of waits)w.left-=dt;const done=waits.filter(w=>w.left<=0);waits=waits.filter(w=>w.left>0);done.forEach(w=>w.res())}
  if(S.running){for(const k in timers)if(timers[k].run){timers[k].t+=dt;V[k]=+timers[k].t.toFixed(2)}pollEvents();ifwTick()}}
 if(mo&&!(S.running&&S.paused)){const ns=mo.until?12:1,h=dt*(S.running&&!mo.real?spdF():1)/ns;try{for(let i=0;i<ns&&mo;i++){mo.t+=h;mo.step(mo.f(mo.t));if(mo.until&&mo.until()){const rs=mo.res;mo=null;rs('until')}}}catch(e){stopMotion(e.message)}if(mo&&mo.t>=mo.T){const rs=mo.res;mo=null;rs()}}
 else if(!S.running&&!mo&&S.power&&r===UIR){if(S.jog)jogStep(dt);else if(S.jj)jointStep(dt)}
 dynTick(dt);
 drawRobot();trail(K.pos(FK.tool));r.g=camGeom();r.st=camState(r.g)}
function frame(now){scanTick(now);if(window.CR5)CR5.tick(now);if(window.MPS)MPS.tick(now);activate(UIR);wiring();safIO();activate(UIR);drawParts();const g=UIR.g||camGeom(),st=UIR.st||camState(g);
 const ivc=$('#ivC'),wzc=(W||CW)&&$('#wzC');
 if(!stage.hidden||ivc||wzc){if(!stage.hidden&&!(window.LAYOUT&&LAYOUT.isOpen))R.render(scene,cam);R2.render(scene,wc);drawOverlay(st);
  if(ivc){const X=ivc.getContext('2d');X.drawImage(R2.domElement,0,0,ivc.width,ivc.height);liveOverlay(X,g,st)}
  if(wzc){const X=wzc.getContext('2d');X.drawImage(R2.domElement,0,0,wzc.width,wzc.height);if(W&&W.step==='test')X.drawImage(ov.canvas,0,0,wzc.width,wzc.height);else if(W)liveOverlay(X,g,st,{pick:W.step==='pick'?W.pick:null,thr:W.step==='par'?W.thr:75,model:W.step==='par'?parModel():null});else liveOverlay(X,g,st,{grid:CW.step==='pos'&&CW.grid,cal:true})}}
 if(now-tUI>150){tUI=now;ui(g,st)}
 for(const r of ROBOTS)requestAnimationFrame(t=>stepRobot(r,t));requestAnimationFrame(frame)}
/* la interfaz siempre trabaja con el robot seleccionado */
for(const ev of['pointerdown','pointerup','click','change','input','keydown','keyup','wheel','dblclick'])window.addEventListener(ev,()=>activate(UIR),true);

/* ================= varios robots ================= */
function renderRSel(){$('#rsel').innerHTML=(window.LAYOUT?'<button data-rs="ovw" title="Volver a la vista general de todos los equipos">⌂ Vista general</button>':'')+ROBOTS.map(r=>`<button data-rs="${r.i}" aria-pressed="${r===UIR}">${r.name}</button>`).join('')+(ROBOTS.length<2?'<button data-rs="add" title="Añadir otro brazo">+ Robot</button>':'')+(window.CR5?'<button data-rs="cr5" title="Abrir el entorno de programación del CR5 (la otra mesa)">CR5</button>':'')+(window.MPS?'<button data-rs="mps" title="Abrir las estaciones MPS (GRAFCET, E/S y PLC)">MPS</button>':'')}
$('#rsel').addEventListener('click',e=>{const b=e.target.closest('[data-rs]');if(!b)return;if(b.dataset.rs==='ovw'){LAYOUT.open();return}if(b.dataset.rs==='cr5'){CR5.open();return}if(b.dataset.rs==='mps'){MPS.open();return}if(b.dataset.rs==='add')addRobot2();else selectRobot(ROBOTS[+b.dataset.rs])});
function selectRobot(r){if(!r||r===UIR)return;if(PEND)endTeach(false);if(W)closePopup(false);UIR=r;activate(r);lastIO=lastIO==='ext'||lastIO==='panel'?lastIO:'';lastBadge='';
 renderTree();renderInst();renderRSel();const sp=$('#spd');sp.value=Math.round(S.speed*100);spdLbl();updPw();
 if(lastIO==='ext')$('#iomenu [data-iom="ext"]').click()}
function addRobot2(){if(ROBOTS.length>=2)return;const r=createRobot(R2BASE);withRobot(r,()=>setQ(READY,false));orb.r=Math.max(orb.r,2.1);orb.tg.set(0.33,0.05,-0.05);save();selectRobot(r);log('Segundo brazo añadido. Haz clic en un brazo o en su nombre arriba para configurarlo.')}
async function removeRobot2(force){const r=ROBOTS[1];if(!r)return;if(!force&&!await confirmBox('Quitar robot 2','Se borran el programa y la configuración del robot 2.','Quitar'))return;
 withRobot(r,()=>{stopRun();if(PN.ws){PN.ws.onclose=null;PN.ws.close()}if(S.held)release()});r.heldId=null;r.heldM=null;if(UIR===r)selectRobot(ROBOTS[0]);activate(ROBOTS[0]);
 rg.remove(r.v.RG);scene.remove(r.v.frL);scene.remove(r.v.fpM);ROBOTS.pop();WIRE.list=WIRE.list.filter(w=>!w.f.startsWith('R2.')&&!w.t.startsWith('R2.'));save();renderRSel();renderInst();log('Robot 2 quitado')}
function pickRobot(e){const b=view.getBoundingClientRect(),rc2=new THREE.Raycaster();rc2.setFromCamera(new THREE.Vector2((e.clientX-b.left)/b.width*2-1,-(e.clientY-b.top)/b.height*2+1),cam);
 let best=null;for(const r of ROBOTS){const h=rc2.intersectObjects([...r.v.LINKS.map(o=>o.m),r.v.fl],true)[0];if(h&&(!best||h.distance<best.d))best={r,d:h.distance}}const hc=window.CR5&&CR5.hit(e,cam,view);const hm=window.MPS&&MPS.hit(e,cam,view);if(hm&&(!best||hm.distance<best.d)&&(!hc||hm.distance<hc.distance)){hm.act();return}if(hc&&(!best||hc.distance<best.d)){CR5.open();return}if(best)selectRobot(best.r)}
function robotsPanel(){return`<h2>Robots</h2><p>Haz clic en un brazo en la vista 3D, o en su nombre en la barra de arriba, para configurarlo y programarlo. Cada uno tiene su programa, su instalación, sus E/S y su puerto PROFINET.</p>
 <table><thead><tr><th>Robot</th><th>Base X</th><th>Base Y</th><th>Giro</th><th>Puerto del puente</th></tr></thead><tbody>${ROBOTS.map(r=>`<tr><td><b>${r.name}</b></td>${r.i===0?`<td class="n">0</td><td class="n">0</td><td class="n">0°</td>`:['x','y','a'].map(k=>`<td><input type="number" data-rb="${k}" value="${k==='a'?Math.round(r.base.a*r2d):Math.round(r.base[k]*1000)}" aria-label="Base ${k} del robot 2" style="width:90px"> ${k==='a'?'°':'mm'}</td>`).join('')}<td class="n">${8765+r.i}</td></tr>`).join('')}</tbody></table>
 <div class="row">${ROBOTS.length<2?'<button class="btn pri" data-ia="r2add">Añadir robot 2</button>':'<button class="btn dan" data-ia="r2del">Quitar robot 2</button>'}</div>
 <p class="mut">Las coordenadas son las de la base del robot 1. Las piezas son comunes a los dos robots. El simulador no detecta choques entre los dos brazos.</p>`}
/* pulsadores, luces y cableado */
const WIRE={list:[{f:'R1.run',t:'L1'},{f:'R1.fault',t:'L2'}],btn:[{n:'Marcha',latch:false},{n:'Paro',latch:false},{n:'Pulsador 3',latch:false},{n:'Selector 4',latch:true}]};
const BCOL=['#2fb14f','#d93a3a','#f2c230','#2f86c8'],LCOL=['#3bdc68','#ff4b4b','#ffb02e','#46a8ff'],LNAME=['verde','roja','ámbar','azul'];const BON=[false,false,false,false],LON=[false,false,false,false];let pressB=null;
const cp=new THREE.Group();rg.add(cp);box(0.32,0.1,0.04,mDark,0.2,0.5,0.02,cp);
const btnM=BCOL.map((c,i)=>{const m=new THREE.Mesh(geoC,M(c,{roughness:0.35}));m.rotation.x=PI/2;m.scale.set(0.014,0.014,0.014);m.position.set(0.2+(i-1.5)*0.07,0.52,0.047);m.castShadow=true;m.userData.btn=i;cp.add(m);return m});
const lampMat=LCOL.map(c=>new THREE.MeshStandardMaterial({color:c,emissive:c,emissiveIntensity:0,roughness:0.3,transparent:true,opacity:0.75}));
LCOL.forEach((c,i)=>{const m=new THREE.Mesh(new THREE.SphereGeometry(0.012,20,14),lampMat[i]);m.position.set(0.2+(i-1.5)*0.07,0.473,0.052);cp.add(m);const st=new THREE.Mesh(geoC,mBlack);st.rotation.x=PI/2;st.scale.set(0.008,0.012,0.008);st.position.set(0.2+(i-1.5)*0.07,0.473,0.044);cp.add(st)});
function pressBtn(i,down){const b=WIRE.btn[i];if(b.latch){if(down)BON[i]=!BON[i]}else BON[i]=down;btnM[i].position.z=BON[i]||down&&!b.latch?0.043:0.047}
function panelHit(e){const b=view.getBoundingClientRect(),r=new THREE.Raycaster();r.setFromCamera(new THREE.Vector2((e.clientX-b.left)/b.width*2-1,-(e.clientY-b.top)/b.height*2+1),cam);const h=r.intersectObjects(btnM)[0];if(!h)return false;pressB=h.object.userData.btn;pressBtn(pressB,true);return true}
function panelUp(){if(pressB!=null){pressBtn(pressB,false);pressB=null}}
window.addEventListener('pointerup',panelUp);
const SIGS_R=['DO','CO','TDO'],RLAB={run:'programa en marcha',held:'pieza en la pinza',fault:'fallo'};
function srcList(){const o=[];ROBOTS.forEach(r=>{const p='R'+(r.i+1);for(let k=0;k<8;k++)o.push([p+'.DO'+k,r.name+' · DO'+k]);for(let k=0;k<8;k++)o.push([p+'.CO'+k,r.name+' · CO'+k]);o.push([p+'.TDO0',r.name+' · TDO0'],[p+'.TDO1',r.name+' · TDO1']);for(const k in RLAB)o.push([p+'.'+k,r.name+' · '+RLAB[k]])});WIRE.btn.forEach((b,i)=>o.push(['B'+(i+1),`Pulsador ${i+1} (${b.n})`]));if(SCAN.on)o.push(...SC_SRC);if(window.CR5)o.push(...CR5.src());if(window.MPS)o.push(...MPS.src());return o}
function dstList(){const o=[];ROBOTS.forEach(r=>{const p='R'+(r.i+1);for(let k=0;k<8;k++)o.push([p+'.DI'+k,r.name+' · DI'+k]);for(let k=0;k<8;k++)o.push([p+'.CI'+k,r.name+' · CI'+k]);for(let k=0;k<4;k++)o.push([p+'.CP'+k,`${r.name} · config_in[${2*k}]+[${2*k+1}] (par de seguridad)`])});if(SCAN.on)o.push(['SC.reset','Escáner · Rearme']);if(window.CR5)o.push(...CR5.dst());if(window.MPS)o.push(...MPS.dst());LNAME.forEach((n,i)=>o.push(['L'+(i+1),`Luz ${i+1} (${n})`]));return o}
const sigLab=(id,l)=>(l.find(x=>x[0]===id)||[0,id+' (no existe)'])[1];
function sigVal(id){if(id.startsWith('C5.'))return window.CR5?CR5.val(id):false;if(id.startsWith('MPS'))return window.MPS?MPS.val(id):false;if(id.startsWith('SC.'))return id==='SC.ossd'?SCR.ossd:id==='SC.warn'?SCR.warn:false;if(id[0]==='B')return!!BON[+id.slice(1)-1];const m=id.match(/^R(\d)\.([A-Za-z]+)(\d*)$/);if(!m)return false;const r=ROBOTS[+m[1]-1];if(!r)return false;const s=r.v.S;
 switch(m[2]){case'DO':return!!s.DO[+m[3]];case'CO':return!!s.CO[+m[3]];case'TDO':return!!s.TDO[+m[3]];case'run':return!!s.running;case'held':return!!s.held;case'fault':return!!(s.err||s.col)}return false}
function wiring(){for(const r of ROBOTS){r.v.S.DIw.fill(false);r.v.S.CIw.fill(false)}LON.fill(false);SCR.rstIn=false;if(window.CR5)CR5.clearIn(WIRE.list.map(w=>w.t));if(window.MPS)MPS.clearIn();
 for(const w of WIRE.list){if(!sigVal(w.f))continue;if(w.t.startsWith('C5.')){if(window.CR5)CR5.setIn(w.t);continue}if(w.t.startsWith('MPS')){if(window.MPS)MPS.setIn(w.t);continue}if(w.t[0]==='L'){LON[+w.t.slice(1)-1]=true;continue}if(w.t==='SC.reset'){SCR.rstIn=true;continue}{const c=w.t.match(/^R(\d)\.CP(\d)$/),r=c&&ROBOTS[+c[1]-1];if(c){if(r){r.v.S.CIw[2*c[2]]=true;r.v.S.CIw[2*c[2]+1]=true}continue}}const m=w.t.match(/^R(\d)\.(DI|CI)(\d)$/);const r=m&&ROBOTS[+m[1]-1];if(r)r.v.S[m[2]+'w'][+m[3]]=true}
 lampMat.forEach((m,i)=>{m.emissiveIntensity=LON[i]?1.4:0;m.opacity=LON[i]?1:0.55})}
function wiresTxt(){return WIRE.list.length?'<ul>'+WIRE.list.map(w=>`<li>${esc(sigLab(w.f,srcList()))} → ${esc(sigLab(w.t,dstList()))}</li>`).join('')+'</ul><p class="mut">Se cambian en Instalación &gt; Escena &gt; Cableado de E/S.</p>':'<p class="mut">No hay conexiones. Añádelas en Instalación &gt; Escena &gt; Cableado de E/S.</p>'}
function panelHTML(){return`<div class="pmode" id="pmode">${WIRE.btn.map((b,i)=>`<figure><button class="pbt" data-pb="${i}" style="background:${BCOL[i]}" aria-pressed="${BON[i]}" aria-label="Pulsador ${i+1}: ${esc(b.n)}"></button><figcaption>${i+1}. ${esc(b.n)}<br><span class="mut">${b.latch?'interruptor':'pulsador'}</span></figcaption></figure>`).join('')}
 ${LCOL.map((c,i)=>`<figure><i class="lmp${LON[i]?' on':''}" id="lmp${i}" style="background:${c};color:${c}"></i><figcaption>Luz ${i+1} (${LNAME[i]})</figcaption></figure>`).join('')}</div><p class="mut">También se pulsan en la caja de mando de la vista 3D, delante de la mesa.</p>`}
function panelLive(){if(!$('#pmode'))return;LON.forEach((v,i)=>$('#lmp'+i).classList.toggle('on',v));BON.forEach((v,i)=>$(`[data-pb="${i}"]`).setAttribute('aria-pressed',v))}
document.addEventListener('pointerdown',e=>{const b=e.target.closest('[data-pb]');if(!b)return;e.preventDefault();pressB=+b.dataset.pb;pressBtn(pressB,true)});
function wiresPanel(){const S1=srcList(),D1=dstList(),opt=(l,v)=>l.map(([a,b])=>`<option value="${a}"${a===v?' selected':''}>${esc(b)}</option>`).join('');
 return`<h2>Cableado de E/S</h2><p>Conecta salidas de un robot a entradas del otro, o pulsadores y luces de la caja de mando. Una entrada con varias conexiones se activa si cualquiera está activa (O).</p>
 ${WIRE.list.map((w,i)=>`<div class="wl"><select data-wf="${i}" aria-label="Origen">${opt(S1,w.f)}</select><span>→</span><select data-wt="${i}" aria-label="Destino">${opt(D1,w.t)}</select><button class="btn" data-ia="wdel" data-i="${i}" aria-label="Quitar conexión">✕</button></div>`).join('')||'<p class="mut">No hay conexiones.</p>'}
 <div class="row"><button class="btn pri" data-ia="wadd">Añadir conexión</button></div>
 <h3>Caja de mando</h3><table><thead><tr><th>Pulsador</th><th>Nombre</th><th>Tipo</th></tr></thead><tbody>${WIRE.btn.map((b,i)=>`<tr><td><i class="lmp on" style="display:inline-block;width:14px;height:14px;background:${BCOL[i]};color:${BCOL[i]};opacity:1;box-shadow:none"></i> ${i+1}</td><td><input type="text" data-bn="${i}" value="${esc(b.n)}" aria-label="Nombre del pulsador ${i+1}"></td><td><select data-bl="${i}" aria-label="Tipo del pulsador ${i+1}"><option value="0"${b.latch?'':' selected'}>Pulsador</option><option value="1"${b.latch?' selected':''}>Interruptor</option></select></td></tr>`).join('')}</tbody></table>
 <p class="mut">En los programas, una entrada cableada se lee igual que las demás: <code>get_standard_digital_in(n)</code>.</p>`}
$('#icont').addEventListener('change',e=>{const t=e.target;
 if(t.dataset.rb){const r=ROBOTS[1];if(!r)return;const v=+t.value||0;if(t.dataset.rb==='a')r.base.a=v*d2r;else r.base[t.dataset.rb]=v/1000;placeBase(r);save();return}
 if(t.dataset.wf!=null){WIRE.list[+t.dataset.wf].f=t.value;save();return}if(t.dataset.wt!=null){WIRE.list[+t.dataset.wt].t=t.value;save();return}
 if(t.dataset.bn!=null){WIRE.btn[+t.dataset.bn].n=t.value.trim()||'Pulsador';save();return}if(t.dataset.bl!=null){const i=+t.dataset.bl;WIRE.btn[i].latch=t.value==='1';BON[i]=false;pressBtn(i,false);save();return}});
$('#icont').addEventListener('click',e=>{const b=e.target.closest('[data-ia]');if(!b)return;const a=b.dataset.ia;
 if(a==='r2add'){addRobot2();renderInst()}if(a==='r2del')removeRobot2();
 if(a==='wadd'){WIRE.list.push({f:'B1',t:'R1.DI0'});save();renderInst()}if(a==='wdel'){WIRE.list.splice(+b.dataset.i,1);save();renderInst()}});
/* ================= escáner láser de seguridad y persona simulada (v19) ================= */
// Escáner genérico (sin marca) en el suelo: un plano de escaneo a 150 mm, dos campos (advertencia y protección),
// salidas OSSD (alto = campo de protección libre, dos canales) y salida de advertencia (alto = campo libre).
// La persona se arrastra en la vista 3D o camina entre dos puntos. Coordenadas de la célula: las de la base del robot 1, en mm.
const FLOOR=-0.76,SCH=0.15,LEGR=0.065;
const SCAN={on:false,x:0.2,y:-0.7,a:-90,open:270,shape:'sec',wr:1.6,pr:0.9,ww:1.6,wd:1.3,pw:1.0,pd:0.75,restart:'auto',delay:500,
 man:{x:-1.3,y:-1.7,h:35},A:{x:-1.3,y:-1.7},B:{x:-0.15,y:-0.85},vel:1.6};
const SCR={ossd:true,warn:true,inP:false,inW:false,lock:false,tClr:0,rstIn:false,rstPrev:false,rstBtn:false,walk:null,wait:0,ph:0,sw:0,beam:0,last:0,tUI:0,drag:null};
const scDir=()=>SCAN.a*d2r;
// distancia del borde del campo en la dirección th (relativa al eje del escáner)
function fieldR(f,th){if(Math.abs(th)>SCAN.open/2*d2r+1e-9)return 0;if(SCAN.shape==='sec')return f==='w'?SCAN.wr:SCAN.pr;
 const W=(f==='w'?SCAN.ww:SCAN.pw)/2,D=f==='w'?SCAN.wd:SCAN.pd,c=Math.cos(th),s=Math.abs(Math.sin(th));if(c<=1e-6)return 0;return Math.min(D/c,s>1e-6?W/s:Infinity)}
function inField(f,x,y){const dx=x-SCAN.x,dy=y-SCAN.y,a=scDir(),u=dx*Math.cos(a)+dy*Math.sin(a),v=-dx*Math.sin(a)+dy*Math.cos(a),d=Math.hypot(u,v);if(d<0.02)return true;return d<=fieldR(f,Math.atan2(v,u))}
// piernas de la persona a la altura del plano de escaneo
function legPts(){const m=SCAN.man,h=m.h*d2r,c=Math.cos(h),s=Math.sin(h),sw=Math.sin(SCR.ph)*0.16*SCR.sw;
 return[1,-1].map(k=>{const f=k*sw,l=k*0.095;return[m.x+c*f-s*l,m.y+s*f+c*l]})}
function personIn(f){for(const[x,y]of legPts())for(let i=0;i<9;i++){const t=i*PI/4,r=i<8?LEGR:0;if(inField(f,x+r*Math.cos(t),y+r*Math.sin(t)))return true}return false}
/* ---- 3D ---- */
const scG=new THREE.Group(),mnG=new THREE.Group(),flG=new THREE.Group();rg.add(scG);rg.add(mnG);rg.add(flG);
const floorM=new THREE.Mesh(new THREE.PlaneGeometry(8,8),M(0xb4b8b2,{roughness:0.95,metalness:0}));floorM.position.set(0.2,-0.8,FLOOR);floorM.receiveShadow=true;flG.add(floorM);
const fGrid=new THREE.GridHelper(8,16,0x8d938f,0x9da39f);fGrid.rotation.x=PI/2;fGrid.position.set(0.2,-0.8,FLOOR+0.001);fGrid.material.transparent=true;fGrid.material.opacity=0.35;flG.add(fGrid);
const mYel=M(0xf2c418,{roughness:0.45}),mWin=M(0x1a1d20,{roughness:0.15,metalness:0.5});
{box(0.11,0.11,0.12,mYel,0,0,0.06,scG);const w=new THREE.Mesh(geoC,mWin);w.rotation.x=PI/2;w.scale.set(0.046,0.05,0.046);w.position.z=0.145;scG.add(w);
 const cap=new THREE.Mesh(geoC,mYel);cap.rotation.x=PI/2;cap.scale.set(0.05,0.014,0.05);cap.position.z=0.177;cap.castShadow=true;scG.add(cap);box(0.012,0.09,0.11,mDark,-0.056,0,0.06,scG)}
const ledM=[0x2fe060,0xff3b3b,0xffb020].map(c=>new THREE.MeshStandardMaterial({color:c,emissive:c,emissiveIntensity:0}));
ledM.forEach((m,i)=>{const l=new THREE.Mesh(new THREE.SphereGeometry(0.007,12,8),m);l.position.set(-0.063,-0.025+i*0.025,0.095);scG.add(l)});
const beamG=new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(0,0,SCH),new THREE.Vector3(1,0,SCH)]);
const beam=new THREE.Line(beamG,new THREE.LineBasicMaterial({color:0xff2020,transparent:true,opacity:0.7}));scG.add(beam);
const fMat={w:new THREE.MeshBasicMaterial({color:0xffb020,transparent:true,opacity:0.16,side:THREE.DoubleSide,depthWrite:false}),p:new THREE.MeshBasicMaterial({color:0xff3030,transparent:true,opacity:0.2,side:THREE.DoubleSide,depthWrite:false})};
const fLine={w:new THREE.LineBasicMaterial({color:0xe09000}),p:new THREE.LineBasicMaterial({color:0xd01818})};
let fObjs=[];
function buildFields(){fObjs.forEach(o=>{scG.remove(o);o.geometry.dispose()});fObjs=[];
 for(const f of['w','p']){const pts=[new THREE.Vector2(0,0)],n=Math.max(8,Math.round(SCAN.open/2));for(let i=0;i<=n;i++){const th=(-SCAN.open/2+SCAN.open*i/n)*d2r,r=fieldR(f,th);pts.push(new THREE.Vector2(r*Math.cos(th),r*Math.sin(th)))}
  const m=new THREE.Mesh(new THREE.ShapeGeometry(new THREE.Shape(pts)),fMat[f]);m.position.z=f==='w'?SCH:SCH+0.001;m.renderOrder=2;scG.add(m);fObjs.push(m);
  for(const z of[SCH+0.002,0.003]){const l=new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints(pts.map(p=>new THREE.Vector3(p.x,p.y,z))),fLine[f]);if(z<0.01){l.material=fLine[f].clone();l.material.transparent=true;l.material.opacity=0.45}scG.add(l);fObjs.push(l)}}}
// persona genérica: pantalón oscuro, chaleco de alta visibilidad y casco
const mPant=M(0x2c3e55),mVest=M(0xff8a1c,{roughness:0.6}),mSkin=M(0xd9a27a,{roughness:0.7}),mHat=M(0xf4f4f0,{roughness:0.35}),mShoe=M(0x222222);
const legs=[],arms=[];
function limb(par,mat,r,len,x,y,z){const g=new THREE.Group();g.position.set(x,y,z);const m=new THREE.Mesh(geoC,mat);m.rotation.x=PI/2;m.scale.set(r,len,r);m.position.z=-len/2;m.castShadow=true;g.add(m);par.add(g);return g}
[1,-1].forEach(k=>{const g=limb(mnG,mPant,LEGR,0.86,0,k*0.095,0.9);const sh=new THREE.Mesh(new THREE.BoxGeometry(0.2,0.1,0.06),mShoe);sh.position.set(0.04,0,-0.87);sh.castShadow=true;g.add(sh);legs.push(g)});
box(0.2,0.36,0.18,mPant,0,0,0.95,mnG);box(0.22,0.4,0.42,mVest,0,0,1.25,mnG);
[1,-1].forEach(k=>{const g=limb(mnG,mVest,0.045,0.3,0,k*0.235,1.44);const fa=limb(g,mSkin,0.04,0.3,0,0,-0.3);arms.push(g)});
{const nk=new THREE.Mesh(geoC,mSkin);nk.rotation.x=PI/2;nk.scale.set(0.05,0.08,0.05);nk.position.z=1.5;mnG.add(nk);const hd=new THREE.Mesh(new THREE.SphereGeometry(0.1,20,14),mSkin);hd.position.z=1.62;hd.castShadow=true;mnG.add(hd);
 const ht=new THREE.Mesh(new THREE.SphereGeometry(0.115,20,10,0,2*PI,0,PI/2),mHat);ht.rotation.x=PI/2;ht.position.z=1.66;ht.castShadow=true;mnG.add(ht);const br=new THREE.Mesh(geoC,mHat);br.rotation.x=PI/2;br.scale.set(0.13,0.008,0.13);br.position.set(0.02,0,1.66);mnG.add(br)}
mnG.traverse(o=>{if(o.isMesh)o.userData.man=1});
function scPlace(){scG.visible=mnG.visible=flG.visible=SCAN.on;scG.position.set(SCAN.x,SCAN.y,FLOOR);scG.rotation.z=scDir();const m=SCAN.man;mnG.position.set(m.x,m.y,FLOOR);mnG.rotation.z=m.h*d2r}
// la persona no puede atravesar la mesa
function clampMan(p){const x0=-0.35-0.2,x1=0.75+0.2,y0=-0.6-0.2,y1=0.6+0.2;if(p.x>x0&&p.x<x1&&p.y>y0&&p.y<y1){const d=[p.x-x0,x1-p.x,p.y-y0,y1-p.y],k=d.indexOf(Math.min(...d));if(k===0)p.x=x0;if(k===1)p.x=x1;if(k===2)p.y=y0;if(k===3)p.y=y1}
 p.x=Math.max(-4,Math.min(4,p.x));p.y=Math.max(-4,Math.min(4,p.y));return p}
/* ---- arrastre de la persona en la vista 3D ---- */
function floorPt(e){const b=view.getBoundingClientRect(),rc=new THREE.Raycaster();rc.setFromCamera(new THREE.Vector2((e.clientX-b.left)/b.width*2-1,-(e.clientY-b.top)/b.height*2+1),cam);
 const p=new THREE.Vector3();if(!rc.ray.intersectPlane(new THREE.Plane(new THREE.Vector3(0,1,0),-FLOOR),p))return null;return rg.worldToLocal(p)}
function scanHit(e){if(!SCAN.on)return false;const b=view.getBoundingClientRect(),rc=new THREE.Raycaster();rc.setFromCamera(new THREE.Vector2((e.clientX-b.left)/b.width*2-1,-(e.clientY-b.top)/b.height*2+1),cam);
 if(!rc.intersectObject(mnG,true).length)return false;const p=floorPt(e);SCR.walk=null;SCR.drag={id:e.pointerId,dx:p?SCAN.man.x-p.x:0,dy:p?SCAN.man.y-p.y:0,px:SCAN.man.x,py:SCAN.man.y};view.style.cursor='grabbing';return true}
window.addEventListener('pointermove',e=>{const d=SCR.drag;if(!d||e.pointerId!==d.id)return;const p=floorPt(e);if(!p)return;const m=SCAN.man,nx=p.x+d.dx,ny=p.y+d.dy,mv=Math.hypot(nx-m.x,ny-m.y);
 if(mv>0.004){m.h=Math.atan2(ny-m.y,nx-m.x)*r2d;SCR.ph+=mv/0.75*PI;SCR.sw=1}clampMan(Object.assign(m,{x:nx,y:ny}))});
window.addEventListener('pointerup',e=>{if(SCR.drag&&e.pointerId===SCR.drag.id){SCR.drag=null;SCR.sw=0;view.style.cursor='';save();if(im==='scan')renderInst()}});
/* ---- caminar ---- */
function walk(k){if(!SCAN.on)return;if(k==='stop'){SCR.walk=null;return}if(k==='rst'){SCR.rstBtn=true;return}
 SCR.walk={to:k==='out'?'A':'B',loop:k==='loop'};SCR.wait=0}
function scanTick(now){const dt=Math.min(0.1,SCR.last?(now-SCR.last)/1000:0);SCR.last=now;if(!SCAN.on){SCR.ossd=SCR.warn=false;return}
 const m=SCAN.man,w=SCR.walk;
 if(w&&!SCR.drag){if(SCR.wait>0){SCR.wait-=dt;SCR.sw=0}else{const T=SCAN[w.to],dx=T.x-m.x,dy=T.y-m.y,d=Math.hypot(dx,dy),st=Math.min(d,SCAN.vel*dt);
   if(d>0.005){m.h=Math.atan2(dy,dx)*r2d;m.x+=dx/d*st;m.y+=dy/d*st;clampMan(m);SCR.ph+=st/0.75*PI;SCR.sw=Math.min(1,SCR.sw+dt*4)}
   if(d-st<=0.005){if(w.loop){w.to=w.to==='A'?'B':'A';SCR.wait=1.5}else{SCR.walk=null;save()}}}}
 else if(!SCR.drag)SCR.sw=Math.max(0,SCR.sw-dt*3);
 if(!SCR.walk&&!SCR.drag&&SCR.sw===0)SCR.ph=0;
 SCR.inP=personIn('p');SCR.inW=personIn('w');
 const rst=SCR.rstIn||SCR.rstBtn,edge=rst&&!SCR.rstPrev;SCR.rstPrev=rst;SCR.rstBtn=false;
 if(SCR.inP){if(SCR.ossd)log('Escáner láser: persona en el campo de protección, OSSD desactivadas','w');SCR.ossd=false;SCR.lock=SCAN.restart==='man';SCR.tClr=0}
 else if(!SCR.ossd){if(SCAN.restart==='man'){if(edge){SCR.ossd=true;SCR.lock=false;log('Escáner láser: rearme, OSSD activadas')}}else{SCR.tClr+=dt;if(SCR.tClr*1000>=SCAN.delay){SCR.ossd=true;log('Escáner láser: campo de protección libre, OSSD activadas')}}}
 SCR.warn=!SCR.inW;
 // dibujo
 scPlace();const sw=Math.sin(SCR.ph)*0.45*SCR.sw;legs[0].rotation.y=sw;legs[1].rotation.y=-sw;arms[0].rotation.y=-sw*0.8;arms[1].rotation.y=sw*0.8;
 SCR.beam=(SCR.beam+dt*2*PI*3)%(2*PI);const th=((SCR.beam/(2*PI))*SCAN.open-SCAN.open/2)*d2r,br=Math.max(fieldR('w',th),0.3)+0.4,pa=beamG.attributes.position;pa.setXYZ(1,br*Math.cos(th),br*Math.sin(th),SCH);pa.needsUpdate=true;
 ledM[0].emissiveIntensity=SCR.ossd?1.6:0;ledM[1].emissiveIntensity=SCR.ossd?0:1.6;ledM[2].emissiveIntensity=SCR.warn?0:(SCR.lock&&!SCR.inP?(Math.floor(now/400)%2?1.6:0):1.6);
 fMat.w.opacity=SCR.inW?0.34:0.14;fMat.p.opacity=SCR.inP?0.42:0.18;
 if(now-SCR.tUI>150){SCR.tUI=now;scanUI()}}
/* ---- HUD sobre la vista 3D y estado ---- */
function scStTxt(){if(SCR.inP)return'Persona en el campo de protección: OSSD desactivadas';if(!SCR.ossd)return SCAN.restart==='man'?'Campo libre: esperando el rearme':'Campo libre: rearme automático';
 if(SCR.inW)return'Persona en el campo de advertencia';return'Campos libres'}
function scanUI(){const h=$('#scHud');if(!h)return;h.hidden=!SCAN.on;if(!SCAN.on)return;const set=(id,t)=>{const e=$(id);if(e&&e.dataset.v!==t){e.dataset.v=t;e.textContent=t}};
 $('#scLo').className='led '+(SCR.ossd?'g':'r');$('#scLw').className='led '+(SCR.warn?'':'y');set('#scSt',scStTxt());$('#scRst').hidden=SCAN.restart!=='man';
 const w=SCR.walk;$$('#scHud [data-sw]').forEach(b=>b.setAttribute('aria-pressed',!!w&&(b.dataset.sw==='loop'?w.loop:!w.loop&&(b.dataset.sw==='in'?w.to==='B':b.dataset.sw==='out'&&w.to==='A'))));
 if(im==='scan'&&$('#scLive'))$('#scLive').innerHTML=scLive()}
{const d=document.createElement('div');d.className='schud';d.id='scHud';d.hidden=true;
 d.innerHTML=`<div class="sch"><b>Escáner láser</b><span><i class="led" id="scLo"></i>OSSD</span><span><i class="led" id="scLw"></i>Advertencia</span></div><div id="scSt" class="scst">—</div>
 <div class="scb"><button data-sw="in" title="La persona camina hasta el punto B (dentro)">Entrar</button><button data-sw="out" title="La persona camina hasta el punto A (fuera)">Salir</button><button data-sw="loop" title="Va y vuelve sin parar entre A y B">Ir y volver</button><button data-sw="stop">Parar</button><button data-sw="rst" id="scRst" hidden title="Rearme del escáner (bloqueo de rearme)">Rearme</button></div><div class="scn">Arrastra a la persona con el ratón.</div>`;
 stage.appendChild(d);d.addEventListener('click',e=>{const b=e.target.closest('[data-sw]');if(b)walk(b.dataset.sw)})}
/* ---- señales para el cableado ---- */
const SC_SRC=[['SC.ossd','Escáner · OSSD (campo de protección libre)'],['SC.warn','Escáner · Advertencia (campo de advertencia libre)']];
function scLive(){const L=(v,on,off)=>`<span class="scv ${v?'on':'off'}">${v?on:off}</span>`;
 return`<table><tbody><tr><td>OSSD1 / OSSD2</td><td>${L(SCR.ossd,'Alto (libre)','Bajo (parada)')}</td></tr><tr><td>Advertencia</td><td>${L(SCR.warn,'Alto (libre)','Bajo (persona)')}</td></tr><tr><td>Persona</td><td>${esc(scStTxt())}</td></tr></tbody></table>`}
function scWiresInfo(){const rows=[];for(const w of WIRE.list){if(!w.f.startsWith('SC.'))continue;const m=w.t.match(/^R(\d)\.(CP|CI|DI)(\d)$/),r=m&&ROBOTS[+m[1]-1];let fn='';
  if(r&&m[2]!=='DI'){const C=Object.assign(SAFD(),r.v.S.inst.saf||{}),k=m[2]==='CP'?+m[3]:Math.floor(+m[3]/2);const f=C.sin[k];fn=m[2]==='CI'?'<span class="mut">un solo canal: para una función de seguridad usa el par</span>':f==='none'?'<span class="scv off">sin asignar en Seguridad &gt; E/S</span>':`<span class="scv on">${esc(SINF[f]||f)}</span>`}
  else if(r)fn='<span class="mut">entrada normal: la lee el programa</span>';
  rows.push(`<tr><td>${esc(sigLab(w.f,srcList()))}</td><td>→ ${esc(sigLab(w.t,dstList()))}</td><td>${fn}</td></tr>`)}
 return rows.length?`<table><tbody>${rows.join('')}</tbody></table>`:'<p class="mut">Las salidas del escáner todavía no están conectadas.</p>'}
function scanPanel(){const n=(l,k,v,u,a='')=>`<label class="f"><span>${l}</span><input type="number" data-sc="${k}" value="${v}" ${a}><span>${u}</span></label>`,mm=v=>Math.round(v*1000);
 if(!SCAN.on)return`<h2>Escáner láser de seguridad</h2><p>Escáner láser de seguridad genérico, montado en el suelo, con un campo de advertencia y un campo de protección. Una persona simulada puede entrar en los campos; las salidas del escáner se cablean a las entradas del robot, que reacciona según su programa y su configuración de seguridad.</p>
  <div class="row"><button class="btn pri" data-ia="scOn">Instalar escáner</button><button class="btn" data-ia="scEx">Instalar con el cableado de ejemplo</button></div>`;
 const sec=SCAN.shape==='sec';
 return`<h2>Escáner láser de seguridad</h2><p>Plano de escaneo a 150 mm del suelo. Las salidas OSSD (dos canales) están en alto mientras el campo de protección está libre; la salida de advertencia está en alto mientras el campo de advertencia está libre. Si se corta un cable o se apaga el escáner, las entradas quedan en bajo y el robot se para.</p>
 <div id="scLive">${scLive()}</div>
 <h3>Posición del escáner</h3><div class="scg">${n('X','x',mm(SCAN.x),'mm')}${n('Y','y',mm(SCAN.y),'mm')}${n('Orientación','a',Math.round(SCAN.a),'°')}${n('Ángulo de escaneo','open',SCAN.open,'°','min="30" max="270" step="5"')}</div>
 <h3>Campos</h3><label class="f"><span>Forma</span><select data-sc="shape"><option value="sec"${sec?' selected':''}>Sector circular</option><option value="rect"${sec?'':' selected'}>Rectángulo delante del escáner</option></select></label>
 <table class="jlt"><thead><tr><th>Campo</th>${sec?'<th>Radio (mm)</th>':'<th>Ancho (mm)</th><th>Profundidad (mm)</th>'}</tr></thead><tbody>
 <tr><td><span class="scsw w"></span> Advertencia</td>${sec?`<td><input type="number" data-sc="wr" value="${mm(SCAN.wr)}" min="100" max="5000" step="50" aria-label="Radio del campo de advertencia"></td>`:`<td><input type="number" data-sc="ww" value="${mm(SCAN.ww)}" min="100" max="8000" step="50" aria-label="Ancho del campo de advertencia"></td><td><input type="number" data-sc="wd" value="${mm(SCAN.wd)}" min="100" max="5000" step="50" aria-label="Profundidad del campo de advertencia"></td>`}</tr>
 <tr><td><span class="scsw p"></span> Protección</td>${sec?`<td><input type="number" data-sc="pr" value="${mm(SCAN.pr)}" min="100" max="5000" step="50" aria-label="Radio del campo de protección"></td>`:`<td><input type="number" data-sc="pw" value="${mm(SCAN.pw)}" min="100" max="8000" step="50" aria-label="Ancho del campo de protección"></td><td><input type="number" data-sc="pd" value="${mm(SCAN.pd)}" min="100" max="5000" step="50" aria-label="Profundidad del campo de protección"></td>`}</tr></tbody></table>
 <div class="scg"><label class="f"><span>Rearme de las OSSD</span><select data-sc="restart"><option value="auto"${SCAN.restart==='auto'?' selected':''}>Automático</option><option value="man"${SCAN.restart==='man'?' selected':''}>Manual (bloqueo de rearme)</option></select></label>${SCAN.restart==='auto'?n('Retardo de rearme','delay',SCAN.delay,'ms','min="0" max="10000" step="100"'):''}</div>
 <p class="mut">${SCAN.restart==='man'?'Con bloqueo de rearme las OSSD no vuelven a alto hasta que el campo está libre y llega un flanco de subida en la entrada «Escáner · Rearme» (o se pulsa Rearme en la vista 3D).':'Las OSSD vuelven a alto cuando el campo de protección lleva libre el tiempo de retardo.'}</p>
 <h3>Conexiones al robot</h3>${scWiresInfo()}
 <div class="row"><button class="btn" data-ia="scEx">Cableado de ejemplo</button><button class="btn" data-ia="scWires">Abrir Cableado de E/S</button><button class="btn" data-ia="scSaf">Abrir Seguridad &gt; E/S</button></div>
 <details class="schelp"><summary>Cómo conectarlo como en PolyScope</summary><ul>
 <li><b>Parada de protección:</b> OSSD → par «config_in[2]+[3]» y, en Seguridad &gt; E/S, asigna config_in[2], config_in[3] = Parada de protección. Si config_in[0], config_in[1] es «Reinicio de protección» (así viene de fábrica), el robot espera un flanco de subida en ese par para seguir: el ejemplo lo cablea al pulsador 3. Sin reinicio configurado, el programa sigue solo cuando la persona sale.</li>
 <li><b>Modo reducido:</b> Advertencia → par «config_in[4]+[5]» y asígnalo como Reducido: el robot usa los límites reducidos mientras haya alguien en el campo de advertencia.</li>
 <li><b>Entradas normales:</b> conecta cualquiera de las dos salidas a una entrada digital (DI) y úsala en el programa, por ejemplo <code>Si digital_in[0] = False</code> para bajar la velocidad con «Establecer» o con una Espera.</li>
 <li>Las funciones de seguridad leen los dos canales del par: basta con que uno esté en bajo para que se active la función.</li></ul></details>
 <h3>Persona simulada</h3><p class="mut">Arrástrala en la vista 3D o hazla caminar entre el punto A (fuera) y el punto B (dentro). 1600 mm/s es la velocidad de aproximación de la norma ISO 13855.</p>
 <div class="scg">${n('Persona X','man.x',mm(SCAN.man.x),'mm')}${n('Persona Y','man.y',mm(SCAN.man.y),'mm')}${n('Punto A · X','A.x',mm(SCAN.A.x),'mm')}${n('Punto A · Y','A.y',mm(SCAN.A.y),'mm')}${n('Punto B · X','B.x',mm(SCAN.B.x),'mm')}${n('Punto B · Y','B.y',mm(SCAN.B.y),'mm')}${n('Velocidad','vel',mm(SCAN.vel),'mm/s','min="100" max="3000" step="100"')}</div>
 <div class="row"><button class="btn" data-ia="scA">Persona al punto A</button><button class="btn" data-ia="scB">Persona al punto B</button><button class="btn" data-ia="scPA">Fijar A aquí</button><button class="btn" data-ia="scPB">Fijar B aquí</button></div>
 <div class="row"><button class="btn dan" data-ia="scOff">Quitar escáner</button></div>`}
function scanOn(ex){SCAN.on=true;SCR.ossd=true;SCR.warn=true;buildFields();scPlace();[orb.th,orb.ph,orb.r]=[0.2,1.0,5];orb.tg.set(-0.35,0.05,1.0);applyCam();
 if(ex){const add=(f,t)=>{if(!WIRE.list.some(w=>w.f===f&&w.t===t))WIRE.list.push({f,t})};add('SC.ossd','R1.CP1');add('SC.warn','R1.CP2');add('B3','R1.CP0');WIRE.btn[2].n=WIRE.btn[2].n==='Pulsador 3'?'Reinicio':WIRE.btn[2].n;
  log('Escáner cableado: OSSD → config_in[2]+[3], advertencia → config_in[4]+[5], pulsador 3 → config_in[0]+[1]. Asígnalos en Instalación > Seguridad > E/S.','w')}
 else log('Escáner láser instalado');save();renderInst()}
$('#icont').addEventListener('click',e=>{const b=e.target.closest('[data-ia]');if(!b)return;const a=b.dataset.ia;if(!a.startsWith('sc'))return;
 if(a==='scOn')scanOn(false);if(a==='scEx')scanOn(true);
 if(a==='scOff'){SCAN.on=false;SCR.walk=null;WIRE.list=WIRE.list.filter(w=>!w.f.startsWith('SC.')&&w.t!=='SC.reset');scPlace();save();renderInst();log('Escáner láser quitado')}
 if(a==='scA'||a==='scB'){SCR.walk=null;Object.assign(SCAN.man,SCAN[a[2]]);clampMan(SCAN.man);save();renderInst()}
 if(a==='scPA'||a==='scPB'){SCAN[a[3]]={x:SCAN.man.x,y:SCAN.man.y};save();renderInst()}
 const go=s=>{const m=$(`#imenu [data-im="${s}"]`);if(!m)return;const g=m.closest('.grp'),h=g&&$(`#imenu .ah[data-g="${g.dataset.gg}"]`);if(h&&h.getAttribute('aria-expanded')!=='true')h.click();m.click()};
 if(a==='scWires')go('wires');if(a==='scSaf')go('sio')});
$('#icont').addEventListener('change',e=>{const k=e.target.dataset.sc;if(!k)return;const t=e.target;let v=t.value;
 if(k==='shape'||k==='restart'){SCAN[k]=v}else{v=+v||0;const L=k==='a'||k==='open'||k==='delay'||k==='man.h';if(!L)v/=1000;if(k==='open')v=Math.max(30,Math.min(270,v));if(k==='delay')v=Math.max(0,v);
  if(['wr','pr','ww','wd','pw','pd'].includes(k))v=Math.max(0.1,v);if(k==='vel')v=Math.max(0.1,Math.min(3,v));const[a,b]=k.split('.');if(b){SCAN[a][b]=v;if(a==='man')clampMan(SCAN.man)}else SCAN[k]=v}
 buildFields();scPlace();save();renderInst()});
/* ================= inicio ================= */
const R2BASE={x:0.66,y:0,a:PI};
UIR=createRobot({x:0,y:0,a:0});activate(UIR);
if(!load())demo();
if(!SH.parts.length&&!localStorage.getItem('ur3sim.v2'))SH.parts=DEF_PARTS.map((p,i)=>({id:i+1,...p}));
buildFields();scPlace();activate(UIR);setQ(S.q||READY,false);renderTree();renderInst();renderRSel();bg();applyCam();setRT('gfx');
log('Listo. Pulsa ▶ en la barra inferior para ejecutar el ejemplo: Cam Locate coge las tres piezas y las deja en el palé.');
$('#langSel').value=I18N.lang;$('#langSel').onchange=e=>I18N.set(e.target.value);$('#mB').addEventListener('change',e=>{if(e.target.id==='prefLang')I18N.set(e.target.value)});I18N.start();if(I18N.lang!=='es')I18N.set(I18N.lang);
window.UR3SIM={get DL(){return DL},camWizard:id=>{const f=find(id);if(f)openWizard(f.n)},ui:()=>activate(UIR),viewAx:()=>viewAx(),get mo(){return mo},manual:f=>manual(f),log:(m,c)=>log(m,c),I18N,scene,rg,wg,cellM,setCell,get CELL(){return{...CELL}},get ROBOTS(){return ROBOTS},selectRobot:r=>selectRobot(r),noPick:[floorM,fGrid],baseM:r=>baseM(r||CUR),gripper:c=>gripper(c),heldM:id=>{const r=ROBOTS.find(r=>r.heldId===id);return r&&r.heldM?K.mul(cellM(),r.heldM):null},renderRSel,urLinks:()=>ROBOTS.flatMap(r=>(r===CUR?LINKS:r.v&&r.v.LINKS)||[]),save:()=>save(),run:(...a)=>run(...a),setPw:v=>setPw(v),moveJ:(...a)=>moveJ(...a),moveL:(...a)=>moveL(...a),K,check,get FK(){return FK},get root(){return root},mk,urpXml,gzipBytes,zipFiles,urscript,renderTree,get LOG(){return LOG},get V(){return V},get S(){return S},palSeq,urpImport,adopt,down,ikAny,setQ,READY,
 // sala (v35): estado de cada brazo para los demás alumnos y su aplicación en las copias
 get UIR(){return UIR},salaSnap:i=>{const r=ROBOTS[i];if(!r)return null;return withRobot(r,()=>({q:S.q.slice(),grip:S.grip,gw:S.gw,tcpZ:S.tcpZ,tilt:S.tilt,held:S.held?{id:S.held.id,mps:S.held.mps||0,rel:Array.from(S.held.rel)}:null,
  power:S.power,pw:S.pw,running:S.running,paused:S.paused,estop:S.estop,DO:S.DO.slice(),CO:S.CO.slice(),TDO:S.TDO.slice(),DI:S.DI.slice(),base:{...r.base}}))},
 salaApply:(i,o)=>{const r=ROBOTS[i];if(!r||!o||!Array.isArray(o.q)||o.q.length!==6)return;withRobot(r,()=>{for(const k of['grip','gw','tcpZ','power','pw','running','paused','estop','held'])if(k in o)S[k]=o[k];
  for(const k of['DO','CO','TDO','DI'])if(Array.isArray(o[k]))S[k]=o[k];S.q=o.q.slice();if(typeof o.tilt==='number'&&o.tilt!==S.tilt)setTilt(o.tilt);FK=K.fk(S.q,tcpM())})},
 get parts(){return SH.parts.map(p=>p&&p[RAW]?{...p[RAW]}:{...p})},setParts:l=>{if(!Array.isArray(l))return;SH.parts=l.map(p=>({...p}));syncMeshes()},
 addRobot2:()=>addRobot2(),removeRobot2:()=>removeRobot2(true),placeBase:(i,b)=>{const r=ROBOTS[i];if(r){r.base={...b};placeBase(r)}}};
requestAnimationFrame(frame);
setTimeout(gsDlg,300);
}
