/* ================= Estaciones MPS (gemelo digital) — v24: estación de distribución/cinta 8034566 ================= */
// Datos del manual de Festo Didactic 8034662 (MPS-D, estación de distribución/cinta), sus módulos y componentes:
//  · Almacén apilador: tubo para 7 piezas como máximo, barrera de luz «almacén vacío», cilindro de doble efecto (DSNU) con
//    detectores de posición (SME-8) y válvula de 5/2 monoestable (terminal VAVE-L1). La pieza de abajo se empuja hasta la cinta.
//  · Cinta: motorreductor de 24 V DC (374134: relación 62:1, 80 min⁻¹) con controlador de motor (8064398: horario / antihorario,
//    las dos entradas a la vez = parada rápida), sensores de fibra óptica al principio, antes del separador y barrera de luz al final;
//    separador con imán giratorio (665109: 45°, muelle de retorno) y detectores inductivos (SIEN-M5B).
//  · Tabla de ocupación de contactos (SysLink, apartado 5.2): I0 pieza al inicio · I1 pieza en posición intermedia · I2 la pieza
//    NO está al final · I4 corredera retraída · I5 corredera extendida · I6 almacén vacío · Q0 cinta avanza · Q1 cinta retrocede ·
//    Q2 avance del separador · Q4 avance de la corredera. Pupitre de mando en el byte 1 (I1.x/Q1.x); seta de emergencia en I1.5.
// Lo que es del simulador (no está en el manual): I0.7 «estación siguiente lista» y Q0.7 «lista para recibir» para enlazar
// estaciones; las cotas, la velocidad de la cinta (0,12 m/s) y los tiempos del cilindro (0,5 s) son aproximados.
const MPS=(()=>{
const U=window.UR3SIM;if(!U||!U.scene)return null;
const PI=Math.PI,d2r=PI/180,r2d=180/PI,$=s=>document.querySelector(s);
const esc=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const T=s=>window.I18N?I18N.tr(s):s;
const rg=U.wg||U.rg;// las estaciones están en coordenadas del mundo (suelo de la nave)
/* ---------------- piezas (cuerpo de 40 mm de diámetro y 25 mm de alto, como en el conjunto «cuerpo básico») ---------------- */
const WR=0.02,WH=0.025,COLS={r:{n:'roja',c:0xc4232b,m:0.1},n:{n:'negra',c:0x1d1f22,m:0.1},p:{n:'plateada',c:0xc9ced3,m:0.85}};
// pieza: {id, col, loc}; loc = {k:'mag', s} | {k:'fx', s} | {k:'belt', s, x} | {k:'free', x,y,z,a} | {k:'held', by}
const WP=[];let wpN=1;
const wpMat={},wpGeo=new THREE.CylinderGeometry(WR,WR,WH,40),boreGeo=new THREE.CylinderGeometry(0.013,0.013,0.0012,32),boreMat=new THREE.MeshStandardMaterial({color:0x0b0c0d,roughness:0.9});
for(const k in COLS)wpMat[k]=new THREE.MeshStandardMaterial({color:COLS[k].c,roughness:k==='p'?0.25:0.5,metalness:COLS[k].m});
const wpMesh=new Map();
function meshOf(w){let g=wpMesh.get(w.id);if(!g){g=new THREE.Group();const b=new THREE.Mesh(wpGeo,wpMat[w.col]);b.rotation.x=PI/2;b.position.z=WH/2;b.castShadow=b.receiveShadow=true;g.add(b);
  const h=new THREE.Mesh(boreGeo,boreMat);h.rotation.x=PI/2;h.position.z=WH+0.0004;g.add(h);g.userData.wp=w.id;b.userData.wp=w.id;h.userData.wp=w.id;rg.add(g);wpMesh.set(w.id,g)}return g}
function delWp(w){const i=WP.indexOf(w);if(i>=0)WP.splice(i,1);const g=wpMesh.get(w.id);if(g){rg.remove(g);wpMesh.delete(w.id)}}
/* ---------------- utilidades de matrices (K de kin.js, filas, 4×4) ---------------- */
const stM=s=>K.mul(K.tr(s.x,s.y,s.z),K.rz(s.a));
const ap=(M,p)=>[M[0]*p[0]+M[1]*p[1]+M[2]*p[2]+M[3],M[4]*p[0]+M[5]*p[1]+M[6]*p[2]+M[7],M[8]*p[0]+M[9]*p[1]+M[10]*p[2]+M[11]];
const l2w=(s,p)=>ap(stM(s),p),w2l=(s,p)=>ap(K.inv(stM(s)),p);
/* ---------------- materiales y piezas 3D ---------------- */
const MAT=(c,o={})=>new THREE.MeshStandardMaterial({color:c,roughness:0.55,metalness:0.12,...o});
const mAlu=MAT(0xc3c8cc,{metalness:0.55,roughness:0.35}),mAluD=MAT(0x8d949a,{metalness:0.5,roughness:0.4}),mBlk=MAT(0x202326,{roughness:0.6}),mBelt=MAT(0x1b1c1e,{roughness:0.95}),
 mWhite=MAT(0xeef0f1,{roughness:0.4}),mBlue=MAT(0x2c6fb7,{roughness:0.4}),mTube=MAT(0xf2f4f6,{transparent:true,opacity:0.35,roughness:0.1,depthWrite:false}),mSteel=MAT(0xd4d8db,{metalness:0.8,roughness:0.25}),
 mRed=MAT(0xd0242b),mGreen=MAT(0x1f9d4a),mYel=MAT(0xf2c418),mGrey=MAT(0x5a6066);
function bx(par,w,d,h,mat,x,y,z){const m=new THREE.Mesh(new THREE.BoxGeometry(w,d,h),mat);m.position.set(x,y,z);m.castShadow=m.receiveShadow=true;par.add(m);return m}
function cy(par,r,l,mat,x,y,z,ax='z'){const m=new THREE.Mesh(new THREE.CylinderGeometry(r,r,l,24),mat);if(ax==='z')m.rotation.x=PI/2;else if(ax==='x')m.rotation.z=PI/2;m.position.set(x,y,z);m.castShadow=m.receiveShadow=true;par.add(m);return m}
function led(par,x,y,z,col=0xffc400){const m=new THREE.Mesh(new THREE.SphereGeometry(0.0028,10,8),new THREE.MeshStandardMaterial({color:0x444444,emissive:0,roughness:0.3}));m.position.set(x,y,z);par.add(m);m.userData.on=col;return m}
const setLed=(m,on)=>{if(!m)return;const c=on?m.userData.on:0;if(m.material.emissive.getHex()!==c){m.material.emissive.setHex(c);m.material.color.setHex(on?m.userData.on:0x444444)}};
/* ---------------- tipos de estación ---------------- */
// Cotas de la estación de distribución/cinta en su sistema local (m), medidas en la animación 3D de Festo Didactic:
// origen en el centro de la cara superior de la placa perfilada de 350 × 700 mm; X a lo largo de la cinta, que cruza la placa
// (la pieza avanza hacia −X), Y a lo largo de la placa (almacén en −Y, pupitre en +Y), Z hacia arriba.
// Cinta de 350 mm; el almacén empuja la pieza 100 mm en +Y hasta el centro de la cinta; el separador y el sensor de inicio están aguas arriba.
const DI={L:0.35,W:0.70,PH:0.03,bx0:-0.175,bx1:0.175,by:-0.022,bz:0.117,mz:0.121,magX:0.008,magY:-0.121,stroke:0.10,sepX:0.10,sepY:0.047,sepStop:0.128,i0X:0.135,i1X:0.008,i2X:-0.138,con:[0,0.25]};
const IO_DIST={
 I:[['B_inicio','Pieza al inicio de la cinta (delante del separador)','I0'],['B_medio','Pieza en posición intermedia (donde entrega el almacén)','I1'],['B_fin_libre','La pieza NO está al final de la cinta (barrera de luz)','I2'],null,
  ['Corredera_atras','Corredera retraída','I4'],['Corredera_delante','Corredera extendida','I5'],['Almacen_vacio','Almacén vacío','I6'],['Sig_lista','Estación siguiente lista (simulador)','I7'],
  ['Marcha','Pupitre: pulsador MARCHA (START, NA)','I1.0'],['Paro','Pupitre: pulsador PARO (STOP, NC: 0 = pulsado)','I1.1'],['Auto','Pupitre: llave AUTO/MAN (1 = automático)','I1.2'],['Rearme','Pupitre: pulsador REARME (RESET)','I1.3'],null,['Seta','Parada de emergencia (1 = desenclavada)','I1.5'],null,null],
 Q:[['Cinta_adelante','Cinta avanza (hacia el final)','Q0'],['Cinta_atras','Cinta retrocede','Q1'],['Separador','Avance del separador (retiene la pieza)','Q2'],null,['Corredera','Avance de la corredera (expulsar pieza)','Q4'],null,null,['Lista','Estación lista para recibir (simulador)','Q7'],
  ['L_marcha','Pupitre: piloto de MARCHA','Q1.0'],['L_rearme','Pupitre: piloto de REARME','Q1.1'],['L_Q1','Pupitre: piloto Q1','Q1.2'],['L_Q2','Pupitre: piloto Q2','Q1.3'],null,null,null,null]};
const SYSLINK={I:[13,14,15,16,17,18,19,20],Q:[1,2,3,4,5,6,7,8]};
const WIRABLE_I=[3,7,12,14,15];   // entradas libres a las que se puede cablear una señal de los robots u otras estaciones
const ref=i=>(i<8?'0.':'1.')+(i%8);
function demoProg(){const u=GRAF.uid;
 const s=(n,x,y,acts,cmt,init)=>({id:'s'+n,n,init:!!init,x,y,acts,cmt}),t=(id,x,y,cond,up,dn,cmt)=>({id,x,y,cond,up:up.map(n=>'s'+n),dn:dn.map(n=>'s'+n),cmt:cmt||''});
 return{charts:[
  {name:'G1',cmt:'Modos de marcha',steps:[s(0,200,60,'L_rearme\nF/G2:{10}','Esperando rearme',1),s(1,200,180,'F/G2:{10}','Rearme'),s(2,200,300,'L_marcha','Preparada'),s(3,200,420,'L_Q1 ? Almacen_vacio','Ciclo')],
   trans:[t('t0',200,120,'↑Rearme & Seta',[0],[1]),t('t1',200,240,'Corredera_atras & B_fin_libre & t/X1/1s',[1],[2]),t('t2',200,360,'↑Marcha',[2],[3]),
    t('t3',200,480,'!Paro | !Auto & X14',[3],[2],'fin de ciclo'),t('t4',620,240,'!Seta',[1],[0],'emergencia'),t('t5',620,360,'!Seta',[2],[0]),t('t6',620,480,'!Seta',[3],[0])]},
  {name:'G2',cmt:'Producción',steps:[s(10,200,60,'','Reposo',1),s(11,200,180,'Corredera','Expulsar'),s(12,200,300,'','Retroceder'),s(13,200,420,'Cinta_adelante','Transportar'),s(14,200,540,'','Al final'),s(15,200,660,'Cinta_adelante','Entregar')],
   trans:[t('t10',200,120,'X3 & !Almacen_vacio & !B_medio',[10],[11]),t('t11',200,240,'Corredera_delante',[11],[12]),t('t12',200,360,'Corredera_atras',[12],[13]),t('t13',200,480,'!B_fin_libre',[13],[14]),
    t('t14',200,600,'Sig_lista',[14],[15],'siguiente lista'),t('t15',200,720,'B_fin_libre & t/X15/1s',[15],[10]),t('t16',440,600,'B_fin_libre',[14],[10],'retirada')]}]}}
const TYPES={dist:{name:'Distribución/cinta',ref:'8034566',io:IO_DIST,demo:demoProg,
 init(s){Object.assign(s,{stack:[],fx:null,push:0,cyl:0,belt:[],bpos:0,sep:0,air:true,btn:{start:0,stop:0,reset:0},key:1,estop:0,nextReady:0,cylT:s.cylT||0.5,beltV:s.beltV||0.12})},
 build:buildDist,tick:tickDist,sensors:sensDist,accept:acceptDist,outPt:s=>l2w(s,[DI.bx0-0.01,DI.by,DI.bz]),inPt:s=>l2w(s,[DI.bx1-0.02,DI.by,DI.bz]),
 surfaces:surfDist,wpPose:poseDist,grabFrom:grabDist}};
/* ---------------- estaciones ---------------- */
const LS='ur3sim.mps';
const ST=[];let SEL=0;const ENG=new Map();
function newStation(type,o={}){const n=ST.length+1;const s={id:'M'+n,n,type,name:o.name||('Estación '+n),x:o.x??0.15,y:o.y??-0.40,z:o.z??0.03,a:o.a??-PI/2,sup:o.sup||'mesa',mode:o.mode||'graf',ib:o.ib??0,qb:o.qb??0,inst:o.inst||'',prog:o.prog||TYPES[type].demo(),
  I:Array(16).fill(0),Q:Array(16).fill(0),Qm:Array(16).fill(0),Qplc:Array(16).fill(0),force:{},wIn:Array(16).fill(0),run:false,cylT:o.cylT,beltV:o.beltV};
 TYPES[type].init(s);ST.push(s);TYPES[type].build(s);const E=GRAF.Engine();ENG.set(s.id,E);recompile(s);return s}
function recompile(s){const sym=symMap(s);const cp=GRAF.compile(s.prog,sym);const E=ENG.get(s.id);const wasRun=E.run;E.load(cp);if(wasRun&&!cp.errs.length){/* sigue con la nueva versión */E.reset()}else if(cp.errs.length)E.stop();s.cp=cp;if(UI.ed&&ST[SEL]===s)UI.ed.setErrs(cp.errs);return cp}
function symMap(s){const io=TYPES[s.type].io,m={};io.I.forEach((x,i)=>{if(x)m[x[0].toLowerCase()]='I'+ref(i)});io.Q.forEach((x,i)=>{if(x)m[x[0].toLowerCase()]='Q'+ref(i)});return m}
function symList(s){const io=TYPES[s.type].io,o=[];io.I.forEach((x,i)=>{if(x)o.push([x[0],'I'+ref(i),T(x[1])])});io.Q.forEach((x,i)=>{if(x)o.push([x[0],'Q'+ref(i),T(x[1])])});return o}
/* ---------------- 3D de la estación de distribución ---------------- */
function beltTex(){const c=document.createElement('canvas');c.width=64;c.height=16;const g=c.getContext('2d');g.fillStyle='#1c1d1f';g.fillRect(0,0,64,16);g.fillStyle='#2b2d30';for(let i=0;i<64;i+=8)g.fillRect(i,0,3,16);
 const t=new THREE.CanvasTexture(c);t.wrapS=t.wrapT=THREE.RepeatWrapping;t.repeat.set(12,1);return t}
const mPanel=MAT(0xd3d6d9,{roughness:0.5}),mDoor=MAT(0x1d4f6e,{roughness:0.45}),mTubeG=MAT(0xa9aeb3,{roughness:0.45,metalness:0.2}),mCab=MAT(0x111214,{roughness:0.7});
function buildDist(s){const G=new THREE.Group();G.position.set(s.x,s.y,s.z);G.rotation.z=s.a;rg.add(G);s.G=G;const V=s.V={};
 const{bz,by,mz,magX,magY}=DI;
 // placa perfilada de 350 × 700 mm con ranuras cada 50 mm (las ranuras van a lo ancho, como en la estación real)
 bx(G,DI.L,DI.W,DI.PH,mAlu,0,0,-DI.PH/2);for(let k=-7;k<=6;k++)bx(G,DI.L,0.008,0.0012,mAluD,0,k*0.05+0.025,0.0006);
 for(const sg of[-1,1])bx(G,0.004,DI.W,DI.PH+0.002,mBlk,sg*(DI.L/2-0.002),0,-DI.PH/2);
 if(s.sup==='carro')buildCart(G,s);
 /* ---- cinta 350 mm: perfiles, banda, rodillos, guías, patas, motorreductor y controlador ---- */
 const bl=DI.bx1-DI.bx0;
 for(const sg of[-1,1]){bx(G,bl-0.004,0.004,0.04,mAlu,0,by+sg*0.019,bz-0.024);bx(G,bl-0.004,0.002,0.006,mAluD,0,by+sg*0.0215,bz-0.006)}
 const tex=beltTex();V.tex=tex;const mB=new THREE.MeshStandardMaterial({map:tex,roughness:0.95});
 bx(G,bl-0.024,0.03,0.003,mB,0,by,bz-0.0015);bx(G,bl-0.05,0.03,0.003,mBelt,0,by,bz-0.04);
 for(const x of[DI.bx0+0.012,DI.bx1-0.012]){cy(G,0.0195,0.03,mBelt,x,by,bz-0.0195,'y');for(const sg of[-1,1])cy(G,0.006,0.004,mSteel,x,by+sg*0.0215,bz-0.0195,'y')}
 // guías laterales; en el lado del almacén se cortan donde entra la pieza
 bx(G,bl-0.01,0.008,0.016,mAluD,0,by+0.0265,bz-0.003);
 const g0=magX-0.028,g1=magX+0.028;bx(G,g0-DI.bx0-0.005,0.008,0.016,mAluD,(DI.bx0+0.005+g0)/2,by-0.0265,bz-0.003);bx(G,DI.bx1-0.005-g1,0.008,0.016,mAluD,(DI.bx1-0.005+g1)/2,by-0.0265,bz-0.003);
 bx(G,0.042,0.008,0.003,mAluD,magX,by-0.0265,mz-0.0015);   // puente de transferencia del almacén a la cinta
 for(const x of[-0.118,0.118]){bx(G,0.003,0.04,bz-0.044,mAluD,x,by,(bz-0.044)/2);bx(G,0.035,0.05,0.003,mAluD,x,by,0.0015);bx(G,0.022,0.04,0.003,mAluD,x+(x>0?-0.011:0.011),by,bz-0.045)}
 // motorreductor 374134 bajo la cinta, en el lado del almacén, con la polea motriz en el centro
 cy(G,0.022,0.086,mGrey,-0.084,-0.067,0.025,'x');cy(G,0.019,0.012,mBlk,-0.132,-0.067,0.025,'x');bx(G,0.053,0.02,0.06,mGrey,-0.02,-0.069,0.045);
 cy(G,0.015,0.032,mBlk,-0.021,by,0.042,'y');bx(G,0.09,0.003,0.05,mAluD,-0.02,by-0.018,0.05);
 // controlador de motor 8064398 (22,5 × 75 × 105 mm) en el lado opuesto
 bx(G,0.075,0.023,0.105,mGrey,-0.107,0.0365,0.062);for(let k=0;k<6;k++)bx(G,0.003,0.002,0.03,mAluD,-0.135+k*0.006,0.049,0.03);
 bx(G,0.05,0.005,0.012,mWhite,-0.095,0.0485,0.1);V.mcL=led(G,-0.08,0.049,0.085,0x22dd44);V.mcR=led(G,-0.09,0.049,0.085,0xffaa00);
 /* ---- sensores: fibra óptica al inicio (I0) y en la posición intermedia (I1), barrera de luz al final (I2) ---- */
 V.s0=sensHead(G,DI.i0X,by-0.034,-1,mBlk);V.s1=sensHead(G,DI.i1X,by+0.034,1,mBlk);V.s2=sensHead(G,DI.i2X,by-0.034,-1,mBlk);sensHead(G,DI.i2X,by+0.034,1,mBlk);
 const beam=new THREE.Mesh(new THREE.CylinderGeometry(0.0008,0.0008,0.06,6),new THREE.MeshBasicMaterial({color:0xff2020,transparent:true,opacity:0.7}));beam.position.set(DI.i2X,by,bz+0.008);G.add(beam);V.beam=beam;
 /* ---- separador: imán giratorio 665109 con palanca, encima de la cinta, aguas arriba del almacén ---- */
 bx(G,0.045,0.003,0.075,mAluD,DI.sepX-0.045,by+0.044,0.05);bx(G,0.045,0.03,0.003,mAluD,DI.sepX-0.022,DI.sepY-0.005,bz-0.025);
 cy(G,0.022,0.025,mBlk,DI.sepX,DI.sepY,bz-0.012,'z');cy(G,0.006,0.012,mSteel,DI.sepX,DI.sepY,bz+0.004,'z');
 const pv=new THREE.Group();pv.position.set(DI.sepX,DI.sepY,bz+0.009);G.add(pv);bx(pv,0.014,0.084,0.004,mAluD,0,-0.038,0);bx(pv,0.006,0.012,0.012,mAluD,0,-0.074,-0.006);V.sep=pv;
 bx(G,0.032,0.012,0.038,mGrey,DI.sepX-0.043,by+0.05,0.036);bx(G,0.032,0.0125,0.008,mRed,DI.sepX-0.043,by+0.05,0.044);bx(G,0.032,0.0125,0.008,mBlue,DI.sepX-0.043,by+0.05,0.033);
 V.sepL=led(G,DI.sepX+0.026,DI.sepY,bz-0.006);
 /* ---- almacén apilador: soporte, bloque base con canal, tubo, cilindro y corredera ---- */
 const y0=-0.266,y1=-0.054,yc=(y0+y1)/2,yl=y1-y0,zb=0.078,ch=0.027;
 for(const x of[-0.028,0.064])bx(G,0.003,yl,zb,mAluD,x,yc,zb/2);
 bx(G,0.134,0.003,0.17,mAluD,0.0,-0.2895,0.085);bx(G,0.134,0.233,0.003,mAluD,0,-0.1765,0.0015);
 bx(G,0.087,yl,mz-zb,mBlk,0.0185,yc,(zb+mz)/2);bx(G,0.012,yl,ch,mBlk,-0.019,yc,mz+ch/2);bx(G,0.033,yl,ch,mBlk,0.0455,yc,mz+ch/2);
 const zt=0.183,tz=mz+ch,th=zt-tz,tc=(tz+zt)/2,hy0=magY-0.025,hy1=magY+0.025;
 bx(G,0.087,hy0-y0,th,mBlk,0.0185,(y0+hy0)/2,tc);bx(G,0.087,y1-hy1,th,mBlk,0.0185,(hy1+y1)/2,tc);
 bx(G,magX-0.025+0.025,0.05,th,mBlk,(-0.025+magX-0.025)/2,magY,tc);bx(G,0.062-(magX+0.025),0.05,th,mBlk,(0.062+magX+0.025)/2,magY,tc);
 // tubo de 50 × 50 mm con ranura delante y detrás para ver las piezas, y boca más ancha arriba
 const tt=0.303,hT=tt-zt,cT=(zt+tt)/2;
 for(const sx of[-1,1])bx(G,0.004,0.05,hT,mTubeG,magX+sx*0.0255,magY,cT);
 for(const sy of[-1,1])for(const sx of[-1,1])bx(G,0.019,0.004,hT,mTubeG,magX+sx*0.0155,magY+sy*0.0255,cT);
 for(const sy of[-1,1])bx(G,0.05,0.004,0.012,mTubeG,magX,magY+sy*0.0255,zt+0.006);
 for(const sx of[-1,1])bx(G,0.006,0.066,0.04,mTubeG,magX+sx*0.03,magY,tt-0.02);for(const sy of[-1,1])bx(G,0.054,0.006,0.04,mTubeG,magX,magY+sy*0.03,tt-0.02);
 // cilindro DSNU de doble efecto fuera del bloque, con detectores SME-8 y horquilla blanca
 const cz=mz+ch/2;cy(G,0.011,0.11,mSteel,0.077,-0.215,cz,'y');bx(G,0.024,0.012,0.024,mAluD,0.077,-0.154,cz);bx(G,0.024,0.012,0.024,mAluD,0.077,-0.276,cz);
 cy(G,0.003,0.012,mBlue,0.077,-0.148+0.004,cz+0.014,'z');cy(G,0.003,0.012,mBlue,0.077,-0.282,cz+0.014,'z');
 V.rd0=reed(G,0.077,-0.258,cz+0.012);V.rd1=reed(G,0.077,-0.175,cz+0.012);
 const pu=new THREE.Group();G.add(pu);V.pu=pu;
 bx(pu,0.038,0.10,0.02,mSteel,magX,-0.05,mz+0.012);bx(pu,0.07,0.008,0.008,mSteel,0.042,-0.008,cz);
 cy(pu,0.004,0.12,mSteel,0.077,-0.06,cz,'y');bx(pu,0.02,0.018,0.02,mWhite,0.077,-0.004,cz);
 V.emp=led(G,-0.0265,magY,mz+0.012,0xff3030);cy(G,0.005,0.006,mBlue,-0.0265,magY+0.012,mz+0.012,'x');  // barrera «almacén vacío»
 // terminal de válvulas VAVE-L1 en el soporte del almacén
 bx(G,0.05,0.018,0.042,mGrey,0.03,-0.301,0.12);bx(G,0.05,0.019,0.009,mRed,0.03,-0.301,0.131);bx(G,0.05,0.019,0.009,mBlue,0.03,-0.301,0.12);V.vL=led(G,0.03,-0.311,0.136);
 /* ---- válvula de arranque con filtro regulador y manómetro ---- */
 bx(G,0.085,0.065,0.003,mAluD,-0.115,-0.30,0.0015);bx(G,0.065,0.003,0.13,mAluD,-0.115,-0.2665,0.065);
 cy(G,0.017,0.105,mBlk,-0.115,-0.311,0.075,'z');bx(G,0.076,0.04,0.03,mBlk,-0.12,-0.311,0.142);cy(G,0.015,0.048,mBlk,-0.115,-0.311,0.18,'z');
 cy(G,0.02,0.01,mWhite,-0.115,-0.336,0.142,'y');bx(G,0.002,0.002,0.014,mRed,-0.112,-0.342,0.145);cy(G,0.006,0.02,mBlue,-0.08,-0.311,0.142,'x');
 // terminal de E/S SysLink
 bx(G,0.07,0.05,0.02,mBlue,0.11,0.13,0.01);bx(G,0.05,0.012,0.012,mBlk,0.11,0.155,0.025);
 /* ---- pupitre de mando: en la mesa, una caja sobre la placa; en el carro, en el frontal como en la estación real ---- */
 const C=new THREE.Group();G.add(C);
 if(s.sup==='carro'){C.position.set(0,DI.W/2+0.006,-0.105);C.rotation.x=-PI/2;bx(C,0.306,0.13,0.006,mCab,0,0,0.003)}else C.position.set(DI.con[0],DI.con[1],0);
 bx(C,0.17,0.085,0.05,mGrey,0,0,0.025);bx(C,0.17,0.085,0.004,mAluD,0,0,0.052);
 const btn=(k,x,y,mat,r=0.008)=>{const m=cy(C,r,0.012,mat,x,y,0.058,'z');m.userData.mps={s:s.id,b:k};const l=led(C,x,y,0.0645,0xffffff);l.userData.mps={s:s.id,b:k};return{m,l}};
 V.bStart=btn('start',-0.06,0.015,mWhite);V.bStop=btn('stop',-0.035,0.015,mRed);V.bReset=btn('reset',-0.01,0.015,mBlue);V.lQ1=led(C,0.015,0.02,0.056,0xffffff);V.lQ2=led(C,0.035,0.02,0.056,0xffffff);
 const ky=bx(C,0.014,0.014,0.008,mBlk,-0.06,-0.02,0.058);ky.userData.mps={s:s.id,b:'key'};V.key=bx(C,0.003,0.012,0.006,mYel,-0.06,-0.02,0.064);V.key.userData.mps={s:s.id,b:'key'};
 bx(C,0.035,0.035,0.004,mYel,0.055,-0.015,0.056);const es=cy(C,0.013,0.014,mRed,0.055,-0.015,0.065,'z');es.userData.mps={s:s.id,b:'estop'};V.es=es;
 G.traverse(o=>{if(!o.userData.mps)o.userData.mpsSt=s.id})}
// carro de la estación: armario de chapa con puerta, ruedas y el pupitre en el frontal
function buildCart(G,s){const h=Math.max(0.4,s.z+0.76),z0=-DI.PH,W=DI.L-0.006,Lc=DI.W-0.014,hp=h-DI.PH-0.075,zc=z0-hp/2;
 bx(G,W,Lc,0.02,mGrey,0,0,z0-0.01);
 for(const sx of[-1,1])bx(G,0.004,Lc,hp,mPanel,sx*W/2,0,zc);
 bx(G,W,0.004,hp,mDoor,0,-Lc/2,zc);bx(G,0.02,0.012,0.14,mBlk,W/2-0.05,-Lc/2-0.007,zc);
 bx(G,W,0.004,hp,mPanel,0,Lc/2,zc);
 bx(G,W,Lc,0.03,mGrey,0,0,-h+0.06);
 for(const[x,y]of[[-0.12,-0.29],[0.12,-0.29],[-0.12,0.29],[0.12,0.29]]){bx(G,0.04,0.04,0.012,mGrey,x,y,-h+0.044);cy(G,0.024,0.018,mBlk,x,y,-h+0.024,'x')}}
function sensHead(G,x,y,side,mat){const g=new THREE.Group();g.position.set(x,y,DI.bz+0.005);G.add(g);
 bx(g,0.012,0.012,0.012,mat,0,0,0);bx(g,0.02,0.006,0.03,mAluD,0,side*0.008,-0.012);const c=cy(g,0.0015,0.06,mBlk,0,side*0.03,0.01,'y');c.rotation.x=PI/2-side*0.35;
 return led(g,0,side*0.003,0.008)}
function reed(G,x,y,z){bx(G,0.006,0.02,0.005,mBlue,x,y,z);return led(G,x,y,z+0.004)}
/* ---------------- física de la estación de distribución ---------------- */
function sensDist(s){const I=Array(16).fill(0);const on=x=>s.belt.some(b=>Math.abs(b.x-x)<0.016);
 I[0]=on(DI.i0X)?1:0;I[1]=on(DI.i1X)||s.fx&&s.push>0.07?1:0;I[2]=s.belt.some(b=>Math.abs(b.x-DI.i2X)<WR)?0:1;
 I[4]=s.cyl<0.03?1:0;I[5]=s.cyl>0.97?1:0;I[6]=!s.fx&&!s.stack.length?1:0;I[7]=s.nextReady?1:0;
 I[8]=s.btn.start?1:0;I[9]=s.btn.stop?0:1;I[10]=s.key?1:0;I[11]=s.btn.reset?1:0;I[13]=s.estop?0:1;return I}
function tickDist(s,dt,Q){// Q: salidas efectivas (ya cortadas por la seta)
 // cilindro: válvula 5/2 monoestable; sin aire no se mueve
 const want=Q[4]?1:0;if(s.air){const v=dt/Math.max(0.1,s.cylT);let nc=want?Math.min(1,s.cyl+v):Math.max(0,s.cyl-v);
  // la pieza que empuja no puede entrar si en la cinta hay otra delante de la salida
  if(s.fx&&nc>s.cyl){const pf=DI.magY-WR+nc*DI.stroke,wy=Math.max(DI.magY,pf+WR);const block=s.belt.some(b=>Math.abs(b.x-DI.magX)<2*WR-0.001);if(block&&wy>DI.by-2*WR){nc=Math.min(nc,(DI.by-3*WR-(DI.magY-WR))/DI.stroke);nc=Math.max(nc,s.cyl)}}
  s.cyl=nc}
 const pf=DI.magY-WR+s.cyl*DI.stroke;
 if(s.fx){s.push=Math.max(s.push,pf+WR-DI.magY);if(DI.magY+s.push>=DI.by-0.004){const w=WP.find(x=>x.id===s.fx);if(w){w.loc={k:'belt',s:s.id,x:DI.magX};s.belt.push({id:w.id,x:DI.magX})}s.fx=null;s.push=0}}
 if(!s.fx&&s.stack.length&&s.cyl<0.15){s.fx=s.stack.shift();s.push=0;const w=WP.find(x=>x.id===s.fx);if(w)w.loc={k:'fx',s:s.id}}
 // separador (imán giratorio 45°)
 s.sep+=((Q[2]?1:0)-s.sep)*Math.min(1,dt/0.04);
 // cinta: controlador de motor (horario/antihorario, las dos a la vez = parada rápida)
 const dir=Q[0]&&!Q[1]?-1:Q[1]&&!Q[0]?1:0,v=dir*s.beltV;s.bpos+=v*dt;
 if(dir){const list=s.belt.slice().sort((a,b)=>dir<0?a.x-b.x:b.x-a.x);let prev=null;const gone=[];
  for(const b of list){let x=b.x+v*dt;
   if(dir<0){if(prev)x=Math.max(x,prev.x+2*WR);if(s.sep>0.5&&b.x>=DI.sepStop-0.004)x=Math.max(x,DI.sepStop)}
   else{x=Math.min(x,DI.bx1-WR-0.002);if(prev)x=Math.min(x,prev.x-2*WR);if(s.sep>0.5&&b.x<=DI.sepStop-2*WR-0.012)x=Math.min(x,DI.sepStop-2*WR-0.016)}
   b.x=x;prev=b;if(x<DI.bx0-0.004)gone.push(b)}
  for(const b of gone){s.belt=s.belt.filter(o=>o!==b);const w=WP.find(o=>o.id===b.id);if(w)handOver(s,w)}}
 // la pieza que se empuja no puede atravesar una pieza de la cinta (en retroceso)
}
function handOver(s,w){const p=TYPES[s.type].outPt(s);for(const o of ST)if(o!==s&&TYPES[o.type].accept(o,w,p))return;
 // cae: al borde de la placa, o al suelo si no hay nada debajo
 const lp=[DI.bx0-0.025,DI.by,0],wp=l2w(s,lp);w.loc={k:'free',x:wp[0],y:wp[1],z:0,a:s.a};w.loc.z=supportZ(wp[0],wp[1],wp[2]+0.2,w)}
function acceptDist(s,w,p){const l=w2l(s,p);if(Math.abs(l[1]-DI.by)<0.03&&Math.abs(l[2]-DI.bz)<0.04&&l[0]>DI.bx1-0.06&&l[0]<DI.bx1+0.05){if(s.belt.some(b=>b.x>DI.bx1-WR-0.002-2*WR))return false;
  const x=DI.bx1-WR-0.002;w.loc={k:'belt',s:s.id,x};s.belt.push({id:w.id,x});return true}return false}
function poseDist(s,w){const L=w.loc;if(L.k==='belt'){const b=s.belt.find(o=>o.id===w.id);return[b?b.x:L.x,DI.by,DI.bz]}
 if(L.k==='fx')return[DI.magX,DI.magY+s.push,DI.mz];if(L.k==='mag'){const i=s.stack.indexOf(w.id);return[DI.magX,DI.magY,DI.mz+WH*(i+1)]}return null}
function surfDist(s,l){// altura (local) de la superficie debajo de un punto local, o null si está fuera de la placa
 if(Math.abs(l[0])>DI.L/2||Math.abs(l[1])>DI.W/2)return null;if(l[0]>DI.bx0&&l[0]<DI.bx1&&Math.abs(l[1]-DI.by)<0.03)return{z:DI.bz,belt:true};
 if(Math.abs(l[0]-DI.magX)<0.025&&Math.abs(l[1]-DI.magY)<0.025)return{z:DI.mz+WH*(s.stack.length+(s.fx?1:0)),mag:true};
 if(l[0]>-0.025&&l[0]<0.062&&l[1]>-0.266&&l[1]<-0.054)return{z:0.183};
 if(s.sup!=='carro'&&Math.abs(l[0]-DI.con[0])<0.085&&Math.abs(l[1]-DI.con[1])<0.045)return{z:0.07};return{z:0}}
function grabDist(s,w){if(w.loc.k==='belt'){s.belt=s.belt.filter(b=>b.id!==w.id);return true}if(w.loc.k==='mag'&&s.stack[s.stack.length-1]===w.id){s.stack.pop();return true}return false}
/* ---------------- dónde cae una pieza suelta ---------------- */
const TABLE={x0:-0.35,x1:0.75,y0:-0.6,y1:0.6};
function supportZ(x,y,zTop,w){let best=-0.76;// suelo
 if(U.surfZ){const z=U.surfZ(x,y);if(z!=null&&z<=zTop+0.002)best=Math.max(best,z)}else{
 if(x>TABLE.x0&&x<TABLE.x1&&y>TABLE.y0&&y<TABLE.y1)best=0;
 if(x>-0.3&&x<0.7&&y>0.75&&y<1.65)best=Math.max(best,0)}   // mesa del CR5
 for(const s of ST){const l=w2l(s,[x,y,zTop]);const r=TYPES[s.type].surfaces(s,l);if(r){const z=s.z+r.z;if(z<=zTop+0.002)best=Math.max(best,z)}}
 for(const o of WP)if(o!==w&&o.loc.k==='free'&&Math.hypot(o.loc.x-x,o.loc.y-y)<2*WR-0.004&&o.loc.z+WH<=zTop+0.002)best=Math.max(best,o.loc.z+WH);
 return best}
function dropAt(w,M){// M: matriz mundo (rg) del centro de la base de la pieza
 const p=[M[3],M[7],M[11]],a=Math.atan2(M[4],M[0]);
 for(const s of ST){const l=w2l(s,p),r=TYPES[s.type].surfaces(s,l);if(!r)continue;
  if(r.mag&&s.stack.length+(s.fx?1:0)<7&&l[2]>DI.mz-0.01){s.stack.push(w.id);w.loc={k:'mag',s:s.id};return 'mag'}
  if(r.belt&&l[2]>DI.bz-0.015&&l[2]<DI.bz+0.08&&l[0]>DI.bx0&&l[0]<DI.bx1-WR){if(s.belt.some(b=>Math.abs(b.x-l[0])<2*WR-0.002))break;s.belt.push({id:w.id,x:l[0]});w.loc={k:'belt',s:s.id,x:l[0]};return 'belt'}}
 w.loc={k:'free',x:p[0],y:p[1],z:supportZ(p[0],p[1],p[2]+0.003,w),a};return 'free'}
/* ---------------- pose de cada pieza y dibujo ---------------- */
function worldPose(w){const L=w.loc;if(L.k==='free')return K.mul(K.tr(L.x,L.y,L.z),K.rz(L.a||0));
 if(L.k==='held'){const M=U.heldM&&U.heldM('W'+w.id);return M||null}
 const s=ST.find(o=>o.id===L.s);if(!s)return null;const p=TYPES[s.type].wpPose(s,w);return p?K.mul(stM(s),K.tr(p[0],p[1],p[2])):null}
function draw(){for(const w of WP){const g=meshOf(w),M=worldPose(w);if(!M){g.visible=false;continue}g.visible=true;g.matrixAutoUpdate=false;
  // la pieza agarrada por un robot: su matriz es la del centro de la pieza; aquí se dibuja desde la base
  g.matrix.set(...(w.loc.k==='held'?K.mul(M,K.tr(0,0,-WH/2)):M));g.matrixWorldNeedsUpdate=true}
 for(const s of ST){const V=s.V;if(!V)continue;V.pu.position.y=DI.magY-WR+s.cyl*DI.stroke;V.sep.rotation.z=(1-s.sep)*PI/3;V.tex.offset.x=-s.bpos/(DI.bx1-DI.bx0)*12;
  setLed(V.s0,s.I[0]);setLed(V.s1,s.I[1]);setLed(V.s2,!s.I[2]);V.beam.visible=!!s.I[2];setLed(V.rd0,s.I[4]);setLed(V.rd1,s.I[5]);setLed(V.emp,!s.I[6]);setLed(V.vL,s.Qe[4]);setLed(V.sepL,s.sep>0.5);
  setLed(V.mcL,s.Qe[0]&&!s.Qe[1]);setLed(V.mcR,s.Qe[1]&&!s.Qe[0]);setLed(V.bStart.l,s.Qe[8]);setLed(V.bReset.l,s.Qe[9]);setLed(V.lQ1,s.Qe[10]);setLed(V.lQ2,s.Qe[11]);setLed(V.bStop.l,0);
  V.bStart.m.position.z=s.btn.start?0.054:0.058;V.bStop.m.position.z=s.btn.stop?0.054:0.058;V.bReset.m.position.z=s.btn.reset?0.054:0.058;V.key.rotation.z=s.key?PI/2:0;V.es.position.z=s.estop?0.061:0.067}}
/* ---------------- ciclo ---------------- */
let last=0,BR=null;
function tick(now){const t=now/1000;let dt=last?Math.min(0.1,t-last):0;last=t;
 for(const s of ST){const ty=TYPES[s.type],E=ENG.get(s.id);
  // pulsos de los pulsadores del pupitre
  for(const k in s.btn)if(s.btn[k]&&s.btnT&&s.btnT[k]&&t>s.btnT[k]){s.btn[k]=0;s.btnT[k]=0}
  const n=Math.max(1,Math.ceil(dt/0.02)),h=dt/n;
  for(let k=0;k<n;k++){const I=ty.sensors(s);for(const i of WIRABLE_I)if(s.wIn[i])I[i]=1;
   if(i7auto(s)!=null&&!s.wIn[7])I[7]=i7auto(s);
   for(const i in s.force)I[i]=s.force[i];s.I=I;
   let Q;if(s.mode==='graf'){Q=E.run?E.scan(I,t-dt+h*(k+1)).slice():Array(16).fill(0)}else if(s.mode==='plc')Q=s.Qplc.slice();else Q=s.Qm.slice();
   s.Q=Q;const Qe=Q.map((v,i)=>s.estop&&i<8?0:v?1:0);s.Qe=Qe;ty.tick(s,h,Qe)}
  if(!dt){s.I=ty.sensors(s);s.Q=s.Q||Array(16).fill(0);s.Qe=s.Qe||Array(16).fill(0)}}
 draw();bridgeTick(t);if(UI.open)uiTick(t)}
function i7auto(s){// si la salida de la cinta da a la entrada de otra estación, I0.7 = Q0.7 de esa estación
 const p=TYPES[s.type].outPt(s);for(const o of ST)if(o!==s){const l=w2l(o,p);if(o.type==='dist'&&Math.abs(l[1]-DI.by)<0.03&&l[0]>DI.bx1-0.06&&l[0]<DI.bx1+0.05&&Math.abs(l[2]-DI.bz)<0.04)return o.Qe&&o.Qe[7]?1:0}return null}
/* ---------------- robots: coger y soltar piezas ---------------- */
// Tw: matriz mundo del TCP (sistema de la mesa). Devuelve {id, w (ancho de la pieza en m), M (matriz mundo del centro)} o null.
function grab(by,Tw){if(Tw[10]>-0.95)return null;const p=[Tw[3],Tw[7],Tw[11]];let best=null;
 for(const w of WP){if(w.loc.k==='held'||w.loc.k==='fx')continue;const M=worldPose(w);if(!M)continue;const d=Math.hypot(M[3]-p[0],M[7]-p[1]),z=p[2]-M[11];
  if(d<0.012&&z>0.003&&z<WH+0.004&&(!best||d<best.d))best={w,d,M}}
 if(!best)return null;const w=best.w;
 if(w.loc.k!=='free'){const s=ST.find(o=>o.id===w.loc.s);if(!s||!TYPES[s.type].grabFrom(s,w))return null}
 const Mc=K.mul(best.M,K.tr(0,0,WH/2));w.loc={k:'held',by};return{id:'W'+w.id,w:2*WR,M:Mc}}
function release(id,Mc){const w=WP.find(x=>'W'+x.id===id);if(!w)return '';return dropAt(w,K.mul(Mc,K.tr(0,0,-WH/2)))}
function lost(id){const w=WP.find(x=>'W'+x.id===id);if(w&&w.loc.k==='held')delWp(w)}
/* ---------------- cableado con los robots (Instalación > Cableado de E/S) ---------------- */
function src(){const o=[];for(const s of ST){const io=TYPES[s.type].io;io.Q.forEach((x,i)=>{if(x)o.push([`MPS${s.n}.Q${ref(i)}`,`${s.name} · Q${ref(i)} ${x[0]}`])});io.I.forEach((x,i)=>{if(x)o.push([`MPS${s.n}.I${ref(i)}`,`${s.name} · I${ref(i)} ${x[0]}`])})}return o}
function dst(){const o=[];for(const s of ST)for(const i of WIRABLE_I){const x=TYPES[s.type].io.I[i];o.push([`MPS${s.n}.I${ref(i)}`,`${s.name} · I${ref(i)}${x?' '+x[0]:' (libre)'}`])}return o}
const parseId=id=>{const m=/^MPS(\d+)\.([IQ])([01])\.([0-7])$/.exec(id);if(!m)return null;const s=ST.find(o=>o.n===+m[1]);return s?{s,k:m[2],i:+m[3]*8+(+m[4])}:null};
function val(id){const p=parseId(id);if(!p)return false;return!!(p.k==='I'?p.s.I[p.i]:p.s.Qe&&p.s.Qe[p.i])}
function clearIn(){for(const s of ST)s.wIn.fill(0)}
function setIn(id){const p=parseId(id);if(p&&p.k==='I')p.s.wIn[p.i]=1}
/* ---------------- puente PLCSIM (Puente PLCSIM, puerto 8770) ---------------- */
const BRG={on:false,ws:null,ok:false,txt:'Desconectado',cpu:'',port:8770,lastTx:'',tRe:0,tTx:0};
function bridgeConnect(){if(BRG.ws)return;let ws;try{ws=new WebSocket('ws://127.0.0.1:'+BRG.port)}catch(e){BRG.txt='Error: '+e.message;return}BRG.ws=ws;BRG.txt='Conectando con el Puente PLCSIM…';
 ws.onopen=()=>{BRG.txt='Conectado con el puente';ws.send(JSON.stringify({t:'hola',kind:'mps',ver:1,st:ST.map(s=>({id:s.id,name:s.name,inst:s.inst,ib:s.ib,qb:s.qb,ni:2,nq:2}))}));BRG.lastTx=''};
 ws.onmessage=e=>{let m;try{m=JSON.parse(e.data)}catch{return}if(m.t==='info'){BRG.ok=!!m.ok;BRG.txt=m.txt||'';BRG.cpu=m.cpu||''}
  if(m.t==='in'&&m.st)for(const id in m.st){const s=ST.find(o=>o.id===id),b=m.st[id];if(!s||!Array.isArray(b))continue;for(let i=0;i<16;i++)s.Qplc[i]=(b[i>>3]>>(i&7))&1}
  if(m.t==='err'){BRG.txt=m.txt;BRG.ok=false}};
 ws.onclose=()=>{BRG.ws=null;BRG.ok=false;if(BRG.on)BRG.txt=T('Sin puente en')+' ws://127.0.0.1:'+BRG.port+'. '+T('Abre el Puente PLCSIM y marca «Estaciones MPS».');for(const s of ST)s.Qplc.fill(0)};ws.onerror=()=>{}}
function bridgeTick(t){if(!BRG.on){if(BRG.ws){BRG.ws.onclose=null;BRG.ws.close();BRG.ws=null;BRG.ok=false;BRG.txt='Desconectado';for(const s of ST)s.Qplc.fill(0)}return}
 if(!BRG.ws){if(t>BRG.tRe){BRG.tRe=t+3;bridgeConnect()}return}if(BRG.ws.readyState!==1)return;
 const st={};for(const s of ST){const b=[0,0];for(let i=0;i<16;i++)if(s.I[i])b[i>>3]|=1<<(i&7);st[s.id]=b}const j=JSON.stringify(st);if(j!==BRG.lastTx||t>BRG.tTx+0.2){BRG.lastTx=j;BRG.tTx=t;BRG.ws.send(JSON.stringify({t:'out',st}))}}
function bridgeHello(){if(BRG.ws&&BRG.ws.readyState===1)BRG.ws.send(JSON.stringify({t:'hola',kind:'mps',ver:1,st:ST.map(s=>({id:s.id,name:s.name,inst:s.inst,ib:s.ib,qb:s.qb,ni:2,nq:2}))}))}
/* ---------------- guardar / cargar ---------------- */
let svT=0;
function save(){clearTimeout(svT);svT=setTimeout(()=>{try{localStorage.setItem(LS,JSON.stringify({v:2,br:BRG.on,sel:SEL,st:ST.map(s=>({type:s.type,name:s.name,x:s.x,y:s.y,z:s.z,a:s.a,sup:s.sup,mode:s.mode,ib:s.ib,qb:s.qb,inst:s.inst,prog:s.prog,cylT:s.cylT,beltV:s.beltV,key:s.key,nextReady:s.nextReady,
  wp:WP.filter(w=>w.loc.s===s.id&&(w.loc.k==='mag'||w.loc.k==='fx')).sort((a,b)=>(a.loc.k==='fx'?-1:s.stack.indexOf(a.id))-(b.loc.k==='fx'?-1:s.stack.indexOf(b.id))).map(w=>w.col)})),free:WP.filter(w=>w.loc.k==='free').map(w=>({c:w.col,...w.loc}))}))}catch{}},300)}
function loadMag(s,cols){for(const c of cols){if(s.stack.length+(s.fx?1:0)>=7)break;const w={id:wpN++,col:c,loc:{k:'mag',s:s.id}};WP.push(w);s.stack.push(w.id)}}
// v1 → v2: la cinta pasó a cruzar la placa (como en la estación real); se gira la estación para que conserve su huella
function migrate1(o){o.a=(o.a||0)-PI/2;for(const c of(o.prog&&o.prog.charts)||[])for(const t of c.trans||[])if(t.cond==='X3 & !Almacen_vacio & !B_inicio')t.cond='X3 & !Almacen_vacio & !B_medio'}
function load(){let d=null;try{d=JSON.parse(localStorage.getItem(LS)||'null')}catch{}
 if(d&&Array.isArray(d.st)&&d.st.length){for(const o of d.st){if(!TYPES[o.type])continue;if((d.v||1)<2)migrate1(o);const s=newStation(o.type,o);s.key=o.key??1;s.nextReady=o.nextReady||0;loadMag(s,o.wp||[])}
  for(const f of d.free||[])if(COLS[f.c])WP.push({id:wpN++,col:f.c,loc:{k:'free',x:f.x,y:f.y,z:f.z,a:f.a||0}});BRG.on=!!d.br;SEL=Math.min(d.sel||0,ST.length-1)}
 else{const s=newStation('dist',{name:'Distribución'});loadMag(s,['r','n','p','r'])}
 for(const s of ST)if(s.mode==='graf'&&!s.cp.errs.length){ENG.get(s.id).start();s.run=true}}
/* ---------------- interfaz: entorno de la estación ---------------- */
const UI={open:false,tab:'graf',ed:null,sig:'',t:0};
const CSS=`#mpsEnv{position:fixed;inset:0;z-index:60;background:var(--bg);color:var(--ink);display:flex;flex-direction:column;font-size:15px}
#mpsEnv[hidden]{display:none}
.mp-top{display:flex;align-items:center;gap:8px;background:#0f5e8f;color:#fff;padding:6px 10px;min-height:54px;flex-wrap:wrap}
.mp-top button,.mp-top select{min-height:38px;border-radius:5px;border:1px solid #ffffff55;background:#ffffff1c;color:#fff;padding:0 12px;font-size:15px;cursor:pointer}
.mp-top select option{color:#000}.mp-top .ttl{font-weight:700;font-size:17px}.mp-top .sp{flex:1}
.mp-top .run{background:#1f9d4a;border-color:#1f9d4a}.mp-top .stp{background:#c62a2f;border-color:#c62a2f}
.mp-top .mp-st{font-size:13px;opacity:.95;display:flex;align-items:center;gap:6px}.mp-top select{width:auto;min-height:38px}.mp-top input[type=checkbox]{accent-color:#fff}
.mp-body{flex:1;display:flex;min-height:0}
.mp-left{width:min(42vw,560px);flex:none;display:flex;flex-direction:column;border-right:1px solid var(--line);min-height:0;background:var(--pan)}
.mp-v3{position:relative;flex:1;min-height:200px}.mp-v3 canvas{width:100%;height:100%;display:block;cursor:grab}
.mp-v3 .vb{position:absolute;left:6px;top:6px;display:flex;gap:4px}.mp-v3 .vb button{min-height:30px;padding:0 8px;border:1px solid var(--line);background:var(--pan);color:var(--ink);border-radius:4px;cursor:pointer;font-size:13px}
.mp-v3 .hint{position:absolute;left:6px;bottom:6px;font-size:12px;color:var(--mut);background:var(--pan);padding:2px 6px;border-radius:4px;opacity:.9}
.mp-con{border-top:1px solid var(--line);padding:8px;display:flex;flex-wrap:wrap;gap:8px;align-items:center}
.mp-con .pb{width:56px;height:56px;font-size:10px!important;border-radius:50%;border:3px solid #555;cursor:pointer;font-size:11px;font-weight:700;color:#fff;display:flex;align-items:center;justify-content:center;text-align:center;line-height:1.05;user-select:none;touch-action:none}
.mp-con .pb.on{box-shadow:0 0 12px 4px #fff7a8;outline:3px solid #ffe94d}
.mp-con .lmp{width:26px;height:26px;border-radius:50%;background:#555;border:2px solid #333;display:inline-block;vertical-align:middle}.mp-con .lmp.on{background:#fff6b0;box-shadow:0 0 10px 3px #ffe94d}
.mp-con .grp{display:flex;flex-direction:column;align-items:center;gap:2px;font-size:12px;color:var(--mut)}
.mp-con .es{width:60px;height:60px;border-radius:50%;background:#d0242b;border:6px solid #f2c418;cursor:pointer;color:#fff;font-weight:700;font-size:9px;padding:0}.mp-con .es.on{background:#7d0f13;transform:scale(.93)}
.mp-con .key{min-height:38px;padding:0 10px;border:1px solid var(--line);border-radius:5px;background:var(--soft);color:var(--ink);cursor:pointer}
.mp-mag{border-top:1px solid var(--line);padding:8px;display:flex;flex-wrap:wrap;gap:6px;align-items:center;font-size:14px}
.mp-mag button{min-height:34px;padding:0 10px;border:1px solid var(--line);border-radius:5px;background:var(--soft);color:var(--ink);cursor:pointer}
.mp-mag .sw{display:inline-block;width:14px;height:14px;border-radius:50%;vertical-align:-2px;margin-right:4px;border:1px solid #0005}
.mp-right{flex:1;display:flex;flex-direction:column;min-width:0;min-height:0}
.mp-tabs{display:flex;gap:2px;background:var(--soft);border-bottom:1px solid var(--line);padding:4px 6px 0;flex-wrap:wrap}
.mp-tabs button{border:0;background:transparent;color:var(--ink);padding:9px 14px;cursor:pointer;font-size:15px;border-radius:6px 6px 0 0}
.mp-tabs button[aria-selected=true]{background:var(--pan);font-weight:700;box-shadow:inset 0 3px 0 #0f5e8f}
.mp-pg{flex:1;min-height:0;overflow:auto;background:var(--pan)}.mp-pg.pad{padding:12px 16px}
.mp-pg h3{margin:14px 0 6px}.mp-pg p{margin:6px 0;line-height:1.45}
.mp-io{border-collapse:collapse;width:100%;font-size:14px}.mp-io th,.mp-io td{border-bottom:1px solid var(--line);padding:5px 6px;text-align:left;vertical-align:middle}
.mp-io th{background:var(--soft);position:sticky;top:0}.mp-io .v{width:34px;text-align:center}
.mp-io .b{display:inline-block;min-width:24px;padding:2px 0;border-radius:4px;background:var(--soft);border:1px solid var(--line);text-align:center;font-weight:700;font-family:ui-monospace,Consolas,monospace}
.mp-io .b.on{background:#1f9d4a;color:#fff;border-color:#1f9d4a}.mp-io .f{color:#b65c00;font-weight:700}
.mp-io button{min-height:28px;padding:0 6px;font-size:12.5px;border:1px solid var(--line);border-radius:4px;background:var(--pan);color:var(--ink);cursor:pointer}
.mp-io code{font-family:ui-monospace,Consolas,monospace}
.mp-f select{width:auto}.mp-f{display:grid;grid-template-columns:max-content 1fr;gap:8px 12px;align-items:center;max-width:640px}.mp-f input,.mp-f select{min-height:36px}
.mp-led{display:inline-block;width:12px;height:12px;border-radius:50%;background:#888;margin-right:6px;vertical-align:-1px}.mp-led.ok{background:#1f9d4a}.mp-led.w{background:#e0a000}.mp-led.e{background:#c62a2f}
.mp-btn{min-height:36px;padding:0 12px;border:1px solid var(--line);border-radius:5px;background:var(--soft);color:var(--ink);cursor:pointer;font-size:14px}.mp-btn.pri{background:#0f5e8f;color:#fff;border-color:#0f5e8f}
.mp-cards{display:flex;gap:10px;flex-wrap:wrap}.mp-card{border:1px solid var(--line);border-radius:8px;padding:10px 12px;min-width:200px;background:var(--soft)}
@media (max-width:900px){.mp-body{flex-direction:column}.mp-left{width:auto;height:45vh}}`;
const root=document.createElement('div');root.id='mpsEnv';root.hidden=true;root.setAttribute('role','dialog');root.setAttribute('aria-label','Estación MPS');
root.innerHTML=`<style>${CSS}</style><header class="mp-top"><button id="mpBack" title="Volver a la vista general de todos los equipos">← Vista general</button><span class="ttl">MPS</span><select id="mpSel" aria-label="Estación"></select>
 <label class="mp-st">Control: <select id="mpMode" aria-label="Quién controla la estación"><option value="graf">GRAFCET (en la página)</option><option value="plc">PLC (TIA Portal / PLCSIM)</option><option value="man">Manual (forzar salidas)</option></select></label>
 <button id="mpRun" class="run" title="Arrancar los grafcets desde la situación inicial">▶ Arrancar</button><button id="mpStop" class="stp" title="Parar los grafcets (salidas a 0)">■ Parar</button><span class="mp-st" id="mpSt"></span><span class="sp"></span>
 <label class="mp-st"><input type="checkbox" id="mpAir" checked> Aire 6 bar</label></header>
 <div class="mp-body"><div class="mp-left"><div class="mp-v3"><canvas id="mpView" aria-label="Vista 3D de la estación"></canvas><div class="vb"><button data-mv="iso">3D</button><button data-mv="top">Planta</button><button data-mv="front">Frente</button><button data-mv="cell">Célula</button></div><div class="hint">Clic en una pieza: retirarla a mano · clic en el pupitre: pulsar</div></div>
  <div class="mp-con" id="mpCon"></div><div class="mp-mag" id="mpMag"></div></div>
  <div class="mp-right"><nav class="mp-tabs" role="tablist"><button data-tab="graf">GRAFCET</button><button data-tab="io">Entradas y salidas</button><button data-tab="plc">PLC / PROFINET</button><button data-tab="cfg">Estación</button><button data-tab="help">Ayuda</button></nav>
   <div class="mp-pg" data-pg="graf"></div><div class="mp-pg pad" data-pg="io" hidden></div><div class="mp-pg pad" data-pg="plc" hidden></div><div class="mp-pg pad" data-pg="cfg" hidden></div><div class="mp-pg pad" data-pg="help" hidden></div></div></div>`;
document.body.appendChild(root);
const view3=$('#mpView'),R3=new THREE.WebGLRenderer({canvas:view3,antialias:true});R3.setPixelRatio(Math.min(devicePixelRatio,2));R3.shadowMap.enabled=true;R3.outputEncoding=THREE.sRGBEncoding;R3.setClearColor(0xeef2f5);
const cam3=new THREE.PerspectiveCamera(35,1,0.01,30);const orb={th:-0.9,ph:0.75,r:1.25,tg:new THREE.Vector3()};
function stCenterW(s){const p=l2w(s,[0,0,0.08]);return new THREE.Vector3(p[0],p[2],-p[1])}// rg está girado −90° en X
function applyCam3(){const s=ST[SEL];if(!s)return;const c=orb.cell?new THREE.Vector3(0.2,0.1,0.2):stCenterW(s);orb.tg.copy(c);cam3.position.set(c.x+orb.r*Math.cos(orb.ph)*Math.cos(orb.th),c.y+orb.r*Math.sin(orb.ph),c.z-orb.r*Math.cos(orb.ph)*Math.sin(orb.th));cam3.lookAt(c)}
(function(){let dn=null;view3.addEventListener('pointerdown',e=>{dn={x:e.clientX,y:e.clientY,th:orb.th,ph:orb.ph,m:false};view3.setPointerCapture(e.pointerId)});
 view3.addEventListener('pointermove',e=>{if(!dn)return;const dx=e.clientX-dn.x,dy=e.clientY-dn.y;if(Math.abs(dx)+Math.abs(dy)>4)dn.m=true;orb.th=dn.th-dx*0.008;orb.ph=Math.max(0.05,Math.min(1.5,dn.ph+dy*0.008));applyCam3()});
 view3.addEventListener('pointerup',e=>{const was=dn;dn=null;if(was&&!was.m)click3(e)});
 view3.addEventListener('wheel',e=>{e.preventDefault();orb.r=Math.max(0.3,Math.min(5,orb.r*Math.exp(e.deltaY*0.001)));applyCam3()},{passive:false})})();
root.querySelector('.vb').onclick=e=>{const b=e.target.closest('[data-mv]');if(!b)return;const s=ST[SEL];orb.cell=b.dataset.mv==='cell';const a=s?s.a:0;
 Object.assign(orb,{iso:{th:-0.9+a,ph:0.75,r:1.1},top:{th:-PI/2+a,ph:1.5,r:1.0},front:{th:-PI/2+a,ph:0.25,r:1.0},cell:{th:-0.6,ph:0.7,r:2.6}}[b.dataset.mv]);applyCam3()};
const rc=new THREE.Raycaster();
function hitObj(e,camera,el){const b=el.getBoundingClientRect();rc.setFromCamera(new THREE.Vector2((e.clientX-b.left)/b.width*2-1,-(e.clientY-b.top)/b.height*2+1),camera);
 const objs=[];for(const s of ST)if(s.G)objs.push(s.G);for(const g of wpMesh.values())objs.push(g);const h=rc.intersectObjects(objs,true)[0];if(!h)return null;
 let o=h.object;while(o&&!o.userData.mps&&o.userData.wp==null&&!o.userData.mpsSt)o=o.parent;return o?{o,distance:h.distance}:null}
function press(s,b){if(!s)return;const t=performance.now()/1000;s.btnT=s.btnT||{};
 if(b==='key'){s.key=s.key?0:1;save()}else if(b==='estop'){s.estop=s.estop?0:1}else{s.btn[b]=1;s.btnT[b]=t+0.35}}
function click3(e){const h=hitObj(e,cam3,view3);if(!h)return;const o=h.o;if(o.userData.mps){press(ST.find(s=>s.id===o.userData.mps.s),o.userData.mps.b);return}
 if(o.userData.wp!=null){const w=WP.find(x=>x.id===o.userData.wp);if(w&&w.loc.k!=='held'&&w.loc.k!=='fx'){if(w.loc.k!=='free'){const s=ST.find(x=>x.id===w.loc.s);if(s&&!TYPES[s.type].grabFrom(s,w))return}delWp(w);save()}}}
// clic en la vista principal (lo llama app3): pupitre → pulsar; resto de la estación → abrir el entorno
function hit(e,camera,el){const h=hitObj(e,camera,el);if(!h)return null;return{distance:h.distance,act:()=>{const o=h.o;if(o.userData.mps){press(ST.find(s=>s.id===o.userData.mps.s),o.userData.mps.b);return}if(o.userData.wp!=null)return;
  const id=o.userData.mpsSt;const i=ST.findIndex(s=>s.id===id);if(i>=0)SEL=i;openEnv()}}}
/* pupitre y almacén en 2D */
function renderCon(){const s=ST[SEL];if(!s)return;$('#mpCon').innerHTML=`<div class="grp"><div class="pb" data-pb="start" style="background:#e9ecee;color:#222;border-color:#999">MARCHA</div><span>I1.0 · Q1.0</span></div>
 <div class="grp"><div class="pb" data-pb="stop" style="background:#d0242b">PARO</div><span>I1.1 (NC)</span></div><div class="grp"><div class="pb" data-pb="reset" style="background:#2c6fb7">REARME</div><span>I1.3 · Q1.1</span></div>
 <div class="grp"><button class="key" data-pb="key">🔑 <b id="mpKey"></b></button><span>I1.2</span></div><div class="grp"><span><i class="lmp" id="mpQ1"></i> Q1</span><span><i class="lmp" id="mpQ2"></i> Q2</span><span>Q1.2 · Q1.3</span></div>
 <div class="grp"><button class="es" data-pb="estop" id="mpEs">PARADA</button><span>I1.5</span></div>`}
function renderMag(){const s=ST[SEL];if(!s)return;const n=s.stack.length+(s.fx?1:0);
 $('#mpMag').innerHTML=`<b>Almacén</b> <span class="notr">${n}/7</span>${Object.entries(COLS).map(([k,c])=>`<button data-mag="${k}" title="Meter una pieza ${c.n} en el tubo"><i class="sw" style="background:#${c.c.toString(16).padStart(6,'0')}"></i>+ ${c.n}</button>`).join('')}<button data-mag="clr" title="Vaciar el tubo del almacén">Vaciar</button><button data-mag="belt" title="Quitar todas las piezas de la cinta y las que están sueltas">Retirar piezas</button>
 <label title="Simula la señal de la estación siguiente (I0.7) si no hay otra estación conectada"><input type="checkbox" id="mpNext"${s.nextReady?' checked':''}> Estación siguiente lista</label>`}
$('#mpMag').addEventListener('click',e=>{const b=e.target.closest('[data-mag]');const s=ST[SEL];if(!b||!s)return;const k=b.dataset.mag;
 if(COLS[k])loadMag(s,[k]);if(k==='clr'){for(const id of s.stack.slice()){const w=WP.find(x=>x.id===id);if(w)delWp(w)}s.stack=[]}
 if(k==='belt'){for(const w of WP.slice())if(w.loc.k==='free'||w.loc.k==='belt'&&w.loc.s===s.id)delWp(w);s.belt=[]}renderMag();save()});
$('#mpMag').addEventListener('change',e=>{if(e.target.id==='mpNext'){ST[SEL].nextReady=e.target.checked?1:0;save()}});
(function(){const C=$('#mpCon');C.addEventListener('pointerdown',e=>{const b=e.target.closest('[data-pb]');const s=ST[SEL];if(!b||!s)return;const k=b.dataset.pb;if(k==='key'||k==='estop'){press(s,k);return}s.btn[k]=1;s.btnT=s.btnT||{};s.btnT[k]=0;C.setPointerCapture(e.pointerId);C._k=k});
 const up=()=>{const s=ST[SEL];if(s&&C._k){s.btn[C._k]=0;C._k=null}};C.addEventListener('pointerup',up);C.addEventListener('pointercancel',up)})();
/* pestañas */
function show(tab){UI.tab=tab;root.querySelectorAll('.mp-tabs [data-tab]').forEach(b=>b.setAttribute('aria-selected',b.dataset.tab===tab));root.querySelectorAll('[data-pg]').forEach(p=>p.hidden=p.dataset.pg!==tab);renderTab()}
root.querySelector('.mp-tabs').onclick=e=>{const b=e.target.closest('[data-tab]');if(b)show(b.dataset.tab)};
function renderTab(){const s=ST[SEL];if(!s)return;const pg=root.querySelector(`[data-pg="${UI.tab}"]`);
 if(UI.tab==='graf'){if(!UI.ed||UI.edS!==s){pg.innerHTML='';UI.ed=GRAF.Editor(pg,{prog:()=>s.prog,engine:()=>s.mode==='graf'?ENG.get(s.id):null,symList:()=>symList(s),readonly:()=>false,onChange:()=>{recompile(s);save()}});UI.edS=s;UI.ed.setErrs(s.cp.errs)}else UI.ed.render();return}
 if(UI.tab==='io')pg.innerHTML=ioPage(s);if(UI.tab==='plc')pg.innerHTML=plcPage(s);if(UI.tab==='cfg')pg.innerHTML=cfgPage(s);if(UI.tab==='help')pg.innerHTML=helpPage(s)}
function ioRows(s,k){const io=TYPES[s.type].io[k],base=k==='I'?s.ib:s.qb;return io.map((x,i)=>{const v=k==='I'?s.I[i]:s.Qe[i],forced=k==='I'&&s.force[i]!=null,wired=k==='I'&&s.wIn[i];
  const sl=i<8?SYSLINK[k][i]:'';const ctl=k==='I'?`<button data-fz="${i}" title="Forzar la entrada: automático → 1 → 0">${forced?'F='+s.force[i]:'Forzar'}</button>`:s.mode==='man'?`<button data-qm="${i}">${s.Qm[i]?'Poner a 0':'Poner a 1'}</button>`:'';
  return`<tr><td class="v"><span class="b${v?' on':''}">${v?1:0}</span></td><td><code class="notr">%${k}${base+(i>>3)}.${i&7}</code></td><td class="notr"><code>${k}${ref(i)}</code></td><td class="notr">${x?esc(x[0]):''}</td><td>${x?esc(x[1]):'<span class="mut">libre</span>'}${wired?' <span class="f">(cableada)</span>':''}${forced?' <span class="f">(forzada)</span>':''}</td><td class="mut notr">${sl}</td><td>${ctl}</td></tr>`}).join('')}
function ioPage(s){return`<p>Direcciones según la tabla de ocupación de contactos del manual (SysLink): byte 0 = estación, byte 1 = pupitre de mando. La dirección %I/%Q es la del PLC con las direcciones de la pestaña «PLC / PROFINET».</p>
 <h3>Entradas</h3><table class="mp-io" id="mpIoI"><thead><tr><th class="v">Valor</th><th>PLC</th><th>Festo</th><th>Símbolo</th><th>Significado</th><th>SysLink</th><th></th></tr></thead><tbody>${ioRows(s,'I')}</tbody></table>
 <h3>Salidas</h3><table class="mp-io" id="mpIoQ"><thead><tr><th class="v">Valor</th><th>PLC</th><th>Festo</th><th>Símbolo</th><th>Significado</th><th>SysLink</th><th></th></tr></thead><tbody>${ioRows(s,'Q')}</tbody></table>
 <p class="mut">Con la seta pulsada se cortan los 24 V de las salidas de la estación (byte 0); los pilotos del pupitre siguen funcionando. ${s.mode==='man'?'':'Para poner salidas a mano elige «Manual» en Control.'}</p>`}
function plcPage(s){const led=BRG.on?(BRG.ok?'ok':BRG.ws?'w':'e'):'';return`<p>Como en las estaciones reales, el PLC lee los sensores en sus entradas y mueve los actuadores con sus salidas. El navegador no puede hablar PROFINET, así que el <b>Puente PLCSIM</b> (el mismo programa que usan los robots) copia cada 20 ms las entradas de la estación en las %I de la CPU de PLCSIM Advanced y lee sus %Q.</p>
 <div class="mp-f"><span>Dirección de entradas</span><span><input type="number" id="mpIb" min="0" max="32000" value="${s.ib}" style="width:110px"> <span class="notr">%IB${s.ib} (estación) y %IB${s.ib+1} (pupitre)</span></span>
 <span>Dirección de salidas</span><span><input type="number" id="mpQb" min="0" max="32000" value="${s.qb}" style="width:110px"> <span class="notr">%QB${s.qb} (estación) y %QB${s.qb+1} (pupitre)</span></span>
 <span>Instancia de PLCSIM</span><span><input type="text" id="mpInst" value="${esc(s.inst)}" placeholder="la del puente (p. ej. PLC_robot)" style="max-width:260px"></span>
 <span>Puente</span><span><label><input type="checkbox" id="mpBr"${BRG.on?' checked':''}> Conectar con el Puente PLCSIM (ws://127.0.0.1:${BRG.port})</label></span>
 <span>Estado</span><span id="mpBrSt"><i class="mp-led ${led}"></i>${esc(T(BRG.txt))}${BRG.cpu?' · CPU '+esc(BRG.cpu):''}</span></div>
 <h3>Pasos</h3><ol><li>En TIA Portal, con la CPU 1512C-1 PN, abre las propiedades de su <b>DI 16/DQ 16</b> integrada y pon la dirección inicial de entradas y de salidas en <b>0</b> (o escribe aquí las que tenga). Así el programa usa las mismas direcciones que los ejemplos de Festo: I0.x/Q0.x la estación e I1.x/Q1.x el pupitre.</li>
 <li>Carga el programa en la instancia de PLCSIM Advanced y pon la CPU en RUN.</li>
 <li>Abre <b>PuentePLCSIM.exe</b>, marca <b>Estaciones MPS</b> y pulsa <b>Iniciar puente</b>. Si la estación usa otra instancia, escríbela arriba.</li>
 <li>Aquí: elige <b>Control: PLC</b> y marca <b>Conectar con el Puente PLCSIM</b>.</li></ol>
 <p class="mut">Puedes usar otra CPU o una ET 200SP: pon aquí las direcciones %IB/%QB que tengan sus módulos de 16 entradas y 16 salidas. Con el robot UR en la misma CPU, sus módulos empiezan en 200 y no se pisan. Ejemplo en SCL: <code>plcsim/Distribucion_ejemplo.scl</code> del repositorio.</p>`}
function cfgPage(s){return`<div class="mp-cards"><div class="mp-card"><b>${esc(TYPES[s.type].name)}</b><br><span class="mut notr">Festo Didactic ${TYPES[s.type].ref}</span><br>6 entradas, 4 salidas · 24 V DC · 6 bar</div></div>
 <h3>Situación</h3><div class="mp-f"><span>Nombre</span><input type="text" id="mpName" value="${esc(s.name)}" maxlength="24">
 <span>X (mm)</span><input type="number" id="mpX" value="${Math.round(s.x*1000)}" step="10"><span>Y (mm)</span><input type="number" id="mpY" value="${Math.round(s.y*1000)}" step="10"><span>Giro (°)</span><input type="number" id="mpA" value="${Math.round(s.a*r2d)}" step="90">
 <span>Soporte</span><select id="mpSup"><option value="mesa"${s.sup==='mesa'?' selected':''}>Sobre la mesa del robot</option><option value="carro"${s.sup==='carro'?' selected':''}>Carro propio</option></select></div>
 <h3>Ajustes</h3><div class="mp-f"><span>Velocidad de la cinta (m/s)</span><input type="number" id="mpV" value="${s.beltV}" min="0.02" max="0.4" step="0.01"><span>Tiempo de la corredera (s)</span><input type="number" id="mpT" value="${s.cylT}" min="0.1" max="3" step="0.1"></div>
 <p class="mut">Las coordenadas son las del robot 1. La cinta de la estación por defecto termina cerca del robot para que pueda coger las piezas. Las estaciones se enlazan solas si la salida de una cinta queda junto a la entrada de otra: entonces la pieza pasa a la siguiente e I0.7 de la primera es Q0.7 de la segunda.</p>
 <h3>Estaciones</h3><div class="row" style="display:flex;gap:8px;flex-wrap:wrap"><button class="mp-btn pri" data-cf="add">+ Añadir estación de distribución</button>${ST.length>1?'<button class="mp-btn" data-cf="del">Quitar esta estación</button>':''}<button class="mp-btn" data-cf="demo">Restablecer el GRAFCET de ejemplo</button><button class="mp-btn" data-cf="exp">Exportar GRAFCET (.json)</button><label class="mp-btn" style="display:inline-flex;align-items:center">Importar GRAFCET<input type="file" id="mpImp" accept=".json" hidden></label></div>
 <p class="mut">Próximas estaciones (verificación, procesamiento, manipulación, clasificación…) se añadirán como nuevos tipos con el mismo sistema: su modelo 3D, sus E/S según el manual y el paso de piezas por la entrada y la salida.</p>`}
function helpPage(s){return`<h3>Funcionamiento (manual de Festo, apartado 9)</h3><p>Condiciones iniciales: no hay pieza al principio de la cinta y hay al menos una pieza en el almacén. Posición inicial: corredera retraída y motor de la cinta parado.</p>
 <ol><li>En automático, mientras haya piezas en el almacén, se expulsa una.</li><li>La corredera se extiende y empuja la pieza a la cinta.</li><li>Cuando la corredera vuelve atrás, se enciende la cinta.</li><li>Cuando la pieza llega a la barrera de luz del final, la cinta se para.</li><li>Si la estación siguiente está lista, la pieza pasa a ella. Si no, se puede retirar a mano (o con el robot).</li></ol>
 <h3>Puesta en marcha con el pupitre</h3><ol><li>Comprueba la alimentación y el aire (casilla «Aire 6 bar»).</li><li>Mete piezas en el almacén.</li><li>Pulsa REARME cuando su piloto se encienda: la estación va a la posición inicial.</li><li>Cuando se encienda el piloto de MARCHA, púlsalo: empieza el ciclo. Con la llave en MAN hace un solo ciclo.</li><li>PARO para al terminar el ciclo; la seta para en el acto.</li></ol>
 <h3>GRAFCET de ejemplo</h3><p><b>G1 · Modos de marcha</b>: espera el rearme (X0), lleva la estación a la posición inicial forzando G2 (X1), queda preparada (X2) y pasa a ciclo con MARCHA (X3). La seta vuelve a X0 desde cualquier etapa.</p>
 <p><b>G2 · Producción</b>: con X3, si hay piezas y el principio de la cinta está libre, expulsa (X11), retrocede (X12), transporta hasta la barrera de luz (X13) y espera (X14). Divergencia en O: si la estación siguiente está lista entrega la pieza (X15); si alguien la retira, vuelve al reposo.</p>
 <h3>Con los robots</h3><p>Los robots UR pueden coger las piezas del final de la cinta o de cualquier sitio: baja la pinza en vertical hasta la mitad de la pieza y ciérrala. Si sueltas una pieza encima del tubo del almacén, entra en él; si la sueltas en la cinta, la cinta la lleva.</p>
 <p>En el robot, <b>Instalación > Cableado de E/S</b> tiene todas las señales de la estación: por ejemplo, <code>${esc(s.name)} · I0.2 B_fin_libre</code> → <code>DI0</code> del robot para saber si hay una pieza esperando, y <code>DO0</code> del robot → <code>I0.7 Sig_lista</code> para pedir la siguiente.</p>
 <h3>Simplificaciones</h3><p class="mut">Cotas, velocidad de la cinta y tiempo del cilindro aproximados. Las piezas no chocan con los robots. I0.7 y Q0.7 son señales del simulador para enlazar estaciones (en el sistema real se usa un acoplador óptico). La seta corta las salidas de la estación (byte 0).</p>`}
root.addEventListener('click',e=>{const s=ST[SEL];if(!s)return;const fz=e.target.closest('[data-fz]'),qm=e.target.closest('[data-qm]'),cf=e.target.closest('[data-cf]');
 if(fz){const i=+fz.dataset.fz;s.force[i]=s.force[i]==null?1:s.force[i]===1?0:undefined;if(s.force[i]===undefined)delete s.force[i];renderTab()}
 if(qm){const i=+qm.dataset.qm;s.Qm[i]=s.Qm[i]?0:1;renderTab()}
 if(cf){const a=cf.dataset.cf;if(a==='add'){const p=ST[ST.length-1];const o=l2w(p,[-(DI.L+0.01),0,0]);const n=newStation('dist',{x:o[0],y:o[1],a:p.a,sup:'carro',name:'Distribución '+(ST.length+1)});SEL=ST.indexOf(n);renderAll();save()}
  if(a==='del'&&ST.length>1)delStation(s);
  if(a==='demo'){s.prog=TYPES[s.type].demo();recompile(s);UI.ed=null;save();renderAll()}
  if(a==='exp'){const b=new Blob([JSON.stringify({grafcet:1,station:s.type,prog:s.prog},null,1)],{type:'application/json'});const u=URL.createObjectURL(b);const l=document.createElement('a');l.href=u;l.download=(s.name||'estacion').replace(/\W+/g,'_')+'_grafcet.json';document.body.appendChild(l);l.click();l.remove();setTimeout(()=>URL.revokeObjectURL(u),2000)}}});
root.addEventListener('change',e=>{const s=ST[SEL];if(!s)return;const id=e.target.id,v=e.target.value;
 if(id==='mpIb'||id==='mpQb'){const n=Math.max(0,Math.min(32000,parseInt(v)||0));if(id==='mpIb')s.ib=n;else s.qb=n;bridgeHello();save();renderTab()}
 if(id==='mpInst'){s.inst=v.trim();bridgeHello();save()}if(id==='mpBr'){BRG.on=e.target.checked;BRG.tRe=0;save();renderTab()}
 if(id==='mpName'){s.name=v.trim()||s.name;save();renderSel()}
 if(['mpX','mpY','mpA','mpSup'].includes(id)){if(id==='mpX')s.x=(+v||0)/1000;if(id==='mpY')s.y=(+v||0)/1000;if(id==='mpA')s.a=(+v||0)*d2r;if(id==='mpSup')s.sup=v;rebuild(s);save();applyCam3()}
 if(id==='mpV')s.beltV=Math.max(0.02,Math.min(0.4,+v||0.12));if(id==='mpT')s.cylT=Math.max(0.1,Math.min(3,+v||0.5));if(id==='mpV'||id==='mpT')save();
 if(id==='mpImp'&&e.target.files[0]){const f=e.target.files[0];f.text().then(t=>{try{const d=JSON.parse(t),p=d.prog||d;if(!Array.isArray(p.charts))throw new Error(T('No es un archivo de GRAFCET'));s.prog=p;recompile(s);UI.ed=null;save();show('graf')}catch(x){alertIn(x.message)}})}
 if(id==='mpMode'){s.mode=v;if(v==='graf'){/* se arranca con ▶ */}else{ENG.get(s.id).stop();s.run=false}if(v==='plc'&&!BRG.on){BRG.on=true;BRG.tRe=0}save();renderAll()}
 if(id==='mpSel'){SEL=+v;UI.ed=null;renderAll();applyCam3()}if(id==='mpAir'){s.air=e.target.checked}});
function alertIn(m){const p=root.querySelector('[data-pg="cfg"]');const d=document.createElement('p');d.style.color='var(--bad)';d.textContent=m;p.prepend(d)}
function rebuild(s){if(s.G){rg.remove(s.G);s.G=null}TYPES[s.type].build(s)}
function delStation(s){rg.remove(s.G);for(const w of WP.slice())if(w.loc.s===s.id)delWp(w);ST.splice(ST.indexOf(s),1);ENG.delete(s.id);ST.forEach((o,i)=>{o.n=i+1});SEL=0;UI.ed=null;renderAll();save()}
$('#mpRun').onclick=()=>{const s=ST[SEL];if(!s)return;if(s.mode!=='graf'){s.mode='graf'}const cp=recompile(s);if(cp.errs.length){show('graf');return}ENG.get(s.id).start();s.run=true;save();renderAll()};
$('#mpStop').onclick=()=>{const s=ST[SEL];if(!s)return;ENG.get(s.id).stop();s.run=false;renderAll()};
$('#mpBack').onclick=()=>{close();if(window.LAYOUT)LAYOUT.open()};
function renderSel(){$('#mpSel').innerHTML=ST.map((s,i)=>`<option value="${i}"${i===SEL?' selected':''}>${esc(s.name)}</option>`).join('')}
function renderAll(){renderSel();const s=ST[SEL];if(!s)return;$('#mpMode').value=s.mode;$('#mpAir').checked=s.air;renderCon();renderMag();show(UI.tab)}
function stTxt(s){const E=ENG.get(s.id);if(s.mode==='graf'){if(s.cp&&s.cp.errs.length)return T('GRAFCET con errores');if(!E.run)return T('GRAFCET parado');const a=[...E.act].map(id=>'X'+s.cp.steps.get(id).n).join(' ');return T('En marcha')+' · '+a+(E.loop?' · '+T('¡bucle sin fin!'):'')}
 if(s.mode==='plc')return BRG.ok?T('PLC conectado'):T('Esperando al PLC');return T('Manual')}
function uiTick(t){const s=ST[SEL];if(!s)return;if(view3.clientWidth){const w=view3.clientWidth,h=view3.clientHeight;if(view3.width!==Math.round(w*R3.getPixelRatio())||view3.height!==Math.round(h*R3.getPixelRatio())){R3.setSize(w,h,false);cam3.aspect=w/h;cam3.updateProjectionMatrix()}R3.render(U.scene,cam3)}
 if(t-UI.t<0.15)return;UI.t=t;$('#mpSt').textContent=stTxt(s);const E=ENG.get(s.id);$('#mpRun').hidden=s.mode!=='graf';$('#mpStop').hidden=s.mode!=='graf';
 const sig=s.mode+'|'+(E.run?[...E.act].join(',')+'|'+[...E.ok].join(','):'-');if(UI.tab==='graf'&&UI.ed&&sig!==UI.sig){UI.sig=sig;UI.ed.live()}
 const sig2=s.I.join('')+s.Qe.join('')+JSON.stringify(s.force)+BRG.txt+BRG.ok+s.mode;if((UI.tab==='io'||UI.tab==='plc')&&sig2!==UI.sig2&&!root.querySelector('[data-pg] input:focus')){UI.sig2=sig2;renderTab()}
 const pb=(k,on)=>{const b=root.querySelector(`[data-pb="${k}"]`);if(b)b.classList.toggle('on',!!on)};pb('start',s.Qe[8]);pb('reset',s.Qe[9]);
 const q1=$('#mpQ1'),q2=$('#mpQ2');if(q1)q1.classList.toggle('on',!!s.Qe[10]);if(q2)q2.classList.toggle('on',!!s.Qe[11]);const k=$('#mpKey');if(k)k.textContent=s.key?'AUTO':'MAN';const es=$('#mpEs');if(es)es.classList.toggle('on',!!s.estop);
 const n=s.stack.length+(s.fx?1:0);const mg=$('#mpMag .notr');if(mg&&mg.textContent!==n+'/7')mg.textContent=n+'/7'}
function openEnv(){UI.open=true;root.hidden=false;renderAll();orb.cell=false;applyCam3();if(window.I18N&&I18N.lang!=='es')I18N.walk(root)}
function close(){UI.open=false;root.hidden=true}
document.addEventListener('keydown',e=>{if(UI.open&&e.key==='Escape'&&!e.target.closest('input,textarea,select'))close()});
load();renderAll();
function openSt(id){const i=ST.findIndex(s=>s.id===id);if(i>=0)SEL=i;openEnv()}
return{tick,hit,open:openEnv,openSt,rebuild,close,grab,release,lost,src,dst,val,clearIn,setIn,ST,WP,ENG,TYPES,BRG,press,get isOpen(){return UI.open},save,DI,newStation,supportZ}})();
if(MPS&&window.UR3SIM){window.MPS=MPS;window.UR3SIM.MPS=MPS;if(window.UR3SIM.renderRSel)window.UR3SIM.renderRSel()}
