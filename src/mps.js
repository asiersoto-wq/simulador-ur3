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
// insertos de la estación Pick&Place (se meten en la carcasa: la pieza guarda w.ins)
const INS={th:{n:'termómetro',c:0x1f4fbf},cl:{n:'reloj',c:0xf2f2ee},hy:{n:'higrómetro',c:0x23998a}},IR=0.0155,IH=0.012;
const insRimG=new THREE.CylinderGeometry(IR,IR,IH,32),insFaceG=new THREE.CylinderGeometry(0.0125,0.0125,0.001,32),insRimM=new THREE.MeshStandardMaterial({color:0x2b2e33,roughness:0.5}),insMat={};
for(const k in INS)insMat[k]=new THREE.MeshStandardMaterial({color:INS[k].c,roughness:0.35});
function insMesh(k){const g=new THREE.Group();const r=new THREE.Mesh(insRimG,insRimM);r.rotation.x=PI/2;r.position.z=IH/2;r.castShadow=true;g.add(r);
 const f=new THREE.Mesh(insFaceG,insMat[k]||insMat.th);f.rotation.x=PI/2;f.position.z=IH+0.0005;g.add(f);
 if(k==='cl'){const h=new THREE.Mesh(new THREE.BoxGeometry(0.0015,0.009,0.0006),insRimM);h.position.set(0,0.004,IH+0.0012);g.add(h);const h2=h.clone();h2.scale.set(1,0.7,1);h2.rotation.z=1.9;h2.position.set(0.003,-0.0012,IH+0.0012);g.add(h2)}
 else{const b=new THREE.Mesh(new THREE.BoxGeometry(0.002,0.016,0.0006),k==='th'?MAT(0xd0242b):insRimM);b.position.z=IH+0.0012;g.add(b)}
 return g}
const WP=[];let wpN=1;
const wpMat={},wpGeo=new THREE.CylinderGeometry(WR,WR,WH,40),boreGeo=new THREE.CylinderGeometry(0.013,0.013,0.0012,32),boreMat=new THREE.MeshStandardMaterial({color:0x0b0c0d,roughness:0.9});
for(const k in COLS)wpMat[k]=new THREE.MeshStandardMaterial({color:COLS[k].c,roughness:k==='p'?0.25:0.5,metalness:COLS[k].m});
const wpMesh=new Map();
function meshOf(w){let g=wpMesh.get(w.id);if(!g){g=new THREE.Group();const b=new THREE.Mesh(wpGeo,wpMat[w.col]);b.rotation.x=PI/2;b.position.z=WH/2;b.castShadow=b.receiveShadow=true;g.add(b);
  const h=new THREE.Mesh(boreGeo,boreMat);h.rotation.x=PI/2;h.position.z=WH+0.0004;g.add(h);g.userData.wp=w.id;b.userData.wp=w.id;h.userData.wp=w.id;rg.add(g);wpMesh.set(w.id,g)}return g}
function syncIns(w,g){const k=w.ins||null;if(g.userData.insK===k)return;if(g.userData.insG)g.remove(g.userData.insG);g.userData.insG=null;
 if(k){const m=insMesh(k);m.position.z=WH-IH;m.traverse(o=>{o.userData.wp=w.id});g.add(m);g.userData.insG=m}g.userData.insK=k}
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
const IO_PP={
 I:[['B_inicio','Pieza (carcasa) al inicio de la cinta','I0'],['B_medio','Pieza en posición intermedia (delante del separador)','I1'],['B_fin_libre','La pieza NO está al final de la cinta (barrera de luz)','I2'],['Sig_lista','Estación siguiente lista (simulador)','I3'],
  ['Brazo_atras','Corredera del Pick&Place retraída (sobre la rampa de insertos)','I4'],['Brazo_delante','Corredera del Pick&Place extendida (sobre la cinta)','I5'],['Ventosa_arriba','Ventosa arriba','I6'],['Pieza_aspirada','Pieza aspirada (presostato de vacío)','I7'],
  ['Marcha','Pupitre: pulsador MARCHA (START, NA)','I1.0'],['Paro','Pupitre: pulsador PARO (STOP, NC: 0 = pulsado)','I1.1'],['Auto','Pupitre: llave AUTO/MAN (1 = automático)','I1.2'],['Rearme','Pupitre: pulsador REARME (RESET)','I1.3'],null,['Seta','Parada de emergencia (1 = desenclavada)','I1.5'],null,null],
 Q:[['Cinta_adelante','Cinta avanza (hacia el final)','Q0'],['Cinta_atras','Cinta retrocede','Q1'],['Separador','Avance del separador (retiene la pieza)','Q2'],['Lista','Estación lista para recibir (simulador)','Q3'],
  ['Retraer_brazo','Retraer la corredera del Pick&Place','Q4'],['Avanzar_brazo','Avanzar la corredera del Pick&Place','Q5'],['Bajar_ventosa','Bajar la ventosa','Q6'],['Vacio','Vacío activado','Q7'],
  ['L_marcha','Pupitre: piloto de MARCHA','Q1.0'],['L_rearme','Pupitre: piloto de REARME','Q1.1'],['L_Q1','Pupitre: piloto Q1','Q1.2'],['L_Q2','Pupitre: piloto Q2','Q1.3'],null,null,null,null]};
const IO_SEP={
 I:[['B_inicio','Pieza al inicio de la cinta 1','I0'],['B_medio','Pieza delante del tope (cinta 1)','I1'],['B_fin_libre','NO hay pieza al final de la cinta 1 (punto de recogida)','I2'],['Sensor_distancia','Sensor de distancia, salida de conmutación (1 = superficie cerca: carcasa con inserto)','I3'],
  ['Cinta2_inicio','Pieza al inicio de la cinta 2 (barrera de luz)','I4'],['Cinta2_fin','Pieza al final de la cinta 2','I5'],null,['Sig_lista','Estación siguiente lista (simulador)','I7'],
  ['Marcha','Pupitre: pulsador MARCHA (START, NA)','I1.0'],['Paro','Pupitre: pulsador PARO (STOP, NC: 0 = pulsado)','I1.1'],['Auto','Pupitre: llave AUTO/MAN (1 = automático)','I1.2'],['Rearme','Pupitre: pulsador REARME (RESET)','I1.3'],null,['Seta','Parada de emergencia (1 = desenclavada)','I1.5'],null,null],
 Q:[['Cinta_adelante','Cinta 1 avanza','Q0'],['Cinta_atras','Cinta 1 retrocede','Q1'],['Desviador','Avance del desviador (lleva la pieza a la cinta 2)','Q2'],['Tope','Activar el tope (retiene la pieza bajo el sensor de distancia)','Q3'],
  ['Cinta2_adelante','Cinta 2 avanza','Q4'],['Cinta2_atras','Cinta 2 retrocede','Q5'],null,['Lista','Estación lista para recibir (simulador)','Q7'],
  ['L_marcha','Pupitre: piloto de MARCHA','Q1.0'],['L_rearme','Pupitre: piloto de REARME','Q1.1'],['L_Q1','Pupitre: piloto Q1 (pieza en el punto de recogida)','Q1.2'],['L_Q2','Pupitre: piloto Q2 (cinta 2 llena)','Q1.3'],null,null,null,null]};
// módulo de cinta de cada estación: sensores de inicio (I0), intermedio (I1) y final (I2), separador (palanca y posición donde para la pieza)
const CV={dist:{i0X:0.135,i1X:0.008,i2X:-0.138,sepX:0.10,sepStop:0.128},pp:{i0X:0.135,i1X:-0.004,i2X:-0.138,sepX:-0.016,sepStop:0.012},
 sep:{i0X:0.150,i1X:0.101,i2X:-0.150,sepX:0.085,sepStop:0.113,sepQ:3,gap:-0.04,endStop:true}};
const SYSLINK={I:[13,14,15,16,17,18,19,20],Q:[1,2,3,4,5,6,7,8]};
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
function demoPP(){const s=(n,x,y,acts,cmt,init)=>({id:'s'+n,n,init:!!init,x,y,acts,cmt}),t=(id,x,y,cond,up,dn,cmt)=>({id,x,y,cond,up:up.map(n=>'s'+n),dn:dn.map(n=>'s'+n),cmt:cmt||''});
 return{charts:[
  {name:'G1',cmt:'Modos de marcha',steps:[s(0,200,60,'L_rearme\nF/G2:{10}','Esperando rearme',1),s(1,200,180,'F/G2:{10}\nRetraer_brazo','Rearme'),s(2,200,300,'L_marcha','Preparada'),s(3,200,420,'','Ciclo')],
   trans:[t('t0',200,120,'↑Rearme & Seta',[0],[1]),t('t1',200,240,'Brazo_atras & Ventosa_arriba & !Pieza_aspirada & t/X1/1s',[1],[2]),t('t2',200,360,'↑Marcha',[2],[3]),
    t('t3',200,480,'!Paro | !Auto & X19',[3],[2],'fin de ciclo'),t('t4',780,240,'!Seta',[1],[0],'emergencia'),t('t5',780,360,'!Seta',[2],[0]),t('t6',780,480,'!Seta',[3],[0])]},
  {name:'G2',cmt:'Producción',steps:[s(10,200,60,'Separador\nLista ? !B_inicio','Reposo',1),s(11,200,180,'Separador\nCinta_adelante','Al separador'),s(12,200,300,'Separador\nBajar_ventosa\nVacio','Coger inserto'),
    s(13,200,420,'Separador\nVacio','Subir'),s(14,200,540,'Separador\nVacio\nAvanzar_brazo','Sobre la carcasa'),s(15,200,660,'Separador\nVacio\nBajar_ventosa','Bajar'),s(16,200,780,'Separador\nBajar_ventosa','Soltar'),
    s(17,200,900,'Separador','Subir'),s(18,200,1020,'Retraer_brazo\nCinta_adelante','Al final'),s(19,200,1140,'','Al final'),s(20,200,1260,'Cinta_adelante','Entregar')],
   trans:[t('t10',200,120,'X3 & B_inicio',[10],[11]),t('t11',200,240,'B_medio',[11],[12]),t('t12',200,360,'Pieza_aspirada',[12],[13]),t('t13',200,480,'Ventosa_arriba',[13],[14]),
    t('t14',200,600,'Brazo_delante',[14],[15]),t('t15',200,720,'t/X15/0.5s',[15],[16]),t('t16',200,840,'t/X16/0.3s',[16],[17]),t('t17',200,960,'Ventosa_arriba',[17],[18]),
    t('t18',200,1080,'!B_fin_libre & Brazo_atras',[18],[19]),t('t19',200,1200,'Sig_lista',[19],[20],'siguiente lista'),t('t20',200,1320,'B_fin_libre & t/X20/1s',[20],[10]),t('t21',460,1200,'B_fin_libre',[19],[10],'retirada'),
    t('t22',460,360,'t/X12/2s & !Pieza_aspirada',[12],[17],'rampa vacía')]}]}}
function demoSep(){const s=(n,x,y,acts,cmt,init)=>({id:'s'+n,n,init:!!init,x,y,acts,cmt}),t=(id,x,y,cond,up,dn,cmt)=>({id,x,y,cond,up:up.map(n=>'s'+n),dn:dn.map(n=>'s'+n),cmt:cmt||''});
 return{charts:[
  {name:'G1',cmt:'Modos de marcha',steps:[s(0,200,60,'L_rearme\nF/G2:{10}','Esperando rearme',1),s(1,200,180,'F/G2:{10}','Rearme'),s(2,200,300,'L_marcha','Preparada'),s(3,200,420,'L_Q2 ? Cinta2_inicio','Ciclo')],
   trans:[t('t0',200,120,'↑Rearme & Seta',[0],[1]),t('t1',200,240,'t/X1/1s',[1],[2]),t('t2',200,360,'↑Marcha',[2],[3]),
    t('t3',200,480,'!Paro | !Auto & X10',[3],[2],'fin de ciclo'),t('t4',620,240,'!Seta',[1],[0],'emergencia'),t('t5',620,360,'!Seta',[2],[0]),t('t6',620,480,'!Seta',[3],[0])]},
  {name:'G2',cmt:'Producción',steps:[s(10,200,60,'Tope\nLista ? !B_inicio','Reposo',1),s(11,200,180,'Tope\nCinta_adelante','Al tope'),s(12,200,300,'Tope','Medir'),
    s(13,200,420,'Cinta_adelante','A la recogida'),s(14,200,540,'L_Q1','En la recogida'),s(15,200,660,'Cinta_adelante','Entregar'),
    s(16,560,420,'Desviador\nCinta_adelante\nCinta2_adelante','A la cinta 2'),s(17,560,540,'Tope\nDesviador\nCinta2_adelante','Pasando'),s(18,560,660,'Tope\nCinta2_adelante','Cinta 2')],
   trans:[t('t10',200,120,'X3 & B_inicio',[10],[11]),t('t11',200,240,'B_medio',[11],[12]),
    t('t12',200,360,'t/X12/0.5s & Sensor_distancia & B_fin_libre',[12],[13],'con inserto'),t('t13',200,480,'!B_fin_libre',[13],[14]),
    t('t14',200,600,'Sig_lista',[14],[15],'siguiente lista'),t('t15',200,720,'B_fin_libre & t/X15/1s',[15],[10]),t('t16',380,600,'B_fin_libre',[14],[10],'retirada'),
    t('t17',560,360,'t/X12/0.5s & !Sensor_distancia & !Cinta2_inicio',[12],[16],'sin inserto'),t('t18',560,480,'Cinta2_inicio',[16],[17]),
    t('t19',560,600,'!Cinta2_inicio | t/X17/4s',[17],[18]),t('t20',560,720,'Cinta2_fin & t/X18/1s | t/X18/3s',[18],[10])]}]}}
const TYPES={dist:{name:'Distribución/cinta',ref:'8034566',io:IO_DIST,demo:demoProg,
 init(s){Object.assign(s,{stack:[],fx:null,push:0,cyl:0,belt:[],bpos:0,sep:0,air:true,btn:{start:0,stop:0,reset:0},key:1,estop:0,nextReady:0,cylT:s.cylT||0.5,beltV:s.beltV||0.12})},
 build:buildDist,tick:tickDist,sensors:sensDist,accept:acceptBelt,outPt,inPt,draw:drawDist,cv:CV.dist,hs:{i:7,q:7},wirable:[3,7,12,14,15],
 surfaces:surfDist,wpPose:poseDist,grabFrom:grabDist,help:helpDist,loader:loaderDist,load:loadActDist,saveX:s=>({wp:WP.filter(w=>w.loc.s===s.id&&(w.loc.k==='mag'||w.loc.k==='fx')).sort((a,b)=>(a.loc.k==='fx'?-1:s.stack.indexOf(a.id))-(b.loc.k==='fx'?-1:s.stack.indexOf(b.id))).map(w=>w.col)}),
 loadX:(s,o)=>loadMag(s,o.wp||[]),card:'6 entradas, 4 salidas · 24 V DC · 6 bar',scl:'plcsim/Distribucion_ejemplo.scl'},
 pp:{name:'Pick&Place',ref:'8034567',io:IO_PP,demo:demoPP,
 init(s){Object.assign(s,{chute:[],seat:null,seatW:0,h:0,v:0,vac:0,cup:null,belt:[],bpos:0,sep:0,air:true,btn:{start:0,stop:0,reset:0},key:1,estop:0,nextReady:0,cylT:s.cylT||0.6,beltV:s.beltV||0.12})},
 build:buildPP,tick:tickPP,sensors:sensPP,accept:acceptBelt,outPt,inPt,draw:drawPP,cv:CV.pp,hs:{i:3,q:3},wirable:[3,12,14,15],
 surfaces:surfPP,wpPose:poseBelt,grabFrom:grabBelt,help:helpPP,loader:loaderPP,load:loadActPP,saveX:s=>({ins:[s.seat,...s.chute].filter(Boolean)}),loadX:(s,o)=>{s.chute=(o.ins||[]).filter(k=>INS[k]).slice(0,PP.cap+1)},
 card:'8 entradas, 8 salidas · 24 V DC · 6 bar',scl:'plcsim/PickPlace_ejemplo.scl'},
 sep:{name:'Separación',ref:'8038802',io:IO_SEP,demo:demoSep,ni:4,
 init(s){Object.assign(s,{belt:[],b2:[],bpos:0,bpos2:0,sep:1,sw:0,ain:0,dist:SP.dsH,air:true,btn:{start:0,stop:0,reset:0},key:1,estop:0,nextReady:0,cylT:s.cylT||0.3,beltV:s.beltV||0.12})},
 build:buildSep,tick:tickSep,sensors:sensSep,accept:acceptBelt,outPt,inPt,draw:drawSep,cv:CV.sep,hs:{i:7,q:7},wirable:[6,7,12,14,15],
 surfaces:surfSep,wpPose:poseSep,grabFrom:grabSep,help:helpSep,loader:loaderSep,load:loadActSep,saveX:()=>({}),loadX:()=>{},inX:(s,b)=>{b[2]=s.ain>>8&255;b[3]=s.ain&255},
 card:'8 entradas, 8 salidas, 1 entrada analógica · 24 V DC · 6 bar',scl:'plcsim/Separacion_ejemplo.scl'}};
function outPt(s){return l2w(s,[DI.bx0-0.01,DI.by,DI.bz])}function inPt(s){return l2w(s,[DI.bx1-0.02,DI.by,DI.bz])}
/* ---------------- estaciones ---------------- */
const LS='ur3sim.mps';
const ST=[];let SEL=0;const ENG=new Map();
function newStation(type,o={}){const n=ST.length+1;const s={id:'M'+n,n,type,name:o.name||('Estación '+n),x:o.x??0.15,y:o.y??-0.40,z:o.z??0.03,a:o.a??-PI/2,sup:o.sup||'mesa',mode:o.mode||'graf',ib:o.ib??0,qb:o.qb??0,inst:o.inst||'',prog:o.prog||TYPES[type].demo(),
  I:Array(16).fill(0),Q:Array(16).fill(0),Qm:Array(16).fill(0),Qplc:Array(16).fill(0),force:{},wIn:Array(16).fill(0),run:false,cylT:o.cylT,beltV:o.beltV};
 TYPES[type].init(s);IOL.attach(s,o.iol);ST.push(s);TYPES[type].build(s);const E=GRAF.Engine();ENG.set(s.id,E);recompile(s);return s}
function recompile(s){const sym=symMap(s);const cp=GRAF.compile(s.prog,sym);const E=ENG.get(s.id);const wasRun=E.run;E.load(cp);if(wasRun&&!cp.errs.length){/* sigue con la nueva versión */E.reset()}else if(cp.errs.length)E.stop();s.cp=cp;if(UI.ed&&ST[SEL]===s)UI.ed.setErrs(cp.errs);return cp}
function symMap(s){const io=TYPES[s.type].io,m={};io.I.forEach((x,i)=>{if(x)m[x[0].toLowerCase()]='I'+ref(i)});io.Q.forEach((x,i)=>{if(x)m[x[0].toLowerCase()]='Q'+ref(i)});for(const x of IOL.sym(s))m[x[0].toLowerCase()]=x[1];return m}
function symList(s){const io=TYPES[s.type].io,o=[];io.I.forEach((x,i)=>{if(x)o.push([x[0],'I'+ref(i),T(x[1])])});io.Q.forEach((x,i)=>{if(x)o.push([x[0],'Q'+ref(i),T(x[1])])});for(const x of IOL.sym(s))o.push([x[0],x[1][0]==='W'?'IO-Link':x[1],T(x[2])]);return o}
/* ---------------- 3D de la estación de distribución ---------------- */
function beltTex(){const c=document.createElement('canvas');c.width=64;c.height=16;const g=c.getContext('2d');g.fillStyle='#1c1d1f';g.fillRect(0,0,64,16);g.fillStyle='#2b2d30';for(let i=0;i<64;i+=8)g.fillRect(i,0,3,16);
 const t=new THREE.CanvasTexture(c);t.wrapS=t.wrapT=THREE.RepeatWrapping;t.repeat.set(12,1);return t}
const mPanel=MAT(0xd3d6d9,{roughness:0.5}),mDoor=MAT(0x1d4f6e,{roughness:0.45}),mTubeG=MAT(0xa9aeb3,{roughness:0.45,metalness:0.2}),mCab=MAT(0x111214,{roughness:0.7}),mProf=MAT(0x9aa1a7,{metalness:0.45,roughness:0.4});
// placa perfilada de 350 × 700 mm con ranuras cada 50 mm (a lo ancho, como en la estación real) y, si hace falta, el carro
function basePlate(s){const G=new THREE.Group();G.position.set(s.x,s.y,s.z);G.rotation.z=s.a;rg.add(G);s.G=G;s.V={};
 bx(G,DI.L,DI.W,DI.PH,mAlu,0,0,-DI.PH/2);for(let k=-7;k<=6;k++)bx(G,DI.L,0.008,0.0012,mAluD,0,k*0.05+0.025,0.0006);
 for(const sg of[-1,1])bx(G,0.004,DI.W,DI.PH+0.002,mBlk,sg*(DI.L/2-0.002),0,-DI.PH/2);
 if(s.sup==='carro')buildCart(G,s);return G}
/* ---- módulo de cinta (el mismo en todas las estaciones): perfiles, banda, rodillos, guías, patas, motorreductor, controlador, sensores y separador ---- */
function buildConveyor(G,s,c){const V=s.V,{bz,by}=DI,bl=DI.bx1-DI.bx0;
 for(const sg of[-1,1]){bx(G,bl-0.004,0.004,0.04,mAlu,0,by+sg*0.019,bz-0.024);bx(G,bl-0.004,0.002,0.006,mAluD,0,by+sg*0.0215,bz-0.006)}
 const tex=beltTex();V.tex=tex;const mB=new THREE.MeshStandardMaterial({map:tex,roughness:0.95});
 bx(G,bl-0.024,0.03,0.003,mB,0,by,bz-0.0015);bx(G,bl-0.05,0.03,0.003,mBelt,0,by,bz-0.04);
 for(const x of[DI.bx0+0.012,DI.bx1-0.012]){cy(G,0.0195,0.03,mBelt,x,by,bz-0.0195,'y');for(const sg of[-1,1])cy(G,0.006,0.004,mSteel,x,by+sg*0.0215,bz-0.0195,'y')}
 // guías laterales; si un almacén empuja piezas desde el lado −Y, esa guía se corta donde entra la pieza
 bx(G,bl-0.01,0.008,0.016,mAluD,0,by+0.0265,bz-0.003);
 const gaps=c.gaps||(c.gap!=null?[c.gap]:[]);
 if(gaps.length){let a=DI.bx0+0.005;for(const g of gaps.slice().sort((p,q)=>p-q)){const g0=g-0.028;if(g0>a)bx(G,g0-a,0.008,0.016,mAluD,(a+g0)/2,by-0.0265,bz-0.003);a=g+0.028}if(DI.bx1-0.005>a)bx(G,DI.bx1-0.005-a,0.008,0.016,mAluD,(DI.bx1-0.005+a)/2,by-0.0265,bz-0.003)}
 else bx(G,bl-0.01,0.008,0.016,mAluD,0,by-0.0265,bz-0.003);
 for(const x of[-0.118,0.118]){bx(G,0.003,0.04,bz-0.044,mAluD,x,by,(bz-0.044)/2);bx(G,0.035,0.05,0.003,mAluD,x,by,0.0015);bx(G,0.022,0.04,0.003,mAluD,x+(x>0?-0.011:0.011),by,bz-0.045)}
 // motorreductor 374134 bajo la cinta, en el lado −Y, con la polea motriz en el centro
 cy(G,0.022,0.086,mGrey,-0.084,-0.067,0.025,'x');cy(G,0.019,0.012,mBlk,-0.132,-0.067,0.025,'x');bx(G,0.053,0.02,0.06,mGrey,-0.02,-0.069,0.045);
 cy(G,0.015,0.032,mBlk,-0.021,by,0.042,'y');bx(G,0.09,0.003,0.05,mAluD,-0.02,by-0.018,0.05);
 // controlador de motor 8064398 (22,5 × 75 × 105 mm) en el lado +Y
 bx(G,0.075,0.023,0.105,mGrey,-0.107,0.0365,0.062);for(let k=0;k<6;k++)bx(G,0.003,0.002,0.03,mAluD,-0.135+k*0.006,0.049,0.03);
 bx(G,0.05,0.005,0.012,mWhite,-0.095,0.0485,0.1);V.mcL=led(G,-0.08,0.049,0.085,0x22dd44);V.mcR=led(G,-0.09,0.049,0.085,0xffaa00);
 // sensores: fibra óptica al inicio (I0) y en la posición intermedia (I1), barrera de luz al final (I2)
 V.s0=sensHead(G,c.i0X,by-0.034,-1,mBlk);
 if(c.bare){// estación de clasificación: sin sensores intermedio y final ni separador (manual 8046391, apartado 7.3)
  const D=new THREE.Group();V.s1=led(D,0,0,0);V.s2=led(D,0,0,0);V.beam=new THREE.Group();V.sep=new THREE.Group();V.sepL=led(D,0,0,0);return}
 V.s1=sensHead(G,c.i1X,by+0.034,1,mBlk);V.s2=sensHead(G,c.i2X,by-0.034,-1,mBlk);sensHead(G,c.i2X,by+0.034,1,mBlk);
 const beam=new THREE.Mesh(new THREE.CylinderGeometry(0.0008,0.0008,0.06,6),new THREE.MeshBasicMaterial({color:0xff2020,transparent:true,opacity:0.7}));beam.position.set(c.i2X,by,bz+0.008);G.add(beam);V.beam=beam;
 // separador: imán giratorio 665109 con palanca encima de la cinta
 const sx=c.sepX,sy=DI.sepY;
 bx(G,0.045,0.003,0.075,mAluD,sx-0.045,by+0.044,0.05);bx(G,0.045,0.03,0.003,mAluD,sx-0.022,sy-0.005,bz-0.025);
 cy(G,0.022,0.025,mBlk,sx,sy,bz-0.012,'z');cy(G,0.006,0.012,mSteel,sx,sy,bz+0.004,'z');
 const pv=new THREE.Group();pv.position.set(sx,sy,bz+0.009);G.add(pv);bx(pv,0.014,0.084,0.004,mAluD,0,-0.038,0);bx(pv,0.006,0.012,0.012,mAluD,0,-0.074,-0.006);V.sep=pv;
 bx(G,0.032,0.012,0.038,mGrey,sx-0.043,by+0.05,0.036);bx(G,0.032,0.0125,0.008,mRed,sx-0.043,by+0.05,0.044);bx(G,0.032,0.0125,0.008,mBlue,sx-0.043,by+0.05,0.033);
 V.sepL=led(G,sx+0.026,sy,bz-0.006)}
/* ---- pupitre de mando: en la mesa, una caja sobre la placa; en el carro, en el frontal como en la estación real ---- */
function buildConsole(G,s){const V=s.V,C=new THREE.Group();G.add(C);
 if(s.sup==='carro'){C.position.set(0,DI.W/2+0.006,-0.105);C.rotation.x=-PI/2;bx(C,0.306,0.13,0.006,mCab,0,0,0.003)}else C.position.set(DI.con[0],DI.con[1],0);
 bx(C,0.17,0.085,0.05,mGrey,0,0,0.025);bx(C,0.17,0.085,0.004,mAluD,0,0,0.052);
 const btn=(k,x,y,mat,r=0.008)=>{const m=cy(C,r,0.012,mat,x,y,0.058,'z');m.userData.mps={s:s.id,b:k};const l=led(C,x,y,0.0645,0xffffff);l.userData.mps={s:s.id,b:k};return{m,l}};
 V.bStart=btn('start',-0.06,0.015,mWhite);V.bStop=btn('stop',-0.035,0.015,mRed);V.bReset=btn('reset',-0.01,0.015,mBlue);V.lQ1=led(C,0.015,0.02,0.056,0xffffff);V.lQ2=led(C,0.035,0.02,0.056,0xffffff);
 const ky=bx(C,0.014,0.014,0.008,mBlk,-0.06,-0.02,0.058);ky.userData.mps={s:s.id,b:'key'};V.key=bx(C,0.003,0.012,0.006,mYel,-0.06,-0.02,0.064);V.key.userData.mps={s:s.id,b:'key'};
 bx(C,0.035,0.035,0.004,mYel,0.055,-0.015,0.056);const es=cy(C,0.013,0.014,mRed,0.055,-0.015,0.065,'z');es.userData.mps={s:s.id,b:'estop'};V.es=es;
 // terminal de E/S SysLink
 bx(G,0.07,0.05,0.02,mBlue,0.11,0.13,0.01);bx(G,0.05,0.012,0.012,mBlk,0.11,0.155,0.025);
 G.traverse(o=>{if(!o.userData.mps)o.userData.mpsSt=s.id})}
// válvula de arranque con filtro regulador y manómetro (esquina −X −Y de la placa)
function buildAir(G0,dx=0){const G=new THREE.Group();G.position.x=dx;G0.add(G);bx(G,0.085,0.065,0.003,mAluD,-0.115,-0.30,0.0015);bx(G,0.065,0.003,0.13,mAluD,-0.115,-0.2665,0.065);
 cy(G,0.017,0.105,mBlk,-0.115,-0.311,0.075,'z');bx(G,0.076,0.04,0.03,mBlk,-0.12,-0.311,0.142);cy(G,0.015,0.048,mBlk,-0.115,-0.311,0.18,'z');
 cy(G,0.02,0.01,mWhite,-0.115,-0.336,0.142,'y');bx(G,0.002,0.002,0.014,mRed,-0.112,-0.342,0.145);cy(G,0.006,0.02,mBlue,-0.08,-0.311,0.142,'x')}
function buildDist(s){const G=basePlate(s),V=s.V;const{mz,magX,magY}=DI;
 buildConveyor(G,s,{...CV.dist,gap:magX});
 bx(G,0.042,0.008,0.003,mAluD,magX,DI.by-0.0265,mz-0.0015);   // puente de transferencia del almacén a la cinta
 /* ---- almacén apilador: soporte, bloque base con canal, tubo, cilindro y corredera ---- */
 const y0=-0.266,y1=-0.054,yc=(y0+y1)/2,yl=y1-y0,zb=0.078,ch=0.027;
 for(const x of[-0.028,0.064])bx(G,0.003,yl,zb,mAluD,x,yc,zb/2);
 bx(G,0.134,0.003,0.17,mAluD,0.0,-0.2895,0.085);bx(G,0.134,0.233,0.003,mAluD,0,-0.1765,0.0015);
 bx(G,0.087,yl,mz-zb,mBlk,0.0185,yc,(zb+mz)/2);bx(G,0.012,yl,ch,mBlk,-0.019,yc,mz+ch/2);bx(G,0.033,yl,ch,mBlk,0.0455,yc,mz+ch/2);
 const zt=0.183,tz=mz+ch,th=zt-tz,tc=(tz+zt)/2,hy0=magY-0.025,hy1=magY+0.025;
 bx(G,0.087,hy0-y0,th,mBlk,0.0185,(y0+hy0)/2,tc);bx(G,0.087,y1-hy1,th,mBlk,0.0185,(hy1+y1)/2,tc);
 bx(G,magX,0.05,th,mBlk,(-0.025+magX-0.025)/2,magY,tc);bx(G,0.062-(magX+0.025),0.05,th,mBlk,(0.062+magX+0.025)/2,magY,tc);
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
 buildAir(G);buildConsole(G,s)}
/* ---- estación Pick&Place 8034567: cinta con separador en el centro, rampa de insertos y módulo de dos ejes con ventosa ---- */
// cotas (m, sistema local): ventosa en X=PP.cx; recoge el inserto en Y=PP.y0 (final de la rampa) y lo deja en Y=PP.y1 (centro de la cinta)
const PP={cx:0.012,y0:-0.105,y1:-0.026,zUp:0.166,dz:0.024,seatZ:0.130,ang:25*PI/180,pitch:0.034,cap:6,hT:0.6,vT:0.25};
function buildPP(s){const G=basePlate(s),V=s.V;buildConveyor(G,s,CV.pp);
 // rampa (tobogán) de insertos: sube hacia −Y; el primero queda en el asiento, debajo de la ventosa
 const ch=new THREE.Group();ch.position.set(PP.cx,PP.y0,PP.seatZ);ch.rotation.x=-PP.ang;G.add(ch);V.chute=ch;const L=0.25;
 bx(ch,0.05,L,0.004,mAlu,0,-L/2+0.02,-0.002);for(const sg of[-1,1]){bx(ch,0.006,L,0.022,mProf,sg*0.027,-L/2+0.02,0.007);bx(ch,0.004,L,0.003,mBlk,sg*0.031,-L/2+0.02,0.019)}
 bx(ch,0.05,0.005,0.016,mProf,0,0.0215,0.006);   // tope del asiento
 const ylo=PP.y0-L*Math.cos(PP.ang)+0.03,zlo=PP.seatZ+(L-0.03)*Math.sin(PP.ang);
 bx(G,0.03,0.03,zlo-0.01,mProf,PP.cx,ylo,(zlo-0.01)/2);bx(G,0.06,0.06,0.004,mAluD,PP.cx,ylo,0.002);
 bx(G,0.03,0.02,PP.seatZ-0.012,mProf,PP.cx,PP.y0-0.012,(PP.seatZ-0.012)/2);bx(G,0.05,0.05,0.004,mAluD,PP.cx,PP.y0-0.012,0.002);
 V.insM=[];for(let i=0;i<PP.cap+1;i++){const m=new THREE.Group();ch.add(m);V.insM.push(m)}
 // módulo Pick&Place: columna con pie redondo, eje horizontal (Y) y eje vertical con ventosa de fuelle
 const cx=-0.048,cyy=-0.215,top=0.47;
 cy(G,0.05,0.006,mAluD,cx,cyy,0.003,'z');bx(G,0.04,0.04,top,mProf,cx,cyy,top/2);bx(G,0.042,0.042,0.004,mBlk,cx,cyy,top+0.002);
 for(let k=0;k<4;k++)bx(G,0.003,0.042,top,mAluD,cx+(k<2?-1:1)*0.0205,cyy+(k%2?0.012:-0.012),top/2);
 // eje horizontal: cuerpo fijo sobre la columna; el carro lleva el eje vertical
 const hz=0.42;bx(G,0.03,0.26,0.045,mGrey,PP.cx-0.024,-0.19,hz);bx(G,0.026,0.26,0.004,mAluD,PP.cx-0.024,-0.19,hz+0.0245);
 bx(G,0.06,0.04,0.04,mAluD,(cx+PP.cx-0.024)/2,cyy,hz);V.rH0=reed(G,PP.cx-0.04,-0.29,hz+0.01);V.rH1=reed(G,PP.cx-0.04,-0.11,hz+0.01);
 const hg=new THREE.Group();G.add(hg);V.hg=hg;   // se mueve en Y (0 → PP.y1−PP.y0)
 bx(hg,0.038,0.16,0.014,mSteel,PP.cx,PP.y0-0.07,hz+0.03);bx(hg,0.04,0.012,0.05,mAluD,PP.cx,PP.y0+0.008,hz+0.012);
 bx(hg,0.042,0.034,0.13,mGrey,PP.cx,PP.y0-0.03,0.36);bx(hg,0.044,0.03,0.008,mBlk,PP.cx,PP.y0-0.03,0.295);V.rV=reed(hg,PP.cx+0.022,PP.y0-0.03,0.40);
 cy(hg,0.004,0.02,mBlue,PP.cx+0.012,PP.y0-0.048,0.43,'z');cy(hg,0.004,0.02,mBlue,PP.cx-0.012,PP.y0-0.048,0.43,'z');
 const vg=new THREE.Group();hg.add(vg);V.vg=vg;   // se mueve en Z (0 → −PP.dz)
 bx(vg,0.024,0.012,0.13,mSteel,PP.cx,PP.y0-0.009,0.26);bx(vg,0.03,0.03,0.01,mAluD,PP.cx,PP.y0-0.004,0.198);
 cy(vg,0.009,0.03,mBlk,PP.cx,PP.y0,0.19,'z');cy(vg,0.004,0.01,mBlue,PP.cx+0.01,PP.y0,0.19,'x');
 const bel=cy(vg,0.011,0.02,mWhite,PP.cx,PP.y0,PP.zUp+0.01,'z');for(let k=0;k<3;k++)cy(vg,0.0125,0.003,mWhite,PP.cx,PP.y0,PP.zUp+0.004+k*0.006,'z');
 V.cupIns=new THREE.Group();V.cupIns.position.set(PP.cx,PP.y0,PP.zUp-IH);vg.add(V.cupIns);
 // terminal de válvulas, regulador de presión del eje Z y presostato de vacío en la columna
 bx(G,0.05,0.022,0.05,mGrey,cx,cyy-0.032,0.27);bx(G,0.05,0.023,0.01,mRed,cx,cyy-0.032,0.285);bx(G,0.05,0.023,0.01,mBlue,cx,cyy-0.032,0.272);V.vL=led(G,cx-0.012,cyy-0.044,0.295);
 cy(G,0.014,0.01,mWhite,cx+0.03,cyy-0.02,0.33,'y');bx(G,0.02,0.02,0.04,mBlk,cx+0.03,cyy-0.005,0.33);V.prs=led(G,cx-0.015,cyy-0.044,0.24,0x22dd44);
 buildAir(G);buildConsole(G,s)}
function drawPP(s){const V=s.V;V.hg.position.y=s.h*(PP.y1-PP.y0);V.vg.position.z=-s.v*PP.dz;
 const list=[s.seat,...s.chute];V.insM.forEach((m,i)=>{const k=list[i]||null;if(m.userData.k!==k){m.clear();if(k){const g=insMesh(k);m.add(g)}m.userData.k=k}m.visible=!!k;m.position.set(0,-(i?i*PP.pitch+0.004:0),0)});
 if(V.cupIns.userData.k!==(s.cup||null)){V.cupIns.clear();if(s.cup)V.cupIns.add(insMesh(s.cup));V.cupIns.userData.k=s.cup||null}
 setLed(V.rH0,s.I[4]);setLed(V.rH1,s.I[5]);setLed(V.rV,s.I[6]);setLed(V.prs,s.I[7]);setLed(V.vL,s.Qe[4]||s.Qe[5]||s.Qe[6]||s.Qe[7])}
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
// sensores de la cinta y del pupitre (comunes a todas las estaciones)
function sensBelt(s,I){const c=TYPES[s.type].cv,on=x=>s.belt.some(b=>Math.abs(b.x-x)<WR);
 I[0]=on(c.i0X)?1:0;I[1]=on(c.i1X)?1:0;I[2]=s.belt.some(b=>Math.abs(b.x-c.i2X)<WR)?0:1;
 I[8]=s.btn.start?1:0;I[9]=s.btn.stop?0:1;I[10]=s.key?1:0;I[11]=s.btn.reset?1:0;I[13]=s.estop?0:1;return I}
function sensDist(s){const I=sensBelt(s,Array(16).fill(0));if(s.fx&&s.push>0.07)I[1]=1;
 I[4]=s.cyl<0.03?1:0;I[5]=s.cyl>0.97?1:0;I[6]=!s.fx&&!s.stack.length?1:0;return I}
function tickDist(s,dt,Q){// Q: salidas efectivas (ya cortadas por la seta)
 // cilindro: válvula 5/2 monoestable; sin aire no se mueve
 const want=Q[4]?1:0;if(s.air){const v=dt/Math.max(0.1,s.cylT);let nc=want?Math.min(1,s.cyl+v):Math.max(0,s.cyl-v);
  // la pieza que empuja no puede entrar si en la cinta hay otra delante de la salida
  if(s.fx&&nc>s.cyl){const pf=DI.magY-WR+nc*DI.stroke,wy=Math.max(DI.magY,pf+WR);const block=s.belt.some(b=>Math.abs(b.x-DI.magX)<2*WR-0.001);if(block&&wy>DI.by-2*WR){nc=Math.min(nc,(DI.by-3*WR-(DI.magY-WR))/DI.stroke);nc=Math.max(nc,s.cyl)}}
  s.cyl=nc}
 const pf=DI.magY-WR+s.cyl*DI.stroke;
 if(s.fx){s.push=Math.max(s.push,pf+WR-DI.magY);if(DI.magY+s.push>=DI.by-0.004){const w=WP.find(x=>x.id===s.fx);if(w){w.loc={k:'belt',s:s.id,x:DI.magX};s.belt.push({id:w.id,x:DI.magX})}s.fx=null;s.push=0}}
 if(!s.fx&&s.stack.length&&s.cyl<0.15){s.fx=s.stack.shift();s.push=0;const w=WP.find(x=>x.id===s.fx);if(w)w.loc={k:'fx',s:s.id}}
 beltTick(s,dt,Q)}
// separador y cinta (comunes)
function beltTick(s,dt,Q){const c=TYPES[s.type].cv;
 // separador (imán giratorio)
 s.sep+=((Q[c.sepQ??2]?1:0)-s.sep)*Math.min(1,dt/0.04);
 // cinta: controlador de motor (horario/antihorario, las dos a la vez = parada rápida)
 const dir=Q[0]&&!Q[1]?-1:Q[1]&&!Q[0]?1:0,v=dir*s.beltV;s.bpos+=v*dt;
 if(dir){const list=s.belt.slice().sort((a,b)=>dir<0?a.x-b.x:b.x-a.x);let prev=null;const gone=[],stop=c.endStop&&!nextOf(s)?DI.bx0+WR+0.003:-9;
  for(const b of list){let x=b.x+v*dt;
   if(dir<0){x=Math.max(x,stop);if(prev)x=Math.max(x,prev.x+2*WR);if(s.sep>0.5&&b.x>=c.sepStop-0.004)x=Math.max(x,c.sepStop)}
   else{x=Math.min(x,DI.bx1-WR-0.002);if(prev)x=Math.min(x,prev.x-2*WR);if(s.sep>0.5&&b.x<=c.sepStop-2*WR-0.012)x=Math.min(x,c.sepStop-2*WR-0.016)}
   b.x=x;prev=b;if(x<DI.bx0-0.004)gone.push(b)}
  for(const b of gone){s.belt=s.belt.filter(o=>o!==b);const w=WP.find(o=>o.id===b.id);if(w)handOver(s,w)}}
 if(c.div)c.div(s,dt,Q)}
/* ---------------- física de la estación Pick&Place ---------------- */
function sensPP(s){const I=sensBelt(s,Array(16).fill(0));I[4]=s.h<0.03?1:0;I[5]=s.h>0.97?1:0;I[6]=s.v<0.05?1:0;I[7]=s.vac&&s.cup?1:0;return I}
function bodyUnderCup(s){const b=s.belt.find(o=>Math.abs(o.x-PP.cx)<0.012);return b?WP.find(w=>w.id===b.id):null}
function tickPP(s,dt,Q){
 if(s.air){// corredera: electroválvula 5/2 biestable (Q4 retrae, Q5 avanza); eje Z: monoestable (sin Q6 sube)
  const hv=dt/Math.max(0.1,s.cylT);if(Q[5]&&!Q[4])s.h=Math.min(1,s.h+hv);else if(Q[4]&&!Q[5])s.h=Math.max(0,s.h-hv);
  const vv=dt/PP.vT;s.v=Q[6]?Math.min(1,s.v+vv):Math.max(0,s.v-vv)}
 s.vac=Q[7]&&s.air?1:0;
 if(s.vac&&!s.cup&&s.v>0.95){// aspirar: el inserto del asiento, o el de la carcasa que hay debajo
  if(s.h<0.03&&s.seat){s.cup=s.seat;s.seat=null;s.seatW=0.4}
  else if(s.h>0.97){const w=bodyUnderCup(s);if(w&&w.ins){s.cup=w.ins;w.ins=null}}}
 if(!s.vac&&s.cup){// soltar: en la carcasa, de vuelta en el asiento o se cae
  const w=s.h>0.97&&s.v>0.6?bodyUnderCup(s):null;
  if(w&&!w.ins)w.ins=s.cup;else if(s.h<0.03&&s.v>0.6&&!s.seat)s.seat=s.cup;else s.lostIns=(s.lostIns||0)+1;s.cup=null}
 // el siguiente inserto baja por la rampa hasta el asiento
 if(!s.seat&&s.chute.length){s.seatW-=dt;if(s.seatW<=0){s.seat=s.chute.shift();s.seatW=0.4}}
 beltTick(s,dt,Q)}
/* ---------------- estación de separación (manual de Festo 8038803) ---------------- */
// Dos módulos de cinta: la cinta 1 cruza la placa como en las otras estaciones (entrada en +X, punto de recogida en −X) y la
// cinta 2 sale en ángulo recto hacia −Y. Un tope (Q3) retiene la pieza bajo el sensor de distancia (I3 / AIn0); el desviador
// (Q2, actuador giratorio con brazo) lleva la pieza a la cinta 2. Cotas aproximadas, tomadas del vídeo de Festo.
const SP={b2X:-0.04,y0:-0.052,y1:-0.33,i4Y:-0.075,i5Y:-0.302,stopY:-0.30,swX:0,swY:DI.by+0.045,swA:0.82,dsH:0.07,thr:0.051,colY:DI.by+0.085};
function buildSep(s){const G=basePlate(s),V=s.V,c=CV.sep,{bz,by}=DI;buildConveyor(G,s,c);
 // cinta 2 (hacia −Y)
 const X=SP.b2X,L=SP.y0-SP.y1,yc=(SP.y0+SP.y1)/2;
 for(const sg of[-1,1]){bx(G,0.004,L-0.004,0.04,mAlu,X+sg*0.019,yc,bz-0.024);bx(G,0.002,L-0.004,0.006,mAluD,X+sg*0.0215,yc,bz-0.006);bx(G,0.008,L-0.01,0.016,mAluD,X+sg*0.0265,yc,bz-0.003)}
 const tex=beltTex();tex.repeat.set(10,1);V.tex2=tex;const b=bx(G,L-0.024,0.03,0.003,new THREE.MeshStandardMaterial({map:tex,roughness:0.95}),X,yc,bz-0.0015);b.rotation.z=PI/2;
 bx(G,0.03,L-0.05,0.003,mBelt,X,yc,bz-0.04);
 for(const y of[SP.y0-0.012,SP.y1+0.012])cy(G,0.0195,0.03,mBelt,X,y,bz-0.0195,'x');
 for(const y of[-0.12,-0.28]){bx(G,0.04,0.003,bz-0.044,mAluD,X,y,(bz-0.044)/2);bx(G,0.05,0.035,0.003,mAluD,X,y,0.0015)}
 cy(G,0.02,0.07,mGrey,X+0.05,SP.y1+0.025,0.07,'x');bx(G,0.02,0.05,0.05,mGrey,X+0.02,SP.y1+0.025,0.07);   // motorreductor de la cinta 2
 bx(G,0.05,0.006,0.03,mAluD,X,SP.y1-0.004,bz+0.01);   // tope del final de la cinta 2
 // sensores de la cinta 2: barrera de luz al inicio (I4) y sensor al final (I5)
 for(const sg of[-1,1])bx(G,0.012,0.012,0.02,mBlk,X+sg*0.036,SP.i4Y,bz+0.008);V.s4=led(G,X+0.036,SP.i4Y,bz+0.02,0xffc400);
 const bm=new THREE.Mesh(new THREE.CylinderGeometry(0.0008,0.0008,0.06,6),new THREE.MeshBasicMaterial({color:0xff2020,transparent:true,opacity:0.7}));bm.rotation.z=PI/2;bm.position.set(X,SP.i4Y,bz+0.008);G.add(bm);V.beam4=bm;
 bx(G,0.012,0.012,0.012,mBlk,X+0.036,SP.i5Y,bz+0.008);V.s5=led(G,X+0.036,SP.i5Y,bz+0.016);
 // sensor de distancia encima del tope (columna en el lado +Y)
 const xs=c.sepStop;bx(G,0.014,0.014,bz+0.09,mProf,xs,SP.colY,(bz+0.09)/2);bx(G,0.012,SP.colY-by+0.01,0.01,mAluD,xs,(SP.colY+by)/2,bz+SP.dsH+0.04);
 bx(G,0.02,0.03,0.035,mBlk,xs,by,bz+SP.dsH+0.0175);bx(G,0.02,0.03,0.004,mBlue,xs,by,bz+SP.dsH+0.036);V.ds=led(G,xs+0.006,by-0.016,bz+SP.dsH+0.025);
 const sp=new THREE.Mesh(new THREE.CylinderGeometry(0.003,0.003,0.0008,12),new THREE.MeshBasicMaterial({color:0xff3030}));sp.rotation.x=PI/2;G.add(sp);V.spot=sp;sp.position.set(xs,by,bz+0.0006);
 // desviador: actuador giratorio bajo la placa blanca y brazo que barre la cinta 1 hacia la cinta 2
 bx(G,0.03,0.03,bz-0.05,mAluD,SP.swX,SP.swY+0.01,(bz-0.05)/2);bx(G,0.06,0.045,0.004,mWhite,SP.swX,SP.swY+0.004,bz-0.048);cy(G,0.016,0.03,mBlk,SP.swX,SP.swY,bz-0.03,'z');
 const arm=new THREE.Group();arm.position.set(SP.swX,SP.swY,bz+0.007);G.add(arm);V.arm=arm;cy(arm,0.011,0.016,mWhite,0,0,0,'z');bx(arm,0.092,0.007,0.014,mWhite,-0.046,0,0);bx(arm,0.03,0.016,0.004,mWhite,-0.02,0,0.007);
 V.swL=led(G,SP.swX+0.02,SP.swY+0.02,bz-0.045);
 // terminal de válvulas
 bx(G,0.05,0.03,0.04,mGrey,0.11,-0.25,0.02);bx(G,0.05,0.031,0.008,mRed,0.11,-0.25,0.03);V.vL=led(G,0.095,-0.266,0.035);
 buildAir(G);buildConsole(G,s)}
function drawSep(s){const V=s.V;V.arm.rotation.z=s.sw*SP.swA;V.tex2.offset.x=-s.bpos2/(SP.y0-SP.y1)*10;setLed(V.ds,s.I[3]);setLed(V.s4,s.I[4]);V.beam4.visible=!s.I[4];setLed(V.s5,s.I[5]);setLed(V.swL,s.sw>0.5);
 V.spot.position.z=DI.bz+SP.dsH-s.dist+0.0006;setLed(V.vL,s.Qe[2]||s.Qe[3])}
function sensSep(s){const I=sensBelt(s,Array(16).fill(0)),c=CV.sep;
 const b=s.belt.find(o=>Math.abs(o.x-c.sepStop)<0.013),w=b&&WP.find(o=>o.id===b.id);
 // sin pieza ve la cinta; con una carcasa vacía ve el fondo del hueco; con inserto, la cara del inserto
 s.dist=SP.dsH-(w?(w.ins?WH:WH-IH):0);const V=Math.max(0,Math.min(10,(s.dist-0.02)/0.06*10));s.ain=Math.round(V/10*27648);
 I[3]=s.dist<SP.thr?1:0;I[4]=s.b2.some(o=>Math.abs(o.y-SP.i4Y)<WR)?1:0;I[5]=s.b2.some(o=>Math.abs(o.y-SP.i5Y)<WR)?1:0;return I}
function tickSep(s,dt,Q){if(s.air){const v=dt/Math.max(0.1,s.cylT);s.sw=Q[2]?Math.min(1,s.sw+v):Math.max(0,s.sw-v)}beltTick(s,dt,Q)}
const outPt2=s=>l2w(s,[SP.b2X,SP.y1-0.01,DI.bz]);
CV.sep.div=function(s,dt,Q){// desvío a la cinta 2 y movimiento de la cinta 2 (se llama desde beltTick)
 const d2=Q[4]&&!Q[5]?-1:Q[5]&&!Q[4]?1:0,v2=d2*s.beltV;s.bpos2+=v2*dt;
 if(s.sw>0.5)for(const b of s.belt.slice())if(b.x<SP.b2X+0.025&&b.x>SP.b2X-0.03){
  if(d2<0&&!s.b2.some(o=>o.y>DI.by-2*WR-0.004)){s.belt=s.belt.filter(o=>o!==b);s.b2.push({id:b.id,y:DI.by,x0:b.x});const w=WP.find(o=>o.id===b.id);if(w)w.loc={k:'b2',s:s.id}}
  else b.x=SP.b2X+0.025}
 if(!d2)return;const list=s.b2.slice().sort((a,b)=>d2<0?a.y-b.y:b.y-a.y),nx=nextAt(s,outPt2(s)),gone=[];let prev=null;
 for(const b of list){let y=b.y+v2*dt;if(d2<0){if(!nx)y=Math.max(y,SP.stopY);if(prev)y=Math.max(y,prev.y+2*WR);if(y<SP.y1-0.004)gone.push(b)}else{y=Math.min(y,DI.by-0.03);if(prev)y=Math.min(y,prev.y-2*WR)}b.y=y;prev=b}
 for(const b of gone){s.b2=s.b2.filter(o=>o!==b);const w=WP.find(o=>o.id===b.id);if(!w)continue;if(nx&&TYPES[nx.type].accept(nx,w,outPt2(s)))continue;
  const p=l2w(s,[SP.b2X,SP.y1-0.025,0]);w.loc={k:'free',x:p[0],y:p[1],z:0,a:s.a};w.loc.z=supportZ(p[0],p[1],p[2]+0.2,w)}};
function poseSep(s,w){if(w.loc.k!=='b2')return poseBelt(s,w);const b=s.b2.find(o=>o.id===w.id),y=b?b.y:SP.stopY,k=b?Math.max(0,Math.min(1,(y-(DI.by-0.04))/0.04)):0;
 return[SP.b2X+((b?b.x0:SP.b2X)-SP.b2X)*k,y,DI.bz]}
function grabSep(s,w){if(w.loc.k==='b2'){s.b2=s.b2.filter(b=>b.id!==w.id);return true}return grabBelt(s,w)}
function surfSep(s,l){const r=surfPP(s,l);if(!r)return r;if(Math.abs(l[0]-SP.b2X)<0.02&&l[1]<SP.y0&&l[1]>SP.y1)return{z:DI.bz,b2:true};return r}
function loaderSep(s){const sw=c=>`<i class="sw" style="background:#${c.c.toString(16).padStart(6,'0')}"></i>`;
 return`<b>Carcasa vacía al inicio de la cinta</b>${Object.entries(COLS).map(([k,c])=>`<button data-mag="b:${k}" title="Poner una carcasa ${c.n} sin inserto al principio de la cinta 1">${sw(c)}+ ${c.n}</button>`).join('')}
 <span style="flex-basis:100%"></span><b>Carcasa con inserto</b>${Object.entries(COLS).map(([k,c])=>`<button data-mag="c:${k}" title="Poner una carcasa ${c.n} con termómetro al principio de la cinta 1">${sw(c)}+ ${c.n}</button>`).join('')}<button data-mag="belt" title="Quitar todas las piezas de las cintas y las que están sueltas">Retirar piezas</button>
 <label title="Simula la señal de la estación siguiente (I0.7) si no hay otra estación conectada"><input type="checkbox" id="mpNext"${s.nextReady?' checked':''}> Estación siguiente lista</label>`}
function loadActSep(s,k){if(/^[bc]:/.test(k)&&COLS[k.slice(2)]){const x=DI.bx1-WR-0.006;if(!s.belt.some(b=>b.x>x-2*WR)){const w={id:wpN++,col:k.slice(2),ins:k[0]==='c'?'th':null,loc:{k:'belt',s:s.id,x}};WP.push(w);s.belt.push({id:w.id,x})}}
 if(k==='belt'){for(const w of WP.slice())if(w.loc.k==='b2'&&w.loc.s===s.id)delWp(w);s.b2=[]}}
TYPES.sep.ioX=s=>`<h3>Entrada analógica</h3><table class="mp-io"><thead><tr><th class="v">Valor</th><th>PLC</th><th>Festo</th><th>Significado</th><th></th></tr></thead><tbody><tr><td class="v notr">${s.ain}</td><td><code class="notr">%IW${s.ib+2}</code></td><td class="notr"><code>AIn0</code></td><td>Sensor de distancia (salida analógica, 0–10 V = 0–27648)</td><td class="notr">${(s.ain/2764.8).toFixed(2)} V · ${Math.round(s.dist*1000)} mm</td></tr></tbody></table>`;
function helpSep(s){return`<h3>Funcionamiento (manual de Festo 8038803, apartado 9)</h3><p>La estación de separación reparte las piezas entre dos cintas según lo que mide el sensor de distancia que hay encima del tope. Aquí el sensor está ajustado (teach-in) para distinguir las carcasas con inserto (ve la cara del inserto, más cerca) de las vacías (ve el fondo del hueco). Condición inicial: no hay pieza al principio de la cinta 1. Posición inicial: tope extendido, desviador retraído y cintas paradas.</p>
 <ol><li>Cuando se detecta una pieza al principio (I0), la cinta 1 la lleva hasta el tope.</li><li>El sensor delante del tope (I1) para la cinta.</li><li>El sensor de distancia (I3 y la entrada analógica AIn0) identifica la pieza.</li><li>Carcasa con inserto: si el punto de recogida está libre (piloto Q1 apagado), se retira el tope y la cinta 1 la lleva al final, donde se para y se enciende el piloto Q1.</li><li>Carcasa sin inserto: si la cinta 2 no está llena (piloto Q2 apagado), se retira el tope, se extiende el desviador y se encienden las dos cintas. Cuando la pieza pasa la barrera de luz del inicio de la cinta 2 (I4), se vuelve a extender el tope, se retira el desviador y se para la cinta 1. La cinta 2 lleva la pieza hasta el final (I5).</li></ol>
 <p>En la cinta 2 caben 6 piezas; con la séptima la barrera de luz del inicio queda tapada y se enciende el piloto Q2 (cinta 2 llena).</p>
 <h3>GRAFCET de ejemplo</h3><p><b>G1 · Modos de marcha</b>: igual que en las otras estaciones.</p>
 <p><b>G2 · Producción</b>: en reposo el tope está extendido y la estación avisa con «Lista» (Q0.7) a la anterior. Con una pieza al inicio la lleva al tope (X11) y la mide (X12). Divergencia en O: con inserto va al punto de recogida (X13-X15); sin inserto va a la cinta 2 (X16-X18).</p>
 <h3>Con las otras estaciones y los robots</h3><p>Por defecto la estación Pick&amp;Place entrega aquí sus piezas: si la rampa de insertos se queda vacía, las carcasas llegan sin inserto y se apartan a la cinta 2. Los robots pueden coger las piezas del punto de recogida (final de la cinta 1) o del final de la cinta 2. Si pones otra estación al final de la cinta 1 o de la cinta 2, la pieza pasa a ella.</p>
 <h3>Simplificaciones</h3><p class="mut">Cotas aproximadas, tomadas del vídeo de Festo. Rango de la salida analógica (20–80 mm = 0–10 V) y umbral de la salida de conmutación (51 mm) elegidos para el simulador. I0.7 y Q0.7 son señales del simulador para enlazar estaciones. La entrada analógica se lee en el PLC en %IW (dirección de entradas + 2).</p>`}
/* ---------------- estación de clasificación (manual de Festo 8046391) ---------------- */
// Cinta de 350 mm (sin sensores intermedio y final ni separador), tope neumático (Q3 lo retira), módulo de detección con
// barrera de horquilla (I4), sensor óptico de reflexión directa (I5: roja o metálica = «no negra») e inductivo (I6: metálica),
// dos desviadores eléctricos (Q1/Q2, sensores de «extendido» I1/I3) y tres rampas hacia −Y con una barrera réflex de «rampa llena» (I2).
// Roja → rampa del principio (desviador 1), metálica → rampa del centro (desviador 2), negra → rampa del final de la cinta.
// Cotas medidas en la animación 3D de Festo (cinta y rampas) y redondeadas.
const SO={xc:[0.022,-0.055,-0.128],piv:[0.061,-0.016],pY:0.026,L:0.07,aR:18*d2r,aE:68*d2r,stopX:0.088,dX:0.112,i0X:0.145,y0:-0.054,y1:-0.289,ang:16*d2r,beamY:-0.13,dfT:0.12,stT:0.15,vS:0.22};
SO.uA=DI.by-SO.y0;SO.Ls=(SO.y0-SO.y1)/Math.cos(SO.ang);SO.uMax=SO.uA+SO.Ls-WR;SO.z0=DI.bz-0.002;
const soZ=y=>SO.z0-(SO.y0-y)*Math.tan(SO.ang);// altura del fondo de la rampa
const soPose=(k,u)=>{const x=SO.xc[k];if(u<SO.uA)return[x,DI.by-u,DI.bz,0];const d=u-SO.uA;return[x,SO.y0-d*Math.cos(SO.ang),SO.z0-d*Math.sin(SO.ang),SO.ang]};
CV.sort={i0X:SO.i0X,i1X:0,i2X:0,sepX:0,sepStop:-9,bare:true,gaps:SO.xc};
const IO_SORT={
 I:[['B_inicio','Pieza al inicio de la cinta (barrera de horquilla)','I0'],['Desviador1_fuera','Desviador 1 extendido','I1'],['Rampa_llena','Rampa llena (barrera réflex sobre las tres rampas)','I2'],['Desviador2_fuera','Desviador 2 extendido','I3'],
  ['Pieza_detectada','Pieza en el módulo de detección (barrera de horquilla)','I4'],['No_negra','Pieza no negra (sensor óptico de reflexión directa: roja o metálica)','I5'],['Metalica','Pieza metálica (sensor inductivo)','I6'],null,
  ['Marcha','Pupitre: pulsador MARCHA (START, NA)','I1.0'],['Paro','Pupitre: pulsador PARO (STOP, NC: 0 = pulsado)','I1.1'],['Auto','Pupitre: llave AUTO/MAN (1 = automático)','I1.2'],['Rearme','Pupitre: pulsador REARME (RESET)','I1.3'],null,['Seta','Parada de emergencia (1 = desenclavada)','I1.5'],null,null],
 Q:[['Cinta_adelante','Cinta avanza','Q0'],['Desviador1','Extender el desviador 1 (rampa del principio)','Q1'],['Desviador2','Extender el desviador 2 (rampa del centro)','Q2'],['Retirar_tope','Retirar el tope (deja pasar la pieza)','Q3'],
  null,null,null,['Lista','Estación lista para recibir (simulador)','Q7'],
  ['L_marcha','Pupitre: piloto de MARCHA','Q1.0'],['L_rearme','Pupitre: piloto de REARME','Q1.1'],['L_Q1','Pupitre: piloto Q1','Q1.2'],['L_Q2','Pupitre: piloto Q2 (rampa llena)','Q1.3'],null,null,null,null]};
function demoSort(){const s=(n,x,y,acts,cmt,init)=>({id:'s'+n,n,init:!!init,x,y,acts,cmt}),t=(id,x,y,cond,up,dn,cmt)=>({id,x,y,cond,up:up.map(n=>'s'+n),dn:dn.map(n=>'s'+n),cmt:cmt||''});
 return{charts:[
  {name:'G1',cmt:'Modos de marcha',steps:[s(0,200,60,'L_rearme\nF/G2:{10}','Esperando rearme',1),s(1,200,180,'F/G2:{10}','Rearme'),s(2,200,300,'L_marcha','Preparada'),s(3,200,420,'L_Q2 ? Rampa_llena','Ciclo')],
   trans:[t('t0',200,120,'↑Rearme & Seta',[0],[1]),t('t1',200,240,'!Desviador1_fuera & !Desviador2_fuera & t/X1/1s',[1],[2]),t('t2',200,360,'↑Marcha',[2],[3]),
    t('t3',200,480,'!Paro | !Auto & X10',[3],[2],'fin de ciclo'),t('t4',620,240,'!Seta',[1],[0],'emergencia'),t('t5',620,360,'!Seta',[2],[0]),t('t6',620,480,'!Seta',[3],[0])]},
  {name:'G2',cmt:'Producción',steps:[s(10,560,60,'Lista ? !B_inicio & !Rampa_llena','Reposo',1),s(11,560,180,'Cinta_adelante','Al tope'),s(12,560,300,'Cinta_adelante','Identificar'),
    s(13,200,420,'Retirar_tope\nCinta_adelante','Negra: al final'),
    s(14,560,420,'Desviador2\nCinta_adelante','Desviador 2'),s(15,560,540,'Desviador2\nRetirar_tope\nCinta_adelante','Metálica: al centro'),
    s(16,920,420,'Desviador1\nCinta_adelante','Desviador 1'),s(17,920,540,'Desviador1\nRetirar_tope\nCinta_adelante','Roja: al principio'),
    s(18,560,780,'','Fin')],
   trans:[t('t10',560,120,'X3 & B_inicio & !Rampa_llena',[10],[11]),t('t11',560,240,'Pieza_detectada',[11],[12]),
    t('t12',200,360,'t/X12/0.3s & !No_negra',[12],[13],'negra'),t('t13',560,360,'t/X12/0.3s & Metalica',[12],[14],'metálica'),t('t14',920,360,'t/X12/0.3s & No_negra & !Metalica',[12],[16],'roja'),
    t('t15',200,720,'t/X13/3.5s',[13],[18]),t('t16',560,480,'Desviador2_fuera',[14],[15]),t('t17',560,720,'t/X15/3s',[15],[18]),
    t('t18',920,480,'Desviador1_fuera',[16],[17]),t('t19',920,720,'t/X17/2.5s',[17],[18]),t('t20',560,840,'!Desviador1_fuera & !Desviador2_fuera',[18],[10])]}]}}
function buildSort(s){const G=basePlate(s),V=s.V,{bz,by}=DI;buildConveyor(G,s,CV.sort);
 // rampas (módulo de rampa, 3 unidades) con soportes
 V.ch=[];for(const x of SO.xc){const C=new THREE.Group();C.position.set(x,SO.y0,SO.z0);C.rotation.x=SO.ang;G.add(C);const L=SO.Ls+0.004;
  bx(C,0.05,L,0.003,mAlu,0,-L/2,-0.0015);for(const sg of[-1,1])bx(C,0.003,L,0.022,mAluD,sg*0.0265,-L/2,0.008);bx(C,0.056,0.004,0.026,mAluD,0,-L+0.002,0.011)}
 for(const y of[-0.10,-0.25]){const z=soZ(y)-0.004;bx(G,0.26,0.016,0.016,mProf,-0.05,y,z-0.008);for(const x of[0.068,-0.168])bx(G,0.016,0.016,z-0.016,mProf,x,y,(z-0.016)/2)}
 // barrera réflex de «rampa llena»: emisor/receptor en +X, reflector en −X
 const zb=soZ(SO.beamY)+0.014;for(const x of[0.075,-0.168])bx(G,0.012,0.012,zb,mProf,x,SO.beamY-0.02,zb/2);
 bx(G,0.016,0.03,0.03,mBlk,0.075,SO.beamY,zb);V.sF=led(G,0.075,SO.beamY+0.016,zb+0.008);bx(G,0.004,0.03,0.03,mRed,-0.166,SO.beamY,zb);
 const bm=new THREE.Mesh(new THREE.CylinderGeometry(0.0008,0.0008,0.24,6),new THREE.MeshBasicMaterial({color:0xff2020,transparent:true,opacity:0.7}));bm.rotation.z=PI/2;bm.position.set(-0.046,SO.beamY,zb);G.add(bm);V.beamF=bm;
 // desviadores eléctricos (imán giratorio con brazo) en el lado +Y, con sensor inductivo de «extendido»
 V.df=[];V.dfL=[];SO.piv.forEach((px,k)=>{bx(G,0.03,0.03,bz-0.035,mAluD,px,SO.pY+0.01,(bz-0.035)/2);cy(G,0.016,0.03,mBlk,px,SO.pY,bz-0.018,'z');cy(G,0.005,0.012,mSteel,px,SO.pY,bz+0.002,'z');
  const A=new THREE.Group();A.position.set(px,SO.pY,bz+0.013);G.add(A);cy(A,0.008,0.024,mAluD,0,0,0,'z');bx(A,SO.L,0.004,0.022,mAlu,-SO.L/2,0,0);bx(A,0.012,0.008,0.022,mAluD,-SO.L+0.006,0.002,0);V.df.push(A);
  bx(G,0.012,0.01,0.008,mBlue,px+0.022,SO.pY+0.004,bz-0.02);V.dfL.push(led(G,px+0.022,SO.pY+0.004,bz-0.014))});
 // guía curva al final de la cinta: lleva la pieza a la tercera rampa
 const gd=bx(G,0.006,0.07,0.022,mAlu,-0.157,by-0.004,bz+0.011);gd.rotation.z=0.35;bx(G,0.02,0.006,0.022,mAlu,-0.165,by+0.027,bz+0.011);
 // tope neumático (lado −Y): el dedo cruza la cinta cuando está extendido
 const sx=SO.stopX;bx(G,0.03,0.022,bz-0.01,mAluD,sx,by-0.052,(bz-0.01)/2);bx(G,0.026,0.026,0.026,mGrey,sx,by-0.05,bz+0.004);
 const fg=new THREE.Group();G.add(fg);bx(fg,0.008,0.04,0.008,mSteel,0,0,0);fg.position.set(sx,by-0.008,bz+0.008);V.stop=fg;V.stL=led(G,sx+0.014,by-0.05,bz+0.012);
 // módulo de detección: pórtico sobre el tope con inductivo y óptico encima de la pieza y barrera de horquilla a los lados
 const dx=SO.dX,px=dx+0.016;for(const y of[by+0.05,by-0.075])bx(G,0.018,0.018,0.24,mProf,px,y,0.12);bx(G,0.018,0.143,0.018,mProf,px,by-0.0125,0.249);
 bx(G,0.06,0.07,0.04,mBlk,dx,by-0.0125,0.278);bx(G,0.02,0.072,0.03,mBlue,dx-0.012,by-0.0125,0.28);bx(G,0.016,0.072,0.03,mRed,dx+0.008,by-0.0125,0.28);
 bx(G,0.004,0.05,0.09,mAluD,px-0.011,by,bz+WH+0.075);bx(G,0.03,0.05,0.004,mAluD,dx+0.004,by,bz+WH+0.05);
 cy(G,0.006,0.045,mSteel,dx,by+0.011,bz+WH+0.028,'z');V.dI6=led(G,dx,by+0.011,bz+WH+0.052,0xffc400);
 bx(G,0.012,0.014,0.03,mBlk,dx,by-0.011,bz+WH+0.03);V.dI5=led(G,dx+0.007,by-0.011,bz+WH+0.04,0xffc400);
 for(const sg of[-1,1])bx(G,0.012,0.008,0.03,mBlk,dx-0.004,by+sg*0.032,bz+0.008);bx(G,0.012,0.072,0.008,mBlk,dx-0.004,by,bz-0.01);V.dI4=led(G,dx-0.004,by+0.037,bz+0.02,0xffc400);
 // válvula del tope y unidad de aire (lado +X, fuera de las rampas)
 bx(G,0.035,0.045,0.035,mGrey,0.12,-0.21,0.0175);bx(G,0.035,0.046,0.008,mRed,0.12,-0.21,0.03);V.vL=led(G,0.105,-0.233,0.03);
 buildAir(G,0.235);buildConsole(G,s)}
function drawSort(s){const V=s.V;V.df.forEach((A,k)=>{A.rotation.z=SO.aR+s.df[k]*(SO.aE-SO.aR);setLed(V.dfL[k],s.I[k?3:1])});
 V.stop.position.y=DI.by-0.008-s.stp*0.036;setLed(V.stL,s.stp<0.5);setLed(V.vL,s.Qe[3]);setLed(V.sF,!s.I[2]);V.beamF.visible=!s.I[2];
 setLed(V.dI4,s.I[4]);setLed(V.dI5,s.I[5]);setLed(V.dI6,s.I[6])}
function sensSort(s){const I=sensBelt(s,Array(16).fill(0)),at=s.belt.find(b=>Math.abs(b.x-SO.dX)<0.012),w=at&&WP.find(o=>o.id===at.id);
 I[0]=s.belt.some(b=>Math.abs(b.x-SO.i0X)<WR)?1:0;I[1]=s.df[0]>0.9?1:0;I[3]=s.df[1]>0.9?1:0;
 I[2]=s.ch.some((c,k)=>c.some(o=>o.u>=SO.uA&&Math.abs(soPose(k,o.u)[1]-SO.beamY)<WR))?1:0;
 I[4]=at?1:0;I[5]=w&&w.col!=='n'?1:0;I[6]=w&&w.col==='p'?1:0;I[7]=0;return I}
const soFree=(s,k)=>s.ch[k].every(c=>c.u>=0.06);
function soToChute(s,k,b){s.belt=s.belt.filter(o=>o!==b);s.ch[k].push({id:b.id,u:0});const w=WP.find(o=>o.id===b.id);if(w)w.loc={k:'ch',s:s.id,c:k}}
function tickSort(s,dt,Q){
 if(s.air){const v=dt/SO.stT;s.stp=Q[3]?Math.min(1,s.stp+v):Math.max(0,s.stp-v)}// tope: válvula 5/2 monoestable, sin Q3 extendido
 for(let k=0;k<2;k++){const v=dt/SO.dfT;s.df[k]=Q[1+k]?Math.min(1,s.df[k]+v):Math.max(0,s.df[k]-v)}// desviadores eléctricos
 const dir=Q[0]?-1:0,v=dir*s.beltV;s.bpos+=v*dt;
 if(dir){let prev=null;for(const b of s.belt.slice().sort((p,q)=>p.x-q.x)){let x=b.x+v*dt,gone=false;
   if(s.stp<0.5&&b.x>=SO.dX-0.004)x=Math.max(x,SO.dX);if(prev)x=Math.max(x,prev.x+2*WR);
   for(let k=0;k<2&&!gone;k++){const cx=SO.xc[k]+0.01;if(s.df[k]>0.5&&b.x>=cx-0.002&&x<cx){x=cx;if(s.df[k]>0.9&&soFree(s,k)){soToChute(s,k,b);gone=true}}}
   if(!gone&&x<=SO.xc[2]){x=SO.xc[2];if(soFree(s,2)){soToChute(s,2,b);gone=true}}
   if(!gone){b.x=x;prev=b}}}
 // las piezas bajan por la rampa hasta el tope del final o hasta la anterior
 for(const c of s.ch){let lim=SO.uMax;for(const o of c.slice().sort((p,q)=>q.u-p.u)){o.u=Math.max(o.u,Math.min(o.u+SO.vS*dt,lim));lim=o.u-2*WR}}}
function poseSort(s,w){if(w.loc.k!=='ch')return poseBelt(s,w);const o=(s.ch[w.loc.c]||[]).find(c=>c.id===w.id);return soPose(w.loc.c,o?o.u:SO.uMax)}
function grabSort(s,w){if(w.loc.k==='ch'){const c=s.ch[w.loc.c],o=c&&c.find(q=>q.id===w.id);if(!o||o.u<SO.uA)return false;c.splice(c.indexOf(o),1);return true}return grabBelt(s,w)}
function surfSort(s,l){const r=surfPP(s,l);if(!r)return r;
 for(let k=0;k<3;k++)if(Math.abs(l[0]-SO.xc[k])<0.025&&l[1]<SO.y0&&l[1]>SO.y1)return{z:soZ(l[1]),put:(w,p)=>{const u=SO.uA+(SO.y0-p[1])/Math.cos(SO.ang);
  if(p[2]<soZ(p[1])-0.015||p[2]>soZ(p[1])+0.08||s.ch[k].some(o=>Math.abs(o.u-u)<2*WR-0.002))return false;s.ch[k].push({id:w.id,u:Math.min(u,SO.uMax)});w.loc={k:'ch',s:s.id,c:k};return true}};
 return r}
function loaderSort(s){const sw=c=>`<i class="sw" style="background:#${c.c.toString(16).padStart(6,'0')}"></i>`;
 return`<b>Pieza al inicio de la cinta</b>${Object.entries(COLS).map(([k,c])=>`<button data-mag="b:${k}" title="Poner una pieza ${c.n} al principio de la cinta">${sw(c)}+ ${c.n}</button>`).join('')}
 <button data-mag="clr" title="Quitar las piezas de las tres rampas">Vaciar rampas</button><button data-mag="belt" title="Quitar todas las piezas de la cinta y las que están sueltas">Retirar piezas</button>`}
function loadActSort(s,k){if(k.startsWith('b:')&&COLS[k.slice(2)]){const x=DI.bx1-WR-0.006;if(!s.belt.some(b=>b.x>x-2*WR)){const w={id:wpN++,col:k.slice(2),ins:null,loc:{k:'belt',s:s.id,x}};WP.push(w);s.belt.push({id:w.id,x})}}
 if(k==='clr'){for(const w of WP.slice())if(w.loc.k==='ch'&&w.loc.s===s.id)delWp(w);s.ch=[[],[],[]]}}
function helpSort(s){return`<h3>Funcionamiento (manual de Festo 8046391, apartados 8 y 9)</h3><p>La estación de clasificación reparte las piezas en tres rampas según su color y su material. Una pieza puesta al principio de la cinta la detecta la barrera de horquilla (I0). El tope neumático la para en el módulo de detección, donde la barrera de horquilla (I4) ve todas las piezas, el sensor óptico de reflexión directa (I5) las rojas y las metálicas, y el sensor inductivo (I6) solo las metálicas. Condición inicial: hay una pieza al principio de la cinta. Posición inicial: cinta parada, tope extendido, desviadores 1 y 2 retraídos y rampas no llenas.</p>
 <ol><li>Se detecta una pieza al principio de la cinta y se enciende la cinta.</li><li>La pieza llega al tope y se identifica.</li><li><b>Negra</b> (I5 = 0): se retira el tope y la pieza va a la rampa del final de la cinta.</li><li><b>Metálica</b> (I6 = 1): se extiende el desviador 2 (I3 lo confirma), se retira el tope y la pieza cae en la rampa del centro; después se retrae el desviador 2.</li><li><b>Roja</b> (I5 = 1, I6 = 0): se extiende el desviador 1 (I1), se retira el tope y la pieza cae en la rampa del principio; después se retrae el desviador 1.</li><li>Se para la cinta y se vuelve a extender el tope.</li></ol>
 <p>La barrera réflex cruza las tres rampas: cuando una rampa se llena hasta ella (I2) se enciende el piloto Q2 y la estación deja de aceptar piezas. Vacía las rampas con el botón «Vaciar rampas» o coge las piezas con un robot. En cada rampa caben 6 piezas.</p>
 <h3>GRAFCET de ejemplo</h3><p><b>G1 · Modos de marcha</b>: igual que en las otras estaciones; en ciclo enciende el piloto Q2 si una rampa está llena.</p>
 <p><b>G2 · Producción</b>: en reposo el tope está extendido y la estación avisa con «Lista» (Q0.7). Con una pieza al inicio la lleva al tope (X11) y la identifica (X12). Divergencia en O según la pieza: negra (X13), metálica (X14-X15) o roja (X16-X17). Las piezas no tienen sensor en las rampas, así que el GRAFCET espera un tiempo (como en el manual, «pieza clasificada») y retrae los desviadores (X18).</p>
 <h3>Con las otras estaciones y los robots</h3><p>Por defecto la estación está en su carro junto al borde −X de la mesa, con el principio de la cinta al alcance del UR3: el robot puede coger las piezas del punto de recogida de la estación de separación y dejarlas aquí. Si pones otra estación con el final de su cinta junto al principio de esta, la pieza pasa sola. Los robots también pueden coger piezas de las rampas.</p>
 <h3>Simplificaciones</h3><p class="mut">Cotas tomadas de la animación 3D de Festo y redondeadas. Los desviadores son eléctricos (funcionan sin aire); el tope es neumático. Las carcasas con inserto se clasifican por el color de la carcasa. I0.7 no se usa y Q0.7 es la señal del simulador para enlazar estaciones.</p>`}
TYPES.sort={name:'Clasificación',ref:'8046325',io:IO_SORT,demo:demoSort,
 init(s){Object.assign(s,{belt:[],ch:[[],[],[]],bpos:0,sep:0,stp:0,df:[0,0],air:true,btn:{start:0,stop:0,reset:0},key:1,estop:0,nextReady:0,cylT:s.cylT||0.15,beltV:s.beltV||0.12})},
 build:buildSort,tick:tickSort,sensors:sensSort,accept:acceptBelt,outPt:()=>[99,99,99],inPt,draw:drawSort,cv:CV.sort,hs:{i:7,q:7},wirable:[7,12,14,15],
 surfaces:surfSort,wpPose:poseSort,grabFrom:grabSort,help:helpSort,loader:loaderSort,load:loadActSort,
 saveX:s=>({ch:s.ch.map(c=>c.slice().sort((p,q)=>q.u-p.u).map(o=>{const w=WP.find(x=>x.id===o.id);return w?w.col+(w.ins?':'+w.ins:''):null}).filter(Boolean))}),
 loadX:(s,o)=>{(o.ch||[]).slice(0,3).forEach((c,k)=>{let u=SO.uMax;for(const e of c.slice(0,6)){const[col,ins]=String(e).split(':');if(!COLS[col])continue;const w={id:wpN++,col,ins:INS[ins]?ins:null,loc:{k:'ch',s:s.id,c:k}};WP.push(w);s.ch[k].push({id:w.id,u});u-=2*WR}})},
 card:'7 entradas, 4 salidas · 24 V DC · 6 bar',scl:'plcsim/Clasificacion_ejemplo.scl'};
/* ---------------- estación de medición (manual de Festo 8038624) ---------------- */
// Cinta de 350 mm con tope (Q3, el separador de la cinta junto al principio) y separador eléctrico con palanca (Q2) que expulsa
// a una rampa hacia −Y. Módulo giratorio-elevador con pinza paralela (Q4 abrir, Q5 bajar, Q6 girar a la mesa) que lleva la
// pieza del tope a la mesa de medición, donde un sensor de distancia (I3 y AIn0) mide su altura, y la devuelve a la cinta.
// Cotas aproximadas, tomadas del vídeo de Festo.
const MS={px:0.105,cx:0.065,cy:-0.115,swA:100*d2r,zj:DI.bz+WH/2,lift:0.045,dsH:0.15,ejX:0,ejY:DI.by+0.045,ejL:0.12,ejA:28*d2r,slX:-0.105,liftT:0.35,swT:0.9,grT:0.15,thr:0.02};
MS.r=Math.hypot(MS.px-MS.cx,DI.by-MS.cy);MS.a0=Math.atan2(DI.by-MS.cy,MS.px-MS.cx);MS.tx=MS.cx+MS.r*Math.cos(MS.a0+MS.swA);MS.ty=MS.cy+MS.r*Math.sin(MS.a0+MS.swA);
CV.meas={i0X:0.15,i1X:MS.px,i2X:-0.138,sepX:MS.px-0.028,sepStop:MS.px,sepQ:3,gap:MS.slX,endStop:true};
const IO_MEAS={
 I:[['B_inicio','Pieza al inicio de la cinta','I0'],['B_medio','Pieza en el tope (sensor de reflexión directa)','I1'],['B_fin_libre','NO hay pieza al final de la cinta','I2'],['Altura_ok','Sensor de distancia, salida de conmutación (1 = altura correcta)','I3'],
  ['Pinza_abierta','Pinza abierta','I4'],['Pinza_arriba','Pinza arriba','I5'],['En_cinta','Módulo giratorio en posición «cinta»','I6'],['En_mesa','Módulo giratorio en posición «mesa de medición»','I7'],
  ['Marcha','Pupitre: pulsador MARCHA (START, NA)','I1.0'],['Paro','Pupitre: pulsador PARO (STOP, NC: 0 = pulsado)','I1.1'],['Auto','Pupitre: llave AUTO/MAN (1 = automático)','I1.2'],['Rearme','Pupitre: pulsador REARME (RESET)','I1.3'],['Sig_lista','Estación siguiente lista (simulador)','I1.4'],['Seta','Parada de emergencia (1 = desenclavada)','I1.5'],null,null],
 Q:[['Cinta_adelante','Cinta avanza','Q0'],['Cinta_atras','Cinta retrocede','Q1'],['Expulsor','Avance del separador eléctrico (expulsa la pieza a la rampa)','Q2'],['Tope','Activar el tope','Q3'],
  ['Abrir_pinza','Abrir la pinza','Q4'],['Bajar_pinza','Bajar la pinza','Q5'],['Girar_a_mesa','Girar el módulo a la mesa de medición','Q6'],['Lista','Estación lista para recibir (simulador)','Q7'],
  ['L_marcha','Pupitre: piloto de MARCHA','Q1.0'],['L_rearme','Pupitre: piloto de REARME','Q1.1'],['L_Q1','Pupitre: piloto Q1 (altura correcta)','Q1.2'],['L_Q2','Pupitre: piloto Q2 (pieza rechazada)','Q1.3'],null,null,null,null]};
function demoMeas(){const s=(n,x,y,acts,cmt,init)=>({id:'s'+n,n,init:!!init,x,y,acts,cmt}),t=(id,x,y,cond,up,dn,cmt)=>({id,x,y,cond,up:up.map(n=>'s'+n),dn:dn.map(n=>'s'+n),cmt:cmt||''});
 const Y=k=>60+k*120;
 return{charts:[
  {name:'G1',cmt:'Modos de marcha',steps:[s(0,200,60,'L_rearme\nF/G2:{10}','Esperando rearme',1),s(1,200,180,'F/G2:{10}','Rearme'),s(2,200,300,'L_marcha','Preparada'),s(3,200,420,'L_Q1 ? M1 & X29\nL_Q2 ? X31','Ciclo')],
   trans:[t('t0',200,120,'↑Rearme & Seta',[0],[1]),t('t1',200,240,'En_cinta & Pinza_arriba & !Pinza_abierta & t/X1/1s',[1],[2]),t('t2',200,360,'↑Marcha',[2],[3]),
    t('t3',200,480,'!Paro | !Auto & X10',[3],[2],'fin de ciclo'),t('t4',780,240,'!Seta',[1],[0],'emergencia'),t('t5',780,360,'!Seta',[2],[0]),t('t6',780,480,'!Seta',[3],[0])]},
  {name:'G2',cmt:'Producción',steps:[s(10,200,Y(0),'Tope\nLista ? !B_inicio','Reposo',1),s(11,200,Y(1),'Tope\nCinta_adelante','Al tope'),s(12,200,Y(2),'Tope\nAbrir_pinza','Abrir pinza'),
    s(13,200,Y(3),'Tope\nAbrir_pinza\nBajar_pinza','Bajar'),s(14,200,Y(4),'Tope\nBajar_pinza','Coger'),s(15,200,Y(5),'Tope','Subir'),s(16,200,Y(6),'Tope\nGirar_a_mesa','A la mesa'),
    s(17,200,Y(7),'Tope\nGirar_a_mesa\nBajar_pinza','Bajar'),s(18,200,Y(8),'Tope\nGirar_a_mesa\nBajar_pinza\nAbrir_pinza','Soltar'),s(19,200,Y(9),'Tope\nGirar_a_mesa\nAbrir_pinza','Subir'),
    s(20,200,Y(10),'Tope\nGirar_a_mesa\nAbrir_pinza\nM1 := Altura_ok','Medir'),s(21,200,Y(11),'Tope\nGirar_a_mesa\nAbrir_pinza\nBajar_pinza','Bajar'),s(22,200,Y(12),'Tope\nGirar_a_mesa\nBajar_pinza','Coger'),
    s(23,200,Y(13),'Tope\nGirar_a_mesa','Subir'),s(24,200,Y(14),'Tope','A la cinta'),s(25,200,Y(15),'Tope\nBajar_pinza','Bajar'),s(26,200,Y(16),'Tope\nBajar_pinza\nAbrir_pinza','Soltar'),
    s(27,200,Y(17),'Tope\nAbrir_pinza','Subir'),s(28,200,Y(18),'Cinta_adelante','Altura correcta'),s(29,200,Y(19),'','Al final'),s(30,200,Y(20),'Cinta_adelante','Entregar'),
    s(31,560,Y(18),'Expulsor\nCinta_adelante','Expulsar')],
   trans:[t('t10',200,Y(0)+60,'X3 & B_inicio',[10],[11]),t('t11',200,Y(1)+60,'B_medio',[11],[12]),t('t12',200,Y(2)+60,'Pinza_abierta',[12],[13]),t('t13',200,Y(3)+60,'t/X13/0.6s',[13],[14]),
    t('t14',200,Y(4)+60,'t/X14/0.3s',[14],[15]),t('t15',200,Y(5)+60,'Pinza_arriba',[15],[16]),t('t16',200,Y(6)+60,'En_mesa',[16],[17]),t('t17',200,Y(7)+60,'t/X17/0.6s',[17],[18]),
    t('t18',200,Y(8)+60,'Pinza_abierta',[18],[19]),t('t19',200,Y(9)+60,'Pinza_arriba',[19],[20]),t('t20',200,Y(10)+60,'t/X20/0.5s',[20],[21]),t('t21',200,Y(11)+60,'t/X21/0.6s',[21],[22]),
    t('t22',200,Y(12)+60,'t/X22/0.3s',[22],[23]),t('t23',200,Y(13)+60,'Pinza_arriba',[23],[24]),t('t24',200,Y(14)+60,'En_cinta',[24],[25]),t('t25',200,Y(15)+60,'t/X25/0.6s',[25],[26]),
    t('t26',200,Y(16)+60,'Pinza_abierta',[26],[27]),t('t27',200,Y(17)+60,'Pinza_arriba & M1',[27],[28],'altura correcta'),t('t28',200,Y(18)+60,'!B_fin_libre',[28],[29]),
    t('t29',200,Y(19)+60,'Sig_lista',[29],[30],'siguiente lista'),t('t30',200,Y(20)+60,'B_fin_libre & t/X30/1s',[30],[10]),t('t31',460,Y(19)+60,'B_fin_libre',[29],[10],'retirada'),
    t('t32',560,Y(17)+60,'Pinza_arriba & !M1',[27],[31],'altura incorrecta'),t('t33',560,Y(18)+60,'t/X31/3s',[31],[10])]}]}}
const msJaw=s=>MS.zj+(1-s.v)*MS.lift;// altura del centro de las mordazas
function msGrip(s){const a=MS.a0+s.sw*MS.swA;return[MS.cx+MS.r*Math.cos(a),MS.cy+MS.r*Math.sin(a),msJaw(s)-WH/2,a]}
function buildMeas(s){const G=basePlate(s),V=s.V,{bz,by}=DI;buildConveyor(G,s,CV.meas);
 // rampa de rechazo (un módulo de rampa) hacia −Y
 {const C=new THREE.Group();C.position.set(MS.slX,SO.y0,SO.z0);C.rotation.x=SO.ang;G.add(C);const L=SO.Ls+0.004;
  bx(C,0.05,L,0.003,mAlu,0,-L/2,-0.0015);for(const sg of[-1,1])bx(C,0.003,L,0.022,mAluD,sg*0.0265,-L/2,0.008);bx(C,0.056,0.004,0.026,mAluD,0,-L+0.002,0.011);
  for(const y of[-0.10,-0.25]){const z=soZ(y)-0.004;bx(G,0.07,0.016,0.016,mProf,MS.slX,y,z-0.008);bx(G,0.016,0.016,z-0.016,mProf,MS.slX,y,(z-0.016)/2)}}
 // separador eléctrico (imán giratorio) con palanca larga en el lado +Y
 cy(G,0.02,0.03,mBlk,MS.ejX,MS.ejY+0.006,bz-0.022,'z');bx(G,0.03,0.03,bz-0.04,mAluD,MS.ejX,MS.ejY+0.012,(bz-0.04)/2);cy(G,0.005,0.012,mSteel,MS.ejX,MS.ejY,bz+0.002,'z');
 const E=new THREE.Group();E.position.set(MS.ejX,MS.ejY,bz+0.013);G.add(E);cy(E,0.012,0.008,mWhite,0,0,0,'z');bx(E,MS.ejL,0.006,0.02,mWhite,-MS.ejL/2,0,0);V.ej=E;V.ejL=led(G,MS.ejX+0.025,MS.ejY+0.01,bz-0.02);
 // mesa de medición
 bx(G,0.02,0.02,bz-0.012,mProf,MS.tx,MS.ty,(bz-0.012)/2);bx(G,0.055,0.055,0.012,mAlu,MS.tx,MS.ty,bz-0.006);bx(G,0.045,0.045,0.0015,mAluD,MS.tx,MS.ty,bz+0.0002);
 // sensor de distancia encima de la mesa, en su columna
 const py=MS.ty-0.075,zs=bz+MS.dsH;bx(G,0.02,0.02,zs+0.04,mProf,MS.tx,py,(zs+0.04)/2);bx(G,0.014,MS.ty-py+0.01,0.012,mAluD,MS.tx,(py+MS.ty)/2,zs+0.03);
 bx(G,0.02,0.032,0.035,mBlk,MS.tx,MS.ty,zs+0.0175);bx(G,0.02,0.032,0.004,mBlue,MS.tx,MS.ty,zs+0.036);V.ds=led(G,MS.tx+0.006,MS.ty-0.017,zs+0.025);
 const sp=new THREE.Mesh(new THREE.CylinderGeometry(0.003,0.003,0.0008,12),new THREE.MeshBasicMaterial({color:0xff3030}));sp.rotation.x=PI/2;G.add(sp);V.spot=sp;sp.position.set(MS.tx,MS.ty,bz+0.001);
 // módulo giratorio-elevador: pie, unidad lineal/giratoria, carro con brazo y pinza paralela
 cy(G,0.03,0.05,mAluD,MS.cx,MS.cy,0.025,'z');const R=new THREE.Group();R.position.set(MS.cx,MS.cy,0);G.add(R);V.rot=R;
 cy(R,0.021,0.26,mAlu,0,0,0.18,'z');cy(R,0.03,0.05,mGrey,0,0,0.335,'z');bx(R,0.035,0.012,0.22,mAluD,0,-0.026,0.18);
 const C=new THREE.Group();R.add(C);V.car=C;bx(C,0.05,0.05,0.04,mAluD,0,0,0.045);bx(C,MS.r,0.022,0.012,mAlu,MS.r/2,0,0.045);bx(C,0.035,0.04,0.032,mGrey,MS.r,0,0.03);bx(C,0.035,0.041,0.006,mBlue,MS.r,0,0.043);
 V.jaw=[];for(const sg of[-1,1]){const j=bx(C,0.016,0.006,0.03,mSteel,MS.r,sg*(WR+0.004),0);V.jaw.push(j)}
 V.grL=led(C,MS.r+0.018,0.012,0.03);V.upL=led(G,MS.cx+0.024,MS.cy,0.3);
 // válvulas y unidad de aire
 bx(G,0.05,0.035,0.04,mGrey,0.12,-0.25,0.02);bx(G,0.05,0.036,0.008,mRed,0.12,-0.25,0.03);V.vL=led(G,0.1,-0.268,0.035);
 buildAir(G,0.235);buildConsole(G,s)}
function drawMeas(s){const V=s.V;V.ej.rotation.z=s.ej*MS.ejA;setLed(V.ejL,s.ej>0.5);V.rot.rotation.z=MS.a0+s.sw*MS.swA;V.car.position.z=msJaw(s);
 V.jaw.forEach((j,i)=>{j.position.y=(i?1:-1)*(WR+0.002+s.gr*0.006)});setLed(V.grL,s.I[4]);setLed(V.upL,s.I[5]);setLed(V.ds,s.I[3]);
 V.spot.position.z=DI.bz+(s.tab?s.mh:0)+0.0006;setLed(V.vL,s.Qe[3]||s.Qe[4]||s.Qe[5]||s.Qe[6])}
const msH=w=>w?(w.ins?WH:WH-IH):0;// altura que ve el sensor: cara del inserto o fondo del hueco
function sensMeas(s){const I=sensBelt(s,Array(16).fill(0)),w=s.tab&&WP.find(o=>o.id===s.tab);s.mh=msH(w);
 s.dist=MS.dsH-s.mh;const V=Math.max(0,Math.min(10,(s.dist-0.1)/0.06*10));s.ain=Math.round(V/10*27648);
 I[1]=s.belt.some(b=>Math.abs(b.x-MS.px)<0.004)?1:0;I[3]=w&&s.mh>=MS.thr?1:0;I[4]=s.gr>0.95?1:0;I[5]=s.v<0.05?1:0;I[6]=s.sw<0.03?1:0;I[7]=s.sw>0.97?1:0;return I}
function tickMeas(s,dt,Q){
 const was=s.gr;
 if(s.air){s.gr=Q[4]?Math.min(1,s.gr+dt/MS.grT):Math.max(s.grip?0.35:0,s.gr-dt/MS.grT);s.v=Q[5]?Math.min(1,s.v+dt/MS.liftT):Math.max(0,s.v-dt/MS.liftT);
  // el giro solo con la pinza arriba (como el módulo real, para no chocar con la cinta)
  if(s.v<0.3)s.sw=Q[6]?Math.min(1,s.sw+dt/MS.swT):Math.max(0,s.sw-dt/MS.swT)}
 if(!s.grip&&was>0.5&&s.gr<=0.5&&s.v>0.95){// cerrar la pinza abajo: coge la pieza que haya
  if(s.sw<0.03){const b=s.belt.find(o=>Math.abs(o.x-MS.px)<0.008);if(b){s.belt=s.belt.filter(o=>o!==b);s.grip=b.id;const w=WP.find(o=>o.id===b.id);if(w)w.loc={k:'grip',s:s.id}}}
  else if(s.sw>0.97&&s.tab){s.grip=s.tab;s.tab=null;const w=WP.find(o=>o.id===s.grip);if(w)w.loc={k:'grip',s:s.id}}}
 if(s.grip&&s.gr>0.5){// abrir: la deja en la mesa, en la cinta o se cae
  const w=WP.find(o=>o.id===s.grip);s.grip=null;
  if(w){if(s.v>0.9&&s.sw>0.97&&!s.tab){s.tab=w.id;w.loc={k:'tab',s:s.id}}
   else if(s.v>0.9&&s.sw<0.03&&!s.belt.some(b=>Math.abs(b.x-MS.px)<2*WR-0.002)){s.belt.push({id:w.id,x:MS.px});w.loc={k:'belt',s:s.id,x:MS.px}}
   else{const p=msGrip(s),q=l2w(s,[p[0],p[1],p[2]]);w.loc={k:'free',x:q[0],y:q[1],z:0,a:s.a};w.loc.z=supportZ(q[0],q[1],q[2],w)}}}
 s.ej=Q[2]?Math.min(1,s.ej+dt/0.1):Math.max(0,s.ej-dt/0.1);// separador eléctrico (funciona sin aire)
 beltTick(s,dt,Q)}
CV.meas.div=function(s,dt,Q){// separador eléctrico → rampa; las piezas bajan por la rampa
 const cx=MS.slX+0.01;if(s.ej>0.5&&Q[0]&&!Q[1])for(const b of s.belt.slice())if(b.x<=cx&&b.x>cx-0.035){
  if(s.ej>0.9&&s.sl.every(c=>c.u>=0.06)){s.belt=s.belt.filter(o=>o!==b);s.sl.push({id:b.id,u:0});const w=WP.find(o=>o.id===b.id);if(w)w.loc={k:'sl',s:s.id}}else b.x=cx}
 let lim=SO.uMax;for(const o of s.sl.slice().sort((p,q)=>q.u-p.u)){o.u=Math.max(o.u,Math.min(o.u+SO.vS*dt,lim));lim=o.u-2*WR}};
function poseMeas(s,w){const k=w.loc.k;if(k==='grip'){const p=msGrip(s);return[p[0],p[1],p[2]]}if(k==='tab')return[MS.tx,MS.ty,DI.bz];
 if(k==='sl'){const o=s.sl.find(c=>c.id===w.id),u=o?o.u:SO.uMax,p=soPose(0,u);p[0]=MS.slX;return p}return poseBelt(s,w)}
function grabMeas(s,w){const k=w.loc.k;if(k==='tab'){s.tab=null;return true}if(k==='sl'){const o=s.sl.find(c=>c.id===w.id);if(!o||o.u<SO.uA)return false;s.sl.splice(s.sl.indexOf(o),1);return true}if(k==='grip')return false;return grabBelt(s,w)}
function surfMeas(s,l){const r=surfPP(s,l);if(!r)return r;
 if(Math.abs(l[0]-MS.tx)<0.028&&Math.abs(l[1]-MS.ty)<0.028)return{z:DI.bz,put:(w,p)=>{if(s.tab||p[2]<DI.bz-0.015||p[2]>DI.bz+0.08)return false;s.tab=w.id;w.loc={k:'tab',s:s.id};return true}};
 if(Math.abs(l[0]-MS.slX)<0.025&&l[1]<SO.y0&&l[1]>SO.y1)return{z:soZ(l[1]),put:(w,p)=>{const u=SO.uA+(SO.y0-p[1])/Math.cos(SO.ang);
  if(p[2]<soZ(p[1])-0.015||p[2]>soZ(p[1])+0.08||s.sl.some(o=>Math.abs(o.u-u)<2*WR-0.002))return false;s.sl.push({id:w.id,u:Math.min(u,SO.uMax)});w.loc={k:'sl',s:s.id};return true}};
 return r}
function loaderMeas(s){const sw=c=>`<i class="sw" style="background:#${c.c.toString(16).padStart(6,'0')}"></i>`;
 return`<b>Carcasa con inserto (altura correcta)</b>${Object.entries(COLS).map(([k,c])=>`<button data-mag="c:${k}" title="Poner una carcasa ${c.n} con inserto al principio de la cinta">${sw(c)}+ ${c.n}</button>`).join('')}
 <span style="flex-basis:100%"></span><b>Carcasa sin inserto (demasiado baja)</b>${Object.entries(COLS).map(([k,c])=>`<button data-mag="b:${k}" title="Poner una carcasa ${c.n} sin inserto al principio de la cinta">${sw(c)}+ ${c.n}</button>`).join('')}
 <button data-mag="clr" title="Quitar las piezas de la rampa y de la mesa de medición">Vaciar rampa</button><button data-mag="belt" title="Quitar todas las piezas de la cinta y las que están sueltas">Retirar piezas</button>
 <label title="Simula la señal de la estación siguiente (I1.4) si no hay otra estación conectada"><input type="checkbox" id="mpNext"${s.nextReady?' checked':''}> Estación siguiente lista</label>`}
function loadActMeas(s,k){if(/^[bc]:/.test(k)&&COLS[k.slice(2)]){const x=DI.bx1-WR-0.006;if(!s.belt.some(b=>b.x>x-2*WR)){const w={id:wpN++,col:k.slice(2),ins:k[0]==='c'?'th':null,loc:{k:'belt',s:s.id,x}};WP.push(w);s.belt.push({id:w.id,x})}}
 if(k==='clr'){for(const w of WP.slice())if((w.loc.k==='sl'||w.loc.k==='tab')&&w.loc.s===s.id)delWp(w);s.sl=[];s.tab=null}}
function helpMeas(s){return`<h3>Funcionamiento (manual de Festo 8038624, apartados 8 y 9)</h3><p>La estación de medición saca la pieza de la cinta para medir su altura. El tope para la pieza; el módulo giratorio-elevador la coge con la pinza paralela, la deja en la mesa de medición, donde el sensor de distancia mide su altura, y la devuelve a la cinta. Según el resultado, la pieza sigue hasta el final de la cinta o el separador eléctrico la expulsa a la rampa. Aquí el sensor está ajustado (teach-in) para que una carcasa con inserto tenga la altura correcta y una sin inserto (ve el fondo del hueco) sea demasiado baja. Condición inicial: no hay pieza al principio de la cinta. Posición inicial: módulo giratorio en la cinta, pinza arriba y cerrada, tope extendido, separador retraído y cinta parada.</p>
 <ol><li>Cuando se detecta una pieza (I0) se enciende la cinta y la lleva hasta el tope.</li><li>El sensor delante del tope (I1) para la cinta.</li><li>El módulo giratorio-elevador coge la pieza (Q4 abre, Q5 baja) y la deja en la mesa de medición (Q6 gira; I6 / I7 posiciones, I5 pinza arriba, I4 pinza abierta).</li><li>Se mide la altura (I3 y la entrada analógica AIn0).</li><li>El módulo coge otra vez la pieza y la deja en la cinta.</li><li><b>Altura correcta</b>: se retira el tope y la cinta lleva la pieza al final, donde se para.</li><li><b>Altura incorrecta</b>: se avanza el separador (Q2), se retira el tope y la cinta lleva la pieza a la rampa.</li></ol>
 <h3>GRAFCET de ejemplo</h3><p><b>G1 · Modos de marcha</b>: igual que en las otras estaciones; en ciclo enciende el piloto Q1 con una pieza correcta al final y el Q2 al expulsar.</p>
 <p><b>G2 · Producción</b>: X11-X15 cogen la pieza del tope, X16-X19 la dejan en la mesa, X20 guarda la medida en la marca M1 (acción al activar <code>M1 := Altura_ok</code>), X21-X27 la devuelven a la cinta. Divergencia en O con M1: correcta (X28-X30, al final y a la estación siguiente) o incorrecta (X31, a la rampa). La pinza no tiene sensor de «abajo», así que se espera un tiempo al bajar.</p>
 <h3>Con las otras estaciones y los robots</h3><p>Por defecto la estación de medición está entre la Pick&amp;Place y la de separación: comprueba que la carcasa lleva el inserto y aparta las que no. Los robots pueden coger piezas de la rampa y de la mesa de medición.</p>
 <h3>Simplificaciones</h3><p class="mut">Cotas aproximadas, tomadas del vídeo de Festo. El giro solo se mueve con la pinza arriba. Rango de la salida analógica (100–160 mm = 0–10 V) y umbral (20 mm de altura) elegidos para el simulador. Todas las entradas del byte 0 están ocupadas, así que «Sig_lista» va en I1.4 (pupitre, libre); Q0.7 «Lista» es la señal del simulador. La entrada analógica se lee en el PLC en %IW (dirección de entradas + 2).</p>`}
TYPES.meas={name:'Medición',ref:'8038623',io:IO_MEAS,demo:demoMeas,ni:4,
 init(s){Object.assign(s,{belt:[],sl:[],tab:null,grip:null,bpos:0,sep:1,ej:0,sw:0,v:0,gr:0,mh:0,ain:0,dist:MS.dsH,air:true,btn:{start:0,stop:0,reset:0},key:1,estop:0,nextReady:0,cylT:s.cylT||0.35,beltV:s.beltV||0.12})},
 build:buildMeas,tick:tickMeas,sensors:sensMeas,accept:acceptBelt,outPt,inPt,draw:drawMeas,cv:CV.meas,hs:{i:12,q:7},wirable:[12,14,15],
 surfaces:surfMeas,wpPose:poseMeas,grabFrom:grabMeas,help:helpMeas,loader:loaderMeas,load:loadActMeas,inX:(s,b)=>{b[2]=s.ain>>8&255;b[3]=s.ain&255},
 saveX:s=>({sl:s.sl.slice().sort((p,q)=>q.u-p.u).map(o=>{const w=WP.find(x=>x.id===o.id);return w?w.col+(w.ins?':'+w.ins:''):null}).filter(Boolean)}),
 loadX:(s,o)=>{let u=SO.uMax;for(const e of(o.sl||[]).slice(0,6)){const[col,ins]=String(e).split(':');if(!COLS[col])continue;const w={id:wpN++,col,ins:INS[ins]?ins:null,loc:{k:'sl',s:s.id}};WP.push(w);s.sl.push({id:w.id,u});u-=2*WR}},
 card:'8 entradas, 7 salidas, 1 entrada analógica · 24 V DC · 6 bar',scl:'plcsim/Medicion_ejemplo.scl'};
TYPES.meas.ioX=s=>`<h3>Entrada analógica</h3><table class="mp-io"><thead><tr><th class="v">Valor</th><th>PLC</th><th>Festo</th><th>Significado</th><th></th></tr></thead><tbody><tr><td class="v notr">${s.ain}</td><td><code class="notr">%IW${s.ib+2}</code></td><td class="notr"><code>AIn0</code></td><td>Sensor de distancia (salida analógica, 0–10 V = 0–27648)</td><td class="notr">${(s.ain/2764.8).toFixed(2)} V · ${Math.round(s.mh*1000)} mm</td></tr></tbody></table>`;
/* ---------------- sala (v35): varios alumnos, cada máquina la simula un navegador ---------------- */
const SA=()=>window.SALA&&SALA.on?SALA:null;
function mine(id){const S=SA();return!S||S.mine(id)}
function own(id){const S=SA();return!S||S.owns(id)}// reservada por este alumno: solo esas van a su PLC
// máquina a la que pertenece una pieza: la estación donde está, el robot que la lleva o '*' (suelta)
function machOf(w){const L=w.loc;if(L.k==='held')return L.by==='C5'?'CR5':L.by;return L.s||'*'}
const wd=w=>({id:w.id,col:w.col,ins:w.ins||null,loc:JSON.parse(JSON.stringify(w.loc))});
function giveTo(w,op,hop){const S=SA(),m=machOf(w);if(!S||S.mine(m)||(hop||0)>3)return;w.gr=performance.now()+1500;S.send({t:'give',m,op:{...op,w:wd(w),hop:(hop||0)+1}})}
function handOver(s,w){const p=TYPES[s.type].outPt(s);for(const o of ST)if(o!==s&&TYPES[o.type].accept(o,w,p)){giveTo(w,{k:'acc',p});return}
 // cae: al borde de la placa, o al suelo si no hay nada debajo
 const lp=[DI.bx0-0.025,DI.by,0],wp=l2w(s,lp);w.loc={k:'free',x:wp[0],y:wp[1],z:0,a:s.a};w.loc.z=supportZ(wp[0],wp[1],wp[2]+0.2,w);giveTo(w,{k:'loc'})}
// la sala manda una pieza que ha llegado a una máquina que simula este navegador
function salaGive(o){if(!o||!o.w||typeof o.w.id!=='number')return;let w=WP.find(x=>x.id===o.w.id);
 if(!w){w={id:o.w.id,col:COLS[o.w.col]?o.w.col:'r',ins:INS[o.w.ins]?o.w.ins:null,loc:{k:'free',x:0,y:0,z:-0.76}};WP.push(w)}else unlink(w);
 w.gr=performance.now()+1500;const L=o.w.loc||{};
 if(o.k==='acc'){const s=ST.find(x=>x.id===L.s);if(!(s&&Array.isArray(o.p)&&TYPES[s.type].accept(s,w,o.p))){const p=o.p||[L.x||0,L.y||0,L.z||0];dropAt(w,K.tr(p[0],p[1],p[2]))}}
 else if(o.k==='drop'&&Array.isArray(o.M))dropAt(w,o.M);
 else w.loc={...L};
 giveTo(w,{k:'loc'},o.hop)}
// quita la pieza de las listas internas de la estación donde estaba (antes de moverla)
function unlink(w){const L=w.loc;if(L.k==='held'||!L.s)return;const s=ST.find(x=>x.id===L.s);if(!s)return;const id=w.id,f=a=>Array.isArray(a)?a.filter(b=>(b&&typeof b==='object'?b.id:b)!==id):a;
 for(const k of['belt','b2','sl','stack'])if(s[k])s[k]=f(s[k]);if(Array.isArray(s.ch))s.ch=s.ch.map(f);for(const k of['fx','tab','grip'])if(s[k]===id)s[k]=null}
// otro navegador ha cogido con su robot una pieza de una máquina que simula este
function salaTake(o){const w=WP.find(x=>x.id===o.id);if(!w)return;if(w.loc.k!=='held'){const s=ST.find(x=>x.id===w.loc.s);if(s&&!TYPES[s.type].grabFrom(s,w))unlink(w)}w.loc={k:'held',by:String(o.by)};w.gr=performance.now()+1500}
// estado de una estación para la sala (todo lo que cambia al simularla; ni la geometría ni el programa ni la configuración)
const NOSNAP=new Set(['G','V','prog','cp','name','x','y','z','a','sup','mode','ib','qb','inst','id','n','type','force','Qm','Qplc','wIn','btnT','own','cylT','beltV','wpS']);
function snapSt(s){const o={};for(const k in s){if(NOSNAP.has(k))continue;const v=s[k];if(typeof v==='function'||v&&v.isObject3D)continue;o[k]=v}return JSON.parse(JSON.stringify(o))}
function applySt(s,o){if(!s||!o)return;for(const k in o)if(!NOSNAP.has(k))s[k]=o[k]}
const piecesOf=m=>WP.filter(w=>machOf(w)===m).map(wd);
// piezas de una máquina que simula otro navegador: se ponen como las tiene él (salvo las que acaban de pasar de una máquina a otra)
function applyPieces(m,list){if(!Array.isArray(list))return;const now=performance.now(),ids=new Set();
 for(const p of list){if(!p||typeof p.id!=='number')continue;ids.add(p.id);let w=WP.find(x=>x.id===p.id);
  if(w&&(w.gr>now||mine(machOf(w))))continue;
  if(!w){w={id:p.id,col:COLS[p.col]?p.col:'r',ins:null,loc:p.loc};WP.push(w)}w.col=COLS[p.col]?p.col:w.col;w.ins=INS[p.ins]?p.ins:null;w.loc=p.loc||{k:'free',x:0,y:0,z:-0.76}}
 for(const w of WP.slice())if(machOf(w)===m&&!ids.has(w.id)&&!(w.gr>now))delWp(w)}
// al entrar en la sala: fuera todas las piezas (llegan de quien simula cada máquina) y numeración propia para las nuevas
function wipe(base,onlyBase){if(onlyBase){if(base>wpN)wpN=base;return}for(const w of WP.slice())delWp(w);for(const s of ST){for(const k of['belt','b2','sl','stack'])if(Array.isArray(s[k]))s[k]=[];if(Array.isArray(s.ch))s.ch=s.ch.map(()=>[]);for(const k of['fx','tab','grip'])if(k in s)s[k]=null}if(base)wpN=base}
function acceptBelt(s,w,p){const l=w2l(s,p);if(Math.abs(l[1]-DI.by)<0.03&&Math.abs(l[2]-DI.bz)<0.04&&l[0]>DI.bx1-0.06&&l[0]<DI.bx1+0.05){if(s.belt.some(b=>b.x>DI.bx1-WR-0.002-2*WR))return false;
  const x=DI.bx1-WR-0.006;w.loc={k:'belt',s:s.id,x};s.belt.push({id:w.id,x});return true}return false}
function poseBelt(s,w){const L=w.loc;if(L.k==='belt'){const b=s.belt.find(o=>o.id===w.id);return[b?b.x:L.x,DI.by,DI.bz]}return null}
function grabBelt(s,w){if(w.loc.k==='belt'){s.belt=s.belt.filter(b=>b.id!==w.id);return true}return false}
function poseDist(s,w){const L=w.loc;if(L.k==='belt'){const b=s.belt.find(o=>o.id===w.id);return[b?b.x:L.x,DI.by,DI.bz]}
 if(L.k==='fx')return[DI.magX,DI.magY+s.push,DI.mz];if(L.k==='mag'){const i=s.stack.indexOf(w.id);return[DI.magX,DI.magY,DI.mz+WH*(i+1)]}return null}
function surfDist(s,l){// altura (local) de la superficie debajo de un punto local, o null si está fuera de la placa
 if(Math.abs(l[0])>DI.L/2||Math.abs(l[1])>DI.W/2)return null;if(l[0]>DI.bx0&&l[0]<DI.bx1&&Math.abs(l[1]-DI.by)<0.03)return{z:DI.bz,belt:true};
 if(Math.abs(l[0]-DI.magX)<0.025&&Math.abs(l[1]-DI.magY)<0.025)return{z:DI.mz+WH*(s.stack.length+(s.fx?1:0)),mag:true};
 if(l[0]>-0.025&&l[0]<0.062&&l[1]>-0.266&&l[1]<-0.054)return{z:0.183};
 if(s.sup!=='carro'&&Math.abs(l[0]-DI.con[0])<0.085&&Math.abs(l[1]-DI.con[1])<0.045)return{z:0.07};return{z:0}}
function surfPP(s,l){if(Math.abs(l[0])>DI.L/2||Math.abs(l[1])>DI.W/2)return null;if(l[0]>DI.bx0&&l[0]<DI.bx1&&Math.abs(l[1]-DI.by)<0.03)return{z:DI.bz,belt:true};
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
  if(r.put&&r.put(w,l))return 'belt';
  if(r.mag&&s.stack.length+(s.fx?1:0)<7&&l[2]>DI.mz-0.01){s.stack.push(w.id);w.loc={k:'mag',s:s.id};return 'mag'}
  if(r.b2&&l[2]>DI.bz-0.015&&l[2]<DI.bz+0.08){if(s.b2.some(b=>Math.abs(b.y-l[1])<2*WR-0.002))break;s.b2.push({id:w.id,y:l[1],x0:SP.b2X});w.loc={k:'b2',s:s.id};return 'belt'}
  if(r.belt&&l[2]>DI.bz-0.015&&l[2]<DI.bz+0.08&&l[0]>DI.bx0&&l[0]<DI.bx1-WR){if(s.belt.some(b=>Math.abs(b.x-l[0])<2*WR-0.002))break;s.belt.push({id:w.id,x:l[0]});w.loc={k:'belt',s:s.id,x:l[0]};return 'belt'}}
 w.loc={k:'free',x:p[0],y:p[1],z:supportZ(p[0],p[1],p[2]+0.003,w),a};return 'free'}
/* ---------------- pose de cada pieza y dibujo ---------------- */
function worldPose(w){const L=w.loc;if(L.k==='free')return K.mul(K.tr(L.x,L.y,L.z),K.rz(L.a||0));
 if(L.k==='held'){const M=U.heldM&&U.heldM('W'+w.id)||window.CR5&&CR5.heldM&&CR5.heldM('W'+w.id);return M||null}
 const s=ST.find(o=>o.id===L.s);if(!s)return null;const p=TYPES[s.type].wpPose(s,w);if(!p)return null;const M=K.mul(stM(s),K.tr(p[0],p[1],p[2]));return p[3]?K.mul(M,K.rx(p[3])):M}// p[3]: inclinación (rampas)
function draw(){for(const w of WP){const g=meshOf(w),M=worldPose(w);syncIns(w,g);if(!M){g.visible=false;continue}g.visible=true;g.matrixAutoUpdate=false;
  // la pieza agarrada por un robot: su matriz es la del centro de la pieza; aquí se dibuja desde la base
  g.matrix.set(...(w.loc.k==='held'?K.mul(M,K.tr(0,0,-WH/2)):M));g.matrixWorldNeedsUpdate=true}
 for(const s of ST){const V=s.V;if(!V)continue;TYPES[s.type].draw(s);V.sep.rotation.z=(1-s.sep)*PI/3;V.tex.offset.x=-s.bpos/(DI.bx1-DI.bx0)*12;
  setLed(V.s0,s.I[0]);setLed(V.s1,s.I[1]);setLed(V.s2,!s.I[2]);V.beam.visible=!!s.I[2];setLed(V.sepL,s.sep>0.5);
  setLed(V.mcL,s.Qe[0]&&!s.Qe[1]);setLed(V.mcR,s.Qe[1]&&!s.Qe[0]);setLed(V.bStart.l,s.Qe[8]);setLed(V.bReset.l,s.Qe[9]);setLed(V.lQ1,s.Qe[10]);setLed(V.lQ2,s.Qe[11]);setLed(V.bStop.l,0);
  IOL.draw(s,performance.now()/1000);V.bStart.m.position.z=s.btn.start?0.054:0.058;V.bStop.m.position.z=s.btn.stop?0.054:0.058;V.bReset.m.position.z=s.btn.reset?0.054:0.058;V.key.rotation.z=s.key?PI/2:0;V.es.position.z=s.estop?0.061:0.067}}
function drawDist(s){const V=s.V;V.pu.position.y=DI.magY-WR+s.cyl*DI.stroke;setLed(V.rd0,s.I[4]);setLed(V.rd1,s.I[5]);setLed(V.emp,!s.I[6]);setLed(V.vL,s.Qe[4])}
/* ---------------- ciclo ---------------- */
let last=0,BR=null;
function tick(now){const t=now/1000;let dt=last?Math.min(0.1,t-last):0;last=t;
 for(const s of ST){const ty=TYPES[s.type],E=ENG.get(s.id);if(!mine(s.id)){if(!s.Qe){s.Q=Array(16).fill(0);s.Qe=Array(16).fill(0)}continue}// sala: la simula otro navegador
  // pulsos de los pulsadores del pupitre
  for(const k in s.btn)if(s.btn[k]&&s.btnT&&s.btnT[k]&&t>s.btnT[k]){s.btn[k]=0;s.btnT[k]=0}
  const n=Math.max(1,Math.ceil(dt/0.02)),h=dt/n;
  for(let k=0;k<n;k++){const I=ty.sensors(s);for(const i of ty.wirable)if(s.wIn[i])I[i]=1;
   const hi=ty.hs.i,ha=hsAuto(s);if(!s.wIn[hi]){if(ha!=null)I[hi]=ha;else if(s.nextReady)I[hi]=1}
   for(const i in s.force)I[i]=s.force[i];s.I=I;
   IOL.tick(s);// sensores IO-Link (v36)
   let Q;if(s.mode==='graf'){Q=E.run?E.scan(IOL.fillIn(s,I.slice()),t-dt+h*(k+1)).slice():Array(16).fill(0)}else if(s.mode==='plc')Q=s.Qplc.slice();else Q=s.Qm.slice();
   IOL.outs(s,Q);Q=Q.slice(0,16);s.Q=Q;const Qe=Q.map((v,i)=>s.estop&&i<8?0:v?1:0);s.Qe=Qe;ty.tick(s,h,Qe)}
  if(!dt){s.I=ty.sensors(s);s.Q=s.Q||Array(16).fill(0);s.Qe=s.Qe||Array(16).fill(0)}}
 draw();bridgeTick(t);if(UI.open)uiTick(t)}
function nextOf(s){return nextAt(s,TYPES[s.type].outPt(s))}// la estación cuya entrada de cinta está junto a la salida de la cinta de s
function nextAt(s,p){for(const o of ST)if(o!==s){const l=w2l(o,p);if(Math.abs(l[1]-DI.by)<0.03&&l[0]>DI.bx1-0.06&&l[0]<DI.bx1+0.05&&Math.abs(l[2]-DI.bz)<0.04)return o}return null}
function hsAuto(s){// «estación siguiente lista» = salida «Lista» de la estación siguiente
 const o=nextOf(s);return o?(o.Qe&&o.Qe[TYPES[o.type].hs.q]?1:0):null}
/* ---------------- robots: coger y soltar piezas ---------------- */
// Tw: matriz mundo del TCP (sistema de la mesa). Devuelve {id, w (ancho de la pieza en m), M (matriz mundo del centro)} o null.
function grab(by,Tw){if(Tw[10]>-0.95)return null;const p=[Tw[3],Tw[7],Tw[11]];let best=null;
 for(const w of WP){if(w.loc.k==='held'||w.loc.k==='fx')continue;const M=worldPose(w);if(!M)continue;const d=Math.hypot(M[3]-p[0],M[7]-p[1]),z=p[2]-M[11];
  if(d<0.012&&z>0.003&&z<WH+0.004&&(!best||d<best.d))best={w,d,M}}
 if(!best)return null;const w=best.w;
 const from=machOf(w);if(w.loc.k!=='free'){const s=ST.find(o=>o.id===w.loc.s);if(!s||!TYPES[s.type].grabFrom(s,w))return null}
 const Mc=K.mul(best.M,K.tr(0,0,WH/2));w.loc={k:'held',by};if(SA()&&!mine(from)){w.gr=performance.now()+1500;SA().send({t:'take',m:from,id:w.id,by})}return{id:'W'+w.id,w:2*WR,M:Mc}}
// puntos de recogida y de entrega de cada estación para los robots: centro de la base de la pieza (sistema del mundo)
function robotPts(s){const t=s.type,o=[],P=(k,n,l)=>o.push({k,n,p:l2w(s,[l[0],l[1],l[2]]),tilt:l[3]||0});
 const endX=DI.bx0+WR+0.003,startX=DI.bx1-WR-0.006;
 if(t==='dist'){P('get','Almacén (pieza de arriba)',[DI.magX,DI.magY,DI.mz+WH*Math.max(1,s.stack.length)]);P('put','Almacén (meter por arriba)',[DI.magX,DI.magY,DI.mz+WH*(s.stack.length+(s.fx?1:0)+1)+0.02])}
 if(t!=='sort')P('get','Final de la cinta',[endX,DI.by,DI.bz]);
 P('put','Principio de la cinta',[startX,DI.by,DI.bz]);
 if(t==='sep')P('get','Final de la cinta 2',[SP.b2X,SP.stopY,DI.bz]);
 if(t==='meas'){const q=soPose(0,SO.uMax);q[0]=MS.slX;P('get','Rampa (abajo)',q);P('get','Mesa de medición',[MS.tx,MS.ty,DI.bz])}
 if(t==='sort')for(let k=0;k<3;k++)P('get','Rampa '+(k+1)+' (abajo)',soPose(k,SO.uMax));
 return o}
// ¿llega cada robot a un punto? TCP vertical hacia abajo a media altura de la pieza; se prueban varios giros de la herramienta
const GZ=0.013;// altura del TCP sobre la base de la pieza al coger (la pinza coge entre 3 y 29 mm)
function robotsReach(p,tilt){const o=[],Kc=U.K,dn=yaw=>K.mul(K.tr(p[0],p[1],p[2]+GZ),K.mul(K.rz(yaw),K.rx(PI))),Y=[0,PI/4,PI/2,3*PI/4,PI,-PI/4,-PI/2,-3*PI/4];
 for(const r of U.ROBOTS||[]){const B=K.mul(U.cellM(),U.baseM(r)),Bi=K.inv(B),tz=K.tr(0,0,U.S&&U.S.tcpZ||0.15);let ok=false;
  for(const y of Y){const T=K.mul(Bi,dn(y));for(const sd of[[0,-1.2,1.8,-2.2,-1.57,0],[PI,-1.2,1.8,-2.2,-1.57,0],[-PI/2,-1.2,1.8,-2.2,-1.57,0],[PI/2,-1.2,1.8,-2.2,-1.57,0]]){const x=Kc.ik(T,sd,tz);if(x&&x.ok){ok=true;break}}if(ok)break}
  const l=K.mul(Bi,K.tr(p[0],p[1],p[2]+GZ));o.push({n:r.name.replace('Robot','UR3 ·'),ok,x:l[3],y:l[7],z:l[11]})}
 if(window.CR5&&CR5.baseW){const Bi=K.inv(CR5.baseW());let ok=false;for(const y of Y){const T=K.mul(K.mul(Bi,dn(y)),K.tr(0,0,-0.145));for(const a of[0,PI/2,-PI/2,PI])if(CR5.ik(T,[a,0,PI/2,0,-PI/2,0])){ok=true;break}if(ok)break}
  const l=K.mul(Bi,K.tr(p[0],p[1],p[2]+GZ));o.push({n:'CR5',ok,x:l[3],y:l[7],z:l[11]})}
 return o}
function robotHelp(s){const pts=robotPts(s);if(!pts.length)return'';const mm=v=>(v*1000).toFixed(0);let rob=null;
 const rows=pts.map(pt=>{const r=robotsReach(pt.p,pt.tilt);rob=rob||r;return`<tr><td>${pt.k==='get'?'Coger':'Dejar'}</td><td>${pt.n}</td>${r.map(o=>`<td class="${o.ok?'ok':'no'}">${o.ok?'✓':'✗'} <span class="notr">${mm(o.x)}, ${mm(o.y)}, ${mm(o.z)}</span></td>`).join('')}</tr>`}).join('');
 return`<h3>Puntos para los robots</h3><p>Coordenadas del TCP para coger o dejar una pieza en cada punto de esta estación, en milímetros (X, Y, Z) en la base de cada robot, con la herramienta apuntando hacia abajo (UR: RX 180°, RY 0°; CR5: Rx 180°, Ry 0°). ✓ = el robot llega con la distribución actual; ✗ = fuera de su alcance (mueve los equipos en la vista general).</p>
 <table class="mp-rp"><tr><th></th><th>Punto</th>${rob.map(o=>`<th>${o.n}</th>`).join('')}</tr>${rows}</table>
 <p class="mut">Para coger: baja en vertical hasta el punto (la pinza debe quedar centrada en la pieza ±12 mm) y cierra la pinza (UR: nodo de pinza del programa; CR5: ToolDO(1, ON) o el bloque de pinza). Para dejar: abre la pinza encima del punto; la pieza entra en la cinta, en el almacén o en la rampa. Si la sueltas en otro sitio, cae sobre lo que haya debajo. Los robots no chocan con las estaciones.</p>`}
function release(id,Mc){const w=WP.find(x=>'W'+x.id===id);if(!w)return '';const M=K.mul(Mc,K.tr(0,0,-WH/2)),r=dropAt(w,M);giveTo(w,{k:'drop',M});return r}
function lost(id){const w=WP.find(x=>'W'+x.id===id);if(w&&w.loc.k==='held')delWp(w)}
/* ---------------- cableado con los robots (Instalación > Cableado de E/S) ---------------- */
function src(){const o=[];for(const s of ST){const io=TYPES[s.type].io;io.Q.forEach((x,i)=>{if(x)o.push([`MPS${s.n}.Q${ref(i)}`,`${s.name} · Q${ref(i)} ${x[0]}`])});io.I.forEach((x,i)=>{if(x)o.push([`MPS${s.n}.I${ref(i)}`,`${s.name} · I${ref(i)} ${x[0]}`])})}return o}
function dst(){const o=[];for(const s of ST)for(const i of TYPES[s.type].wirable){const x=TYPES[s.type].io.I[i];o.push([`MPS${s.n}.I${ref(i)}`,`${s.name} · I${ref(i)}${x?' '+x[0]:' (libre)'}`])}return o}
const parseId=id=>{const m=/^MPS(\d+)\.([IQ])([01])\.([0-7])$/.exec(id);if(!m)return null;const s=ST.find(o=>o.n===+m[1]);return s?{s,k:m[2],i:+m[3]*8+(+m[4])}:null};
function val(id){const p=parseId(id);if(!p)return false;return!!(p.k==='I'?p.s.I[p.i]:p.s.Qe&&p.s.Qe[p.i])}
function clearIn(){for(const s of ST)s.wIn.fill(0)}
function setIn(id){const p=parseId(id);if(p&&p.k==='I')p.s.wIn[p.i]=1}
/* ---------------- puente PLCSIM (Puente PLCSIM, puerto 8770) ---------------- */
const BRG={on:false,ws:null,ok:false,txt:'Desconectado',cpu:'',port:8770,lastTx:'',tRe:0,tTx:0};
function bridgeConnect(){if(BRG.ws)return;let ws;try{ws=new WebSocket('ws://127.0.0.1:'+BRG.port)}catch(e){BRG.txt='Error: '+e.message;return}BRG.ws=ws;BRG.txt='Conectando con el Puente PLCSIM…';
 ws.onopen=()=>{BRG.txt='Conectado con el puente';ws.send(JSON.stringify(helloMsg()));BRG.lastTx=''};
 ws.onmessage=e=>{let m;try{m=JSON.parse(e.data)}catch{return}if(m.t==='info'){BRG.ok=!!m.ok;BRG.txt=m.txt||'';BRG.cpu=m.cpu||''}
  if(m.t==='in'&&m.st)for(const id in m.st){const s=ST.find(o=>o.id===id),b=m.st[id];if(!s&&Array.isArray(b)&&IOL.plcIn(ST,id,b))continue;if(!s&&Array.isArray(b)&&SA()&&SA().pnIn){SA().pnIn(id,b);continue}if(!s||!Array.isArray(b)||!own(s.id))continue;for(let i=0;i<16;i++)s.Qplc[i]=(b[i>>3]>>(i&7))&1}
  if(m.t==='err'){BRG.txt=m.txt;BRG.ok=false}};
 ws.onclose=()=>{BRG.ws=null;BRG.ok=false;if(BRG.on)BRG.txt=T('Sin puente en')+' ws://127.0.0.1:'+BRG.port+'. '+T('Abre el Puente PLCSIM y marca «Estaciones MPS».');for(const s of ST)s.Qplc.fill(0);IOL.plcClear(ST)};ws.onerror=()=>{}}
function bridgeTick(t){if(!BRG.on){if(BRG.ws){BRG.ws.onclose=null;BRG.ws.close();BRG.ws=null;BRG.ok=false;BRG.txt='Desconectado';for(const s of ST)s.Qplc.fill(0);IOL.plcClear(ST)}return}
 if(!BRG.ws){if(t>BRG.tRe){BRG.tRe=t+3;bridgeConnect()}return}if(BRG.ws.readyState!==1)return;
 const st={};if(SA()&&SA().pnIO)for(const x of SA().pnIO())st[x.id]=x.out();for(const s of ST){if(!own(s.id))continue;const ty=TYPES[s.type],b=Array(ty.ni||2).fill(0);for(let i=0;i<16;i++)if(s.I[i])b[i>>3]|=1<<(i&7);if(ty.inX)ty.inX(s,b);st[s.id]=b;if(IOL.hello(s))st[IOL.plcId(s)]=IOL.inBytes(s)}const j=JSON.stringify(st);if(j!==BRG.lastTx||t>BRG.tTx+0.2){BRG.lastTx=j;BRG.tTx=t;BRG.ws.send(JSON.stringify({t:'out',st}))}}
function helloMsg(){const X=SA()&&SA().pnIO?SA().pnIO():[];return{t:'hola',kind:'mps',ver:1,st:[...ST.filter(s=>own(s.id)).map(s=>({id:s.id,name:s.name,inst:s.inst,ib:s.ib,qb:s.qb,ni:TYPES[s.type].ni||2,nq:2})),...ST.filter(s=>own(s.id)).map(IOL.hello).filter(Boolean),...X.map(x=>({id:x.id,name:x.name,inst:x.inst||'',ib:x.ib,qb:x.qb,ni:x.n,nq:x.n}))]}}
function bridgeHello(){if(BRG.ws&&BRG.ws.readyState===1)BRG.ws.send(JSON.stringify(helloMsg()))}
/* ---------------- guardar / cargar ---------------- */
let svT=0;
function save(){clearTimeout(svT);svT=setTimeout(()=>{try{localStorage.setItem(LS,JSON.stringify({v:6,br:BRG.on,sel:SEL,st:ST.map(s=>({type:s.type,name:s.name,x:s.x,y:s.y,z:s.z,a:s.a,sup:s.sup,mode:s.mode,ib:s.ib,qb:s.qb,inst:s.inst,prog:s.prog,cylT:s.cylT,beltV:s.beltV,key:s.key,nextReady:s.nextReady,own:s.own||undefined,iol:IOL.save(s),...TYPES[s.type].saveX(s)})),
  free:WP.filter(w=>w.loc.k==='free').map(w=>({c:w.col,ins:w.ins||undefined,...w.loc}))}))}catch{}},300)}
function loadMag(s,cols){for(const c of cols){if(s.stack.length+(s.fx?1:0)>=7)break;const w={id:wpN++,col:c,loc:{k:'mag',s:s.id}};WP.push(w);s.stack.push(w.id)}}
// v1 → v2: la cinta pasó a cruzar la placa (como en la estación real); se gira la estación para que conserve su huella
function migrate1(o){o.a=(o.a||0)-PI/2;for(const c of(o.prog&&o.prog.charts)||[])for(const t of c.trans||[])if(t.cond==='X3 & !Almacen_vacio & !B_inicio')t.cond='X3 & !Almacen_vacio & !B_medio'}
// posiciones por defecto: la estación Pick&Place sobre la mesa con el final de su cinta cerca del robot; la de distribución, en su carro, delante
const DEF={dist:{x:0.15,y:-1.57,z:0.03,a:-PI/2,sup:'carro'},pp:{x:0.15,y:-1.18,z:0.03,a:-PI/2,sup:'carro'},meas:{x:0.15,y:-0.79,z:0.03,a:-PI/2,sup:'carro'},sep:{x:0.15,y:-0.40,z:0.03,a:-PI/2,sup:'mesa'},
 sort:{x:-0.55,y:-0.08,z:0.03,a:0,sup:'carro'}};// clasificación: en su carro junto al borde −X de la mesa, con el principio de la cinta al alcance del UR3
const DEF3={dist:{x:0.15,y:-0.79,a:-PI/2},pp:{x:0.15,y:-0.40,a:-PI/2}};// posiciones por defecto de la v3 (antes de la estación de separación)
function addPP(init){// añade una estación Pick&Place a continuación de la última estación (o en su sitio por defecto)
 const last=ST[ST.length-1];let o;
 const at=(q,d)=>q&&Math.hypot(q.x-d.x,q.y-d.y)<0.02&&Math.abs(q.a-d.a)<0.01;
 if(init&&last&&last.type==='dist'&&at(last,{x:0.15,y:-0.40,a:-PI/2})&&last.sup==='mesa'){Object.assign(last,DEF3.dist,{z:0.03,sup:'carro'});rebuild(last);o={...DEF3.pp,z:0.03,sup:'mesa'}}
 else if(init&&at(last,DEF3.dist))o={...DEF3.pp,z:0.03,sup:'mesa'}
 else if(last){const p=l2w(last,[-(DI.L+0.04),0,0]);o={x:p[0],y:p[1],z:last.z,a:last.a,sup:'carro'}}else o={...DEF.pp};
 const b=ST.reduce((m,x)=>Math.max(m,x.ib+(TYPES[x.type].ni||2),x.qb+2),0);const n=newStation('pp',{name:'Pick&Place'+(ST.some(x=>x.type==='pp')?' '+(ST.length+1):''),ib:b,qb:b,...o});n.chute=['th','cl','hy','th','cl'];if(init){ENG.get(n.id).start();n.run=true}return n}
function addSep(init){// añade una estación de separación a continuación de la última (con la distribución y la Pick&Place de la v3 en su sitio, las corre hacia atrás)
 const D=ST.find(o=>o.type==='dist'),P=ST.find(o=>o.type==='pp'),near=(q,d)=>q&&Math.hypot(q.x-d.x,q.y-d.y)<0.02&&Math.abs(q.a-d.a)<0.01;let o;
 if(init&&near(D,DEF3.dist)&&near(P,DEF3.pp)&&ST[ST.length-1]===P){Object.assign(D,{x:DEF5.dist.x,y:DEF5.dist.y,sup:'carro'});Object.assign(P,{x:DEF5.pp.x,y:DEF5.pp.y,sup:'carro'});rebuild(D);rebuild(P);o={...DEF.sep}}
 else{const last=ST[ST.length-1];if(last){const p=l2w(last,[-(DI.L+0.04),0,0]);o={x:p[0],y:p[1],z:last.z,a:last.a,sup:'carro'}}else o={...DEF.sep}}
 const b=ST.reduce((m,x)=>Math.max(m,x.ib+(TYPES[x.type].ni||2),x.qb+2),0);const n=newStation('sep',{name:'Separación'+(ST.some(x=>x.type==='sep')?' '+(ST.length+1):''),ib:b,qb:b,...o});if(init){ENG.get(n.id).start();n.run=true}return n}
const DEF5={dist:{x:0.15,y:-1.18,a:-PI/2},pp:{x:0.15,y:-0.79,a:-PI/2}};// posiciones por defecto de la v5 (antes de la estación de medición)
function addMeas(init){// añade una estación de medición; con la línea por defecto, entre la Pick&Place y la separación (corre las dos primeras hacia atrás)
 const D=ST.find(o=>o.type==='dist'),P=ST.find(o=>o.type==='pp'),near=(q,d)=>q&&Math.hypot(q.x-d.x,q.y-d.y)<0.02&&Math.abs(q.a-d.a)<0.01;let o;
 if(init&&near(D,DEF5.dist)&&near(P,DEF5.pp)&&!ST.some(q=>q!==D&&q!==P&&Math.hypot(q.x-DEF.dist.x,q.y-DEF.dist.y)<0.45)){Object.assign(D,{x:DEF.dist.x,y:DEF.dist.y});Object.assign(P,{x:DEF.pp.x,y:DEF.pp.y});rebuild(D);rebuild(P);o={...DEF.meas}}
 else{const last=ST[ST.length-1];if(last){const p=l2w(last,[-(DI.L+0.04),0,0]);o={x:p[0],y:p[1],z:last.z,a:last.a,sup:'carro'}}else o={...DEF.meas}}
 const b=ST.reduce((m,x)=>Math.max(m,x.ib+(TYPES[x.type].ni||2),x.qb+2),0);const n=newStation('meas',{name:'Medición'+(ST.some(x=>x.type==='meas')?' '+(ST.length+1):''),ib:b,qb:b,...o});if(init){ENG.get(n.id).start();n.run=true}return n}
function addSort(init){// añade una estación de clasificación: en su sitio por defecto si está libre; si no, a continuación de la última
 const D=DEF.sort,busy=ST.some(o=>Math.hypot(o.x-D.x,o.y-D.y)<0.45);let o;
 if(init&&!busy)o={...D};else{const last=ST[ST.length-1];if(last){const p=l2w(last,[-(DI.L+0.04),0,0]);o={x:p[0],y:p[1],z:last.z,a:last.a,sup:'carro'}}else o={...D}}
 const b=ST.reduce((m,x)=>Math.max(m,x.ib+(TYPES[x.type].ni||2),x.qb+2),0);const n=newStation('sort',{name:'Clasificación'+(ST.some(x=>x.type==='sort')?' '+(ST.length+1):''),ib:b,qb:b,...o});if(init){ENG.get(n.id).start();n.run=true}return n}
function load(){let d=null;try{d=JSON.parse(localStorage.getItem(LS)||'null')}catch{}
 if(d&&Array.isArray(d.st)&&d.st.length){for(const o of d.st){if(!TYPES[o.type])continue;if((d.v||1)<2)migrate1(o);const s=newStation(o.type,o);s.key=o.key??1;s.own=!!o.own;s.nextReady=o.nextReady||0;TYPES[o.type].loadX(s,o)}
  for(const f of d.free||[])if(COLS[f.c])WP.push({id:wpN++,col:f.c,ins:INS[f.ins]?f.ins:null,loc:{k:'free',x:f.x,y:f.y,z:f.z,a:f.a||0}});BRG.on=!!d.br;SEL=Math.min(d.sel||0,ST.length-1);
  if((d.v||1)<3&&!ST.some(o=>o.type==='pp'))addPP(true);
  if((d.v||1)<4&&!ST.some(o=>o.type==='sep'))addSep(true);
  if((d.v||1)<5&&!ST.some(o=>o.type==='sort'))addSort(true);
  if((d.v||1)<6&&!ST.some(o=>o.type==='meas'))addMeas(true)}
 else{const s=newStation('dist',{name:'Distribución',...DEF.dist});loadMag(s,['r','n','p','r']);const p=newStation('pp',{name:'Pick&Place',ib:2,qb:2,...DEF.pp});p.chute=['th','cl','hy','th','cl'];
  const q=newStation('sep',{name:'Separación',ib:4,qb:4,...DEF.sep}),c=newStation('sort',{name:'Clasificación',ib:8,qb:8,...DEF.sort}),m=newStation('meas',{name:'Medición',ib:10,qb:10,...DEF.meas});for(const o of[s,p,q,c,m]){ENG.get(o.id).start();o.run=true}}
 for(const s of ST)if(s.mode==='graf'&&!s.cp.errs.length){ENG.get(s.id).start();s.run=true}}
/* ---------------- interfaz: entorno de la estación ---------------- */
const UI={open:false,tab:'graf',ed:null,sig:'',t:0};
/* ---- GRAFCET de ejemplo ocultos con contraseña de profesor ----
   Los GRAFCET de ejemplo son la solución de cada estación: se ejecutan, pero no se ven sin la contraseña.
   Un GRAFCET propio (vacío o importado) se ve y se edita sin contraseña. No es seguridad de verdad (todo va en
   la página), solo evita que el alumno vea la solución por descuido.
   Para cambiar la contraseña: en la consola del navegador MPS.pwHash('nueva') y pon el resultado en PW_HASH. */
const pwHash=t=>{let h1=0xdeadbeef^7,h2=0x41c6ce57^7;for(let i=0;i<t.length;i++){const c=t.charCodeAt(i);h1=Math.imul(h1^c,2654435761);h2=Math.imul(h2^c,1597334677)}
 h1=Math.imul(h1^(h1>>>16),2246822507)^Math.imul(h2^(h2>>>13),3266489909);h2=Math.imul(h2^(h2>>>16),2246822507)^Math.imul(h1^(h1>>>13),3266489909);return(4294967296*(2097151&h2)+(h1>>>0)).toString(36)};
const PW_HASH='1to9lctg0b8';
const PROF={get on(){try{return sessionStorage.getItem('ur3sim.prof')==='1'}catch{return!!PROF._on}},set on(v){PROF._on=v;try{v?sessionStorage.setItem('ur3sim.prof','1'):sessionStorage.removeItem('ur3sim.prof')}catch{}}};
const hidden=s=>!s.own&&!PROF.on;// ¿está oculto el GRAFCET de esta estación?
const emptyProg=()=>({charts:[{name:'G1',cmt:'',steps:[{id:'s0',n:0,init:true,x:200,y:60,acts:'',cmt:''}],trans:[]}]});
function lockPage(s){return`<div class="mp-pg pad" style="max-width:720px"><h3>🔒 GRAFCET de ejemplo oculto</h3>
 <p>El GRAFCET de ejemplo de esta estación es la solución del ejercicio: la estación lo sigue ejecutando, pero solo el profesor puede verlo.</p>
 <div class="mp-f"><span>Contraseña de profesor</span><span><input type="password" id="mpPw" autocomplete="off" style="max-width:200px"> <button class="mp-btn pri" data-lk="open">Desbloquear</button> <span id="mpPwMsg" style="color:var(--bad)"></span></span></div>
 <h3>Hacer tu propio GRAFCET</h3><p>Empieza con un GRAFCET vacío (solo la etapa inicial) o importa uno tuyo desde la pestaña «Estación». Sustituye al de ejemplo, así que la estación no hará nada hasta que lo programes. Para volver al de ejemplo: «Estación» › «Restablecer el GRAFCET de ejemplo».</p>
 <button class="mp-btn pri" data-lk="new">Empezar un GRAFCET vacío</button></div>`}
function helpOf(s){const h=TYPES[s.type].help(s);return hidden(s)?h.replace(/<h3>GRAFCET de ejemplo<\/h3>[\s\S]*?(?=<h3>)/,'<h3>GRAFCET de ejemplo</h3><p class="mut">🔒 Oculto: la descripción del GRAFCET de ejemplo solo la ve el profesor (pestaña GRAFCET).</p>'):h}
const CSS=`#mpsEnv{position:fixed;inset:0;z-index:60;background:var(--bg);color:var(--ink);display:flex;flex-direction:column;font-size:15px}
#mpsEnv[hidden]{display:none}
.mp-top{display:flex;align-items:center;gap:8px;background:#0f5e8f;color:#fff;padding:6px 10px;min-height:54px;flex-wrap:wrap}
.mp-top button,.mp-top select{min-height:38px;border-radius:5px;border:1px solid #ffffff55;background:#ffffff1c;color:#fff;padding:0 12px;font-size:15px;cursor:pointer}
.mp-top select option{color:#000}.mp-top .ttl{font-weight:700;font-size:17px}.mp-top .sp{flex:1}
.mp-top .run{background:#1f9d4a;border-color:#1f9d4a}.mp-top .stp{background:#c62a2f;border-color:#c62a2f}
.mp-top .mp-st{font-size:13px;opacity:.95;display:flex;align-items:center;gap:6px}.mp-top select{width:auto;min-height:38px}.mp-top input[type=checkbox]{accent-color:#fff}
.mp-body{flex:1;display:flex;min-height:0}
.mp-left{width:min(42vw,560px);flex:none;display:flex;flex-direction:column;border-right:1px solid var(--line);min-height:0;background:var(--pan)}
.mp-rp{border-collapse:collapse;font-size:13px;margin:6px 0}.mp-rp td,.mp-rp th{border:1px solid #d4d8dc;padding:3px 7px;text-align:left;white-space:nowrap}.mp-rp td.ok{color:#17663a}.mp-rp td.no{color:#a23}.mp-rp th{background:#f1f3f5}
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
  <div class="mp-right"><nav class="mp-tabs" role="tablist"><button data-tab="graf">GRAFCET</button><button data-tab="io">Entradas y salidas</button><button data-tab="iol">IO-Link</button><button data-tab="plc">PLC / PROFINET</button><button data-tab="cfg">Estación</button><button data-tab="help">Ayuda</button></nav>
   <div class="mp-pg" data-pg="graf"></div><div class="mp-pg pad" data-pg="io" hidden></div><div class="mp-pg pad" data-pg="iol" hidden></div><div class="mp-pg pad" data-pg="plc" hidden></div><div class="mp-pg pad" data-pg="cfg" hidden></div><div class="mp-pg pad" data-pg="help" hidden></div></div></div>`;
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
function renderMag(){const s=ST[SEL];if(!s)return;$('#mpMag').innerHTML=TYPES[s.type].loader(s)}
function loaderDist(s){const n=s.stack.length+(s.fx?1:0);
 return`<b>Almacén</b> <span class="notr" data-cnt>${n}/7</span>${Object.entries(COLS).map(([k,c])=>`<button data-mag="${k}" title="Meter una pieza ${c.n} en el tubo"><i class="sw" style="background:#${c.c.toString(16).padStart(6,'0')}"></i>+ ${c.n}</button>`).join('')}<button data-mag="clr" title="Vaciar el tubo del almacén">Vaciar</button><button data-mag="belt" title="Quitar todas las piezas de la cinta y las que están sueltas">Retirar piezas</button>
 <label title="Simula la señal de la estación siguiente (I0.7) si no hay otra estación conectada"><input type="checkbox" id="mpNext"${s.nextReady?' checked':''}> Estación siguiente lista</label>`}
function loadActDist(s,k){if(COLS[k])loadMag(s,[k]);if(k==='clr'){for(const id of s.stack.slice()){const w=WP.find(x=>x.id===id);if(w)delWp(w)}s.stack=[]}}
const nIns=s=>s.chute.length+(s.seat?1:0);
function loaderPP(s){return`<b>Rampa de insertos</b> <span class="notr" data-cnt>${nIns(s)}/${PP.cap+1}</span>${Object.entries(INS).map(([k,c])=>`<button data-mag="i:${k}" title="Poner un inserto (${c.n}) en la rampa"><i class="sw" style="background:#${c.c.toString(16).padStart(6,'0')}"></i>+ ${c.n}</button>`).join('')}<button data-mag="clr" title="Vaciar la rampa de insertos">Vaciar</button>
 <span style="flex-basis:100%"></span><b>Carcasa al inicio de la cinta</b>${Object.entries(COLS).map(([k,c])=>`<button data-mag="b:${k}" title="Poner una carcasa ${c.n} al principio de la cinta (como si llegara de la estación anterior)"><i class="sw" style="background:#${c.c.toString(16).padStart(6,'0')}"></i>+ ${c.n}</button>`).join('')}<button data-mag="belt" title="Quitar todas las piezas de la cinta y las que están sueltas">Retirar piezas</button>
 <label title="Simula la señal de la estación siguiente (I0.3) si no hay otra estación conectada"><input type="checkbox" id="mpNext"${s.nextReady?' checked':''}> Estación siguiente lista</label>`}
function loadActPP(s,k){if(k.startsWith('i:')&&INS[k.slice(2)]&&nIns(s)<PP.cap+1)s.chute.push(k.slice(2));if(k==='clr'){s.chute=[];s.seat=null}
 if(k.startsWith('b:')&&COLS[k.slice(2)]){const x=DI.bx1-WR-0.006;if(!s.belt.some(b=>b.x>x-2*WR)){const w={id:wpN++,col:k.slice(2),loc:{k:'belt',s:s.id,x}};WP.push(w);s.belt.push({id:w.id,x})}}}
$('#mpMag').addEventListener('click',e=>{const b=e.target.closest('[data-mag]');const s=ST[SEL];if(!b||!s)return;const k=b.dataset.mag;TYPES[s.type].load(s,k);
 if(k==='belt'){for(const w of WP.slice())if(w.loc.k==='free'||w.loc.k==='belt'&&w.loc.s===s.id)delWp(w);s.belt=[]}renderMag();save()});
$('#mpMag').addEventListener('change',e=>{if(e.target.id==='mpNext'){ST[SEL].nextReady=e.target.checked?1:0;save()}});
(function(){const C=$('#mpCon');C.addEventListener('pointerdown',e=>{const b=e.target.closest('[data-pb]');const s=ST[SEL];if(!b||!s)return;const k=b.dataset.pb;if(k==='key'||k==='estop'){press(s,k);return}s.btn[k]=1;s.btnT=s.btnT||{};s.btnT[k]=0;C.setPointerCapture(e.pointerId);C._k=k});
 const up=()=>{const s=ST[SEL];if(s&&C._k){s.btn[C._k]=0;C._k=null}};C.addEventListener('pointerup',up);C.addEventListener('pointercancel',up)})();
/* pestañas */
function show(tab){UI.tab=tab;root.querySelectorAll('.mp-tabs [data-tab]').forEach(b=>b.setAttribute('aria-selected',b.dataset.tab===tab));root.querySelectorAll('[data-pg]').forEach(p=>p.hidden=p.dataset.pg!==tab);renderTab()}
root.querySelector('.mp-tabs').onclick=e=>{const b=e.target.closest('[data-tab]');if(b)show(b.dataset.tab)};
function renderTab(){const s=ST[SEL];if(!s)return;const pg=root.querySelector(`[data-pg="${UI.tab}"]`);
 if(UI.tab==='graf'){if(hidden(s)){if(UI.ed||UI.lk!==s){UI.ed=null;UI.lk=s;pg.innerHTML=lockPage(s)}return}UI.lk=null;if(!UI.ed||UI.edS!==s){pg.innerHTML='';UI.ed=GRAF.Editor(pg,{prog:()=>s.prog,engine:()=>s.mode==='graf'?ENG.get(s.id):null,symList:()=>symList(s),readonly:()=>false,onChange:()=>{recompile(s);save()}});UI.edS=s;UI.ed.setErrs(s.cp.errs)}else UI.ed.render();return}
 if(UI.tab==='io')pg.innerHTML=ioPage(s);if(UI.tab==='plc')pg.innerHTML=plcPage(s);if(UI.tab==='cfg')pg.innerHTML=cfgPage(s);if(UI.tab==='iol'){pg.innerHTML=IOL.page(s);IOL.live(s,pg)}if(UI.tab==='help')pg.innerHTML=helpOf(s)+robotHelp(s)}
function ioRows(s,k){const io=TYPES[s.type].io[k],base=k==='I'?s.ib:s.qb;return io.map((x,i)=>{const v=k==='I'?s.I[i]:s.Qe[i],forced=k==='I'&&s.force[i]!=null,wired=k==='I'&&s.wIn[i];
  const sl=i<8?SYSLINK[k][i]:'';const ctl=k==='I'?`<button data-fz="${i}" title="Forzar la entrada: automático → 1 → 0">${forced?'F='+s.force[i]:'Forzar'}</button>`:s.mode==='man'?`<button data-qm="${i}">${s.Qm[i]?'Poner a 0':'Poner a 1'}</button>`:'';
  return`<tr><td class="v"><span class="b${v?' on':''}">${v?1:0}</span></td><td><code class="notr">%${k}${base+(i>>3)}.${i&7}</code></td><td class="notr"><code>${k}${ref(i)}</code></td><td class="notr">${x?esc(x[0]):''}</td><td>${x?esc(x[1]):'<span class="mut">libre</span>'}${wired?' <span class="f">(cableada)</span>':''}${forced?' <span class="f">(forzada)</span>':''}</td><td class="mut notr">${sl}</td><td>${ctl}</td></tr>`}).join('')}
function ioPage(s){return`<p>Direcciones según la tabla de ocupación de contactos del manual (SysLink): byte 0 = estación, byte 1 = pupitre de mando. La dirección %I/%Q es la del PLC con las direcciones de la pestaña «PLC / PROFINET».</p>
 <h3>Entradas</h3><table class="mp-io" id="mpIoI"><thead><tr><th class="v">Valor</th><th>PLC</th><th>Festo</th><th>Símbolo</th><th>Significado</th><th>SysLink</th><th></th></tr></thead><tbody>${ioRows(s,'I')}</tbody></table>
 <h3>Salidas</h3><table class="mp-io" id="mpIoQ"><thead><tr><th class="v">Valor</th><th>PLC</th><th>Festo</th><th>Símbolo</th><th>Significado</th><th>SysLink</th><th></th></tr></thead><tbody>${ioRows(s,'Q')}</tbody></table>
 ${TYPES[s.type].ioX?TYPES[s.type].ioX(s):''}<p class="mut">Con la seta pulsada se cortan los 24 V de las salidas de la estación (byte 0); los pilotos del pupitre siguen funcionando. ${s.mode==='man'?'':'Para poner salidas a mano elige «Manual» en Control.'}</p>`}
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
 <p class="mut">Puedes usar otra CPU o una ET 200SP: pon aquí las direcciones %IB/%QB que tengan sus módulos de 16 entradas y 16 salidas. Con el robot UR en la misma CPU, sus módulos empiezan en 200 y no se pisan. Ejemplo en SCL: <code>${TYPES[s.type].scl}</code> del repositorio.</p>`}
function cfgPage(s){return`<div class="mp-cards"><div class="mp-card"><b>${esc(TYPES[s.type].name)}</b><br><span class="mut notr">Festo Didactic ${TYPES[s.type].ref}</span><br>${TYPES[s.type].card}</div></div>
 <h3>Situación</h3><div class="mp-f"><span>Nombre</span><input type="text" id="mpName" value="${esc(s.name)}" maxlength="24">
 <span>X (mm)</span><input type="number" id="mpX" value="${Math.round(s.x*1000)}" step="10"><span>Y (mm)</span><input type="number" id="mpY" value="${Math.round(s.y*1000)}" step="10"><span>Giro (°)</span><input type="number" id="mpA" value="${Math.round(s.a*r2d)}" step="90">
 <span>Soporte</span><select id="mpSup"><option value="mesa"${s.sup==='mesa'?' selected':''}>Sobre la mesa del robot</option><option value="carro"${s.sup==='carro'?' selected':''}>Carro propio</option></select></div>
 <h3>Ajustes</h3><div class="mp-f"><span>Velocidad de la cinta (m/s)</span><input type="number" id="mpV" value="${s.beltV}" min="0.02" max="0.4" step="0.01"><span>Tiempo de la corredera (s)</span><input type="number" id="mpT" value="${s.cylT}" min="0.1" max="3" step="0.1"></div>
 <p class="mut">Las coordenadas son las del robot 1. La cinta 1 de la estación de separación por defecto termina cerca del robot para que pueda coger las piezas. Las estaciones se enlazan solas si la salida de una cinta queda junto a la entrada de otra: entonces la pieza pasa a la siguiente y la entrada «Sig_lista» de la primera (I0.7 en distribución y separación, I0.3 en Pick&amp;Place) es la salida «Lista» de la segunda (Q0.7 / Q0.3). La estación de clasificación es el final de la línea: por defecto está en su carro junto a la mesa y el UR3 le lleva las piezas.</p>
 <h3>Estaciones</h3><div class="row" style="display:flex;gap:8px;flex-wrap:wrap"><button class="mp-btn pri" data-cf="add">+ Añadir estación de distribución</button><button class="mp-btn pri" data-cf="addpp">+ Añadir estación Pick&amp;Place</button><button class="mp-btn pri" data-cf="addsep">+ Añadir estación de separación</button><button class="mp-btn pri" data-cf="addsort">+ Añadir estación de clasificación</button><button class="mp-btn pri" data-cf="addmeas">+ Añadir estación de medición</button>${ST.length>1?'<button class="mp-btn" data-cf="del">Quitar esta estación</button>':''}<button class="mp-btn" data-cf="demo">Restablecer el GRAFCET de ejemplo</button>${hidden(s)?'':'<button class="mp-btn" data-cf="exp">Exportar GRAFCET (.json)</button>'}${PROF.on?'<button class="mp-btn" data-lk="close" title="Volver a ocultar los GRAFCET de ejemplo">🔓 Modo profesor: bloquear</button>':''}<label class="mp-btn" style="display:inline-flex;align-items:center">Importar GRAFCET<input type="file" id="mpImp" accept=".json" hidden></label></div>
 <p class="mut">Próximas estaciones (verificación, procesamiento, manipulación…) se añadirán como nuevos tipos con el mismo sistema: su modelo 3D, sus E/S según el manual y el paso de piezas por la entrada y la salida.</p>`}
function helpPage(s){return TYPES[s.type].help(s)}
function helpDist(s){return`<h3>Funcionamiento (manual de Festo, apartado 9)</h3><p>Condiciones iniciales: no hay pieza al principio de la cinta y hay al menos una pieza en el almacén. Posición inicial: corredera retraída y motor de la cinta parado.</p>
 <ol><li>En automático, mientras haya piezas en el almacén, se expulsa una.</li><li>La corredera se extiende y empuja la pieza a la cinta.</li><li>Cuando la corredera vuelve atrás, se enciende la cinta.</li><li>Cuando la pieza llega a la barrera de luz del final, la cinta se para.</li><li>Si la estación siguiente está lista, la pieza pasa a ella. Si no, se puede retirar a mano (o con el robot).</li></ol>
 <h3>Puesta en marcha con el pupitre</h3><ol><li>Comprueba la alimentación y el aire (casilla «Aire 6 bar»).</li><li>Mete piezas en el almacén.</li><li>Pulsa REARME cuando su piloto se encienda: la estación va a la posición inicial.</li><li>Cuando se encienda el piloto de MARCHA, púlsalo: empieza el ciclo. Con la llave en MAN hace un solo ciclo.</li><li>PARO para al terminar el ciclo; la seta para en el acto.</li></ol>
 <h3>GRAFCET de ejemplo</h3><p><b>G1 · Modos de marcha</b>: espera el rearme (X0), lleva la estación a la posición inicial forzando G2 (X1), queda preparada (X2) y pasa a ciclo con MARCHA (X3). La seta vuelve a X0 desde cualquier etapa.</p>
 <p><b>G2 · Producción</b>: con X3, si hay piezas y el principio de la cinta está libre, expulsa (X11), retrocede (X12), transporta hasta la barrera de luz (X13) y espera (X14). Divergencia en O: si la estación siguiente está lista entrega la pieza (X15); si alguien la retira, vuelve al reposo.</p>
 <h3>Con los robots</h3><p>Los robots (UR3 y CR5) pueden coger las piezas del final de la cinta o de cualquier sitio: baja la pinza en vertical hasta la mitad de la pieza y ciérrala. Si sueltas una pieza encima del tubo del almacén, entra en él; si la sueltas en la cinta, la cinta la lleva.</p>
 <p>En el robot, <b>Instalación > Cableado de E/S</b> tiene todas las señales de la estación: por ejemplo, <code>${esc(s.name)} · I0.2 B_fin_libre</code> → <code>DI0</code> del robot para saber si hay una pieza esperando, y <code>DO0</code> del robot → <code>I0.7 Sig_lista</code> para pedir la siguiente.</p>
 <h3>Simplificaciones</h3><p class="mut">Cotas, velocidad de la cinta y tiempo del cilindro aproximados. Las piezas no chocan con los robots. I0.7 y Q0.7 son señales del simulador para enlazar estaciones (en el sistema real se usa un acoplador óptico). La seta corta las salidas de la estación (byte 0).</p>`}
function helpPP(s){return`<h3>Funcionamiento (manual de Festo 8034663, apartados 8 y 9)</h3><p>La estación Pick&amp;Place mete un inserto (termómetro, reloj o higrómetro) en la carcasa que llega por la cinta. Condiciones iniciales: no hay pieza al principio de la cinta y hay insertos en la rampa. Posición inicial: cinta parada, separador extendido, ventosa arriba, corredera retraída y vacío apagado.</p>
 <ol><li>Cuando se detecta una carcasa al principio de la cinta (I0), la cinta la lleva hasta el separador.</li><li>El sensor delante del separador (I1) para la cinta.</li><li>El módulo Pick&amp;Place coge un inserto de la rampa con la ventosa (Q6 baja, Q7 vacío; el presostato da I7) y lo mete en la carcasa (Q5 avanza la corredera).</li><li>El separador se retira y la cinta arranca.</li><li>La barrera de luz del final (I2) detecta la pieza completa y para la cinta.</li></ol>
 <p>La corredera tiene electroválvula biestable: Q5 la avanza y Q4 la retrae; si las dos están a 0 se queda donde está. La ventosa sube sola al quitar Q6. Si se quita el vacío lejos de una carcasa o del asiento de la rampa, el inserto se cae y se pierde.</p>
 <h3>GRAFCET de ejemplo</h3><p><b>G1 · Modos de marcha</b>: igual que en la estación de distribución; el rearme retrae la corredera y lleva G2 a la etapa 10.</p>
 <p><b>G2 · Producción</b>: en reposo el separador está extendido y la estación avisa con «Lista» (Q0.3) a la anterior. Con una carcasa al inicio, la lleva al separador (X11), coge un inserto (X12-X13), lo lleva sobre la carcasa (X14), lo deja (X15-X17), suelta la pieza hacia el final (X18) y espera a que la siguiente estación esté lista (X19-X20) o a que la retiren.</p>
 <h3>Con las otras estaciones y los robots</h3><p>Pon la estación de distribución con el final de su cinta junto al principio de esta: la pieza pasa sola y la estación de distribución solo entrega cuando esta tiene «Lista». Los robots pueden coger la pieza montada del final de la cinta; el inserto va con ella.</p>
 <h3>Simplificaciones</h3><p class="mut">Cotas tomadas de la animación 3D de Festo; tiempos de los ejes aproximados (corredera ${s.cylT} s, ventosa ${PP.vT} s). La rampa no tiene sensor, como la real: si está vacía, la ventosa baja y no aspira nada. I0.3 y Q0.3 son señales del simulador para enlazar estaciones.</p>`}
root.addEventListener('click',e=>{const lk=e.target.closest('[data-lk]');if(lk&&ST[SEL]){const s=ST[SEL],a=lk.dataset.lk;
  if(a==='open'){const i=$('#mpPw');if(i&&pwHash(i.value)===PW_HASH){PROF.on=true;UI.lk=null;UI.ed=null;renderAll()}else{const m=$('#mpPwMsg');if(m)m.textContent=T('Contraseña incorrecta')}}
  if(a==='close'){PROF.on=false;UI.ed=null;UI.lk=null;renderAll()}
  if(a==='new'){s.prog=emptyProg();s.own=true;recompile(s);UI.ed=null;UI.lk=null;save();renderAll()}return}
 const s=ST[SEL];if(!s)return;const fz=e.target.closest('[data-fz]'),qm=e.target.closest('[data-qm]'),cf=e.target.closest('[data-cf]');
 if(fz){const i=+fz.dataset.fz;s.force[i]=s.force[i]==null?1:s.force[i]===1?0:undefined;if(s.force[i]===undefined)delete s.force[i];renderTab()}
 if(qm){const i=+qm.dataset.qm;s.Qm[i]=s.Qm[i]?0:1;renderTab()}
 if(cf){const a=cf.dataset.cf;if(a==='add'){const p=ST[ST.length-1];const o=l2w(p,[-(DI.L+0.04),0,0]);const n=newStation('dist',{x:o[0],y:o[1],z:p.z,a:p.a,sup:'carro',name:'Distribución '+(ST.length+1)});SEL=ST.indexOf(n);renderAll();save()}
  if(a==='addpp'){const n=addPP(false);SEL=ST.indexOf(n);renderAll();save()}
  if(a==='addsep'){const n=addSep(false);SEL=ST.indexOf(n);renderAll();save()}
  if(a==='addsort'){const n=addSort(false);SEL=ST.indexOf(n);renderAll();save()}
  if(a==='addmeas'){const n=addMeas(false);SEL=ST.indexOf(n);renderAll();save()}
  if(a==='del'&&ST.length>1)delStation(s);
  if(a==='demo'){s.prog=TYPES[s.type].demo();s.own=false;recompile(s);UI.ed=null;UI.lk=null;save();renderAll()}
  if(a==='exp'){const b=new Blob([JSON.stringify({grafcet:1,station:s.type,prog:s.prog},null,1)],{type:'application/json'});const u=URL.createObjectURL(b);const l=document.createElement('a');l.href=u;l.download=(s.name||'estacion').replace(/\W+/g,'_')+'_grafcet.json';document.body.appendChild(l);l.click();l.remove();setTimeout(()=>URL.revokeObjectURL(u),2000)}}});
root.addEventListener('change',e=>{const s=ST[SEL];if(!s)return;const id=e.target.id,v=e.target.value;
 if(id==='mpIb'||id==='mpQb'){const n=Math.max(0,Math.min(32000,parseInt(v)||0));if(id==='mpIb')s.ib=n;else s.qb=n;bridgeHello();save();renderTab()}
 if(id==='mpInst'){s.inst=v.trim();bridgeHello();save()}if(id==='mpBr'){BRG.on=e.target.checked;BRG.tRe=0;save();renderTab()}
 if(id==='mpName'){s.name=v.trim()||s.name;save();renderSel()}
 if(['mpX','mpY','mpA','mpSup'].includes(id)){if(id==='mpX')s.x=(+v||0)/1000;if(id==='mpY')s.y=(+v||0)/1000;if(id==='mpA')s.a=(+v||0)*d2r;if(id==='mpSup')s.sup=v;rebuild(s);save();applyCam3()}
 if(id==='mpV')s.beltV=Math.max(0.02,Math.min(0.4,+v||0.12));if(id==='mpT')s.cylT=Math.max(0.1,Math.min(3,+v||0.5));if(id==='mpV'||id==='mpT')save();
 if(id==='mpImp'&&e.target.files[0]){const f=e.target.files[0];f.text().then(t=>{try{const d=JSON.parse(t),p=d.prog||d;if(!Array.isArray(p.charts))throw new Error(T('No es un archivo de GRAFCET'));s.prog=p;s.own=true;recompile(s);UI.ed=null;UI.lk=null;save();show('graf')}catch(x){alertIn(x.message)}})}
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
 if(UI.tab==='iol')IOL.live(s,root);const sig2=s.I.join('')+(s.ain||'')+s.Qe.join('')+JSON.stringify(s.force)+BRG.txt+BRG.ok+s.mode;if((UI.tab==='io'||UI.tab==='plc')&&sig2!==UI.sig2&&!root.querySelector('[data-pg] input:focus')){UI.sig2=sig2;renderTab()}
 const pb=(k,on)=>{const b=root.querySelector(`[data-pb="${k}"]`);if(b)b.classList.toggle('on',!!on)};pb('start',s.Qe[8]);pb('reset',s.Qe[9]);
 const q1=$('#mpQ1'),q2=$('#mpQ2');if(q1)q1.classList.toggle('on',!!s.Qe[10]);if(q2)q2.classList.toggle('on',!!s.Qe[11]);const k=$('#mpKey');if(k)k.textContent=s.key?'AUTO':'MAN';const es=$('#mpEs');if(es)es.classList.toggle('on',!!s.estop);
 const mg=$('#mpMag [data-cnt]');if(mg&&(s.type==='dist'||s.type==='pp')){const t=s.type==='pp'?nIns(s)+'/'+(PP.cap+1):(s.stack.length+(s.fx?1:0))+'/7';if(mg.textContent!==t)mg.textContent=t}}
function openEnv(){UI.open=true;root.hidden=false;renderAll();orb.cell=false;applyCam3();if(window.I18N&&I18N.lang!=='es')I18N.walk(root)}
function close(){UI.open=false;root.hidden=true}
root.addEventListener('keydown',e=>{if(e.key==='Enter'&&e.target.id==='mpPw'){const b=root.querySelector('[data-lk=open]');if(b)b.click()}});
document.addEventListener('keydown',e=>{if(UI.open&&e.key==='Escape'&&!e.target.closest('input,textarea,select'))close()});
// IO-Link (v36): contexto para src/iolink.js y eventos de su pestaña
IOL.ctx({DI,WR,WP,bx,cy,led,setLed,MAT});
IOL.bindUI(root,{st:()=>ST[SEL],live:()=>{const s=ST[SEL];if(s)IOL.live(s,root)},
 taken:(s,k)=>{const o=new Set();const io=TYPES[s.type].io;for(const x of[...io.I,...io.Q])if(x)o.add(x[0].toLowerCase());IOL.ports(s).forEach((p,j)=>{if(j!==k&&p.dev!=='none')for(const y of IOL.sym({iol:{on:true,np:8,p:s.iol.p.map((q,i)=>i===j?q:{dev:'none',mode:'off'})}}))o.add(y[0].toLowerCase())});return o},
 hidden,msg:(m,ok)=>{const p=root.querySelector('[data-pg="iol"]');if(!p)return;const d=document.createElement('p');d.style.color=ok?'#17663a':'var(--bad)';d.style.fontWeight='600';d.textContent=m;p.prepend(d)},
 changed:(s,struct,re,prog)=>{if(struct){recompile(s);bridgeHello();if(prog)UI.ed=null}save();if(struct||re)renderTab()}});
load();renderAll();
function openSt(id){const i=ST.findIndex(s=>s.id===id);if(i>=0)SEL=i;openEnv()}
return{machOf,snapSt,applySt,piecesOf,applyPieces,wipe,salaGive,salaTake,bridgeHello,get SELST(){return ST[SEL]},robotPts,pwHash,DEF,tick,hit,open:openEnv,openSt,rebuild,close,grab,release,lost,src,dst,val,clearIn,setIn,ST,WP,ENG,TYPES,BRG,press,get isOpen(){return UI.open},save,DI,newStation,supportZ}})();
if(MPS&&window.UR3SIM){window.MPS=MPS;window.UR3SIM.MPS=MPS;if(window.UR3SIM.renderRSel)window.UR3SIM.renderRSel()}
