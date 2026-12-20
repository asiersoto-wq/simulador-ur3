/* ================= vista general (v25): todos los equipos en 3D, abrir su entorno, arrastrar y ajuste fino ================= */
// Coordenadas: las del mundo (suelo de la nave), con el mismo origen y ejes que la base del robot 1 en su sitio original.
// Cada equipo tiene un punto de referencia: UR = base del robot 1; CR5 = base del brazo; MPS = centro de la placa de la estación.
const LAYOUT=(()=>{
const U=window.UR3SIM;if(!U||!U.scene||!U.wg)return null;
const PI=Math.PI,d2r=PI/180,r2d=180/PI,$=s=>document.querySelector(s);
const T=s=>I18N.tr(s);
const esc=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const LS='ur3sim.layout',FLOOR=-0.76,UR_T={x0:-0.35,x1:0.75,y0:-0.6,y1:0.6},CR_T={x0:-0.3,x1:0.7,y0:0.75,y1:1.65};
const SNAPS=[[0,0,'Libre'],[1,1,'1 mm · 1°'],[5,5,'5 mm · 5°'],[10,15,'10 mm · 15°'],[50,90,'50 mm · 90°']];
// v33: por defecto la mesa del CR5 va junto a la línea Festo (lado −X), para que el CR5 llegue a las estaciones que el UR3 no alcanza
// (almacén de distribución, Pick&Place, medición, rampas de clasificación). Pose de la base del brazo en el mundo:
const CR_DEF={x:-0.42,y:-1.10,z:0,a:0};
function crOff(p){const B=window.CR5&&CR5.BASE||{x:0.2,y:0.86,a:-PI/2},ga=Math.atan2(Math.sin(p.a-B.a),Math.cos(p.a-B.a)),c=Math.cos(ga),s=Math.sin(ga);return{x:p.x-(B.x*c-B.y*s),y:p.y-(B.x*s+B.y*c),z:p.z,a:ga}}
const ST={cr5:crOff(CR_DEF),snap:3,move:false};
try{const d=JSON.parse(localStorage.getItem(LS)||'null');if(d){if(d.ur)U.setCell(d.ur);
  // guardado antes de la v33 con el CR5 sin mover (en su sitio antiguo): pasa al sitio nuevo
  const old=d.cr5&&(d.v||1)<2&&Math.abs(d.cr5.x)+Math.abs(d.cr5.y)+Math.abs(d.cr5.z||0)+Math.abs(d.cr5.a||0)<1e-6;if(d.cr5&&!old)Object.assign(ST.cr5,d.cr5);if(d.snap!=null)ST.snap=d.snap}}catch{}
function save(){try{localStorage.setItem(LS,JSON.stringify({v:2,ur:U.CELL,cr5:ST.cr5,snap:ST.snap}))}catch{}}
function applyCr(){if(!window.CR5||!CR5.CG)return;const g=ST.cr5;CR5.CG.position.set(g.x,g.y,g.z);CR5.CG.rotation.set(0,0,g.a);CR5.CG.updateMatrixWorld(true)}
applyCr();
/* ---------- poses ---------- */
const rot=(x,y,a)=>[x*Math.cos(a)-y*Math.sin(a),x*Math.sin(a)+y*Math.cos(a)];
const toLoc=(p,x,y)=>rot(x-p.x,y-p.y,-p.a);
const inR=(l,r)=>l[0]>r.x0&&l[0]<r.x1&&l[1]>r.y0&&l[1]<r.y1;
const wrapA=a=>Math.atan2(Math.sin(a),Math.cos(a));
function units(){const a=[{id:'ur',kind:'ur',name:U.ROBOTS.length>1?'UR3 · 2 brazos':'UR3',G:U.rg}];
 if(window.CR5&&CR5.CG)a.push({id:'cr5',kind:'cr5',name:'Dobot CR5',G:CR5.CG});
 if(window.MPS)for(const s of MPS.ST)if(s.G)a.push({id:'mps:'+s.id,kind:'mps',name:'Festo MPS',sub:s.name,s,G:s.G});return a}
const uById=id=>units().find(u=>u.id===id);
function getPose(u){if(u.kind==='ur')return U.CELL;if(u.kind==='mps'){const s=u.s;return{x:s.x,y:s.y,z:s.z,a:s.a}}
 const g=ST.cr5,B=CR5.BASE,[x,y]=rot(B.x,B.y,g.a);return{x:g.x+x,y:g.y+y,z:g.z,a:wrapA(g.a+B.a)}}
function setPose(u,p){p={...getPose(u),...p};p.a=wrapA(p.a);
 if(u.kind==='ur'){const o=U.CELL,carry=(x,y)=>{const l=toLoc(o,x,y);if(!inR(l,UR_T))return null;const[wx,wy]=rot(l[0],l[1],p.a);return[p.x+wx,p.y+wy]};
  // lo que está encima de la mesa de los UR se mueve con ella: estaciones «sobre la mesa» y piezas MPS sueltas
  if(window.MPS){for(const s of MPS.ST){if(s.sup!=='mesa')continue;const n=carry(s.x,s.y);if(!n)continue;s.x=n[0];s.y=n[1];s.z+=p.z-o.z;s.a=wrapA(s.a+p.a-o.a);if(s.G){s.G.position.set(s.x,s.y,s.z);s.G.rotation.z=s.a}}
   for(const w of MPS.WP){const L=w.loc;if(L.k!=='free'||L.z<o.z-0.005)continue;const n=carry(L.x,L.y);if(!n)continue;L.x=n[0];L.y=n[1];L.z+=p.z-o.z;L.a=(L.a||0)+p.a-o.a}}
  U.setCell(p)}
 else if(u.kind==='cr5'){const B=CR5.BASE,ga=wrapA(p.a-B.a),[x,y]=rot(B.x,B.y,ga);Object.assign(ST.cr5,{x:p.x-x,y:p.y-y,z:p.z,a:ga});applyCr()}
 else{const s=u.s;Object.assign(s,{x:p.x,y:p.y,z:p.z,a:p.a});if(s.G){s.G.position.set(s.x,s.y,s.z);s.G.rotation.z=s.a}}
 boxDirty=true}
function defPose(u){if(u.kind==='ur')return{x:0,y:0,z:0,a:0};if(u.kind==='cr5')return{...CR_DEF}
 const s=u.s,first=MPS.ST.find(o=>o.type===s.type)===s;if(!first)return null;const d=MPS.DEF&&MPS.DEF[s.type];return d?{x:d.x,y:d.y,z:d.z,a:d.a}:null}
// al soltar una estación: «sobre la mesa» si su centro cae en la mesa de los UR, si no, con su carro
function fixSupport(u){if(u.kind!=='mps'||!MPS.rebuild)return;const s=u.s,on=inR(toLoc(U.CELL,s.x,s.y),UR_T),want=on?'mesa':'carro';if(s.sup===want)return;
 s.sup=want;s.z=on?U.CELL.z+0.03:0.03;MPS.rebuild(s)}
// altura de las mesas (para dejar piezas MPS encima)
U.surfZ=(x,y)=>{let z=null;if(inR(toLoc(U.CELL,x,y),UR_T))z=U.CELL.z;if(window.CR5&&CR5.CG&&inR(toLoc(ST.cr5,x,y),CR_T))z=Math.max(z??-9,ST.cr5.z);return z};
/* ---------- DOM ---------- */
const CSS=`#ovEnv{position:fixed;inset:0;z-index:70;background:var(--bg);color:var(--ink);display:flex;flex-direction:column;font-size:15px}
#ovEnv[hidden]{display:none}
.ov-top{display:flex;align-items:center;gap:8px;flex-wrap:wrap;padding:8px 12px;background:var(--pan);border-bottom:1px solid var(--line)}
.ov-top h1{font-size:17px;margin:0 10px 0 0;font-weight:700}
.ov-top button,.ov-p button{background:var(--soft);border:1px solid var(--line);border-radius:4px;min-height:38px;padding:4px 12px;cursor:pointer;font:inherit;font-weight:600;color:var(--ink)}
.ov-top button[aria-pressed=true]{background:#2f86c8;border-color:#2f86c8;color:#fff}
.ov-top select{width:auto}
.ov-top select,.ov-p input{background:var(--pan);border:1px solid var(--line);border-radius:4px;min-height:36px;padding:4px 6px;font:inherit;color:var(--ink)}
.ov-top .sp{flex:1}
.ov-top label{display:flex;align-items:center;gap:6px;color:var(--mut);font-size:14px}
.ov-body{position:relative;flex:1;min-height:0}
.ov-body canvas{position:absolute;inset:0;width:100%;height:100%;display:block;touch-action:none}
.ov-lb{position:absolute;inset:0;pointer-events:none;overflow:hidden}
.ov-l{position:absolute;transform:translate(-50%,-100%);pointer-events:auto;cursor:pointer;background:var(--pan);border:1px solid var(--line);border-radius:6px;padding:4px 10px;font-size:13px;line-height:1.25;box-shadow:0 2px 8px #0002;white-space:nowrap;text-align:center}
.ov-l b{display:block;font-size:14px}.ov-l small{color:var(--mut)}
.ov-l:hover,.ov-l.sel{border-color:#2f86c8;box-shadow:0 0 0 2px #2f86c855}
.ov-l.hid{display:none}
.ov-hint{position:absolute;left:12px;bottom:12px;max-width:min(560px,calc(100% - 24px));background:var(--pan);border:1px solid var(--line);border-radius:6px;padding:8px 12px;font-size:13.5px;color:var(--mut);pointer-events:none}
.ov-p{position:absolute;right:12px;top:12px;width:340px;max-height:calc(100% - 24px);overflow:auto;background:var(--pan);border:1px solid var(--line);border-radius:6px;padding:12px 14px;box-shadow:0 6px 20px #0003}
.ov-p[hidden]{display:none}
.ov-p h2{font-size:16px;margin:0 0 2px}.ov-p .mut{color:var(--mut);font-size:13px;margin:4px 0}
.ov-p .rw{display:grid;grid-template-columns:72px 40px 40px 1fr 40px 40px;gap:4px;align-items:center;margin:6px 0}
.ov-p .rw span{font-size:13.5px}.ov-p .rw button{min-height:34px;padding:0;font-size:13px}.ov-p .rw input{width:100%;min-width:0;text-align:right}
.ov-p .bt{display:flex;flex-wrap:wrap;gap:6px;margin-top:10px}
.ov-p table{width:100%;border-collapse:collapse;font-size:13px;margin-top:6px}.ov-p td,.ov-p th{border-bottom:1px solid var(--line);padding:3px 4px;text-align:right}.ov-p td:first-child,.ov-p th:first-child{text-align:left}
.ov-p .warn{color:#c0392b;font-weight:600;font-size:13.5px}
.ov-p .pri{background:#2f86c8;border-color:#2f86c8;color:#fff}`;
const root=document.createElement('div');root.id='ovEnv';root.hidden=true;root.setAttribute('role','dialog');root.setAttribute('aria-label','Vista general');
root.innerHTML=`<style>${CSS}</style><header class="ov-top"><h1>Célula de robótica · vista general</h1>
<button id="ovMove" aria-pressed="false" title="Arrastra los equipos para colocarlos y ajústalos con precisión en el panel">✥ Mover equipos</button>
<label>Paso <select id="ovSnap" aria-label="Paso del arrastre y del ajuste">${SNAPS.map((s,i)=>`<option value="${i}">${s[2]}</option>`).join('')}</select></label>
<button id="ovFit" title="Encuadrar todos los equipos">Ver todo</button><button id="ovTop" title="Vista desde arriba, útil para alinear">Planta</button>
<button id="ovSala" title="Varios alumnos a la vez: entra en la sala del aula y reserva una máquina">👥 Sala</button>
<span class="sp"></span><button id="ovReset" title="Devuelve todos los equipos a su posición original">Restablecer distribución</button>
<select id="ovLang" class="notr" aria-label="Idioma">${[['es','Castellano'],['en','English'],['eu','Euskara']].map(([k,l])=>`<option value="${k}">${l}</option>`).join('')}</select></header>
<div class="ov-body"><canvas id="ovC"></canvas><div class="ov-lb" id="ovLb"></div><div class="ov-hint" id="ovHint"></div><aside class="ov-p" id="ovP" hidden></aside></div>`;
document.body.appendChild(root);
const cv=$('#ovC'),R=new THREE.WebGLRenderer({canvas:cv,antialias:true});R.setPixelRatio(Math.min(devicePixelRatio,2));R.shadowMap.enabled=true;R.shadowMap.type=THREE.PCFSoftShadowMap;R.outputEncoding=THREE.sRGBEncoding;
const cam=new THREE.PerspectiveCamera(40,1,0.02,60);
/* suelo, rejilla y ejes del mundo (solo se ven en esta vista) */
const HG=new THREE.Group();HG.visible=false;U.wg.add(HG);
{const f=new THREE.Mesh(new THREE.PlaneGeometry(14,14),new THREE.MeshStandardMaterial({color:0xb7bbb5,roughness:0.95,metalness:0}));f.position.set(0.2,0.4,FLOOR-0.003);f.receiveShadow=true;HG.add(f);
 const g1=new THREE.GridHelper(14,28,0x7d837f,0x8f9591);g1.rotation.x=PI/2;g1.position.set(0.2,0.4,FLOOR-0.001);g1.material.transparent=true;g1.material.opacity=0.45;HG.add(g1)}
const fine=new THREE.GridHelper(6,60,0x9aa09c,0xa3a9a5);fine.rotation.x=PI/2;fine.position.set(0,0,FLOOR-0.0005);fine.material.transparent=true;fine.material.opacity=0.35;HG.add(fine);
fine.visible=false;const wAx=new THREE.AxesHelper(0.4);wAx.position.set(0,0,FLOOR+0.002);HG.add(wAx);
const selAx=new THREE.AxesHelper(0.18);selAx.material.depthTest=false;selAx.renderOrder=9;selAx.visible=false;U.wg.add(selAx);
const selBox=new THREE.Box3Helper(new THREE.Box3(),0x2f86c8);selBox.visible=false;U.wg.add(selBox);
/* ---------- cajas de cada equipo (solo lo visible) ---------- */
const noPick=new Set(U.noPick||[]),tmpB=new THREE.Box3(),L0=new THREE.Layers();
const skipObj=o=>noPick.has(o)||o===HG||o===selBox||o===selAx;
function visBox(G){const b=new THREE.Box3();G.updateWorldMatrix(true,true);(function walk(o){if(!o.visible||skipObj(o))return;if(o.isMesh&&o.layers.test(L0)){const g=o.geometry;if(!g.boundingBox)g.computeBoundingBox();tmpB.copy(g.boundingBox).applyMatrix4(o.matrixWorld);b.union(tmpB)}for(const c of o.children)walk(c)})(G);return b}
let boxDirty=true,boxC=new Map();
function boxes(){if(!boxDirty)return boxC;boxC=new Map();for(const u of units())boxC.set(u.id,visBox(u.G));boxDirty=false;return boxC}
setInterval(()=>{boxDirty=true},1500);
// solapes en planta (las estaciones «sobre la mesa» no cuentan con la mesa de los UR)
function overlaps(u){const B=boxes(),b=B.get(u.id);if(!b||b.isEmpty())return[];const out=[];
 for(const o of units()){if(o.id===u.id)continue;if((u.kind==='ur'&&o.kind==='mps'&&o.s.sup==='mesa')||(o.kind==='ur'&&u.kind==='mps'&&u.s.sup==='mesa'))continue;
  const c=B.get(o.id);if(!c||c.isEmpty())continue;const ix=Math.min(b.max.x,c.max.x)-Math.max(b.min.x,c.min.x),iz=Math.min(b.max.z,c.max.z)-Math.max(b.min.z,c.min.z);if(ix>0.01&&iz>0.01)out.push(o)}return out}
/* ---------- cámara ---------- */
const orb={th:0.6,ph:0.95,r:4.2,tg:new THREE.Vector3(0.2,-0.2,-0.4)};
function applyCam(){const{th,ph,r,tg}=orb;cam.position.set(tg.x+r*Math.sin(ph)*Math.sin(th),tg.y+r*Math.cos(ph),tg.z+r*Math.sin(ph)*Math.cos(th));cam.lookAt(tg)}
function fit(top){const b=new THREE.Box3();for(const x of boxes().values())if(!x.isEmpty())b.union(x);if(b.isEmpty())return;const c=b.getCenter(new THREE.Vector3()),s=b.getSize(new THREE.Vector3());
 orb.tg.copy(c);orb.tg.y=Math.min(c.y,FLOOR+0.8);const rad=Math.max(s.x,s.z,0.8)*0.62+0.3;orb.r=Math.max(1.2,rad/Math.tan(cam.fov*d2r/2)/Math.max(0.8,Math.min(1,cam.aspect)));
 if(top){orb.th=0;orb.ph=0.001}else{orb.th=0.6;orb.ph=0.95}applyCam()}
/* ---------- selección y panel ---------- */
let sel=null,drag=null,hover=null;const step=()=>SNAPS[ST.snap];
const fmt=v=>String(Math.round(v*10)/10);
const snapV=(v,q)=>q>0?Math.round(v/q)*q:v;
function select(id){sel=id;renderPanel();renderLabels()}
function renderPanel(){const P=$('#ovP'),u=sel&&uById(sel);if(!u||!ST.move){P.hidden=true;selAx.visible=selBox.visible=false;return}P.hidden=false;
 const p=getPose(u),[ds,da]=step(),mmS=ds||1,aS=da||1;
 const row=(k,lab,val,unit,s1,s2)=>`<div class="rw"><span${k=='x'||k=='y'?' class="notr"':''}>${lab}</span><button data-nd="${k}" data-v="${-s2}" title="${-s2} ${unit}">−${s2}</button><button data-nd="${k}" data-v="${-s1}" title="${-s1} ${unit}">−${s1}</button><input type="number" data-pk="${k}" value="${fmt(val)}" step="${k==='a'?aS:mmS}" aria-label="${lab} (${unit})"><button data-nd="${k}" data-v="${s1}" title="+${s1} ${unit}">+${s1}</button><button data-nd="${k}" data-v="${s2}" title="+${s2} ${unit}">+${s2}</button></div>`;
 const ov=overlaps(u),others=units().filter(o=>o.id!==u.id);
 const refTxt=u.kind==='ur'?'Referencia: base del robot 1.':u.kind==='cr5'?'Referencia: base del brazo CR5.':'Referencia: centro de la placa de la estación.';
 P.innerHTML=`<h2>${esc(u.name)}${u.sub?` · <span>${esc(u.sub)}</span>`:''}</h2><p class="mut"><span>${refTxt}</span> <span>X e Y en mm desde el origen del mundo (ejes rojo y verde del suelo); altura en mm sobre el suelo.</span></p>
 ${row('x','X',p.x*1000,'mm',1,10)}${row('y','Y',p.y*1000,'mm',1,10)}${row('z','Altura',(p.z-FLOOR)*1000,'mm',1,10)}${row('a','Giro',p.a*r2d,'°',1,15)}
 <div class="bt"><button data-ov="r90" title="Girar 90°">↻ 90°</button><button data-ov="def" title="Devolver este equipo a su posición original"${defPose(u)?'':' disabled'}>Posición original</button><button data-ov="open" class="pri">Programar ›</button></div>
 ${u.kind==='mps'?`<p class="mut">Soporte: ${u.s.sup==='mesa'?'sobre la mesa de los UR (se mueve con ella)':'carro propio'}. Cambia solo al soltar la estación dentro o fuera de la mesa.</p>`:''}
 ${u.kind==='ur'?'<p class="mut">Las estaciones MPS que están sobre la mesa se mueven con ella. Los programas del robot no cambian: están en coordenadas de su base.</p>':''}
 ${ov.length?`<p class="warn">⚠ Se solapa con: ${ov.map(o=>esc(o.name+(o.sub?' · '+o.sub:''))).join(', ')}</p>`:''}
 ${others.length?`<table><thead><tr><th>Respecto a</th><th>ΔX</th><th>ΔY</th><th>ΔAltura</th><th>ΔGiro</th></tr></thead><tbody>${others.map(o=>{const q=getPose(o);return`<tr><td>${esc(o.name)}${o.sub?' · <span>'+esc(o.sub)+'</span>':''}</td><td>${Math.round((p.x-q.x)*1000)}</td><td>${Math.round((p.y-q.y)*1000)}</td><td>${Math.round((p.z-q.z)*1000)}</td><td>${Math.round(wrapA(p.a-q.a)*r2d)}°</td></tr>`}).join('')}</tbody></table><p class="mut">Distancias en mm entre puntos de referencia. Mide las mismas en el taller y escríbelas aquí para que coincidan con las maquetas reales.</p>`:''}`;
 tr18()}
function syncPanel(){const u=sel&&uById(sel);if(!u||$('#ovP').hidden)return;const p=getPose(u),v={x:p.x*1000,y:p.y*1000,z:(p.z-FLOOR)*1000,a:p.a*r2d};
 for(const i of $('#ovP').querySelectorAll('[data-pk]'))if(document.activeElement!==i)i.value=fmt(v[i.dataset.pk])}
function commit(u){fixSupport(u);save();if(window.SALA&&SALA.on&&SALA.teacher)SALA.pubSoon();if(u.kind==='mps'||u.kind==='ur')window.MPS&&MPS.save();boxDirty=true;renderPanel()}
function nudge(k,d){const u=uById(sel);if(!u)return;const p=getPose(u);if(k==='a')setPose(u,{a:p.a+d*d2r});else if(k==='z')setPose(u,{z:p.z+d/1000});else setPose(u,{[k]:p[k]+d/1000});commit(u)}
$('#ovP').addEventListener('click',e=>{const b=e.target.closest('button');if(!b||b.disabled)return;const u=uById(sel);if(!u)return;
 if(b.dataset.nd){nudge(b.dataset.nd,+b.dataset.v);return}const a=b.dataset.ov;
 if(a==='r90')nudge('a',90);if(a==='def'){const d=defPose(u);if(d){setPose(u,d);commit(u)}}if(a==='open')openUnit(u)});
$('#ovP').addEventListener('change',e=>{const i=e.target.closest('[data-pk]');if(!i)return;const u=uById(sel);if(!u)return;const v=+i.value;if(!isFinite(v))return;const k=i.dataset.pk;
 if(k==='a')setPose(u,{a:v*d2r});else if(k==='z')setPose(u,{z:v/1000+FLOOR});else setPose(u,{[k]:v/1000});commit(u)});
/* ---------- etiquetas ---------- */
function anchor(u){const b=boxes().get(u.id);if(!b||b.isEmpty())return null;const c=b.getCenter(new THREE.Vector3());c.y=b.max.y+0.06;return c}
function renderLabels(){const L=$('#ovLb');L.innerHTML=units().map(u=>`<div class="ov-l${u.id===sel&&ST.move?' sel':''}" data-u="${esc(u.id)}" title="${ST.move?'Selecciona para colocarlo':'Abrir su entorno de programación'}"><b>${esc(u.name)}</b>${u.sub?`<small>${esc(u.sub)}</small>`:`<small>${u.kind==='ur'?'PolyScope':'DobotStudio'}</small>`}${window.SALA&&SALA.on?SALA.badge(u.kind==='mps'?[u.s.id]:u.kind==='cr5'?['CR5']:U.ROBOTS.map(r=>'R'+(r.i+1))):''}</div>`).join('');tr18()}
function placeLabels(){const w=cv.clientWidth,h=cv.clientHeight;for(const el of $('#ovLb').children){const u=uById(el.dataset.u),a=u&&anchor(u);if(!a){el.classList.add('hid');continue}
 const v=a.project(cam);if(v.z>1||Math.abs(v.x)>1.1||Math.abs(v.y)>1.1){el.classList.add('hid');continue}el.classList.remove('hid');el.style.left=((v.x+1)/2*w)+'px';el.style.top=((1-v.y)/2*h)+'px'}}
$('#ovLb').addEventListener('click',e=>{const el=e.target.closest('[data-u]');if(!el)return;const u=uById(el.dataset.u);if(!u)return;if(ST.move)select(u.id);else openUnit(u)});
/* ---------- abrir el entorno de cada equipo ---------- */
function unitMach(u,obj){if(u.kind==='cr5')return'CR5';if(u.kind==='mps')return u.s.id;let r=null;for(let o=obj;o&&!r;o=o.parent)r=U.ROBOTS.find(x=>x.v&&x.v.RG===o)||null;return'R'+((r?r.i:0)+1)}
function openUnit(u,obj){if(window.SALA&&SALA.on&&!SALA.canOpen(unitMach(u,obj))){SALA.blocked(unitMach(u,obj));return}close();
 if(u.kind==='ur'){let r=null;for(let o=obj;o&&!r;o=o.parent)r=U.ROBOTS.find(x=>x.v&&x.v.RG===o)||null;if(r)U.selectRobot(r)}
 else if(u.kind==='cr5')CR5.open();else MPS.openSt(u.s.id)}
/* ---------- ratón: órbita, clic y arrastre ---------- */
const rc=new THREE.Raycaster();
function ray(e){const b=cv.getBoundingClientRect();rc.setFromCamera(new THREE.Vector2((e.clientX-b.left)/b.width*2-1,-(e.clientY-b.top)/b.height*2+1),cam)}
const visChain=o=>{for(;o;o=o.parent){if(!o.visible||skipObj(o))return false}return true};
function pick(e){ray(e);const us=units();scene().updateMatrixWorld();const hs=rc.intersectObjects(us.map(u=>u.G),true);
 for(const h of hs){if(!h.object.isMesh||!h.object.layers.test(L0)||!visChain(h.object))continue;for(let o=h.object;o;o=o.parent){const u=us.find(x=>x.G===o);if(u)return{u,h}}}return null}
const scene=()=>U.scene;
const wgLoc=v=>U.wg.worldToLocal(v.clone());
const pts=new Map();let pinch=0;
cv.addEventListener('contextmenu',e=>e.preventDefault());
cv.addEventListener('pointerdown',e=>{cv.setPointerCapture(e.pointerId);const p={x:e.clientX,y:e.clientY,x0:e.clientX,y0:e.clientY,b:e.button,sh:e.shiftKey};pts.set(e.pointerId,p);
 if(ST.move&&e.button===0&&!e.shiftKey&&pts.size===1){const k=pick(e);if(k){select(k.u.id);const plane=new THREE.Plane(new THREE.Vector3(0,1,0),-k.h.point.y);drag={u:k.u,plane,p0:wgLoc(k.h.point),pose:{...getPose(k.u)},moved:false};cv.style.cursor='grabbing'}}});
cv.addEventListener('pointermove',e=>{const p=pts.get(e.pointerId);
 if(!p){if(!drag){const k=pick(e);const id=k?k.u.id:null;if(id!==hover){hover=id;cv.style.cursor=id?(ST.move?'grab':'pointer'):'default'}}return}
 const dx=e.clientX-p.x,dy=e.clientY-p.y;p.x=e.clientX;p.y=e.clientY;
 if(drag){ray(e);const w=new THREE.Vector3();if(!rc.ray.intersectPlane(drag.plane,w))return;const l=wgLoc(w),q=step()[0]/1000;
  const nx=snapV(drag.pose.x+l.x-drag.p0.x,q),ny=snapV(drag.pose.y+l.y-drag.p0.y,q);if(Math.hypot(e.clientX-p.x0,e.clientY-p.y0)>3)drag.moved=true;if(drag.moved){setPose(drag.u,{x:nx,y:ny});syncPanel()}return}
 if(pts.size===2){const[a,b]=[...pts.values()],d=Math.hypot(a.x-b.x,a.y-b.y);if(pinch)orb.r=Math.max(0.6,Math.min(20,orb.r*pinch/d));pinch=d}
 else if(p.b===2||p.sh){const rt=new THREE.Vector3().setFromMatrixColumn(cam.matrix,0),up=new THREE.Vector3().setFromMatrixColumn(cam.matrix,1),k=orb.r*0.0014;orb.tg.addScaledVector(rt,-dx*k).addScaledVector(up,dy*k)}
 else{orb.th-=dx*0.007;orb.ph=Math.max(0.001,Math.min(PI/2-0.02,orb.ph-dy*0.007))}applyCam()});
const up=e=>{const p=pts.get(e.pointerId);pts.delete(e.pointerId);pinch=0;
 if(drag){const d=drag;drag=null;cv.style.cursor='grab';if(d.moved){commit(d.u);renderLabels()}return}
 if(p&&e.type==='pointerup'&&p.b===0&&Math.hypot(e.clientX-p.x0,e.clientY-p.y0)<5){const k=pick(e);if(ST.move)select(k?k.u.id:null);else if(k)openUnit(k.u,k.h.object)}};
cv.addEventListener('pointerup',up);cv.addEventListener('pointercancel',up);
cv.addEventListener('dblclick',e=>{if(!ST.move)return;const k=pick(e);if(k)openUnit(k.u,k.h.object)});
cv.addEventListener('wheel',e=>{e.preventDefault();orb.r=Math.max(0.6,Math.min(20,orb.r*Math.exp(e.deltaY*0.001)));applyCam()},{passive:false});
// teclado (modo mover): flechas = X/Y, RePág/AvPág = altura, Q/E = giro; Mayús = ×10
document.addEventListener('keydown',e=>{if(root.hidden||!ST.move||!sel||e.target.closest('input,textarea,select'))return;const m=e.shiftKey?10:1,[ds,da]=step(),s=(ds||1)*m,a=(da||1)*m;
 const K={ArrowRight:['x',s],ArrowLeft:['x',-s],ArrowUp:['y',s],ArrowDown:['y',-s],PageUp:['z',s],PageDown:['z',-s],q:['a',a],Q:['a',a],e:['a',-a],E:['a',-a]}[e.key];
 if(K){e.preventDefault();nudge(K[0],K[1])}else if(e.key==='Escape')select(null)});
/* ---------- barra superior ---------- */
function setMove(v){if(v&&window.SALA&&SALA.on&&!SALA.teacher){SALA.toast('En la sala, la distribución de la célula la pone el profesor.');return}ST.move=v;$('#ovMove').setAttribute('aria-pressed',v);fine.visible=v;if(!v)sel=null;hint();renderPanel();renderLabels();cv.style.cursor='default'}
$('#ovMove').onclick=()=>setMove(!ST.move);
$('#ovSala').onclick=()=>window.SALA&&SALA.panel();
$('#ovSnap').value=ST.snap;$('#ovSnap').onchange=e=>{ST.snap=+e.target.value;save();renderPanel()};
$('#ovFit').onclick=()=>fit(false);$('#ovTop').onclick=()=>fit(true);
$('#ovReset').onclick=e=>{const b=e.currentTarget;if(window.SALA&&SALA.on&&!SALA.teacher){SALA.toast('En la sala, la distribución de la célula la pone el profesor.');return}if(!b.dataset.ok){b.dataset.ok=1;b.textContent=T('Pulsa otra vez para confirmar');setTimeout(()=>{delete b.dataset.ok;b.textContent=T('Restablecer distribución')},4000);return}
 delete b.dataset.ok;b.textContent=T('Restablecer distribución');for(const u of units()){const d=defPose(u);if(d){setPose(u,d);fixSupport(u)}}save();if(window.SALA&&SALA.on&&SALA.teacher)SALA.pubSoon();window.MPS&&MPS.save();boxDirty=true;renderPanel();renderLabels();fit(false)};
$('#ovLang').onchange=e=>{I18N.set(e.target.value)};
window.addEventListener('ur3lang',()=>{$('#ovLang').value=I18N.lang;hint();renderLabels();renderPanel()});
function hint(){$('#ovHint').textContent=T(ST.move?'Arrastra un equipo para moverlo. Selecciónalo para el ajuste fino: números, flechas del teclado (Mayús ×10), RePág/AvPág para la altura y Q/E para girar. Doble clic para programarlo.':'Haz clic en un equipo para abrir su entorno de programación. Arrastra para girar la vista, botón derecho o Mayús para desplazarla y la rueda para acercar.')}
function tr18(){if(I18N.lang!=='es')I18N.walk(root)}
/* ---------- bucle ---------- */
let isOpen=false,lastLb=0;
function bgCol(){R.setClearColor(new THREE.Color(getComputedStyle(document.body).backgroundColor))}
function loop(t){if(!isOpen)return;requestAnimationFrame(loop);const w=cv.clientWidth,h=cv.clientHeight;if(!w||!h)return;
 if(cv.width!==Math.round(w*R.getPixelRatio())||cv.height!==Math.round(h*R.getPixelRatio())){R.setSize(w,h,false);cam.aspect=w/h;cam.updateProjectionMatrix()}
 const u=ST.move&&sel&&uById(sel);if(u){const p=getPose(u);selAx.position.set(p.x,p.y,p.z+0.002);selAx.rotation.set(0,0,p.a);selAx.visible=true;const b=boxes().get(u.id);if(b&&!b.isEmpty()){selBox.box.copy(b);selBox.box.applyMatrix4(new THREE.Matrix4().copy(U.wg.matrixWorld).invert());selBox.visible=true}else selBox.visible=false}else selAx.visible=selBox.visible=false;
 HG.visible=true;R.render(U.scene,cam);HG.visible=false;
 if(t-lastLb>60){lastLb=t;placeLabels()}}
function open(){if(window.CR5&&CR5.isOpen)CR5.close();if(window.MPS&&MPS.isOpen)MPS.close();isOpen=true;root.hidden=false;bgCol();boxDirty=true;renderLabels();renderPanel();hint();
 $('#ovLang').value=I18N.lang;requestAnimationFrame(loop)}
function close(){isOpen=false;root.hidden=true;selAx.visible=selBox.visible=false;if(U.renderRSel)U.renderRSel()}
// al empezar se ve la vista general
applyCam();open();requestAnimationFrame(()=>requestAnimationFrame(()=>fit(false)));
return{open,close,get isOpen(){return isOpen},units,getPose,setPose,fit,select,setMove,unitMach,relabel:()=>{if(isOpen)renderLabels()},
 get cr5(){return{...ST.cr5}},setCr5:o=>{Object.assign(ST.cr5,o);applyCr();save();boxDirty=true},save}})();
if(LAYOUT){window.LAYOUT=LAYOUT;window.UR3SIM.LAYOUT=LAYOUT;if(window.UR3SIM.renderRSel)window.UR3SIM.renderRSel()}
