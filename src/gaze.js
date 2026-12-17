/* ================= Control por mirada (alumnos con movilidad reducida) ================= */
// La webcam sigue la cara con MediaPipe Face Landmarker (se descarga del CDN la primera vez; la imagen se procesa solo en
// el navegador). Tres fuentes: giro de la cabeza (punta de la nariz respecto a los ojos), mirada (iris respecto a los
// párpados) o el puntero del ratón (ratón de cabeza, eye tracker comercial o prueba con ratón).
// Encima de la pantalla se pone un tablero de 3×3 casillas: el centro es la zona de descanso y alrededor están los
// movimientos (jog cartesiano en la característica Vista) y las acciones (modo, pinza, velocidad, bloqueo).
// Una casilla se activa mirándola un tiempo (permanencia) o con un parpadeo largo. El jog sigue mientras se mira la
// casilla y para en cuanto se aparta la mirada, se cierran los ojos, se pierde la cara o se pulsa Esc.
const GAZE=(()=>{
 const U=window.UR3SIM;if(!U)return null;
 const VER='1.4.0',O=window.GAZE_URLS||{},CDN=O.cdn||`https://cdn.jsdelivr.net/npm/@mediapipe/tasks-vision@${VER}`,
  MODEL=O.model||'https://storage.googleapis.com/mediapipe-models/face_landmarker/face_landmarker/float16/1/face_landmarker.task',KEY='ur3sim.gaze';
 const DEF={rob:'sim',url:'ws://127.0.0.1:8780',src:'head',sel:'dwell',dwell:1.2,dz:0.36,smooth:0.5,lvl:0,bl:0.5,cal:{}};
 let C=Object.assign({},DEF);try{Object.assign(C,JSON.parse(localStorage.getItem(KEY)||'{}'))}catch{}if(!C.cal||typeof C.cal!=='object')C.cal={};
 const save=()=>{try{localStorage.setItem(KEY,JSON.stringify(C))}catch{}};
 const SPD=[15,35,70],SPDN=['Lenta','Media','Rápida'];
 // casillas: a = eje del jog (0-2 X/Y/Z, 3-5 RX/RY/RZ en la característica Vista), s = sentido
 const PAGES=[
  {n:'Mover en horizontal',N:{a:1,s:1,l:'Hacia el fondo',r:0},S:{a:1,s:-1,l:'Hacia mí',r:180},W:{a:0,s:-1,l:'Izquierda',r:-90},E:{a:0,s:1,l:'Derecha',r:90}},
  {n:'Subir, bajar y girar',N:{a:2,s:1,l:'Subir',r:0},S:{a:2,s:-1,l:'Bajar',r:180},W:{a:5,s:1,l:'Girar a la izquierda',rot:1},E:{a:5,s:-1,l:'Girar a la derecha',rot:-1}},
  {n:'Inclinar la herramienta',N:{a:3,s:1,l:'Inclinar hacia el fondo',r:0},S:{a:3,s:-1,l:'Inclinar hacia mí',r:180},W:{a:4,s:1,l:'Inclinar a la izquierda',r:-90},E:{a:4,s:-1,l:'Inclinar a la derecha',r:90}}];
 const POS={NW:[0,0],N:[1,0],NE:[2,0],W:[0,1],C:[1,1],E:[2,1],SW:[0,2],S:[1,2],SE:[2,2]};
 const G={open:false,board:false,cam:null,video:null,lm:null,loading:false,raw:null,sm:null,cur:null,face:false,faceT:0,closed:false,closedT:0,
  hov:null,hovT:0,armed:true,jog:null,locked:false,page:0,cal:null,mouse:null,lastVT:-1,raf:0,lastT:0,err:'',prevFrame:null,prevV:null,blinkClick:false,pts:null,firedT:0};
 const $g=id=>document.getElementById(id);
 const esc2=s=>String(s).replace(/[&<>"]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c]));
 /* ---------- estilos y DOM ---------- */
 const css=`
#gzOpen svg{width:22px;height:22px}
.gzp{position:fixed;right:14px;top:86px;width:356px;max-height:calc(100vh - 100px);overflow:auto;z-index:60;background:var(--pan);color:var(--ink);border:1px solid var(--line);border-radius:8px;box-shadow:0 8px 30px #0005;font-size:14px}
.gzp h3{margin:0;padding:10px 12px;background:var(--blue);color:#fff;font-size:16px;display:flex;align-items:center;gap:8px;border-radius:8px 8px 0 0}
.gzp h3 button{margin-left:auto;background:none;border:0;color:#fff;font-size:22px;cursor:pointer;min-width:36px;min-height:36px}
.gzp .gzc{padding:10px 12px;display:flex;flex-direction:column;gap:8px}
.gzp canvas{width:100%;aspect-ratio:4/3;background:#111;border-radius:6px}
.gzp .gzst{font-weight:600}.gzp .gzst.bad{color:var(--bad)}.gzp .gzst.ok{color:var(--ok)}
.gzp .gzb{display:flex;flex-wrap:wrap;gap:6px}.gzp .gzb .btn{flex:1 1 auto;min-height:40px;padding:4px 10px}
.gzp label{display:grid;grid-template-columns:150px 1fr auto;align-items:center;gap:6px}
.gzp label output{min-width:44px;text-align:right;color:var(--mut)}
.gzp select,.gzp input[type=range],.gzp input[type=text]{width:100%}
.gzp .gzset{display:flex;flex-direction:column;gap:8px}
.gzstg{position:fixed;inset:0;z-index:999;background:var(--bg)}
.gzp .gzn{color:var(--mut);font-size:12.5px;line-height:1.4;margin:0}
.gzp.mini{top:auto;bottom:auto;right:auto;left:50%;transform:translate(-50%,-100%);width:auto;max-width:60vw;z-index:1002;opacity:.92}
.gzp.mini h3,.gzp.mini .gzfull{display:none}.gzp.mini .gzc{flex-direction:row;align-items:center;padding:6px 8px}
.gzp.mini canvas{width:84px}.gzp.mini .gzst{max-width:170px;font-size:13px}.gzp.mini .gzb{flex-wrap:nowrap}.gzp.mini .gzb .btn{min-height:34px;padding:2px 8px;font-size:13px}
.gzbd{position:fixed;inset:0;z-index:1000;pointer-events:none;display:grid;font-family:inherit}
.gzbd.lock .gzcell:not(.lk){opacity:.35}
.gzcell{position:relative;margin:5px;border-radius:14px;border:3px solid #4f9bd999;background:#4f9bd91f;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:6px;color:#0d3b63;text-shadow:0 0 6px #fff,0 0 2px #fff;font:700 clamp(15px,2.2vw,26px)/1.15 Archivo,sans-serif;text-align:center;overflow:hidden}
.gzcell svg{width:clamp(40px,7vw,90px);height:clamp(40px,7vw,90px);fill:#2f7fc0;filter:drop-shadow(0 0 3px #fff)}
.gzcell.act{background:#4f9bd90d;border-style:dashed;border-color:#4f9bd966}
.gzcell.ctr{background:transparent;border:2px dashed #8888;color:var(--ink);font-size:clamp(13px,1.4vw,17px);justify-content:flex-start;padding-top:8px}
.gzcell.hov{border-color:#2f7fc0;background:#4f9bd94d}
.gzcell.on{border-color:#18794e;background:#4cc38a55;color:#0b4a2f}.gzcell.on svg{fill:#18794e}
.gzcell.off{filter:grayscale(1);opacity:.45}
.gzcell .gzr{position:absolute;inset:0;border-radius:11px;pointer-events:none;background:conic-gradient(#2f7fc066 var(--p,0%),transparent 0)}
.gzcell small{font-size:.62em;font-weight:600}
.gzbd .gzmsg{font-weight:700;color:#0b4a2f;text-shadow:0 0 4px #fff}.gzbd .gzmsg.bad{color:#c62a2f}
.gzcur{position:fixed;z-index:1001;width:44px;height:44px;margin:-22px 0 0 -22px;border-radius:50%;border:4px solid #f4a10088;background:#f4e04d55;pointer-events:none;transition:opacity .2s}
.gzcal{position:fixed;inset:0;z-index:1003;background:#000c;color:#fff;font:600 22px/1.3 Archivo,sans-serif}
.gzcal .gzdot{position:absolute;width:54px;height:54px;margin:-27px 0 0 -27px;border-radius:50%;background:#f4e04d;box-shadow:0 0 0 8px #f4e04d55;transition:left .4s,top .4s}
.gzcal .gzdot i{position:absolute;inset:18px;border-radius:50%;background:#c62a2f}
.gzcal p{position:absolute;left:0;right:0;top:40%;text-align:center;margin:0;padding:0 20%}
.gzcal button{position:absolute;right:20px;bottom:20px}`;
 function build(){
  const st=document.createElement('style');st.textContent=css;document.head.appendChild(st);
  const eye='<svg class="i" viewBox="0 0 24 24"><path d="M2 12s3.6-7 10-7 10 7 10 7-3.6 7-10 7S2 12 2 12z" fill="none" stroke="currentColor" stroke-width="2"/><circle cx="12" cy="12" r="3.2" fill="currentColor"/></svg>';
  const hx=document.querySelector('.hx');if(hx){const b=document.createElement('button');b.id='gzOpen';b.className='opm';b.title='Control por mirada (webcam)';b.innerHTML=eye+'<span>Mirada</span>';b.onclick=()=>toggle();hx.insertBefore(b,hx.firstChild)}
  const mvb=$g('mvMore');if(mvb){const b=document.createElement('button');b.className='btn';b.id='gzMv';b.innerHTML=eye.replace('class="i"','')+'Mirada';b.onclick=()=>toggle(true);mvb.parentNode.insertBefore(b,mvb)}
  const p=document.createElement('div');p.className='gzp';p.id='gzP';p.hidden=true;p.setAttribute('role','dialog');p.setAttribute('aria-labelledby','gzT');
  p.innerHTML=`<h3><span id="gzT">Control por mirada</span><button id="gzX" aria-label="Cerrar">×</button></h3><div class="gzc">
 <canvas id="gzV" width="320" height="240" aria-label="Imagen de la webcam con los puntos de la cara"></canvas>
 <div class="gzst notr" id="gzSt" role="status">Cámara apagada</div>
 <div class="gzb"><button class="btn pri" id="gzCam">Activar cámara</button><button class="btn gzfull" id="gzCal">Calibrar</button><button class="btn" id="gzCtr" title="Toma la posición actual como centro">Recentrar</button><button class="btn pri gzfull" id="gzGo">Empezar a mover</button><button class="btn dan" id="gzEnd" hidden>Salir (Esc)</button><button class="btn" id="gzSet" hidden>Ajustes</button></div>
 <div class="gzfull gzset">
 <label><span>Seguimiento</span><select id="gzSrc"><option value="head">Giro de la cabeza (recomendado)</option><option value="eyes">Movimiento de los ojos</option><option value="mouse">Puntero (ratón de cabeza, eye tracker o ratón)</option></select><span></span></label>
 <label><span>Robot</span><select id="gzRb"><option value="sim">Simulador</option><option value="real">UR3 real o URSim (puente)</option></select><span></span></label>
 <div id="gzRr" class="gzset" hidden><label><span>Dirección del puente</span><input type="text" id="gzUrl" spellcheck="false"><span></span></label><div class="gzst notr" id="gzRs"></div><div class="gzb"><button class="btn" id="gzRun">Enviar el programa al robot (solo modo Remoto)</button></div>
 <p class="gzn">Descarga y abre en este ordenador el <a href="https://github.com/asiersoto-wq/simulador-ur3/releases/download/mirada-latest/PuenteMirada.exe" target="_blank" rel="noopener">Puente de mirada (PuenteMirada.exe)</a>, escribe la IP del robot y pulsa «Iniciar puente»; no necesita Python. El robot real se ve en la vista 3D; las direcciones son las de la vista, así que gírala para que coincida con lo que ve el alumno. La velocidad la limita también el puente.</p></div>
 <label><span>Seleccionar con</span><select id="gzSel"><option value="dwell">Mirada fija (permanencia)</option><option value="blink">Parpadeo largo</option></select><span></span></label>
 <label><span>Tiempo de permanencia</span><input type="range" id="gzDw" min="0.4" max="3" step="0.1"><output id="gzDwO"></output></label>
 <label><span>Zona de descanso</span><input type="range" id="gzDz" min="0.2" max="0.5" step="0.02"><output id="gzDzO"></output></label>
 <label><span>Suavizado</span><input type="range" id="gzSm" min="0" max="0.9" step="0.05"><output id="gzSmO"></output></label>
 <label><span>Ojos cerrados a partir de</span><input type="range" id="gzBl" min="0.25" max="0.8" step="0.05"><output id="gzBlO"></output></label>
 <label><span>Velocidad</span><select id="gzLv">${SPDN.map((n,i)=>`<option value="${i}">${n} · ${SPD[i]} mm/s</option>`).join('')}</select><span></span></label>
 <p class="gzn">Cómo se usa: activa la cámara, calibra mirando los cinco puntos y pulsa «Empezar a mover». Mira una flecha durante el tiempo de permanencia (o haz un parpadeo largo) y el robot se mueve mientras la sigas mirando; mira al centro para descansar. Las esquinas cambian el modo, abren o cierran la pinza, cambian la velocidad y bloquean el tablero.</p>
 <p class="gzn">Seguridad: el robot para si apartas la mirada de la flecha, cierras los ojos, la cámara deja de ver la cara o se pulsa Esc. Con el robot real la parada de emergencia física sigue siendo obligatoria y alguien debe vigilar.</p>
 <p class="gzn">Privacidad: la imagen de la cámara se procesa solo en este ordenador y no se envía a ningún sitio. La primera vez se descarga el modelo de seguimiento de la cara (unos 4 MB).</p></div></div>`;
  document.body.appendChild(p);
  const bd=document.createElement('div');bd.className='gzbd notr';bd.id='gzB';bd.hidden=true;bd.setAttribute('aria-hidden','true');document.body.appendChild(bd);
  const cu=document.createElement('div');cu.className='gzcur';cu.id='gzCur';cu.hidden=true;document.body.appendChild(cu);
  const cl=document.createElement('div');cl.className='gzcal';cl.id='gzK';cl.hidden=true;cl.innerHTML='<div class="gzdot" id="gzKd"><i></i></div><p id="gzKt" class="notr"></p><button class="btn" id="gzKx">Cancelar</button>';document.body.appendChild(cl);
  $g('gzX').onclick=()=>toggle(false);$g('gzCam').onclick=()=>G.cam||C.src==='mouse'?stopCam():startCam();$g('gzCal').onclick=()=>startCal();$g('gzCtr').onclick=()=>recenter();
  $g('gzGo').onclick=()=>showBoard(true);$g('gzEnd').onclick=()=>showBoard(false);$g('gzSet').onclick=()=>showBoard(false);$g('gzKx').onclick=()=>endCal(false);
  const bind=(id,k,num,fmt)=>{const e=$g(id),o=$g(id+'O');e.value=C[k];const up=()=>{if(o)o.textContent=fmt(C[k])};up();e.onchange=e.oninput=()=>{C[k]=num?+e.value:e.value;up();save();if(k==='dz'&&G.board)renderBoard();if(k==='src')srcChanged();if(k==='rob'){stopJog();rbClose();rbUi();rbTick();if(G.board)renderBoard()}}};
  bind('gzSrc','src',0,()=>'');bind('gzSel','sel',0,()=>'');bind('gzDw','dwell',1,v=>v.toFixed(1)+' s');bind('gzDz','dz',1,v=>Math.round(v*100)+' %');
  bind('gzSm','smooth',1,v=>Math.round(v*100)+' %');bind('gzBl','bl',1,v=>Math.round(v*100)+' %');bind('gzLv','lvl',1,()=>'');bind('gzRb','rob',0,()=>'');const ur=$g('gzUrl');ur.value=C.url;ur.onchange=()=>{C.url=ur.value.trim();save();rbClose();rbTick()};$g('gzRun').onclick=()=>rbSend({t:'arrancar'});rbUi();
  addEventListener('pointermove',e=>{G.mouse=[e.clientX/innerWidth,e.clientY/innerHeight]},{passive:true});
  addEventListener('keydown',e=>{if(e.key==='Escape'&&(G.board||G.cal)){stopJog();if(G.cal)endCal(false);else showBoard(false);e.preventDefault()}},true);
  document.addEventListener('visibilitychange',()=>{if(document.hidden)stopJog()});
  addEventListener('blur',()=>{if(C.src==='mouse')stopJog()})}
 /* ---------- cámara y modelo ---------- */
 let stLast='';const flash=(t,c)=>{G.msgT=performance.now();stLast='';status(t,c)};function status(t,c){const e=$g('gzSt');if(!e)return;const k=t+'|'+(c||'')+I18N.lang;if(k===stLast)return;stLast=k;e.textContent=tr(t);e.className='gzst notr'+(c?' '+c:'')}
 async function loadModel(){if(G.lm||G.loading)return G.lm;G.loading=true;status('Descargando el modelo de seguimiento de la cara…');
  try{const v=await import(CDN+'/vision_bundle.mjs'),fs=await v.FilesetResolver.forVisionTasks(CDN+'/wasm');
   const mk=d=>v.FaceLandmarker.createFromOptions(fs,{baseOptions:{modelAssetPath:MODEL,delegate:d},runningMode:'VIDEO',numFaces:1,outputFaceBlendshapes:true});
   try{G.lm=await mk('GPU')}catch(e){G.lm=await mk('CPU')}}
  catch(e){G.err='No se ha podido cargar el seguimiento de la cara (hace falta internet la primera vez): '+(e&&e.message||e)}finally{G.loading=false}return G.lm}
 async function startCam(){if(C.src==='mouse'){G.err='';status('Puntero activo: mueve el ratón (o tu ratón de cabeza / eye tracker)','ok');camBtns();loop0();return}
  G.err='';if(!navigator.mediaDevices||!navigator.mediaDevices.getUserMedia){G.err='Este navegador no da acceso a la cámara aquí. Abre el simulador desde GitHub Pages (https) o el index.html descargado.';status(G.err,'bad');return}
  status('Pidiendo permiso para usar la cámara…');
  try{G.cam=await navigator.mediaDevices.getUserMedia({video:{width:{ideal:640},height:{ideal:480},facingMode:'user'},audio:false})}
  catch(e){G.cam=null;G.err=e&&e.name==='NotAllowedError'?'Permiso de cámara denegado. Permite la cámara en el candado de la barra de direcciones y vuelve a intentarlo.':e&&e.name==='NotFoundError'?'No se encuentra ninguna cámara.':'No se puede abrir la cámara: '+(e&&e.message||e)+'. Dentro de Claude no funciona: abre la página de GitHub Pages.';status(G.err,'bad');camBtns();return}
  if(!G.video){G.video=document.createElement('video');G.video.muted=true;G.video.playsInline=true}G.video.srcObject=G.cam;try{await G.video.play()}catch{}
  camBtns();await loadModel();if(G.err){status(G.err,'bad');return}G.sm=null;G.autoC=!C.cal[C.src];G.autoT=performance.now();loop0()}
 function stopCam(){stopJog();if(G.cam){G.cam.getTracks().forEach(t=>t.stop());G.cam=null}G.face=false;G.cur=null;if(G.board)showBoard(false);cancelAnimationFrame(G.raf);G.raf=0;status('Cámara apagada');camBtns();drawPrev()}
 function camBtns(){const b=$g('gzCam');if(!b)return;const on=!!G.cam||C.src==='mouse'&&!!G.raf;b.textContent=C.src==='mouse'?(on?'Desactivar puntero':'Activar puntero'):on?'Apagar cámara':'Activar cámara';b.classList.toggle('pri',!on);
  $g('gzCal').disabled=!G.cam;$g('gzCtr').disabled=!G.cam;$g('gzGo').disabled=!on}
 function srcChanged(){stopJog();if(C.src==='mouse'){if(G.cam){G.cam.getTracks().forEach(t=>t.stop());G.cam=null}G.raf||loop0();status('Puntero activo: mueve el ratón (o tu ratón de cabeza / eye tracker)','ok')}else if(!G.cam){cancelAnimationFrame(G.raf);G.raf=0;status('Cámara apagada')}G.sm=null;G.ctr=null;G.autoC=!C.cal[C.src];G.autoT=performance.now();camBtns()}
 function loop0(){cancelAnimationFrame(G.raf);G.lastT=performance.now();G.raf=requestAnimationFrame(loop)}
 /* ---------- señales ---------- */
 const P=(l,i)=>l[i];
 function headRaw(l){const a=P(l,33),b=P(l,263),n=P(l,1),mx=(a.x+b.x)/2,my=(a.y+b.y)/2,d=Math.hypot(b.x-a.x,b.y-a.y)||1e-3;return[(n.x-mx)/d,(n.y-my)/d]}
 function eyesRaw(l,bs){
  const one=(c1,c2,top,bot,ir)=>{const A=P(l,c1),B=P(l,c2),I=P(l,ir),[L,R]=A.x<B.x?[A,B]:[B,A],ex=R.x-L.x,ey=R.y-L.y,w2=ex*ex+ey*ey||1e-6,w=Math.sqrt(w2);
   const t=((I.x-L.x)*ex+(I.y-L.y)*ey)/w2,T=P(l,top),Bo=P(l,bot),mid=(T.y+Bo.y)/2;return[t,(I.y-mid)/w]};
  const r=one(33,133,159,145,468),q=one(362,263,386,374,473);let y=(r[1]+q[1])/2;
  if(bs){const g=k=>bs[k]||0;y+=((g('eyeLookDownLeft')+g('eyeLookDownRight'))-(g('eyeLookUpLeft')+g('eyeLookUpRight')))*0.06}
  return[(r[0]+q[0])/2,y]}
 // ganancias por defecto (sin calibrar): desplazamiento de la señal que lleva el cursor al borde
 const DGAIN={head:[-0.16,0.14],eyes:[-0.07,0.05]};
 function map(raw){if(C.src==='mouse')return G.mouse?[Math.min(1,Math.max(0,G.mouse[0])),Math.min(1,Math.max(0,G.mouse[1]))]:null;
  const k=C.cal[C.src],out=[0,0];
  for(let i=0;i<2;i++){let v;const x=raw[i];
   if(k){const c=k.c[i],lo=k.lo[i],hi=k.hi[i];v=(x-c)*(hi-c)>=0?0.8*(x-c)/(hi-c||1e-6):-0.8*(x-c)/(lo-c||1e-6)}
   else{const c=G.ctr?G.ctr[i]:raw[i];v=(x-c)/DGAIN[C.src][i]}
   out[i]=Math.min(1,Math.max(0,0.5+0.5*v))}
  return out}
 function onResult(res,now){const l=res&&res.faceLandmarks&&res.faceLandmarks[0];
  if(!l){if(G.face)G.faceT=now;G.face=false;G.pts=null;return}
  if(!G.face)G.faceT=now;G.face=true;G.pts=l;
  const bs={};const cat=res.faceBlendshapes&&res.faceBlendshapes[0];if(cat)for(const c of cat.categories)bs[c.categoryName]=c.score;
  const cl=(bs.eyeBlinkLeft||0)>C.bl&&(bs.eyeBlinkRight||0)>C.bl;
  if(cl&&!G.closed){G.closed=true;G.closedT=now}else if(!cl&&G.closed){G.closed=false;const d=(now-G.closedT)/1000;if(d>=0.35&&d<=2)G.blinkClick=true}
  if(G.closed)return;// con los ojos cerrados la posición se congela
  const raw=C.src==='head'?headRaw(l):eyesRaw(l,bs);
  if(!G.sm)G.sm=raw.slice();else{const k=1-C.smooth*0.92;G.sm[0]+=(raw[0]-G.sm[0])*k;G.sm[1]+=(raw[1]-G.sm[1])*k}
  G.raw=raw;if(G.autoC&&now-G.autoT>1500){G.ctr=G.sm.slice();G.autoC=false}}
 /* ---------- bucle ---------- */
 function loop(now){G.raf=requestAnimationFrame(loop);const dt=Math.min(0.1,(now-G.lastT)/1000);G.lastT=now;
  if(C.src==='mouse'){G.face=true;G.closed=false}
  else if(G.cam&&G.lm&&G.video&&G.video.readyState>=2&&G.video.currentTime!==G.lastVT){G.lastVT=G.video.currentTime;try{onResult(G.lm.detectForVideo(G.video,now),now)}catch(e){G.err=String(e.message||e)}}
  G.cur=C.src==='mouse'?map():G.sm&&G.face?map(G.sm):null;
  if(!G.cal&&!G.board&&!(now-(G.msgT||0)<5000)){if(C.src!=='mouse'&&G.cam&&G.lm)status(!G.face?'No se ve ninguna cara: colócate delante de la cámara':G.closed?'Cara detectada · ojos cerrados':C.cal[C.src]?'Cara detectada · calibrado':'Cara detectada · sin calibrar (usa «Calibrar»)',G.face?'ok':'bad')}
  if(G.cal)calTick(now);else if(G.board)boardTick(now,dt);
  if(!$g('gzP').hidden)drawPrev();G.blinkClick=false}
 function drawPrev(){const cv=$g('gzV');if(!cv)return;const x=cv.getContext('2d'),W=cv.width,H=cv.height;x.fillStyle='#111';x.fillRect(0,0,W,H);
  if(G.cam&&G.video&&G.video.readyState>=2){x.save();x.translate(W,0);x.scale(-1,1);x.drawImage(G.video,0,0,W,H);
   if(G.pts){x.fillStyle=G.closed?'#ff6b6b':'#4cc38a';for(const i of[33,133,362,263,159,145,386,374,1])x.fillRect(G.pts[i].x*W-2,G.pts[i].y*H-2,4,4);
    if(G.pts.length>473){x.fillStyle='#f4e04d';for(const i of[468,473]){x.beginPath();x.arc(G.pts[i].x*W,G.pts[i].y*H,3.5,0,7);x.fill()}}}x.restore()}
  // mini mapa del cursor
  const c=G.cur;x.strokeStyle='#fff8';x.lineWidth=1;const mw=W*0.3,mh=H*0.3,mx=W-mw-6,my=H-mh-6;x.strokeRect(mx,my,mw,mh);
  const a=(1-C.dz)/2;x.strokeRect(mx+mw*a,my+mh*a,mw*C.dz,mh*C.dz);if(c){x.fillStyle='#f4e04d';x.beginPath();x.arc(mx+c[0]*mw,my+c[1]*mh,4,0,7);x.fill()}
  if(C.src==='mouse'){x.fillStyle='#fff';x.font='14px sans-serif';x.fillText(tr('Puntero'),10,22)}}
 /* ---------- calibración ---------- */
 const CALP=[['c',0.5,0.5,'Mira el punto del centro'],['l',0.1,0.5,'Mira el punto de la izquierda'],['r',0.9,0.5,'Mira el punto de la derecha'],['u',0.5,0.1,'Mira el punto de arriba'],['d',0.5,0.9,'Mira el punto de abajo'],['c2',0.5,0.5,'Vuelve a mirar el centro']];
 function startCal(){if(!G.cam||!G.lm){flash('Primero activa la cámara','bad');return}stopJog();G.cal={i:0,t0:performance.now(),s:[],res:{}};$g('gzK').hidden=false;calShow()}
 function calShow(){const p=CALP[G.cal.i],d=$g('gzKd');d.style.left=p[1]*innerWidth+'px';d.style.top=p[2]*innerHeight+'px';
  $g('gzKt').textContent=tr(p[3])+(C.src==='head'?' '+tr('(gira la cabeza hacia él)'):' '+tr('(solo con los ojos, sin mover la cabeza)'));$g('gzKt').style.top=p[2]<0.3?'60%':'30%'}
 const med=a=>{const s=a.slice().sort((x,y)=>x-y);return s[s.length>>1]};
 function calTick(now){const k=G.cal,el=now-k.t0;if(!G.face||G.closed){k.t0=now-Math.min(el,800);k.s=[];return}
  if(el>900&&G.raw)k.s.push(G.raw.slice());
  if(el>2300&&k.s.length>=8){k.res[CALP[k.i][0]]=[med(k.s.map(v=>v[0])),med(k.s.map(v=>v[1]))];k.i++;k.s=[];k.t0=now;if(k.i>=CALP.length)endCal(true);else calShow()}}
 function endCal(ok){const k=G.cal;G.cal=null;$g('gzK').hidden=true;if(!ok){flash('Calibración cancelada');return}
  const r=k.res,c=[(r.c[0]+r.c2[0])/2,(r.c[1]+r.c2[1])/2],lo=[r.l[0],r.u[1]],hi=[r.r[0],r.d[1]],min=C.src==='head'?[0.03,0.025]:[0.012,0.008];
  const bad=[0,1].some(i=>(lo[i]-c[i])*(hi[i]-c[i])>=0||Math.abs(hi[i]-lo[i])<min[i]);
  if(bad){flash(C.src==='head'?'Calibración no válida: repítela girando un poco más la cabeza hacia cada punto':'Calibración no válida: repítela moviendo un poco más los ojos hacia cada punto','bad');return}
  C.cal[C.src]={c,lo,hi};save();G.sm=null;flash('Calibración guardada','ok')}
 function recenter(){if(C.src==='mouse'||!G.sm)return;const k=C.cal[C.src];if(k){const d=[G.sm[0]-k.c[0],G.sm[1]-k.c[1]];k.c=G.sm.slice();k.lo=k.lo.map((v,i)=>v+d[i]);k.hi=k.hi.map((v,i)=>v+d[i]);save()}else G.ctr=G.sm.slice();if(!G.board)flash('Centro tomado de la posición actual','ok')}
/* ---------- robot real a través del puente (robot/puente_mirada.py) ---------- */
 const RB={ws:null,conn:false,robot:false,rtde:true,q:null,msg:'',sent:0,grip:false,retry:0};
 function rbSend(m){if(RB.ws&&RB.ws.readyState===1)try{RB.ws.send(JSON.stringify(m))}catch{}}
 function rbClose(){if(RB.ws){RB.ws.onclose=null;try{RB.ws.close()}catch{}}RB.ws=null;RB.conn=RB.robot=false;RB.q=null;rbUi()}
 function rbTick(){if(C.rob!=='real'||RB.ws||$g('gzP').hidden)return;let ws;try{ws=new WebSocket(C.url)}catch(e){RB.msg='Dirección no válida';rbUi();return}RB.ws=ws;
  ws.onopen=()=>{RB.conn=true;rbSend({t:'hola',app:'simulador-ur3-mirada'});rbUi()};
  ws.onclose=()=>{RB.ws=null;RB.conn=RB.robot=false;RB.q=null;stopJog();rbUi()};
  ws.onmessage=e=>{let m;try{m=JSON.parse(e.data)}catch{return}if(m.t!=='estado')return;const was=RB.robot,wr=RB.rtde;RB.robot=!!m.robot;RB.rtde=m.rtde!==false;RB.msg=String(m.msg||'');
   if(Array.isArray(m.q)&&m.q.length===6&&m.q.every(Number.isFinite)&&C.rob==='real'){RB.q=m.q;U.ui();if(!U.mo&&!U.S.running)U.setQ(m.q,false)}if(was!==RB.robot||wr!==RB.rtde)rbUi()}}
 function rbUi(){const r=$g('gzRr');if(!r)return;r.hidden=C.rob!=='real';const t=!RB.conn?'Sin conexión con el Puente de mirada (PuenteMirada.exe)':RB.robot?'Puente conectado · robot real conectado':!RB.rtde?'Puente conectado · no llega al robot: revisa su IP en el puente':'Puente conectado · esperando al programa del robot: pulsa Play en el robot';
  const e=$g('gzRs');e.textContent=tr(t);e.className='gzst notr '+(RB.robot?'ok':'bad');$g('gzRun').disabled=!RB.conn||RB.robot}
 setInterval(()=>{if(C.rob==='real'&&!RB.ws)rbTick()},2000);
 function rbVel(j){const k=j.a%3,d=U.viewAx()[k],sp=SPD[C.lvl];const v=[0,0,0,0,0,0];
  if(j.a<3)for(let i=0;i<3;i++)v[i]=d[i]*j.s*sp/1000;else{const w=sp*0.6*Math.PI/180;for(let i=0;i<3;i++)v[3+i]=d[i]*j.s*w}return v}
 /* ---------- tablero ---------- */
 function cells(){const pg=PAGES[G.page],sp=SPD[C.lvl];return{
  NW:{k:'act',f:'page',l:'Cambiar modo',sub:PAGES[(G.page+1)%PAGES.length].n,ic:'M4 7h13l-3-3M20 17H7l3 3'},
  N:Object.assign({k:'jog'},pg.N),S:Object.assign({k:'jog'},pg.S),W:Object.assign({k:'jog'},pg.W),E:Object.assign({k:'jog'},pg.E),
  NE:{k:'act',f:'grip',l:gripClosed()?'Abrir pinza':'Cerrar pinza',ic:gripClosed()?'M7 4v16M17 4v16M3 12h4M17 12h4':'M10 4v16M14 4v16M3 12h7M14 12h7'},
  SW:{k:'act',f:'spd',l:'Velocidad',sub:SPDN[C.lvl]+' · '+sp+' mm/s',ic:'M4 18a8 8 0 1116 0M12 18l4-6'},
  SE:{k:'act',f:'lock',l:G.locked?'Desbloquear':'Bloquear tablero',ic:G.locked?'M7 11V7a5 5 0 019-3M5 11h14v10H5z':'M7 11V7a5 5 0 0110 0v4M5 11h14v10H5z'},C:{k:'ctr'}}}
 const gripClosed=()=>C.rob==='real'?RB.grip:U.S.gw<0.084;
 const arrow=r=>`<svg viewBox="0 0 24 24" style="transform:rotate(${r}deg)"><path d="M12 3l8 9h-5v9H9v-9H4z"/></svg>`,rotIc=s=>`<svg viewBox="0 0 24 24" style="transform:scaleX(${s>0?-1:1})"><path d="M12 4a8 8 0 108 8h-3a5 5 0 11-5-5v3l5-4.5L12 1z"/></svg>`,
  lineIc=d=>`<svg viewBox="0 0 24 24"><path d="${d}" fill="none" stroke="#2f7fc0" stroke-width="2.4" stroke-linecap="round" stroke-linejoin="round"/></svg>`;
 let CEL={};
 function renderBoard(){const b=$g('gzB'),a=(1-C.dz)/2;b.style.gridTemplateColumns=b.style.gridTemplateRows=`${a}fr ${C.dz}fr ${a}fr`;CEL=cells();
  b.innerHTML=Object.keys(POS).map(id=>{const c=CEL[id],[x,y]=POS[id];const st=`grid-column:${x+1};grid-row:${y+1}`;
   if(c.k==='ctr')return`<div class="gzcell ctr" data-c="C" style="${st}"><div>${esc2(tr('Zona de descanso'))}</div><div><b id="gzPg">${esc2(tr(PAGES[G.page].n))}</b></div><div id="gzWarn" class="gzmsg"></div></div>`;
   const ic=c.k==='jog'?(c.rot?rotIc(c.rot):arrow(c.r)):lineIc(c.ic);
   return`<div class="gzcell ${c.k}${id==='SE'?' lk':''}" data-c="${id}" style="${st}"><div class="gzr"></div>${ic}<div>${esc2(tr(c.l))}</div>${c.sub?`<small>${esc2(tr(c.sub))}</small>`:''}</div>`}).join('');
  b.classList.toggle('lock',G.locked);const pn=$g('gzP');pn.style.top=G.board?`calc(${(a+C.dz)*100}% - 12px)`:''}
 function showBoard(on){if(on){if(!G.cam&&C.src!=='mouse'){flash('Primero activa la cámara','bad');return}
   if(window.LAYOUT&&LAYOUT.isOpen)LAYOUT.close();if(window.CR5&&CR5.isOpen)CR5.close();if(window.MPS&&MPS.isOpen)MPS.close();
   const st=$g('stage');if(st&&!G.stPar){G.stPar=st.parentElement;G.stHid=st.hidden;let h=$g('gzStage');if(!h){h=document.createElement('div');h.id='gzStage';h.className='gzstg';document.body.appendChild(h)}h.hidden=false;h.appendChild(st);st.hidden=false}
   G.board=true;G.locked=false;G.hov=null;G.armed=false;renderBoard();$g('gzB').hidden=false;$g('gzCur').hidden=false;$g('gzP').classList.add('mini');
   $g('gzEnd').hidden=false;$g('gzSet').hidden=false;$g('gzCam').hidden=true;U.log('Control por mirada: tablero activado')}
  else{stopJog();G.board=false;$g('gzP').style.top='';const st=$g('stage');if(st&&G.stPar){G.stPar.appendChild(st);st.hidden=G.stHid;G.stPar=null;$g('gzStage').hidden=true}$g('gzB').hidden=true;$g('gzCur').hidden=true;$g('gzP').classList.remove('mini');$g('gzEnd').hidden=true;$g('gzSet').hidden=true;$g('gzCam').hidden=false}}
 function robotBlock(){if(C.rob==='real'){return!RB.conn?'Sin conexión con el Puente de mirada (PuenteMirada.exe)':!RB.robot?'El robot real no está conectado al puente: arranca su programa':''}if(window.LAYOUT&&LAYOUT.isOpen||window.CR5&&CR5.isOpen||window.MPS&&MPS.isOpen)return'Abre el entorno del UR3';
  U.ui();if(U.S.estop)return'Parada de emergencia activa';if(U.S.sgStop)return'Parada de protección activa';
  if(!U.S.power)return'El robot está apagado: enciéndelo e inícialo (botón rojo de abajo a la izquierda)';if(U.S.running)return'Hay un programa en ejecución';return''}
 function hit(c){if(!c)return null;const a=(1-C.dz)/2,col=v=>v<a?0:v<a+C.dz?1:2,x=col(c[0]),y=col(c[1]);return Object.keys(POS).find(k=>POS[k][0]===x&&POS[k][1]===y)}
 function startJog(id){const c=CEL[id];if(C.rob==='real'){G.jog={id,a:c.a,s:c.s,real:true};RB.sent=0;return}U.ui();if(U.mo)return;G.jog={id,a:c.a,s:c.s,frame:U.S.frame,v:U.S.jogV};U.S.frame='view';U.S.jogV=SPD[C.lvl];U.S.err='';U.S.jog={a:c.a,s:c.s,dl:performance.now()+300}}
 function stopJog(){if(!G.jog)return;const j=G.jog;G.jog=null;if(j.real){rbSend({t:'stop'});return}U.ui();U.S.jog=null;U.S.frame=j.frame;U.S.jogV=j.v}
 function fire(id){const c=CEL[id];G.firedT=performance.now();
  if(c.k==='jog'){startJog(id);return}
  if(c.f==='lock'){G.locked=!G.locked;stopJog();renderBoard();return}
  if(G.locked)return;
  if(c.f==='page'){G.page=(G.page+1)%PAGES.length;renderBoard()}
  else if(c.f==='spd'){C.lvl=(C.lvl+1)%SPD.length;save();const s=$g('gzLv');if(s)s.value=C.lvl;renderBoard()}
  else if(c.f==='grip'&&C.rob==='real'){RB.grip=!RB.grip;rbSend({t:'pinza',cerrar:RB.grip});renderBoard()}
  else if(c.f==='grip'){U.ui();if(!U.mo){const cl=!gripClosed();Promise.resolve(U.manual(()=>U.gripper(cl))).then(()=>{if(G.board)renderBoard()})}}}
 function boardTick(now,dt){const cur=G.cur,cu=$g('gzCur'),b=$g('gzB');
  if(cur){cu.style.left=cur[0]*innerWidth+'px';cu.style.top=cur[1]*innerHeight+'px';cu.style.opacity=G.closed?0.3:1}else cu.style.opacity=0;
  const block=robotBlock(),lost=!G.face&&now-G.faceT>250,shut=G.closed&&now-G.closedT>250;
  let id=lost?null:hit(cur);
  // histéresis: se sigue en la casilla actual hasta salir de ella un 3 %
  if(G.hov&&id!==G.hov&&cur&&!lost){const a=(1-C.dz)/2,ed=[0,a,a+C.dz,1],[cx,cy]=POS[G.hov],m=0.03;if(cur[0]>ed[cx]-m&&cur[0]<ed[cx+1]+m&&cur[1]>ed[cy]-m&&cur[1]<ed[cy+1]+m)id=G.hov}
  if(id!==G.hov){G.hov=id;G.hovT=now;G.armed=true;if(G.jog&&G.jog.id!==id)stopJog()}
  if(shut||lost){if(G.jog)stopJog();G.hovT=now}
  if(G.jog&&G.jog.real){if(block)stopJog();else if(now-RB.sent>50){RB.sent=now;rbSend({t:'vel',v:rbVel(G.jog)})}}
  else if(G.jog){U.ui();if(block||!U.S.jog||U.mo){stopJog();G.armed=false}else U.S.jog={a:G.jog.a,s:G.jog.s,dl:now+300}}
  const c=id&&CEL[id],usable=c&&c.k!=='ctr'&&(!G.locked||id==='SE')&&(!block||c.k==='act'&&(c.f!=='grip'||C.rob==='real'&&RB.conn));
  let prog=0;
  if(usable&&G.armed&&!G.jog&&!shut&&!lost){
   if(C.sel==='dwell'||C.src==='mouse'){prog=Math.min(1,(now-G.hovT)/1000/C.dwell);if(prog>=1){G.armed=false;fire(id)}}
   else if(G.blinkClick){G.armed=false;fire(id)}}
  // dibujo
  for(const e of b.children){const k=e.dataset.c;e.classList.toggle('hov',k===id&&k!=='C');e.classList.toggle('on',!!G.jog&&G.jog.id===k||k===id&&now-G.firedT<350&&CEL[k].k==='act');
   const cc=CEL[k];e.classList.toggle('off',!!block&&cc.k==='jog'||G.locked&&k!=='SE'&&k!=='C');const r=e.firstElementChild;if(r&&r.classList.contains('gzr'))r.style.setProperty('--p',(k===id?prog*100:0)+'%')}
  const w=$g('gzWarn');if(w){w.classList.toggle('bad',!!(block||lost||G.jog&&U.S.warn));const m=block?tr(block):lost?tr('No se ve la cara'):G.locked?tr('Tablero bloqueado: mira el candado para desbloquear'):G.jog&&U.S.warn?tr(U.S.warn):G.jog?tr('Moviendo…'):C.sel==='blink'&&C.src!=='mouse'?tr('Mira una flecha y haz un parpadeo largo'):'';if(w.textContent!==m)w.textContent=m}
  const pg=$g('gzPg');if(pg){const t=tr(PAGES[G.page].n)+' · '+SPD[C.lvl]+' mm/s';if(pg.textContent!==t)pg.textContent=t}
  if(!lost&&!G.jog&&c&&c.k==='act'&&c.f==='grip'){const want=gripClosed()?'Abrir pinza':'Cerrar pinza';if(CEL.NE.l!==want)renderBoard()}
  status(lost?'No se ve la cara':G.jog?'Moviendo: '+CEL[G.jog.id].l:'Tablero activo',lost?'bad':'ok')}
 function toggle(on){if(on==null)on=$g('gzP').hidden;if(on){$g('gzP').hidden=false;camBtns();setTimeout(rbTick,0);if(G.cam||C.src==='mouse')G.raf||loop0();drawPrev()}
  else{showBoard(false);if(G.cal)endCal(false);$g('gzP').hidden=true;stopCam()}}
 build();camBtns();addEventListener('ur3lang',()=>{if(G.board)renderBoard()});
 return{toggle,showBoard,get state(){return G},get cfg(){return C},_fire:fire,_result:onResult}})();
