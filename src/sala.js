/* ================= sala (v35): varios alumnos a la vez en la misma célula ================= */
// El profesor abre la Sala del simulador (sala/SalaSimulador.exe) en un PC del aula. Cada alumno entra con ?sala=IP:PUERTO,
// reserva una o varias máquinas (brazos UR3, CR5, estaciones Festo MPS) y la sala las bloquea para los demás.
// Cada máquina la simula el navegador de quien la tiene reservada (con su TIA Portal/PLCSIM por el Puente PLCSIM);
// los demás reciben su estado ~20 veces por segundo y la dibujan. Las que no tiene nadie las simula el anfitrión
// (el profesor, o si no hay profesor el primero que entró). Las piezas pasan de una máquina a otra con mensajes
// give/take a quien simula la máquina de destino. Acopladores PN/PN virtuales: los bytes %QB del PLC de una máquina
// llegan a los %IB del PLC de la otra (por el puerto 8770 del Puente PLCSIM, como una estación más).
const SALA=(()=>{
const U=window.UR3SIM;if(!U||!U.scene)return null;
const $=s=>document.querySelector(s),T=s=>typeof I18N!=='undefined'?I18N.tr(s):s;
const esc=s=>String(s??'').replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const RAW=window.SALA_RAW||{get:k=>{try{return localStorage.getItem(k)}catch{return null}},set:(k,v)=>{try{localStorage.setItem(k,v)}catch{}}};
const ADDR=window.SALA_ADDR||'';
const ss=(k,v)=>{try{if(v===undefined)return sessionStorage.getItem(k);sessionStorage.setItem(k,v)}catch{return null}};
let token=ss('ur3sim.sala.token');if(!token){token='t'+Math.random().toString(36).slice(2,10)+Date.now().toString(36);ss('ur3sim.sala.token',token)}
const ST={on:!!ADDR,ws:null,ok:false,me:0,host:0,teacher:false,maq:{},clients:[],links:[],world:null,ready:false,txt:'',tRe:0,tries:0,
 last:{},lastT:{},plcQ:{},peer:{},pnLast:{},pnT:{},mineKey:'',name:RAW.get('ur3sim.sala.nombre')||'',key:ss('ur3sim.sala.clave')||''};
let pncfg={};try{pncfg=JSON.parse(RAW.get('ur3sim.sala.pn')||'{}')||{}}catch{}
const savePn=()=>RAW.set('ur3sim.sala.pn',JSON.stringify(pncfg));

/* ---------- quién simula qué ---------- */
function mine(m){if(!ST.on)return true;if(!ST.ready)return false;const o=ST.maq[m];return!!o&&o.sim===ST.me}
function owns(m){if(!ST.on)return true;const o=ST.maq[m];return!!o&&o.owner===ST.me}
function canOpen(m){return!ST.on||(ST.ok&&ST.ready&&(ST.teacher||owns(m)))}
const mname=m=>ST.maq[m]?T(ST.maq[m].name):m;
function who(m){const o=ST.maq[m];if(!o)return'';if(o.owner===ST.me)return T('tuya');if(o.owner)return o.oname+(o.away?' ('+T('desconectado')+')':'');if(o.away)return o.oname;return T('libre')}
function blocked(m){const o=ST.maq[m];if(!ST.ok||!ST.ready)toast(T('Conectando con la sala…'));else if(o&&o.owner&&o.owner!==ST.me)toast(T('Esta máquina la tiene')+' '+o.oname+'. '+T('La ves moverse, pero solo la programa quien la ha reservado.'));
 else{toast(T('Reserva esta máquina en la sala para programarla.'));panel()}}
function badge(ids){if(!ST.on)return'';return'<small class="sala-b notr">'+ids.filter(m=>ST.maq[m]).map(m=>{const o=ST.maq[m],c=o.owner===ST.me?'me':o.owner?'oc':'li';
 return`<span class="${c}">${ids.length>1?esc(T(mname(m).replace(/^UR3 · /,'')))+': ':''}${o.owner===ST.me?'✔ ':o.owner?'🔒 ':''}${esc(who(m))}</span>`}).join(' ')+'</small>'}

/* ---------- distribución de la célula (la publica el profesor) ---------- */
const MP=()=>window.MPS,LY=()=>window.LAYOUT;
function machines(){const o=[];U.ROBOTS.forEach((r,i)=>o.push(['R'+(i+1),U.ROBOTS.length>1?'UR3 · brazo '+(i+1):'UR3','ur']));if(window.CR5&&CR5.CG)o.push(['CR5','Dobot CR5','cr5']);
 if(MP())for(const s of MP().ST)o.push([s.id,'Festo · '+s.name,'mps']);return o}
function makeWorld(){return{v:1,cell:{...U.CELL},robots:U.ROBOTS.map(r=>({...r.base})),cr5:LY()?LY().cr5:null,
 st:MP()?MP().ST.map(s=>({type:s.type,name:s.name,x:s.x,y:s.y,z:s.z,a:s.a,sup:s.sup,ib:s.ib,qb:s.qb})):[],m:machines()}}
const near=(a,b,k)=>a&&b&&k.every(x=>Math.abs((a[x]||0)-(b[x]||0))<1e-4);
function applyWorld(w){if(!w)return true;const M=MP();
 // otras estaciones (tipo u orden): se reescribe lo guardado de la sala y se recarga la página una vez
 const types=(w.st||[]).map(s=>s.type).join(),have=M?M.ST.map(s=>s.type).join():'';
 if(M&&types!==have){const n=+(ss('ur3sim.sala.rl')||0);if(n>2){toast(T('No se ha podido poner la distribución de la sala.'));return false}ss('ur3sim.sala.rl',String(n+1));
  let old=null;try{old=JSON.parse(localStorage.getItem('ur3sim.mps')||'null')}catch{}old=old&&Array.isArray(old.st)?old:{v:6,st:[]};
  const st=w.st.map((d,i)=>{const o=old.st[i],b=o&&o.type===d.type?{...o}:{type:d.type,mode:'graf',ib:d.ib||0,qb:d.qb||0};delete b.wp;delete b.ch;delete b.sl;return{...b,name:d.name,x:d.x,y:d.y,z:d.z,a:d.a,sup:d.sup}});
  try{localStorage.setItem('ur3sim.mps',JSON.stringify({...old,v:old.v||6,st,free:[]}));localStorage.setItem('ur3sim.layout',JSON.stringify({v:2,ur:w.cell,cr5:w.cr5,snap:3}))}catch{}
  location.reload();return false}
 ss('ur3sim.sala.rl','0');
 if(w.cell&&!near(w.cell,U.CELL,['x','y','z','a']))U.setCell(w.cell);
 const R=w.robots||[];if(R.length>U.ROBOTS.length&&U.addRobot2)U.addRobot2();if(R.length<U.ROBOTS.length&&R.length>=1&&U.removeRobot2)U.removeRobot2();
 R.forEach((b,i)=>{const r=U.ROBOTS[i];if(r&&!near(b,r.base,['x','y','a']))U.placeBase(i,b)});
 if(w.cr5&&LY()&&!near(w.cr5,LY().cr5,['x','y','z','a']))LY().setCr5(w.cr5);
 if(M)(w.st||[]).forEach((d,i)=>{const s=M.ST[i];if(!s)return;s.name=d.name;if(s.sup!==d.sup){Object.assign(s,{x:d.x,y:d.y,z:d.z,a:d.a,sup:d.sup});M.rebuild(s)}
  else if(!near(d,s,['x','y','z','a'])){Object.assign(s,{x:d.x,y:d.y,z:d.z,a:d.a});if(s.G){s.G.position.set(s.x,s.y,s.z);s.G.rotation.z=s.a}}});
 if(M)M.save();if(LY()){LY().save();LY().relabel()}return true}
function publish(quiet){send({t:'mundo',world:makeWorld()});if(!quiet)toast(T('Distribución publicada: todos los alumnos ven la célula como la tienes tú.'))}
let pubT=0;function pubSoon(){clearTimeout(pubT);pubT=setTimeout(()=>publish(true),400)}

/* ---------- estado de cada máquina ---------- */
function snap(m){const M=MP();if(m==='*')return{wp:M?M.piecesOf('*'):[]};
 if(/^R\d$/.test(m)){const i=+m.slice(1)-1;return{r:U.salaSnap(i),parts:i===0?U.parts:undefined,wp:M?M.piecesOf(m):[]}}
 if(m==='CR5')return window.CR5?{c:CR5.salaSnap(),wp:M?M.piecesOf(m):[]}:null;
 const s=M&&M.ST.find(x=>x.id===m);return s?{st:M.snapSt(s),wp:M.piecesOf(m)}:null}
function apply(m,o){if(!o||mine(m))return;const M=MP();
 if(/^R\d$/.test(m)){const i=+m.slice(1)-1;U.salaApply(i,o.r);if(i===0&&o.parts)U.setParts(o.parts)}
 else if(m==='CR5'){if(window.CR5)CR5.salaApply(o.c)}
 else if(m!=='*'&&M){const s=M.ST.find(x=>x.id===m);if(s)M.applySt(s,o.st)}
 if(M)M.applyPieces(m,o.wp)}

/* ---------- acopladores PN/PN virtuales ---------- */
// cada extremo que simula este navegador es una «estación» más del puerto 8770 del Puente PLCSIM:
// entradas %IB = bytes que manda el otro extremo, salidas %QB = bytes que se le mandan
function sides(){const o=[];for(const l of ST.links)for(const sd of['a','b'])if(owns(l[sd])||(mine(l[sd])&&!ST.maq[l[sd]].owner))o.push({l,sd,id:l.id+sd});return o}
function cfg(id){if(!pncfg[id]){const used=Object.values(pncfg);let b=300;while(used.some(c=>c.ib===b||c.qb===b))b+=Math.max(8,ST.links.reduce((m,l)=>Math.max(m,l.n),8));pncfg[id]={ib:b,qb:b};savePn()}return pncfg[id]}
function pnIO(){if(!ST.on||!ST.ok)return[];return sides().map(({l,sd,id})=>{const c=cfg(id),other=l[sd==='a'?'b':'a'];return{id,name:'PN/PN '+mname(l[sd])+' ⇄ '+mname(other),ib:c.ib,qb:c.qb,n:l.n,
 out:()=>{const b=(ST.peer[id]||[]).slice(0,l.n);while(b.length<l.n)b.push(0);return b}}})}
function pnIn(id,b){ST.plcQ[id]=b.map(x=>x&255)}
function pnTick(now){for(const{l,sd,id}of sides()){const b=(ST.plcQ[id]||[]).slice(0,l.n),j=b.join();if(j!==ST.pnLast[id]||now>(ST.pnT[id]||0)+250){ST.pnLast[id]=j;ST.pnT[id]=now;send({t:'pn',id:l.id,side:sd,b})}}}
function needBridge(){const M=MP();if(!M)return;if(sides().length&&!M.BRG.on){M.BRG.on=true;M.save()}M.bridgeHello()}

/* ---------- conexión ---------- */
function send(m){if(ST.ws&&ST.ws.readyState===1)ST.ws.send(typeof m==='string'?m:JSON.stringify(m))}
function url(){return/^wss?:\/\//.test(ADDR)?ADDR:'ws://'+ADDR}
function connect(){if(ST.ws||!ST.on)return;let ws;try{ws=new WebSocket(url())}catch(e){ST.txt=T('Dirección de la sala no válida')+': '+e.message;refresh();return}
 ST.ws=ws;ST.txt=T('Conectando con la sala…');refresh();
 ws.onopen=()=>{ST.tries=0;send({t:'hola',name:ST.name||'',token,key:ST.key||undefined,ver:1})};
 ws.onmessage=e=>{let m;try{m=JSON.parse(e.data)}catch{return}onMsg(m)};
 ws.onclose=()=>{ST.ws=null;const was=ST.ok;ST.ok=false;ST.tries++;ST.txt=(was?T('Se ha perdido la conexión con la sala'):T('No se puede conectar con la sala'))+' ('+url()+'). '+T('Reintentando…');refresh()};ws.onerror=()=>{}}
function onMsg(m){
 if(m.t==='bien'){ST.ok=true;ST.me=m.me;ST.teacher=!!m.teacher;ST.txt=T('Conectado');if(m.badkey){ST.key='';ss('ur3sim.sala.clave','');toast(T('Clave del profesor incorrecta'))}
  if(!m.world){ST.world=null;publish(true)}else{ST.world=m.world;if(!applyWorld(m.world))return}
  const M=MP();if(M)M.wipe(m.base,ST.ready);// la primera vez: fuera las piezas de este navegador; las demás veces solo la numeración
  if(!ST.ready&&U.ROBOTS)for(const r of U.ROBOTS)U.salaApply(r.i,{...U.salaSnap(r.i),held:null});
  ST.ready=true;for(const k in m.snaps||{})apply(k,m.snaps[k]);refresh();return}
 if(m.t==='estado'){ST.maq=m.maq||{};ST.clients=m.clients||[];ST.links=m.links||[];ST.host=m.host;const me=ST.clients.find(c=>c.cid===ST.me);if(me)ST.teacher=!!me.teacher;
  const key=Object.keys(ST.maq).filter(k=>ST.maq[k].sim===ST.me).sort().join()+'|'+Object.keys(ST.maq).filter(k=>ST.maq[k].owner===ST.me).sort().join()+'|'+ST.links.map(l=>l.id).join();
  if(key!==ST.mineKey){ST.mineKey=key;needBridge()}if(LY())LY().relabel();refresh();return}
 if(m.t==='mundo'){ST.world=m.world;if(m.by!==ST.me)applyWorld(m.world);return}
 if(m.t==='est'){apply(m.m,m.s);return}
 if(m.t==='give'){if(mine(m.m)&&MP())MP().salaGive(m.op);return}
 if(m.t==='take'){if(mine(m.m)&&MP())MP().salaTake(m);return}
 if(m.t==='pn'){ST.peer[m.id+m.side]=Array.isArray(m.b)?m.b:[];return}
 if(m.t==='profe'){if(m.ok){ST.teacher=true;ss('ur3sim.sala.clave',ST.key);toast(T('Ahora eres el profesor de la sala.'))}else{ST.key='';toast(T('Clave del profesor incorrecta'))}refresh();return}
 if(m.t==='aviso'){if(m.k==='ocupada')toast(T('Esta máquina la tiene')+' '+(m.who||'')+'.');else if(m.k==='liberada')toast(T('El profesor ha liberado')+' '+mname(m.m)+'.');else if(m.k==='acop_ya')toast(T('Ya hay un acoplador entre esas dos máquinas.'));return}}
let tick=0;
function loop(){const now=performance.now();if(!ST.on)return;
 if(!ST.ws&&now>ST.tRe){ST.tRe=now+Math.min(10000,1500*(1+ST.tries));connect()}
 if(ST.ok&&ST.ready){for(const m in ST.maq){if(!mine(m))continue;const o=snap(m);if(!o)continue;const j=JSON.stringify(o);
   if(j!==ST.last[m]||now>(ST.lastT[m]||0)+1000){ST.last[m]=j;ST.lastT[m]=now;send('{"t":"est","m":'+JSON.stringify(m)+',"s":'+j+'}')}}
  pnTick(now)}
 if(++tick%6===0){banner();if(P&&!P.hidden)live()}}

/* ---------- interfaz ---------- */
const CSS=`#salaP{position:fixed;top:0;right:0;bottom:0;width:min(440px,100vw);z-index:300;background:var(--pan,#fff);color:var(--ink,#1d2430);border-left:1px solid var(--line,#ccd3da);box-shadow:-6px 0 24px #0003;display:flex;flex-direction:column;font-size:14px}
#salaP header{display:flex;align-items:center;gap:8px;padding:10px 14px;border-bottom:1px solid var(--line,#ccd3da)}#salaP header h2{margin:0;font-size:17px;flex:1}
#salaP .bd{overflow:auto;padding:10px 14px 30px}#salaP h3{font-size:14px;margin:16px 0 6px}#salaP p{margin:6px 0;line-height:1.4}#salaP small,#salaP .mut{color:var(--mut,#5b6573)}
#salaP table{width:100%;border-collapse:collapse}#salaP td{padding:5px 4px;border-bottom:1px solid var(--line,#e3e7eb);vertical-align:middle}#salaP td.r{text-align:right;white-space:nowrap}
#salaP button{font:inherit;padding:4px 10px;border-radius:6px;border:1px solid var(--line,#ccd3da);background:var(--bg,#f4f6f8);color:inherit;cursor:pointer}#salaP button.pri{background:#0b63a6;border-color:#0b63a6;color:#fff}
#salaP input,#salaP select{font:inherit;padding:4px 6px;border-radius:6px;border:1px solid var(--line,#ccd3da);background:var(--bg,#fff);color:inherit}#salaP input.n{width:64px}
#salaP .row{display:flex;gap:6px;align-items:center;flex-wrap:wrap;margin:6px 0}#salaP .st{padding:6px 8px;border-radius:6px;background:var(--bg,#f4f6f8)}#salaP .st.ok{background:#e3f4e8;color:#14532d}#salaP .st.err{background:#fde8e8;color:#7f1d1d}
#salaP .me{color:#14532d;font-weight:600}#salaP .oc{color:#8a4b00}#salaP code{font-size:12px}#salaP .pn{border:1px solid var(--line,#e3e7eb);border-radius:8px;padding:6px 8px;margin:6px 0}
#salaChip{position:fixed;right:10px;bottom:10px;z-index:290;background:#0b63a6;color:#fff;border:0;border-radius:18px;padding:6px 12px;font:13px system-ui,sans-serif;cursor:pointer;box-shadow:0 2px 8px #0004}#salaChip.err{background:#b42318}
#salaBan{position:fixed;left:50%;top:6px;transform:translateX(-50%);z-index:280;background:#8a4b00;color:#fff;border-radius:6px;padding:5px 12px;font:13px system-ui,sans-serif;pointer-events:none;box-shadow:0 2px 8px #0004}
#salaToast{position:fixed;left:50%;bottom:56px;transform:translateX(-50%);z-index:310;background:#1d2430;color:#fff;border-radius:8px;padding:9px 14px;font:14px system-ui,sans-serif;max-width:min(560px,92vw);box-shadow:0 4px 16px #0005}
.sala-b{display:block;margin-top:2px}.sala-b .me{color:#14532d;font-weight:600}.sala-b .oc{color:#8a4b00}.sala-b .li{color:#5b6573}`;
const sty=document.createElement('style');sty.textContent=CSS;document.head.appendChild(sty);
let P=null,tT=0;
function toast(t){let el=$('#salaToast');if(!el){el=document.createElement('div');el.id='salaToast';document.body.appendChild(el)}el.textContent=T(t);el.hidden=false;clearTimeout(tT);tT=setTimeout(()=>el.hidden=true,5000)}
function chip(){let c=$('#salaChip');if(!ST.on){if(c)c.remove();return}if(!c){c=document.createElement('button');c.id='salaChip';c.onclick=()=>panel();document.body.appendChild(c)}
 const mineL=Object.keys(ST.maq).filter(k=>ST.maq[k].owner===ST.me).map(mname);c.classList.toggle('err',!ST.ok);
 c.textContent='👥 '+T('Sala')+' · '+(ST.ok?ST.clients.length+' '+T('conectados')+(mineL.length?' · '+T('tuyas')+': '+mineL.join(', '):''):T('sin conexión'))}
// aviso arriba cuando se mira una máquina que simula otro navegador
function banner(){let b=$('#salaBan');let m=null;
 if(ST.on&&ST.ready){if(window.CR5&&CR5.isOpen)m='CR5';else if(MP()&&MP().isOpen){const s=MP().SELST;m=s&&s.id}else if(!(LY()&&LY().isOpen)&&U.UIR)m='R'+(U.UIR.i+1)}
 const show=m&&ST.maq[m]&&!owns(m);if(!show){if(b)b.hidden=true;return}
 if(!b){b=document.createElement('div');b.id='salaBan';document.body.appendChild(b)}b.hidden=false;const o=ST.maq[m];
 b.textContent='👁 '+mname(m)+': '+(o.owner?T('la tiene')+' '+o.oname:T('libre, sin reservar'))+' · '+(mine(m)?T('la simula tu navegador (anfitrión)'):T('solo ver'))}
function panel(){if(!P){P=document.createElement('div');P.id='salaP';P.hidden=true;document.body.appendChild(P);
  P.addEventListener('click',onClick);P.addEventListener('change',onChange)}P.hidden=false;render()}
function refresh(){chip();if(P&&!P.hidden)render()}
function sel(id,opts,v){return`<select id="${id}">${opts.map(([k,l])=>`<option value="${esc(k)}"${k===v?' selected':''}>${esc(l)}</option>`).join('')}</select>`}
function render(){if(!P)return;const list=Object.keys(ST.maq).filter(k=>k!=='*');let h=`<header><h2>👥 ${T('Sala del aula')}</h2><button data-a="x" aria-label="${T('Cerrar')}">✕</button></header><div class="bd">`;
 if(!ST.on){const last=RAW.get('ur3sim.sala.dir')||'';
  h+=`<p>${T('Varios alumnos a la vez en la misma célula: cada uno reserva una máquina (un brazo UR3, el CR5 o una estación Festo), la programa con su TIA Portal y ve moverse las de los demás.')}</p>
  <p class="mut">${T('El profesor abre la Sala del simulador (SalaSimulador.exe) en un PC del aula y os da su dirección, por ejemplo')} <code class="notr">192.168.1.10:8800</code>.</p>
  <div class="row"><label>${T('Dirección de la sala')}<br><input id="saDir" value="${esc(last)}" placeholder="192.168.1.10:8800" size="24" class="notr"></label></div>
  <div class="row"><label>${T('Tu nombre')}<br><input id="saNom" value="${esc(ST.name)}" maxlength="40" size="24" class="notr"></label></div>
  <div class="row"><button class="pri" data-a="in">${T('Entrar en la sala')}</button></div>
  <p class="mut">${T('Usa Chrome o Edge y, si pregunta si la página puede acceder a dispositivos de la red local, pulsa Permitir. En la sala trabajas en un espacio aparte: tu trabajo de siempre no se toca.')}</p>
  <p><a href="https://github.com/asiersoto-wq/simulador-ur3/releases/download/sala-latest/SalaSimulador.exe" target="_blank" rel="noopener">${T('Descargar la Sala del simulador (para el profesor)')}</a> · <a href="https://github.com/asiersoto-wq/simulador-ur3/blob/main/sala/README.md" target="_blank" rel="noopener">${T('Instrucciones')}</a></p>`}
 else{h+=`<div class="st ${ST.ok?'ok':'err'}">${esc(ST.ok?T('Conectado a la sala')+' '+ADDR+(ST.teacher?' · '+T('profesor'):''):ST.txt)}</div>
  <div class="row"><label>${T('Tu nombre')} <input id="saNom2" value="${esc(ST.name)}" maxlength="40" size="18" class="notr"></label></div>
  <h3>${T('Máquinas')}</h3><table><tbody>${list.map(k=>{const o=ST.maq[k],m=o.owner===ST.me,oc=o.owner&&!m;
   return`<tr><td><b>${esc(T(o.name))}</b><br><small class="${m?'me':oc?'oc':''}">${esc(who(k))}${mine(k)&&!m?' · '+T('la simula tu navegador'):''}</small></td><td class="r">${
    m?`<button data-a="open" data-m="${esc(k)}">${T('Abrir')}</button> <button data-a="drop" data-m="${esc(k)}">${T('Soltar')}</button>`:
    oc?(ST.teacher?`<button data-a="free" data-m="${esc(k)}">${T('Liberar')}</button>`:'🔒'):`<button class="pri" data-a="take" data-m="${esc(k)}">${T('Reservar')}</button>`}</td></tr>`}).join('')}</tbody></table>
  <h3>${T('Acopladores PN/PN')}</h3>
  <p class="mut">${T('Como un acoplador PN/PN de Siemens entre dos PLC: las salidas %QB de un lado llegan a las entradas %IB del otro y al revés. Cada alumno usa sus direcciones. Hace falta el Puente PLCSIM con «Estaciones MPS» marcado.')}</p>
  ${ST.links.map(l=>{const sd=['a','b'].filter(s=>owns(l[s])||(mine(l[s])&&!ST.maq[l[s]].owner));
   return`<div class="pn"><div class="row"><b class="notr">${esc(l.id)}</b> ${esc(mname(l.a))} ⇄ ${esc(mname(l.b))} · ${l.n} bytes <span style="flex:1"></span>${sd.length||ST.teacher?`<button data-a="pndel" data-id="${esc(l.id)}">${T('Quitar')}</button>`:''}</div>
   ${sd.map(s=>{const id=l.id+s,c=cfg(id);return`<div class="row">${esc(mname(l[s]))}: %IB <input class="n" type="number" min="0" max="65000" data-pn="${esc(id)}" data-k="ib" value="${c.ib}"> %QB <input class="n" type="number" min="0" max="65000" data-pn="${esc(id)}" data-k="qb" value="${c.qb}"></div>
    <div class="row mut notr" data-live="${esc(id)}"></div>`}).join('')}</div>`}).join('')||`<p class="mut">${T('No hay ninguno.')}</p>`}
  ${(()=>{const mineM=list.filter(k=>ST.teacher||owns(k));if(!mineM.length)return`<p class="mut">${T('Reserva una máquina para crear un acoplador con otra.')}</p>`;
   return`<div class="row">${sel('pnA',mineM.map(k=>[k,mname(k)]))} ⇄ ${sel('pnB',list.map(k=>[k,mname(k)]),list.find(k=>!mineM.includes(k)))} <input id="pnN" class="n" type="number" min="1" max="64" value="8"> bytes <button data-a="pnadd">${T('Crear')}</button></div>`})()}
  <div class="row mut" id="saBrg"></div>
  <h3>${T('Alumnos')}</h3><p class="notr">${ST.clients.map(c=>esc(c.name)+(c.teacher?' ('+T('profesor')+')':'')+(c.cid===ST.host?' ★':'')+(c.cid===ST.me?' ← '+T('tú'):'')).join(' · ')}</p>
  <p class="mut">★ ${T('anfitrión: su navegador simula las máquinas que no ha reservado nadie.')}</p>
  <h3>${T('Profesor')}</h3>${ST.teacher?`<div class="row"><button data-a="pub">${T('Publicar mi distribución de la célula')}</button></div><p class="mut">${T('Todos pasan a ver los equipos donde los tienes tú (vista general › Mover equipos).')}</p>`:
   `<div class="row"><input id="saKey" type="password" placeholder="${T('Clave del profesor')}" size="14"> <button data-a="key">${T('Entrar como profesor')}</button></div>`}
  <h3>${T('Tu trabajo')}</h3><div class="row"><button data-a="bring">${T('Traer mis programas a la sala')}</button> <button data-a="out">${T('Salir de la sala')}</button></div>
  <p class="mut">${T('Copia a la sala lo que tienes guardado en este navegador fuera de ella (programas del UR3, del CR5 y de las estaciones). Después se vuelve a poner la distribución de la sala.')}</p>`}
 P.innerHTML=h+'</div>';live()}
function live(){if(!P)return;for(const el of P.querySelectorAll('[data-live]')){const id=el.dataset.live,hx=a=>(a||[]).map(x=>(x&255).toString(16).padStart(2,'0')).join(' ')||'—';
  el.textContent=T('a tu PLC')+' (%IB): '+hx(ST.peer[id])+'  ·  '+T('de tu PLC')+' (%QB): '+hx(ST.plcQ[id])}
 const b=$('#saBrg');if(b){const M=MP();b.textContent=sides().length&&M?T('Puente PLCSIM (puerto 8770)')+': '+T(M.BRG.txt||''):''}}
function onChange(e){const t=e.target;if(t.dataset.pn){const c=cfg(t.dataset.pn);c[t.dataset.k]=Math.max(0,Math.min(65000,+t.value||0));savePn();if(MP())MP().bridgeHello()}
 if(t.id==='saNom2'){ST.name=t.value.trim();RAW.set('ur3sim.sala.nombre',ST.name);send({t:'nombre',name:ST.name})}}
function onClick(e){const b=e.target.closest('[data-a]');if(!b)return;const a=b.dataset.a,m=b.dataset.m;
 if(a==='x'){P.hidden=true;return}
 if(a==='in'){const d=$('#saDir').value.trim().replace(/^https?:\/\//,'').replace(/\/.*$/,''),n=$('#saNom').value.trim();if(!d){toast(T('Escribe la dirección que te ha dado el profesor.'));return}
  if(!n){toast(T('Escribe tu nombre para que los demás sepan quién tiene cada máquina.'));return}RAW.set('ur3sim.sala.dir',d);RAW.set('ur3sim.sala.nombre',n);
  const q=new URLSearchParams(location.search);q.set('sala',d);location.search=q.toString();return}
 if(a==='take'){send({t:'coger',m});return}
 if(a==='drop'){send({t:'soltar',m});return}
 if(a==='free'){send({t:'liberar',m});return}
 if(a==='open'){P.hidden=true;const L=LY();if(!L)return;const u=L.units().find(u=>L.unitMach(u,null)===m||(u.kind==='ur'&&/^R/.test(m)));if(!u)return;
  if(u.kind==='ur'){L.close();const r=U.ROBOTS[+m.slice(1)-1];if(r)U.selectRobot(r)}else if(u.kind==='cr5'){L.close();CR5.open()}else{L.close();MP().openSt(m)}return}
 if(a==='pnadd'){const A=$('#pnA').value,B=$('#pnB').value,n=+$('#pnN').value||8;if(A===B){toast(T('Elige dos máquinas distintas.'));return}send({t:'acop',op:'add',a:A,b:B,n});return}
 if(a==='pndel'){send({t:'acop',op:'del',id:b.dataset.id});return}
 if(a==='key'){ST.key=$('#saKey').value.trim();if(ST.key)send({t:'profe',key:ST.key});return}
 if(a==='pub'){publish();return}
 if(a==='out'){const q=new URLSearchParams(location.search);q.delete('sala');location.search=q.toString();return}
 if(a==='bring'){if(!b.dataset.ok){b.dataset.ok=1;b.textContent=T('Pulsa otra vez: se sustituye lo guardado en la sala');setTimeout(()=>{delete b.dataset.ok;b.textContent=T('Traer mis programas a la sala')},4000);return}
  try{for(let i=0;i<localStorage.length;i++){const k=localStorage.key(i);if(k&&k.startsWith('ur3sim.')&&k!=='ur3sim.lang'&&!k.startsWith('ur3sim.sala.'))RAW.set('sala:'+k,RAW.get(k))}}catch{}ss('ur3sim.sala.rl','0');location.reload()}}
window.addEventListener('ur3lang',()=>refresh());
if(ST.on){setInterval(loop,50);chip();connect()}
return{get on(){return ST.on},get ready(){return ST.ready},get teacher(){return ST.teacher},get me(){return ST.me},get maq(){return ST.maq},get links(){return ST.links},
 pubSoon,mine,owns,canOpen,blocked,badge,toast,panel,send,pnIO,pnIn,snap,apply,makeWorld,applyWorld,ST}})();
if(SALA)window.SALA=SALA;
