/* ================= GRAFCET (IEC 60848): motor de ejecución y editor gráfico (v24) ================= */
// Cada estación MPS se programa con uno o varios grafcets que evolucionan en paralelo (G1, G2…).
// Reglas de evolución de la norma: una transición es franqueable si todas sus etapas anteriores están activas y su
// receptividad es verdadera; todas las transiciones franqueables se franquean a la vez; si una etapa se activa y se
// desactiva a la vez, queda activa. Se repite hasta que la situación es estable (evolución fugaz): las acciones continuas
// solo se aplican en la situación estable y los flancos (↑ ↓) solo valen en la primera iteración del ciclo.
// Sintaxis (ver la ayuda del editor):
//   receptividad: I0.4 & !I0.6 · ↑I1.0 · t/X3/2s · C1 >= 3 · X12 · 1      (& * · = Y, | + = O, ! / ¬ NOT = NO)
//   acciones (una por línea): Q0.0 (continua) · Q0.0 ? I0.1 (condicional) · S Q0.4 / R Q0.4 (memorizada)
//                             C1 := C1 + 1 (al activarse) · ↓ C1 := 0 (al desactivarse) · F/G2:{10} (forzado)
const GRAF=(()=>{
const esc=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const T=s=>window.I18N?I18N.tr(s):s;
/* ---------------- análisis de expresiones ---------------- */
class GErr extends Error{constructor(m,pos){super(m);this.pos=pos}}
function lex(src){const t=[];let i=0;const s=String(src);
 while(i<s.length){const c=s[i];if(/\s/.test(c)){i++;continue}
  if(s.startsWith('//',i))break;
  let m=/^t\s*\/\s*X?(\d+)\s*\/\s*(\d+(?:[.,]\d+)?)\s*(ms|s)?/i.exec(s.slice(i));
  if(m){t.push({k:'tim',n:+m[1],d:parseFloat(m[2].replace(',','.'))*(m[3]&&m[3].toLowerCase()==='ms'?0.001:1),p:i});i+=m[0].length;continue}
  m=/^\d+(?:[.,]\d+)?/.exec(s.slice(i));
  if(m){t.push({k:'num',v:parseFloat(m[0].replace(',','.')),p:i});i+=m[0].length;continue}
  m=/^[A-Za-z_ÁÉÍÓÚáéíóúÑñ][A-Za-z0-9_ÁÉÍÓÚáéíóúÑñ]*(?:\.\d+)?/.exec(s.slice(i));
  if(m){const w=m[0],u=w.toUpperCase();if(u==='NOT'||u==='AND'||u==='OR'||u==='RE'||u==='FE'||u==='TRUE'||u==='FALSE')t.push({k:u,p:i});else t.push({k:'id',v:w,p:i});i+=w.length;continue}
  const two=s.substr(i,2);if([':=','<=','>=','<>','!=','=='].includes(two)){t.push({k:two==='=='?'=':two==='!='?'<>':two,p:i});i+=2;continue}
  if('&*·|+!/¬()↑↓=<>-,?{}:'.includes(c)){t.push({k:c,p:i});i++;continue}
  throw new GErr(T('Carácter no válido')+' «'+c+'»',i)}
 t.push({k:'eof',p:s.length});return t}
function parser(toks){let i=0;const pk=()=>toks[i],nx=()=>toks[i++],is=(...k)=>k.includes(toks[i].k);
 const need=k=>{if(toks[i].k!==k)throw new GErr(T('Se esperaba')+' «'+k+'»',toks[i].p);return toks[i++]};
 function bor(){let a=band();while(is('|','+','OR')){nx();a={o:'or',a,b:band()}}return a}
 function band(){let a=bun();while(is('&','*','·','AND')){nx();a={o:'and',a,b:bun()}}return a}
 function bun(){if(is('!','/','¬','NOT')){nx();return{o:'not',a:bun()}}if(is('↑','RE')){nx();return{o:'re',a:bun()}}if(is('↓','FE')){nx();return{o:'fe',a:bun()}}return cmp()}
 function cmp(){const a=prim();if(is('=','<>','<','<=','>','>=')){const op=nx().k;return{o:'cmp',op,a,b:sum()}}return a}
 function prim(){const t=pk();if(t.k==='('){nx();const e=bor();need(')');return e}
  if(t.k==='tim'){nx();return{o:'tim',n:t.n,d:t.d}}if(t.k==='num'){nx();return{o:'num',v:t.v}}
  if(t.k==='TRUE'){nx();return{o:'num',v:1}}if(t.k==='FALSE'){nx();return{o:'num',v:0}}
  if(t.k==='id'){nx();return{o:'id',v:t.v,p:t.p}}
  throw new GErr(t.k==='eof'?T('Expresión incompleta'):T('No se esperaba')+' «'+(t.v??t.k)+'»',t.p)}
 function sum(){let a=prod();while(is('+','-')){const op=nx().k;a={o:'ar',op,a,b:prod()}}return a}
 function prod(){let a=fac();while(is('*','/')){const op=nx().k;a={o:'ar',op,a,b:fac()}}return a}
 function fac(){const t=pk();if(t.k==='-'){nx();return{o:'ar',op:'-',a:{o:'num',v:0},b:fac()}}if(t.k==='('){nx();const e=sum();need(')');return e}
  if(t.k==='num'){nx();return{o:'num',v:t.v}}if(t.k==='id'){nx();return{o:'id',v:t.v,p:t.p}}if(t.k==='tim'){nx();return{o:'tim',n:t.n,d:t.d}}
  if(t.k==='TRUE'){nx();return{o:'num',v:1}}if(t.k==='FALSE'){nx();return{o:'num',v:0}}
  throw new GErr(t.k==='eof'?T('Expresión incompleta'):T('No se esperaba')+' «'+(t.v??t.k)+'»',t.p)}
 return{bor,sum,pk,nx,is,need,get i(){return i}}}
function parseBool(src){const s=String(src||'').trim();if(!s)throw new GErr(T('Receptividad vacía (escribe 1 para «siempre»)'),0);const P=parser(lex(s));const e=P.bor();if(P.pk().k!=='eof')throw new GErr(T('Sobra texto')+' «'+s.slice(P.pk().p)+'»',P.pk().p);return e}
function parseNum(src){const P=parser(lex(src));const e=P.sum();if(P.pk().k!=='eof')throw new GErr(T('Sobra texto')+' «'+String(src).slice(P.pk().p)+'»',P.pk().p);return e}
/* variables: I0.0…I1.7, Q0.0…Q1.7, M0…M63, C0…C15, X<n>, más los símbolos de la estación */
function norm(name,sym){const k=String(name).trim();const s=sym&&sym[k.toLowerCase()];if(s)return s;
 let m=/^([IQ])(\d)\.([0-7])$/i.exec(k);if(m&&+m[2]<2)return m[1].toUpperCase()+m[2]+'.'+m[3];
 m=/^([MCX])(\d+)$/i.exec(k);if(m){const t=m[1].toUpperCase(),n=+m[2];if(t==='M'&&n<64||t==='C'&&n<16||t==='X')return t+n}
 return null}
function bind(e,sym,used){if(!e)return;if(e.o==='id'){const r=norm(e.v,sym);if(!r)throw new GErr(T('Variable desconocida')+' «'+e.v+'»',e.p);e.r=r;used&&used.add(r)}
 if(e.a)bind(e.a,sym,used);if(e.b)bind(e.b,sym,used)}
function ev(e,c){switch(e.o){case'num':return e.v;case'id':return c.get(e.r);case'tim':return c.tim(e.n,e.d)?1:0;
 case'not':return ev(e.a,c)?0:1;case'and':return ev(e.a,c)&&ev(e.b,c)?1:0;case'or':return ev(e.a,c)||ev(e.b,c)?1:0;
 case're':{const v=ev(e.a,c)?1:0;return c.it===0&&v&&!e.pv?1:0}case'fe':{const v=ev(e.a,c)?1:0;return c.it===0&&!v&&e.pv?1:0}
 case'cmp':{const a=+ev(e.a,c),b=+ev(e.b,c);switch(e.op){case'=':return a===b?1:0;case'<>':return a!==b?1:0;case'<':return a<b?1:0;case'<=':return a<=b?1:0;case'>':return a>b?1:0;case'>=':return a>=b?1:0}return 0}
 case'ar':{const a=+ev(e.a,c),b=+ev(e.b,c);return e.op==='+'?a+b:e.op==='-'?a-b:e.op==='*'?a*b:b?Math.trunc(a/b):0}}return 0}
function edges(e,out){if(!e)return out;if(e.o==='re'||e.o==='fe')out.push(e);edges(e.a,out);edges(e.b,out);return out}
/* acciones */
function parseAct(line,sym,used){let s=String(line).replace(/\/\/.*$/,'').trim();if(!s)return null;
 let m=/^F\s*\/\s*G(\w+)\s*:\s*\{([^}]*)\}$/i.exec(s);
 if(m){const body=m[2].trim();if(body==='*')return{k:'F',g:'G'+m[1],frz:true};const st=body?body.split(/[\s,;]+/).map(x=>{const n=+String(x).replace(/^X/i,'');if(!Number.isInteger(n))throw new GErr(T('Etapa no válida en el forzado')+' «'+x+'»',0);return n}):[];return{k:'F',g:'G'+m[1],st}}
 let when='a';if(/^(↓|al salir:)/i.test(s)){when='d';s=s.replace(/^(↓|al salir:)\s*/i,'')}else if(/^↑/.test(s))s=s.slice(1).trim();
 m=/^([SR])\s+([A-Za-z_ÁÉÍÓÚáéíóúÑñ][\w.ÁÉÍÓÚáéíóúÑñ]*)$/.exec(s);
 if(m){const r=norm(m[2],sym);if(!r||!/^[QM]/.test(r))throw new GErr(T('Solo se puede memorizar una salida Q o una marca M')+': «'+m[2]+'»',0);used&&used.add(r);return{k:'set',r,v:{o:'num',v:m[1]==='S'?1:0},when}}
 m=/^([A-Za-z_ÁÉÍÓÚáéíóúÑñ][\w.ÁÉÍÓÚáéíóúÑñ]*)\s*:=\s*(.+)$/.exec(s);
 if(m){const r=norm(m[1],sym);if(!r||!/^[QMC]/.test(r))throw new GErr(T('Solo se puede asignar a Q, M o C')+': «'+m[1]+'»',0);const v=/^[QM]/.test(r)?parseBool(m[2]):parseNum(m[2]);bind(v,sym,used);used&&used.add(r);return{k:'set',r,v,when}}
 m=/^([A-Za-z_ÁÉÍÓÚáéíóúÑñ][\w.ÁÉÍÓÚáéíóúÑñ]*)\s*(?:\?|\s+si\s+|\s+if\s+|\s+baldin\s+)(.+)$/i.exec(s);
 if(m){const r=norm(m[1],sym);if(!r||!/^[QM]/.test(r))throw new GErr(T('Una acción continua solo puede ser una salida Q o una marca M')+': «'+m[1]+'»',0);const c=parseBool(m[2]);bind(c,sym,used);used&&used.add(r);return{k:'N',r,c}}
 if(/^[A-Za-z_ÁÉÍÓÚáéíóúÑñ][\w.ÁÉÍÓÚáéíóúÑñ]*$/.test(s)){const r=norm(s,sym);if(!r||!/^[QM]/.test(r))throw new GErr(T('Una acción continua solo puede ser una salida Q o una marca M')+': «'+s+'»',0);used&&used.add(r);return{k:'N',r}}
 throw new GErr(T('Acción no válida')+': «'+s+'»',0)}
/* ---------------- compilación de un conjunto de grafcets ---------------- */
// prog = {charts:[{name, steps:[{id,n,init,x,y,acts,cmt}], trans:[{id,x,y,cond,up:[stepId],dn:[stepId],cmt}]}]}
function compile(prog,sym){const errs=[],steps=new Map(),trs=[],num=new Map(),used=new Set();
 for(const ch of prog.charts){for(const s of ch.steps){if(num.has(s.n))errs.push({ch:ch.name,id:s.id,msg:T('Número de etapa repetido')+': X'+s.n});num.set(s.n,{s,ch:ch.name})}}
 for(const ch of prog.charts){if(!ch.steps.some(s=>s.init))errs.push({ch:ch.name,msg:ch.name+': '+T('no tiene etapa inicial')});
  for(const s of ch.steps){const acts=[];String(s.acts||'').split('\n').forEach((l,li)=>{try{const a=parseAct(l,sym,used);if(a){if(a.k==='F'&&!prog.charts.some(c=>c.name===a.g))throw new GErr(T('No existe el grafcet')+' '+a.g,0);a.line=li;acts.push(a)}}catch(e){errs.push({ch:ch.name,id:s.id,msg:'X'+s.n+': '+e.message})}});
   steps.set(s.id,{n:s.n,ch:ch.name,init:!!s.init,acts,id:s.id})}
  for(const t of ch.trans){let c=null;try{c=parseBool(t.cond);bind(c,sym,used);(function chk(e){if(!e)return;if(e.o==='id'&&e.r[0]==='X'&&!num.has(+e.r.slice(1)))throw new GErr(T('No existe la etapa')+' '+e.r,e.p);if(e.o==='tim'&&!num.has(e.n))throw new GErr(T('No existe la etapa')+' X'+e.n,0);chk(e.a);chk(e.b)})(c)}catch(e){errs.push({ch:ch.name,id:t.id,msg:T('Transición')+': '+e.message});c=null}
   const up=t.up.filter(id=>steps.has(id)||ch.steps.some(s=>s.id===id)),dn=t.dn.filter(id=>ch.steps.some(s=>s.id===id));
   if(!up.length)errs.push({ch:ch.name,id:t.id,msg:T('Transición sin etapa anterior')});if(!dn.length)errs.push({ch:ch.name,id:t.id,msg:T('Transición sin etapa siguiente')});
   trs.push({id:t.id,ch:ch.name,c,up,dn,ed:edges(c,[])})}}
 for(const a of[...steps.values()].flatMap(s=>s.acts))if(a.k==='F')a.ids=a.frz?null:(a.st||[]).map(n=>{const x=num.get(n);if(!x||x.ch!==a.g){errs.push({msg:T('El forzado')+' F/'+a.g+' '+T('usa una etapa que no es de ese grafcet')+': X'+n});return null}return x.s.id}).filter(Boolean);
 const allEd=[...trs.flatMap(t=>t.ed),...[...steps.values()].flatMap(s=>s.acts.flatMap(a=>edges(a.c,edges(a.v,[]))))];
 return{errs,steps,trs,num,used,allEd,charts:prog.charts.map(c=>c.name)}}
/* ---------------- motor ---------------- */
function Engine(){const E={cp:null,act:new Set(),tAct:new Map(),M:Array(64).fill(0),C:Array(16).fill(0),Qs:Array(16).fill(0),Q:Array(16).fill(0),run:false,t:0,scans:0,err:'',fired:new Set(),ok:new Set(),forced:new Set(),hist:[]};
 const qi=r=>(+r[1])*8+(+r[3]);
 E.load=(cp)=>{E.cp=cp};
 E.reset=()=>{E.act=new Set();E.tAct=new Map();if(E.cp)for(const s of E.cp.steps.values())if(s.init){E.act.add(s.id);E.tAct.set(s.id,E.t)}E.M.fill(0);E.C.fill(0);E.Qs.fill(0);E.Q.fill(0);E.scans=0;E.hist=[];
  if(E.cp)for(const e of E.cp.allEd)e.pv=0;E.initial=true};
 E.start=()=>{E.reset();E.run=true};E.stop=()=>{E.run=false;E.Q.fill(0);E.act=new Set();E.fired.clear();E.ok.clear();E.forced.clear()};
 // I: array de 16 booleanos (I0.0…I1.7); now: tiempo en s
 E.scan=(I,now)=>{if(!E.run||!E.cp||E.cp.errs.length)return E.Q;E.t=now;const cp=E.cp;
  const ctx={it:0,get:r=>{switch(r[0]){case'I':return I[qi(r)]?1:0;case'Q':return E.Q[qi(r)]?1:0;case'M':return E.M[+r.slice(1)];case'C':return E.C[+r.slice(1)];case'X':{const x=cp.num.get(+r.slice(1));return x&&E.act.has(x.s.id)?1:0}case'W':return I.w&&I.w[+r.slice(1)]||0}return 0},// W<k>: valor IO-Link del puerto k+1 (v36)
   tim:(n,d)=>{const x=cp.num.get(n);return!!x&&E.act.has(x.s.id)&&now-(E.tAct.get(x.s.id)??now)>=d-1e-9}};
  const stored=(id,when)=>{const s=cp.steps.get(id);for(const a of s.acts)if(a.k==='set'&&a.when===when){const v=ev(a.v,ctx);if(a.r[0]==='Q')E.Qs[qi(a.r)]=v?1:0;else if(a.r[0]==='M')E.M[+a.r.slice(1)]=v?1:0;else E.C[+a.r.slice(1)]=Math.round(+v)|0}};
  if(E.initial){E.initial=false;for(const id of E.act)stored(id,'a')}
  E.fired.clear();
  const forcing=()=>{E.forced.clear();const ord=[];for(const id of E.act)for(const a of cp.steps.get(id).acts)if(a.k==='F')ord.push(a);
   for(const a of ord){E.forced.add(a.g);if(a.ids){for(const s of cp.steps.values())if(s.ch===a.g){const want=a.ids.includes(s.id);if(want&&!E.act.has(s.id)){E.act.add(s.id);E.tAct.set(s.id,now);stored(s.id,'a')}else if(!want&&E.act.has(s.id)){E.act.delete(s.id);stored(s.id,'d')}}}}};
  let it=0;for(;it<60;it++){ctx.it=it;forcing();
   const fire=cp.trs.filter(t=>t.c&&!E.forced.has(t.ch)&&t.up.every(id=>E.act.has(id))&&ev(t.c,ctx));
   if(!fire.length)break;const off=new Set(),on=new Set();for(const t of fire){t.up.forEach(id=>off.add(id));t.dn.forEach(id=>on.add(id));E.fired.add(t.id)}
   for(const id of off)if(!on.has(id)){E.act.delete(id);stored(id,'d')}
   for(const id of on){const was=E.act.has(id)&&!off.has(id);if(!was||off.has(id)){E.act.add(id);E.tAct.set(id,now);stored(id,'a')}}
   E.hist.push({t:now,f:fire.map(t=>t.id)});if(E.hist.length>200)E.hist.shift()}
  E.loop=it>=60;
  // salidas: memorizadas + continuas de la situación estable
  const Q=E.Qs.slice(),Mc=[];ctx.it=1;
  for(const id of E.act)for(const a of cp.steps.get(id).acts)if(a.k==='N'&&(!a.c||ev(a.c,ctx))){if(a.r[0]==='Q')Q[qi(a.r)]=1;else Mc.push(+a.r.slice(1))}
  E.Mc=new Set(Mc);E.Q=Q;
  // transiciones validadas (para el dibujo) y memoria de los flancos
  ctx.it=1;E.ok=new Set(cp.trs.filter(t=>t.c&&t.up.every(id=>E.act.has(id))&&ev(t.c,ctx)).map(t=>t.id));
  ctx.it=0;for(const e of cp.allEd)e.pv=ev(e.a,ctx)?1:0;
  E.scans++;return Q};
 E.mget=i=>E.M[i]||(E.Mc&&E.Mc.has(i)?1:0);
 return E}
/* ---------------- editor gráfico (SVG) ---------------- */
const G=20,SW=44,TW=30;  // rejilla, lado de la etapa, ancho de la transición
const uid=p=>p+Math.random().toString(36).slice(2,9);
function newChart(name){const s={id:uid('s'),n:0,init:true,x:120,y:60,acts:'',cmt:''};return{name,steps:[s],trans:[]}}
const css=`.gf{display:flex;flex-direction:column;height:100%;min-height:0;font-size:14px}
.gf-tb{display:flex;flex-wrap:wrap;gap:4px;align-items:center;padding:6px;border-bottom:1px solid var(--line);background:var(--soft)}
.gf-tb button{min-height:34px;padding:0 10px;border:1px solid var(--line);background:var(--pan);color:var(--ink);border-radius:4px;cursor:pointer;font-size:14px}
.gf-tb button[aria-pressed=true]{background:var(--blue);color:#fff;border-color:var(--blueD)}
.gf-tb .sep{width:1px;align-self:stretch;background:var(--line);margin:0 4px}
.gf-tabs{display:flex;gap:2px;padding:4px 6px 0;border-bottom:1px solid var(--line);overflow-x:auto}
.gf-tabs button{border:1px solid var(--line);border-bottom:0;background:var(--soft);color:var(--ink);padding:6px 12px;border-radius:6px 6px 0 0;cursor:pointer;font-size:14px;white-space:nowrap}
.gf-tabs button[aria-selected=true]{background:var(--pan);font-weight:700;box-shadow:inset 0 3px 0 var(--blue)}
.gf-body{flex:1;display:flex;min-height:0}
.gf-cv{flex:1;overflow:auto;background:var(--pan);position:relative;min-width:0}
.gf-cv svg{display:block;user-select:none;touch-action:none}
.gf-pr{width:300px;flex:none;border-left:1px solid var(--line);overflow:auto;padding:8px;background:var(--pan)}
.gf-pr h4{margin:4px 0 8px;font-size:15px}.gf-pr label{display:block;margin:8px 0 2px;font-size:13px;color:var(--mut)}
.gf-pr textarea,.gf-pr input[type=text],.gf-pr input[type=number]{width:100%;font-family:ui-monospace,Consolas,monospace;font-size:14px;min-height:34px}
.gf-pr textarea{min-height:110px}.gf-pr .row{display:flex;gap:6px;flex-wrap:wrap;margin-top:8px}.gf-pr .row button{min-height:32px}
.gf-pr .err{color:var(--bad);font-size:13px;white-space:pre-wrap}.gf-pr .hint{color:var(--mut);font-size:12.5px;line-height:1.35}
.gf-pr code{font-size:12.5px;background:var(--soft);padding:0 3px;border-radius:3px}
.gf-errs{max-height:90px;overflow:auto;border-top:1px solid var(--line);padding:4px 8px;font-size:13px;color:var(--bad);background:var(--pan)}
.gf-errs:empty{display:none}
.gf svg text{font-family:ui-monospace,Consolas,monospace;fill:var(--ink)}
.gf .stp rect{fill:var(--pan);stroke:var(--ink);stroke-width:1.6}.gf .stp.act rect.o{fill:#ffd84d}.gf .stp.sel rect.o{stroke:var(--blue);stroke-width:3}
.gf .stp text.n{font-weight:700;font-size:15px}.gf .tok{fill:#d42a2a}
.gf .acb rect{fill:var(--pan);stroke:var(--ink);stroke-width:1.2}.gf .acb.on rect{fill:#e8f6e8}.gf .acb text{font-size:12.5px}
.gf .tr line.b{stroke:var(--ink);stroke-width:3.5}.gf .tr.sel line.b{stroke:var(--blue);stroke-width:5}.gf .tr.ok line.b{stroke:#1d9a4b}.gf .tr.val line.b{stroke:#e08a00}
.gf .tr text{font-size:13px}.gf .tr .lb{fill:var(--mut);font-size:11px;font-family:system-ui,sans-serif}
.gf .lk{fill:none;stroke:var(--ink);stroke-width:1.4}.gf .dbl{stroke:var(--ink);stroke-width:1.4}
.gf .bad rect.o,.gf .bad line.b{stroke:var(--bad)!important}
.gf .hl{fill:none;stroke:var(--blue);stroke-width:1.5;stroke-dasharray:4 3}
.gf-help{font-size:13px;line-height:1.45}.gf-help code{background:var(--soft);padding:0 3px;border-radius:3px}
.gf-help table{border-collapse:collapse;margin:4px 0}.gf-help td{border-bottom:1px solid var(--line);padding:2px 6px;vertical-align:top}`;
let cssDone=false;
// opts: {prog, sym (mapa minúsculas→ref), symList [[nombre, ref, texto]], onChange(prog), engine() → Engine, readonly()}
function Editor(host,opts){if(!cssDone){const st=document.createElement('style');st.textContent=css;document.head.appendChild(st);cssDone=true}
 const ED={ci:0,sel:null,mode:'sel',linkFrom:null,zoom:1,drag:null,help:false};
 host.innerHTML=`<div class="gf"><div class="gf-tabs" role="tablist"></div><div class="gf-tb">
  <button data-m="sel" title="Seleccionar y mover (arrastra los elementos)">↖ Mover</button>
  <button data-m="step" title="Clic en el lienzo para poner una etapa">□ Etapa</button>
  <button data-m="trans" title="Clic en el lienzo para poner una transición">┼ Transición</button>
  <button data-m="link" title="Une una etapa con una transición, o una transición con una etapa: clic en el origen y después en el destino">↧ Unir</button>
  <button data-a="next" title="Añade debajo de la etapa seleccionada una transición y una etapa nuevas">＋ Etapa siguiente</button>
  <button data-a="del" title="Borrar el elemento seleccionado (Supr)">✕ Borrar</button><span class="sep"></span>
  <button data-a="zin" title="Acercar">＋</button><button data-a="zout" title="Alejar">－</button><span class="sep"></span>
  <button data-a="help" title="Sintaxis de receptividades y acciones">? Ayuda</button></div>
  <div class="gf-body"><div class="gf-cv" tabindex="0"><svg></svg></div><div class="gf-pr"></div></div><div class="gf-errs"></div></div>`;
 const tabs=host.querySelector('.gf-tabs'),cv=host.querySelector('.gf-cv'),svg=host.querySelector('svg'),pr=host.querySelector('.gf-pr'),errB=host.querySelector('.gf-errs');
 const P=()=>opts.prog(),CH=()=>P().charts[Math.min(ED.ci,P().charts.length-1)];
 const ro=()=>opts.readonly&&opts.readonly();
 const changed=(re=true)=>{opts.onChange&&opts.onChange(P());if(re)render()};
 const snap=v=>Math.round(v/G)*G;
 const stepOf=id=>CH().steps.find(s=>s.id===id),trOf=id=>CH().trans.find(t=>t.id===id);
 const nextN=()=>{let m=-1;for(const c of P().charts)for(const s of c.steps)m=Math.max(m,s.n);return m+1};
 function renderTabs(){tabs.innerHTML=P().charts.map((c,i)=>`<button role="tab" data-ci="${i}" aria-selected="${i===ED.ci}" class="notr">${esc(c.name)}${c.cmt?' · '+esc(c.cmt):''}</button>`).join('')+`<button data-ci="add" title="Añadir otro grafcet que funciona en paralelo">＋ Grafcet</button>`}
 tabs.onclick=e=>{const b=e.target.closest('[data-ci]');if(!b)return;if(b.dataset.ci==='add'){if(ro())return;const used=new Set(P().charts.map(c=>c.name));let k=1;while(used.has('G'+k))k++;const c=newChart('G'+k);c.steps[0].n=nextN();P().charts.push(c);ED.ci=P().charts.length-1;ED.sel=null;changed();return}ED.ci=+b.dataset.ci;ED.sel=null;render()};
 host.querySelector('.gf-tb').onclick=e=>{const b=e.target.closest('button');if(!b)return;if(b.dataset.m){ED.mode=b.dataset.m;ED.linkFrom=null;render();return}
  const a=b.dataset.a;if(a==='zin'){ED.zoom=Math.min(2,ED.zoom*1.2);render()}if(a==='zout'){ED.zoom=Math.max(0.4,ED.zoom/1.2);render()}if(a==='help'){ED.help=!ED.help;ED.sel=null;renderPr()}
  if(a==='del')del();if(a==='next')addNext()};
 function del(){if(ro()||!ED.sel)return;const c=CH();if(ED.sel.k==='s'){const id=ED.sel.id;c.steps=c.steps.filter(s=>s.id!==id);for(const t of c.trans){t.up=t.up.filter(x=>x!==id);t.dn=t.dn.filter(x=>x!==id)}}else c.trans=c.trans.filter(t=>t.id!==ED.sel.id);ED.sel=null;changed()}
 function addNext(){if(ro())return;const c=CH();let s=ED.sel&&ED.sel.k==='s'?stepOf(ED.sel.id):null;if(!s){s=c.steps.reduce((a,b)=>!a||b.y>a.y?b:a,null);if(!s)return}
  let y=s.y+100;while(c.steps.some(o=>Math.abs(o.x-s.x)<SW&&Math.abs(o.y-y)<SW))y+=100;
  const t={id:uid('t'),x:s.x,y:s.y+50,cond:'1',up:[s.id],dn:[],cmt:''},n={id:uid('s'),n:nextN(),init:false,x:s.x,y,acts:'',cmt:''};if(y-s.y>100)t.y=y-50;t.dn=[n.id];c.trans.push(t);c.steps.push(n);ED.sel={k:'t',id:t.id};changed()}
 cv.addEventListener('keydown',e=>{if((e.key==='Delete'||e.key==='Backspace')&&ED.sel&&e.target===cv){e.preventDefault();del()}});
 /* dibujo */
 function geom(){const c=CH(),S=new Map(c.steps.map(s=>[s.id,s]));return{c,S}}
 function linkPath(a,b,side,rx){// de (a.x,a.y) hacia abajo hasta (b.x,b.y)
  if(b[1]>=a[1]+8){const my=(a[1]+b[1])/2;return`M${a[0]},${a[1]}V${my}H${b[0]}V${b[1]}`}
  // retorno hacia arriba: baja, va a un lado (a la derecha si viene de la derecha), sube y entra por arriba
  const x=rx!=null&&a[0]>b[0]+10?rx+(side||0):Math.min(a[0],b[0])-SW-70-(side||0);return`M${a[0]},${a[1]}V${a[1]+14}H${x}V${b[1]-14}H${b[0]}V${b[1]}`}
 const txW=t=>Math.max(...String(t.cond||'').split('\n').map(l=>l.length*7.9))+(t.cmt?String(t.cmt).length*6.7+14:0);
 function render(){renderTabs();host.querySelectorAll('.gf-tb [data-m]').forEach(b=>b.setAttribute('aria-pressed',b.dataset.m===ED.mode));
  const{c,S}=geom(),E=opts.engine&&opts.engine(),act=E&&E.run?E.act:new Set(),ok=E&&E.run?E.ok:new Set(),bad=new Set((ED.errs||[]).map(x=>x.id).filter(Boolean));
  let maxX=600,maxY=400;for(const s of c.steps){maxX=Math.max(maxX,s.x+420);maxY=Math.max(maxY,s.y+160)}for(const t of c.trans){maxX=Math.max(maxX,t.x+420);maxY=Math.max(maxY,t.y+120)}
  const z=ED.zoom;svg.setAttribute('width',maxX*z);svg.setAttribute('height',maxY*z);svg.setAttribute('viewBox',`0 0 ${maxX} ${maxY}`);
  let h=`<defs><marker id="gfA" viewBox="0 0 10 10" refX="5" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0,0L10,5L0,10z" fill="currentColor"/></marker><pattern id="gfG" width="${G}" height="${G}" patternUnits="userSpaceOnUse"><circle cx="1" cy="1" r="0.9" fill="var(--line)"/></pattern></defs><rect width="100%" height="100%" fill="url(#gfG)" data-bg="1"/>`;
  // uniones
  let back=0;
  for(const t of c.trans){const ups=t.up.map(id=>S.get(id)).filter(Boolean),dns=t.dn.map(id=>S.get(id)).filter(Boolean);
   const top=[t.x,t.y-12],bot=[t.x,t.y+12];
   if(ups.length>1){const yb=t.y-26,xs=[...ups.map(s=>s.x),t.x];h+=`<line class="dbl" x1="${Math.min(...xs)-8}" x2="${Math.max(...xs)+8}" y1="${yb}" y2="${yb}"/><line class="dbl" x1="${Math.min(...xs)-8}" x2="${Math.max(...xs)+8}" y1="${yb+4}" y2="${yb+4}"/><path class="lk" d="M${t.x},${yb+4}V${top[1]}"/>`;
    for(const s of ups)h+=`<path class="lk" d="${s.y+SW/2<yb?`M${s.x},${s.y+SW/2}V${yb}`:linkPath([s.x,s.y+SW/2],[s.x,yb],back+=8)}"/>`}
   else for(const s of ups){const up=s.y+SW/2>top[1];h+=`<path class="lk" d="${linkPath([s.x,s.y+SW/2],top,up?(back+=10):null)}"${up?' marker-end="url(#gfA)" style="color:var(--ink)"':''}/>`}
   if(dns.length>1){const yb=t.y+26,xs=[...dns.map(s=>s.x),t.x];h+=`<path class="lk" d="M${t.x},${bot[1]}V${yb}"/><line class="dbl" x1="${Math.min(...xs)-8}" x2="${Math.max(...xs)+8}" y1="${yb}" y2="${yb}"/><line class="dbl" x1="${Math.min(...xs)-8}" x2="${Math.max(...xs)+8}" y1="${yb+4}" y2="${yb+4}"/>`;
    for(const s of dns)h+=`<path class="lk" d="${s.y-SW/2>yb+4?`M${s.x},${yb+4}V${s.y-SW/2}`:linkPath([s.x,yb+4],[s.x,s.y-SW/2],back+=8)}"/>`}
   else for(const s of dns){const up=s.y-SW/2<bot[1];h+=`<path class="lk" d="${linkPath(bot,[s.x,s.y-SW/2],up?(back+=10):null,t.x+TW/2+16+txW(t))}"${up?' marker-end="url(#gfA)" style="color:var(--ink)"':''}/>`}}
  // transiciones
  for(const t of c.trans){const cls=['tr',ED.sel&&ED.sel.k==='t'&&ED.sel.id===t.id?'sel':'',ok.has(t.id)?'ok':t.up.length&&t.up.every(id=>act.has(id))?'val':'',bad.has(t.id)?'bad':''].join(' ');
   const lines=String(t.cond||'').split('\n');h+=`<g class="${cls}" data-t="${t.id}"><rect x="${t.x-TW/2-6}" y="${t.y-12}" width="${TW+12}" height="24" fill="transparent"/><line class="b" x1="${t.x-TW/2}" x2="${t.x+TW/2}" y1="${t.y}" y2="${t.y}"/><line class="lk" x1="${t.x}" x2="${t.x}" y1="${t.y-12}" y2="${t.y+12}"/>`+
    lines.map((l,i)=>`<text x="${t.x+TW/2+8}" y="${t.y+5+(i-(lines.length-1)/2)*15}"><tspan class="notr">${esc(l)}</tspan>${t.cmt&&i===lines.length-1?`<tspan class="lb" dx="10">(${esc(t.cmt)})</tspan>`:''}</text>`).join('')+`</g>`}
  // etapas y acciones
  for(const s of c.steps){const on=act.has(s.id),cls=['stp',on?'act':'',ED.sel&&ED.sel.k==='s'&&ED.sel.id===s.id?'sel':'',bad.has(s.id)?'bad':''].join(' ');
   h+=`<g class="${cls}" data-s="${s.id}"><rect class="o" x="${s.x-SW/2}" y="${s.y-SW/2}" width="${SW}" height="${SW}"/>${s.init?`<rect x="${s.x-SW/2+4}" y="${s.y-SW/2+4}" width="${SW-8}" height="${SW-8}" fill="none"/>`:''}<text class="n notr" x="${s.x}" y="${s.y+5}" text-anchor="middle">${s.n}</text>${on?`<circle class="tok" cx="${s.x}" cy="${s.y+SW/2-8}" r="4"/>`:''}`;
   const al=String(s.acts||'').split('\n').filter(l=>l.trim());
   if(al.length){const w=Math.max(70,...al.map(l=>l.length*7.6+12)),hh=al.length*18+6;h+=`<line class="lk" x1="${s.x+SW/2}" x2="${s.x+SW/2+16}" y1="${s.y}" y2="${s.y}"/><g class="acb${on?' on':''}"><rect x="${s.x+SW/2+16}" y="${s.y-hh/2}" width="${w}" height="${hh}"/>`+
    al.map((l,i)=>`<line class="lk" x1="${s.x+SW/2+16}" x2="${s.x+SW/2+16+w}" y1="${s.y-hh/2+i*18+3}" y2="${s.y-hh/2+i*18+3}" style="${i?'':'display:none'}"/><text class="notr" x="${s.x+SW/2+22}" y="${s.y-hh/2+i*18+17}">${esc(l)}</text>`).join('')+`</g>`}
   if(s.cmt)h+=`<text x="${s.x+SW/2+5}" y="${s.y-SW/2-4}" style="font-size:11px;fill:var(--mut);font-family:system-ui,sans-serif">${esc(s.cmt)}</text>`;h+=`</g>`}
  if(ED.linkFrom){const o=ED.linkFrom.k==='s'?S.get(ED.linkFrom.id):trOf(ED.linkFrom.id);if(o)h+=`<rect class="hl" x="${o.x-SW/2-5}" y="${o.y-SW/2-5}" width="${SW+10}" height="${SW+10}"/>`}
  svg.innerHTML=h;renderPr();renderErr()}
 function renderErr(){errB.innerHTML=(ED.errs||[]).filter(e=>!e.ch||e.ch===CH().name||!CH()).map(e=>`<div>⚠ ${esc(e.msg)}</div>`).join('')}
 function symHelp(){const L=opts.symList?opts.symList():[];return L.length?`<table>${L.map(([n,r,t])=>`<tr><td><code class="notr">${esc(n)}</code></td><td class="notr">${esc(r)}</td><td>${esc(t)}</td></tr>`).join('')}</table>`:''}
 function renderPr(){if(document.activeElement&&pr.contains(document.activeElement)&&document.activeElement.matches('textarea,input[type=text],input[type=number]'))return;
  if(ED.help||!ED.sel){const ch=CH();pr.innerHTML=`<div class="gf-help"><h4>Grafcet <span class="notr">${esc(ch.name)}</span></h4><label>Comentario</label><input type="text" data-g="cmt" value="${esc(ch.cmt||'')}" maxlength="30"${ro()?' disabled':''}>
   ${P().charts.length>1&&!ro()?`<div class="row"><button class="btn" data-g="del">Borrar este grafcet</button></div>`:''}<h4 style="margin-top:14px">GRAFCET</h4><p>Cada pestaña es un grafcet. Todos funcionan a la vez (en paralelo) y pueden leer las etapas de los otros con <code>X12</code> o forzarlos.</p>
   <p><b>Receptividades</b> (debajo de cada transición):</p><table><tr><td><code>&amp;</code> <code>*</code> <code>·</code></td><td>Y</td></tr><tr><td><code>|</code> <code>+</code></td><td>O</td></tr><tr><td><code>!</code> <code>/</code> <code>NOT</code></td><td>NO</td></tr><tr><td><code>↑I1.0</code> <code>RE I1.0</code></td><td>flanco de subida</td></tr><tr><td><code>↓I1.0</code> <code>FE I1.0</code></td><td>flanco de bajada</td></tr><tr><td><code>t/X3/2s</code></td><td>la etapa 3 lleva 2 s activa</td></tr><tr><td><code>X12</code></td><td>la etapa 12 está activa</td></tr><tr><td><code>C1 &gt;= 3</code></td><td>comparación de un contador</td></tr><tr><td><code>1</code></td><td>siempre verdadera</td></tr></table>
   <p><b>Acciones</b> (una por línea, en la etapa):</p><table><tr><td><code>Q0.0</code></td><td>continua: vale 1 mientras la etapa está activa</td></tr><tr><td><code>Q0.0 ? I0.1</code></td><td>condicional (también <code>Q0.0 si I0.1</code>)</td></tr><tr><td><code>S Q0.4</code> / <code>R Q0.4</code></td><td>memorizada: activa o desactiva al entrar en la etapa</td></tr><tr><td><code>C1 := C1 + 1</code></td><td>asignación al activarse la etapa</td></tr><tr><td><code>↓ C1 := 0</code></td><td>asignación al desactivarse</td></tr><tr><td><code>F/G2:{10}</code></td><td>forzado: G2 queda en la etapa 10 mientras esta etapa esté activa (<code>{}</code> todas inactivas, <code>{*}</code> congelado)</td></tr></table>
   <p>Variables: <code>I0.0</code>…<code>I1.7</code>, <code>Q0.0</code>…<code>Q1.7</code>, marcas <code>M0</code>…<code>M63</code>, contadores <code>C0</code>…<code>C15</code>, etapas <code>X</code>n, y los símbolos de la estación:</p>${symHelp()}
   <p class="hint">Doble línea debajo de una transición = divergencia en Y (varias etapas a la vez). Varias transiciones debajo de una etapa = divergencia en O. Con «Unir» puedes hacer bucles hacia arriba.</p></div>`;return}
  const dis=ro()?' disabled':'';
  if(ED.sel.k==='s'){const s=stepOf(ED.sel.id);if(!s){ED.sel=null;renderPr();return}
   pr.innerHTML=`<h4>Etapa <span class="notr">X${s.n}</span></h4><label>Número</label><input type="number" data-f="n" value="${s.n}" min="0" max="999"${dis}>
    <label class="chk"><input type="checkbox" data-f="init"${s.init?' checked':''}${dis}> Etapa inicial</label>
    <label>Acciones (una por línea)</label><textarea data-f="acts" spellcheck="false" class="notr"${dis}>${esc(s.acts||'')}</textarea>
    <label>Comentario</label><input type="text" data-f="cmt" value="${esc(s.cmt||'')}" maxlength="40"${dis}>
    <div class="err">${esc((ED.errs||[]).filter(e=>e.id===s.id).map(e=>e.msg).join('\n'))}</div>
    <div class="row"><button class="btn" data-pa="next"${dis}>＋ Etapa siguiente</button><button class="btn" data-pa="par"${dis} title="Añade una transición con dos etapas en paralelo (divergencia en Y)">＋ Rama en Y</button></div>
    <p class="hint">Ejemplos: <code>Cinta_adelante</code> · <code>Separador ? B_medio</code> · <code>S Corredera</code></p>`}
  else{const t=trOf(ED.sel.id);if(!t){ED.sel=null;renderPr();return}const nm=id=>{const s=CH().steps.find(x=>x.id===id);return s?'X'+s.n:'?'};
   pr.innerHTML=`<h4>Transición</h4><label>Receptividad</label><textarea data-f="cond" spellcheck="false" class="notr" style="min-height:60px"${dis}>${esc(t.cond||'')}</textarea>
    <label>Comentario</label><input type="text" data-f="cmt" value="${esc(t.cmt||'')}" maxlength="40"${dis}>
    <div class="err">${esc((ED.errs||[]).filter(e=>e.id===t.id).map(e=>e.msg).join('\n'))}</div>
    <label>Etapas anteriores</label><div class="row">${t.up.map(id=>`<button class="btn" data-un="up:${id}"${dis} title="Quitar la unión">${nm(id)} ✕</button>`).join('')||'<span class="hint">ninguna</span>'}</div>
    <label>Etapas siguientes</label><div class="row">${t.dn.map(id=>`<button class="btn" data-un="dn:${id}"${dis} title="Quitar la unión">${nm(id)} ✕</button>`).join('')||'<span class="hint">ninguna</span>'}</div>
    <p class="hint">Ejemplos: <code>B_inicio &amp; !Almacen_vacio</code> · <code>↑Marcha</code> · <code>t/X3/2s</code></p>`}}
 pr.addEventListener('input',e=>{if(e.target.dataset.g==='cmt'&&!ro()){CH().cmt=e.target.value;changed(false);renderTabs();return}const f=e.target.dataset.f;if(!f||ro())return;const o=ED.sel.k==='s'?stepOf(ED.sel.id):trOf(ED.sel.id);if(!o)return;
  if(f==='n'){const v=parseInt(e.target.value);if(!Number.isInteger(v)||v<0)return;o.n=v}else if(f==='init')o.init=e.target.checked;else o[f]=e.target.value;changed()});
 pr.addEventListener('focusout',()=>setTimeout(()=>{if(!pr.contains(document.activeElement))render()},0));
 pr.addEventListener('click',e=>{const b=e.target.closest('button');if(!b||ro())return;
  if(b.dataset.g==='del'){if(!b.dataset.ok){b.dataset.ok=1;b.textContent=T('¿Seguro? Pulsa otra vez');return}P().charts.splice(ED.ci,1);ED.ci=0;ED.sel=null;changed();return}if(b.dataset.pa==='next')addNext();
  if(b.dataset.pa==='par'){const c=CH(),s=stepOf(ED.sel.id);const t={id:uid('t'),x:s.x,y:s.y+50,cond:'1',up:[s.id],dn:[],cmt:''};const a={id:uid('s'),n:nextN(),init:false,x:s.x-60,y:s.y+110,acts:'',cmt:''};c.steps.push(a);const b2={id:uid('s'),n:nextN(),init:false,x:s.x+100,y:s.y+110,acts:'',cmt:''};c.steps.push(b2);t.dn=[a.id,b2.id];c.trans.push(t);ED.sel={k:'t',id:t.id};changed()}
  if(b.dataset.un){const[k,id]=b.dataset.un.split(':'),t=trOf(ED.sel.id);t[k]=t[k].filter(x=>x!==id);changed()}});
 /* ratón */
 const pt=e=>{const r=svg.getBoundingClientRect();return[(e.clientX-r.left)/ED.zoom,(e.clientY-r.top)/ED.zoom]};
 svg.addEventListener('pointerdown',e=>{cv.focus({preventScroll:true});const p=pt(e),gs=e.target.closest('[data-s]'),gt=e.target.closest('[data-t]');const hit=gs?{k:'s',id:gs.dataset.s}:gt?{k:'t',id:gt.dataset.t}:null;const c=CH();
  if(ED.mode==='step'&&!hit){if(ro())return;const s={id:uid('s'),n:nextN(),init:!c.steps.length,x:snap(p[0]),y:snap(p[1]),acts:'',cmt:''};c.steps.push(s);ED.sel={k:'s',id:s.id};ED.mode='sel';changed();return}
  if(ED.mode==='trans'&&!hit){if(ro())return;const t={id:uid('t'),x:snap(p[0]),y:snap(p[1]),cond:'1',up:[],dn:[],cmt:''};c.trans.push(t);ED.sel={k:'t',id:t.id};ED.mode='link';ED.linkFrom=null;changed();return}
  if(ED.mode==='link'){if(!hit){ED.linkFrom=null;render();return}if(ro())return;
   if(!ED.linkFrom){ED.linkFrom=hit;ED.sel=hit;render();return}const a=ED.linkFrom,b=hit;ED.linkFrom=null;
   if(a.k==='s'&&b.k==='t'){const t=trOf(b.id);if(!t.up.includes(a.id))t.up.push(a.id)}else if(a.k==='t'&&b.k==='s'){const t=trOf(a.id);if(!t.dn.includes(b.id))t.dn.push(b.id)}
   else if(a.k==='s'&&b.k==='s'&&a.id!==b.id){const s1=stepOf(a.id),s2=stepOf(b.id);const t={id:uid('t'),x:s1.x,y:s2.y>s1.y?snap((s1.y+s2.y)/2):s1.y+50,cond:'1',up:[a.id],dn:[b.id],cmt:''};c.trans.push(t);ED.sel={k:'t',id:t.id}}
   ED.sel=ED.sel||b;changed();return}
  ED.sel=hit;if(hit&&!ro()){const o=hit.k==='s'?stepOf(hit.id):trOf(hit.id);ED.drag={o,dx:p[0]-o.x,dy:p[1]-o.y,moved:false};try{svg.setPointerCapture(e.pointerId)}catch{}}render()});
 svg.addEventListener('pointermove',e=>{if(!ED.drag)return;const p=pt(e),d=ED.drag,nx=snap(p[0]-d.dx),ny=snap(p[1]-d.dy);if(nx!==d.o.x||ny!==d.o.y){d.o.x=Math.max(G*2,nx);d.o.y=Math.max(G*2,ny);d.moved=true;render()}});
 svg.addEventListener('pointerup',()=>{if(ED.drag&&ED.drag.moved)changed(false);ED.drag=null});
 svg.addEventListener('dblclick',e=>{const ta=pr.querySelector('textarea');if(ta)ta.focus()});
 ED.render=render;ED.setErrs=errs=>{ED.errs=errs;render()};
 ED.live=()=>{if(!ED.drag)render()};  // el panel no se rehace mientras se escribe en él
 ED.select=(ci)=>{ED.ci=ci;ED.sel=null;render()};
 render();return ED}
return{parseBool,parseNum,parseAct,compile,Engine,Editor,newChart,norm,uid,GErr}})();
