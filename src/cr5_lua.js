/* ================= Lua para el CR5: compilador de un subconjunto de Lua 5.3 a JavaScript asíncrono (v20) ================= */
// Los programas de los cobots de esta familia se escriben en Lua (también los que generan los bloques). Aquí se traduce el
// código a una función async: cada sentencia llama antes a __L(línea) (resaltar la línea, pausa, paso a paso, parada) y cada
// llamada se espera con await, así las órdenes de movimiento y Sleep bloquean como en el robot.
// Soportado: local, if/elseif/else, while, repeat…until, for numérico y for … in pairs/ipairs, function (también local y
// anónimas), return, break, goto continue, tablas {…} con campos, # .. y operadores de Lua. No soportado: «...», metatablas, corrutinas. Biblioteca: math, string (patrones de Lua), table, os.time/clock, pcall, select.
const LUA=(()=>{
const KW=new Set('and break do else elseif end false for function goto if in local nil not or repeat return then true until while'.split(' '));
function lex(src){const t=[];let i=0,line=1;const n=src.length;const err=m=>{const e=new Error(m);e.line=line;throw e};
 while(i<n){const c=src[i];
  if(c==='\n'){line++;i++;continue}if(/\s/.test(c)){i++;continue}
  if(c==='-'&&src[i+1]==='-'){if(src[i+2]==='['){const m=/^\[(=*)\[/.exec(src.slice(i+2,i+40));if(m){const cl=']'+m[1]+']',j=src.indexOf(cl,i+2+m[0].length);if(j<0)err('comentario sin cerrar');line+=(src.slice(i,j).match(/\n/g)||[]).length;i=j+cl.length;continue}}
   while(i<n&&src[i]!=='\n')i++;continue}
  if(/[A-Za-z_]/.test(c)){let j=i;while(j<n&&/[A-Za-z0-9_]/.test(src[j]))j++;const w=src.slice(i,j);t.push({k:KW.has(w)?w:'name',v:w,line});i=j;continue}
  if(/[0-9]/.test(c)||(c==='.'&&/[0-9]/.test(src[i+1]||''))){const m=/^(0[xX][0-9a-fA-F]+|(\d+\.?\d*|\.\d+)([eE][-+]?\d+)?)/.exec(src.slice(i,i+60));t.push({k:'num',v:Number(m[0]),line});i+=m[0].length;continue}
  if(c==='"'||c==="'"){let j=i+1,s='';while(j<n&&src[j]!==c){if(src[j]==='\n')err('cadena sin cerrar');if(src[j]==='\\'){const e=src[j+1];s+={n:'\n',t:'\t',r:'\r','\\':'\\','"':'"',"'":"'"}[e]??e;j+=2;continue}s+=src[j++]}
   if(j>=n)err('cadena sin cerrar');t.push({k:'str',v:s,line});i=j+1;continue}
  if(c==='['&&/^\[=*\[/.test(src.slice(i,i+40))){const m=/^\[(=*)\[/.exec(src.slice(i,i+40)),cl=']'+m[1]+']',j=src.indexOf(cl,i);if(j<0)err('cadena sin cerrar');let s=src.slice(i+m[0].length,j);if(s[0]==='\n')s=s.slice(1);t.push({k:'str',v:s,line});line+=(src.slice(i,j).match(/\n/g)||[]).length;i=j+cl.length;continue}
  const o=['...','==','~=','<=','>=','..','::','//'].find(x=>src.startsWith(x,i));if(o){t.push({k:o,v:o,line});i+=o.length;continue}
  if('+-*/%^#<>=(){}[];:,.'.includes(c)){t.push({k:c,v:c,line});i++;continue}
  err(`símbolo inesperado «${c}»`)}
 t.push({k:'eof',v:'',line});return t}
const BIN={or:[1,1],and:[2,2],'<':[3,3],'>':[3,3],'<=':[3,3],'>=':[3,3],'~=':[3,3],'==':[3,3],'..':[9,8],'+':[10,10],'-':[10,10],'*':[11,11],'/':[11,11],'//':[11,11],'%':[11,11],'^':[14,13]},UN=12;
function compile(src){const T=lex(src);let p=0,uid=0,fn={temps:[]},isCall=false,lastCall=false;const scopes=[];
 const toM=c=>c.replace(/^\(await __call\(/,'(await __callm(').replace(/^\(await __mcall\(/,'(await __mcallm('),toR=c=>c.replace(/^\(await __call\(/,'(await __callr(').replace(/^\(await __mcall\(/,'(await __mcallr(');
 const expand=(vals,n)=>{if(vals.length>=n||!lastCall)return{pre:'',vals};const t=tmp(),k=vals.length-1,o=vals.slice(0,k);for(let i=0;i<n-k;i++)o.push(`${t}[${i}]`);return{pre:`${t}=${toM(vals[k])};`,vals:o}};
 const is=k=>T[p].k===k,acc=k=>{if(T[p].k===k){p++;return true}return false};
 const fail=(m,tk=T[p])=>{const e=new Error(m);e.line=tk.line;throw e};
 const need=(k,w)=>{if(T[p].k!==k)fail(`se esperaba «${w||k}» cerca de «${T[p].v||'fin del programa'}»`);return T[p++]};
 const look=n=>{for(let i=scopes.length-1;i>=0;i--)if(scopes[i].has(n))return scopes[i].get(n);return null};
 const decl=n=>{const j=n+'$'+(++uid);scopes[scopes.length-1].set(n,j);return j};
 const tmp=()=>{const t='$t'+(++uid);fn.temps.push(t);return t};
 const ref=n=>look(n)||`G[${JSON.stringify(n)}]`;
 const END=['end','else','elseif','until','eof'];
 function block(stop){scopes.push(new Map());let o='';while(!stop.includes(T[p].k))o+=stat();scopes.pop();return o}
 function assign(t,v){if(t.name&&!t.obj)return(look(t.name)||`G[${JSON.stringify(t.name)}]`)+'='+v;if(t.obj)return`__set(${t.obj},${t.key},${v})`;fail('no se puede asignar a esta expresión')}
 function stat(){const tk=T[p],ln=tk.line,H=`await __L(${ln});`;
  switch(tk.k){
  case ';':p++;return'';
  case '::':p++;need('name');need('::');return'';
  case 'break':p++;return H+'break;\n';
  case 'goto':{p++;const n=need('name').v;if(n!=='continue')fail('solo se admite «goto continue»',tk);return H+'continue;\n'}
  case 'do':{p++;const b=block(['end']);need('end');return`{${b}}\n`}
  case 'while':{p++;const c=expr();need('do');const b=block(['end']);need('end');return`while((await __L(${ln})),__T(${c})){${b}}\n`}
  case 'repeat':{p++;scopes.push(new Map());let b='';while(!is('until')){if(is('eof'))fail('falta «until»');b+=stat()}need('until');const c=expr();scopes.pop();return`while(true){await __L(${ln});${b}if(__T(${c}))break;}\n`}
  case 'if':{p++;const c=expr();need('then');let o=`${H}if(__T(${c})){${block(['elseif','else','end'])}}`;
   while(is('elseif')){p++;const c2=expr();need('then');o+=`else if(__T(${c2})){${block(['elseif','else','end'])}}`}
   if(acc('else'))o+=`else{${block(['end'])}}`;need('end');return o+'\n'}
  case 'for':{p++;const n1=need('name').v;
   if(acc('=')){const a=expr();need(',');const b=expr();let c='1';if(acc(','))c=expr();need('do');const s=tmp(),e=tmp(),st=tmp(),iv=tmp();
    scopes.push(new Map());const j=decl(n1);const body=block(['end']);scopes.pop();need('end');
    return`${H}${s}=__n(${a});${e}=__n(${b});${st}=__n(${c});for(${iv}=${s};${st}>0?${iv}<=${e}:${iv}>=${e};${iv}+=${st}){let ${j}=${iv};await __L(${ln});${body}}\n`}
   const names=[n1];while(acc(','))names.push(need('name').v);need('in');const it=explist();need('do');scopes.push(new Map());const js=names.map(decl);const body=block(['end']);scopes.pop();need('end');
   return`${H}for(const [${js.join(',')}] of __iter(${it[0]})){await __L(${ln});${body}}\n`}
  case 'function':{p++;const n=need('name').v,path=[];while(acc('.'))path.push(need('name').v);if(is(':'))fail('las funciones con «:» no están soportadas');const f=funcbody();
   if(!path.length)return`${H}${ref(n)}=${f};\n`;let o=ref(n);for(let i=0;i<path.length-1;i++)o=`__idx(${o},${JSON.stringify(path[i])})`;return`${H}__set(${o},${JSON.stringify(path.at(-1))},${f});\n`}
  case 'local':{p++;if(acc('function')){const n=need('name').v,j=decl(n);return`${H}let ${j};${j}=${funcbody()};\n`}
   const names=[need('name').v];while(acc(','))names.push(need('name').v);let vals=[],pre='';if(acc('=')){vals=explist();({pre,vals}=expand(vals,names.length))}const js=names.map(decl);
   return`${H}${pre}let ${js.map((j,i)=>`${j}=${vals[i]??'undefined'}`).join(',')};${vals.slice(names.length).map(v=>v+';').join('')}\n`}
  case 'return':{p++;let e='undefined';if(!END.includes(T[p].k)&&!is(';')){const v=explist();e=v.length>1?`__MR([${v.join(',')}])`:lastCall?toR(v[0]):v[0]}acc(';');return`${H}return ${e};\n`}
  default:{const e=suffixed();
   if(is('=')||is(',')){const ts=[e];while(acc(','))ts.push(suffixed());need('=');let vals=explist(),pre='';if(ts.length===1)return H+assign(ts[0],vals[0])+';\n';({pre,vals}=expand(vals,ts.length));
    const tv=vals.map(()=>tmp());return H+pre+vals.map((v,i)=>`${tv[i]}=${v};`).join('')+ts.map((t,i)=>assign(t,tv[i]??'undefined')+';').join('')+'\n'}
   if(!e.call)fail(`sentencia no válida cerca de «${tk.v}»`,tk);return H+e.code+';\n'}}}
 function explist(){const a=[expr()];let c=isCall;while(acc(',')){a.push(expr());c=isCall}lastCall=c;return a}
 function args(){if(is('str'))return[JSON.stringify(T[p++].v)];if(is('{'))return[table()];need('(');if(acc(')'))return[];const a=explist(),lc=lastCall;need(')');if(lc)a[a.length-1]='...'+toM(a[a.length-1]);return a}
 function primary(){const tk=T[p];if(tk.k==='name'){p++;return{code:ref(tk.v),name:tk.v}}if(acc('(')){const e=expr();need(')');return{code:`(${e})`}}fail(`expresión no válida cerca de «${tk.v||'fin del programa'}»`)}
 function suffixed(){let e=primary();for(;;){
   if(acc('.')){const k=JSON.stringify(need('name').v);e={code:`__idx(${e.code},${k})`,obj:e.code,key:k,name:JSON.parse(k)};continue}
   if(acc('[')){const k=expr();need(']');e={code:`__idx(${e.code},${k})`,obj:e.code,key:k};continue}
   if(is(':')){p++;const m=need('name').v;const a=args();e={code:`(await __mcall(${e.code},${JSON.stringify(m)},[${a.join(',')}]))`,call:true};continue}
   if(is('(')||is('{')||is('str')){const nm=e.name||'?';const a=args();e={code:`(await __call(${e.code},[${a.join(',')}],${JSON.stringify(nm)}))`,call:true};continue}
   return e}}
 function table(){need('{');const arr=[],kv=[];let lac=false;while(!is('}')){lac=false;if(acc('[')){const k=expr();need(']');need('=');kv.push(`[${k},${expr()}]`)}
   else if(is('name')&&T[p+1].k==='='){const k=JSON.stringify(T[p].v);p+=2;kv.push(`[${k},${expr()}]`)}else{arr.push(expr());lac=isCall}if(!acc(',')&&!acc(';'))break}
  need('}');if(lac)arr[arr.length-1]='...'+toM(arr[arr.length-1]);return`__tab([${arr.join(',')}],[${kv.join(',')}])`}
 function funcbody(){need('(');const ps=[];if(!is(')')){do{if(is('...'))fail('«...» no está soportado');ps.push(need('name').v)}while(acc(','))}need(')');
  const sv=fn;fn={temps:[]};scopes.push(new Map());const js=ps.map(decl);const body=block(['end']);scopes.pop();need('end');const tm=fn.temps;fn=sv;
  return`(async function(${js.join(',')}){${tm.length?'let '+tm.join(',')+';':''}${body}})`}
 function simple(){const tk=T[p];isCall=false;switch(tk.k){case'num':p++;return String(tk.v);case'str':p++;return JSON.stringify(tk.v);case'nil':p++;return'undefined';case'true':p++;return'true';case'false':p++;return'false';
  case'{':{const r=table();isCall=false;return r}case'function':{p++;const r=funcbody();isCall=false;return r}case'...':fail('«...» no está soportado')}const e=suffixed();isCall=!!e.call&&(e.code.startsWith('(await __call(')||e.code.startsWith('(await __mcall('));return e.code}
 function bin(op,a,b){switch(op){case'or':{const t=tmp();return`(__T(${t}=${a})?${t}:${b})`}case'and':{const t=tmp();return`(__T(${t}=${a})?${b}:${t})`}
  case'==':return`(${a}===${b})`;case'~=':return`(${a}!==${b})`;case'<':case'>':case'<=':case'>=':return`__cmp(${a},${b},'${op}')`;
  case'..':return`__cat(${a},${b})`;case'^':return`Math.pow(__n(${a}),__n(${b}))`;case'%':return`__mod(${a},${b})`;case'//':return`Math.floor(__n(${a})/__n(${b}))`;default:return`(__n(${a})${op}__n(${b}))`}}
 function expr(lim=0){let l,c=false;const tk=T[p];
  if(tk.k==='not'||tk.k==='-'||tk.k==='#'){p++;const o=expr(UN);l=tk.k==='not'?`(!__T(${o}))`:tk.k==='-'?`(-__n(${o}))`:`__len(${o})`}else{l=simple();c=isCall}
  for(;;){const op=T[p].k,b=BIN[op];if(!b||b[0]<=lim)break;p++;l=bin(op,l,expr(b[1]));c=false}isCall=c;return l}
 const body=block(['eof']);need('eof');
 const AF=Object.getPrototypeOf(async function(){}).constructor;
 return new AF('G','__rt',`const{__L,__T,__n,__cmp,__cat,__mod,__idx,__set,__call,__callm,__callr,__mcall,__mcallm,__mcallr,__tab,__len,__iter,__MR}=__rt;${fn.temps.length?'let '+fn.temps.join(',')+';':''}\n${body}`)}
/* ---- valores y biblioteca estándar ---- */
const ltype=v=>v==null?'nil':typeof v==='boolean'?'boolean':typeof v==='number'?'number':typeof v==='string'?'string':typeof v==='function'?'function':'table';
const fmtN=v=>Number.isInteger(v)?String(v):Number.isFinite(v)?String(+v.toPrecision(14)):v>0?'inf':v<0?'-inf':'nan';
const tostr=v=>v==null?'nil':typeof v==='number'?fmtN(v):typeof v==='string'?v:typeof v==='boolean'?String(v):typeof v==='function'?'function: builtin':'table: 0x'+(tid(v)).toString(16).padStart(8,'0');
const TID=new WeakMap();let tidN=0x5a10;const tid=o=>{if(!TID.has(o))TID.set(o,tidN+=0x40);return TID.get(o)};
const __T=v=>v!==undefined&&v!==null&&v!==false;
function __n(v){if(typeof v==='number')return v;if(typeof v==='string'&&v.trim()!==''&&!isNaN(+v))return+v;throw new Error(`no se puede operar con un valor ${ltype(v)}`)}
function __cmp(a,b,op){if(typeof a!==typeof b||(typeof a!=='number'&&typeof a!=='string'))throw new Error(`no se puede comparar ${ltype(a)} con ${ltype(b)}`);return op==='<'?a<b:op==='>'?a>b:op==='<='?a<=b:a>=b}
function __cat(a,b){const s=v=>{if(typeof v==='string')return v;if(typeof v==='number')return fmtN(v);throw new Error(`no se puede concatenar un valor ${ltype(v)}`)};return s(a)+s(b)}
function __mod(a,b){a=__n(a);b=__n(b);return a-Math.floor(a/b)*b}
const STR={};
function __idx(o,k){if(o==null)throw new Error(`se intenta indexar un valor nil (campo «${tostr(k)}»)`);if(typeof o==='string')return STR[k];if(typeof o!=='object'&&typeof o!=='function')throw new Error(`se intenta indexar un valor ${ltype(o)}`);return o[k]}
function __set(o,k,v){if(o==null||typeof o!=='object')throw new Error(`se intenta indexar un valor ${ltype(o)}`);if(k==null)throw new Error('índice de tabla nil');if(v===undefined)delete o[k];else o[k]=v}
class MRet{constructor(v){this.v=v}}const __MR=v=>new MRet(v);
async function __callr(f,a,n){if(typeof f!=='function')throw new Error(`se intenta llamar a «${n}», que es ${ltype(f)}`);return await f(...a)}
async function __call(f,a,n){const r=await __callr(f,a,n);return r instanceof MRet?r.v[0]:r}
async function __callm(f,a,n){const r=await __callr(f,a,n);return r instanceof MRet?r.v:[r]}
async function __mcall(o,m,a){const f=typeof o==='string'?STR[m]:o&&o[m];return __call(f,[o,...a],m)}
async function __mcallm(o,m,a){const f=typeof o==='string'?STR[m]:o&&o[m];return __callm(f,[o,...a],m)}
async function __mcallr(o,m,a){const f=typeof o==='string'?STR[m]:o&&o[m];return __callr(f,[o,...a],m)}
function __tab(arr,kv){const t={};arr.forEach((v,i)=>{if(v!==undefined)t[i+1]=v});for(const[k,v]of kv)if(v!==undefined)t[k]=v;return t}
function __len(v){if(typeof v==='string')return v.length;if(v&&typeof v==='object'){let n=0;while(v[n+1]!==undefined)n++;return n}throw new Error(`no se puede obtener la longitud de un valor ${ltype(v)}`)}
function __iter(v){if(v&&v.__it)return v.__it;throw new Error('el bucle «for … in» necesita pairs(t) o ipairs(t)')}
const key=k=>/^-?\d+$/.test(k)?+k:k;
function sfmt(f,...a){let i=0;return String(f).replace(/%([-+ 0#]*)(\d*)(?:\.(\d+))?([diouxXeEfgGqsc%])/g,(m,fl,w,pr,c)=>{if(c==='%')return'%';const v=a[i++];let s;
 switch(c){case'd':case'i':s=String(Math.trunc(__n(v)));break;case'f':s=__n(v).toFixed(pr==null?6:+pr);break;case'e':case'E':s=__n(v).toExponential(pr==null?6:+pr);if(c==='E')s=s.toUpperCase();break;
  case'g':case'G':s=String(+__n(v).toPrecision(pr==null?6:+pr||1));break;case'x':s=Math.trunc(__n(v)).toString(16);break;case'X':s=Math.trunc(__n(v)).toString(16).toUpperCase();break;case'c':s=String.fromCharCode(__n(v));break;case'q':s=JSON.stringify(tostr(v));break;default:s=tostr(v);if(pr!=null)s=s.slice(0,+pr)}
 if(fl.includes('+')&&/[dif]/.test(c)&&!s.startsWith('-'))s='+'+s;if(w&&s.length<+w)s=fl.includes('-')?s.padEnd(+w):(fl.includes('0')&&!/[sc]/.test(c)?s.padStart(+w,'0'):s.padStart(+w));return s})}
const ssub=(s,i=1,j=-1)=>{s=String(s);const L=s.length;i=+i;j=+j;if(i<0)i=Math.max(1,L+i+1);if(i===0)i=1;if(j<0)j=L+j+1;if(j>L)j=L;return i>j?'':s.slice(i-1,j)};
Object.assign(STR,{len:s=>String(s).length,sub:ssub,upper:s=>String(s).toUpperCase(),lower:s=>String(s).toLowerCase(),rep:(s,n,sep='')=>Array(Math.max(0,Math.floor(n))).fill(String(s)).join(sep),format:sfmt,
 reverse:s=>[...String(s)].reverse().join(''),find:(s,p,i=1,plain)=>{const k=String(s).indexOf(String(p),Math.max(0,i-1));return k<0?undefined:k+1},byte:(s,i=1)=>String(s).charCodeAt(i-1),char:(...c)=>String.fromCharCode(...c)});

/* ---- biblioteca string de Lua (patrones de Lua traducidos a expresiones regulares) ---- */
function lpat(p){const C={a:'A-Za-z',d:'0-9',l:'a-z',s:' \\t\\n\\r\\f\\v',u:'A-Z',w:'A-Za-z0-9',x:'A-Fa-f0-9',p:'!-\\/:-@\\[-`{-~',c:'\\x00-\\x1f'},E=c=>/[\\^$.*+?()[\]{}|\/-]/.test(c)?'\\'+c:c;let o='',i=0,item=false;
 const cl=(d,inSet)=>{const k=d.toLowerCase();if(C[k]){if(d===k)return inSet?C[k]:'['+C[k]+']';if(inSet){if(k==='d')return'\\D';if(k==='s')return'\\S';throw new Error('patrón no soportado: %'+d+' dentro de […]')}return'[^'+C[k]+']'}return E(d)};
 while(i<p.length){const c=p[i];
  if(c==='%'){const d=p[i+1];if(d==null)throw new Error('patrón mal formado (termina en %)');if(d==='b'||d==='f')throw new Error('patrón %'+d+' no soportado');o+=/[1-9]/.test(d)?'\\'+d:cl(d,false);i+=2;item=true;continue}
  if(c==='['){let j=i+1,t='[';if(p[j]==='^'){t+='^';j++}let first=true;while(j<p.length&&(p[j]!==']'||first)){first=false;const e=p[j];if(e==='%'){t+=cl(p[j+1],true);j+=2;continue}if(e==='-'&&t.length>1&&p[j+1]!==']'){t+='-';j++;continue}t+=/[\\\]\[^-]/.test(e)?'\\'+e:e;j++}if(j>=p.length)throw new Error('patrón mal formado (falta ])');o+=t+']';i=j+1;item=true;continue}
  if(c==='-'&&item){o+='*?';i++;item=false;continue}
  if('*+?'.includes(c)&&item){o+=c;i++;item=false;continue}
  if(c==='^'&&i===0){o+='^';i++;continue}if(c==='$'&&i===p.length-1){o+='$';i++;continue}
  if(c==='.'){o+='[\\s\\S]';i++;item=true;continue}
  if(c==='('||c===')'){o+=c;i++;item=false;continue}
  o+=E(c);i++;item=true}
 return o}
const sI=(n,i,d)=>{i=i==null?d:Math.trunc(i);return i<0?Math.max(n+i+1,1):i===0?1:i};
function sFind(s,p,init,plain){s=tostr(s);p=tostr(p);const st=sI(s.length,init,1);if(st>s.length+1)return null;
 if(plain){const k=s.indexOf(p,st-1);return k<0?null:{i:k,e:k+p.length,c:[]}}
 let src=lpat(p),anch=false;if(src[0]==='^'){anch=true;src=src.slice(1)}const re=new RegExp(src,anch?'y':'g');re.lastIndex=st-1;const m=re.exec(s);if(!m)return null;return{i:m.index,e:m.index+m[0].length,c:m.slice(1),m:m[0]}}
function sFmt(f,...a){let k=0;return tostr(f).replace(/%([-+ #0]*)(\d*)(?:\.(\d+))?([diouxXeEfgGqsc%])/g,(m,fl,w,pr,t)=>{if(t==='%')return'%';let v=a[k++],r;
  switch(t){case'd':case'i':r=String(Math.trunc(+v));if(fl.includes('+')&&+v>=0)r='+'+r;break;case'u':r=String(Math.abs(Math.trunc(+v)));break;case'o':r=Math.trunc(+v).toString(8);break;case'x':r=Math.trunc(+v).toString(16);break;case'X':r=Math.trunc(+v).toString(16).toUpperCase();break;
   case'f':r=(+v).toFixed(pr==null?6:+pr);if(fl.includes('+')&&+v>=0)r='+'+r;break;case'e':case'E':r=(+v).toExponential(pr==null?6:+pr).replace(/e([+-])(\d)$/,'e$10$2');if(t==='E')r=r.toUpperCase();break;case'g':case'G':r=String(+(+v).toPrecision(pr==null?6:+pr||1));break;
   case'c':r=String.fromCharCode(+v);break;case'q':r='"'+tostr(v).replace(/\\/g,'\\\\').replace(/"/g,'\\"').replace(/\n/g,'\\n')+'"';break;default:r=tostr(v);if(pr!=null)r=r.slice(0,+pr)}
  if(w&&r.length<+w)r=fl.includes('-')?r.padEnd(+w):fl.includes('0')&&/[dioxXfeEgGu]/.test(t)?(r[0]==='-'||r[0]==='+'?r[0]+r.slice(1).padStart(+w-1,'0'):r.padStart(+w,'0')):r.padStart(+w);return r})}
const STRLIB={len:s=>tostr(s).length,upper:s=>tostr(s).toUpperCase(),lower:s=>tostr(s).toLowerCase(),reverse:s=>[...tostr(s)].reverse().join(''),
 rep:(s,n,sep)=>Array(Math.max(0,Math.trunc(+n)||0)).fill(tostr(s)).join(sep==null?'':tostr(sep)),
 sub:(s,i,j)=>{s=tostr(s);const n=s.length;let a=sI(n,i,1),b=j==null?n:Math.trunc(j);if(b<0)b=n+b+1;if(b>n)b=n;return a>b?'':s.slice(a-1,b)},
 byte:(s,i,j)=>{s=tostr(s);const a=sI(s.length,i,1),b=j==null?a:sI(s.length,j,a),o=[];for(let k=a;k<=b&&k<=s.length;k++)o.push(s.charCodeAt(k-1));return __MR(o)},char:(...c)=>String.fromCharCode(...c.map(Number)),
 find:(s,p,init,plain)=>{const r=sFind(s,p,init,__T(plain));return r?__MR([r.i+1,r.e,...r.c]):undefined},
 match:(s,p,init)=>{const r=sFind(s,p,init,false);return r?(r.c.length?__MR(r.c):r.m):undefined},
 gmatch:(s,p)=>{s=tostr(s);const re=new RegExp(lpat(tostr(p)),'g'),o=[];let m;while((m=re.exec(s))){o.push(m.length>1?m.slice(1):[m[0]]);if(!m[0].length)re.lastIndex++}return{__it:o}},
 gsub:async(s,p,rep,max)=>{s=tostr(s);const re=new RegExp(lpat(tostr(p)),'g');let out='',last=0,n=0,m;const lim=max==null?Infinity:+max;
  while(n<lim&&(m=re.exec(s))){const cap=m.length>1?m[1]:m[0];let r;if(typeof rep==='string'||typeof rep==='number')r=String(rep).replace(/%([0-9%])/g,(x,d)=>d==='%'?'%':d==='0'?m[0]:tostr(m[+d]??''));else if(typeof rep==='function')r=await __call(rep,m.length>1?m.slice(1):[m[0]],'gsub');else if(rep&&typeof rep==='object')r=rep[cap];
   if(r==null||r===false)r=m[0];out+=s.slice(last,m.index)+tostr(r);last=m.index+m[0].length;n++;if(!m[0].length){if(m.index<s.length)out+=s[m.index];last=m.index+1;re.lastIndex++}}
  return __MR([out+s.slice(last),n])},
 format:sFmt};
function stdlib(print){let seed=12345;
 const MATH={pi:Math.PI,huge:Infinity,floor:Math.floor,ceil:Math.ceil,abs:Math.abs,sqrt:Math.sqrt,sin:Math.sin,cos:Math.cos,tan:Math.tan,asin:Math.asin,acos:Math.acos,atan:(y,x)=>x==null?Math.atan(y):Math.atan2(y,x),
  exp:Math.exp,log:(x,b)=>b==null?Math.log(x):Math.log(x)/Math.log(b),max:Math.max,min:Math.min,fmod:(a,b)=>a%b,modf:x=>Math.trunc(x),tointeger:x=>Number.isInteger(x)?x:undefined,deg:x=>x*180/Math.PI,rad:x=>x*Math.PI/180,
  random:(m,n)=>{const r=Math.random();if(m==null)return r;if(n==null){n=m;m=1}return m+Math.floor(r*(n-m+1))},randomseed:s=>{seed=s}};
 const TABLE={insert:(t,a,b)=>{const n=__len(t);if(b===undefined){t[n+1]=a}else{for(let i=n;i>=a;i--)t[i+1]=t[i];t[a]=b}},remove:(t,pos)=>{const n=__len(t);if(!n)return undefined;pos=pos==null?n:pos;const v=t[pos];for(let i=pos;i<n;i++)t[i]=t[i+1];delete t[n];return v},
  concat:(t,sep='',i=1,j)=>{const o=[];j=j==null?__len(t):j;for(let k=i;k<=j;k++)o.push(tostr(t[k]));return o.join(sep)},unpack:(t,i=1,j)=>{const o=[];j=j==null?__len(t):j;for(let k=i;k<=j;k++)o.push(t[k]);return __MR(o)},
  sort:async(t,cmp)=>{const n=__len(t),a=[];for(let i=1;i<=n;i++)a.push(t[i]);for(let i=1;i<a.length;i++){const v=a[i];let j=i-1;while(j>=0&&(cmp?__T(await __call(cmp,[v,a[j]],'comp')):__cmp(v,a[j],'<'))){a[j+1]=a[j];j--}a[j+1]=v}a.forEach((v,i)=>{t[i+1]=v})}};
 Object.assign(STR,STRLIB);
 return{print:(...a)=>print(a.map(tostr).join('\t')),tostring:tostr,tonumber:(v,b)=>{if(typeof v==='number')return v;if(b)return parseInt(v,b);const n=Number(String(v).trim());return String(v).trim()===''||isNaN(n)?undefined:n},type:ltype,
  pairs:t=>({__it:Object.entries(t||{}).map(([k,v])=>[key(k),v])}),ipairs:t=>{const o=[];for(let i=1;t&&t[i]!==undefined;i++)o.push([i,t[i]]);return{__it:o}},
  error:m=>{throw new Error(tostr(m))},assert:(v,m)=>{if(!__T(v))throw new Error(m==null?'assertion failed!':tostr(m));return v},
  math:MATH,string:STR,table:TABLE,unpack:TABLE.unpack,os:{time:()=>Math.floor(Date.now()/1000),clock:()=>performance.now()/1000,date:()=>new Date().toLocaleString()},
  select:(n,...a)=>n==='#'?a.length:__MR(a.slice(n<0?a.length+n:n-1)),pcall:async(f,...a)=>{try{const r=await __callm(f,a,'pcall');return __MR([true,...r])}catch(e){if(e&&e.message==='STOP')throw e;return __MR([false,e.message])}}}}
return{compile,lex,MR:__MR,isMR:r=>r instanceof MRet,rt:{__T,__n,__cmp,__cat,__mod,__idx,__set,__call,__callm,__callr,__mcall,__mcallm,__mcallr,__tab,__len,__iter,__MR},stdlib,tostr,fmtN}})();
