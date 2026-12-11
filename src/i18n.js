/* ================= idiomas: castellano (original), English, euskara ================= */
// La interfaz se escribe en castellano; al cambiar de idioma se traducen en vivo los textos del DOM (nodos de texto y
// atributos title/placeholder/aria-label). Las claves se normalizan: los números pasan a {n} y lo que va entre «» a {q};
// las claves con * son patrones (el * se conserva tal cual, p. ej. nombres puestos por el usuario).
const I18N=(()=>{
 const LN={es:'Castellano',en:'English',eu:'Euskara'};
 let lang='es';try{lang=localStorage.getItem('ur3sim.lang')||'es'}catch{}if(!LN[lang])lang='es';
 const NUM=/[-−]?\d+(?:[.,]\d+)*/g,QT=/«[^»]*»/g;
 const norm=s=>{const n=[],q=[];const k=s.replace(QT,m=>{q.push(m);return'{q}'}).replace(NUM,m=>{n.push(m);return'{n}'});return{k,n,q}};
 const D={en:new Map(),eu:new Map()},P={en:[],eu:[]},miss=new Set();
 function load(src){for(const l of['en','eu']){const o=src[l]||{};for(const es in o){const v=o[es];if(v==null||v==='')continue;
   if(es.includes('*')&&!/^\*+$/.test(es)){const parts=es.split('*').map(x=>norm(x).k.replace(/[.*+?^${}()|[\]\\]/g,'\\$&').replace(/\\\{n\\\}/g,'([-−]?\\d+(?:[.,]\\d+)*)').replace(/\\\{q\\\}/g,'(«[^»]*»)'));
    P[l].push({re:new RegExp('^'+parts.join('(.+?)')+'$'),tpl:v,lit:es.replace(/\*/g,'').length})}
   else{const a=norm(es),b=norm(v);D[l].set(a.k,b.k)}}
  P[l].sort((a,b)=>b.lit-a.lit)}}
 function fill(t,n,q){let i=0,j=0;return t.replace(/\{n\}|\{q\}/g,m=>{if(m==='{n}')return n[i++]??'';const x=q[j++]??'';if(x.length<3)return x;const v=one(x.slice(1,-1),1);return v==null?x:'«'+v+'»'})}
 function one(t,depth){const L=lang,a=norm(t),hit=D[L].get(a.k);if(hit!=null)return fill(hit,a.n,a.q);
  for(const p of P[L]){const m=p.re.exec(t);if(m){const g=m.slice(1);let i=0;
   // los grupos de un patrón: * (texto libre, que también se intenta traducir), {n} y {q} en orden
   return p.tpl.replace(/\*|\{n\}|\{q\}/g,x=>{const v=g[i++]??'';return x==='*'&&depth<2?one(v,depth+1)??v:v})}}
  return null}
 function tr(s){if(lang==='es'||s==null)return s;s=String(s);const t=s.trim();if(!t||!/[A-Za-zÁÉÍÓÚáéíóúÑñ]/.test(t))return s;
  const r=one(t,0);if(r==null){miss.add(t);return s}return s.replace(t,r)}
 // ---- DOM ----
 const ORIG=new WeakMap(),ATTR=['title','placeholder','aria-label'],SKIP=new Set(['SCRIPT','STYLE','TEXTAREA','PRE','CODE','INPUT']);
 const skip=el=>{for(let e=el;e&&e!==document.body;e=e.parentElement){if(SKIP.has(e.tagName)||e.classList&&e.classList.contains('notr'))return true}return false};
 function txt(n){if(!n.parentElement||skip(n.parentElement))return;let o=ORIG.get(n);if(!o||n.data!==o.shown){o={src:n.data,shown:null};ORIG.set(n,o)}
  const v=tr(o.src);o.shown=v;if(n.data!==v)n.data=v}
 function attrs(el){if(el.tagName!=='INPUT'&&skip(el))return;for(const a of ATTR){if(!el.hasAttribute(a))continue;const key='i18n-'+a;let src=el.getAttribute(a);const st=el[key];
   if(st&&src===st.shown)src=st.src;const v=tr(src);el[key]={src,shown:v};if(el.getAttribute(a)!==v)el.setAttribute(a,v)}}
 function walk(root){if(root.nodeType===3){txt(root);return}if(root.nodeType!==1)return;attrs(root);const w=document.createTreeWalker(root,NodeFilter.SHOW_TEXT|NodeFilter.SHOW_ELEMENT);let n;while(n=w.nextNode()){if(n.nodeType===3)txt(n);else attrs(n)}}
 let obs=null;
 function start(){if(obs)return;obs=new MutationObserver(rs=>{if(lang==='es')return;for(const r of rs){if(r.type==='characterData')txt(r.target);else if(r.type==='attributes')attrs(r.target);else r.addedNodes.forEach(walk)}});
  obs.observe(document.body,{subtree:true,childList:true,characterData:true,attributes:true,attributeFilter:ATTR})}
 function set(l){if(!LN[l])return;lang=l;try{localStorage.setItem('ur3sim.lang',l)}catch{}document.documentElement.lang=l;
  // al volver a castellano se restauran los originales
  if(l==='es'){const w=document.createTreeWalker(document.body,NodeFilter.SHOW_TEXT|NodeFilter.SHOW_ELEMENT);let n;while(n=w.nextNode()){if(n.nodeType===3){const o=ORIG.get(n);if(o&&n.data===o.shown){n.data=o.src;o.shown=o.src}}else for(const a of ATTR){const st=n['i18n-'+a];if(st&&n.getAttribute(a)===st.shown){n.setAttribute(a,st.src);st.shown=st.src}}}}
  else walk(document.body);document.title=tr('Simulador UR3 + Wrist Camera');const s=document.getElementById('langSel');if(s)s.value=l;
  window.dispatchEvent(new Event('ur3lang'))}
 return{load,tr,set,start,walk,get lang(){return lang},LN,miss}})();
const tr=s=>I18N.tr(s);
