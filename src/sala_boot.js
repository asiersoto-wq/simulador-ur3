/* ================= sala (v35): arranque ================= */
// Con ?sala=IP:PUERTO la página entra en la sala del aula. Lo que se guarda en este navegador (programas, distribución,
// estaciones…) va a un espacio aparte («sala:ur3sim.*»), para no mezclar la sala con el trabajo propio del alumno.
(function(){let a='';try{a=new URLSearchParams(location.search).get('sala')||''}catch(e){}a=a.trim();if(!a)return;window.SALA_ADDR=a;
 const keep=k=>k==='ur3sim.lang'||k.startsWith('ur3sim.sala.'),map=k=>typeof k==='string'&&k.startsWith('ur3sim')&&!keep(k)?'sala:'+k:k;
 const pr=Storage.prototype,g=pr.getItem,s=pr.setItem,r=pr.removeItem;let ls=null;try{ls=window.localStorage}catch(e){}
 pr.getItem=function(k){return g.call(this,this===ls?map(k):k)};pr.setItem=function(k,v){return s.call(this,this===ls?map(k):k,v)};pr.removeItem=function(k){return r.call(this,this===ls?map(k):k)};
 window.SALA_RAW={get:k=>{try{return g.call(ls,k)}catch(e){return null}},set:(k,v)=>{try{s.call(ls,k,v)}catch(e){}}}})();
