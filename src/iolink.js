/* ================= IO-Link en las estaciones MPS (v36) ================= */
// Cada estación puede llevar un maestro IO-Link (clase A, 4 u 8 puertos) con dispositivos:
//  · sensores capacitivos e inductivos (IO-Link con valor de proceso y dos puntos de conmutación, o modo SIO = entrada digital),
//  · columna luminosa e indicador RGB IO-Link (segmentos por bits), y pilotos de 24 V normales en un puerto como salida digital.
// El maestro es un módulo PROFINET más para el PLC (el puente PLCSIM copia sus bytes como los de la estación):
//  entradas  byte 0 = PQI (bit k: el puerto k+1 tiene datos IO-Link válidos) · byte 1 = DI (pin 4 de los puertos en modo DI)
//            bytes 2+4k…5+4k = datos de proceso del puerto k+1: valor INT (0–1000, big endian = %IW) y byte 2+4k+2: bit 0 SSC1, bit 1 SSC2
//  salidas   byte 0 = DQ (pin 4 de los puertos en modo DQ) · byte 1 libre · bytes 2+4k… = datos de proceso de salida (luces: bits)
// En los GRAFCET de la página cada dispositivo tiene sus símbolos (Cap2, Cap2_SSC2, Cap2_Valor, Torre1_Verde…).
// Internamente el puerto k usa las entradas I(2+k).x, las salidas Q(2+k).x y la palabra W<k> del motor GRAFCET.
// La distribución de los datos de proceso es la del simulador (inspirada en sensores y luces IO-Link comerciales); en una
// instalación real se mira en el IODD/manual de cada dispositivo.
const IOL=(()=>{
let C=null;// contexto que pasa mps.js (DI, WR, WP, bx, cy, MAT…)
const T=s=>window.I18N?I18N.tr(s):s;
const esc=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const cl=(v,a=0,b=1)=>Math.max(a,Math.min(b,v));
const MODES={iol:'IO-Link',di:'DI (SIO)',do:'DQ',off:'Desactivado'};
const LCOL={r:['Rojo',0xe02020],a:['Amarillo',0xffb000],g:['Verde',0x20c040],b:['Azul',0x2060ff],w:['Blanco',0xf4f4f0]};
const DEV={
 none:{n:'(libre)',k:'none',modes:['off','iol','di','do']},
 cap:{n:'Sensor capacitivo',k:'sensor',pfx:'Cap',modes:['iol','di'],sn:8,rs:0.009,r:0.009,len:0.05,ref:'M18 · Sn 8 mm · IO-Link 1.1 COM2 · 2 bytes de valor + 2 SSC',
  mat:{r:0.55,n:0.6,p:1},ins:0.08,sp1:300,sp2:700},
 ind:{n:'Sensor inductivo',k:'sensor',pfx:'Ind',modes:['iol','di'],sn:4,rs:0.006,r:0.006,len:0.045,ref:'M12 · Sn 4 mm · IO-Link 1.1 COM2 · solo metales',
  mat:{r:0,n:0,p:1},ins:0,sp1:400,sp2:800},
 tower:{n:'Columna luminosa',k:'light',pfx:'Torre',modes:['iol'],ref:'5 segmentos + zumbador · 1 byte de salida',
  bits:[['Rojo',0,'r'],['Amarillo',1,'a'],['Verde',2,'g'],['Azul',3,'b'],['Blanco',4,'w'],['Zumbador',5],['Intermitente',6]]},
 rgb:{n:'Indicador RGB',k:'light',pfx:'Luz',modes:['iol'],ref:'Cúpula RGB (7 colores) · 1 byte de salida',
  bits:[['Rojo',0],['Verde',1],['Azul',2],['Intermitente',6]]},
 lamp:{n:'Piloto 24 V (sin IO-Link)',k:'lamp',pfx:'Piloto',modes:['do'],ref:'Lámpara normal en el pin 4 del puerto (salida digital)'}};
const isSens=p=>DEV[p.dev].k==='sensor',isLight=p=>DEV[p.dev].k==='light'||DEV[p.dev].k==='lamp';
const nameOf=(p,k)=>p.name||(DEV[p.dev].pfx||'P')+(k+1);
function defPort(k){return{dev:'none',mode:'off',name:'',x:0,side:1,gap:2,sp1:300,sp2:700,hy:20,nc:0,col:'g',tst:0,st:{v:0,s1:0,s2:0,r1:0,r2:0,out:0}}}
function normPort(o,k){const p=Object.assign(defPort(k),o||{});if(!DEV[p.dev])p.dev='none';if(!DEV[p.dev].modes.includes(p.mode))p.mode=DEV[p.dev].modes[0];
 for(const f of['x','gap','sp1','sp2','hy'])p[f]=+p[f]||0;p.side=p.side<0?-1:1;p.nc=p.nc?1:0;if(!LCOL[p.col])p.col='g';p.tst=(+p.tst||0)&255;
 if(!/^[A-Za-z_][A-Za-z0-9_]{0,15}$/.test(p.name||''))p.name='';p.st={v:0,s1:0,s2:0,r1:0,r2:0,out:0};return p}
function attach(s,o){const n=s.n||1;const d={on:false,np:4,ib:400+40*(n-1),qb:400+40*(n-1),p:[],qplc:[]};const c=Object.assign(d,o||{});
 c.np=c.np===8?8:4;c.on=!!c.on;c.ib=Math.max(0,Math.min(32000,parseInt(c.ib)||0));c.qb=Math.max(0,Math.min(32000,parseInt(c.qb)||0));
 const P=[];for(let k=0;k<8;k++)P.push(normPort((c.p||[])[k],k));c.p=P;c.qplc=[];s.iol=c;return c}
function save(s){const c=s.iol;if(!c)return undefined;const used=c.p.some(p=>p.dev!=='none');if(!c.on&&!used)return undefined;
 return{on:c.on,np:c.np,ib:c.ib,qb:c.qb,p:c.p.map(p=>p.dev==='none'?null:{dev:p.dev,mode:p.mode,name:p.name||undefined,x:p.x,side:p.side,gap:p.gap,sp1:p.sp1,sp2:p.sp2,hy:p.hy,nc:p.nc||undefined,col:p.col})}}
const ports=s=>s.iol&&s.iol.on?s.iol.p.slice(0,s.iol.np):[];
/* ---------------- símbolos para el GRAFCET ---------------- */
function sym(s){const o=[];ports(s).forEach((p,k)=>{const nm=nameOf(p,k),d=DEV[p.dev],B=2+k,P=' (X'+(k+1)+')';if(p.mode==='off'||p.dev==='none')return;
  if(d.k==='sensor'){o.push([nm,'I'+B+'.0',d.n+P+': '+(p.mode==='iol'?'salida de conmutación SSC1':'entrada digital (SIO)')]);
   if(p.mode==='iol'){o.push([nm+'_SSC2','I'+B+'.1',d.n+P+': salida de conmutación SSC2']);o.push([nm+'_Valor','W'+k,d.n+P+': valor de proceso 0–1000'])}}
  if(d.k==='light')for(const b of d.bits)o.push([nm+'_'+b[0],'Q'+B+'.'+b[1],d.n+P+': '+b[0].toLowerCase()]);
  if(d.k==='lamp')o.push([nm,'Q'+B+'.0',d.n+P+' ('+LCOL[p.col][0].toLowerCase()+')'])});return o}
/* ---------------- simulación ---------------- */
function sense(s,p){const d=DEV[p.dev],lx=C.DI.bx1-p.x/1000;let best=0;
 for(const b of s.belt||[]){const w=C.WP.find(o=>o.id===b.id);if(!w)continue;const cov=cl((C.WR+d.rs-Math.abs(b.x-lx))/(2*d.rs));if(cov<=0)continue;
  let m=d.mat[w.col]||0;if(w.ins&&d.ins&&m>0)m=Math.min(1,m+d.ins);best=Math.max(best,m*cov)}
 const prox=cl(1-p.gap/(2*d.sn));let v=Math.round(1000*best*prox);if(v>0)v=cl(v+Math.round((Math.random()-0.5)*4),0,1000);return v}
function tick(s){for(const p of ports(s)){if(!isSens(p)||p.mode==='off')continue;const st=p.st,v=sense(s,p);st.v=v;
  st.r1=v>=p.sp1?1:v<p.sp1-p.hy?0:st.r1;st.r2=v>=p.sp2?1:v<p.sp2-p.hy?0:st.r2;st.s1=st.r1^p.nc;st.s2=st.r2^p.nc}}
// entradas del GRAFCET: I(2+k).0/.1 y W<k>
function fillIn(s,I){I.w=[];ports(s).forEach((p,k)=>{if(!isSens(p))return;const b=(2+k)*8;if(p.mode==='iol'){I[b]=p.st.s1;I[b+1]=p.st.s2;I.w[k]=p.st.v}else if(p.mode==='di')I[b]=p.st.s1});return I}
// salidas: del GRAFCET (Q(2+k).x), del PLC (bytes del maestro) o nada (manual); más las de prueba
function outs(s,Q){const c=s.iol;ports(s).forEach((p,k)=>{if(!isLight(p))return;let v=0;
  if(s.mode==='graf'&&Q){for(let b=0;b<8;b++)if(Q[(2+k)*8+b])v|=1<<b}
  else if(s.mode==='plc'){if(p.mode==='iol')v=c.qplc[2+4*k]|0;else if(p.mode==='do')v=(c.qplc[0]>>k)&1}
  if(p.mode==='off')v=0;p.st.out=(v|p.tst)&255})}
/* ---------------- PLC (puente) ---------------- */
const NI=c=>2+4*c.np;
function inBytes(s){const c=s.iol,b=Array(NI(c)).fill(0);ports(s).forEach((p,k)=>{
  if(p.mode==='iol'&&p.dev!=='none')b[0]|=1<<k;
  if(isSens(p)&&p.mode==='iol'){const v=p.st.v|0;b[2+4*k]=v>>8&255;b[3+4*k]=v&255;b[4+4*k]=p.st.s1|p.st.s2<<1}
  if(isSens(p)&&p.mode==='di'&&p.st.s1)b[1]|=1<<k});return b}
const plcId=s=>s.id+'.IOL';
function hello(s){const c=s.iol;return c&&c.on?{id:plcId(s),name:(s.name+' · IO-Link').slice(0,40),inst:s.inst,ib:c.ib,qb:c.qb,ni:NI(c),nq:NI(c)}:null}
function plcIn(ST,id,b){const s=ST.find(o=>plcId(o)===id);if(!s||!s.iol)return false;s.iol.qplc=b.map(x=>x&255);return true}
function plcClear(ST){for(const s of ST)if(s.iol)s.iol.qplc=[]}
/* ---------------- 3D ---------------- */
const mBody=()=>C.MAT(0x30353a,{roughness:0.5}),mSteelN=()=>C.MAT(0xc9cdd1,{metalness:0.8,roughness:0.3});
function sig(s){const c=s.iol;return c?JSON.stringify([c.on,c.np,c.p.map(p=>[p.dev,p.mode,p.x,p.side,p.gap,p.col])]):''}
function build(s){const V=s.V,G=s.G;if(V.iol){G.remove(V.iol);V.iol=null}V.iolSig=sig(s);V.iolP=[];const c=s.iol;if(!c||!c.on)return;
 const R=new THREE.Group();G.add(R);V.iol=R;const{bx,cy,DI,WR}=C;
 // maestro IO-Link: caja estrecha en la placa (lado −X, +Y) con un conector M12 y un LED por puerto
 const mx=-0.14,my=0.19,len=0.022*c.np+0.02;bx(R,0.032,len,0.034,mBody(),mx,my,0.017);bx(R,0.033,len*0.9,0.004,C.MAT(0x0f5e8f),mx,my,0.035);
 V.iolM=[];for(let k=0;k<c.np;k++){const y=my-len/2+0.02+k*0.022;cy(R,0.004,0.008,mSteelN(),mx+0.02,y,0.022,'x');V.iolM.push(C.led(R,mx+0.017,y,0.036,0x30e050))}
 const zc=DI.bz+0.0125;
 ports(s).forEach((p,k)=>{const d=DEV[p.dev],o={};V.iolP[k]=o;if(p.dev==='none')return;
  if(d.k==='sensor'){const lx=DI.bx1-p.x/1000,face=DI.by+p.side*(WR+p.gap/1000),yc=face+p.side*d.len/2;
   const body=cy(R,d.r,d.len,p.dev==='ind'?mSteelN():C.MAT(0x6b7680,{roughness:0.45}),lx,yc,zc,'y');
   cy(R,d.r*0.95,0.003,C.MAT(p.dev==='ind'?0x2a6fd0:0xd06a2a,{roughness:0.5}),lx,face+p.side*0.0015,zc,'y');// cara activa
   for(const t of[0.3,0.55])cy(R,d.r*1.35,0.004,mBody(),lx,face+p.side*d.len*t,zc,'y');// tuercas
   bx(R,0.016,0.012,zc-0.004,C.MAT(0x8d949a,{metalness:0.5,roughness:0.4}),lx,face+p.side*d.len*0.42,(zc-0.004)/2);// escuadra
   o.led=C.led(R,lx,face+p.side*(d.len+0.001),zc+d.r*0.6,0xffc400);body.userData.iol=k}
  else{const lx=cl(p.x/1000,-0.16,0.16),ly=0.31;
   if(d.k==='lamp'){bx(R,0.03,0.03,0.03,mBody(),lx,ly,0.015);const m=C.MAT(LCOL[p.col][1],{transparent:true,opacity:0.85});const l=cy(R,0.011,0.016,m,lx,ly,0.038,'z');o.segs=[{m,bit:0,c:LCOL[p.col][1]}]}
   if(p.dev==='rgb'){cy(R,0.024,0.02,mBody(),lx,ly,0.01,'z');const m=C.MAT(0xf4f4f4,{transparent:true,opacity:0.8});const dm=new THREE.Mesh(new THREE.SphereGeometry(0.022,20,12,0,2*Math.PI,0,Math.PI/2),m);dm.rotation.x=Math.PI/2;dm.position.set(lx,ly,0.02);R.add(dm);o.rgb=m}
   if(p.dev==='tower'){cy(R,0.014,0.01,mBody(),lx,ly,0.005,'z');cy(R,0.006,0.10,C.MAT(0xa0a6ab,{metalness:0.5}),lx,ly,0.06,'z');o.segs=[];
    const cols=d.bits.filter(b=>b[2]);cols.slice().reverse().forEach((b,i)=>{const col=LCOL[b[2]][1];const m=C.MAT(col,{transparent:true,opacity:0.55,roughness:0.3});cy(R,0.017,0.021,m,lx,ly,0.1205+i*0.022,'z');o.segs.push({m,bit:b[1],c:col})});
    const top=0.11+cols.length*0.022;o.bz=cy(R,0.017,0.014,mBody(),lx,ly,top+0.007,'z')}}});
 R.traverse(x=>{x.userData.mpsSt=s.id})}
const dim=(c,f)=>{const r=(c>>16&255)*f,g=(c>>8&255)*f,b=(c&255)*f;return(r<<16)|(g<<8)|b};
function draw(s,t){const V=s.V;if(!V||!s.G)return;if(V.iolSig!==sig(s)||(V.iol&&V.iol.parent!==s.G))build(s);if(!V.iol)return;
 const blinkOn=(t*2|0)%2===0;
 ports(s).forEach((p,k)=>{const o=V.iolP[k]||{},st=p.st;const ml=V.iolM&&V.iolM[k];
  if(ml)C.setLed(ml,p.mode==='iol'&&p.dev!=='none'?(1):p.mode==='di'?st.s1:p.mode==='do'?st.out&1:0);
  if(o.led)C.setLed(o.led,p.mode==='iol'?st.s1:p.mode==='di'?st.s1:0);
  const out=st.out,bl=out&64,on=bit=>(out>>bit&1)&&(!bl||blinkOn);
  if(o.segs)for(const g of o.segs){const v=on(g.bit);g.m.emissive.setHex(v?g.c:0);g.m.emissiveIntensity=v?1.4:0;g.m.color.setHex(v?g.c:dim(g.c,0.45));g.m.opacity=v?0.95:0.55}
  if(o.rgb){const c=(on(0)?0xff0000:0)|(on(1)?0x00ff00:0)|(on(2)?0x0000ff:0);o.rgb.emissive.setHex(c);o.rgb.emissiveIntensity=c?1.3:0;o.rgb.color.setHex(c?c:0xf4f4f4)}
  if(o.bz){const b=(out>>5&1)&&(!bl||blinkOn);o.bz.scale.set(1,b?1.25+0.15*Math.sin(t*40):1,1)}})}
/* ---------------- interfaz (pestaña IO-Link del entorno de la estación) ---------------- */
function addr(s,p,k){const c=s.iol,B=2+4*k;
 if(p.dev==='none'||p.mode==='off')return'—';
 if(isSens(p))return p.mode==='iol'?`%IW${c.ib+B} ${T('valor')}<br>%I${c.ib+B+2}.0 SSC1<br>%I${c.ib+B+2}.1 SSC2`:`%I${c.ib+1}.${k}`;
 if(p.mode==='do')return`%Q${c.qb}.${k}`;return`%QB${c.qb+B}`}
function bitsTxt(p){const d=DEV[p.dev];if(d.k==='light')return d.bits.map(b=>`.${b[1]} ${T(b[0])}`).join(' · ');return''}
function live(s,k){const p=s.iol.p[k],st=p.st,d=DEV[p.dev];if(p.dev==='none'||p.mode==='off')return'<span class="mut">—</span>';
 if(isSens(p)){const w=Math.round(st.v/10);return`<span class="iol-bar"><i style="width:${w}%"></i></span> <b class="notr">${p.mode==='iol'?st.v:''}</b> <span class="b${st.s1?' on':''}">SSC1</span>${p.mode==='iol'?` <span class="b${st.s2?' on':''}">SSC2</span>`:''}`}
 const bits=d.k==='lamp'?[[LCOL[p.col][0],0,p.col]]:d.bits;
 return bits.map(b=>{const v=st.out>>b[1]&1,f=p.tst>>b[1]&1,c=b[2]?'#'+LCOL[b[2]][1].toString(16).padStart(6,'0'):p.dev==='rgb'?['#e02020','#20c040','#2060ff'][b[1]]||'#888':'#888';
  return`<button class="iol-chip${v?' on':''}${f?' f':''}" data-iolf="${k}.${b[1]}" title="Forzar a 1 (prueba)" style="--c:${c}">${T(b[0])}</button>`}).join('')}
function page(s){const c=s.iol,P=ports(s);
 const row=(p,k)=>{const d=DEV[p.dev],opt=(v,l,cur)=>`<option value="${v}"${v===cur?' selected':''}>${l}</option>`;
  const devSel=`<select data-iol="dev" data-k="${k}">${Object.keys(DEV).map(x=>opt(x,DEV[x].n,p.dev)).join('')}</select>`;
  const modeSel=p.dev==='none'?'':`<select data-iol="mode" data-k="${k}">${d.modes.map(m=>opt(m,MODES[m],p.mode)).join('')}</select>`;
  const num=(f,v,mn,mx,st,w)=>`<input type="number" data-iol="${f}" data-k="${k}" value="${v}" min="${mn}" max="${mx}" step="${st||1}" style="width:${w||70}px">`;
  const L=(t,h,ti)=>`<label${ti?` title="${esc(T(ti))}"`:''}>${T(t)}</label><span>${h}</span>`;let par='';
  if(isSens(p))par=L('Posición (mm)',num('x',p.x,0,350,5),'Posición en la cinta, en mm desde el principio de la cinta')+L('Lado',`<select data-iol="side" data-k="${k}">${opt(1,'+Y',p.side)}${opt(-1,'−Y',p.side)}</select>`,'+Y: lado sin almacén')
   +L('Distancia (mm)',num('gap',p.gap,0,2*d.sn,0.5),'Distancia entre la cara activa y la pieza')
   +(p.mode==='iol'?L('SP1 / SP2',num('sp1',p.sp1,0,1000,10,62)+' '+num('sp2',p.sp2,0,1000,10,62),'Puntos de conmutación de SSC1 y SSC2 (valor 0–1000)')+L('Histéresis',num('hy',p.hy,0,200,5))
     +L('Lógica',`<select data-iol="nc" data-k="${k}">${opt(0,'NA',p.nc)}${opt(1,'NC',p.nc)}</select> <button class="mp-btn" data-iolt="${k}" title="SP1 = 70 % del valor actual (pon una pieza delante)">Teach SP1</button>`,'NA: normalmente abierto · NC: normalmente cerrado')
    :L('Conmutación',num('sp1',p.sp1,0,1000,10)+` <select data-iol="nc" data-k="${k}">${opt(0,'NA',p.nc)}${opt(1,'NC',p.nc)}</select>`,'Punto de conmutación de la salida digital (SIO)'));
  else if(p.dev!=='none')par=L('Posición X (mm)',num('x',p.x,-160,160,5),'Posición en el borde +Y de la placa, en mm en el eje X de la estación')+(p.dev==='lamp'?L('Color',`<select data-iol="col" data-k="${k}">${Object.keys(LCOL).map(x=>opt(x,T(LCOL[x][0]),p.col)).join('')}</select>`):'');
  return`<tr><td><b class="notr">X${k+1}</b></td><td>${devSel}<div class="mut" style="font-size:12px">${d.ref?T(d.ref):''}</div></td><td>${modeSel}</td>
   <td>${p.dev==='none'?'':`<input type="text" data-iol="name" data-k="${k}" value="${esc(p.name)}" placeholder="${esc(nameOf(p,k))}" maxlength="16" style="width:110px" class="notr">`}</td>
   <td><div class="iol-par">${par}</div></td><td data-iolv="${k}">${live(s,k)}</td><td class="notr" style="font-size:12.5px"><code>${addr(s,p,k)}</code>${p.mode==='iol'&&isLight(p)?`<div class="mut">${bitsTxt(p)}</div>`:''}</td></tr>`};
 const syms=sym(s);
 return`<style>#mpIol select{width:auto;min-height:30px;max-width:190px}#mpIol input[type=number],#mpIol input[type=text]{display:inline-block;min-height:30px;padding:2px 4px}#mpIol .mp-io td{vertical-align:top}.iol-par{display:grid;grid-template-columns:max-content max-content;gap:3px 8px;align-items:center;font-size:13px}.iol-par .mp-btn{min-height:30px;padding:0 6px;font-size:12px}.iol-bar{display:inline-block;width:80px;height:10px;border:1px solid var(--line);border-radius:3px;vertical-align:middle;overflow:hidden}.iol-bar i{display:block;height:100%;background:#0f5e8f}
 .iol-chip{min-height:26px;margin:1px;padding:0 7px;border-radius:13px;border:2px solid var(--c);background:var(--pan);color:var(--ink);cursor:pointer;font-size:12px}.iol-chip.on{background:var(--c);color:#fff;text-shadow:0 0 2px #000}.iol-chip.f{outline:2px dashed #b65c00}
 #mpIol .b{display:inline-block;min-width:24px;padding:1px 4px;border-radius:4px;background:var(--soft);border:1px solid var(--line);font-size:12px;font-weight:700}#mpIol .b.on{background:#1f9d4a;color:#fff;border-color:#1f9d4a}</style>
 <div id="mpIol"><p>IO-Link (IEC 61131-9) conecta sensores y actuadores inteligentes punto a punto con un cable M12 normal de 3 hilos a un <b>maestro IO-Link</b>. El maestro va al PLC por PROFINET: cada puerto da <b>datos de proceso</b> (valor medido, salidas de conmutación, colores de una luz…) y se puede parametrizar desde el PLC. Un puerto también puede trabajar como entrada o salida digital normal (modo SIO).</p>
 <div class="mp-f"><span>Maestro IO-Link</span><span><label><input type="checkbox" data-iol="on"${c.on?' checked':''}> Montado en esta estación</label></span>
 ${c.on?`<span>Puertos</span><select data-iol="np">${[4,8].map(n=>`<option value="${n}"${c.np===n?' selected':''}>${n} (X1–X${n}, clase A)</option>`).join('')}</select>
 <span>Dirección de entradas</span><span><input type="number" data-iol="ib" min="0" max="32000" value="${c.ib}" style="width:110px"> <span class="notr">%IB${c.ib}…%IB${c.ib+NI(c)-1}</span></span>
 <span>Dirección de salidas</span><span><input type="number" data-iol="qb" min="0" max="32000" value="${c.qb}" style="width:110px"> <span class="notr">%QB${c.qb}…%QB${c.qb+NI(c)-1}</span></span>`:''}</div>
 ${c.on?`<p><button class="mp-btn pri" data-iolx="demo">Montar el ejemplo (columna, capacitivo, inductivo y RGB)</button> <button class="mp-btn" data-iolx="graf">Añadir el GRAFCET de prueba (G9)</button> <button class="mp-btn" data-iolx="clr">Quitar los forzados</button></p>
 <table class="mp-io"><thead><tr><th>Puerto</th><th>Dispositivo</th><th>Modo</th><th>Nombre</th><th>Montaje y parámetros</th><th>Estado</th><th>PLC</th></tr></thead><tbody>${P.map(row).join('')}</tbody></table>
 <p class="mut">Los sensores se montan junto a la cinta principal y miden las piezas que pasan delante. El capacitivo detecta todas las piezas (las metálicas dan más valor que las de plástico; el inserto suma un poco); el inductivo solo las metálicas (plateadas). Las luces van en el borde +Y de la placa. Pulsa un segmento en «Estado» para forzarlo a 1 y probar la luz.</p>
 <h3>Símbolos para el GRAFCET</h3>${syms.length?`<table class="mp-io"><thead><tr><th>Símbolo</th><th>Tipo</th><th>Significado</th></tr></thead><tbody>${syms.map(x=>`<tr><td><code class="notr">${esc(x[0])}</code></td><td>${x[1][0]==='W'?T('número 0–1000'):x[1][0]==='I'?T('entrada'):T('salida')}</td><td>${esc(T(x[2]))}</td></tr>`).join('')}</tbody></table>
 <p class="mut">Ejemplos: receptividad <code class="notr">Cap2 &amp; !Ind3</code> (pieza de plástico), <code class="notr">Cap2_Valor &gt; 800</code>; acción <code class="notr">Torre1_Verde ? Cap2</code>, <code class="notr">S Torre1_Rojo</code>.</p>`:'<p class="mut">Elige un dispositivo en algún puerto.</p>'}
 <h3>Datos de proceso en el PLC (TIA Portal)</h3>
 <p>Con «Control: PLC» y el Puente PLCSIM, el maestro es un módulo más: el puente escribe sus entradas en <span class="notr"><b>%IB${c.ib}</b></span>… y lee sus salidas de <span class="notr"><b>%QB${c.qb}</b></span>… (instancia de PLCSIM de la estación). En TIA Portal no hace falta configurar nada: úsalas como en la columna PLC.</p>
 <table class="mp-io"><thead><tr><th>Byte</th><th>Entradas</th><th>Salidas</th></tr></thead><tbody>
 <tr><td class="notr">+0</td><td>PQI: bit k = el puerto X(k+1) tiene datos IO-Link válidos</td><td>DQ: pin 4 de los puertos en modo DQ (bit k = X(k+1))</td></tr>
 <tr><td class="notr">+1</td><td>DI: pin 4 de los puertos en modo DI (bit k = X(k+1))</td><td>—</td></tr>
 <tr><td class="notr">+2+4k, +3+4k</td><td>Sensor: valor de proceso (INT 0–1000, se lee con %IW)</td><td>Luz: byte de segmentos (bit 0 rojo… bit 6 intermitente)</td></tr>
 <tr><td class="notr">+4+4k</td><td>Sensor: bit 0 SSC1, bit 1 SSC2</td><td>—</td></tr><tr><td class="notr">+5+4k</td><td>—</td><td>—</td></tr></tbody></table>
 <p class="mut">Ejemplo en SCL: <code>plcsim/IOLink_ejemplo.scl</code> del repositorio. En una instalación real el maestro (por ejemplo, un maestro IO-Link PROFINET de 4 u 8 puertos) se añade con su archivo GSDML, cada puerto se configura con su longitud de datos y los parámetros (SP1, SP2, lógica…) se escriben por ISDU o con la herramienta del fabricante a partir del IODD. Aquí los parámetros se ponen en esta tabla. Simplificación: los sensores solo ven las piezas de la cinta principal.</p>`:'<p class="mut">Marca la casilla para montar un maestro IO-Link en la estación. No cambia nada de sus E/S normales: el maestro tiene sus propias direcciones.</p>'}</div>`}
/* ---------------- acciones de la interfaz ---------------- */
function demo(s){const c=s.iol;c.on=true;const P=c.p;
 P[0]=normPort({dev:'tower',mode:'iol',x:120},0);P[1]=normPort({dev:'cap',mode:'iol',x:90,side:1,gap:2,sp1:300,sp2:700},1);
 P[2]=normPort({dev:'ind',mode:'iol',x:230,side:1,gap:1.5,sp1:400,sp2:800},2);P[3]=normPort({dev:'rgb',mode:'iol',x:-120},3)}
function grafDemo(s){const used=new Set(s.prog.charts.flatMap(c=>c.steps.map(x=>x.n)));if(s.prog.charts.some(c=>c.name==='G9')||used.has(90))return false;
 const P=ports(s),nm=t=>{const k=P.findIndex(p=>p.dev===t&&p.mode==='iol');return k<0?null:nameOf(P[k],k)};
 const tw=nm('tower'),ca=nm('cap'),in_=nm('ind'),rg=nm('rgb');const L=[];
 if(tw){L.push(tw+'_Rojo ? !Seta',tw+'_Intermitente ? !Seta');if(ca)L.push(tw+'_Verde ? '+ca+(in_?' & !'+in_:''));if(in_)L.push(tw+'_Amarillo ? '+in_)}
 if(rg){if(in_)L.push(rg+'_Azul ? '+in_);if(ca)L.push(rg+'_Rojo ? '+ca+(in_?' & !'+in_:''),rg+'_Verde ? !'+ca+(in_?' & !'+in_:''))}
 if(!L.length)return false;
 s.prog.charts.push({name:'G9',cmt:'Prueba IO-Link',steps:[{id:'s'+Math.random().toString(36).slice(2,9),n:90,init:true,x:200,y:60,acts:L.join('\n'),cmt:'Luces según los sensores IO-Link'}],trans:[]});return true}
function bindUI(root,U){// U: {st:()=>estación seleccionada, changed(s,struct), renderTab()}
 const P=(e,a)=>e.target.closest('[data-'+a+']');
 root.addEventListener('change',e=>{const el=P(e,'iol');if(!el)return;const s=U.st();if(!s||!s.iol)return;const f=el.dataset.iol,k=+el.dataset.k,c=s.iol,v=el.value;let struct=false;
  if(f==='on'){c.on=el.checked;struct=true}else if(f==='np'){c.np=+v===8?8:4;struct=true}
  else if(f==='ib'||f==='qb'){c[f]=Math.max(0,Math.min(32000,parseInt(v)||0));struct=true}
  else{const p=c.p[k];if(!p)return;
   if(f==='dev'){c.p[k]=normPort({dev:v,x:isSens({dev:v})?60+40*k:-120+80*(k%4),sp1:DEV[v].sp1||300,sp2:DEV[v].sp2||700,name:''},k);struct=true}
   else if(f==='mode'){p.mode=DEV[p.dev].modes.includes(v)?v:p.mode;struct=true}
   else if(f==='name'){const n=v.trim();if(n&&!/^[A-Za-z_][A-Za-z0-9_]{0,15}$/.test(n)){el.value=p.name;el.setCustomValidity(T('Solo letras sin acentos, números y _'));el.reportValidity();return}
    const taken=U.taken(s,k);if(n&&taken.has(n.toLowerCase())){el.setCustomValidity(T('Ese nombre ya existe en la estación'));el.reportValidity();el.value=p.name;return}el.setCustomValidity('');p.name=n;struct=true}
   else if(f==='side'||f==='nc')p[f]=+v;else if(f==='col')p.col=LCOL[v]?v:p.col;
   else if(['x','gap','sp1','sp2','hy'].includes(f)){let n=parseFloat(v);if(!isFinite(n))n=0;const L={x:isSens(p)?[0,350]:[-160,160],gap:[0,2*(DEV[p.dev].sn||8)],sp1:[0,1000],sp2:[0,1000],hy:[0,200]}[f];p[f]=cl(n,L[0],L[1])}}
  U.changed(s,struct)});
 root.addEventListener('click',e=>{const s=U.st();if(!s||!s.iol)return;let b=P(e,'iolf');
  if(b){const[k,bit]=b.dataset.iolf.split('.').map(Number);const p=s.iol.p[k];if(p){p.tst^=1<<bit;U.live()}return}
  b=P(e,'iolt');if(b){const p=s.iol.p[+b.dataset.iolt];if(p){p.sp1=Math.max(10,Math.round(p.st.v*0.7/5)*5);U.changed(s,false,true)}return}
  b=P(e,'iolx');if(b){const a=b.dataset.iolx;if(a==='demo'){demo(s);U.changed(s,true)}if(a==='graf'){if(grafDemo(s)){U.changed(s,true,false,true);if(U.hidden(s))U.msg(T('Se ha añadido G9 (etapa X90). El GRAFCET de ejemplo está oculto, así que no lo verás en la pestaña GRAFCET, pero se ejecuta: enciende las luces según los sensores.'),1)}else U.msg(T('No se ha añadido: ya hay un G9 / X90, o faltan dispositivos IO-Link.'))}
   if(a==='clr'){for(const p of s.iol.p)p.tst=0;U.live()}}})}
function liveUpd(s,root){if(!s.iol||!s.iol.on)return;root.querySelectorAll('[data-iolv]').forEach(el=>{const h=live(s,+el.dataset.iolv);if(el._h!==h){el._h=h;el.innerHTML=h}})}
function ctx(c){C=c}
return{ctx,attach,save,sym,tick,fillIn,outs,inBytes,hello,plcIn,plcClear,plcId,draw,page,bindUI,live:liveUpd,DEV,ports}})();
