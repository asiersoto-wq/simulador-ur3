const K=(()=>{
const PI=Math.PI;
/* UR3e (e-Series), igual que URSim 5.26: .urcontrol/urcontrol.conf.UR3 [DH], sin calibración (calibration.conf ausente) */
const D=[0.15185,0,0,0.13105,0.08535,0.0921],A=[0,-0.24355,-0.2132,0,0,0],AL=[PI/2,0,0,PI/2,-PI/2,0];
const I=()=>[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1];
function mul(a,b){const c=new Array(16);for(let r=0;r<4;r++)for(let k=0;k<4;k++){let s=0;for(let j=0;j<4;j++)s+=a[r*4+j]*b[j*4+k];c[r*4+k]=s}return c}
function dh(t,d,a,al){const ct=Math.cos(t),st=Math.sin(t),ca=Math.cos(al),sa=Math.sin(al);return[ct,-st*ca,st*sa,a*ct,st,ct*ca,-ct*sa,a*st,0,sa,ca,d,0,0,0,1]}
function rz(t){const c=Math.cos(t),s=Math.sin(t);return[c,-s,0,0,s,c,0,0,0,0,1,0,0,0,0,1]}
function rx(t){const c=Math.cos(t),s=Math.sin(t);return[1,0,0,0,0,c,-s,0,0,s,c,0,0,0,0,1]}
const tr=(x,y,z)=>[1,0,0,x,0,1,0,y,0,0,1,z,0,0,0,1];
/* la Base de PolyScope 5 coincide con el marco DH 0 (get_forward_kin = DH puro) */
const BASE=I();
const pos=T=>[T[3],T[7],T[11]], col=(T,j)=>[T[j],T[4+j],T[8+j]];
function inv(T){const R=[T[0],T[4],T[8],T[1],T[5],T[9],T[2],T[6],T[10]],p=pos(T);return[R[0],R[1],R[2],-(R[0]*p[0]+R[1]*p[1]+R[2]*p[2]),R[3],R[4],R[5],-(R[3]*p[0]+R[4]*p[1]+R[5]*p[2]),R[6],R[7],R[8],-(R[6]*p[0]+R[7]*p[1]+R[8]*p[2]),0,0,0,1]}
function fk(q,tcp){const F=[BASE];let T=BASE;for(let i=0;i<6;i++){T=mul(T,dh(q[i],D[i],A[i],AL[i]));F.push(T)}return{F,tool:mul(T,tcp)}}
function nq(q){const n=Math.hypot(...q);return q.map(v=>v/n)}
function m2q(T){const m00=T[0],m01=T[1],m02=T[2],m10=T[4],m11=T[5],m12=T[6],m20=T[8],m21=T[9],m22=T[10],t=m00+m11+m22;let w,x,y,z,s;
if(t>0){s=Math.sqrt(t+1)*2;w=.25*s;x=(m21-m12)/s;y=(m02-m20)/s;z=(m10-m01)/s}
else if(m00>m11&&m00>m22){s=Math.sqrt(1+m00-m11-m22)*2;w=(m21-m12)/s;x=.25*s;y=(m01+m10)/s;z=(m02+m20)/s}
else if(m11>m22){s=Math.sqrt(1+m11-m00-m22)*2;w=(m02-m20)/s;x=(m01+m10)/s;y=.25*s;z=(m12+m21)/s}
else{s=Math.sqrt(1+m22-m00-m11)*2;w=(m10-m01)/s;x=(m02+m20)/s;y=(m12+m21)/s;z=.25*s}return nq([w,x,y,z])}
function q2m(q,p){const[w,x,y,z]=q;return[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w),p[0],2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w),p[1],2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y),p[2],0,0,0,1]}
function qmul(a,b){const[aw,ax,ay,az]=a,[bw,bx,by,bz]=b;return[aw*bw-ax*bx-ay*by-az*bz,aw*bx+ax*bw+ay*bz-az*by,aw*by-ax*bz+ay*bw+az*bx,aw*bz+ax*by-ay*bx+az*bw]}
const qc=q=>[q[0],-q[1],-q[2],-q[3]];
function q2rv(q){if(q[0]<0)q=q.map(v=>-v);const s=Math.hypot(q[1],q[2],q[3]);if(s<1e-12)return[0,0,0];const g=2*Math.atan2(s,q[0]);return[q[1]/s*g,q[2]/s*g,q[3]/s*g]}
function rv2q(r){const g=Math.hypot(...r);if(g<1e-12)return[1,0,0,0];const s=Math.sin(g/2)/g;return[Math.cos(g/2),r[0]*s,r[1]*s,r[2]*s]}
function slerp(a,b,t){let d=a[0]*b[0]+a[1]*b[1]+a[2]*b[2]+a[3]*b[3];if(d<0){b=b.map(v=>-v);d=-d}if(d>0.9995)return nq(a.map((v,i)=>v+(b[i]-v)*t));const th=Math.acos(d),s=Math.sin(th),wa=Math.sin((1-t)*th)/s,wb=Math.sin(t*th)/s;return a.map((v,i)=>v*wa+b[i]*wb)}
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
function solve(M,b){const n=b.length,a=M.map((r,i)=>[...r,b[i]]);for(let c=0;c<n;c++){let p=c;for(let r=c+1;r<n;r++)if(Math.abs(a[r][c])>Math.abs(a[p][c]))p=r;[a[c],a[p]]=[a[p],a[c]];const v=a[c][c];if(Math.abs(v)<1e-14)return null;for(let r=0;r<n;r++)if(r!==c){const f=a[r][c]/v;for(let k=c;k<=n;k++)a[r][k]-=f*a[c][k]}}return a.map((r,i)=>r[n]/r[i])}
function jac(F,p){const J=[[],[],[],[],[],[]];for(let i=0;i<6;i++){const z=col(F[i],2),o=pos(F[i]),v=cross(z,[p[0]-o[0],p[1]-o[1],p[2]-o[2]]);for(let k=0;k<3;k++){J[k][i]=v[k];J[k+3][i]=z[k]}}return J}
function err(Tt,T){const a=pos(Tt),b=pos(T);return[a[0]-b[0],a[1]-b[1],a[2]-b[2],...q2rv(qmul(m2q(Tt),qc(m2q(T))))]}
/* IK analítica (8 soluciones) y elección como URControl get_inverse_kin(x,qnear):
   cada articulación se lleva a la vuelta (±2πk) más cercana a qnear, sin acotar a ±363°,
   y se toma la solución de menor suma de cuadrados |q−qnear|². Comprobado con URSim 5.26: 80/80 casos. */
function wrap(a){return a-2*PI*Math.floor((a+PI)/(2*PI))}
function ikAll(T,q6h){const d1=D[0],a2=A[1],a3=A[2],d4=D[3],d5=D[4],d6=D[5];
 const nx=T[0],ox=T[1],ax=T[2],px=T[3],ny=T[4],oy=T[5],ay=T[6],py=T[7];const out=[];
 const p5x=px-d6*ax,p5y=py-d6*ay,R=Math.hypot(p5x,p5y);if(R<Math.abs(d4)-1e-9)return out;
 const phi=Math.atan2(p5y,p5x),ac=Math.acos(Math.min(1,Math.abs(d4)/R));
 for(const sg of[1,-1]){const q1=phi+sg*ac+PI/2,c1=Math.cos(q1),s1=Math.sin(q1),c5=(px*s1-py*c1-d4)/d6;if(Math.abs(c5)>1+1e-9)continue;
  const a5=Math.acos(Math.max(-1,Math.min(1,c5)));
  for(const s5 of[1,-1]){const q5=s5*a5,sn5=Math.sin(q5);
   const q6=Math.abs(sn5)<1e-5?(q6h||0):Math.atan2((-ox*s1+oy*c1)/sn5,(nx*s1-ny*c1)/sn5);
   const T14=mul(mul(inv(dh(q1,d1,0,PI/2)),T),inv(mul(dh(q5,d5,0,-PI/2),dh(q6,d6,0,0)))),X=T14[3],Y=T14[7];
   const c3=(X*X+Y*Y-a2*a2-a3*a3)/(2*a2*a3);if(Math.abs(c3)>1+1e-9)continue;const a3c=Math.acos(Math.max(-1,Math.min(1,c3)));
   for(const s3 of[1,-1]){const q3=s3*a3c,q2=Math.atan2(Y,X)-Math.atan2(a3*Math.sin(q3),a2+a3*Math.cos(q3));
    const T34=mul(inv(mul(dh(q2,0,a2,0),dh(q3,0,a3,0))),T14);out.push([q1,q2,q3,Math.atan2(T34[4],T34[0]),q5,q6].map(wrap))}}}
 return out}
function nearTurn(s,qn){return s.map((v,i)=>v+2*PI*Math.round((qn[i]-v)/(2*PI)))}
const ss=(a,b)=>a.reduce((s,v,i)=>s+(v-b[i])**2,0);
function ikSols(Tt,qn,tcp){const T=mul(inv(BASE),mul(Tt,inv(tcp||I())));let S=ikAll(T,qn[5]).map(s=>nearTurn(s,qn));
  /* muñeca alineada (q5≈0): q4 y q6 son redundantes; se deja q6 = qnear[5] (URControl elige otra combinación cercana) */
 return S.sort((a,b)=>ss(a,qn)-ss(b,qn))}
function ik(Tt,q0,tcp){const S=ikSols(Tt,q0,tcp);if(!S.length)return{q:q0.slice(),ok:false};const q=S[0],e=err(Tt,fk(q,tcp||I()).tool);return{q,ok:Math.hypot(e[0],e[1],e[2])<1e-5&&Math.hypot(e[3],e[4],e[5])<1e-4,sols:S}}
/* Vector de rotación como lo enseña PolyScope (Mover/Editor de pose): si la primera componente significativa (|·|≥0,001) es negativa,
   se usa el vector opuesto equivalente, de ángulo 2π−θ (RotationVectorRadRepresentation). */
function rvShow(r){const[x,y,z]=r,neg=Math.abs(x)>=1e-3?x<0:Math.abs(y)>=1e-3?y<0:z<0,t=Math.hypot(x,y,z);if(!neg||t<1e-12)return r.slice();const k=-(2*PI-t)/t;return r.map(v=>v*k)}
/* singularidades que paran MoverL en URSim (C154A0/C204A2): muñeca |sen q5| y codo |sen q3| por debajo de ~0,012; hombro: centro de muñeca en el eje de la base */
function singOf(q){const{F}=fk(q,I());const w=[];if(Math.abs(Math.sin(q[4]))<0.012)w.push('wrist');if(Math.abs(Math.sin(q[2]))<0.012)w.push('elbow');const p=pos(F[5]);if(Math.abs(Math.hypot(p[0],p[1])-Math.abs(D[3]))<0.004)w.push('shoulder');return w}
/* Pinzamiento brida–antebrazo (C403A0, enableWristClampingPositionLimit): cilindro de la muñeca 3 (radio 0,0315, eje de F5 a la brida)
   frente al antebrazo (radio 0,027, eje x3 desplazado 0,027 en z3). Para si la holgura < 2,8 cm. Ajustado con 9 puntos medidos en URSim (±0,3 mm). */
function clampGap(q){const{F}=fk(q,I()),R=mul(inv(F[3]),F[6]);let m=1e9;
 for(let k=0;k<=4;k++)for(let j=0;j<24;j++){const g=j/24*2*PI,p=pos(mul(R,tr(0.0315*Math.cos(g),0.0315*Math.sin(g),-D[5]*k/4))),x=Math.max(0.021,Math.min(-A[2],p[0]));m=Math.min(m,Math.hypot(p[0]-x,p[1],p[2]-0.027))}
 return m-0.027}

/* ===== dinámica del UR3e como URControl (comprobado con RTDE en URSim 5.26) =====
   urcontrol.conf.UR3 [Link]: masas y centros de masa de cada eslabón en el marco DH i (tras la articulación i), g = 9,82.
   target_moment = Σ pares de masas puntuales (gravedad + aceleración del CdM) + inercia del rotor·reducción²·q̈ (error < 0,001 N·m).
   actual_momentum = Σ masa·|velocidad del CdM| (eslabones + carga útil). Corriente = par / (constante de par · 101). */
const LM=[1.98,3.4445,1.437,0.871,0.805,0.261],LC=[[0,-0.02,0],[0.13,0,0.1157],[0.05,0,0.0238],[0,0,0.01],[0,0,0.01],[0,0,-0.02]];
const GR=101,ROT=[6e-5,6e-5,2.0767e-5,7e-6,7e-6,7e-6].map(v=>v*GR*GR),KT=[0.10756,0.10756,0.07695,0.037542,0.037542,0.037542].map(v=>v*GR),RW=[0.78,0.78,1.65,2.41,2.41,2.41],TMAX=[54,54,28,9,9,9];
function cdm(q,pl,cog){const{F}=fk(q,I());const ap=(T,v)=>[T[0]*v[0]+T[1]*v[1]+T[2]*v[2]+T[3],T[4]*v[0]+T[5]*v[1]+T[6]*v[2]+T[7],T[8]*v[0]+T[9]*v[1]+T[10]*v[2]+T[11]];
 const L=LM.map((m,i)=>({m,c:ap(F[i+1],LC[i]),j:i}));if(pl>0)L.push({m:pl,c:ap(F[6],cog||[0,0,0]),j:5});return{F,L}}
function dyn(q,qd,qdd,pl,cog){const h=1e-3,at=t=>q.map((v,i)=>v+qd[i]*t+0.5*qdd[i]*t*t),A=cdm(at(-h),pl,cog),B=cdm(q,pl,cog),C=cdm(at(h),pl,cog);
 const v=B.L.map((p,i)=>[0,1,2].map(k=>(C.L[i].c[k]-A.L[i].c[k])/(2*h))),a=B.L.map((p,i)=>[0,1,2].map(k=>(A.L[i].c[k]-2*p.c[k]+C.L[i].c[k])/(h*h)));
 const tau=[0,1,2,3,4,5].map(j=>{const z=col(B.F[j],2),o=pos(B.F[j]);let t=ROT[j]*qdd[j];B.L.forEach((p,i)=>{if(p.j<j)return;const f=[p.m*a[i][0],p.m*a[i][1],p.m*(a[i][2]+9.82)],r=[p.c[0]-o[0],p.c[1]-o[1],p.c[2]-o[2]],m=cross(r,f);t+=m[0]*z[0]+m[1]*z[1]+m[2]*z[2]});return t});
 const mom=B.L.reduce((s,p,i)=>s+p.m*Math.hypot(...v[i]),0),pj=tau.map((t,i)=>t*qd[i]),cur=tau.map((t,i)=>t/KT[i]);
 return{tau,mom,cur,pmec:pj.reduce((s,x)=>s+x,0),pelec:45.5+0.44*cur.reduce((s,c,i)=>s+RW[i]*c*c,0)+0.86*pj.reduce((s,x)=>s+x,0)}}
/* momento por unidad de velocidad: como el momento es lineal en q̇, sirve para escalar trayectorias */
function momentum(q,qd,pl,cog){const h=1e-4,A=cdm(q.map((v,i)=>v-qd[i]*h),pl,cog),C=cdm(q.map((v,i)=>v+qd[i]*h),pl,cog);return A.L.reduce((s,p,i)=>s+p.m*Math.hypot(...[0,1,2].map(k=>(C.L[i].c[k]-p.c[k])/(2*h))),0)}

return{dyn,momentum,TMAX,D,A,AL,I,mul,rz,rx,tr,inv,pos,col,fk,ik,ikSols,ikAll,rvShow,singOf,clampGap,wrap,m2q,q2m,qmul,qc,q2rv,rv2q,slerp,err};
})();
if(typeof module!=='undefined')module.exports=K;
