const K=(()=>{
const PI=Math.PI;
const D=[0.1519,0,0,0.11235,0.08535,0.0819],A=[0,-0.24365,-0.21325,0,0,0],AL=[PI/2,0,0,PI/2,-PI/2,0];
const I=()=>[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1];
function mul(a,b){const c=new Array(16);for(let r=0;r<4;r++)for(let k=0;k<4;k++){let s=0;for(let j=0;j<4;j++)s+=a[r*4+j]*b[j*4+k];c[r*4+k]=s}return c}
function dh(t,d,a,al){const ct=Math.cos(t),st=Math.sin(t),ca=Math.cos(al),sa=Math.sin(al);return[ct,-st*ca,st*sa,a*ct,st,ct*ca,-ct*sa,a*st,0,sa,ca,d,0,0,0,1]}
function rz(t){const c=Math.cos(t),s=Math.sin(t);return[c,-s,0,0,s,c,0,0,0,0,1,0,0,0,0,1]}
function rx(t){const c=Math.cos(t),s=Math.sin(t);return[1,0,0,0,0,c,-s,0,0,s,c,0,0,0,0,1]}
const tr=(x,y,z)=>[1,0,0,x,0,1,0,y,0,0,1,z,0,0,0,1];
const BASE=rz(PI);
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
function ik(Tt,q0,tcp,it=120){let q=q0.slice();const L=2*PI;for(let n=0;n<it;n++){const{F,tool}=fk(q,tcp),e=err(Tt,tool),ep=Math.hypot(e[0],e[1],e[2]),eo=Math.hypot(e[3],e[4],e[5]);
 if(ep<2e-6&&eo<2e-5)return{q,ok:true};const J=jac(F,pos(tool)),lam=0.004+Math.min(0.05,ep*0.05);
 const M=J.map((r,i)=>J.map((s,j)=>r.reduce((acc,v,k)=>acc+v*s[k],0)+(i===j?lam*lam:0))),y=solve(M,e);if(!y)break;
 let dq=[0,1,2,3,4,5].map(c=>J.reduce((acc,r,k)=>acc+r[c]*y[k],0));const mx=Math.max(...dq.map(Math.abs));if(mx>0.25)dq=dq.map(v=>v*0.25/mx);
 q=q.map((v,i)=>Math.max(-L,Math.min(L,v+dq[i])))}
 const e=err(Tt,fk(q,tcp).tool);return{q,ok:Math.hypot(e[0],e[1],e[2])<1e-4&&Math.hypot(e[3],e[4],e[5])<1e-3}}
return{D,A,AL,I,mul,rz,rx,tr,inv,pos,col,fk,ik,m2q,q2m,qmul,qc,q2rv,rv2q,slerp,err};
})();
if(typeof module!=='undefined')module.exports=K;
