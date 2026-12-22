import {world,body,contact,pos,vel,om,q,step} from './h.mjs';
let seed=1;const r=()=>{seed=(seed*16807)%2147483647;return seed/2147483647*2-1};
const E=(w,b,m,I,g)=>{const v=vel(w,b),W=om(w,b),Q=q(w,b);const l=Q.clone().conjugate().transformVector(W.clone());return .5*m*(v.x**2+v.y**2+v.z**2)+.5*(I[0]*l.x**2+I[1]*l.y**2+I[2]*l.z**2)+m*g*pos(w,b).z};
for(const mu of [0,.2,.6])for(const dt of [.002,.0005]){let worst=[0],pen=0,fails=0,rest=0;
for(let t=0;t<60;t++){const I0=.01;const I=[I0,I0,I0],m=.5; // isotropic: no gyro artefact
 const w=world(dt);const v=[r(),r(),r()*2],o=[r()*3,r()*3,r()*3];const b=body(w,{pos:[0,0,.12],m,I,vel:v,om:o});
 contact(w,b,{tip:t%2?[.0,.0,-.1]:null,mu,probes:[[.1,.12,0,.004],[-.1,.1,0,.004],[.13,-.1,0,.004],[-.07,-.1,0,.004]]});
 let e0=E(w,b,m,I,9.81);try{for(let i=0;i<1.5/dt;i++){step(w,dt);const e=E(w,b,m,I,9.81);if(e-e0>worst[0])worst=[e-e0,t,i,e0,e];e0=e;}
 pen=Math.min(pen,pos(w,b).z);const W=om(w,b),V=vel(w,b);rest=Math.max(rest,Math.hypot(W.x,W.y,W.z));}catch(e){fails++;if(fails<3)console.log('fail',t,e.message)}}
console.log('mu',mu,'dt',dt,'worst single-step energy gain J',worst,'fails',fails,'residual spin',rest);}
