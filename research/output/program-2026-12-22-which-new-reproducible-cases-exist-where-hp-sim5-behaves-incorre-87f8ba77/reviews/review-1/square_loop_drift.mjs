// independent layered-S test path: a different machine, path and speed, optional HPREV patches
import fs from 'node:fs';
const R='/home/torbjorn/repos/hp-sim5/',im=p=>import(R+p);
const {createHeadlessWorld}=await im('hp-sim-3d/app/headlessWorld.js');const ecs=await im('src/js/cable_joints_3d/ecs.js');
const {CablePathComponent:CP,CableJointComponent:CJ}=await im('src/js/cable_joints_3d/cable_joints_core.js');
const {StepperMotorComponent:SM}=await im('hp-sim-3d/app/hangprinter_stepper_motor.js');
const [,,scene,speedS='.2',nS='30',sub='1',layer='1']=process.argv,speed=+speedS,loops=+nS;
const {world,dt}=createHeadlessWorld(fs.readFileSync(R+scene,'utf8'),{lineLayeringEnabled:layer==='1',physicsSubsteps:+sub});
const g=(i,T)=>world.getComponent(i,T),body=world.query([ecs.RigidBodyComponent])[0],pos=g(body,ecs.PositionComponent).pos,xyz=v=>[v.x,v.y,v.z];
// Commands are drum angles from S^-1 by bisection on my own numeric quadrature of the radius profile.
const rad=(t,b,h)=>{const n=Math.floor(t/(2*Math.PI)),r=b+h+2*h*n,p=b*(Math.PI/30)/(r+h),x=t-n*2*Math.PI-(2*Math.PI-p);return x<0?r:r+2*h*x/p};
const lines=world.query([CP]).map(id=>{const p=g(id,CP),[a,z]=[p.jointEntities[0],p.jointEntities.at(-1)].map(j=>g(j,CJ));return {spool:a.entityA,p,s0:p.stored[0],h:layer==='1'?p.cableHalfWidth:0,A:xyz(z.attachmentPointA_world),B:xyz(z.attachmentPointB_world)}}).filter((l,i,a)=>a.findIndex(o=>o.spool===l.spool)===i);
for(const l of lines){l.b=g(l.spool,ecs.RadiusComponent).radius;const T=l.T=new Float64Array(400001);l.st=5e-4;for(let i=1;i<T.length;i++)T[i]=T[i-1]+l.st*(l.h?rad((i-.5)*l.st,l.b,l.h):l.b);
 l.th=s=>{let a=0,z=T.length-1;while(z-a>1){const m=(a+z)>>1;T[m]<=s?a=m:z=m}return l.st*(a+(s-T[a])/(T[z]-T[a]))};l.t0=l.th(l.s0)}
const span=(l,d)=>Math.hypot(...l.B.map((x,k)=>x+d[k]-l.A[k]));
const go=d=>{for(const l of lines)g(l.spool,SM).commandedAngle=l.t0-l.th(l.s0-span(l,d)+span(l,[0,0,0]));world.update(dt)};
// square loop, side a, at height z, constant speed
const a=.4,z=.15,cs=[[-a/2,-a/2],[a/2,-a/2],[a/2,a/2],[-a/2,a/2]],n=Math.round(a/speed/dt);
for(let i=1;i<=1500;i++)go([-a/2*i/1500,-a/2*i/1500,z*i/1500]);
const loop=()=>{for(let c=0;c<4;c++){const p=cs[c],q=cs[(c+1)%4];for(let i=1;i<=n;i++)go([p[0]+(q[0]-p[0])*i/n,p[1]+(q[1]-p[1])*i/n,z])}for(let i=0;i<150;i++)go([cs[0][0],cs[0][1],z]);return xyz(pos)};
const s=loop();let prev=s,w=0,j=0,out=[];for(let c=1;c<=loops;c++){const p=loop(),e=q=>1e3*Math.hypot(...p.map((x,k)=>x-q[k]));w=Math.max(w,e(s));j=Math.max(j,e(prev));prev=p;if(c%Math.ceil(loops/8)===0)out.push(e(s).toFixed(3))}
console.log(`${scene.split('/').pop()} HPREV=${process.env.HPREV??''} layering=${layer} square 0.4 m, ${speed} m/s, ${sub} substep(s), ${loops} loops (${(loops*1.6).toFixed(0)} m): worst return error ${w.toFixed(4)} mm, largest loop-to-loop change ${j.toFixed(4)} mm, missed ${lines.reduce((m,l)=>m+g(l.spool,SM).missedSteps,0)}; samples ${out.join(' ')}`);
process.exit(0);
