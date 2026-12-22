const R='/home/torbjorn/repos/hp-sim5/';
export const ecs=await import(R+'src/js/cable_joints_3d/ecs.js');
export const {NativePhysicsEngine}=await import(R+'src/js/cable_joints_3d/native_physics_engine.js');
export const core=await import(R+'src/js/cable_joints_3d/cable_joints_core.js');
const V=(await import(R+'src/js/cable_joints_3d/ecs.js'));
export function world(dt,g=[0,0,-9.81]){const w=new ecs.World();w.setResource('dt',dt);w.setResource('gravity',{x:g[0],y:g[1],z:g[2]});w.engine=new NativePhysicsEngine();return w;}
const inv=I=>I.map((r,i)=>r.map((x,j)=>i===j?1/x:0));
export function body(w,{pos=[0,0,0],vel=[0,0,0],om=[0,0,0],m=1,I=[1e-3,1e-3,1e-3],rot=true}){
 const b=w.createEntity();const add=(c)=>w.addComponent(b,c);
 add(new ecs.PositionComponent(...pos));add(new ecs.PrevFinalPosComponent(...pos));add(new ecs.VelocityComponent(...vel));add(new ecs.MassComponent(m));add(new ecs.GravityAffectedComponent());
 add(new ecs.OrientationComponent());add(new ecs.PrevFinalOrientationComponent());add(new ecs.AngularVelocityComponent(...om));
 const M=new ecs.MomentOfInertiaComponent();const T=I.map((x,i)=>[0,1,2].map(j=>i===j?x:0));M.inertiaTensor=T;M.invInertiaTensor=rot?inv(T):[[0,0,0],[0,0,0],[0,0,0]];add(M);add(new ecs.RigidBodyComponent([]));return b;}
export function contact(w,b,{tip=[0,0,0],mu=.2,probes=[]}={}){const ids=[];const o=w.getComponent(b,ecs.PositionComponent).pos;
 for(const p of probes){const id=w.createEntity();w.addComponent(id,new ecs.PositionComponent(o.x+p[0],o.y+p[1],o.z+p[2]));const lp=new ecs.PositionComponent(...p.slice(0,3)).pos;const lo=new ecs.OrientationComponent().quaternion;w.addComponent(id,new ecs.RigidBodyMemberComponent(b,lp,lo,0));w.getComponent(b,ecs.RigidBodyComponent).members.push(id);ids.push([id,p[3]??.004]);}
 const tool=tip&&{body:b,local:{x:tip[0],y:tip[1],z:tip[2]},top:0,base:0,compliance:0,backingCompliance:0,friction:mu,bedN:0,materialN:0};
 const c={tools:new Map(tool?[['t',tool]]:[]),bedProbes:new Map(ids),bedFriction:mu,prepare(){},advance(){}};w.setResource('printContact',c);return {tool,ids};}
export const pos=(w,b)=>w.getComponent(b,ecs.PositionComponent).pos;
export const vel=(w,b)=>w.getComponent(b,ecs.VelocityComponent).vel;
export const om=(w,b)=>w.getComponent(b,ecs.AngularVelocityComponent).omega;
export const q=(w,b)=>w.getComponent(b,ecs.OrientationComponent).quaternion;
export const step=(w,dt)=>w.engine.stepPhysics(w,dt);
