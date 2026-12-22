// Pull one effector attachment down with the app's own grab spring (1000 N/m, 0.1 m rest), then let go. No slackened lines, no set pose.
import fs from 'node:fs';const R='/home/torbjorn/repos/hp-sim5/',im=p=>import(R+p);
const {createHeadlessWorld}=await im('hp-sim-3d/app/headlessWorld.js');const e=await im('src/js/cable_joints_3d/ecs.js');
const {CablePathComponent:CP,CableJointComponent:CJ,CableLinkComponent:CL}=await im('src/js/cable_joints_3d/cable_joints_core.js');const {GRAB_SPRING_STIFFNESS:K}=await im('hp-sim-3d/app/hangprinter_input.js');const V=(await im('src/js/cable_joints_3d/ecs.js'));
const [,,scene,pull=".35",ang="0",sd="0"]=process.argv,side=+sd;
const {world,dt}=createHeadlessWorld(fs.readFileSync(R+scene,'utf8'),{printContact:true});const g=(i,T)=>world.getComponent(i,T);
const pc=world.getResource('printContact'),[tool]=pc.tools.values(),body=tool.body;const V3=g(body,e.PositionComponent).pos.constructor;
const probes=[...pc.bedProbes.keys()].map(id=>({id,p:g(id,e.PositionComponent).pos}));const c=tool.position;
const a=+ang*Math.PI/180;const far=probes.sort((x,y)=>((y.p.x-c.x)*Math.cos(a)+(y.p.y-c.y)*Math.sin(a))-((x.p.x-c.x)*Math.cos(a)+(x.p.y-c.y)*Math.sin(a)))[0];

const P=far.p.clone(),n=new V3(0,0,1);for(let i=0;i<100;i++)world.update(dt);
const ptr=world.createEntity();world.addComponent(ptr,new e.PositionComponent(P.x,P.y,P.z));world.addComponent(ptr,new CL(P.x,P.y,P.z,null,n));
const j=world.createEntity();world.addComponent(j,CJ.fromWorld(far.id,ptr,.1,P,P));const path=world.createEntity();world.addComponent(path,new CP(world,[j],['attachment','attachment'],[true,true],K*.1));
const pp=g(ptr,e.PositionComponent).pos;let air=0,airUp=0,maxTip=0,maxN=0,tr=[];let pz=null;
const tip=()=>tool.orientation.transformVector(tool.local).z+tool.position.z;
const step=()=>{world.update(dt);const z=tip();maxTip=Math.max(maxTip,z);if(z>5e-4&&tool.bedN>0){air++;maxN=Math.max(maxN,tool.bedN);if(pz!==null&&z-pz>1e-7)airUp++}pz=z;tr.push([c.x,c.y,c.z,z])};
for(let i=1;i<=500;i++){pp.z=P.z-+pull*i/500;pp.x=P.x+side*Math.min(1,i/500);step()}for(let i=0;i<500;i++)step();
for(const x of [path,j,ptr])world.destroyEntity(x);for(let i=1;i<=250;i++){step()}for(let i=0;i<250;i++)step();
if(process.env.DUMP)fs.writeFileSync(process.env.DUMP,JSON.stringify(tr));
console.log('side',sd,scene.split('/').pop(),'HPREV='+(process.env.HPREV??''),'pull',pull,'angle',ang,`steps with nozzle >0.5 mm up while bedN>0: ${air} of 1500 (${airUp} rising), peak bedN then ${maxN.toFixed(1)} N, highest nozzle ${(1e3*maxTip).toFixed(1)} mm, tip z at 0.5/1/2/2.2/2.5 s: ${[249,499,999,1099,1249].map(i=>(1e3*tr[i][3]).toFixed(2)).join(' ')} mm`);process.exit(0)
