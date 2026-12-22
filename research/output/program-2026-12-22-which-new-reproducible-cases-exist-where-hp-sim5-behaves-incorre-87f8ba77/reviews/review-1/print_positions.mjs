// Replay a bundled print; write tool positions so runs with different HPREV can be compared.
import fs from 'node:fs';import {Readable} from 'node:stream';const R='/home/torbjorn/repos/hp-sim5/',im=p=>import(R+p);
const {findMachine}=await im('machines/catalog.js');const {createHeadlessWorld}=await im('hp-sim-3d/app/headlessWorld.js');const {parseRrfMotorAxisMapFromConfigText:P}=await im('integrations/rrf/rrfFirmwareModel.js');
const {detectFileFormat}=await im('integrations/shared/fileFormatUtils.js');const {scheduleFirmwareRecording}=await im('integrations/shared/scheduleFirmwareRecording.js');const {scheduledStepCount}=await im('integrations/shared/scheduledCommands.js');
const ecs=await im('src/js/cable_joints_3d/ecs.js');
const [,,name,gc,max,out,contact]=process.argv,m=findMachine(name),read=p=>fs.readFileSync(R+p,'utf8'),key=Object.keys(m.compiled_commands).find(k=>k.includes(gc)),cp=m.compiled_commands[key].rrf;
const commands=await scheduleFirmwareRecording(Readable.toWeb(fs.createReadStream(R+cp)),detectFileFormat(cp),{dt:.002,driverToAxis:P(read(m.rrf_config)),maxSteps:Number(max)});
const {world,remote,dt}=createHeadlessWorld(read(m.scene),{lineLayeringEnabled:m.line_layering,closedLoopMotorsEnabled:true,...(contact?{printContact:true}:{})});
remote.commands=commands;const steps=scheduledStepCount(commands);const b=g=>world.getComponent(world.query([ecs.RigidBodyComponent])[0],g);const p=b(ecs.PositionComponent).pos;
const a=new Float64Array(3*steps);let tool=contact&&[...world.getResource('printContact').tools.values()][0];
const bins={},t0=performance.now();let pr=null,n=0,cn=0,maxN=0,wk=0;
for(let s=0;s<steps;s++){world.update(dt);a.set([p.x,p.y,p.z],3*s);
 if(tool){const N=tool.bedN+tool.materialN,t=tool.orientation.transformVector(tool.local),q=[t.x+tool.position.x,t.y+tool.position.y];if(pr&&N>0){cn++;const v=Math.hypot(q[0]-pr[0],q[1]-pr[1])/dt;maxN=Math.max(maxN,N);const k=`${N<1?'N<1':N<3?'1-3N':N<10?'3-10N':'>10N'} v${v<.005?'<5':v<.02?'5-20':v<.05?'20-50':'>50'}mm/s`;bins[k]=(bins[k]??0)+1}pr=q}}
if(out&&out!=='-')fs.writeFileSync(out,a);
console.log(name,gc,'HPREV='+(process.env.HPREV??''),'steps',steps,'layering',m.line_layering,((performance.now()-t0)/1e3).toFixed(0)+'s',(steps*dt/((performance.now()-t0)/1e3)).toFixed(1)+'x',tool?`contact ${(100*cn/steps).toFixed(0)}% of steps, peak N ${maxN.toFixed(1)}, of contact steps: ${Object.entries(bins).sort().map(([k,v])=>k+' '+(100*v/cn).toFixed(1)+'%').join(', ')}`:'');process.exit(0)
