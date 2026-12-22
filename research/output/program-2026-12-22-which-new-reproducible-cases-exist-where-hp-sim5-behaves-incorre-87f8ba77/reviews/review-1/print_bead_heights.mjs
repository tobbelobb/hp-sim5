// Full compiled print through the shipped pipeline: how far below its own nozzle gap does each bead land?
import fs from 'node:fs';import {Readable} from 'node:stream';const R='/home/torbjorn/repos/hp-sim5/',im=p=>import(R+p);
const {findMachine}=await im('machines/catalog.js');const {createHeadlessWorld}=await im('hp-sim-3d/app/headlessWorld.js');const {parseRrfMotorAxisMapFromConfigText:P}=await im('integrations/rrf/rrfFirmwareModel.js');
const {detectFileFormat}=await im('integrations/shared/fileFormatUtils.js');const {scheduleFirmwareRecording}=await im('integrations/shared/scheduleFirmwareRecording.js');const {scheduledStepCount}=await im('integrations/shared/scheduledCommands.js');
const [,,name,gc,max]=process.argv,m=findMachine(name),read=p=>fs.readFileSync(R+p,'utf8'),key=Object.keys(m.compiled_commands).find(k=>k.includes(gc)),cp=m.compiled_commands[key].rrf;
const commands=await scheduleFirmwareRecording(Readable.toWeb(fs.createReadStream(R+cp)),detectFileFormat(cp),{dt:.002,driverToAxis:P(read(m.rrf_config)),maxSteps:Number(max)});
const {world,remote,dt}=createHeadlessWorld(read(m.scene),{lineLayeringEnabled:m.line_layering,closedLoopMotorsEnabled:true,printContact:true});remote.commands=commands;const steps=scheduledStepCount(commands);
const s=[...world.getResource('printContact').tools.values()][0].surface,orig=s.deposit.bind(s),ev=[];s.deposit=(e,t,c)=>{orig(e,t,c);ev.push([...e.pos,e.landedPos[2],e.beadHeight,s.distance])};
const t0=performance.now();for(let i=0;i<steps;i++)world.update(dt);const wall=(performance.now()-t0)/1e3;
const h=s.height;let low=0,run=[],cur=0,len=0,total=0,zs=new Map();
for(let i=1;i<ev.length;i++){const e=ev[i],d=e[2]-h/2-e[3];const dl=e[5]-ev[i-1][5];total+=dl;zs.set((e[2]*1e4|0)/10,(zs.get((e[2]*1e4|0)/10)??0)+1);if(e[2]>1.4*h&&d>.6*h){low++;cur+=dl}else if(cur){run.push(cur);cur=0}}
console.log(name,gc,`${steps} steps in ${wall.toFixed(0)} s = ${(steps*dt/wall).toFixed(1)}x; bead ${(1e3*s.width).toFixed(2)}x${(1e3*h).toFixed(2)} mm; ${ev.length} deposits, ${(total).toFixed(1)} m; nozzle heights mm:count ${[...zs].sort((a,b)=>b[1]-a[1]).slice(0,8).map(x=>x.join(':')).join(' ')}; beads >0.6 layer low: ${low} (${(100*low/ev.length).toFixed(2)}%), in ${run.length} runs, longest ${(1e3*Math.max(0,...run)).toFixed(2)} mm`);process.exit(0)
