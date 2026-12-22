// Independent wrap check: sum raw queue_step intervals in the .serial, compare with playback via (a) schedule path, (b) browser worker protocol,
// (c) the same stream as text with 2^32 restored to the wrapped interval.
import fs from 'node:fs'; import {Readable} from 'node:stream';
const R='/home/torbjorn/repos/hp-sim5';
const {iterateSerialLines,createKlipperSerialDecoder}=await import(R+'/integrations/klipper/klipperSerialDecoder.js');
const {scheduleFirmwareRecording}=await import(R+'/integrations/shared/scheduleFirmwareRecording.js');
const {scheduledStepCount}=await import(R+'/integrations/shared/scheduledCommands.js');
const {FileFormat}=await import(R+'/integrations/shared/fileFormatUtils.js');
const {serveKlipperMcuCommandPlayer}=await import(R+'/integrations/klipper/klipperMcuCommandPlayer.js');
const [f,idle]=process.argv.slice(2);
const web=()=>Readable.toWeb(fs.createReadStream(f));
const dec=createKlipperSerialDecoder(); const lines=[];
for await(const l of iterateSerialLines(web(),dec)) lines.push(typeof l==='string'?l.trim():l);
const sum={},big=[];
lines.forEach((l,i)=>{const m=/queue_step oid=(\d+) interval=(\d+) count=(\d+) add=(-?\d+)/.exec(l);if(!m)return;const[,o,iv,c,a]=m.map(Number);
 sum[o]=(sum[o]||0)+iv*c+a*c*(c-1)/2; if(iv>5e7*2&&c===1)big.push([i,o,iv]);});
console.log('per-oid duration s (raw 32-bit sum):',Object.fromEntries(Object.entries(sum).map(([o,t])=>[o,+(t/5e7).toFixed(3)])));
console.log('long single-step intervals (s):',big.map(([,o,iv])=>`oid${o}:${(iv/5e7).toFixed(3)}`).join(' '),' expected gap mod 85.899 =',(idle%(2**32/5e7)).toFixed(3));
const s=await scheduleFirmwareRecording(web(),FileFormat.MCU_SERIAL,{dt:.002});
console.log('schedule path duration',scheduledStepCount(s)*.002);
let steps=0,h; const scope={postMessage(m){if(m.action==='idle')steps+=m.steps;else if(m.action==='gcode')steps+=1;if(m.type==='done')done();if(m.type==='error')console.log('ERR',m.message)},addEventListener(t,cb){h=cb}};
let done;const p=new Promise(r=>done=r); serveKlipperMcuCommandPlayer(scope);
await h({data:{type:'set_asap_mode',enable:true}});
h({data:{type:'filename_upload',filename:{name:'x.serial',stream:web}}}); await p;
console.log('browser worker protocol duration',steps*.002);
if(process.argv[4]){const k=+process.argv[4];const seen=new Set();const fixed=lines.map((l,i)=>{const b=big.find(x=>x[0]===i);return b?l.replace(/interval=\d+/,`interval=${b[2]+k*2**32}`):l;});
 const t=await scheduleFirmwareRecording(new Blob([fixed.join('\n')]).stream(),FileFormat.MCU_TEXT,{dt:.002});
 console.log(`with ${k} x 2^32 restored`,scheduledStepCount(t)*.002);}
