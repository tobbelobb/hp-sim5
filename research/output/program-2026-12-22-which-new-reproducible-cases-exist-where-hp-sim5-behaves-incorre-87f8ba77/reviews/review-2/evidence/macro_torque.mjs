import {live,timeline} from './_live_copy.mjs';
const cases={
 'A then B (report)':'G91\nG1 H2 X10 F1200\nG1 H2 Y10 F1200\nM400\nM569.4 P40.0 T0.05\nG4 P1000\nM569.4 P40.0 T0\nG1 H2 X10 F1200\nG90\n',
 'only A before pulse':'G91\nG1 H2 X10 F1200\nM400\nM569.4 P40.0 T0.05\nG4 P1000\nM569.4 P40.0 T0\nG1 H2 X10 F1200\nG90\n',
 'all axes G1':'G1 X20 Y10 Z20 F1200\nM400\nM569.4 P40.0 T0.05\nG4 P1000\nM569.4 P40.0 T0\nG1 X0 F1200\n',
 'pulse separated by a B move':'G91\nM569.4 P40.0 T0.05\nG1 H2 Y10 F1200\nM400\nM569.4 P40.0 T0\nG1 H2 X10 F1200\nG90\n',
};
for(const[n,g]of Object.entries(cases)){const{commands,replies}=await live(['G92 X0 Y0 Z0','M98 P"pulse.g"'],{files:{'sys/pulse.g':g}});
 const{events,duration}=timeline(commands);const last={};const mv=[];for(const[t,c]of events)if(c.type==='Move')for(const a of 'ABCD')if(c[a]!==undefined){if(last[a]!==undefined&&Math.abs(c[a]-last[a])>1e-9)mv.push(t);last[a]=c[a];}
 let segs=[];for(const t of mv){if(!segs.length||t-segs.at(-1)[1]>.3)segs.push([t,t]);else segs.at(-1)[1]=t;}
 console.log(n,'| motion segments',segs.map(s=>s.map(x=>x.toFixed(3)).join('-')).join(' '),'| torque',events.filter(([,c])=>/Mode/.test(c.type)).map(([t,c])=>`${c.type}@${t.toFixed(3)}`).join(' '),'| total',duration.toFixed(3));}
