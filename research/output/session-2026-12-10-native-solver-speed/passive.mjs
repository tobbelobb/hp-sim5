// Two serial unilateral cables with gravity and no motor work. The native
// block predictor sees two coupled rows across the shared moving mass.
import { createRequire } from 'node:module';
import path from 'node:path';
import fs from 'node:fs';
import { createHash } from 'node:crypto';

const [baseline, ...candidates] = process.argv.slice(2);
const require = createRequire(import.meta.url);
const E=160, H=9, L=5, J=16, dt=.002, g=9.81, steps=4500;
const probeCases = [
  {name:'nominal', mass:[.2,1], ea:[20000,20000]},
  {name:'stiff-top-heavy-bottom', mass:[.01,5], ea:[20000000,20000]},
  {name:'stiff-bottom-heavy-top', mass:[5,.01], ea:[20000,20000000]},
];
function run(artifact, iterations) {
  const resolved = fs.realpathSync(path.resolve(artifact));
  const addon = require(resolved);
  const traces = {};
  for (const {name,mass,ea} of probeCases) {
    const entities = new Float64Array(3*E);
    for(let i=0;i<3;i++) {
      const o=i*E;
      entities[o+1]=entities[o+8]=entities[o+91]=-i;
      for(const field of [6,13,20,24,82,89,96,100,103]) entities[o+field]=1;
      entities[o+50]=-1;
      entities[o+51]=entities[o+53]=1;
      for(const field of [104,106,115,116,117,118,119,120,127]) entities[o+field]=NaN;
      entities[o+124]=mass[i-1]??0;
      entities[o+128]=i;
      entities[o+75]=(i?1|4|128:0)|256;
    }
    const rowLen=H+2*L+J;
    const paths = new Float64Array(2*(rowLen+1));
    for(let i=0;i<2;i++) {
      const o=i*(rowLen+1);
      paths.set([rowLen,1,1000+i,ea[i],1/ea[i],0,iterations,0,1,0],o);
      paths.set([0,1,0,NaN,0,0,1,0,NaN,0],o+1+H);
      paths.set([2000+i,i,i+1,1,0,-i,0,0,-i-1,0],o+1+H+2*L);
    }
    const host=addon.create(entities,paths,2);
    try {
      const opts=host.options();
      opts[1]=-g; opts[4]=opts[5]=opts[12]=opts[13]=1; opts[9]=-1;
      const e=host.entities(), a=host.path(0), b=host.path(1);
      function observe() {
        const y=[e[1],e[E+1],e[2*E+1]];
        const v=[e[E+70],e[2*E+70]];
        // EA times half the square of tensile extension over the 1 m rest length.
        const spring=ea.reduce((sum,k,i)=>sum+.5*k*Math.max(0,y[i]-y[i+1]-1)**2,0);
        const energy=spring+mass.reduce((sum,m,i)=>sum+m*(g*y[i+1]+.5*v[i]**2),0);
        const forces=[a[H+2*L+11],b[H+2*L+11]];
        const state=[energy,...y.slice(1),...v,...forces];
        if(state.some(value=>!Number.isFinite(value))) throw Error('Nonfinite passive dynamics in '+name);
        return state;
      }
      const initial=observe();
      const samples=[initial];
      let maxGainJ=0,maxLossJ=0;
      for(let i=1;i<=steps;i++) {
        host.step(dt);
        const state=observe();
        maxGainJ=Math.max(maxGainJ,state[0]-initial[0]);
        maxLossJ=Math.max(maxLossJ,initial[0]-state[0]);
        if(i%10===0) samples.push(state);
      }
      traces[name]={initialEnergyJ:initial[0],maxGainJ,maxLossJ,samples};
    } finally {host.dispose();}
  }
  return {artifact:resolved,sha256:createHash('sha256').update(fs.readFileSync(resolved)).digest('hex'),iterations,traces};
}

const labels=['energy_J','upperPosition_m','lowerPosition_m','upperVelocity_m_s','lowerVelocity_m_s','upperTension_N','lowerTension_N'];
const base=run(baseline,20);
function simplify(result) {
  return {...result, traces:Object.fromEntries(Object.entries(result.traces).map(([name,trace])=>{
    const ref=base.traces[name];
    const peakDifferences=Object.fromEntries(labels.map((label,j)=>[label,
      Math.max(...trace.samples.map((row,i)=>Math.abs(row[j]-ref.samples[i][j])))]));
    const {samples,...rest}=trace;
    return [name,{...rest,peakDifferences,terminal:samples.at(-1)}];
  }))};
}
const runs=[base,run(baseline,64),...candidates.map(candidate=>run(candidate,20))];
console.log(JSON.stringify({steps,dt,probeCases,baseline:simplify(base),variants:runs.slice(1).map(simplify)},null,2));
