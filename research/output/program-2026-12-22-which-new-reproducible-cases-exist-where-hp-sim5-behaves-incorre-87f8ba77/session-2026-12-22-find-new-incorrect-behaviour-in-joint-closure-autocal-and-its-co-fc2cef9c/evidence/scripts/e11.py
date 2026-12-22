import sys; sys.path.insert(0,'/tmp/ac-hunt'); sys.path.insert(0,'.')
from e4 import *
import glob
def useraw(d):
    mm=np.array(d['config']['mm_per_degree'])
    for s in d['sweeps']:
        for p in s['data_points']:
            for f,r in(('fixed_error_angles_deg','raw_angles_deg'),('fixed_error_angles_mu_deg','mu')):
                if p.get(f) and p.get(r):
                    e=list(p[f])
                    for a,L in zip(s['fixed_anchors'],s['fixed_lengths']): e[a]=p[r][a]-L/mm[a]
                    p[f]=e
if __name__=='__main__':
  for f in sorted(glob.glob(R+'*benchmark*.json')):
    if 'noisy_0p5' in f or 'noisy_0p2' in f: continue
    b=load(Path(f).name); tr=truth(b['machine_type']); print('#',Path(f).name)
    run(copy.deepcopy(b),label='recorded',tr=tr); d=copy.deepcopy(b); useraw(d); run(d,label='actual encoder angle',tr=tr)
  b=load('benchmark_923c2baa_hangprinter_3.json'); mm=.5235987755982988
  for s in b['sweeps'][:3]:
    print(s['fixed_anchors'],s['fixed_lengths'])
    for p in s['data_points'][::4]: 
        a=s['fixed_anchors']; print('  sens',p.get('source_sensor_anchor',s['sensor_anchor']),'tgt mm',[round(p['fixed_target_angles_deg'][i]*mm,4) for i in a],'raw mm',[round(p['raw_angles_deg'][i]*mm,4) for i in a],'err mm',[round(p['fixed_error_angles_deg'][i]*mm,4) for i in a])
