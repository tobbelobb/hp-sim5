import sys,glob,json
sys.path.insert(0,'.')
import numpy as np
from pathlib import Path
from autocal.observations import load_observations
from autocal.design import joint_fit, profile_seed
from autocal.dataset_roles import normalize_dataset_point_roles
T={'hangprinter_3':None}
import re
def truth(mt):
    f={'hangprinter_3':'hp3','hangprinter_4':'hp4','hangprinter_5':'hp5','hangprinter_5_pulley_reduced':'hp5_pulley_reduced','slideprinter':'slideprinter'}[mt]
    t=open(f'RRF/run/vsd/sys/config_{f}.g').read()
    a=re.findall(r'\b([ABCDI])(-?[\d.]+):(-?[\d.]+):(-?[\d.]+)',[l for l in t.splitlines() if l.startswith('M669 A')][0])
    return np.array([[float(x) for x in r[1:]] for r in a])
if __name__=='__main__':
  for f in sorted(glob.glob('autocal/data/references/*benchmark*.json')):
    try:
        d=load_observations(Path(f)); d=normalize_dataset_point_roles(d) or d
        t=truth(d['machine_type'])[:,:d['dimensions']]
        s=profile_seed(d,use_noise_mean=True)
        p,c=joint_fit(None,d,s,precision_mm=1.,use_noise_mean=True,log=lambda _:None,dataset_path='x')
        print(Path(f).name,c['accepted'],c['failed_checks'],'err %.2f std %.2f fold %.2f shift %.2f path %.3f ext %.2f'%(np.abs(p['anchors']-t).max(),c['max_std_mm'],c['max_fold_std_mm'],c['max_shift_mm'],c['max_path_error_mm'],c['effective_extension_scale']),flush=True)
    except Exception as e: print(Path(f).name,type(e).__name__,str(e)[:150],flush=True)
