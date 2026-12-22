import sys; sys.path.insert(0,'/tmp/ac-hunt'); sys.path.insert(0,'.')
from e6 import *; from e11 import useraw
for n in ['benchmark_923c2baa_hangprinter_3.json','benchmark_923c2baa_hangprinter_4.json','mesh_benchmark_ac9000fe_hangprinter_3.json']:
    b=load(n); useraw(b); 
    if n[0]=='b': thin(b,8); b['sweeps']=b['sweeps'][:8]
    p0,c0=fit(copy.deepcopy(b)); print(n,'points',c0['points'],'sweeps',c0['sweeps'],'base accepted',c0['accepted'],'err %.2f'%np.abs(p0['anchors']-truth(b['machine_type'])).max())
    for sig in(0.01,.02,.035,.05):
        D=[];st=[];rm=[];tot=0
        for k in range(40):
            d=copy.deepcopy(b);noise(d,sig,np.random.default_rng(100+k));tot+=1
            try:p,c=fit(d)
            except Exception:continue
            ok=c['accepted'] and c['max_std_mm']<=.5 and c['max_fold_std_mm']<=1.5 and c['max_shift_mm']<=1
            if c['accepted']: D.append(p['anchors']-p0['anchors']);st.append(c['max_std_mm']);rm.append(c['rms_mm'])
        if len(D)>5:
            D=np.array(D);r=np.sqrt((D**2).mean(0)).max();m=np.abs(D).max((1,2))
            print(f'  sigma {sig} accepted {len(D)}/{tot} actual std worst coord {r:.2f} stated {np.median(st):.2f} ratio {r/np.median(st):.2f}; P(max>1mm) {np.mean(m>1):.2f} max {m.max():.2f} rms {np.median(rm):.3f}',flush=True)
        else: print('  sigma',sig,'accepted',len(D))
