import sys; sys.path.insert(0,'/tmp/ac-hunt'); sys.path.insert(0,'.')
from e4 import *
def noise(d,sig,rng):
    sc=d['config']['mm_per_degree']
    for s in d['sweeps']:
        for p in s['data_points']:
            n=rng.normal(0,sig,d['num_anchors'])
            for k in ('raw_angles_deg','mu'):
                if p.get(k): p[k]=[a+x/c for a,x,c in zip(p[k],n,sc)]
            for k in('fixed_error_angles_deg','fixed_error_angles_mu_deg'):
                if p.get(k): p[k]=[None if a is None else a+x/c for a,x,c in zip(p[k],n,sc)]
            for k,a in (('l_drive','drive_anchor'),('l_drive_mu','drive_anchor'),('l_sensor','sensor_anchor'),('l_sensor_mu','sensor_anchor')):
                if p.get(k) is not None: p[k]+=n[p.get('source_'+a,s[a])] if False else n[s[a]]
            for e in p.get('extra_sensor_ranges',[]):
                for k in('length_mm','length_mu_mm'):
                    if e.get(k) is not None: e[k]+=n[e['anchor']]
def thin(d,k):
    for s in d['sweeps']:
        q=s['data_points']; s['data_points']=[q[i] for i in sorted({int(round(x)) for x in np.linspace(0,len(q)-1,k)})]
def fit(d):
    s=profile_seed(d,use_noise_mean=True)
    return joint_fit(None,d,s,precision_mm=1.,use_noise_mean=True,log=lambda _:None,dataset_path='x')
if __name__=='__main__':
  for n in ['benchmark_923c2baa_hangprinter_3.json','benchmark_923c2baa_hangprinter_4.json','mesh_benchmark_ac9000fe_hangprinter_3.json','mesh_benchmark_ac9000fe_hangprinter_5.json','mesh_benchmark_ac9000fe_hangprinter_5_pulley_reduced.json']:
    base=load(n)
    for th in ((8,None) if n.startswith('bench') else (None,)):
        b=copy.deepcopy(base)
        if th: thin(b,th)
        p0,c0=fit(copy.deepcopy(b))
        for sig in (.02,.05):
            z=[];st=[];er=[];acc=0
            for k in range(15):
                d=copy.deepcopy(b); noise(d,sig,np.random.default_rng(k))
                try:p,c=fit(d)
                except Exception as e: continue
                if not c['accepted']: continue
                acc+=1; e=np.abs(p['anchors']-p0['anchors']).max(); er.append(e); st.append(c['max_std_mm']); z.append(e/c['max_std_mm'])
            if er: print(n[:42],th,c0['points'],'sig',sig,'acc',acc,'noise err med %.2f max %.2f std %.2f ratio med %.1f max %.1f'%(np.median(er),max(er),np.median(st),np.median(z),max(z)),flush=True)
            else: print(n[:42],th,sig,'none accepted')
