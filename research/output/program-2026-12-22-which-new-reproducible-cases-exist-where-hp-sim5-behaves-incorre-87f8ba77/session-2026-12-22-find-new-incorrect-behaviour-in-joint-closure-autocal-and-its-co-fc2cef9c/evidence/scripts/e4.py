import sys,copy
sys.path.insert(0,'.');sys.path.insert(0,'/tmp/ac-hunt')
import numpy as np
from pathlib import Path
from e3 import truth
from autocal.observations import load_observations
from autocal.design import joint_fit, profile_seed
from autocal.dataset_roles import normalize_dataset_point_roles
from autocal.json_schema import validate_payload
R='autocal/data/references/'
def load(n):
    d=load_observations(Path(R+n)); normalize_dataset_point_roles(d); return d
def pts(d): return [(s,p) for s in d['sweeps'] for p in s['data_points']]
def axis_map(d,ax,f):
    """apply f(mm) to one axis everywhere"""
    sc=d['config']['mm_per_degree'][ax]
    for s in d['sweeps']:
        s['fixed_lengths']=[f(v) if a==ax else v for a,v in zip(s['fixed_anchors'],s['fixed_lengths'])]
        for p in s['data_points']:
            for k in ('raw_angles_deg','mu','fixed_error_angles_deg','fixed_error_angles_mu_deg'):
                if p.get(k) and p[k][ax] is not None: p[k][ax]=f(p[k][ax]*sc)/sc
            for k,a in (('l_drive','drive_anchor'),('l_drive_mu','drive_anchor'),('l_sensor','sensor_anchor'),('l_sensor_mu','sensor_anchor')):
                aa=p.get('source_'+a,s[a])
                if s[a]==ax and p.get(k) is not None: p[k]=f(p[k])
            for e in p.get('extra_sensor_ranges',[]):
                if e['anchor']==ax:
                    for k in('length_mm','length_mu_mm'):
                        if e.get(k) is not None:e[k]=f(e[k])
def flip(ax): return lambda d: axis_map(d,ax,lambda v:-v)
def stuck(ax): return lambda d: axis_map(d,ax,lambda v:0.)
def rev_sweeps(d): d['sweeps'].reverse()
def rev_points(d):
    for s in d['sweeps']: s['data_points'].reverse()
def dup(d): d['sweeps']+=copy.deepcopy(d['sweeps'])
def duppt(d):
    for s in d['sweeps']: s['data_points']=[copy.deepcopy(p) for p in s['data_points'] for _ in (0,1)]
def trunc(d):
    for s in d['sweeps']: s['data_points']=s['data_points'][:len(s['data_points'])//2]
def shift(ax,mm): return lambda d: axis_map(d,ax,lambda v:v+mm)
def scale(ax,k): return lambda d: axis_map(d,ax,lambda v:v*k)
def nanp(d): d['sweeps'][1]['data_points'][2]['l_sensor']=float('nan'); d['sweeps'][1]['data_points'][2]['l_sensor_mu']=float('nan')
def nonep(d):
    d['sweeps'][1]['data_points'][2]['raw_angles_deg']=None
def reltype(t):
    def f(d): d['machine_type']=t
    return f
def run(d,mu=True,label='',tr=None):
    try:
        try: validate_payload(d,schema='sweep_dataset',source='x'); v='ok'
        except Exception as e: v='INVALID '+str(e)[:60]
        s=profile_seed(d,use_noise_mean=mu)
        p,c=joint_fit(None,d,s,precision_mm=1.,use_noise_mean=mu,log=lambda _:None,dataset_path='x')
        e=np.abs(p['anchors']-tr).max()
        print(f"{label:28s} {'ACCEPT' if c['accepted'] else 'reject'} err {e:.2f} std {c['max_std_mm']:.2f} shift {c['max_shift_mm']:.2f} path {c['max_path_error_mm']:.3f} ext {c['effective_extension_scale']:.2f} off {np.round(p['home_offsets_mm'],2)} schema {v} {c['failed_checks']}",flush=True)
        return p,c
    except Exception as e: print(f'{label:28s} raise {type(e).__name__} {str(e)[:90]} schema {v}',flush=True)
if __name__=='__main__':
  for n in ['mesh_benchmark_ac9000fe_hangprinter_3.json','mesh_benchmark_ac9000fe_hangprinter_4.json','mesh_benchmark_ac9000fe_hangprinter_5.json','mesh_benchmark_ac9000fe_hangprinter_5_pulley_reduced.json']:
    base=load(n); N=base['num_anchors']; tr=truth(base['machine_type'])
    print('######',n,len(base['sweeps']),len(pts(base)))
    run(copy.deepcopy(base),label='base',tr=tr); run(copy.deepcopy(base),mu=False,label='raw',tr=tr)
    ops=dict(rev_sweeps=rev_sweeps,rev_points=rev_points,dup=dup,duppt=duppt,trunc=trunc,nan=nanp,none=nonep)
    for a in (0,N-1): ops.update({f'flip{a}':flip(a),f'stuck{a}':stuck(a),f'shift{a}+3':shift(a,3.),f'shift{a}+10':shift(a,10.),f'scale{a}1.01':scale(a,1.01)})
    for t in ('hangprinter_4','hangprinter_3','hangprinter_5_pulley_reduced','hangprinter_5'):
        if t!=base['machine_type']: ops['type '+t]=reltype(t)
    for k,o in ops.items():
        d=copy.deepcopy(base); o(d); run(d,label=k,tr=tr)
