import sys; sys.path.insert(0,'.')
import numpy as np, itertools, time
from autocal.active_learning import SweepConfig
from autocal.pose_planning import predict_sweep_positions
from autocal.rough_bootstrap import assess_rough_geometry
from autocal.design import joint_fit
def machine(kind,rng):
    r=lambda a,b:rng.uniform(a,b)
    if kind=='slideprinter':
        f=lambda ang:(lambda R,t:[R*np.cos(t),R*np.sin(t)])(r(900,1950),np.deg2rad(ang+r(-25,25)))
        A=np.array([[0,-r(900,1950)],f(30),f(150)]);return A,2
    n=4 if kind in('hangprinter_3','hangprinter_4') else 5
    angs=[30,150] if n==4 else [0,90,180]
    A=[[0,-r(1000,3000),-r(20,700)]]
    for a in angs:
        R,t=r(1000,3000),np.deg2rad(a+r(-20,20));A.append([R*np.cos(t),R*np.sin(t),-r(20,700)])
    A.append([0,0,r(1200,3500)]);return np.array(A),3
def data(kind,A,d,sig=0,rng=None):
    n=len(A);sc=np.pi/6;sw=[];s=np.linalg.norm(A,axis=1).min()/2000
    ts=(250*s,-200*s,450*s) if d==2 else ((415*s,0.),(490*s,-480*s),(565*s,-875*s))
    for t in ts:
        for low in range(n-(d==3)):
            if d==2: fixed=(low,);tt=(t,)
            else: fixed=(low,n-1);tt=t
            free=[i for i in range(n) if i not in fixed]
            pairs=[(free[0],free[1])] if len(free)==2 else [(i,j) for i,j in itertools.combinations(free,2) if (i-j)%2==0] or [(free[0],free[1])]
            dr,se=pairs[0]
            cfg=SweepConfig(fixed,tt,dr,se);c=predict_sweep_positions(A,cfg,8,.2)
            if len(c)<8: continue
            L=np.linalg.norm(A-c[:,None],axis=2)-np.linalg.norm(A,axis=1)
            P=[]
            for row in L:
                p=dict(l_drive=row[dr],l_sensor=row[se],sensor_force_n=2.,raw_angles_deg=(row/sc).tolist())
                ex=[i for i in free if i not in(dr,se)]
                if ex:p['extra_sensor_ranges']=[dict(anchor=i,force_n=2.,length_mm=row[i],accepted=True) for i in ex]
                P.append(p)
            sw.append(dict(id=f's{len(sw)}',fixed_anchors=list(fixed),fixed_lengths=list(map(float,tt)),drive_anchor=dr,sensor_anchor=se,data_points=P,metadata={}))
    h=dict(version='2.0',machine_type=kind,num_anchors=n,dimensions=d,config={'mm_per_degree':[sc]*n,'max_travel_mm':420.*s,'force_tuning':{'force_low_n':.01,'force_mid_n':.4,'force_max_n':5.},
     'm666_before_data_collection':{'S':1e14,'U':[1]*n,'Y':[0]*n,'R':[30]*n,'N':[2]*n,'W':.08}})
    k=max(len(sw)-3,3)
    for x in sw[k:]: x['metadata']={'sensor_force_profile':True}
    return dict(h,sweeps=sw[:k]),dict(h,sweeps=sw[k:])
if __name__=='__main__':
  for kind in ('hangprinter_3','hangprinter_4','hangprinter_5'):
    t0=time.time();res={'good':0,'BAD':0};n=0
    while time.time()-t0<45 and n<100:
        rng=np.random.default_rng(n);n+=1;A,d=machine(kind,rng)
        try:
            r,p=data(kind,A,d);f,c=assess_rough_geometry(r,joint=True)
            if not c['ready']: k='nr rank%d conv%s diff%s inl%s std%s rms%.1f'%(c['rank'],c['converged'],c['restart_difference_mm']>25,c['inlier_fraction']>.8,(c['max_anchor_std_mm'] or 9e9)>25,round(c['rms_mm'],0))
            else:
                pl,ch=joint_fit(r,p,f['anchors'],precision_mm=1.,use_noise_mean=True,log=lambda _:None,dataset_path='x')
                e=np.abs(pl['anchors']-A).max()
                k=('good' if e<.1 else 'BAD') if ch['accepted'] else 'reject'
                if k=='BAD': print(kind,n-1,e,A.tolist(),pl['anchors'].round(1).tolist(),ch['max_std_mm'],flush=True)
        except Exception as x: k=str(x)[:60]
        res[k]=res.get(k,0)+1
    print(kind,n,res,flush=True)
