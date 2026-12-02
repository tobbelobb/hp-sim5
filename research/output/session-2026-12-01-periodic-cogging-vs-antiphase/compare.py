"""Run from the hp-sim5 worktree with PYTHONPATH=. and OPENBLAS_NUM_THREADS=1."""
import copy
import hashlib
import json
from pathlib import Path
import subprocess

import numpy as np

from autocal import compliance as c
from autocal.swivel_pulley import line_geometry
from autocal.tools.anchor_errors import anchor_errors

TAU = 2*np.pi
ARCHIVE = Path(subprocess.check_output(['git', 'rev-parse', '--git-common-dir'], text=True).strip()).parent/'output/experiments'


def fit(x, y):
    if not len(y):
        return None, {}
    norms = np.linalg.norm(x, axis=0)
    active = norms > 1e-12
    z = x[:, active]/norms[active]
    n, p = z.shape
    singular = np.linalg.svd(z, compute_uv=False)
    rank = int(sum(singular > 1e-10))
    b = z[:, 0]
    independent = np.linalg.norm(b-z[:,1:] @ np.linalg.lstsq(z[:,1:], b, rcond=1e-10)[0])
    info = dict(n=n, cols=p, rank=rank, vif=float(independent**-2) if independent>1e-10 else None,
                condition=float(singular[0]/singular[-1]) if rank==p else None)
    if n <= rank or independent <= 1e-10:
        return None, info
    beta = np.linalg.lstsq(z,y,rcond=1e-10)[0]
    if n>=4:
        if p==1:
            beta[0] = np.median(y/b)
        for _ in range(3):
            r = y-z@beta
            scale = max(0.01, 1.4826*np.median(np.abs(r-np.median(r))))
            w = 1/np.sqrt(1+(r/(2.5*scale))**2)
            beta = np.linalg.lstsq(z*w[:,None],y*w,rcond=1e-10)[0]
    coeff = np.zeros(len(active))
    coeff[active] = beta/norms[active]
    info.update(k=float(coeff[0]), rmse_mm=float(np.mean((y-z@beta)**2)**.5))
    return coeff,info


def matrix(b,q,ti,tj,h=1,pooled=False,frequency=1):
    fourier = [q*(trig(m*frequency*tj)-trig(m*frequency*ti))
               for trig in [np.sin,np.cos] for m in range(1,h+1)]
    if pooled:
        fourier = [f.sum(axis=1) for f in fourier]
    return np.column_stack([b,*fourier])


def summarize(x,y,group,ea):
    beta,info = fit(x,y)
    if beta is None:
        return info
    info['ea_kn'] = ea/beta[0]/1000
    if x.shape[1]>3:
        p = (x.shape[1]-1)//2
        info['force_amp_n'] = (np.hypot(beta[1:1+p],beta[1+p:])/abs(beta[0])).tolist()
    error,base_error,stiffness = [],[],[]
    for g in np.unique(group):
        train = group != g
        fitted,_ = fit(x[train],y[train])
        if fitted is None or np.any((np.linalg.norm(x[train],axis=0)<1e-12)&(np.linalg.norm(x[~train],axis=0)>1e-12)):
            continue
        base,_ = fit(x[train,:1],y[train])
        error.extend(y[~train]-x[~train]@fitted)
        base_error.extend(y[~train]-x[~train,:1]@base)
        stiffness.append(ea/fitted[0]/1000)
    if error:
        info.update(cv_rows=len(error),cv_rmse_mm=float(np.mean(np.square(error))**.5),
                    cv_base_mm=float(np.mean(np.square(base_error))**.5),
                    cv_ea_range_kn=[min(stiffness),max(stiffness)])
    return info


def geometry(directory):
    log = directory/'sweeps.full_auto_log.jsonl'
    if log.exists():
        events = [json.loads(line) for line in log.read_text().splitlines()]
        summary = next(e for e in events if e.get('event')=='summary')
        choice = summary['selection']
        selected = next(e for e in events if e.get('iteration')==choice['iteration'])
        offsets = next(r['metrics']['home_offsets_mm'] for r in selected['runs'] if r['id']==choice['run_id'])
        return np.array(summary['fitted_anchors']), offsets
    m669 = json.loads((directory/'sweeps.headless/manifest.json').read_text())['firmware_initial']['M669']
    return np.array(anchor_errors(m669,m669)['reference_mm']), None


def recorded():
    result = {}
    for name in ['material-zero','material-h015','bootstrap-two','all','none','nominal','impaired']:
        path = ARCHIVE/f'hp5r-compliance-feedback-20261130-{name}'
        if name in ('nominal','impaired'):
            # Both earlier archives carry a selected fitted geometry.
            choices = sorted(ARCHIVE.glob(f'*compliance*{name}*/sweeps.json'))
            if not choices:
                continue
            path = choices[0].parent
        raw = (path/'sweeps.json').read_bytes()
        data = json.loads(raw)
        result[name] = entry = dict(sha256=hashlib.sha256(raw).hexdigest())
        if not c.has_compliance_probes(data):
            continue
        anchors,offsets = geometry(path)
        ea,n,u,extra = c._line_description(data)
        cfg = data['config']
        m666 = cfg['m666_before_data_collection']
        model = c.FlexModel.from_m666(m666,num_axes=len(n))
        swivel = c.swivel_geometry_from_m669(cfg['m669'],len(n))
        angle_scale = TAU*np.asarray(m666['J'])/1440/np.asarray(cfg['mm_per_degree'])
        prim = copy.deepcopy(data)
        for sw in prim['sweeps']:
            md = sw.get('metadata') or {}
            if 'compliance_probes' in md:
                md['compliance_probes'] = [p for p in md['compliance_probes'] if p.get('phase_role')!='antiphase']
        for branch in ['loading','unloading']:
            pairs = c.estimate_compliance_scale(data,anchors,offsets,branch=branch)
            base = c.estimate_compliance_scale(prim,anchors,offsets,branch=branch)
            branch_result = entry[branch] = dict(paired=pairs,primary_baseline=base)
            groups,rows = {},[]
            for s,p,direction,pid,role,_,_,sensor,held,f,length,*_ in c._probe_rows(data):
                probe = data['sweeps'][s]['metadata']['compliance_probes'][p]
                axes = [sensor,*probe.get('constant_force_anchors',[])]
                group = groups.setdefault((s,direction,pid,sensor),len(groups))
                material = c._probe_material_lengths(length[:,sensor],f,sensor,model)[0] if model and model.has_spool_physics else length[:,sensor]
                for i,j in c._branch_level_pairs(f,branch):
                    pos = c._position_at_lengths(anchors,length[i],np.zeros(len(n)) if offsets is None else offsets,swivel=swivel)
                    df = f[j]-f[i]
                    terms = c._step_terms(anchors,pos,sensor,held,df,length[j]-length[i],ea,n,u,extra,
                                          swivel=swivel,flex_model=model,force_high=max(f[i],f[j]))
                    if terms is None:
                        continue
                    a,b = terms
                    distance,unit = line_geometry(anchors,pos[None,:],swivel=swivel)
                    unit = unit[0]
                    comp = (u*distance[0]+extra)/(ea*u**2*n)
                    system = (unit[held].T/comp[held])@unit[held]
                    q = np.zeros(len(n))
                    q[axes] = -unit[sensor] @ np.linalg.solve(system,unit[axes].T)
                    q[sensor] -= comp[sensor]
                    assert np.isclose(q[sensor]*df,b)
                    q_sensor = np.zeros_like(q)
                    q_sensor[sensor] = q[sensor]
                    rows.append((material[j]-material[i]-a,b,q_sensor,q,length[i]*angle_scale,length[j]*angle_scale,
                                 group,role=='antiphase'))
            y,b,qs,q,ti,tj,group,companion = map(np.array,zip(*rows))
            for subset,keep in [('primary',~companion),('both',group>=0)]:
                dest = branch_result[subset] = {}
                def score(x):
                    return summarize(x[keep],y[keep],group[keep],ea)
                dest['scalar'] = score(b[:,None])
                if subset=='primary':
                    assert np.isclose(dest['scalar']['k'],base['k_hat'])
                for h in (1,2):
                    dest[f'sensor_h{h}'] = score(matrix(b,qs,ti,tj,h))
                    dest[f'all_torque_axes_h{h}'] = score(matrix(b,q,ti,tj,h))
                dest['shared_h1'] = score(matrix(b,qs,ti,tj,pooled=True))
    return result


def synthetic(rng, probes, levels, amp, second, friction, hyst, coverage, freq):
    """Solve static encoder motion with cogging at the resulting angle."""
    k = 1.25
    n = 4*probes
    motor = np.repeat(np.arange(4),probes)
    phi,phi2 = rng.uniform(-np.pi,np.pi,(2,4))
    a1 = amp*rng.uniform(.75,1.25,4)
    a2 = second*rng.uniform(.75,1.25,4)
    sector = rng.uniform(-np.pi,np.pi,4)[motor]
    angle = rng.uniform(-np.pi,np.pi,n)+TAU*rng.integers(-30,31,n) if coverage=='wide' else sector+rng.normal(0,.12,n)
    q = rng.uniform(.050,.085,n)*rng.uniform(.96,1.04,(3,n))
    radius = rng.uniform(.85,1.15,n)*rng.uniform(.98,1.02,(3,n))
    delta = rng.uniform(5,9,n)[None,:,None]*np.linspace(0,1,levels)[None,None,:]
    t0 = angle[None,:,None]+np.array([0,np.pi,np.pi/3])[:,None,None]
    dphi = TAU/(7.2*.2618)
    breakaway = -friction*np.clip(rng.normal(1,.4,(3,n,1)),0,2)*(1-np.exp(-delta/2))
    retained = hyst*delta*np.clip(rng.normal(1,.2,(3,n,1)),0,2)
    realized = delta+breakaway+retained
    def ripple(t):
        return a1[motor,None]*np.sin(freq*t+phi[motor,None])+a2[motor,None]*np.sin(2*freq*t+phi2[motor,None])
    y = -k*q[:,:,None]*realized
    for _ in range(32):
        y = -k*q[:,:,None]*(realized+(ripple(t0+dphi*y)-ripple(t0))/radius[:,:,None])
    noise = rng.normal(0,.008,y.shape)
    phase = t0+dphi*(y+noise)
    measured = (y+noise-noise[:,:,:1])[:,:,1:]
    nominal = (-q[:,:,None]*delta)[:,:,1:]
    q_model = np.broadcast_to((-q/radius)[:,:,None,None]*np.eye(4)[motor][None,:,None,:],(*nominal.shape,4))
    shift = (phase[1]-phase[0])%TAU
    verified = (abs(shift[:,1:]-np.pi)<=np.pi/4)&(abs(shift[:,:1]-np.pi)<=np.pi/4)
    fmt = lambda x: x.reshape((3,-1))
    return fmt(measured),fmt(nominal),q_model.reshape(3,-1,4),fmt(np.broadcast_to(phase[:,:,:1],nominal.shape)),fmt(phase[:,:,1:]),verified.ravel()


def monte_carlo():
    specs = [
        ('no cogging',0,0,0,0,'wide',1),
        ('small fundamental',.33,0,0,0,'wide',1),
        ('large fundamental',1,0,0,0,'wide',1),
        ('two harmonics',1,.30,0,0,'wide',1),
        ('two harmonics + friction + hysteresis',1,.30,.4,.15,'wide',1),
        ('clustered two harmonics',1,.30,0,0,'clustered',1),
        ('wrong nominal frequency (51 vs 50/rev)',1,0,0,0,'wide',1.02),
    ]
    sb = {}
    for name,*params in specs:
        sb[name] = {}
        for probes,levels in [(1,2),(1,3),(2,3),(6,3)]:
            methods = ['primary','paired','primary_h1','primary_h2','companion_h1','companion_h2','small_offset_h1','small_offset_h2']
            values = {method:[] for method in methods}
            verified = []
            rng = np.random.default_rng(12643)
            for _ in range(200):
                y,b,q,ti,tj,v = synthetic(rng,probes,levels,*params)
                verified.append(v.mean())
                candidates = [(b[0,:,None],y[0]),(np.where(v,(b[0]+b[1])/2,b[0])[:,None],np.where(v,(y[0]+y[1])/2,y[0]))]
                for selection in [[0],[0,1],[0,2]]:
                    sel = lambda arr: arr[selection].ravel()
                    for h in [1,2]:
                        candidates.append((matrix(sel(b),q[selection].reshape(-1,4),sel(ti)[:,None],sel(tj)[:,None],h),sel(y)))
                for method,(x,data) in zip(methods,candidates):
                    coef,info = fit(x,data)
                    if coef is not None and .2 <= coef[0] <= 5:
                        values[method].append((100*(1.25/coef[0]-1),info['vif']))
            dst = sb[name][f'{probes}x{levels}'] = {'verified_fraction':float(np.mean(verified))}
            for method,rows in values.items():
                if not rows:
                    dst[method] = {'accepted':0}
                    continue
                e,vif = np.array(rows).T
                dst[method] = dict(accepted=len(e),bias_pct=float(np.median(e)),medae_pct=float(np.median(abs(e))),
                                   p95_ae_pct=float(np.quantile(abs(e),.95)),median_vif=float(np.median(vif)))
    return sb


if __name__=='__main__':
    out = Path(__file__).parent
    for name,run in [('recorded',recorded),('synthetic',monte_carlo)]:
        (out/f'{name}.json').write_text(json.dumps(run(),indent=2,allow_nan=False)+'\n')
