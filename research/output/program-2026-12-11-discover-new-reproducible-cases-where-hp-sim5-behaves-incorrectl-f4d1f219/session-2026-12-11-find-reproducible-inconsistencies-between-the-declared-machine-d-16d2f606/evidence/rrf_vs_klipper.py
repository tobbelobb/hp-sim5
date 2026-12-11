import math, sys
from defs import *
import itertools
pairs=set()
for m in CATALOG['machines']:
    pairs.add((m['rrf_config'], m['klipper_config']))
for r, k in sorted(pairs):
    p, a = rrf(r)
    kp, ks = klipper(k)
    labels=[l for l in LABELS if l in a]
    n=len(labels)
    issues=[]
    # anchors
    kl = sorted(ks)
    if len(kl)!=n: issues.append(f'anchor count rrf={n} klipper={len(kl)} {kl}')
    for i,l in enumerate(labels):
        ka=None
        if i < len(kl):
            s=ks[kl[i]]; ka=tuple(float(s['anchor_'+c]) for c in 'xyz')
        if ka is None or max(abs(x-y) for x,y in zip(a[l],ka))>1e-3:
            issues.append(f'anchor {l}: rrf={a[l]} klipper={ka}')
    def cmp(name, rv, kv, tol=1e-9):
        if rv is None and kv is None: return
        if rv is None or kv is None or len(rv)!=len(kv) or any(abs(x-y)>tol*max(1,abs(x)) for x,y in zip(rv,kv)):
            issues.append(f'{name}: rrf={rv} klipper={kv}')
    g=lambda c,k: p.get((c,k))
    cmp('U/mech_adv', floats(g('M666','U')), klist(kp.get('winch_mechanical_advantage')))
    cmp('N/lines_per_axis', floats(g('M666','N')) or [1.0]*n, klist(kp.get('winch_lines_per_axis')) or [1.0]*n)
    cmp('W/mover_weight', floats(g('M666','W')), klist(kp.get('winch_mover_weight')))
    cmp('S/spring', floats(g('M666','S')), klist(kp.get('winch_spring_constant')))
    cmp('I/min_force', floats(g('M666','I')), klist(kp.get('winch_min_force')))
    cmp('X/max_force', floats(g('M666','X')), klist(kp.get('winch_max_force')))
    cmp('Y/guy', floats(g('M666','Y')), klist(kp.get('winch_guy_wire_lengths')))
    cmp('Q/buildup', floats(g('M666','Q')), klist(kp.get('winch_buildup_factor')) or [0.0])
    cmp('K/flattening', floats(g('M666','K')) or [0.0], klist(kp.get('winch_spool_flattening')) or [0.0])
    cmp('T/home_tension', floats(g('M666','T')), klist(kp.get('winch_home_tension')))
    cmp('Z/init_storage', floats(g('M666','Z')), klist(kp.get('winch_initial_storage_tension')))
    cmp('M666.1C/compliance', floats(g('M666.1','C')), klist(kp.get('winch_structural_compliance')))
    cmp('B/ignore_gravity', [float(g('M666','B') or 0)], [1.0 if kp.get('ignore_gravity','false').lower() in ('true','1') else 0.0])
    cmp('P/ignore_pretension', [float(g('M666','P') or 0)], [1.0 if kp.get('ignore_pretension','false').lower() in ('true','1') else 0.0])
    am={'0':'none','1':'last_on_top','2':'all_on_top','3':'cube_corner'}
    if am.get(g('M666','A') or '0') != kp.get('winch_anchor_mode','none'):
        issues.append(f"anchor mode rrf A{g('M666','A')} klipper {kp.get('winch_anchor_mode')}")
    # rotation distance vs RRF spool circumference*gear/U ... klipper rotation_distance per motor rev in line mm?
    R=floats(g('M666','R')); U=floats(g('M666','U')); O=floats(g('M666','O')); L=floats(g('M666','L')); H=floats(g('M666','H'))
    for i,l in enumerate(labels):
        if i>=len(kl): break
        s=ks[kl[i]]
        rd=float(s['rotation_distance']); gr=s.get('gear_ratio')
        ratio=1.0
        if gr:
            for part in gr.split(','):
                a1,b1=part.split(':'); ratio*=float(a1)/float(b1)
        line_per_motor_rev = rd/ratio
        rrf_line_per_motor_rev = 2*math.pi*R[i]*L[i]/H[i]/U[i]
        if abs(line_per_motor_rev-rrf_line_per_motor_rev)>1e-3:
            issues.append(f'{l} line mm/motor rev: rrf={rrf_line_per_motor_rev:.4f} klipper={line_per_motor_rev:.4f} (rd={rd}, gear={gr}, O={O[i]})')
        for key in ('attachment_x','pulley_radius','swivel_axis_x'):
            if key in s: issues.append(f'{l} klipper has {key}={s[key]}')
    for key in ('E','J','C','V'):
        if g('M666',key) is not None and key not in 'J': issues.append(f'rrf M666 {key}={g("M666",key)}')
    for key in ('V','R','P','I'):
        if g('M669',key) is not None: issues.append(f'rrf M669 {key}={g("M669",key)}')
    print('==', r, '|', k)
    for x in issues: print('   ', x)
