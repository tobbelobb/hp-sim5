"""Seeded analytic/property tests against double-precision SciPy ridge LS.

The legacy repo had plotting probes only (no runnable test.sh or asserted
accuracy/performance thresholds). These assertions use the firmware's 1e-3 N
solver tolerance, with explicit float roundoff allowances. Times are reported,
not gated on CPU-dependent wall clock limits.
"""
from pathlib import Path
import subprocess
import os
import unittest
from io import StringIO
import numpy as np
from scipy.optimize import lsq_linear

ROOT = Path(__file__).resolve().parent
HP5 = np.array([[0,-1900,-280],[1900,0,-280],[0,1900,-280],[-1900,0,-280],[0,0,1900]], float)
HP3 = np.array([[0,-1900,-280],[1645.448267,950,-280],[-1645.448267,950,-280],[0,0,1900]], float)
# HP3/HP4 are both four-axis machines; hp4 adds pulley reduction.


def case(p=(0,0,0), reduced=False, anchors=HP5, algorithm=0, **kw):
    n=len(anchors)
    c=dict(p=np.array(p, float), anchors=np.array(anchors, float), algorithm=algorithm,
           ignoreG=0, ignoreP=0, mass=.081, lam=.001, buildup=.043003, flattening=0., strained=0,
           lower=np.full(n,10. if reduced else 3.), upper=np.full(n,40. if reduced else 170.),
           ma=np.array(([2.]*(n-1)+[4.]) if reduced else [1.]*n),
           strands=np.array([2.]*(n-1)+[4. if n==5 else 3.]),
           guy=np.array([429.1]*(n-1)+[352.3]), attachments=np.zeros((n,3)),
           radius=np.zeros(n), axis=np.zeros((n,3)), home=np.zeros(n), initial_storage=np.zeros(n))
    c.update(kw)
    return c


def line(c):
    """Line lengths from the anchors and where each line leaves its anchor."""
    from test_swivel import reference as swivel
    lengths=np.linalg.norm(c['anchors']-c['p'],axis=1); exits=c['anchors'].copy()
    for i,r in enumerate(c['radius']):
        if r>0:
            axis=c['axis'][i]/np.linalg.norm(c['axis'][i])
            lengths[i],exits[i]=swivel(c['anchors'][i],axis,r,c['p'])
    return lengths,exits


def strand_rho(tensions, c, *, ea=20000.0, spool_radius=75.0):
    t_s = np.maximum(np.asarray(tensions, float) / (c['ma'] * c['strands']), 0.0)
    sink = np.minimum(c['flattening'] * t_s / (spool_radius ** 2), 0.5) if c['flattening'] > 0 else np.zeros_like(t_s)
    strain = (t_s / ea) if c['strained'] else np.zeros_like(t_s)
    return (1.0 - sink) / (1.0 + strain)


def spool_flex(c, tensions, stack=None):
    """Flex plus S5/S6 storage correction at home (or an explicit SpoolStack list)."""
    lengths=line(c)[0]; origin=line(dict(c,p=np.zeros(3)))[0]
    flex=(c['home']*(origin*c['ma']+c['guy'])-tensions*(lengths*c['ma']+c['guy']))/(20000*c['ma']**2*c['strands'])
    rest_payout = lengths - origin + flex
    rho_now = strand_rho(tensions, c)
    if stack is None:
        rho_init = strand_rho(c['initial_storage'], c)
        rho_eff = np.where(rest_payout < 0.0, rho_now, rho_init)
        storage = rest_payout * (1.0 / rho_eff - 1.0)
    else:
        storage = np.array([st.preview_enc(r, 1.0 - rn) - r for st, r, rn in zip(stack, rest_payout, rho_now)])
    return flex + storage


def matrix(c):
    d=line(c)[1]-c['p']
    lengths=np.linalg.norm(d,axis=1)
    a=np.divide(d,lengths[:,None],out=np.zeros_like(d),where=lengths[:,None]!=0).T
    radius=np.sqrt(np.mean(np.sum(c['attachments']**2,axis=1)))
    if radius > np.sqrt(1e-9/len(d)):
        a=np.vstack([a,np.cross(c['attachments']/radius,a.T).T])
    return a


def reference(c):
    a=matrix(c); n=a.shape[1]
    b=np.zeros(a.shape[0]); b[2]=0 if c['ignoreG'] else c['mass']*9.81
    lam=1e-5 if len(b)==6 else c['lam']
    lower=np.zeros(n) if c['ignoreP'] else c['lower']
    upper=np.maximum(c['upper'],lower)
    # lsq_linear requires strict intervals; eliminate fixed tensions first.
    free=upper>lower
    result=lower.copy()
    b=b-a[:,~free]@lower[~free]
    if np.any(free):
        augmented=np.vstack([a[:,free],np.sqrt(lam)*np.eye(sum(free))])
        result[free]=lsq_linear(augmented,np.r_[b,np.zeros(sum(free))],
            bounds=(lower[free],upper[free]),tol=1e-13,max_iter=300).x
    return result


def probe(cases, exe=None, *, line_trace=False):
    exe=exe or os.environ.get('FORCE_TEST_DRIVER',ROOT/'build/test_driver')
    rows=[]
    for c in cases:
        values=[len(c['anchors']),c['algorithm'],c['ignoreG'],c['ignoreP'],c['mass'],c['lam'],c['buildup'],c['flattening'],c['strained']]
        for key in ('p','anchors','lower','upper','ma','strands','guy','attachments','radius','axis','home','initial_storage'):
            values.extend(np.ravel(c[key]))
        for key, tag in [('structural', 'L3'), ('effector_reeving', 'RETURN')]:
            if key in c:
                values.extend([tag, *c[key]])
        rows.append(' '.join(map(str,values)))
    command = [str(exe), '--line-trace'] if line_trace else [str(exe)]
    run=subprocess.run(command, input='\n'.join(rows)+'\n',text=True,capture_output=True,check=True)
    out=[None if line=='invalid' else np.array(list(map(float,line.split()))) for line in run.stdout.splitlines()]
    expected = sum(len(c['anchors']) for c in cases) if line_trace else len(cases)
    assert len(out)==expected,run.stderr
    return out


class ForceTests(unittest.TestCase):
    def test_documented_trace(self):
        exe = os.environ.get('FORCE_TEST_DRIVER', ROOT / 'build/test_driver')
        run = subprocess.run([exe, '--trace'], input=(ROOT / 'trace_input.txt').read_text(),
                             check=True, text=True, capture_output=True)
        rows = np.genfromtxt(StringIO(run.stdout), names=True)
        np.testing.assert_array_equal(rows['axis'], range(5))
        np.testing.assert_allclose(rows['spring_mm'], rows['routed_mm'] * [2, 2, 2, 2, 4]
                                   + np.array([429.1 + 85.512] * 4 + [352.3]), atol=.0005, rtol=0)
        np.testing.assert_allclose(rows['proximal_N'], rows['strand_N'])
        np.testing.assert_allclose(rows['payout_mm'],
                                   rows['rest_mm'] + rows['storage_correction_mm'], atol=.00005)
        self.assertAlmostEqual(rows['payout_mm'][0], -274.106, places=3)
        self.assertEqual(rows['steps'][0], -47464)

    def test_effector_reeving_contributes_to_home_and_current_compliance(self):
        extra = np.array([85.512, 10., 0., 20., 2.])
        c = case([220, -311, 92], reduced=True, home=np.full(5, 5.), structural=np.full(5, .02))
        plain, extended = probe([c, dict(c, effector_reeving=extra)])
        np.testing.assert_array_equal(plain[:5], extended[:5])
        expected = (c['home'] - plain[:5]) * extra / (20000. * c['ma']**2 * c['strands'])
        np.testing.assert_allclose(extended[5:10] - plain[5:10], expected, atol=1e-6, rtol=0)
        for bad in ([-1.] * 5, [np.nan] * 5, [1.] * 4):
            self.assertIsNone(probe([dict(c, effector_reeving=bad)])[0])

    def test_trace_accounts_for_payout_at_the_rounded_step(self):
        c = case([220, -311, 92], reduced=True, buildup=0., flattening=.015, strained=1)
        routed, elastic, storage, payout, rounding = np.array(probe([c], line_trace=True)).T
        origin = line(dict(c, p=np.zeros(3)))[0]
        np.testing.assert_allclose(routed, line(c)[0], atol=.0002)
        tensions = reference(c)
        expected_elastic = spool_flex(dict(c, strained=0, flattening=0.), tensions)
        np.testing.assert_allclose(elastic, expected_elastic, atol=.0001)
        np.testing.assert_allclose(storage, spool_flex(c, tensions) - expected_elastic, atol=.0001)
        np.testing.assert_allclose(payout, routed - origin + elastic + storage, atol=.0002)
        steps_per_mm = c['ma'] * 3200 * 255 / (2 * np.pi * 75 * 20)
        expected_rounding = np.rint(payout * steps_per_mm) / steps_per_mm - payout
        np.testing.assert_allclose(rounding, expected_rounding, atol=.00008)

    def test_analytic_opposing_pairs_and_two_null_directions(self):
        c=case(); t=probe([c])[0][:5]
        a=matrix(c); h=280/np.hypot(1900,280)
        expected=np.r_[[h*(3-.081*9.81)/(4*h*h+.001)]*4,3.]
        np.testing.assert_allclose(t,expected,atol=3e-5)
        # Independent AC and BD pretension directions, each coupled to I.
        v=np.array([[1,0,1,0,2*h],[0,1,0,1,2*h]]).T
        np.testing.assert_allclose(a@v,0,atol=1e-14)
        self.assertEqual(np.linalg.matrix_rank(v),2)
        cases=[case(lower=np.array(x,float)) for x in
               ([12,3,12,3,3],[3,12,3,12,3],[12,12,12,12,3])]
        for c,r in zip(cases,probe(cases)):
            np.testing.assert_allclose(r[:5],reference(c),atol=3e-4)
        print('analytic: two independent AC/BD modes; centre tension',t)

    def test_released_cable_can_hit_opposite_bound(self):
        c=case([359.94156306,146.46334715,365.59173919],
               lower=np.array([14.3142437,2.13110311,10.74169376,4.82548273,10.33616582]),
               upper=np.array([39.94422401,58.98935271,67.59582286,47.95212782,19.38067176]),
               mass=1.4498027524324402)
        # I is released from Tmin and hits Tmax; B/C must still be released.
        t=probe([c])[0][:5]
        np.testing.assert_allclose(t,reference(c),atol=1e-4)
        self.assertGreater(t[1],10.)

    def test_random_reference_limits_and_scaling(self):
        rng=np.random.default_rng(5505); cases=[]
        for anchors,reduced in ((HP5,False),(HP5,True),(HP3,False),(HP3,True)):
            for i in range(300):
                p=rng.uniform([-1400,-1400,-279],[1400,1400,1899])
                c=case(p,reduced,anchors,lower=rng.uniform(0,15,len(anchors)),
                       upper=rng.uniform(16,80,len(anchors)),mass=rng.uniform(0,3),
                       ignoreG=int(i%13==0),ignoreP=int(i%11==0),buildup=0 if i%2 else .043003)
                if i%17==0: c['upper'][0]=c['lower'][0]  # fixed bound
                if i%3==0:  # swivel pulleys, homed under tension
                    c['radius']=rng.uniform(5,60,len(anchors)); c['axis']=rng.normal(size=(len(anchors),3))
                    c['home']=rng.uniform(0,40,len(anchors))
                cases.append(c)
        max_t=max_obj=max_flex=max_motor=0.; times=[]; max_residual=0.
        for c,r in zip(cases,probe(cases)):
            n=len(c['anchors']); t=r[:n]; exact=reference(c)
            lo=np.zeros(n) if c['ignoreP'] else c['lower']
            self.assertTrue(np.all(t>=lo-2e-4) and np.all(t<=np.maximum(c['upper'],lo)+2e-4))
            self.assertTrue(np.all(np.isfinite(r)))
            err=np.max(np.abs(t-exact)); max_t=max(max_t,err)
            a=matrix(c); b=np.array([0,0,0 if c['ignoreG'] else c['mass']*9.81])
            objective=lambda x: np.sum((a@x-b)**2)+c['lam']*np.sum(x*x)
            excess=objective(t)-objective(exact);max_obj=max(max_obj,excess)
            self.assertLess(excess,0.003)
            self.assertLess(err,.002)
            lengths=line(c)[0]; origin=line(dict(c,p=np.zeros(3)))[0]
            flex=(c['home']*(origin*c['ma']+c['guy'])-t*(lengths*c['ma']+c['guy']))/(20000*c['ma']**2*c['strands'])
            fe=np.max(np.abs(flex-r[n:2*n]));max_flex=max(max_flex,fe)
            np.testing.assert_allclose(r[n:2*n],flex,atol=2e-5,rtol=2e-5)
            lines=lengths-origin+flex
            me=np.max(np.abs(r[2*n:3*n]-lines));max_motor=max(max_motor,me)
            self.assertLess(me,.012)  # half a 3200-step motor increment + float cancellation
            max_residual=max(max_residual,np.linalg.norm(a@t-b));times.append(r[-1])
        print(f'1200 random QP: max reference tension error {max_t:.6g} N, objective excess {max_obj:.6g}, flex error {max_flex:.3g} mm, motor error {max_motor:.4g} mm; mean {np.mean(times):.3g} us; infeasible residual up to {max_residual:.3g} N')

    def test_strained_and_flattened_spool_storage(self):
        rng=np.random.default_rng(1717); cases=[]
        for anchors,reduced in ((HP5,False),(HP5,True),(HP3,False),(HP3,True)):
            for i in range(50):
                p=rng.uniform([-1400,-1400,-279],[1400,1400,1899])
                c=case(p,reduced,anchors,buildup=0.,flattening=(.015,0.,.015,0.)[i%4],strained=int(i%4 in (1,2)))
                if i%2: c['home']=rng.uniform(0,40,len(anchors))  # lines homed under G5 tension
                if i%3==0: c['initial_storage']=rng.uniform(0,40,len(anchors))  # independent S6 baseline (else 0)
                cases.append(c)
        max_flex=max_motor=max_effect=0.
        for c,r in zip(cases,probe(cases)):
            n=len(c['anchors']); flex=spool_flex(c,r[:n])
            plain=dict(c,flattening=0.,strained=0)
            max_effect=max(max_effect,np.max(np.abs(flex-spool_flex(plain,r[:n]))))
            np.testing.assert_allclose(r[n:2*n],flex,atol=3e-5,rtol=2e-5)
            max_flex=max(max_flex,np.max(np.abs(r[n:2*n]-flex)))
            lines=line(c)[0]-line(dict(c,p=np.zeros(3)))[0]+flex
            max_motor=max(max_motor,np.max(np.abs(r[2*n:3*n]-lines)))
            self.assertLess(max_motor,.012)
        self.assertGreater(max_effect,.5)
        # Buildup describes another spool model; the configuration layer rejects mixing them, and negative S6 is rejected.
        for flattening,strained in ((.015,0),(0.,1)):
            self.assertIsNone(probe([case(flattening=flattening,strained=strained)])[0])
        self.assertIsNone(probe([case(buildup=0.,flattening=-.015)])[0])
        self.assertIsNone(probe([case(buildup=0.,flattening=.015,strained=1,initial_storage=np.array([-1.,0.,0.,0.,0.]))])[0])
        self.assertIsNone(probe([case(buildup=0.,flattening=.015,strained=1,initial_storage=np.array([np.nan,0.,0.,0.,0.]))])[0])
        print(f'200 spool storage poses: up to {max_effect:.4g} mm correction, flex error {max_flex:.3g} mm, motor error {max_motor:.4g} mm')

    def test_home_tension_and_initial_storage_tension_are_decoupled(self):
        # Pure unwind from origin on reduced HP5 (axis 4 unwinds as Z drops):
        # G5 homeTension changes elastic flex only; S6 initialStorageTension changes prewound storage only.
        p_unwind = (0.0, 0.0, -400.0)
        base = case(p_unwind, reduced=True, buildup=0., flattening=0.05, strained=1,
                    lower=np.full(5, 25.0), upper=np.full(5, 25.0),
                    home=np.zeros(5), initial_storage=np.zeros(5))
        with_home = case(p_unwind, reduced=True, buildup=0., flattening=0.05, strained=1,
                         lower=np.full(5, 25.0), upper=np.full(5, 25.0),
                         home=np.full(5, 40.0), initial_storage=np.zeros(5))
        with_both = case(p_unwind, reduced=True, buildup=0., flattening=0.05, strained=1,
                         lower=np.full(5, 25.0), upper=np.full(5, 25.0),
                         home=np.full(5, 40.0), initial_storage=np.full(5, 18.0))
        tr_base = np.array(probe([base], line_trace=True))
        tr_home = np.array(probe([with_home], line_trace=True))
        tr_both = np.array(probe([with_both], line_trace=True))
        # Axis 4 pays out (rest_payout > 0). When S6=0, storage==0 even when G5 home=40 N!
        self.assertAlmostEqual(tr_base[4, 2], 0.0, places=6)
        self.assertAlmostEqual(tr_home[4, 2], 0.0, places=6)
        self.assertGreater(abs(tr_home[4, 1] - tr_base[4, 1]), 0.1)
        # Adding S6=18 N shifts storage on unwound axis 4 while keeping elastic stretch identical to with_home.
        self.assertAlmostEqual(tr_both[4, 1], tr_home[4, 1], places=6)
        self.assertGreater(abs(tr_both[4, 2]), 0.01)

    def test_multi_reversal_history_and_speculative_queries(self):
        exe = os.environ.get('FORCE_TEST_DRIVER', ROOT / 'build/test_driver')
        c = case((0, 0, 0), reduced=True, buildup=0., flattening=0.05, strained=1,
                 home=np.full(5, 45.0), initial_storage=np.full(5, 18.0))
        steps = [
            ('COMMIT', (400.0, -300.0, 200.0)),
            ('PREVIEW', (100.0, 100.0, 400.0)),  # speculative query must not mutate
            ('COMMIT', (-350.0, 450.0, 350.0)),
            ('COMMIT', (250.0, 200.0, 50.0)),
            ('PREVIEW', (-200.0, -100.0, 500.0)),
            ('COMMIT', (0.0, 0.0, 0.0)),
        ]
        head = [5, c['algorithm'], c['ignoreG'], c['ignoreP'], c['mass'], c['lam'],
                c['buildup'], c['flattening'], c['strained'], len(steps)]
        for key in ('anchors', 'lower', 'upper', 'ma', 'strands', 'guy', 'attachments', 'radius', 'axis', 'home', 'initial_storage'):
            head.extend(np.ravel(c[key]))
        lines = [' '.join(map(str, head))]
        for op, p in steps:
            lines.append(f'{op} {p[0]} {p[1]} {p[2]}')
        res = subprocess.run([str(exe), '--trajectory'], input='\n'.join(lines) + '\n',
                             text=True, capture_output=True, check=True)
        out_rows = [np.array(list(map(float, ln.split()))) for ln in res.stdout.splitlines()]
        assert len(out_rows) == len(steps)
        # Reconstruct exact LIFO expectations independently (S6 uses initial_storage, NOT G5 home)
        rho0 = strand_rho(c['initial_storage'], c)
        origin = line(dict(c, p=np.zeros(3)))[0]
        # Independent LIFO state in double precision
        coils = [[] for _ in range(5)]
        enc = np.zeros(5)
        rest = np.zeros(5)
        for row, (op, p) in zip(out_rows, steps):
            c_step = dict(c, p=np.array(p, float))
            t = reference(c_step)
            lengths = line(c_step)[0]
            elast = (c['home'] * (origin * c['ma'] + c['guy']) - t * (lengths * c['ma'] + c['guy'])) / (20000.0 * c['ma']**2 * c['strands'])
            rest_tgt = lengths - origin + elast
            rho_now = strand_rho(t, c)
            enc_pred = np.zeros(5)
            for ax in range(5):
                dr = rest_tgt[ax] - rest[ax]
                if dr < 0:
                    enc_pred[ax] = enc[ax] + dr / rho_now[ax]
                else:
                    rem, de = dr, 0.0
                    for g, cr in reversed(coils[ax]):
                        if rem <= cr:
                            de += g * (rem / cr); rem = 0.0; break
                        de += g; rem -= cr
                    enc_pred[ax] = enc[ax] + de + rem / rho0[ax]
                if op == 'COMMIT':
                    if dr < 0:
                        coils[ax].append([enc[ax] - enc_pred[ax], rest[ax] - rest_tgt[ax]])
                    else:
                        rem = dr
                        while rem > 0 and coils[ax]:
                            g, cr = coils[ax][-1]
                            if rem < cr:
                                f = (cr - rem) / cr
                                coils[ax][-1] = [g * f, cr * f]; rem = 0.0
                            else:
                                rem -= cr; coils[ax].pop()
                    enc[ax] = enc_pred[ax]; rest[ax] = rest_tgt[ax]
            for ax in range(5):
                got_el, got_st, _, got_enc, got_rest, got_cnt = row[6*ax:6*ax+6]
                # Flex computes routed lengths in float32 (~2e-5 to 1e-4 mm on ~2m cables)
                self.assertAlmostEqual(got_st, enc_pred[ax] - rest_tgt[ax], places=3)
                self.assertAlmostEqual(got_enc, enc[ax], places=3)
                self.assertAlmostEqual(got_rest, rest[ax], places=3)
                self.assertEqual(int(got_cnt), len(coils[ax]))

        # Second check: pure wind-then-unwind back to matched home tension at origin must close enc == 0
        c0 = case((0, 0, 0), reduced=True, buildup=0., flattening=0.05, strained=1)
        f0 = reference(c0)
        c0['home'] = f0
        c0['initial_storage'] = f0
        steps2 = [
            ('COMMIT', (0.0, 0.0, 600.0)),   # top anchor winds in ~600 mm
            ('COMMIT', (0.0, 0.0, 200.0)),   # partial unwind under lower tension
            ('COMMIT', (0.0, 0.0, 0.0)),     # return to origin (~0 closure within float32 QP tolerance)
            ('COMMIT', (0.0, 0.0, -20.0)),   # unwind past origin drains any 1e-6 mm residual coil -> count == 0
        ]
        head2 = [5, c0['algorithm'], c0['ignoreG'], c0['ignoreP'], c0['mass'], c0['lam'],
                 c0['buildup'], c0['flattening'], c0['strained'], len(steps2)]
        for key in ('anchors', 'lower', 'upper', 'ma', 'strands', 'guy', 'attachments', 'radius', 'axis', 'home', 'initial_storage'):
            head2.extend(np.ravel(c0[key]))
        lines2 = [' '.join(map(str, head2))] + [f'{op} {p[0]} {p[1]} {p[2]}' for op, p in steps2]
        res2 = subprocess.run([str(exe), '--trajectory'], input='\n'.join(lines2) + '\n',
                              text=True, capture_output=True, check=True)
        rows2 = [np.array(list(map(float, ln.split()))) for ln in res2.stdout.splitlines()]
        # At (0,0,0), top anchor (index 4) closes to enc ~ 0; at (0,0,-20), coil stack is completely drained.
        self.assertAlmostEqual(rows2[2][6*4 + 3], 0.0, places=4)
        self.assertEqual(int(rows2[3][6*4 + 5]), 0)

        # Third check: F1 -> wind -> F0 -> move -> F1 tracks coils through F0, and REBASE shifts enc/rest preserving deficit.
        steps3 = [
            ('COMMIT', (350.0, -250.0, 220.0)),  # F1 winds under tension
            ('FLEX0', None),                     # F0 disables compensation output
            ('COMMIT', (120.0, 260.0, 480.0)),   # move under F0 must still track physical coils!
            ('FLEX1', None),                     # re-enable F1
            ('REBASE', (0.0, 0.0, 0.0)),       # coordinate rebase to winding-direction origin preserves coils & deficit
            ('EVAL', (0.0, 0.0, 0.0)),
            ('COMMIT', (0.0, 0.0, 0.0)),     # zero-motion commit at rebased pose must not change coils or deficit
        ]
        head3 = list(head2)
        head3[9] = len(steps3)
        lines3 = [' '.join(map(str, head3))] + [
            op if p is None else f'{op} {p[0]} {p[1]} {p[2]}' for op, p in steps3
        ]
        res3 = subprocess.run([str(exe), '--trajectory'], input='\n'.join(lines3) + '\n',
                              text=True, capture_output=True, check=True)
        rows3 = [np.array(list(map(float, ln.split()))) for ln in res3.stdout.splitlines()]
        # After F0 move on row 2, coils are non-zero on axes that wound (e.g., axis 4 wound further at z=480)
        self.assertGreater(int(rows3[2][6*4 + 5]), 0)
        # Re-enabling F1 on row 3 keeps exact same enc/rest/coils; REBASE on row 4 preserves deficit & coils
        deficit_before = rows3[3][3*4 + 1] - rows3[3][3*4 + 0]
        cnt_before = int(rows3[3][3*4 + 2])
        self.assertEqual(int(rows3[4][3*4 + 2]), cnt_before)
        self.assertAlmostEqual(rows3[4][3*4 + 1] - rows3[4][3*4 + 0], deficit_before, places=6)
        self.assertAlmostEqual(rows3[5][6*4 + 1], -deficit_before, places=6)
        self.assertEqual(int(rows3[6][6*4 + 5]), cnt_before)
        self.assertAlmostEqual(rows3[6][6*4 + 4] - rows3[6][6*4 + 3], deficit_before, places=6)
        self.assertAlmostEqual(rows3[6][6*4 + 2], rows3[5][6*4 + 2], places=6)

    def test_continuity_slack_and_tikhonov_limits(self):
        path=[case((x,100,200)) for x in np.linspace(-1400,1400,1401)]
        t=np.array([r[:5] for r in probe(path)])
        max_step=np.max(np.abs(np.diff(t,axis=0)))
        exact=np.array([reference(c) for c in path])
        np.testing.assert_allclose(np.diff(t,axis=0),np.diff(exact,axis=0),atol=.005)
        self.assertLess(max_step,6.) # genuine steep slope at the feasibility boundary
        # Outside support hull: exact equilibrium may require negative tension.
        cases=[case((1800,300,1800),algorithm=a,ignoreP=p) for a in (0,1) for p in (0,1)]
        r=probe(cases)
        self.assertGreaterEqual(np.min(r[1][:5]),0)
        self.assertGreaterEqual(np.min(r[3][:5]),0) # never push on a cable
        capped=case((1800,300,1800),algorithm=1,ignoreP=1,mass=10,upper=np.full(5,.1))
        self.assertLessEqual(max(probe([capped])[0][:5]),.100001)
        # Tikhonov must retain its best-effort minimum, rather than clamp to Tmin.
        ti=probe([case(algorithm=1)])[0][:5]
        self.assertTrue(np.all(ti>=0) and np.all(ti<=170))
        self.assertGreater(max(3-ti), .2)
        self.assertLess(max(3-ti), .3)
        print(f'continuity: max tension change {max_step:.6g} N / 2 mm; Tikhonov centre Tmin shortfall {max(3-ti):.6g} N; ignorePretension clamped minimum {min(r[3][:5]):.6g} N')

    def test_tikhonov_workspace_and_cable_permutations(self):
        rng=np.random.default_rng(52)
        cases=[case(rng.uniform([-1400,-1400,-279],[1400,1400,1899]),algorithm=1)
               for _ in range(250)]
        results=probe(cases); max_res=shortfall=0.; times=[]
        for c,r in zip(cases,results):
            t=r[:5]
            self.assertTrue(np.all(np.isfinite(r)))
            self.assertTrue(np.all(t>=0) and np.all(t<=170))
            max_res=max(max_res,np.linalg.norm(matrix(c)@t-[0,0,.081*9.81]))
            shortfall=max(shortfall,max(c['lower']-t));times.append(r[-1])
        # Cable order must not privilege one opposing pair/null direction.
        c=case((350,-200,400)); permutation=[4,2,0,3,1]
        cp=dict(c)
        for key in ('anchors','lower','upper','ma','strands','guy','attachments'):
            cp[key]=c[key][permutation]
        for algo in (0,1):
            c['algorithm']=cp['algorithm']=algo
            r=probe([c,cp])
            np.testing.assert_allclose(r[0][:5][permutation],r[1][:5],atol=1e-4)
        path=[case((x,100,200),algorithm=1) for x in np.linspace(-1400,1400,1401)]
        t=np.array([r[:5] for r in probe(path)])
        self.assertLess(np.max(abs(np.diff(t,axis=0))),.2)
        print(f'250 Tikhonov poses: max force residual {max_res:.6g} N, Tmin shortfall {shortfall:.6g} N, mean {np.mean(times):.3g} us; path max change {np.max(abs(np.diff(t,axis=0))):.6g} N / 2 mm')

    def test_rank_deficiency_anchor_collision_and_moments(self):
        rng=np.random.default_rng(6)
        cases=[case(anchors=np.c_[HP5[:,:2],np.zeros(5)],p=(0,0,1e-5)),
               case(p=HP5[0]),case(p=HP5[-1])]
        for _ in range(100):
            cases.append(case(rng.uniform([-800,-800,0],[800,800,1300]),
                              attachments=rng.uniform(-30,30,(5,3))))
        max_error=0
        for c,r in zip(cases,probe(cases)):
            self.assertTrue(np.all(np.isfinite(r)))
            self.assertTrue(np.all(r[:5]>=3-1e-4) and np.all(r[:5]<=170+1e-4))
            err=max(abs(r[:5]-reference(c))); max_error=max(max_error,err)
            self.assertLess(err,.002)
        print(f'103 singular/collision/moment cases: max reference tension error {max_error:.6g} N')

if __name__=='__main__': unittest.main()
