"""Analytic/seeded regression tests for the production Halley/LM transform.

Uses independent double-precision force allocation and nonlinear least squares;
no generated lengths come from the implementation under test. The existing
comparison's 10 mm success cutoff remains; clean cases enforce 0.02 mm accuracy.
"""
from pathlib import Path
import subprocess
import os
import sys
import unittest
import numpy as np
from scipy.optimize import least_squares

ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT.parent/'flex'))
from test_forces import HP5, HP3, case, reference, line, spool_flex, strand_rho


def lengths(c, enabled):
    d=line(c)[0]; origin=line(dict(c,p=np.zeros(3)))[0]
    flex=spool_flex(c,reference(c)) if enabled else 0
    return d-origin+flex


def run(cases):
    rows=[]
    for c,enabled,reduced,lines,seed in cases:
        values=[len(c['anchors']),enabled,reduced,0,c.get("anchor_mode",0),c['flattening'],c['strained'],
                *c['anchors'].ravel(),*c['radius'],*c['axis'].ravel(),*c['home'],*lines,*seed,*c['initial_storage']]
        if 'effector_reeving' in c:
            values.extend(['RETURN', *c['effector_reeving']])
        rows.append(' '.join(map(str,values)))
    p=subprocess.run([str(os.environ.get('FORWARD_TEST_DRIVER',ROOT/'build/test_forward_driver'))],input='\n'.join(rows)+'\n',
                     capture_output=True,text=True,check=True)
    result=np.array([list(map(float,line.split())) for line in p.stdout.splitlines()])
    assert len(result)==len(cases),p.stderr
    return result


class ForwardTests(unittest.TestCase):
    def test_return_lengths_in_forward_correction(self):
        extra = np.array([85.512, 130., 190., 225., 0.])
        samples = []
        for pose in ([220., -311., 92.], [50., 70., -45.], [-180., 290., 210.]):
            c = case(pose, reduced=True, home=np.full(5, 4.), initial_storage=np.full(5, 15.),
                     buildup=0., flattening=.015, strained=1, effector_reeving=extra)
            # With no sheave loss the guy and return have equal tension.
            expected = lengths(dict(c, guy=c['guy'] + extra), True)
            samples.append((c, 1, 1, expected, np.zeros(3)))
        recovered = run(samples)
        self.assertTrue(np.all(recovered[:, 0] == 1))
        np.testing.assert_allclose(recovered[:, 1:4], [s[0]['p'] for s in samples], atol=.002, rtol=0)

    def test_truncated_encoder_record_produces_one_failure(self):
        result = subprocess.run([ROOT/'build/solver_quadratic'], input='4 0 25 0\n',
                                text=True, capture_output=True, check=True)
        self.assertEqual(result.stdout.splitlines(), ['fail 0 0 0 0 0 0'])

    def test_workspace_edges_hp3_hp4_hp5(self):
        rng=np.random.default_rng(5505); samples=[]; names=[]
        for anchors,reduced,name in ((HP5,0,'hp5'),(HP5,1,'hp5_reduced'),(HP3,0,'hp3'),(HP3,1,'hp4')):
            for enabled in (0,1):
                poses=[np.zeros(3)]
                poses.extend(rng.uniform([-1250,-1250,-279],[1250,1250,1800],(200,3)))
                # Approach all five/four anchors from inside the support hull.
                for a in anchors:
                    for eps in (100,10,1,.1,.01): poses.append(a*(1-eps/np.linalg.norm(a)))
                for p in poses:
                    c=case(p,bool(reduced),anchors)
                    samples.append((c,enabled,reduced,lengths(c,enabled),np.zeros(3))); names.append(name+('/flex' if enabled else '/rigid'))
        results=run(samples)
        for name in sorted(set(names)):
            idx=np.array(names)==name; selected=results[idx]
            truth=np.array([s[0]['p'] for s in samples])[idx]
            err=np.linalg.norm(selected[:,1:4]-truth,axis=1)
            anchors=np.array([s[0]['anchors'] for s,keep in zip(samples,idx) if keep])
            clearance=np.min(np.linalg.norm(anchors-truth[:,None,:],axis=2),axis=1)
            regular=clearance>=.02
            self.assertTrue(np.all(selected[regular,0]==1),name)
            self.assertLess(max(err[regular]),.02,name)
            # 0.01 mm from a point anchor the cable direction and force
            # allocation vary faster than the finite-difference model. Track
            # these stress cases separately; do not count them as convergence.
            self.assertLess(max(err),.5,name)
            self.assertTrue(np.all(selected[:,5]<=30))
            print(f'{name}: {sum(idx)} solves, workspace max {max(err[regular]):.6g} mm, mean {np.mean(selected[:,5]):.3g} iterations / {np.mean(selected[:,-1]):.3g} us, max cost {max(selected[:,4]):.4g}; within .02 mm of anchor: {sum(~regular)} probes, {sum(selected[~regular,0]==0)} nonconverged, max {max(err[~regular]):.6g} mm')

    def test_copacabana_swivel_pulleys(self):
        # COPacabana.xml entry points minus platform attachments (mm), cube-corner order.
        entries=np.array([[-2427.578,1959.987,2157.96],[2411.243,1944.128,2170.735],[2408.63,-1976.237,2149.285],
                          [-2433.437,-1965.415,2158.603],[-2298.856,1609.864,-925.174],[2315.327,1615.126,-848.102],
                          [2308.631,-1613.281,-925.031],[-2385.985,-1614.363,-846.768]])
        attachments=np.array([[-150,236.5,22.5],[150,236.5,22.5],[150,-236.5,22.5],[-150,-236.5,22.5],
                              [-200,150,575],[200,150,575],[200,-150,575],[-200,-150,575]])
        axis=np.array([[-1.,0,0],[1,0,0],[1,0,0],[-1,0,0]]*2)
        rng=np.random.default_rng(4614); samples=[]
        for enabled in (0,1):
            for p in rng.uniform([-700,-700,-300],[700,700,800],(60,3)):
                c=case(p,anchors=entries-attachments,radius=np.r_[[37.]*4,[33.]*4],axis=axis,
                       home=rng.uniform(0,40,8),anchor_mode=3)
                samples.append((c,enabled,0,lengths(c,enabled),np.zeros(3)))
        r=run(samples)
        err=np.linalg.norm(r[:,1:4]-[s[0]['p'] for s in samples],axis=1)
        self.assertTrue(np.all(r[:,0]==1))
        self.assertLess(max(err),.02)
        # The pinhole seeds start within a few millimetres of the swivel solution.
        self.assertLess(max(r[:,5]),10)
        print(f'120 COPacabana swivel solves (rigid/flex, homed under tension): max {max(err):.6g} mm, max {max(r[:,5]):.0f} iterations')

    def test_strained_and_flattened_spool_storage(self):
        rng=np.random.default_rng(2207); samples=[]; names=[]
        for anchors,reduced,name in ((HP5,0,'hp5'),(HP5,1,'hp5_reduced'),(HP3,0,'hp3'),(HP3,1,'hp4')):
            for i,p in enumerate(rng.uniform([-1250,-1250,-279],[1250,1250,1800],(100,3))):
                c=case(p,bool(reduced),anchors,buildup=0.,flattening=.015,strained=1)
                if i%2==0: c['home']=rng.uniform(0,40,len(anchors))
                if i%3==0: c['initial_storage']=rng.uniform(0,30,len(anchors))
                samples.append((c,1,reduced,lengths(c,True),np.zeros(3))); names.append(name)
        results=run(samples)
        for name in sorted(set(names)):
            idx=np.array(names)==name
            truth=np.array([s[0]['p'] for s in samples])[idx]
            err=np.linalg.norm(results[idx,1:4]-truth,axis=1)
            self.assertTrue(np.all(results[idx,0]==1),name)
            self.assertLess(max(err),.02,name)
            print(f'{name}/spool storage: {sum(idx)} solves, max {max(err):.6g} mm')

    def test_motor_conversion_gearing_and_zero_buildup(self):
        from run_tests import Sample,run_solver
        rng=np.random.default_rng(123); samples=[]
        for anchors,reduced in ((HP5,0),(HP5,1),(HP3,0),(HP3,1)):
            for buildup in (0.,.043003):
                for p in rng.uniform([-1000,-1000,-200],[1000,1000,1300],(50,3)):
                    c=case(p,bool(reduced),anchors); n=len(anchors)
                    line=lengths(c,True); radius=30.
                    spool_gear,motor_gear=(255.,20.) if reduced else (1.,1.)
                    steps_r=c['ma']*360*spool_gear/(2*np.pi*motor_gear)
                    k2=-c['ma']*buildup
                    # Rationalized analytic spool inverse, including the
                    # constant-radius limit; no C++ model generates inputs.
                    motors=line*2*steps_r/(np.sqrt(radius**2+line*k2)+radius)
                    cfg=dict(spool_buildup_factor=buildup,spool_r_in_origin=[radius]*n,
                             spool_gear_teeth=spool_gear,motor_gear_teeth=motor_gear,
                             mechanical_advantage=list(c['ma']),lines_per_spool=[1]*n,
                             lines_per_axis=list(c['strands']),min_force=list(c['lower']),
                             max_force=list(c['upper']),guy_wire_lengths=list(c['guy']),
                             mover_weight=.081,spring_k_per_unit_length=20000.)
                    samples.append(Sample(anchors.tolist(),motors.tolist(),p.tolist(),
                                          'hp5' if n==5 else 'hp3/hp4','analytic',0,cfg))
        result=run_solver(samples,'quadratic',use_flex=True)
        err=[np.linalg.norm(np.array(r.pos)-s.gt) for r,s in zip(result,samples)]
        self.assertTrue(all(r.ok for r in result))
        self.assertLess(max(err),.02)
        print(f'400 motor->Cartesian roundtrips, 1:1 / 255:20 gears and zero/nonzero buildup: max {max(err):.6g} mm')

    def test_noisy_overdetermined_least_squares(self):
        rng=np.random.default_rng(775); samples=[]
        # Inconsistent lengths cannot have zero residual: compare to optimum,
        # and report how often firmware's cost > 10 rejection would fire.
        for sigma in (.1,1.,3.,5.):
            for _ in range(200):
                c=case(rng.uniform([-1000,-1000,-200],[1000,1000,1500]))
                y=lengths(c,False)+rng.normal(0,sigma,5)
                samples.append((c,0,0,y,np.zeros(3)))
        results=run(samples); max_gap=max_err=0.; rejected=0
        for (c,_,_,y,_),r in zip(samples,results):
            residual=lambda p: np.linalg.norm(c['anchors']-p,axis=1)-np.linalg.norm(c['anchors'],axis=1)-y
            opt=least_squares(residual,c['p'],xtol=1e-13,ftol=1e-13,gtol=1e-10)
            gap=np.linalg.norm(r[1:4]-opt.x); max_gap=max(max_gap,gap)
            self.assertEqual(r[0],1)
            self.assertLess(gap,.02)
            self.assertLess(abs(r[4]-.5*sum(residual(r[1:4])**2)),.01)
            max_err=max(max_err,np.linalg.norm(r[1:4]-c['p']))
            rejected+=r[4]>10
        print(f'800 inconsistent 5-cable solves (sigma .1/1/3/5 mm): max distance to SciPy optimum {max_gap:.6g} mm, max truth error {max_err:.4g} mm, firmware cost gate rejects {rejected}/800')

    def test_flex_noisy_reference_and_bias(self):
        rng=np.random.default_rng(18); samples=[]
        for reduced in (0,1):
            for _ in range(25):
                c=case(rng.uniform([-650,-650,0],[650,650,1200]),bool(reduced))
                y=lengths(c,True)+rng.normal(0,.5,5)+np.array([.1,-.1,.1,-.1,.2])
                samples.append((c,1,reduced,y,np.zeros(3)))
        max_gap=0.
        for (c,_,_,y,_),r in zip(samples,run(samples)):
            def residual(p):
                changed=dict(c,p=p)
                return lengths(changed,True)-y
            opt=least_squares(residual,c['p'],diff_step=1e-4,xtol=1e-10,ftol=1e-10,gtol=1e-8)
            gap=np.linalg.norm(r[1:4]-opt.x);max_gap=max(max_gap,gap)
            self.assertEqual(r[0],1)
            self.assertLess(gap,.02)
        print(f'50 flex/noisy/bias solves: max distance to independent nonlinear optimum {max_gap:.6g} mm')

    def test_singular_and_mirror_ambiguity(self):
        planar=np.array([[0,-1900,0],[1645.448267,950,0],[-1645.448267,950,0]])
        # Gravity chooses the lower mirror even from an upper/in-plane seed.
        c=case((200,100,-300),anchors=planar)
        samples=[(c,0,0,lengths(c,False),np.array(seed,float)) for seed in ((0,0,0),(0,0,400),(0,0,-1))]
        r=run(samples)
        self.assertTrue(np.all(r[:,0]==1))
        np.testing.assert_allclose(r[:,1:4],np.tile(c['p'],(3,1)),atol=.02)
        probes=[]
        for height in (1900,100,1,.01,0):
            a=HP5.copy();a[:,2]=0;a[-1,2]=height
            c=case((10,20,-100),anchors=a)
            probes.append((c,0,0,lengths(c,False),np.array([10,20,100.])))
        rr=run(probes)
        self.assertTrue(np.all(rr[:,0]==1))
        self.assertLess(max(np.linalg.norm(rr[:,1:4]-[10,20,-100],axis=1)),.02)

    def test_s5_snapshot_and_combined_b1_state_cli(self):
        # Use quadratic CLI with an S5 + B1 frozen snapshot to recover a multi-coil reversal pose
        anchors = np.array([[0., -1800., -200.], [1558.8457, 900., -200.],
                            [-1558.8457, 900., -200.], [0., 0., 1800.]])
        k_flat, ea, radius = 0.05, 20000.0, 30.0
        t_home = np.array([45., 40., 35., 30.])
        t_storage = np.array([10., 0., 20., 5.])
        c_base = case((0., 0., 0.), reduced=False, anchors=anchors, buildup=0., flattening=k_flat,
                      strained=1, lower=np.full(4, 5.), upper=np.full(4, 150.),
                      ma=np.ones(4), strands=np.ones(4), guy=np.full(4, 400.),
                      home=t_home, initial_storage=t_storage)
        omr_init = 1.0 - strand_rho(t_storage, c_base, ea=ea, spool_radius=radius)

        c_coils = [[] for _ in range(4)]
        c_enc = np.zeros(4)
        c_rest = np.zeros(4)
        for p_hist in [(300., -250., 120.), (100., -50., 220.)]:
            c_h = dict(c_base, p=np.array(p_hist, float))
            t_h = reference(c_h); l_h = line(c_h)[0]; l_0h = line(dict(c_h, p=np.zeros(3)))[0]
            el_h = (t_home * (l_0h + 400.) - t_h * (l_h + 400.)) / ea
            rt = l_h - l_0h + el_h
            rh = strand_rho(t_h, c_base, ea=ea, spool_radius=radius)
            for ax in range(4):
                dr = float(rt[ax] - c_rest[ax])
                if dr < 0:
                    de = dr / float(rh[ax])
                    c_coils[ax].append([-de, -de * (1.0 - float(rh[ax]))])
                    c_enc[ax] += de; c_rest[ax] = float(rt[ax])
                else:
                    rem, de = dr, 0.0
                    while rem > 0 and c_coils[ax]:
                        g, df = c_coils[ax][-1]; cr = g - df
                        if rem < cr:
                            f = (cr - rem) / cr; c_coils[ax][-1] = [g * f, df * f]; de += g * (rem / cr); rem = 0.0
                        else:
                            de += g; rem -= cr; c_coils[ax].pop()
                    c_enc[ax] += de + rem / (1.0 - float(omr_init[ax])); c_rest[ax] = float(rt[ax])

        # Target pose with proximal B1 drop + frozen S5 stacks
        p_tgt = np.array([-200., 180., 260.])
        drop = np.array([0.4, -0.3, 0.25, -0.2])
        c_t = case(p_tgt, reduced=False, anchors=anchors, buildup=0., flattening=k_flat,
                   strained=1, lower=np.full(4, 5.), upper=np.full(4, 150.),
                   ma=np.ones(4), strands=np.ones(4), guy=np.full(4, 400.),
                   home=t_home, initial_storage=t_storage)
        t_t = reference(c_t)
        l_t = line(c_t)[0]
        l_0 = line(dict(c_t, p=np.zeros(3)))[0]
        t_prox = t_t + drop
        el_t = (t_home * (l_0 + 400.) - t_t * l_t - t_prox * 400.) / ea
        rest_t = l_t - l_0 + el_t
        rho_t = strand_rho(t_prox, c_base, ea=ea, spool_radius=radius)

        s5_parts = [f'{k_flat} 1']
        exact_enc = np.zeros(4)
        for ax in range(4):
            rem_r = float(rest_t[ax] - c_rest[ax])
            if rem_r < 0:
                exact_enc[ax] = c_enc[ax] + rem_r / float(rho_t[ax])
            else:
                rem, de = rem_r, 0.0
                for g, df in reversed(c_coils[ax]):
                    cr = g - df
                    if rem <= cr:
                        de += g * (rem / cr); rem = 0.0; break
                    de += g; rem -= cr
                exact_enc[ax] = c_enc[ax] + de + rem / (1.0 - float(omr_init[ax]))
            coils_str = ' '.join(f'{g:.15g} {df:.15g}' for g, df in c_coils[ax])
            s5_parts.append(f'{t_home[ax]} {c_enc[ax]:.15g} {c_rest[ax]:.15g} {omr_init[ax]:.15g} {len(c_coils[ax])} {coils_str}'.strip())

        degrees = np.rad2deg(exact_enc / radius)
        cfg = ' '.join(map(str, [
            'CFG', 4, 0, ea, 0.081, 1, 1, 25, 1, 0, 0, .001, .001, 100, 9.81,
            *([radius]*4), *([1]*8), *([5]*4), *([150]*4), *([400]*4), *([1]*4), 0
        ]))
        b1_suffix = ' B1 ' + ' '.join(f'0 1 {d} 2 1' for d in drop)
        s5_suffix = ' S5 ' + ' '.join(s5_parts)
        query = ' '.join(map(str, [4, 1, *degrees, *anchors.ravel()]))
        # Run same query twice after CFG to prove repeated speculative solves do not mutate state
        res = subprocess.run([str(ROOT / 'build/solver_quadratic')],
                             input=cfg + b1_suffix + s5_suffix + '\n' + query + '\n' + query + '\n',
                             text=True, capture_output=True, check=True)
        rows = res.stdout.strip().splitlines()
        self.assertEqual(len(rows), 2)
        self.assertEqual(rows[0].split()[:4], rows[1].split()[:4])
        status, x, y, z, *_ = rows[0].split()
        self.assertEqual(status, 'ok')
        np.testing.assert_allclose([float(x), float(y), float(z)], p_tgt, atol=.015)
        bad = subprocess.run([str(ROOT / 'build/solver_quadratic')],
                             input=cfg + s5_suffix + ' bogus\n', text=True, capture_output=True)
        self.assertNotEqual(bad.returncode, 0)
        bad_omr = ' S5 ' + ' '.join([f'{k_flat} 1'] + [f'{t_home[0]} 0 0 -0.1 0']*4)
        bad_def = ' S5 ' + ' '.join([f'{k_flat} 1'] + [f'{t_home[0]} 0 0 0.01 1 5.0 6.0']*4)
        for bad_sfx in (bad_omr, bad_def):
            r_bad = subprocess.run([str(ROOT / 'build/solver_quadratic')],
                                   input=cfg + bad_sfx + '\n', text=True, capture_output=True)
            self.assertNotEqual(r_bad.returncode, 0)

if __name__=='__main__': unittest.main()
