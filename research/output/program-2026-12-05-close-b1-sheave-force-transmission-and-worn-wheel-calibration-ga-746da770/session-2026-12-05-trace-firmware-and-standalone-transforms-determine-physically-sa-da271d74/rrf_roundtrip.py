"""Run from the root after npm run test:kinematics -- --firmware (GNU Makefiles/Linux)."""
import csv
import re
import shlex
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path
sys.path.insert(0,str(Path.cwd()))
from tests.python.test_swivel_pulleys import FIXTURES,ROOT,swivel_lengths,HOME,EA,GUY
import numpy as np
pose=np.array([215.,-137.,68.])
routed=swivel_lengths(pose)
home=swivel_lengths(np.zeros(3))
axis=lambda x: ':'.join([str(x)]*8)
with tempfile.TemporaryDirectory() as tmp:
    vsd=Path(tmp)
    build = ROOT / 'RRF/build'
    target = build / 'CMakeFiles/rrf_simulator.dir'
    flags = (target / 'flags.make').read_text().splitlines()
    args = [v for line in flags if line.startswith(('CXX_DEFINES =', 'CXX_INCLUDES ='))
            for v in shlex.split(line.split('=', 1)[1])]
    obj = vsd / 'probe.o'
    subprocess.run(['c++', '-std=gnu++20', *args, '-c', Path(__file__).with_name('rrf_probe.cpp'),
                    '-o', obj], check=True)
    link = [arg for arg in shlex.split((target / 'link.txt').read_text())
            if not arg.startswith('-Wl,--dependency-file')]
    exe = vsd / 'rrf-probe'
    link[link.index('-o') + 1] = str(exe)
    subprocess.run([*link, '-s', '-Wl,--wrap=_ZN4Move4ExitEv', obj], cwd=build, check=True)
    shutil.copytree(ROOT/'RRF/run/vsd/sys',vsd/'sys')
    (vsd/'gcodes').mkdir(); (vsd/'logs').mkdir()
    with (FIXTURES/'sheave_transmission.csv').open() as stream:
        for case in csv.DictReader(stream):
            nrope=2; before=int(case['carrying_before'])
            flags=list(map(int,case['carrying_after'].split()))
            u=sum(flags)+before
            force=float(case['rope_pull_n'])*nrope; proximal=float(case['proximal_n'])
            # rho on the drum uses the proximal per-rope tension at this snapshot.
            rest=(routed-home) + HOME*(home*u+GUY)/(EA*u*u*nrope) - routed*force/(EA*u*nrope)-GUY*proximal/(EA*u)
            payout=rest*(1+proximal/EA)/(1-.015*proximal/49**2)
            correction=payout-(routed-home)
            steps=np.rint(payout*3200*u/(2*np.pi*49)).astype(int)
            base=1000*float(case['torque_nm'])/(float(case['bare_radius_mm'])+float(case['half_width_mm']))
            contacts=list(zip([base*float(f) for f in case['signed_fractions'].split()],case['grip_ratios'].split(),flags))
            tokens=[before,len(flags),*pose,*[v for contact in contacts for v in contact],*steps]
            (vsd/'gcodes/test.gcode').write_text(f'M666 U{axis(u)} N{axis(nrope)}\nM666 I{axis(round(force,6))}\nM666 X{axis(round(force,6))}\nG28\nM666 F1\n')
            proc=subprocess.run([exe,'--vsd',tmp,'--gcode','gcodes/test.gcode','-c','sys/config_copacabana.g','--can-log','disable'],input=' '.join(map(str,tokens))+'\n',text=True,capture_output=True,timeout=60)
            matches=re.findall(r'^B1 (.+)$',proc.stdout,re.M)
            if not matches:
                raise RuntimeError((proc.returncode,proc.stdout[-1300:],proc.stderr[-1300:]))
            vals=np.fromstring(matches[-1],sep=' ')
            np.testing.assert_allclose(vals[:8], correction, atol=1e-5, rtol=0)
            np.testing.assert_allclose(vals[8:], pose, atol=.05, rtol=0)
            print(case['case'],np.max(abs(vals[:8]-correction)),np.max(abs(vals[8:]-pose)))
