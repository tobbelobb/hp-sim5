"""M666 O (lines per spool) scales the collector's encoder conversion but not RRF's or Autocal's Python one.

The collector (computeMmPerDegree, autocal/control/primitives/encoder_utils.mjs) divides mm per
motor degree by O and stores the result as config.mm_per_degree. Every l_drive/l_sensor and every
spool_trace length is built from it. RRF's HangprinterKinematics::Recalc uses O only in the
buildup slope k2, so its steps per mm do not depend on O. Autocal's own Python spool model
(spool_model.WinchSpoolModel: "lines_per_spool affects k2, not the base mm/deg factor",
spool_fit.spool_lengths_mm, anchor_seed._resolve_mm_per_degree_for_seed) agrees with RRF.

Oracle: the firmware that drives the motors (RRF M92 steps/mm readback) and Autocal's Python spool
model. The same motor angle must mean the same line length in all three. About 10 s.
"""
import json
import re
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from _common import REPO, rrf
from autocal.anchor_seed import _resolve_mm_per_degree_for_seed
from autocal.spool_fit import spool_lengths_mm


def firmware(o_values):
    out = rrf(f'M666 O{o_values}\nM666\nM92\n', 'config_hp3.g')
    m666 = out[out.rindex('M666 A'):]
    m666 = m666[:m666.index('F')]  # through the Z line
    steps = re.findall(r'([XYZU]): ([\d.]+)', out[out.rindex('Steps/mm'):])
    return m666, [float(v) for _, v in steps[:4]]


def collector_mm_per_degree(m666_reply):
    js = ("import('%s/autocal/control/primitives/encoder_utils.mjs').then(m => {"
          "const v = m.parseM666(process.argv[1]);"
          "console.log(JSON.stringify({v, mm: [0,1,2,3].map(i => m.computeMmPerDegree(v, i))}));})"
          % REPO)
    res = json.loads(subprocess.run(['node', '-e', js, m666_reply], capture_output=True, text=True,
                                    check=True, cwd=REPO).stdout)
    return res['v'], res['mm']


rows = {}
for o in ('1:1:1:1', '2:2:2:2'):
    m666_reply, steps_per_mm = firmware(o)
    parsed, collector = collector_mm_per_degree(m666_reply)
    dataset = {"config": {"m666_before_data_collection": parsed}}
    python = _resolve_mm_per_degree_for_seed(dataset, num_axes=4, base_radii_mm=None)
    gearing = parsed['H'][0] / parsed['L'][0]
    spool = spool_lengths_mm(1.0, parsed['R'][0], 0.0, gearing, parsed['U'][0], parsed['O'][0])
    rows[o] = (steps_per_mm[0], collector[0], float(python[0]), float(spool))
    print(f"M666 O{o}: RRF readback O={parsed['O']}; RRF steps/mm A={steps_per_mm[0]:.4f}; "
          f"collector mm/deg A={collector[0]:.6f}; Python seed mm/deg A={python[0]:.6f}; "
          f"Python spool model mm per 1 deg A={spool:.6f}")

r1, r2 = rows['1:1:1:1'], rows['2:2:2:2']
ratio = [b / a for a, b in zip(r1, r2)]
print(f"\nO=2 relative to O=1: RRF steps/mm x{ratio[0]:.3f}, collector mm/deg x{ratio[1]:.3f}, "
      f"Python seed x{ratio[2]:.3f}, Python spool model x{ratio[3]:.3f}")
travel_deg = 2000.0 / r2[3]  # motor degrees for 2 m of line per RRF/Python
print(f"For 2000 mm of line at O=2 the collector would record {travel_deg * r2[1]:.0f} mm "
      f"({travel_deg * (r2[1] - r2[3]):+.0f} mm)")
consistent = abs(ratio[0] - 1) < 1e-6 and abs(ratio[2] - 1) < 1e-9 and abs(ratio[3] - 1) < 1e-9
fail = consistent and abs(ratio[1] - 1) > 1e-6
print('\nFAIL' if fail else '\nPASS')
sys.exit(1 if fail else 0)
