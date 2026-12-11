"""Write HP3/HP4 scenes with no, stress (×4 friction, 0.25 rad/s Stribeck, ×2 cogging) and ×10/×5 motor losses.

Run from the repository root: PYTHONPATH=. .venv/bin/python research/output/session-2026-12-11-ex7-position-mode-bound/evidence/make_scenes.py OUT_DIR
The catalog runs use public/usd_scenes/{hp3,hp4}.usda unchanged.
"""
import sys
from pathlib import Path
from autocal.tools.imperfect_machine import scaled_cogging, scaled_motor_friction

out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
for machine in ['hp4', 'hp3']:
    base = Path(f'public/usd_scenes/{machine}.usda').read_text()
    for name, friction, cogging, stribeck in [('none', 0.0, 0.0, None), ('stress', 4.0, 2.0, 0.25), ('10x', 10.0, 5.0, 0.25)]:
        (out / f'{machine}_{name}.usda').write_text(scaled_motor_friction(scaled_cogging(base, cogging), friction, stribeck))
