"""Autocal writes cube-corner anchors with labels RRF does not use (A B C D I J K L instead of A B C D I J L O).

Oracle: RRF HangprinterKinematics::ANCHOR_CHARS ("ABCDIJLO") and the repository's own
RRF/run/vsd/sys/config_cubecorners.g, which writes the eighth anchor as O and has no K anchor.
In M669, K selects the kinematics type. The applied anchors must equal the fitted anchors, or the
firmware must leave its state unchanged.

Runs production formatting (_m669_from_plan) and verification (_verify_applied_firmware_parameters)
against the RRF host simulator. About 10 s.
"""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
from _common import FW_ROOT, SYS_DIR, rrf
from autocal import _autocal_common as ac

header = (FW_ROOT / 'RRF/ReprapFirmware/src/Movement/Kinematics/HangprinterKinematics.h').read_text()
rrf_chars = re.search(r'ANCHOR_CHARS\s*=\s*"([A-Z]+)"', header).group(1)
cfg_line = next(l for l in (SYS_DIR / 'config_cubecorners.g').read_text().splitlines()
                if l.startswith('M669 A'))
cfg_labels = re.findall(r'\b([A-Z])-?\d', cfg_line.split(None, 1)[1])
configured = np.array([[float(v) for v in m] for m in re.findall(r'[A-Z](-?[\d.]+):(-?[\d.]+):(-?[\d.]+)', cfg_line)])

# A plausible fit: the configured geometry moved by about 1 mm, in the plan shape fit_stage returns.
rng = np.random.default_rng(0)
fitted = configured + rng.normal(0.0, 1.0, configured.shape).round(2)
cmd = ac._m669_from_plan({"anchors": fitted, "machine_type": "cubecorners"})
labels = re.findall(r'\b([A-Z])-?[\d.]+:', cmd)
print('RRF ANCHOR_CHARS        :', rrf_chars, '| config_cubecorners.g labels:', ''.join(cfg_labels))
print('Autocal labels          :', ''.join(labels))
print('Autocal command         :', cmd)


def apply(command):
    out = rrf(f'{command}\nM669\n', 'config_cubecorners.g')
    errors = [l for l in out.splitlines() if l.startswith('Error')]
    kin = [l for l in out.splitlines() if l.startswith('Kinematics is')][-1]
    readback = out[out.rindex('Kinematics is'):]
    got = {m.group(1): tuple(map(float, m.groups()[1:])) for m in ac._M669_REPLY_ANCHOR_RE.finditer(readback)}
    return errors, kin, readback, got


def verify(command, readback):
    try:
        ac._verify_applied_firmware_parameters([command], m669_reply=readback)
        return 'accepted'
    except RuntimeError as exc:
        return 'RuntimeError (no M500, no rollback)'


fail = labels != list(rrf_chars[:len(fitted)])

# Case 1: the fitted geometry itself (anchor 6 has x < 0, as on the stock machine).
errors, kin, readback, got = apply(cmd)
max_err = max(np.max(np.abs(np.array(got[c]) - fitted[i])) for i, c in enumerate(rrf_chars))
print(f'\nCase 1, stock-like geometry: firmware errors={errors}')
print(f'  firmware anchors after write differ from the fit by up to {max_err:.2f} mm (write discarded)')
print(f'  Autocal reply check flags it: {ac._gcode_reply_error(errors[0]) is not None if errors else False}')
fail |= bool(errors) or max_err > 0.05

# Case 2: same fit, but anchor 6 x in [0, 1) (origin near that wall): K0 selects Cartesian kinematics.
shifted = fitted.copy(); shifted[6, 0] = 0.37
cmd2 = ac._m669_from_plan({"anchors": shifted, "machine_type": "cubecorners"})
errors2, kin2, _, _ = apply(cmd2)
print(f'\nCase 2, anchor 6 x = 0.37 mm: {kin2!r}, errors={errors2}')
fail |= 'hangprinter' not in kin2

# Case 3: anchor 6 x in [6, 7): K6 keeps Hangprinter, so RRF silently applies the rest.
shifted = fitted.copy(); shifted[6, 0] = 6.20
cmd3 = ac._m669_from_plan({"anchors": shifted, "machine_type": "cubecorners"})
errors3, kin3, readback3, got3 = apply(cmd3)
print(f'\nCase 3, anchor 6 x = 6.20 mm: errors={errors3}')
for i, c in enumerate(rrf_chars):
    d = np.max(np.abs(np.array(got3[c]) - shifted[i]))
    if d > 0.05:
        print(f'  firmware {c} (anchor {i}) = {got3[c]} but fit = {tuple(shifted[i].round(2).tolist())}: off by {d:.1f} mm')
print('  Autocal readback check:', verify(cmd3, readback3))
fail |= any(np.max(np.abs(np.array(got3[c]) - shifted[i])) > 0.05 for i, c in enumerate(rrf_chars))

print('\nFAIL' if fail else '\nPASS')
sys.exit(1 if fail else 0)
