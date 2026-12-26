# Python host bindings

Run the examples from the hp-sim5 root with `.venv/bin/python`. The Python
package needs NumPy and CFFI. On first use it runs `make -C hp_kinematics
bindings` to compile changed sources into a shared library. A running
process continues using its loaded library. Restart it after editing C.
The host build requires a C99 compiler and a Unix-like shared library loader.
The library has no device, transport or simulator dependencies.

See [calibration actions](../calibration/) for offline `EdgeSearch` and
`SpoolProbe` examples and the optional Node adapter.

## Replay a drum trace

Rows are chronological. Columns are axes. Positive encoder travel pays
out line. The ratio `rho` is the amount of unstretched material wound per
mm of encoder travel. A row's ratio describes the motion into that row.
The initial ratio describes the material already on the spool at zero.

```python
from hp_kinematics.bindings import replay

encoder, material, unknown = replay(
    [[0.], [-10.], [-4.], [2.]],  # encoder coordinates, mm
    [[1.], [.9], [1.], [1.]],    # winding ratios
    [.95],                         # prewound material
    [2, 4],                        # exclusive row ends
)
print(material[:, 0])              # [-9.   1.9]
```

Winding 10 mm stores 9 mm of material. Releasing 12 mm pays out those
9 mm plus 1.9 mm of the original winding. Requests may repeat or arrive
out of order. Nonfinite encoder values leave that axis untouched. A
missing ratio on take-up reports the first affected row and axis.

With `unknown_start=True`, each axis starts on its first finite reading.
Payout beyond the winding observed since then uses 1 mm of material per mm
of travel. The third result reports its cumulative amount. The native stack
stores 256 double-precision coils per axis. The Python reference stores
ratios while C stores material deficits. Rounding can affect a tie when
choosing a pair of coils to merge at capacity.

Autocal callers should use `replay_spool_material(..., backend="native")`
in [autocal/flex.py](../../autocal/flex.py). That interface keeps the
distinction between total direction force and the tension on one strand
at the drum. Differentiable fitting stays in Python.

## Replay homing

Each `Homing` object owns an independent firmware state and configuration.
The current binding supports straight lines. One row of the configuration
table contains anchor XYZ in mm, nominal origin length in mm, the linear
and quadratic mm-per-turn coefficients, stretch intercept and slope, rotor
mass in kg and final hold force in N. The controller checks geometry and
limits when started.

```python
import numpy as np
from hp_kinematics.bindings import Homing, HomingError

anchors = np.array([[0, -1900, -280], [1645, 950, -280],
                    [-1645, 950, -280], [0, 0, 1900]])
lines = np.c_[anchors, np.linalg.norm(anchors, axis=1),
              np.tile([190, 0, 0, 0, .06, 5], (4, 1))]
run = Homing()
assert run.start(lines, weight_n=10, min_n=3, max_n=100, reach_mm=200) == HomingError.OK
report = run.tick([0., 0., 0., 0.], elapsed_ticks=1)
print(report.status.name, report.force_n)
```

Pass one encoder reading in turns per line and elapsed 20 ms ticks. Each
report contains an independent copy of the requested forces, estimated
position and tensions along with status, error, fit and contact diagnostics.
The caller supplies time and all observations. The [toy-machine tests](../../tests/python/test_homing_core.py)
show a complete offline loop with missed ticks and a moving load.
