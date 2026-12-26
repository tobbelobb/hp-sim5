# Flex development harness

Run `hp_kinematics/dev/flex/test.sh` from the hp-sim5 root to build the
C++20 probe and C99 swivel driver. NumPy and SciPy provide independent
equilibrium and wrap references. The tests include reversals, preload,
structural compliance, strained storage and prewound material.

The QP solver minimizes a regularized force residual under hard tension
bounds. The Tikhonov solver nudges tensions toward the pretension target
in the null space and clamps them to physical limits. Check the residual
when a target lies outside those limits.

`FlexConfig` separates parallel ropes per axis from lines per spool. For
ideal aligned strands, a direction force T produces an effector displacement
of T (U d + Y + L) / (EA U² N) with mechanical advantage U, parallel lines N,
routed distance d, guy length Y and extra free rope L on the effector per
path. Home stretch uses the home load. Series structural compliance adds
extension in proportion to T and leaves drum storage unchanged.
The prewound drum uses its separate initial storage tension. With buildup
disabled, winding can include strained storage and radial flattening.

## Trace one pose

Run this example from the hp-sim5 root.

```sh
make -C hp_kinematics flex
cd hp_kinematics/dev/flex
build/test_driver --trace < trace_input.txt
```

The [input](trace_input.txt) uses a five-axis test rig at (220, −311, 92) mm,
5 N home tension, 12 N prewind and strained storage. The driver fixes the
drum radius at 75 mm, 3,200 steps per revolution and 255:20 gearing. Edit
the three coordinates after the first nine fields to change pose. Optional
`RETURN` (mm per path) and `L3` (mm/N per direction) arrays go at the end,
one entry per axis. The forward probe accepts the same settings.

Axis 0 has 1,646.726 mm routed length and 3,808.063 mm of elastic rope.
The negative span and storage corrections bring payout to −274.106 mm.
The final column shows the payout error after rounding to −47,464 steps.
Use `--line-trace` for the compact five-column output read by the tests.

See the [portable interfaces](../../README.md) and
[firmware comparisons](../../../tests/python/test_firmware_force_kernels.py).
