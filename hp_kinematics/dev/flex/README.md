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
of T (U d + Y) / (EA U² N) with mechanical advantage U, parallel lines N,
routed distance d and guy length Y. Home stretch uses the home load.
The prewound drum uses its separate initial storage tension. With buildup
disabled, winding can include strained storage and radial flattening.

See the [portable interfaces](../../README.md) and
[firmware comparisons](../../../tests/python/test_firmware_force_kernels.py).
