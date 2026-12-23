# Homing search linearises the start turn count and ignores spool buildup

With the layered presets' buildup (Q = 2/pi) the shared RRF/Klipper homing search finds the origin 0.56-8.6 mm off from 200-800 mm starts while reporting success; the exact quadratic root brings it under 0.001 mm. Swivel pulleys, spool history, buildup and torque formulas checked out. See the [report](report.md).
