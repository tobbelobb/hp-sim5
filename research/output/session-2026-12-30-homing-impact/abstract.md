# Unequal winch drag can make homing hit the bed too fast

[Measuring impact speed](report.md) exposed fast landings even when firmware reported success. Limiting extra pull by measured descent speed brought two simulated impacts from over 200 mm/s to 65 and 43 mm/s. All four calibrated HP5 stress checkpoints still reached the bed, with higher peak force on one landing. Some extreme cases hit the bed before landing control starts.
