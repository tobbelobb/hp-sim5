# Why the HP4 logo print shows periodic red dots

In the HP4 logo simulation at `cbde4809`, periodic red perimeter dots come from discrete 2 mm spool winding layer jumps versus RRF's smooth `M666 Q` spiral model (1.57 mm peak-to-peak at the spool, 0.78 mm at the effector; score 65.5 with layering vs 98.7 without), while ODrive servo lag adds separate corner errors; see [`report.md`](report.md).
