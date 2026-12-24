# User-facing G-code bugs: silent cold extrusion and reference-path disagreements

`scripts/compile_gcode.py` compiles RRF jobs cold, so a job asking for 4 mm extrudes 0 mm with exit 0; the app's reference path drops G2/G3 arcs (a perfect print scores 13.84/100) and assumes absolute E while the shipped RRF configs set M83 (5.5x extrusion mismatch). See the [report](report.md).
