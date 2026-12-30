# High pulley drag can stop HP5 above the bed

[Encoder homing under drag](report.md) reproduced the reduced-pulley HP5 stall with exact anchors. Carrying the measured drag into the descent force calculation restored bed contact at all four calibrated starting states. The prints still exceeded the 1 mm path limit. Most of the error was already present as an XY offset at home. An uncalibrated starting state still produced a false home.
