# Cable clearance and historical calibration

## Where the original cables cross the Logo

The original HP4 geometry puts the lower pinholes 40.5 mm above the tip and
the corresponding fixed guides 239.5 mm below the bed. The 280 mm drop is
the pivot-to-pivot difference used in the firmware. A free span can reach
bed height well inside the outline of a wide job.

These are two examples from the [Logo G-code](../public/gcode/Hangprinter_logo6.gcode).
Coordinates are in mm. The check assumes a level carriage exactly following
the commanded nozzle position, taut straight spans and the authored home
geometry. Each example intersects an earlier extruding move in XY and
places the cable centre within 0.001 mm of Z = 0 there.

| Scene and lower span | Earlier extrusion lines | Later nozzle line and XY | Intersection XY |
| --- | --- | --- | --- |
| [HP4](../public/usd_scenes/hp4.usda), CR | 5339–5340 | 15620 at (334, 76.381) | (−333.364, 22.744) |
| [HP5 pulley reduced](../public/usd_scenes/hp5_pulley_reduced.usda), DL | 51–52 | 1327 at (189.213, −401.515) | (−402.977, −93.439) |

For the HP4 example, add the nozzle XY to the home coordinates of
`PinholeCR_bottom`. The resulting point is (−47.05118, −103.619, 40.5).
Interpolate from there toward `AnchorCR_bottom` at (−2026.5, 770, −239.5)
by 40.5/280 of the span. The result lies on the earlier diagonal from
(−83.95, 272.158) to (−365.972, −9.864), within rounding.

The Logo has layer comments but its motion commands keep Z at zero. These
examples establish a nominal interference risk. Actual contact depends on
the carriage pose, strand thickness, bed extent and deposited material.
The simulator currently probes plastic with the tip only. Four High Anchors
routes its lines above the carriage, so a uniform change across scenes
would be inappropriate.

## Homepage and interactive printing

The [print installation](app/printInstallation.js) translates the entire
machine upward before the scene is baked and extends the nozzle downward
by the same distance. The tip homes at Z = 0. At a level pose the endpoints
move together, preserving relative cable geometry, payout and force directions.

| Machine | Lift in mm |
| --- | ---: |
| HP4, HP4 worn bearings, COPacabana | 150 |
| HP5 pulley reduced | 110 |
| HP3, CubeCorners | 100 |
| HP5 | 50 |
| Slideprinter, hexagon and single-pinhole Slideprinters | 15 |
| Multi-unit Slideprinter | 10 |
| Four High Anchors | 0 |

Slideprinter lines run level with the carriage, so these lifts only rest the
carriage on the bed, on the lower faces of its spools or on its attachments.
Their nozzle homes 0.05 mm above the bed instead of at Z = 0. It still draws on
the bed, since even a line laid at zero gap is 0.16 mm thick. A nozzle touching
the bed as well would be a fourth rigid support, which the contact solver
cannot balance.

For a nominal check, move each carriage endpoint to the opposite side of
the workspace from its guide, up to 600 mm in each horizontal axis. Follow
the span to its first exit from a 1.6 m square bed. This maximizes the
fraction of the downward slope over the bed. The HP4 limiting span at
PinholeBR_bottom originally reached about 130 mm below the surface.
It now clears the surface by about 20 mm, or 36 mm on the smaller Squares
bed. This bound uses straight centre lines. It excludes sag, tilt, winding
radii and contact with earlier layers. A longer tool increases tip displacement
under tilt and changes the lever arm for contact forces. The simulation
retains the original mass and inertia.

## Open physics work

- [Tool mechanics](../physics/work_packages/tool-mechanics.md) measures the cost of the longer lever arm, including tilt, contact and possible changes to mass and stiffness.
- [Print clearance](../physics/work_packages/print-clearance.md) checks moving spans against the bed and earlier layers, then compares candidate lifts with the tracking results.

## Historical runs

Use `?installation=original` for the authored installation in the web UI.
Headless runs, externally driven sessions, uploaded USDA files and PlaneA
tracker replays keep their original coordinates. Flight recordings include
the source for the active installation. The public USDA files, measured
encoder observations and anchor coordinates used by Autocal remain intact.

Replay old datasets against their original geometry. Compare fit residuals,
held-out closure and print errors with fresh sweeps before using an old fit
on a physically modified machine. Keep installation provenance outside
[Autocal observation inputs](../physics/autocal_observation.md).
