# From HP5r motion to Blender

Use this route for approved HP5r shots. One set of dimensions generates a USDA machine and a private RepRapFirmware K6 configuration. The host firmware turns a Cartesian G-code job into a CAN recording. The same scheduler and native Rust engine used by hp-sim-3d replay the CAN commands. The film recorder writes a single Rerun take at the solver rate. Blender, the motor stem and any deposition model all use the same list of sample numbers.

This is an offline connection. Changing the camera, finish or lighting needs no new simulation. Changing the cut requires a new bake. Changing the toolpath, mass, reeving or anchors requires a new recording. The generated inputs describe a simulated machine. Do not send the example job or configuration to hardware.

For existing Makers sets see [Reusing the Makers sets](MAKERS.md).

## Run a small job

Use the repository Python environment with [the pinned Rerun SDK range and USD bindings](../../../requirements.txt), the project's Node dependencies, and a native build. Blender 5.3.1 was used for the packed scene. The minimal example runs without any archived film assets.

From the repository root, build any missing simulator binaries and record a short direction change. Choose a dedicated output directory. Commands replace files of the same name there.

```bash
.venv/bin/python scripts/build_test_artifacts.py rrf native
out=output/makers-hp5r/turn
.venv/bin/python -m scripts.video.hp5r record scripts/video/hp5r/turn.gcode "$out" \
  --reach 1.9 --tool .22 --rail -.06 --crown 2.12
```

The example produced 1,907 consecutive states including a 500-step lead-in and a 200-step tail. The following cut samples 70 frames at real speed. Without `--blender` the command still prepares all motion, sound and diagnostics.

```bash
BLENDER="$HOME/Downloads/blender-5.3.1-linux-x64/blender"
.venv/bin/python -m scripts.video.hp5r bake "$out/take.rrd" "$out/edit" \
  --shot 500:1900:20 --blender "$BLENDER"
```

Open `edit/Inspection.blend`. The schematic has three cameras, a packed motor stem, striped rims, fixed axles and a double mark on the A-left line. Switch from **Overview** to **Inspect eye AL** or **Inspect the lift**. Render a frame or use material preview to see the marks. Shape keys and Geometry Nodes work with Python auto-execution disabled. The schematic is a starting point for placing finished hardware.

| File | Use |
| --- | --- |
| `machine.usda`, `config.g`, `job.gcode`, `job.can` | Keep all four with the recording. The ordinary firmware VSD and simulation scenes stay untouched. |
| `take.rrd` | Uncut base recording with solver, firmware, adapter and job identities. See the [channel map](RECORDING.md). |
| `edit/frames.csv` | Map each one-based Blender frame to its zero-based solver step, time, first audio sample and five signed shaft rates. |
| `edit/layout.json`, `edit/motion.npz` | Rig topology, source digest, display parameters, poses, free spans, rolling arcs, meshes and material coordinates. |
| `edit/motors.wav` | 48 kHz stereo synthesis from the simulated shaft speeds and loads. |
| `edit/checks.json` | Uncut timing, missed steps, winding, angular and material consistency, maximum surplus, deflection, guide clearance and wrap errors. |
| `edit/audit.json` | Validation after reopening the packed file. Check its recording identity against the bake. |

Each `--shot START:STOP:STRIDE` uses native step numbers, with an exclusive stop. Repeat it for cuts. At 500 Hz and 25 fps, a stride of 20 plays at real speed, 5 at quarter speed and 80 at four times speed. For example, `--shot 500:900:20 --shot 1200:1600:5` makes 100 frames. Frame rates must divide 48,000 evenly. The sound samples the original operating speeds at the edited times. It keeps motor pitch through time compression and never interpolates across cuts. Resonances and bearing noise are synthetic.

## Match the machine to the shot

Start from [the reduced pulley stage](../../../public/usd_scenes/hp5_pulley_reduced.usda) and [its host profile](../../../RRF/run/vsd/sys/config_hp5_pulley_reduced.g). The generator uses SI dimensions relative to the home nozzle and converts the effective anchor vectors to millimetres for M669.

* `--reach` is the horizontal pivot-to-pivot distance at home. `--tool` measures nozzle to upper moving side eye. `--rail` sets the fixed upper side eye height. The second anchor is 59.5 mm below it. A negative height is valid.
* `--crown` gives the overhead return wheel elevation. Two 11 mm guide offsets determine the effective I distance. The four long runs at each corner occupy the corners of a 13 mm square. Two lower sheaves share an axle, an orthogonal upper return joins the inner runs, and the entry sheave sits 18 mm higher. Each run has separate contact points, including a fixed tie.
* The four lateral axes each carry two 2:1 lines. The vertical axis carries four 4:1 lines. Each outgoing leg and its return have the same nominal anchor vector. A small angular difference can result from simulated carriage rotation. This layout uses the existing K6 implementation. Splayed pairs, powered moving anchors and other routings need their own validated controller and scene.
* `--mass` defaults to 1.28 kg with the extra mass shared between the corners. `--preload` sets home side tension per strand in N. `--reserve` sets initial storage per rope in metres. The film profile uses constant drum radii and disables layering. It approximates the moving mass distribution. This setup has no hardware validation.
* For a print, model and slice the part in the same nozzle frame. Include travel, positive E, retractions where applicable and a lead-out. Verify the scheduled E and the nozzle track against the intended course. Retain the complete history if using relaxation or settling through a time-lapse. The supplied dry stroke makes no object.

## Animate a finished set

Run [motion.bake](motion.py) in the repository environment. Pass the RRD path, a one-dimensional array of integer step indices, a directory and an optional `extra(meta, data, world, state, report, tracks, layout)` callback. Use the callback for shot cuts, wet trails and sound. `tracks["step"]` is the shared clock. Solve before cutting. The bake reads the entire take into memory, so plan separate simulation jobs for long productions.

The Blender adapter needs only Blender's Python and NumPy. Put `scripts/video/hp5r` on its module search path. With a material builder and an optional transform for the whole set, the core of the build is

```python
import blender_rig as rig

take = rig.Take(edit_directory)
bodies, cords = take.apply(collection, cord_material, hardware=by_name, parent=scene_root)
take.check_frame(1, bodies, cords, scene_root)
```

* `by_name` maps native names to pivot objects in metres. The adapter replaces their animation, parents all of them to the same root and creates empties for missing parts. Place metalwork on the pivots. Parent the wheel and lacquer to the rotor, and the axle bolt and inner bearing race to the stationary bracket or carriage. Bake one scene per take.
* `cord_material(path_name)` returns a material. Use `rig.shader_coordinate(tree)` for the longitudinal coordinate. Divide it by the weave repeat in metres for the texture, normal and roughness maps. Use only U from the Lay UV layer for position around the circumference. Use `rig.dye` on that same coordinate to mark material. See [preview.py](preview.py) for a complete example.
* The coordinate `cord_m` counts unstretched metres back from the fixed end through all downstream free lengths and stored wraps. It is redistributed by bent arclength within each span. A mark can slide through a guide, traverse the groove, and reverse without being reset at a cut. A texture attached to a cylinder or a normalized per-span UV cannot recover this movement.
* Every exposure uses a native sample. Wheel turns unwrap before selection. During projection the solver samples contacts slightly earlier than the final body pose. The adapter fits one small rigid correction to the moving guides only and reports both the correction and remaining error. It checks matching angular motion, pitch radii, guide bores and material conservation. Large discrepancies stop the bake.
* Use a faster sampling plan for motion blur or fast reversals. The packed keys describe the chosen frames. Interpolation across cuts or many whole turns is unsuitable for shutter samples. A recording that lacks per-link storage and rest lengths must be recorded again for this workflow.

## Sag, vibration and slack

[Cobalt's damped first transverse mode](sag.py) is a useful film approximation for long, shallow spans. Each uncut step supplies two endpoints, simulated tensile force, rest length and axial rigidity. Gravity and midpoint acceleration drive transverse motion. The extra length from bending first consumes slack. The line can pull only. The model uses a line mass of 0.62 g/m and damping of 18 per second plus 85 per metre times transverse speed. The CLI exposes `--density`, `--drag` and `--quadratic-drag` for measured values.

Free spans that stay shorter than 350 mm follow their contacts. On longer spans, surplus above 1% of chord length or midpoint displacement above 8% stops the approximation. Deep loops, floor contacts, travelling waves, torsional twist and feedback on the winches require more physics. Zero solver force and a visibly curved display line can coexist. This estimate never modifies the recorded forces, pose or winding.

The older Tension shots used straight rods between moving endpoints. Cobalt integrated a damped sine shape between them. Nocturne halved both drag terms for appearance. Wild used a chain of point masses with tensile springs in its slack experiments. Their source assets live under `output/` locally. The present method keeps Cobalt's shallow response, integrates through the uncut solver timeline and separately tracks the sliding braid.

## Before rendering

The optional Blender step reopens the inspection file with auto-execution disabled. Run the same audit on a finished scene and supply its own bake directory.

```bash
"$BLENDER" -b --factory-startup --disable-autoexec "$out/edit/Inspection.blend" \
  --python-exit-code 1 -P scripts/video/hp5r/audit.py -- "$out/edit"
.venv/bin/python -m pytest -q tests/python/test_hp5r_film.py tests/python/test_film_checks.py tests/python/test_video_travel.py
```

The audit checks the file identity, pivots, mesh vertices, `cord_m`, shader connection, visibility flags and evaluated cord intersections on each frame. Keep the attribute node in the top-level material tree for this check. Check the finished support, moving sheave, fixture and workpiece meshes separately. Inspect the encoded pixels at an actual reversal and verify one motor cue against the frame map. The tests sample frames and do not certify continuous clearance between exposures. See [film notes](../../../human_docs/film.md) for other checks and the canoe worked example.
