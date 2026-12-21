# Reusing the Makers sets

For an existing Makers film, start with the saved nozzle curves, cameras, material library and set. The commands below run locally from the repository root. No image generation, network service, prompt history or agent loop is needed. The [HP5r guide](README.md) describes the native recorder and its limits.

## Try a clip

Use the repository Python environment, the current host RRF and native solver, Blender 5.3.1, ImageMagick and FFmpeg. The archived paths and Blender sets are local under `output/makers-cycles/{paths,scenes}`. Restore `output/makers-hp5r/studio/Machine.blend` from the canoe source bundle or let the builder extract it from the original Cobalt logo and Running gear projects. For missing binaries run `.venv/bin/python scripts/build_test_artifacts.py rrf native`.

```bash
export BLENDER="$HOME/Downloads/blender-5.3.1-linux-x64/blender"
export OPENBLAS_NUM_THREADS=1
.venv/bin/python -m scripts.video.hp5r.makers all
.venv/bin/python -m scripts.video.hp5r.makers chair --studio --blender "$BLENDER"
scene=output/makers-hp5r/passes/chair/0/edit-1.0/Print.blend
.venv/bin/python -m scripts.video.hp5r.render "$scene" --blender "$BLENDER"
```

The first command with `all` inventories the 13 clips and writes 15 proposed rig layouts. It never simulates or renders the reel. The second runs a single clip. The third renders the first, middle and last frame of each course to `Print.jpg` using the CPU. Review the sheet and the `checks.json` and `Print-audit.json` summaries before committing to a render. If the set needs work, edit and save a separate copy of the scene before rebuilding the studio file.

After approval, use the same scene for the OptiX render. The command resumes missing frames and writes `Print.mp4` at 720p25 with the new motor stem. The cache key includes the packed file, renderer and sampling preset. Render logs stay beside the scene. The full render needs access to a local NVIDIA OptiX device.

```bash
.venv/bin/python -m scripts.video.hp5r.render "$scene" --blender "$BLENDER" --full
```

The reusable output is the **printing insert**. Keep the final reveal, location effects and score as separate editorial elements. Use the finished original shots where possible. Replace the old motor track. Align location cues with the new cut, listening once with music muted. The dated artwork and original reel are never overwritten by these commands.

## Choosing the next job

| Clip | Command name | Clip | Command name |
| --- | --- | --- | --- |
| 02 Record | record | 03 Canoe | canoe |
| 04 Chair | chair | 06 Windmill | wind |
| 08 Wheelchair | open | 09 Composite mould | press |
| 10 Bicycle | bike | 11 Cello | cello |
| 12 Exoskeleton | exo | 13 Backpack | pack |
| 14 Reactor dome | dome | 15 Skateboard | skate |
| 17 Self-replication | family | | |

* Use `--rig 0`, `--rig 1` or `--rig 2` for the different machines in family. Each gets its own project. For shared shots, assemble the rigs and check mutual clearance in the full set.
* `--only-pass 1` selects the second deposition pass and writes a separate `pass-1` directory. Start with one course on tall or long jobs. Memory and RRD size follow machine time. The bake reads the entire take.
* `--stretch 1.5` gives each printing pass 50% more screen time. Reuse the same job, camera source and native recording. The new cut goes to `edit-1.5`. Omit `--studio` for a schematic inspection rig or use `--build` without Blender for just motion and sound.
* The command checks digests for the job, host, adapter, native binary and RRD before reusing a take. The bake also checks its inputs and outputs. Use `--fresh` after changing local simulator code or external solver overrides. A new stage build replaces the generated Blender project. Run the render command directly to keep manual lighting and camera edits.
* For a cheap review, inspect only the sheet and the final lines of the logs. The heavy solver, mesh, motion and sound data are local files. There is no need to read them into a chat session.

## What to check on a new set

The bridge imports the original non-planar trace, pre-roll, exposure positions and bead dimensions. It checks them against the archived nozzle positions. The first fixed layout suggests the workspace extent. Animated guide positions and virtual drum commands are discarded. Cartesian G-code goes through the host K6 planner and the native simulator. Cumulative extrusion maps each exposure back to a solver sample. Native poses drive the tool, sheaves, cord material, vibration and motor synthesis. New courses retain the old ink and use raycast support and cooling.

Each `proposal.json` is a starting point for inspection. Pass a separate JSON file with `--profile FILE` to override fields. For example, the following profile places the side pivots on the same fixed deck as the canoe. Dimensions are metres except degrees, kg, N and explicit mm fields.

```json
{"reach":3.48, "tool":0.54, "rail":0.45, "crown":5.67, "tower":[2.52,2.76],
 "yaw":-19, "origin_z":0.18, "deck_m":0, "preload":2.5, "mass":1.28, "reserve":8}
```

The two tower bases are at plus and minus the first tower coordinate and share the second coordinate. These are local positions before yaw. Check all four corners of each footing against the floor, dock or platform. `rail` and `crown` are relative to the home nozzle. `deck_m` is world height. The studio barrel scales with tool length. Keep at least 200 mm of station height above the deck. Custom machines can use the general bake with their own hardware. Adjust `speed_mm_s` and `ram_diameter_mm` to represent the material. The default 50 mm ram, fixed station geometry and common rig are unvalidated proposals for the other sets, especially the record and dome scenes.

The reopened scene audit covers all animated cords and pivots. For new sets, check equipment and object clearance, camera framing, hot-end contact and projected movement of a mark in the encode. If trajectory errors or slack are excessive, change the machine or staging before rendering. Keep any unsupported moving-anchor designs in sketches. A geometry-only tower change leaves the controller coordinates alone.

The worked canoe uses its own timed close-up, lift and launch. See `output/makers-hp5r/03-dock/rebuild.sh`. The reel reuses this revised canoe without resampling any drives.

## Rebuild the 13 approved films

Run these commands from the repository root with the archived scenes, paths, reveal plates, audio sources and revised canoe in place. The archive is local and is not included in Git. For the canoe keep `03-dock/plates` and `03-dock/sound`. For the other twelve keep `output/makers-cycles/{source,paths,scenes,plates,edit/audio}`. The batch writes to `output/makers-hp5r/reel`. Use Blender 5.3.1 with OptiX for the batch renders.

```bash
export OPENBLAS_NUM_THREADS=1
b="$HOME/Downloads/blender-5.3.1-linux-x64/blender"
.venv/bin/python -m scripts.video.hp5r.reel studio --blender "$b" -j 2
.venv/bin/python -m scripts.video.hp5r.reel proof --blender "$b"
.venv/bin/python -m scripts.video.hp5r.reel render --blender "$b"
.venv/bin/python -m scripts.video.hp5r.assemble
```

* `studio` runs the host, records the native solver, bakes the cuts and sound, builds the Blender files and audits each machine. Use `capture` to stop before Blender. To work on one take, add its name after the stage, for example `reel studio open --blender "$b"`. The staging choices live in `reel.py`. The output profiles are generated files.
* Review `proof/*.jpg`. Proof frames use final quality and count toward the render. Rerun just `render` to resume interrupted work. The frame cache depends on the packed scene and render scripts. Running `studio` again rewrites the scene. The family shot needs all three studio builds, named `family family-1 family-2`. Render `family` once for all three.
* `assemble sound` and `assemble encode` can run separately. The former creates the 48 kHz stems and `sync.csv` with the one-based reel frame, zero-based sample and solver step for each active rig. The latter writes 13 clips, the chaptered film, a music-free version and a decoded export inventory. The first four seconds feature the machine alone so the original score matches the chair and all later reveals.
* The 134 seconds include 12 ten-second chapters and the 14-second canoe. The workshop uses three independent rigs starting at local frames 1, 80 and 152. The windmill, record and dome have three fixed setups each. Changes of anchor height occur across cuts. Each setup has its own config, job, CAN and recording.
* These are selected deposition passes from the archived curves. The films compress machine time and splice in the original product reveals after printing. The record and dome use scale models enlarged in Blender by 3.2 and 18 respectively. Dimensions and deviations in solver reports apply to those models. The films do not establish structural feasibility, full-scale forces, acoustic fidelity or clearance for an entire real print. The audit checks the animated spans of each robot against one another and the recording. Review set and workpiece clearances separately.
