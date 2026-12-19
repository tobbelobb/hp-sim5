# Running gear

A 65-frame Cycles close-up of the southwest corner of the HP5r. The photographic still in `output/layout-trial/look-original.png` is a visual reference. The scene uses the recorded Nocturne take, geometry, lights and materials. The film is silent.

Open `output/filament/Running gear.blend` in Blender 5.3.1 to scrub it without the build scripts. The animation, texture maps and studio light probe are packed. The model covers this camera view only. It includes a short section of the four nearby cable paths and cropped lengths beyond the focus plane.

## What to look for

A double ink mark starts between the sheave and the near ceramic eye, crosses the opening between frames 20 and 21 and reverses at frame 43. It crosses back between frames 58 and 59. Follow the orange lacquer against the stationary shoulder screws. The fixed ceramics guide sliding cord. Only the sheaves, seals and outer bearing races turn.

The recording runs from 6.290 to 7.516 seconds. The film stretches that interval to 64 frame intervals at 24 fps. Each sheave angle is unwrapped in the tool frame. The moving braid uses the 6.5 mm pitch radius and the change in tangent angle to estimate travel assuming no slip. The front path carries fixed material coordinates through its two bends. Each I-line pair follows its own wheel. The faster D return uses the same signed travel as a UV shift to keep the curve on its groove between poses. The guide and support adjustments are for display. This is not a new physics simulation.

## Rebuild

The local, untracked Nocturne source files are `output/nocturne2/rig.npz`, `hp5r.json` and `davit.py`. Use the source archive in that directory if necessary. The workflow below uses the repository environment with SciPy, NumPy and Pillow, Blender 5.3.1 with OptiX, DejaVu Sans and FFmpeg. Use a fresh output folder or retain the existing exports before rebuilding. Blender can overwrite existing plates. The encoder refuses to replace an existing movie.

```bash
.venv/bin/python scripts/video/cycles/travel.py
.venv/bin/python scripts/video/cycles/surfaces.py
BLENDER="$HOME/Downloads/blender-5.3.1-linux-x64/blender"
SPP=80 SAVE=1 CHECK=1 "$BLENDER" -b --factory-startup --python-exit-code 1 -P scripts/video/cycles/shot.py --
"$BLENDER" -b --factory-startup "output/filament/Running gear.blend" -o //frames/gear- -s 1 -e 65 -a -- --cycles-device OPTIX
.venv/bin/python scripts/video/cycles/review.py
.venv/bin/python -m pytest -q tests/python/test_video_travel.py tests/python/test_film_checks.py
```

For a quick lighting pass use `SPP=16 SIZE=75 PLATE=proof-` on the build command, omit SAVE and CHECK and give the frame numbers after the double dash.

The HDRI is Blender's packaged studio.exr by Greg Zaal, CC0. The woven cord and turned face maps are generated locally. A short shutter, physical depth of field, AgX, slight highlight glow and denoising are part of the render. The film uses the Cycles plates directly. FFmpeg encodes the two deliverables.

The bore test checks nominal torus clearance. The mesh check tests the evaluated surfaces at each of the 65 frame times, including the raised fibres against nearby supports and rotating rims. It skips each yarn's intended overlap with its own loose fibres. It does not certify continuous contact between frames or physical safety.
