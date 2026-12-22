# Hangprinter film notes

Start with five seconds at 25 fps per idea. Get feedback before a long render. Keep individual clips and a chaptered reel. The audience needs to see the work, the spans and the change in the world that the machine caused. Try watching without sound. If the operation is ambiguous, change the blocking before adding a caption.

## Default for an approved HP5r shot

Use the [HP5r recording and Blender workflow](../scripts/video/hp5r/README.md) after the sketch review. Slice the approved geometry in the home nozzle frame. Generate a matching fixed-anchor USDA stage and K6 profile, run the host RepRapFirmware planner, and replay the CAN log through native hp-sim-3d. Keep the uncut Rerun recording and all four inputs. Reuse the same native step list for Blender poses, sliding cord, deposition, motor speeds and sound. Review image references for finishes and lighting after the routing passes inspection.

Start with the dry stroke in the guide to check the installation. Open the packed inspection scene before dressing the set. Watch a marked piece of cord travel through a guide and back. Check its movement relative to the axle and the rotating rim. Render the separate Cycles clips at 720p25 delivery size and retain the motor stem for the final edit.

The default uses the Cobalt shallow-sag model on the continuous native history. Deflection is an estimate between the recorded endpoints. A moving or splayed anchor layout needs a controller and routing that support it. Keep conceptual layouts labelled in the sketch pass.

For a photographic treatment of an existing shot, use the [single-shot LTX Colab workflow](../scripts/video/ltx/README.md). Review the first frame and the I-line routing before making the look still. The runner samples at 24 fps and saves side-by-side comparisons for motion review.

For an earlier example of visible cord travel and sheave rotation, see the [Running gear Cycles workflow](../scripts/video/cycles/README.md). The first LTX trial followed the bracket closely while the texture on the cord appeared stationary. A good match of the cord centerline cannot verify sliding. Follow a mark on the braid through an eye and back and a mark on the rim past a stationary axle bolt.

## Homepage videos

Keep the exported films outside Git. Before building the homepage for deployment,
place `hp5r.mp4`, `where-the-lines-meet.mp4` and `makers.mp4` in
`hangprinter-org/images/`. A clean checkout builds without the exports, but
visitors need the video files at those paths for playback. The unlinked page
`hangprinter-org/homing/` needs `homing-hp3.mp4`, `homing-hp4.mp4`,
`homing-hp5.mp4`, `homing-guess.mp4` and `homing-tuning.mp4` in the same place.

The strain storage clip `homing-tuning.mp4` is an RRF HP4 run on the unlayered
scene with spool history compensation on, followed by moves within and beyond
the recorded rope. Its bars come from the simulator's rope on each drum: rope
that came onto a drum since that drum held the least rope during G28. Check that
the first line to run out agrees with the firmware's `spoolUncertain` reports
in the same recording.

## Mechanical continuity

* Choose the machine independently of the setting. Moving off the dock once silently replaced the grooved sheaves, ceramic guides, cheeks, shoulder hardware, loom and winding with old geometry. Keep the hardware enabled and run the moving rim/support mesh intersection test in the Blender project. Inspect frames near maximum displacement too.
* Use a common clock for all bodies, endpoints and the tip. Interpolate rotations with SLERP and translations at the same sample time. Apply the residual tip translation to every rigid member and the corresponding cable endpoints. Pairing 50 Hz nearest poses with a 500 Hz tip displaced wheels by up to 3 mm in the original Nocturne. Check all frames in the tool frame. Keep the final tip sample when decimating the print trail.
* Orient each overhead span by the lower wheel's identity. A previous parity error sent the line up, down and up through the same eye. Clearance at the guide center alone missed this. Check the sequence of points and the cord radius along the segments. A straight line may pass freely. A loaded turn should approach the inner lip. Never fatten a cord at the guide to help a wide shot.
* Check the vertical return between the side pulleys against the diagonal braces. On the southwest corner two braces crossed the returns even with clear rims and bores. Carry the brace past the rope plane before turning inwards. Test the final swept meshes including raised fibres. Lay the fibres down in the grooves.
* For moving beds, check every free span against the platform in its current rotated frame. Use exterior lugs for intended attachments. Check the complete sweep, including reversals. Also inspect the workpiece, support arms and cable pairs. A clear platform alone says nothing about these.
* Halving both drag terms in the first-mode display estimate gave the lines life. This is a visual treatment. Keep it separate from the mechanical solver. Label kinematic sketches and reduced models honestly.

## Checking older pier recordings

The old film assets are local, ignored by Git. With the Nocturne HP5r pier rig and its matching JSON restored, run from the repository root

```sh
.venv/bin/python -m pytest -q tests/python/test_film_checks.py
OPENBLAS_NUM_THREADS=1 .venv/bin/python scripts/film_checks.py output/nocturne2/rig.npz output/wild/hp5r.json --lines /tmp/checked-lines.npy
```

Omit the last option for a dry run. The optional file must be new. Pass the saved array to the renderer in place of its original lines array, before posing any frames. Use the same rig and shot indices. The adapter assumes the pier's 68 spans, 25 samples per span, 0.78 mm cord radius and first-mode displacement. It repairs the two guide samples from the endpoints and midpoint. Do not feed it arbitrary higher-mode shapes. It checks all 24 moving wheel centers and axes and the nominal paths through 16 lateral and 28 overhead bores. It cannot certify mesh clearances, real friction, cable forces or safe physical operation.

For a new scene use `check_box(start, end, center, rotation, half_size, radius)` from `scripts/film_checks.py` on the same coordinates sent to the renderer. Rotation maps local to world. All lengths use the same units. The expanded box is conservative near corners.

## Picture and sound

### Makers

For the 13 approved sets, use the [Makers reuse commands](../scripts/video/hp5r/MAKERS.md). The first run reads the archived nozzle paths. Review a small contact sheet before rendering. Repeat a timing change with the same recording. Change the camera or lights in the saved project without rebaking.

The 13-chapter **Makers HP5r** reel is `output/makers-hp5r/reel/Makers-HP5r.mp4` (134 s at 720p25). Its companion `Makers-HP5r-machine.mp4` omits the score. The individual films live under `clips/`. The edit uses simulated passes from the archived nozzle curves, the revised canoe and the original product reveals. The record and dome are enlarged scale models. See the [batch commands and limits](../scripts/video/hp5r/MAKERS.md#rebuild-the-13-approved-films).

The revised **03 Canoe** is `output/makers-hp5r/03-dock/Canoe.mp4`. Its 14 seconds include 287 printing frames and the 63 original launch frames. Both tower feet sit on the dock. The 500 Hz recording is unchanged. The two longer passes use additional native samples. Run `bash output/makers-hp5r/03-dock/rebuild.sh verify` for the picture, timing and audio checks. The local `output/makers-hp5r/Canoe-source.zip` restores this production at the repository root.

The earlier ten-second comparison remains in `output/makers-hp5r/03-canoe/`. Open `Review.html` to switch between the original and the first remake. Follow the dark band through the eye and back in frames 37–68. **Lift study** follows both legs at quarter speed. Toggle **Graphs** to see the force and estimated bend at the same instant.

The 17 Hangprinter use cases in `output/makers/` run for ten seconds each at 720p25. Open `index.html` beside `clips/` and `machine/` to grade the original encodes, or take the self-contained `Review.html` offline. Press **T** to add the current Blender frame to a note, **S** to shortlist and **A** to compare the sound with and without music. Export feedback before moving the file. `Makers.mp4` has chapters in the same order.

The Eevee pass shows selected layers and skips assembly between shots. Keep a distinctive colour and camera angle across a cut to connect a printed part with the working object. The motor preview follows the animated drum and belt travel. Recompute it from recorded motion on approved shots, keeping the controller clock, nozzle, wound line and sound aligned through speed changes. Use the approved framing to make look references before refining the geometry, material settling and Cycles lighting.

The local `Makers-source.zip` restores the scripts, assets and motion tables at the repository root. `Makers-scenes.zip` holds the packed Blender projects. See `output/makers/NOTES.md` for the rebuild steps and geometry checks. Motion tables start at frame 0 and Blender starts at 1.

The 13 approved films retain their original numbers in `output/makers-cycles/`. The 2:10 cut is `Makers-Cycles.mp4`. Open `Makers-Cycles-edit.blend` beside `clips/` and `stems/` to move a film with its motor and location sound. The score has its own strip. In the local review page, **D** switches between the draft and final at the same time and **H** toggles half speed.

The original Makers Cycles pass uses the host RRF planner in virtual drum coordinates and a reduced model of the five drives and translating carriage. Read the Rerun recording on the `edit` timeline to match the picture. Read signed shaft speed on that same timeline to preserve process pitch across time compression. The recorded motion and synthesized sound describe the model. The bead relaxes separately against the existing courses. To repeat the checks, see `output/makers-cycles/NOTES.md` and `Motion.md`. To assemble verified takes with a continuous mix, run `bash output/makers-cycles/source/rebuild.sh reel`. It copies the picture streams without another Cycles render.

The [homepage player](https://hangprinter.org/#makers) sits below *Where the lines meet* under **What if?**. After assembling the reel, run `bash output/makers-cycles/source/rebuild.sh web` to make the web video, windmill poster and English captions in `output/makers-cycles/web/`. The web encode uses the original frames and copies the master audio and chapters. Its check compares every frame against the film and verifies the audio stream. Copy `makers.mp4`, `makers.jpg` and `makers.en.vtt` to `hangprinter-org/images/` and run `node --test tests/homepage-video-browser.mjs` before deploying.

### Where the lines meet

The first film under **What if?** is `output/span-next/Where-the-lines-meet-lunar.mp4`. Its eleven chapters start with the Earth house, lunar pods and seat 18. The older orbital cut in `output/span-720/` supplies the nine retained picture tracks. Keep its assets and takes alongside the new production. The local `output/span-next/Source.zip` contains the new Blender scripts, reference boards, prompts and finishing steps. Run `bash output/span-next/rebuild.sh` with that directory restored.

Check the lunar bead at the pressure door, especially frame 125. The previous course should have a solid end above the lintel. In the stadium, check the winch sightline through the floodlight supports, then the socket positions on approach. The follow shot uses a short shutter between frames 101 and 149. Keep the gripper closed until seat 18 rests on the mounting plate.

### Clay on the pier

The homepage uses the telemetry export from `output/cobalt-hour`. The two studio archives are `output/cobalt/studio10.zip` and `output/cobalt-hour/Cobalt-source.zip`. Unpack both at the repository root and run `bash output/cobalt-hour/resume.sh` to rebuild. The HP5r take keeps the machine and motor clocks. Use the complete extrusion history when calculating settling, including the hours skipped in the edit.

```sh
.venv/bin/python scripts/video/cycles/settle.py output/cobalt/chair/take.npz output/cobalt-hour/settle
.venv/bin/python -m pytest -q tests/python/test_clay_settling.py
```

The model tracks how much each wet course compresses as new clay arrives above it. Neighbouring columns have slightly different viscosities, fixed across shots. Each patch loses mobility over one hour after deposition. Its surface lightens on the same clock. A separate short relaxation rounds the bead behind the tip. Use the final joined skin for the time-lapse so the very last strands move with the rim. Apply firing shrinkage to the settled mesh before turning it upright.

The marker at 0:26 follows one projected vertex. It shows the drop since the end of printing, excluding the settlement during the print. Check its motion against detail in the clean frames with `check_clay.py` from the archive. The drying time and viscosity are visual assumptions. They do not affect the cable solver or predict whether real clay will support this print.

### Finishing

* Log the actual device. A sandbox may show no GPU even on a host with an RTX 3070 Ti. Check EGL's GL_RENDERER or Cycles devices and request GPU access when needed. A software preview can still check composition. Never silently start a long CPU render.
* For sketches, native 1280 × 720, four-sample MSAA and a 2048-pixel shadow map worked well. For mechanical close-ups, try 1440 × 810 reduced to 720p, OptiX, adaptive threshold 0.055, 12 samples maximum, denoising and deep focus. Inspect the top nut at both ends of a camera move. The previous 1152 × 480 enlargement, shallow focus and diffusion lost detail. Skip artificial grain and halation during review.
* Compare the same motion and crop before and after cleanup. Align neighboring frames in both directions, reject occlusions and stop at cuts. Check narrow lines in motion for ghosts. A three-frame brightness residual includes real motion, framing and compression. Do not report it as noise reduction alone.
* Preserve audio from the source mix. For the muffled Nocturne preview try −2.2 dB at 238 Hz, +3 dB at 2.6 kHz and a +4.5 dB shelf at 4.9 kHz. Compare at matched loudness. Check peak level, duration and full decode of every export.

## First sketch review

The strongest reactions came from changing the viewer's idea of the workspace. See the [per-clip feedback notes](film-clip-feedback.md) for the full round-by-round breakdown. The orbital loop earned 8. Foam on open water, the cat, the orbital column and the suspended bed earned 7. Keep the hearts. Show how the machine drives the trampoline, preferably with recorded motion. The bed needs visible clearance. A moving chassis is most convincing when the tool also sweeps a wide area.

The field rover, cheese and slicing, glazed ceramic, inverted printer and balloon anchor earned 6. The glaze and the changing geometry matter. The construction reveal, elastic lines, self-building workforce and shared heart earned 5. Show a completed robot making the next one to explain the loop. The pull and harp earned 4. The torso, pancake cart, voxel printer and bike earned 3. The paper spiral earned 2. A plausible way to make a useful large part matters more than a finished object appearing by magic.
