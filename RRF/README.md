## ReprapFirmware Host Build `rrf_simulator`

This is a host (x86_64) version of ReprapFirmware with:
 - No FreeRTOS
 - Deterministic host timing for batch runs instead of real-time firmware clock waits.
 - No connected boards, but we want to capture packets that would have been sent to external CAN boards, so we need to fake something there
 - An optional host HTTP server for interactive G-code; it does not run the full embedded networking or DSF/DuetWebControl stack.
 - No fans or heaters or anything like that. No physical pins or connections to anything at all actually.

The binary, `rrf_simulator`, supports both batch execution and an interactive
HTTP server. Its batch mode is intended to mirror Klipper's "batch" or "debug"
mode.
In batch mode, Klipper simply reads a gcode and a config file, and dumps the stepper move commands, as well as a handful of other commands.
This is very useful for hp-sim5 because we can run our simulation based on the commands read from the batch dump, without needing any special hardware.
Batch mode basically stubs the USB-interface of Klipper.

ReprapFirmware previously had no such mode, and not even a x86_64 build at all.
The closest analog to Klipper's USB interface is ReprapFirmware's CAN interface.
Our approach is to stub this and capture the move messages, so we can drive the hp-sim5 simulation with them.

We had to:
 1. Decide which real source files to compile, and which to stub or shim.
 2. Get the chosen real files to compile.
 3. Write the stub and shim code.
 4. Write the actual batch mode logic.

On point 1, the files are listed in CMakeLists.txt.
To control which files get used in our build, we populate a physically isolated build directory called `build/generated_sources`.

## How To Build and Run

```
# cd RRF # Assumed start directory
../.venv/bin/python ../scripts/build_test_artifacts.py rrf
./build/rrf_simulator --vsd run/vsd --gcode gcodes/test_cartesian.gcode --can-log run/vsd/logs/first.csv -c sys/config_hangprinter.g
```

## Batch job results

A successful `--gcode` run drains the file and motion planner and closes the requested CAN log before reporting completion. A comment-only file can succeed with zero motion rows. A rejected file command, cancelled print, timeout, or capture write failure gives a nonzero exit status. A failed run can leave diagnostic rows in its CSV. Use the exit status to decide whether to consume it. The upload compiler requires motor commands and publishes a completed RRF packet file by atomic replacement.

To run the batch regression tests from the hp-sim5 root:

```sh
.venv/bin/python -m pytest -q tests/python/test_rrf_batch.py tests/python/test_compile_gcode.py
```

The tests vary command count independently of file length, compare complete trajectories at implicit EOF and explicit standstill, and exercise nested macro returns at the file-reader buffer boundaries. They also cover motionless jobs, rejected commands, and output failures.

## hp-sim5 Integration (repo root)

Commands in this section assume you are running them from the repository root.

To compile and invoke the `x86_64` version of ReprapFirmware, do:
```
.venv/bin/python scripts/build_test_artifacts.py rrf
./RRF/build/rrf_simulator --vsd RRF/run/vsd --gcode gcodes/draw_squares.gcode --can-log logs/draw_squares.csv -c sys/config_slideprinter.g
```

Hangprinter `M666 F0/F1/F2` changes the flex model without queuing a tensioning
move. The reported Cartesian position stays unchanged while the anchor motor
steps stay unchanged; the next real move applies the new compensation. A
zero-length `G1` does not tension the lines. Motor counters are preserved, so
the first real move still includes the initial stretch correction. Geometry
changes invalidate this saved position and retain their existing rehome rule.

A `homeall.g` with `G92` does not change what the lines hold either. If the config enables
flex, the first real move after homing still reels in the stretch. If the lines
are already stretched, homing again counts that stretch, so it is not added
twice, also when flex is off while homing, or when `M666` has changed the force
model since the last move. The next move then leaves the tension that the new
settings ask for. Raw moves (`G1 H2`) never count as
reeling in the stretch: until a normal move has done it, `M114` reads raw
positions as unstretched lines. `M666 T` is the tension the lines have when the
motors are first zeroed.

### Homing a Hangprinter

Without a `homeall.g`, `G28` finds the nozzle by itself. It needs one ODrive per
line on the second CAN bus, with addresses up to 62, and works from slack lines and an unknown position:

1. Tighten the lines in torque mode.
2. Lift the nozzle and fly a loop, steered by line forces only. Encoder readings
   along the way give the unknown line lengths and with them the position. This
   takes about three seconds. The loop reaches out from the origin by an eighth of
   the distance to the nearest anchor. Until the position is known, the nozzle can
   be further away than that.
3. Lower the nozzle onto the bed near the origin. This settles Z. The motors aim to
   push with less than twice `M666 I`, and with up to half the mover weight more
   while Z is above 4 mm, to get past friction. The first contact, or a wrong
   `M666 W`, can make the real push larger.
4. Relax the lines to their resting tension, lift the nozzle, and move to the
   origin like any other move. The lines then carry what `M666 F`, `S`, `T`, `I`
   and `W` ask for, within a few newtons on a stiff machine. With `F0` and no `M666 T` that is the lowest tension that
   holds the nozzle still, with every line at `M666 I` or above.
5. Make the encoder readings there the reference for `M569.3`.

The motors are never told to pull a line harder than `M666 X`, and start far
below that. They pull with `M666 I` or more, except while they take up slack, and
down to 60 % of it to make up for drag. These are the forces that the motors aim
for: friction and acceleration come on top. Find a good `I` with force tuning: it
must overcome the friction in the motors. `M666 W` may be wrong by 20 % or so. A
`W` that is many times too high makes the nozzle fly up; homing then gives up.

How precise it is depends on the machine's settings. With good ones the nozzle
ends up within 1 mm. Rope that lies in thick layers on the spools costs a few mm,
because `M666 Q` describes a smooth spiral. The reply to `G28` says how well the
readings agreed: `Found the nozzle at X1.0 Y-4.3 Z0.0 on the bed after 3.6 s, to
about 0.3 mm`.

If homing fails, the firmware tells all motors to stop pulling and to hold their
positions, and the machine is not homed. It does so when a drive does not answer
within 10 ms, when a CAN message cannot be sent, when the firmware was held up for
more than about 0.1 s, and at `M112`. How to ask an ODrive for its control mode
depends on its firmware version, so homing does not check that. It sends every mode
change more than once instead. A drive that has lost its CAN connection
cannot be told to stop pulling, so keep a switch for the motor power within reach.

With spool history compensation on (`M666 F1` with `V1` or `K` above 0, `Q0`
and `S` above 0), `G28` also tunes the strain storage. The rope that was on the
drums before has an unknown history, so homing starts the history afresh. During
the search the motors pull with forces the firmware chose, and it records the
rope that each drum takes in or lets out, and how tightly it was wound. The search
counts the rope at its rest length, using the homing pull for rope it did not wind
itself. When the nozzle has been found, the history is moved to that position, and
`spoolUncertain` turns false once `G28` has ended well. It turns true again if a
line lets out more rope than G28 wound onto its drum, if `G28` fails after the
search, or at the next start of G28 until it ends. Nothing reads the flag
automatically; it is a warning. The lower lines usually get 150 to 250 mm of known
rope beyond their origin lengths. The top line gets none beyond its origin length
unless G28 started further out, so a wide first layer turns the flag true. In
simulation, a move 280 mm out and back over rope that had been wound at 20 N
added 0.04 to 0.1 mm of error, and at 40 N up to 0.2 mm. See
[hangprinter.org/homing](https://hangprinter.org/homing/#strain-storage).

`M666.2 H<mm>` makes `G28` lift the nozzle that high after the search, at up to
600 mm/s (`M203` limits apply), in segments, before it goes to the origin. A
height above `M208` Z or out of the anchors' reach is skipped with a warning. The lower lines then
let out more rope, and wind it in again at a known pull, so that taller prints stay
on known rope. Up to 3 mm, the default being 0, there is no extra lift. Lifting by
`H` lengthens a lower line by about H²/2r for an anchor r away, so a 700 mm lift
adds roughly 220 mm on HP4, at about 4.6 s. `M666.2` alone reports the setting, and `M500` saves it.

An existing `homeall.g` still decides what `G28` does. `G28` inside `homeall.g`
runs the homing above, so the file can add steps before and after it. A
`homeall.g` that only has `G92 X0 Y0 Z0` declares that you have placed the nozzle
at the origin by hand. Delete it to home automatically.

The search is in `hangprinter_homing.h`, shared with Klipper. Compiled for a
Cortex-M4 or M7 with `-Os` it takes 8 KB of flash, 2.1 KB of heap while homing and
1.5 KB of stack. Fitting the position on a five line machine takes at most about
270,000 instructions, counted with Callgrind on a PC. That happens in about one of
ten 20 ms ticks. It has not been timed on a Duet.

`rrf_simulator --drive-link <socket>` connects the CAN bus of the drives to
simulated ones (`integrations/shared/driveLink.mjs`). To home a simulated
machine with a bed that the nozzle can hit, run from the repository root:

```sh
node scripts/simulate_homing.mjs '{"firmware": "rrf", "machine": "hp3", "start": {"shiftMm": [150, -100, 0], "slackMm": [30]}}'
.venv/bin/python -m pytest -m slow tests/python/test_homing.py -n 8
```

A rejected Hangprinter `M666` or `M669`, for example an array with the wrong
number of values or an unknown `M666 F` mode, changes nothing: values are
parsed into local copies and applied only when the whole command is valid.

If raw motor moves (`G1 H2`) leave the Hangprinter motors where the forward
transform finds no acceptable pose, RRF keeps reporting the last known X, Y, Z
(never the motor positions), prints a warning and marks the axes not homed.
Cartesian moves then need `G28` or `G92` first; raw moves, torque mode and
encoder reads are unaffected.

Hangprinter `M666 E` sets where each line attaches to the mover, as X:Y:Z
measured from the mover's centre of mass, three values per anchor in anchor
order. Flex compensation then balances the moments on the mover as well as the
forces. It is meant for machines like CubeCorners, where single lines attach to
spread out points and together stop the mover from rotating. Without `M666 E`
the mover is treated as a point.

Hangprinter `M669 R` sets a swivel pulley radius per anchor (0, the default,
is a fixed point anchor) and `M669 V` the direction the line travels as it
enters each pulley, X:Y:Z per anchor. The fork turns about that axis, so the
line leaves from a tangent point that moves with the mover; the anchor is then
the point where the line enters the pulley. Line lengths, flex force directions
and the forward transform all follow the wrap. `M666 T` sets the tension per
anchor that the lines had when the motors were zeroed at the origin, so flex
compensation only adds the stretch beyond it. COPacabana uses all three.

After building, run `.venv/bin/python RRF/tests/test_flex_mode_position.py`
from the repo root to check mode changes, subsequent motion, and visible and
invisible anchor drives through the real G-code and CAN pipeline.

### HTTP Endpoint Mode

The rrf_simulator supports an HTTP server mode for interactive G-code execution:

#### Starting the Server

```bash
./RRF/build/rrf_simulator \
    --vsd RRF/run/vsd \
    -c sys/config_slideprinter.g \
    --server \
    -p 8080
```

For a machine/config-selecting launcher, use:

```
./scripts/rrf_server.sh -m slideprinter --no-line-layers
```

`scripts/rrf_server.sh --help` lists the supported machine aliases and
line-layering options. To launch HP3 with line layering, run
`./scripts/rrf_server.sh -m hp3 --line-layers`.

#### Endpoints

- `POST /machine/code` - Execute G-code and return reply text plus captured
  motion/CAN data. The capture starts with a row `D,<board>.<driver>,<1|0>,<tick>`
  per remote driver giving its `M569 S` direction (1 = forwards); `M569 S` on a
  remote driver adds another row stamped when it runs. CAN logs from `--gcode`
  runs carry the same rows (see `integrations/rrf/README.md`).

Live capture covers one HTTP command, including any macros it runs. The
server refuses background SD printing (`M32` or `M23` followed by `M24`)
because motion after the reply would be lost. Run a macro with `M98` or
compile a print file with `scripts/compile_gcode.py`.

#### Example Usage

```bash
# Set torque mode
curl http://localhost:8080/machine/code -d "M569.4 P40.0 T0.001" -H "Content-Type: text/plain"
# Response: 0.001000 Nm,

# Return to position mode
curl http://localhost:8080/machine/code -d "M569.4 P40.0 T0" -H "Content-Type: text/plain"
# Response: pos_mode,

# Execute move
curl http://localhost:8080/machine/code -d "G1 X10 F1000" -H "Content-Type: text/plain"
```

or just open the command prompt like this:

```
node integrations/rrf/rrf_terminal.mjs
```

The terminal starts `scripts/rrf_server.sh` when no RRF server is already
available, then exposes the motion stream on WebSocket port 8790. Type G-codes
directly, for example:

```
$ node integrations/rrf/rrf_terminal.mjs
disconnected> WebSocket feed ready on ws://localhost:8790
Open hp-sim with ?gcode_ws=ws://localhost:8790 to follow along.
gcode> M569.3 P40.0:41.0:42.0
> M569.3 P40.0:41.0:42.0
[0.00, -0.00, 0.00, ]
gcode> G1 H2 X10
> G1 H2 X10
```

#### JavaScript Integration

See `integrations/rrf/rrfHttpBridge.js` for programmatic access.

#### hp-sim CLI bridge (no UI changes)

- Run `node integrations/rrf/rrf_terminal.mjs --ws-port 8790`. It reuses an
  existing server or starts one; pass `--server http://localhost:8080` to target
  a specific existing instance.
- Type G-code lines into the CLI (or pass `--cmd "G1 X10"` for one shots); replies are printed immediately.
- Open hp-sim locally with `?gcode_ws=ws://localhost:8790` appended to the URL so the visualization consumes the streamed motion without new UI controls.

## Instructions for Developers and AI Assistants

The ReprapFirmware code is in ./ReprapFirmware/src, ./RRFLibraries/src and ./CANlib/src.

Our code is in ./host.

main.cpp is the entry point.
It is supposed to exercises all the real ReprapFirmware logic that generates movement commands and that are sent out via the CAN interface.
The CAN messages are supposed to get captured by our logic and written to disk.
These captured files will be used in a physics simulator to check how well the ReprapFirmware planner, kinematics logic, DDA, movement system etc works.

Don't change real source files in ReprapFirmware source tree.
Some changes in ReprapFirmware has been neccessary to build cleanly, but it's mainly been about fixing format warnings.

If you implement any custom host logic (any code in RRF/host) then look up how the logic is implemented in the original code (RRF/ReprapFirmware),
and get as close as you can to the original logic, while preserving the host build's goal,
which is to create a binary that can consume gcode, plan moves, emit CAN packages, capture the CAN packages and write them to disk.
The movements are the most important part.
Fans, object model, and such are nice-to-haves.

Don't make any changes directly in the `RRF/build/generated_sources` directory.
If you need to make a change there go via the RRF/CMakeLists.txt file:
`.venv/bin/python scripts/build_test_artifacts.py rrf` from the repository root.


### Instructions For Adding New Pieces of ReprapFirmware Logic and Compiling It

Start off by changing the CMakeLists.txt file so your header and source file is available to the compiler and linker.
For direct CMake or Make development alongside tests, configure a separate output directory with `cmake -S RRF -B /tmp/rrf-dev` from the repository root. The test build helper serializes access to `RRF/build`; direct CMake and Make invocations do not acquire that lock.
Then do `make prepare_sources && make help` in the separate build directory, and find an object (.o) file corresponding to your newly added implementation file (.cpp) if any.
Get this object file to compile cleanly first, with something like `make generated_sources/some/file.o`.
If you know the logic of many object files were touched you can build them all in one go with:

```
./build-all-objs.sh -C /tmp/rrf-dev
```

Once you've identified which object files give warnings and errors, I recommend building them individually, for less terminal noise.

The simplest error you can get is when the compiler can't find some header file.
Find the header file and make a decision if we should include the original header, or if we should make our own stubbed or shimmed version.
When you've made your decision on that, include the header file name in the appropriate list in CMakeLists.txt and re-run `make prepare_sources`.

When you get another error while compiling, first check the source file if the executing code should have been hidden by an `#if defined(SOME_IRRELEVANT_FEATURE)` or something.
If the code should have been not compiled, consider changing the host's #defines, for example in host/include/Config/Features_Host.h.
Don't change real source files in ReprapFirmware source tree, unless it's a simple `%u` -> `%zu` change to silence a `-Wformat` error, or something really minor like that.

If the code was really meant to be included (it most often is), then try to find out where the functionality is implemented, using your tools to find files and grep patterns.
If two files implement the functionality, for example one in the ReprapFirmware tree and one in the host tree, then the CMakeLists.txt should be inspected, in order to find out if the correct file is included in the source tree (unless that was
already evident).

If the functionality was only implemented in tre ReprapFirmware tree, then consider if we should make it behave acceptably by either:
 - Shadowing the impementation with either
   1. A shadowing header (.h-file) + a shadowing implementation (.cpp file), or
   2. A shadowing implementation file only, or
   3. By shadowing or fixing functionality that's one layer down (eg make the function compile by stubbing or shimming all the problematic function calls within it).
 - Accepting the original ReprapFirmware logic and making it compile properly on host directly from ReprapFirmware source files
   1. One tool you can utilize to make this work is by effectively injecting things into the top of the real header by including it in the RRF_HEADERS_WE_NEED_WITH_orig_POSTFIX list
      and creating your own version of the original header, with the same path under the host directory, and ending that header with `#include <ORIGINAL/PATH/name.h.orig>`

Either way, you need to decide if a given functionality makes sense on a host (x86_64) version of a 3d printer firmware like ReprapFirmware.
Reviewing CMakeLists.txt should give you a really good idea about what pieces of functionality we've aimed to preserve, and what we've aimed to stub or shim thus far.
It's generally a good idea to keep your decisions in line with what's already there.
