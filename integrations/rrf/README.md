# Simulator encoder reply budgets

`createGcodeBridge` gives M569.3 simulator encoder replies a 5000 ms budget by default. Set `encoderTimeoutMs` explicitly when a caller needs longer, for example `createGcodeBridge({ encoderTimeoutMs: 120000 })`. The command's `timeout` can shorten that budget. A command with `timeout: 80` still waits at most 80 ms for its encoder reply.

The direct `sendEncoderRequest` helper retains its separate 2000 ms default. Missing replies time out. Queries with no connected client fail immediately; in-flight disconnects remain bounded by the configured timeout. Replies route by request ID. The change does not alter the reported encoder values or physical settling rules.

The regression suite uses real WebSocket clients and a local HTTP firmware stub. It covers a valid response delayed six seconds, the five-second default, shorter command and encoder budgets, disconnects and concurrent request IDs. No hardware timing or full-autocal reliability claim follows from those checks.

# Driver direction (M569 S)

The simulator stands in for the remote CAN boards and their encoders. `M569 P<driver> S0` therefore acts as on hardware: the decoder reverses that driver's steps, as the remote board does, and the bridge negates its `M569.3` reply, as RRF's `ReadODrive3Encoder` does. RRF already flips the `M569.4` torque it sends. With fixed simulated wiring, a reversed driver turns its motor the other way on all three channels.

The host firmware states the directions itself, in the CAN capture, as rows `D,<board>.<driver>,<1|0>,<tick>` (1 = forwards). It writes one for every remote driver when an HTTP G-code starts, and one whenever `M569 S` sets a remote driver, stamped with the step clock at that moment. A move uses the direction in force at its `whenToExecute`, because the remote board applies the setting when the move starts. So a change also reaches moves sent earlier that start after it, and a macro that changes direction between moves plays as it would on hardware.

A live reply and a recording are read the same way (`RrfCanPlayer._playCsvUnit`). All of the unit's `D` rows are read first, then each move takes the direction in force when it starts, even when its row comes before the change. `D` rows for one driver that go back in time are refused. A recording is therefore held in memory while it plays. Binary recordings carry no `D` rows, and `csv2can.py` refuses a capture that changes a direction after motion has started.

`RrfHttpBridge` takes directions only from these rows. Each reply is the authority for its own G-code: nothing carries over from earlier replies or from the config. A live reply whose moves name a driver without a stated direction fails, and so does an `M569.3` whose own reply does not state the queried driver's direction. Nothing is assumed. For older recordings without `D` rows, playback (`headless_commands.mjs`, browser jobs) takes directions from the config's `M569 S` lines, and drivers the config never sets run forwards, as in RRF. The Klipper bridge applies `dir_pin: !` the same way on the live API path.

# Torque changes

`T,<driver>,<torque Nm>,<tick>` applies at the indicated step clock tick on the same timeline as moves. Zero torque returns the driver to position mode. Within a macro, a dwell between these rows holds the torque even if no motor moves. Live playback ignores time spent waiting between HTTP replies. A standalone `G4` adds the firmware-reported `dwell_ms` from the capture header as an idle run. Fractional steps carry over to the next dwell. Macro dwells already appear in the timestamps and are counted once. Older three-field rows apply at the next unplayed step. Use CSV for torque captures because the binary format cannot store these controls.

On every `M569.4 T0`, RRF's [SetODrive3PosMode](../../RRF/ReprapFirmware/src/Movement/Kinematics/HangprinterKinematics.cpp)
reads the encoder and sends that position to the drive before enabling position control.
A CSV torque row omits this reading. The player supplies the accumulated step angle
before the bucket's motion as `holdReferenceRad`. At execution the simulator pairs
that reference with the current multi-turn encoder angle. Subsequent steps move
from this hold, including steps in the same bucket. A repeated zero-torque row
therefore takes up any tracking error since the previous hold. The direct CAN
drive link receives the explicit position from firmware and needs no reconstruction.

# Lost live motion replies

The host sends the complete CAN capture after the HTTP headers. Memory use grows with the largest command or macro in progress. If a reply is lost, cut short or times out, the live bridge stops sending G-code because RRF may already have moved. Discard the affected run. Restart RRF in its initial configuration and use `HPSIM_RESET` in the terminal with the simulator connected. Wait for acknowledgement before starting again. The reset clears simulator state only. Without a WebSocket link, restart the terminal as well.
