# Simulator encoder reply budgets

`createGcodeBridge` gives M569.3 simulator encoder replies a 5000 ms budget by default. Set `encoderTimeoutMs` explicitly when a caller needs longer, for example `createGcodeBridge({ encoderTimeoutMs: 120000 })`. The command's `timeout` can shorten that budget. A command with `timeout: 80` still waits at most 80 ms for its encoder reply.

The direct `sendEncoderRequest` helper retains its separate 2000 ms default. Missing replies time out. Queries with no connected client fail immediately; in-flight disconnects remain bounded by the configured timeout. Replies route by request ID. The change does not alter the reported encoder values or physical settling rules.

The regression suite uses real WebSocket clients and a local HTTP firmware stub. It covers a valid response delayed six seconds, the five-second default, shorter command and encoder budgets, disconnects and concurrent request IDs. No hardware timing or full-autocal reliability claim follows from those checks.

# Driver direction (M569 S)

The simulator stands in for the remote CAN boards and their encoders. `M569 P<driver> S0` therefore acts as on hardware: the decoder reverses that driver's steps, as the remote board does, and the bridge negates its `M569.3` reply, as RRF's `ReadODrive3Encoder` does. RRF already flips the `M569.4` torque it sends. With fixed simulated wiring, a reversed driver turns its motor the other way on all three channels.

The host firmware states the directions itself, in the CAN capture, as rows `D,<board>.<driver>,<1|0>,<tick>` (1 = forwards). It writes one for every remote driver when an HTTP G-code starts, and one whenever `M569 S` sets a remote driver, stamped with the step clock at that moment. A move uses the direction in force at its `whenToExecute`, because the remote board applies the setting when the move starts. So a change also reaches moves sent earlier that start after it, and a macro that changes direction between moves plays as it would on hardware.

`RrfHttpBridge` takes directions only from these rows. A live reply whose moves name a driver without a stated direction fails, and so does an `M569.3` whose own reply does not state the queried driver's direction. Nothing is assumed. Recordings play their own `D` rows in order and refuse a row that changes a direction after a move it should have reversed. For older recordings without `D` rows, playback (`headless_commands.mjs`, browser jobs) takes directions from the config's `M569 S` lines, and drivers the config never sets run forwards, as in RRF. The Klipper bridge applies `dir_pin: !` the same way on the live API path.
