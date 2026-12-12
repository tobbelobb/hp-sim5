# Simulator encoder reply budgets

`createGcodeBridge` gives M569.3 simulator encoder replies a 5000 ms budget by default. Set `encoderTimeoutMs` explicitly when a caller needs longer, for example `createGcodeBridge({ encoderTimeoutMs: 120000 })`. The command's `timeout` can shorten that budget. A command with `timeout: 80` still waits at most 80 ms for its encoder reply.

The direct `sendEncoderRequest` helper retains its separate 2000 ms default. Missing replies time out. Queries with no connected client fail immediately; in-flight disconnects remain bounded by the configured timeout. Replies route by request ID. The change does not alter the reported encoder values or physical settling rules.

The regression suite uses real WebSocket clients and a local HTTP firmware stub. It covers a valid response delayed six seconds, the five-second default, shorter command and encoder budgets, disconnects and concurrent request IDs. No hardware timing or full-autocal reliability claim follows from those checks.

# Driver direction (M569 S)

The simulator stands in for the remote CAN boards and their encoders. `M569 P<driver> S0` therefore acts as on hardware: the decoder reverses that driver's steps, as the remote board does, and the bridge negates its `M569.3` reply, as RRF's `ReadODrive3Encoder` does. RRF already flips the `M569.4` torque it sends. With fixed simulated wiring, a reversed driver turns its motor the other way on all three channels.

`RrfHttpBridge` reads each driver's direction from the firmware's object model (`boards[].drivers[].config.direction`) before its first G-code and again after `M569`, `M98` or `M999`. Recording playback (`headless_commands.mjs`, browser jobs) takes it from the config's `M569 S` lines. The Klipper bridge applies `dir_pin: !` the same way on the live API path.
