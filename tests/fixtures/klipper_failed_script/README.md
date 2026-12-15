# Klipper API and MCU playback evidence

The checked-in pair came from one Klippy process using the Slideprinter Linux
MCU configuration with stepper B inverted. `api.ndjson` contains the received
`dump_stepper` and `dump_trapq` batches. `mcu.serial` contains the binary MCU
command stream from the same process, using the checked-in
[Linux MCU dictionary](../../../public/klipper/linux_mcu/klipper.dict)
at 50 MHz. The fixture uses Klipper's file-output mode, with no physical MCU
attached.

To reproduce the rejected script, start from the repository root with a fresh
socket and serial output file.

```sh
.venv/bin/python klipper/klippy/klippy.py tests/fixtures/klipper_failed_script/printer.cfg \
  -a /tmp/klipper-parity.sock -o /tmp/klipper-parity.serial \
  -d public/klipper/linux_mcu/klipper.dict -l /tmp/klipper-parity.log
```

Connect a Klippy API client, subscribe to `motion_report/dump_stepper` for
`stepper_a`, `stepper_b`, `stepper_c` and `extruder`, and subscribe to
`motion_report/dump_trapq` for `toolhead`. Submit [script.gcode](script.gcode)
as one `gcode/script` request. Klippy replies with `WebRequestError` on the
third line. The bridge sends `M400` and collects the tail batches before
delivering the motion and returning the script error.

The [fixture test](../../js/klipper/klipperTerminalBridge.test.js) feeds the
captured API messages through the bridge's rejected-script path and decodes
the binary recording through the production file player. It compares all
486 physics steps at 500 Hz, including the spool targets and extrusion
deltas. The comparison covers one script per capture from clean firmware
and simulator origins.

## Paired runs and buffering costs

For each run, the simulator commands emitted by the bridge were compared
with the commands decoded from the MCU stream of the same Klippy process.
The comparison expanded idle runs and compared the A, B and C targets and
E deltas on every 2 ms physics step. The measurements below predate the
live bridge's 25-second history guard.

| Clip | Matching physics steps | First API batch | First simulator payload | Payload JSON |
| --- | ---: | ---: | ---: | ---: |
| Two moves with a direction reversal | 955 / 955 | 0.50 s | 0.52 s | 0.087 MB |
| Rejected three-line script | 486 / 486 | 0.50 s | 1.16 s | 0.044 MB |
| Paced 40-move script ending in M400 | 20,815 / 20,815 | 0.50 s | 38.33 s | 1.86 MB |
| Accelerated 500-move script ending in M400, with extended history | 238,433 / 238,433 | 0.50 s | 0.83 s | 21.15 MB |

The paced measurement used a temporary copy of Klippy with real-time
waiting enabled in the toolhead and motion queue and a monotonic clock
for file output. The 500-move stress run had about eight minutes of
scheduled motion. It used the regular acceleration of file-output mode
and extended Klippy's history retention from 30 seconds to one hour in
the temporary copy. With default retention, the same accelerated script
delivered only the last 15,250 of 238,433 steps through the API. Klippy
had expired the earlier history before its first periodic API report.
That run failed parity. Repeating it with the history guard observed
476.62 seconds of Klippy clock advancement and faulted the session
before sending any simulator motion.

These tests cover Klippy API traffic and the
binary MCU command stream produced by Klippy. MCU execution on hardware,
consecutive script boundaries and world resets during live playback
remain outside this comparison.

On Node 24.14.1, the median of seven replays of each saved API input gave
the following local processing costs. They exclude capture time,
WebSocket transfer, browser enqueueing and physics execution. JSON parse
was measured on Node. Heap deltas are heap occupancy observed after the
operation, so transient peaks and GC timing can differ.

| Clip | Buffered API heap | Bucket build | JSON encode / parse | Combined heap after parse |
| --- | ---: | ---: | ---: | ---: |
| Two moves | 0.009 MB | 0.68 ms | 0.30 / 0.23 ms | 1.26 MB |
| Paced 40 moves | 0.38 MB | 14.5 ms | 7.4 / 4.6 ms | 24.9 MB |
| Accelerated 500 moves | 1.56 MB | 215 ms | 73 / 55 ms | 133 MB |

Buffering delays the first simulator input until the script replies and
tail collection finishes. The compressed API batches took relatively
little heap. The physics bucket maps, command objects and JSON copies
dominated the long-run cost. The stress replay built about 1.1 million
physics buckets per second and processed about 0.70 million per second
including JSON encode and parse. The terminal and Autocal bridge default
to a 15-second request timeout and extend it for `FORCE_MOVE` up to 25
seconds. The bridge measures Klippy's motion clock around each command
and rejects a window of 25 seconds or more, even when a script returns
quickly in wall time. It also rejects detected gaps in consecutive
stepper batches. The paced test used a 120-second request timeout before
these guards were added.
