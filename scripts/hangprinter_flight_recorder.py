#!/usr/bin/env python3
"""Record hp-sim-3d timesteps in Rerun, with a live viewer and durable RRD files."""

import argparse
import asyncio
from contextlib import suppress
from datetime import datetime, timezone
import json
from pathlib import Path
import signal
import sys
import time as wall_clock
import subprocess
import uuid
from urllib.parse import urlencode

import numpy as np
import rerun as rr
import rerun.blueprint as rrb
from websockets.asyncio.server import serve
from websockets.exceptions import ConnectionClosed

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/python'))
from hp_sim5_research.columnar_recording import ColumnarRecording


def blueprint(extended=False):
    metrics = [
        rrb.TimeSeriesView(origin="/line_lengths", name="Line lengths (m)"),
        rrb.TimeSeriesView(origin="/line_errors", name="Length error / stretch (m)"),
        rrb.TimeSeriesView(origin="/cable_forces", name="Cable forces (N)"),
    ]
    details = rrb.Vertical(*metrics)
    if extended:
        details = rrb.Vertical(
            rrb.TextLogView(origin="/autocal", name="Autocal events"),
            rrb.Tabs(rrb.TimeSeriesView(origin="/clocks", name="Simulation clocks (s)"), *metrics),
        )
    return rrb.Blueprint(
        rrb.Horizontal(rrb.Spatial3DView(origin="/world", name="Hangprinter"), details, column_shares=[2, 1]),
        rrb.TimePanel(timeline="wall_time" if extended else "sim_time", play_state=rrb.components.PlayState.Following),
    )


def rgb(color):
    value = color.lstrip("#")
    if len(value) == 3:
        value = "".join(char * 2 for char in value)
    return [int(value[index:index + 2], 16) for index in (0, 2, 4)]


def event_body(event):
    payload = event.get("payload", {})
    kind = event.get("kind", "event")
    if kind == "text_log":
        return payload["text"]
    if kind == "artifact":
        return f"artifact: {payload['path']} ({len(payload['content'])} characters)"
    if kind == "gcode_send":
        return f"gcode_send: {payload.get('line', '')} ({payload.get('source')})"
    if kind == "gcode_reply":
        return f"gcode_reply: {(payload.get('result') or {}).get('reply', '')}"
    if event["source"] in ("browser", "headless"):
        return f"{kind}: {payload.get('type', '')}"
    return kind


def event_indexes(rows):
    # Live columnar writes have no implicit timelines. Events remain on source
    # wall time and receipt order; never inherit the last physics sim_time.
    return [rr.TimeColumn("wall_time", timestamp=np.asarray([row[0] for row in rows], dtype="datetime64[ms]")),
            rr.TimeColumn("event_order", sequence=[row[1] for row in rows])]


class FlightRecording:
    def __init__(self, output_dir, viewer_sink, sample, force_scale, extended=False):
        self.extended = extended
        self.event_count = 0
        self.physics_samples = 0
        self.key = (sample["session"], sample["generation"])
        self.force_scale = force_scale
        self.paths = set()
        self.styles = {}
        self.poses = {}
        self.clock_context = None
        self.last_step = None
        self.last_time = None
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
        self.path = output_dir / f"hangprinter-{stamp}-{uuid.uuid4().hex[:8]}.rrd"
        source = sample.get("source", "browser")
        self.manifest = {"backend": f"{source}-js", f"{source}_session": sample["session"],
                         "scene_generation": sample["generation"], "recording_id": uuid.uuid4().hex,
                         "rrd": str(self.path.resolve()), "status": "recording", "start_step": sample["step"]}
        self.stream = rr.RecordingStream("hp-sim5 Hangprinter flight recorder", recording_id=self.manifest["recording_id"])
        self.columns = ColumnarRecording(self.stream)
        self.write_manifest()
        sinks = [rr.FileSink(self.path)]
        if viewer_sink is not None:
            sinks.append(viewer_sink)
        self.stream.set_sinks(*sinks, default_blueprint=blueprint(extended))
        self.stream.log("world", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        self.stream.log(
            "recording_info",
            rr.TextDocument(
                "Lengths are in metres, forces in newtons, quaternions in XYZW order.\n"
                "actual = paid-out rest length, including intermediate guide wraps.\n"
                "commanded = paid-out length predicted from motor targets and the solver winding model.\n"
                "geometric = straight attachment spans plus guide wraps.\n"
                "error = actual - commanded; stretch = geometric - actual (negative indicates slack).\n"
                "Cable force includes force transferred through guides; arrows show force on endpoint A.\n"
                f"Force arrows use {force_scale:g} metres per newton.\n"
                "Torque-controlled cables have no commanded-length series.\n"
                + ("Shared reference: physics sessions and generations are recorded with samples."
                 if extended else f"Browser session: {sample['session']}; scene generation: {sample['generation']}.")
            ),
            static=True,
        )
        if extended:
            self.manifest.pop(f"{source}_session")
            self.manifest.update(format_version=1, extended_reference=True, autocal_complete=False,
                                 backend="extended-reference", scene_generation=None, rejected_messages=[])
            root = Path(__file__).resolve().parents[1]
            for label, command in (("revision", ["git", "rev-parse", "HEAD"]),
                                   ("working_diff", ["git", "diff", "HEAD"]),
                                   ("untracked_files", ["git", "ls-files", "--others", "--exclude-standard"])):
                result = subprocess.run(command, cwd=root, capture_output=True, text=True, check=True)
                self.stream.log(f"provenance/{label}", rr.TextDocument(result.stdout), static=True)
                if label == "untracked_files":
                    for name in result.stdout.splitlines():
                        path = root / name
                        if path.suffix in (".py", ".js", ".mjs", ".g", ".usda"):
                            self.stream.log(f"provenance/untracked/{name}", rr.TextDocument(path.read_text()), static=True)
            self.stream.log("provenance/runtime", rr.TextDocument(
                json.dumps({"python": sys.version, "rerun": rr.__version__})), static=True)
        self.write_manifest()
        print(f"Recording: {self.path}", flush=True)

    def write_manifest(self):
        target = self.path.with_suffix('.json')
        temporary = target.with_suffix('.json.tmp')
        temporary.write_text(json.dumps(self.manifest, indent=2) + '\n')
        temporary.replace(target)

    def log_events(self, events):
        if not self.extended:
            raise ValueError("Events require --extended-reference")
        # Validate the complete batch before writing anything. Keep every logical
        # event row, but amortize SDK serialization and thread dispatch.
        groups, clocks = {}, {}
        received_ms = wall_clock.time_ns() // 1_000_000
        for offset, event in enumerate(events, 1):
            source = event["source"]
            if source not in ("python", "collector", "browser", "headless"):
                raise ValueError("Unknown event source")
            row = (int(event["wall_time_ms"]), self.event_count + offset,
                   event, event_body(event), json.dumps(event))
            groups.setdefault(source, []).append(row)
            if event.get("sim_time_s") is not None:
                if not isinstance(event.get("sim_time_source"), str):
                    raise ValueError("Clocked events require sim_time_source")
                clocks.setdefault(source, []).append(row)
        for source, rows in groups.items():
            self.stream.send_columns(f"autocal/{source}", indexes=event_indexes(rows), columns=[
                *rr.TextLog.columns(text=[row[3] for row in rows]),
                *rr.AnyValues.columns(event_json=[row[4] for row in rows],
                                      received_wall_time_ms=[received_ms] * len(rows)),
            ], strict=True)
        for source, rows in clocks.items():
            path = f"clocks/{source}/research_clock" if source in ("browser", "headless") else f"clocks/{source}"
            context = {"sim_time_source": [row[2]["sim_time_source"] for row in rows]}
            self.stream.send_columns(path, indexes=event_indexes(rows), columns=[
                *rr.Scalars.columns(scalars=[row[2]["sim_time_s"] for row in rows]),
                *rr.AnyValues.columns(**context),
            ], strict=True)
            # Keep the scalar rows in source order even at equal wall timestamps.
            # Write optional observations separately instead of clearing missing
            # values or regrouping the scalars by metadata presence.
            observed = [row for row in rows if row[2].get("sim_time_observed_wall_ms") is not None]
            if observed:
                self.stream.send_columns(path, indexes=event_indexes(observed), columns=rr.AnyValues.columns(
                    sim_time_observed_wall_ms=[row[2]["sim_time_observed_wall_ms"] for row in observed]), strict=True)
        self.event_count += len(events)
        for event in events:
            if event["source"] == "python" and event.get("kind") == "run_start":
                self.manifest["autocal_complete"] = False
            if event["source"] == "python" and event.get("kind") == "run_complete" and event.get("payload", {}).get("returncode") == 0:
                self.manifest["autocal_complete"] = True

    def log_sample(self, sample):
        source = sample.get("source", "browser")
        if source not in ("browser", "headless"):
            raise ValueError("Unknown physics source")
        if self.extended and self.key != (sample["session"], sample["generation"]):
            self.columns.flush()
            self.key = (sample["session"], sample["generation"])
            self.last_step = self.last_time = None
            for path in self.paths:
                self.stream.reset_time()
                self.stream.set_time("wall_time", timestamp=np.datetime64(int(sample["wall_time_ms"]), "ms"))
                self.stream.log(path, rr.Clear(recursive=True))
            self.paths.clear()
            self.styles.clear()
            self.poses.clear()
            self.clock_context = None
        step, time = sample["step"], sample["time"]
        stride = sample.get("sample_stride", 1)
        if not isinstance(stride, int) or stride < 1:
            raise ValueError("Invalid physics sample stride")
        if self.last_step is not None and step != self.last_step + stride:
            raise ValueError(f"Nonconsecutive timestep: expected {self.last_step + stride}, received {step}")
        if self.last_time is not None and not np.isclose(time - self.last_time, sample["dt"] * stride, rtol=1e-8, atol=1e-10):
            raise ValueError("Simulation clock did not advance by dt")
        self.stream.reset_time()
        wall_time = np.datetime64(int(sample.get("wall_time_ms", wall_clock.time_ns() // 1_000_000)), "ms")
        self.stream.set_time("wall_time", timestamp=wall_time)
        self.stream.set_time("scene_generation", sequence=sample["generation"])
        self.stream.set_time("sim_step", sequence=step)
        self.stream.set_time("sim_time", duration=time)
        self.columns.begin(wall_time=('timestamp', wall_time),
                           scene_generation=('sequence', sample["generation"]), sim_step=('sequence', step),
                           sim_time=('duration', time))
        context = (sample["session"], sample.get("speed_scale", 1),
                   f"{source}.Date.now" if "wall_time_ms" in sample else "recorder.receive",
                   stride, sample.get("geometry_detail", "full"))
        context_values = []
        if context != self.clock_context:
            context_values = [rr.AnyValues(sim_time_source=f"{source}.flightRecorder", session=context[0],
                                          speed_scale=context[1], wall_time_source=context[2],
                                          sample_stride=context[3], geometry_detail=context[4])]
            self.clock_context = context
        if context_values:
            self.stream.log(f"clocks/{source}/flight_recorder", *context_values)
        self.columns.append(f"clocks/{source}/flight_recorder", rr.Scalars, scalars=[time])
        research_clock = sample.get("research_clock")
        if research_clock is not None:
            self.columns.append(f"clocks/{source}/research_clock", rr.Scalars, scalars=[research_clock["time"]])
            if self.last_step is None:
                self.stream.log(f"clocks/{source}/research_clock", rr.AnyValues(
                    sim_time_source=f"{source}.researchClock",
                    observation_phase="world.update before runner advances researchClock"))
        current_paths = set()

        def log(path, *archetypes):
            current_paths.add(path)
            self.stream.log(path, *archetypes, strict=True)

        def columns(path, archetype, **fields):
            current_paths.add(path)
            self.columns.append(path, archetype, **fields)

        def series(path, names, values, colors=None):
            if self.styles.get(path) != names:
                log(path, rr.SeriesLines(names=names, colors=colors))
                self.styles[path] = names
            columns(path, rr.Scalars, scalars=values)

        for tool in sample.get("tools", []):
            machine = tool["machine"]
            root = f"world/machines/{machine}"
            columns(f"{root}/tool_points/tip", rr.Points3D, positions=[tool["tip"]],
                    colors=[[255, 180, 40]], radii=[.003])
            path = f"{root}/extrusions/deposits"
            deposits = tool["deposits"]
            if deposits:
                columns(path, rr.Points3D, positions=deposits,
                        colors=[[200, 80, 30]] * len(deposits), radii=[.001] * len(deposits))
            elif path in self.paths:
                current_paths.add(path)
            if "forces" in tool:
                series(f"contact/{machine}", ["Bed (N)", "Material (N)"], tool["forces"])

        for frame in sample["frames"]:
            path = frame["path"]
            if path not in self.paths:
                kind = frame["kind"]
                color = {"anchor": [180, 180, 180], "effector": [255, 130, 40]}.get(kind, [90, 180, 230])
                log(
                    path,
                    rr.Points3D([[0, 0, 0]], colors=color, radii=0.02 if kind == "anchor" else 0.008),
                    rr.TransformAxes3D(0.15 if kind == "effector" else 0.025),
                )
            pose = (tuple(frame["position"]), tuple(frame["quaternion"]))
            current_paths.add(path)
            if self.poses.get(path) != pose:
                columns(path, rr.Transform3D, translation=[frame["position"]], quaternion=[frame["quaternion"]])
                self.poses[path] = pose

        for cable in sample["cables"]:
            key = f"{cable['machine']}/{cable['name']}"
            visual = f"world/machines/{cable['machine']}/cables/{cable['name']}"
            segments = cable["segments"]
            color = rgb(cable["color"])
            if segments:
                columns(f"{visual}/segments", rr.LineStrips3D,
                        strips=[segment["points"] for segment in segments],
                        colors=[color] * len(segments), radii=[-1.5] * len(segments))
                columns(f"{visual}/forces", rr.Arrows3D,
                        origins=[segment["origin"] for segment in segments],
                        vectors=(np.asarray([segment["force_vector_n"] for segment in segments]) * self.force_scale).tolist(),
                        colors=[[255, 90, 90]] * len(segments), radii=[.002] * len(segments))
            if cable["wraps"]:
                columns(f"{visual}/wraps", rr.LineStrips3D, strips=cable["wraps"],
                        colors=[color] * len(cable["wraps"]), radii=[-1.5] * len(cable["wraps"]))

            lengths = cable["lengths"]
            length_names = [name for name in ("commanded", "actual", "geometric") if lengths[name] is not None]
            palette = {"commanded": [255, 180, 40], "actual": [70, 180, 255], "geometric": [100, 220, 130]}
            series(
                f"line_lengths/{key}", [f"{key}: {name}" for name in length_names],
                [lengths[name] for name in length_names], [palette[name] for name in length_names],
            )
            error_names = [name for name in ("error", "stretch") if lengths[name] is not None]
            series(f"line_errors/{key}", [f"{key}: {name}" for name in error_names], [lengths[name] for name in error_names])
            if segments:
                series(
                    f"cable_forces/{key}", [f"{key}: {segment['name']}" for segment in segments],
                    [segment["force_n"] for segment in segments],
                )

        # Merging/splitting segments and removing machines must remove old geometry at this time.
        if self.paths - current_paths:
            self.columns.flush()
        for path in self.paths - current_paths:
            self.stream.log(path, rr.Clear(recursive=True))
            self.styles.pop(path, None)
            self.poses.pop(path, None)
        self.paths = current_paths
        self.columns.end()
        self.last_step, self.last_time = step, time
        self.physics_samples += 1
        self.manifest.update(backend=f"{source}-js", sample_stride=stride, geometry_detail=sample.get("geometry_detail", "full"))
        if self.extended:
            segments = self.manifest.setdefault(f"{source}_segments", [])
            if not segments or (segments[-1]["session"], segments[-1]["generation"]) != self.key:
                segments.append(dict(session=sample["session"], generation=sample["generation"],
                                     start_step=step, start_time_s=time, start_wall_time_ms=sample["wall_time_ms"]))
            segments[-1].update(end_step=step, end_time_s=time, end_wall_time_ms=sample["wall_time_ms"])
            self.manifest.update({f"{source}_session": sample["session"], "scene_generation": sample["generation"]})

    def close(self):
        self.columns.flush()
        self.manifest.update(status="finalized", end_step=self.last_step, end_time_s=self.last_time,
                             physics_samples=self.physics_samples, event_count=self.event_count)
        self.stream.log("provenance/manifest", rr.TextDocument(json.dumps(self.manifest, indent=2)), static=True)
        try:
            self.stream.flush(timeout_sec=30)
        except RuntimeError as error:
            self.manifest["status"] = "flush_failed"
            print(f"Recorder flush: {error}", flush=True)
        finally:
            self.stream.disconnect()
        self.write_manifest()
        print(f"Recording {self.manifest['status']}: {self.path} (last timestep {self.last_step})", flush=True)


async def run(args):
    output_dir = args.output.resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    viewer_sink = None
    viewer_server = None
    if args.viewer_endpoint:
        viewer_sink = rr.GrpcSink(args.viewer_endpoint.replace('http://', 'rerun+http://') + '/proxy')
    elif not args.no_viewer:
        viewer_uri = f"rerun+http://127.0.0.1:{args.grpc_port}/proxy"
        # Keep the server alive across recordings. A GrpcServerSink configuration
        # on each recording would start a separate listener on the same port.
        viewer_server = rr.RecordingStream("hp-sim5 flight recorder server", send_properties=False)
        viewer_server.set_sinks(rr.GrpcServerSink(bind_ip="127.0.0.1", port=args.grpc_port))
        viewer_sink = rr.GrpcSink(viewer_uri)
        rr.serve_web_viewer(
            web_port=args.web_port, open_browser=False,
            connect_to=viewer_uri,
        )
        print(f"Rerun viewer: http://localhost:{args.web_port}/?{urlencode({'url': viewer_uri})}", flush=True)

    extended_recording = None
    if args.extended_reference:
        extended_recording = FlightRecording(output_dir, viewer_sink,
            {"session": "extended-reference", "generation": 0, "step": 0}, args.force_scale, extended=True)

    writer_lock = asyncio.Lock()
    async def write(function, *values):
        # SDK serialization is CPU-heavy; keep it off the WebSocket event loop.
        async with writer_lock:
            return await asyncio.to_thread(function, *values)

    active_physics = None
    live_recordings = {extended_recording} if extended_recording is not None else set()

    async def receive(socket):
        nonlocal active_physics
        recording = None
        configured = False
        try:
            async for message in socket:
                sample = json.loads(message)
                if sample.get("version") != 1:
                    raise ValueError("Unsupported flight recorder protocol version")
                if sample.get("type") == "event_source":
                    if extended_recording is None or sample.get("source") not in ("browser", "headless"):
                        raise ValueError("Event sources require an extended browser/headless recording")
                    if active_physics is not None and active_physics is not socket:
                        raise ValueError("Extended reference already has an active physics source")
                    active_physics = socket
                    extended_recording.manifest.update(backend=f'{sample["source"]}-js', recording_mode='events')
                    await socket.send(json.dumps({"type": "ack"}))
                    continue
                if sample.get("type") in ("autocal_event", "autocal_event_batch"):
                    if extended_recording is None:
                        raise ValueError("Events require --extended-reference")
                    batched = sample["type"] == "autocal_event_batch"
                    events = sample.get("events") if batched else [sample]
                    if not isinstance(events, list) or not 1 <= len(events) <= 256:
                        raise ValueError("Event batch must contain 1 to 256 events")
                    if any(not isinstance(event, dict) or event.get("version") != 1
                           or event.get("type") != "autocal_event" for event in events):
                        raise ValueError("Invalid event envelope")
                    # Startup metadata may precede the physics recorder connection.
                    if active_physics is None and any(event.get("kind") == "gcode_send" for event in events):
                        raise ValueError("Connect the physics recorder before starting autocal")
                    await write(extended_recording.log_events, events)
                    await socket.send(json.dumps({"type": "event_ack", **({"count": len(events)} if batched else {})}))
                    continue
                if extended_recording is not None:
                    if active_physics is not None and active_physics is not socket:
                        raise ValueError("Extended reference already has an active physics source")
                    active_physics = socket
                    if "wall_time_ms" not in sample:
                        raise ValueError("Extended recording requires source wall_time_ms")
                    if not configured:
                        await socket.send(json.dumps({"type": "recording_config", "sample_stride": args.sample_stride,
                                                      "geometry_detail": args.geometry_detail}))
                        configured = True
                    await write(extended_recording.log_sample, sample)
                    await socket.send(json.dumps({"type": "ack", "step": sample["step"]}))
                    continue
                key = (sample["session"], sample["generation"])
                if recording is None or recording.key != key:
                    if recording is not None:
                        live_recordings.discard(recording)
                        await write(recording.close)
                    recording = FlightRecording(output_dir, viewer_sink, sample, args.force_scale)
                    live_recordings.add(recording)
                if not configured:
                    await socket.send(json.dumps({"type": "recording_config", "sample_stride": args.sample_stride,
                                                  "geometry_detail": args.geometry_detail}))
                    configured = True
                await write(recording.log_sample, sample)
                # Acknowledge only after logging: the browser bounds its queue and waits here.
                await socket.send(json.dumps({"type": "ack", "step": sample["step"]}))
        except ConnectionClosed as error:
            if error.code not in (1000, 1001):
                print(f"Recorder transport closed: {error}", flush=True)
        except (ValueError, KeyError, TypeError, RuntimeError) as error:
            if extended_recording is not None:
                extended_recording.manifest["rejected_messages"].append(str(error))
                extended_recording.write_manifest()
            print(f"Recorder rejected a sample: {error}", flush=True)
            await socket.close(code=1008, reason=str(error)[:100])
        finally:
            if active_physics is socket:
                active_physics = None
            if recording is not None:
                live_recordings.discard(recording)
                await write(recording.close)

    stop = asyncio.Event()
    async def flush_live():
        while True:
            await asyncio.sleep(1.)
            for recording in tuple(live_recordings):
                await write(recording.columns.flush)

    # A stopped/paused source must still deliver its last partial batch.
    live_flush = asyncio.create_task(flush_live()) if viewer_sink is not None else None
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, stop.set)
    try:
        # Extended sources have explicit acknowledgement watchdogs. Receive
        # backpressure can otherwise leave a healthy pong behind telemetry data.
        async with serve(receive, "127.0.0.1", args.port, max_size=None if args.extended_reference else 16 * 1024 * 1024,
                         compression=None, ping_interval=None if args.extended_reference else 20):
            print(f"Flight recorder: ws://127.0.0.1:{args.port}", flush=True)
            print("Connect the simulator recorder, then start collection or playback. Ctrl-C stops recording.", flush=True)
            await stop.wait()
            # Let browser physics stop producing samples and drain acknowledgements
            # while the server is still accepting its final batches.
            physics_socket = active_physics
            if physics_socket is not None:
                try:
                    await physics_socket.send(json.dumps({"type": "recording_stop"}))
                    await asyncio.wait_for(physics_socket.wait_closed(), timeout=15)
                except ConnectionClosed:
                    pass
                except asyncio.TimeoutError:
                    if extended_recording is not None:
                        extended_recording.manifest["rejected_messages"].append("Physics source did not drain before recorder shutdown")
    finally:
        if live_flush is not None:
            live_flush.cancel()
            with suppress(asyncio.CancelledError):
                await live_flush
        if extended_recording is not None:
            extended_recording.close()
        if viewer_server is not None:
            viewer_server.disconnect()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--extended-reference", action="store_true", help="One wall-clock RRD for browser or headless physics and autocal events; stop after autocal exits")
    parser.add_argument("--sample-stride", type=int, help="Record every N physics steps (extended default: 10, ordinary: 1); control events are never sampled")
    parser.add_argument("--geometry-detail", choices=["compact", "full"], help="Compact endpoints or full sag/guide geometry (extended default: compact)")
    parser.add_argument("--output", type=Path, default=Path("output/rerun"), help="Directory for per-scene RRD recordings")
    parser.add_argument("--port", type=int, default=9877, help="Browser telemetry WebSocket port")
    parser.add_argument("--web-port", type=int, default=9090, help="Rerun web viewer port")
    parser.add_argument("--grpc-port", type=int, default=9876, help="Rerun gRPC port")
    parser.add_argument("--force-scale", type=float, default=0.01, help="3D force arrow length in metres per newton")
    parser.add_argument("--viewer-endpoint", help="Use an existing supervisor-owned native Viewer")
    parser.add_argument("--no-viewer", action="store_true", help="Do not start a separate Viewer; retain disk and any supplied Viewer endpoint")
    args = parser.parse_args()
    if args.sample_stride is None: args.sample_stride = 10 if args.extended_reference else 1
    if args.sample_stride < 1: parser.error("--sample-stride must be positive")
    if args.geometry_detail is None: args.geometry_detail = "compact" if args.extended_reference else "full"
    try:
        asyncio.run(run(args))
    except (OSError, RuntimeError) as error:
        parser.exit(1, f"Flight recorder: {error}\n")


if __name__ == "__main__":
    main()
