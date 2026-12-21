"""One fixed-clock native HP5r take. See RECORDING.md for the entity map."""

from pathlib import Path
import hashlib
import json
import subprocess
import tempfile
import uuid

import numpy as np
import rerun as rr
from rerun.chunk import RrdReader

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
WORLD = "world/machines/default/"
POINT = WORLD + "tool_points/tip"
FEED = "extrusion_lengths/default"
FORMAT = "hp5r-film-v1"


def sha(path):
    with Path(path).open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def body_key(obj):
    root = WORLD + "bodies/"
    if obj["parent"]:
        root += obj["parent"] + "/members/"
    return root + obj["name"]


def native_buffer(folder):
    """Interpret one transfer from the JS adapter, with no interpolation."""
    meta = json.loads((folder / "scene.json").read_text())
    steps = 1 + sum(meta[k] for k in ("pre", "post", "count"))
    matrix = np.memmap(folder / "native.f64", "<f8", mode="r").reshape(steps, -1)
    i = 0

    def columns(n):
        nonlocal i
        i += n
        return matrix[:, i - n : i]

    data = {POINT: columns(3), FEED: columns(1)}
    for obj in meta["bodies"]:
        data[body_key(obj)] = columns(7)
    for name in meta["encoders"]:
        data[f"encoders/default/{name}/angle_rad"] = columns(1)
    for name in meta["motors"]:
        for field in ("commanded_angle", "missed_steps"):
            data[f"motors/default/{name}/{field}"] = columns(1)
    for route in meta["paths"]:
        name = route["name"]
        n = len(route["joints"])
        spans = columns(n * 8).reshape(steps, n, 8)
        data[WORLD + f"cables/{name}/segments"] = spans[:, :, :6].reshape(steps, n, 2, 3)
        data[f"material/default/{name}/rest_m"] = spans[:, :, 6]
        data[f"cable_forces/default/{name}"] = spans[:, :, 7]
        data[f"material/default/{name}/stored_m"] = columns(n + 1)
    if i != matrix.shape[1] or not np.isfinite(matrix).all():
        raise ValueError("Malformed native state")
    return meta, data


def write_recording(meta, data, target):
    """Stream native arrays to Rerun in bounded, columnar batches."""
    run_id = uuid.uuid4().hex
    meta = dict(meta, schema=FORMAT, recording_id=run_id)
    stream = rr.RecordingStream("hp5r_film", recording_id=run_id)
    stream.set_sinks(rr.FileSink(target))
    try:
        stream.log("world", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        stream.log("source", rr.TextDocument(json.dumps(meta)), static=True)
        count = len(data[POINT])
        for offset in range(0, count, 4000):
            s = slice(offset, min(offset + 4000, count))
            steps = np.arange(s.start, s.stop)
            ix = [
                rr.TimeColumn("sim_step", sequence=steps),
                rr.TimeColumn("sim_time", duration=steps * meta["dt"]),
            ]
            for key, values in data.items():
                x = values[s]
                if key == POINT:
                    batch = rr.Points3D.columns(positions=x.astype("f"))
                elif key.startswith(WORLD + "bodies/"):
                    batch = rr.Transform3D.columns(
                        translation=x[:, :3].astype("f"), quaternion=x[:, 3:].astype("f")
                    )
                elif key.endswith("/segments"):
                    batch = rr.LineStrips3D.columns(
                        strips=x.reshape(-1, 2, 3).astype("f")
                    ).partition(np.full(len(x), x.shape[1]))
                else:
                    batch = rr.Scalars.columns(scalars=x.reshape(-1)).partition(
                        np.full(len(x), x.shape[1])
                    )
                stream.send_columns(key, indexes=ix, columns=batch)
    finally:
        stream.flush()
        stream.disconnect()


def native_shapes(meta):
    """Expected per-step shape of every observation declared by the rig."""
    shapes = {POINT: (3,), FEED: (1,)}
    for obj in meta.get("bodies", []):
        shapes[body_key(obj)] = (7,)
    for name in meta.get("encoders", []):
        shapes[f"encoders/default/{name}/angle_rad"] = (1,)
    for name in meta.get("motors", []):
        for field in ("commanded_angle", "missed_steps"):
            shapes[f"motors/default/{name}/{field}"] = (1,)
    for route in meta.get("paths", []):
        name = route["name"]
        n = len(route["joints"])
        shapes[WORLD + f"cables/{name}/segments"] = (n, 2, 3)
        shapes[f"material/default/{name}/rest_m"] = (n,)
        shapes[f"cable_forces/default/{name}"] = (n,)
        shapes[f"material/default/{name}/stored_m"] = (n + 1,)
    return shapes


def read_recording(path):
    """Require one unbroken, common solver clock on all exported channels."""
    reader = RrdReader(path)
    stores = list(reader.recordings())
    if len(stores) != 1:
        raise ValueError("Select a single HP5r take")
    series = {}
    meta = None
    for chunk in reader.stream(store=stores[0]):
        name = str(chunk.entity_path).lstrip("/")
        batch = chunk.to_record_batch()
        if name == "source":
            meta = json.loads(batch.column("TextDocument:text")[0][0].as_py())
            continue
        if "sim_step" not in batch.column_names:
            continue
        parts = []
        for field in (
            "Points3D:positions",
            "LineStrips3D:strips",
            "Transform3D:translation",
            "Transform3D:quaternion",
            "Scalars:scalars",
        ):
            if field not in batch.column_names:
                continue
            v = batch.column(field)
            sizes = v.value_lengths().to_numpy()
            if v.null_count or not np.all(sizes == sizes[0]):
                raise ValueError(f"Varying or missing per-step observations at {name}")
            if field == "LineStrips3D:strips" and not np.all(
                v.flatten().value_lengths().to_numpy() == 2
            ):
                raise ValueError("Need the two actual contact points per free span")
            while hasattr(v, "flatten"):
                v = v.flatten()
            parts.append(v.to_numpy().reshape(batch.num_rows, -1))
        if not parts:
            continue
        series.setdefault(name, []).append(
            (
                batch.column("sim_step").to_numpy(),
                batch.column("sim_time").to_numpy().astype("i8"),
                np.column_stack(parts),
            )
        )
    if not meta or meta.get("schema") != FORMAT or meta["recording_id"] != stores[0].recording_id:
        raise ValueError("Requires a film take with native per-span material channels")
    if not np.isfinite(meta["dt"]) or meta["dt"] <= 0:
        raise ValueError("Invalid native step interval")
    required = native_shapes(meta)
    missing = required.keys() - series.keys()
    if missing:
        raise ValueError("Missing recording channels " + ", ".join(sorted(missing)))
    steps = np.arange(meta["pre"] + meta["count"] + meta["post"] + 1)
    t = np.rint(steps * meta["dt"] * 1e9).astype("i8")
    data = {}
    for key in list(series):
        k, ns, values = (np.concatenate(v) for v in zip(*series.pop(key)))
        idx = np.argsort(k)
        if not np.array_equal(k[idx], steps) or (np.abs(t - ns[idx]) > 1).any():
            raise ValueError("Missing, duplicate or unaligned samples at " + key)
        if not np.isfinite(values).all():
            raise ValueError("Non-finite samples at " + key)
        if key.endswith("/segments"):
            values = values.reshape(len(t), -1, 2, 3)
        if key in required and values.shape[1:] != required[key]:
            raise ValueError(f"Unexpected channel width at {key}")
        data[key] = values[idx]
    return meta, data


def capture(scene, config, gcode, can, target):
    """Record the simulator in isolation, then verify every recorded field."""
    inputs = dict(
        scene=scene,
        controller=config,
        job=gcode,
        can=can,
        firmware=ROOT / "RRF/build/rrf_simulator",
        adapter=HERE / "capture.mjs",
    )
    target = Path(target)
    with tempfile.TemporaryDirectory(dir=target.parent) as temp:
        dest = Path(temp)
        subprocess.run(["node", HERE / "capture.mjs", scene, config, can, dest], check=True)
        meta, raw = native_buffer(dest)
        meta["hashes"] = {k: sha(v) for k, v in inputs.items()}
        meta["revision"] = subprocess.check_output(
            ["git", "rev-parse", "HEAD"], cwd=ROOT, text=True
        ).strip()
        stage = dest / "film.rrd"
        write_recording(meta, raw, stage)
        actual, check = read_recording(stage)
        if check.keys() != raw.keys() or actual["hashes"] != meta["hashes"]:
            raise ValueError("Incomplete recording")
        for name, array in raw.items():
            if not np.array_equal(array.astype(check[name].dtype), check[name]):
                raise ValueError("Recording mismatch at " + name)
        stage.replace(target)
        print(f"Checked {len(raw)} streams at all {len(raw[POINT])} native steps", flush=True)
