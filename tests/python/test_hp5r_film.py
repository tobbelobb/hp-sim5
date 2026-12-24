"""Small repeatable fixtures for HP5r record, cut, bend and sound."""

import math

import numpy as np
from pxr import Usd
import pytest
from scipy.spatial.transform import Rotation

from scripts.video.hp5r import drives, machine, motion, recording
from scripts.video.hp5r.sag import String, bend, transverse


def fixture(steps=900):
    ends = np.zeros((steps, 5, 2, 3))
    ends[..., 1, 0] = [2.0, 2.0, 2.0, 2.0, 0.08]
    rest = np.broadcast_to([2.0, 2.0, 2.0, 2.003, 0.08], (steps, 5))
    tension = np.broadcast_to([18.0, 4.0, 0.0, 0.0, 1.0], rest.shape)
    return ends, rest, tension


def test_gravity_taut_rigid_and_shallow_slack():
    ends, rest, force = fixture()
    mode = transverse(ends, rest, force, 20000, 0.002)
    drop = -mode[-1, :, 2]
    assert 0 < drop[0] < drop[1] < drop[2] < drop[3]
    assert drop[4] == 0.0
    # First-mode equilibrium under uniform gravity. On a slack cord the
    # curved arc must take up the 3 mm of excess before carrying weight.
    assert drop[0] == pytest.approx(4 * String.gravity * 0.00062 * 4 / (math.pi**3 * 18), rel=0.001)
    assert math.pi**2 * drop[3] ** 2 / (4 * 2) > 0.003
    lines = bend(ends[-1], mode[-1])
    np.testing.assert_array_equal(lines[:, [0, -1]], ends[-1])
    np.testing.assert_allclose(lines[:, 12] - ends[-1].mean(axis=1), mode[-1])


def test_transverse_response_remembers_impulse_and_decays():
    ends, rest, force = fixture()
    t = np.arange(len(ends)) * 0.002
    ends[:, 1, 1, 1] = 0.003 * np.exp(-(((t - 0.8) / 0.018) ** 2))
    mode = transverse(ends, rest, force, 20000, 0.002, String(gravity=0))
    y = mode[:, 1, 1]
    assert np.min(y[418:485]) < -1e-6 and np.max(y[418:485]) > 1e-6
    assert np.max(abs(y[-100:])) < 1e-8
    # Axial drift must not accumulate on the tilted span.
    axis = ends[:, 1, 1] - ends[:, 1, 0]
    np.testing.assert_allclose((axis * mode[:, 1]).sum(1), 0, atol=1.0e-14)
    assert np.all(mode[:, 2] == 0)


def test_refuse_deep_slack_bad_clock_or_invalid_forces():
    ends, rest, force = fixture(8)
    with pytest.raises(ValueError, match="Deep slack"):
        transverse(ends, rest * 1.1, force, 20000, 0.002)
    for interval in [0, -0.002, 0.04, np.nan]:
        with pytest.raises(ValueError):
            transverse(ends, rest, force, 20000, interval)
    with pytest.raises(ValueError):
        transverse(ends, rest, -force, 20000, 0.002)


def test_through_travel_even_when_the_legs_change_equally():
    # A two-leg change of 100 mm pays out 200 mm off the drum and moves
    # 100 mm through the travelling eye. The tail stays at coordinate zero.
    rest = np.array([[1.0, 1.0], [1.1, 1.1], [1.0, 1.0]])
    stored = np.array([[4.0, 0.02, 0.0], [3.8, 0.02, 0.0], [4.0, 0.02, 0.0]])
    m = motion.material(rest, stored)
    np.testing.assert_allclose(m[:, 0, 0] + stored[:, 0], 6.02)
    np.testing.assert_allclose(m[:, 0, 1], [1.02, 1.12, 1.02])
    np.testing.assert_allclose(m[:, 0, 1] - m[:, 1, 0], 0.02)
    np.testing.assert_allclose(m[:, 1, 1], 0.0)
    with pytest.raises(ValueError):
        motion.material(rest, stored[:, :-1])


def test_sweep_preserves_cross_section_and_seam_when_reordered():
    ends, rest, force = fixture(25)
    mode = transverse(ends, rest, force, 20000, 0.002)
    path = bend(ends[:, 0], mode[:, 0])
    mesh = motion.sweep(path)
    np.testing.assert_allclose(mesh.mean(2), path, atol=3e-7)
    np.testing.assert_allclose(motion.norm(mesh - path[:, :, None]), motion.RADIUS, atol=2e-7)
    np.testing.assert_array_equal(mesh[[6, 0, 19]], motion.sweep(path[[6, 0, 19]]))


def test_wrap_orientation_and_pitch_check():
    r = 0.0065
    p = {"links": ["Spool", "Wheel", "Tie"], "clockwise": [False, False, False]}
    ends = np.array([[[[r, -1, 0], [r, 0, 0]], [[0, r, 0], [-1, r, 0]]]])
    stored = np.array([[4, math.pi * r / 2, 0]])
    pose = np.array([[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]])
    xyz, u, err = motion.wrap(p, 1, pose, ends, stored, r)
    np.testing.assert_allclose(motion.norm(xyz), r)
    np.testing.assert_allclose(xyz[0, -1], [0.0, r, 0.0])
    assert u[-1] == 1 and xyz.min() > -1e-12 and max(err) < 1e-12
    p["clockwise"][1] = True
    with pytest.raises(ValueError, match="Invalid wrap"):
        motion.wrap(p, 1, pose, ends, stored, r)


def test_spin_sign_and_whole_turns():
    a = np.r_[np.arange(0.0, 14.0, 0.1), np.arange(13.9, 5.0, -0.1)]
    q = Rotation.from_euler("z", a[:, None]).as_quat()
    q[1::2] *= -1
    track = np.column_stack((np.zeros((len(a), 3)), q))
    np.testing.assert_allclose(motion.spin(track), a, atol=1e-11)


def test_synthetic_drive_audio_keeps_process_pitch_and_cuts():
    rps = np.zeros((401, 5))
    rps[:190, 0] = 1.25
    rps[190:200, 0] = 20.0  # explicitly omitted from the edit
    rps[200:, 0] = -1.25
    t = np.r_[np.arange(20) * 7, 200 + np.arange(20) * 10]
    v = np.ones_like(rps)
    y, r = drives.synthesize(rps, v, t, [0, 20, 40])
    np.testing.assert_array_equal(r, rps[t])
    assert y.shape == (40 * (48000 // 25), 2)
    assert np.isfinite(y).all() and abs(y).max() > 0.0
    rps[190:200, 0] = 0
    z, _ = drives.synthesize(rps, v, t, [0, 20, 40])
    np.testing.assert_array_equal(y, z)
    off, _ = drives.synthesize(np.zeros_like(rps), v, t, [0, 20, 40])
    assert (off == 0).all()
    with pytest.raises(ValueError):
        drives.synthesize(rps, v, t[::-1], [0, 20, 40])


def test_native_recording_columns_and_clocks(tmp_path):
    p = tmp_path / "flight.rrd"
    # Cross the column-batch boundary to exercise chunk reassembly.
    count = 4003
    meta = dict(pre=0, count=count - 1, post=0, dt=0.002)
    rng = np.random.default_rng(7461)
    body = recording.WORLD + "bodies/Effector"
    segment = recording.WORLD + "cables/P/segments"
    values = {
        recording.POINT: rng.normal(size=(count, 3)),
        recording.FEED: np.zeros((count, 1)),
        body: np.tile([1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 1.0], (count, 1)),
        segment: rng.normal(size=(count, 2, 2, 3)),
        "material/default/P/rest_m": rng.uniform(size=(count, 2)),
    }
    recording.write_recording(meta, values, p)
    read, actual = recording.read_recording(p)
    assert read["schema"] == recording.FORMAT and actual.keys() == values.keys()
    for name, array in values.items():
        np.testing.assert_array_equal(actual[name], array.astype(actual[name].dtype))
    # A header advertising another sample must not silently truncate the take.
    recording.write_recording(dict(meta, count=count), values, p.with_name("bad.rrd"))
    with pytest.raises(ValueError, match="unaligned"):
        recording.read_recording(p.with_name("bad.rrd"))


def test_k6_profile_and_parallel_reeving_agree(tmp_path):
    machine.fixed_machine(tmp_path, reach=3.48, rail=0.45, tool=0.54, crown=5.67, mass=1.28)
    stage = Usd.Stage.Open(str(tmp_path / "machine.usda"))
    scene = stage.GetPrimAtPath("/World/HangprinterScene")

    def prop(name, attr):
        return scene.GetChild(name).GetAttribute(attr).Get()

    def p(name):
        return np.asarray(prop(name, "xformOp:translate"))

    config = (tmp_path / "config.g").read_text()
    assert "M669 K6" in config and "M666 W1.28" in config
    setting = next(s for s in config.splitlines() if s.startswith("M669 A"))
    anchors = {k[0]: np.fromstring(k[1:], sep=":") / 1000 for k in setting.split()[1:]}
    members = scene.GetChild("Effector").GetRelationship("rigidBody:members").GetTargets()
    assert sum(prop(key.name, "physics:mass") for key in members) == pytest.approx(1.28, abs=1e-6)
    for axis in "ABCD":
        for side in "LR":
            for end in ["top", "bottom"]:
                suffix = axis + side + "_" + end
                np.testing.assert_allclose(
                    p("Anchor" + suffix) - p("Pinhole" + suffix), anchors[axis], atol=1e-7
                )
    for group in range(4):
        path = scene.GetChild(f"CablePathI{group}")
        links = path.GetRelationship("cablePath:joints").GetTargets()
        assert len(links) == 12
        assert list(path.GetAttribute("cablePath:linkTypes").Get()).count("pinhole") == 7
        pts = []
        for letter in "ABCD":
            lower = f"PinholeI{group}_{letter}_bottom"
            upper = f"PinholeI{group}_{letter}_top" if letter != "D" else f"AttachI{group}"
            np.testing.assert_allclose(p(upper) - p(lower), anchors["I"], atol=1e-8)
            assert scene.GetChild(lower).GetPath() in members
            assert scene.GetChild(upper).GetPath() not in members
            pts.append(p(lower))
        np.testing.assert_allclose(motion.norm(np.diff(pts + [pts[0]], axis=0)), 0.013, atol=1e-9)
    with pytest.raises(ValueError):
        machine.fixed_machine(tmp_path, reach=1.0, rail=0.2, tool=0.1, crown=2.0)


def test_reject_incomplete_or_flattened_material_channels(tmp_path):
    p = tmp_path / "take.rrd"
    meta = dict(pre=0, count=2, post=0, dt=0.002, paths=[dict(name="AL", joints=["a", "b"])])
    values = {name: np.zeros((3, *size)) for name, size in recording.native_shapes(meta).items()}
    key = "material/default/AL/stored_m"
    del values[key]
    recording.write_recording(meta, values, p)
    with pytest.raises(ValueError, match="Missing recording channels"):
        recording.read_recording(p)
    # Material stored at links must include the drum as well as both joints.
    values[key] = np.ones((3, 2))
    recording.write_recording(meta, values, p)
    with pytest.raises(ValueError, match="Unexpected channel width"):
        recording.read_recording(p)


def test_zero_side_preload_does_not_inherit_the_default(tmp_path):
    machine.fixed_machine(tmp_path, reach=1.9, rail=-0.06, tool=0.22, crown=2.12, preload=0)
    stage = Usd.Stage.Open(str(tmp_path / "machine.usda"))
    scene = stage.GetPrimAtPath("/World/HangprinterScene")
    assert scene.GetChild("CablePathAL").GetAttribute("cablePath:initialTension").Get() == 0
    lift = scene.GetChild("CablePathI0").GetAttribute("cablePath:initialTension").Get()
    assert lift == pytest.approx(1.28 * 9.82 / 16)
    assert "M666 I0.000000:0.000000:0.000000:0.000000:" in (tmp_path / "config.g").read_text()


def test_makers_keeps_stub_and_exposure_order_across_cuts():
    from scripts.video.hp5r.makers import waypoints, sample_moves

    curve = np.array([[0, 0, 0], [1, 0, 0], [1, 0, 0], [1, 2, 0], [1, 3, 0]], float)
    xyz, u = waypoints(curve, np.array([0.125, 0.25, 0.75]))
    np.testing.assert_array_equal(xyz, [[0, 0, 0], [0.5, 0, 0], [1, 0, 0], [1, 2, 0]])
    np.testing.assert_allclose(u, [1 / 6, 1 / 3, 1])
    feed = np.r_[np.zeros(10), np.ones(120), np.zeros(100), np.ones(120)]
    items = [dict(ram_mm=120)] * 2
    indices, cuts, _ = sample_moves(feed, items, {"u0": u, "u1": u}, 2)
    assert cuts == [0, 6, 12]
    assert indices[[0, 5, 6, 11]].tolist() == [29, 129, 249, 349]
    custom = [dict(items[0], exposures=7), dict(items[1], exposures=4)]
    different, timeline, _ = sample_moves(feed, custom, {"u0": u, "u1": u}, 1)
    assert timeline == [0, 7, 11]
    assert different[[0, 6, 7, 10]].tolist() == [29, 129, 249, 349]
    with pytest.raises(ValueError, match="extrusion groups"):
        sample_moves(feed, items[:1], {"u0": u}, 1)


def test_makers_never_drives_from_animated_anchors(tmp_path):
    from scripts.video.hp5r.makers import plan

    base = np.zeros((3, 24, 3))
    base[:, :, 0] = 2
    base[1:, :, 2] = [0.8] * 24
    trace = np.array([[2, 0, 0.1], [2.5, 0, 0.2], [2.5, 0.1, 0.2]])
    data = {
        "0_frames": np.arange(3),
        "0_base": base,
        "0_tip": trace,
        "0_0_u": [0, 0.5, 1],
        "0_0_trace": trace,
        "0_0_material": [0.003, 0.0024],
    }
    rig = {"id": 0, "segments": [[0, 3, "ink", 1]]}
    np.savez(tmp_path / "chair.npz", **data)
    info, paths, program = plan(tmp_path, "chair", rig, {"yaw": 45})
    base[1:] += 60
    np.savez(tmp_path / "chair.npz", **data)
    other, _, same = plan(tmp_path, "chair", rig, {"yaw": 45})
    assert other == info and same == program
    assert "M83" in program and program.count(" E") == 2
    world = (
        Rotation.from_euler("z", info["yaw"], degrees=True).apply(paths["path0"]) + info["origin_m"]
    )
    np.testing.assert_allclose(world, trace, atol=1.0e-10)
    with pytest.raises(ValueError, match="Unknown option"):
        plan(tmp_path, "chair", rig, {"animated_anchors": True})
    scaled, model, _ = plan(tmp_path, "chair", rig, {"yaw": 45, "model_scale": 4})
    np.testing.assert_allclose(4 * model["path0"], paths["path0"])
    assert scaled["passes"][0]["length_m"] == info["passes"][0]["length_m"]
    assert scaled["passes"][0]["ram_mm"] == pytest.approx(info["passes"][0]["ram_mm"] / 64)
    with pytest.raises(ValueError, match="scale"):
        plan(tmp_path, "chair", rig, {"model_scale": 0})


def test_machine_parses_base_defaults_from_scene_and_config():
    stage = Usd.Stage.Open(str(machine.BASE))
    defaults = machine.parse_base_defaults(stage, machine.CONFIG.read_text())
    assert defaults["gravity"] == pytest.approx(9.82, rel=1e-6)
    assert defaults["base_mass"] == pytest.approx(0.081, abs=1e-6)
    assert defaults["corner_count"] == 4
    assert defaults["base_tool"] == pytest.approx(0.21, abs=1e-9)
    assert defaults["base_rail"] == pytest.approx(-0.07, abs=1e-9)
    assert defaults["base_reach"] == pytest.approx(1.9, abs=1e-9)
    assert defaults["base_crown"] == pytest.approx(2.11, abs=1e-9)
    assert defaults["lateral_guy_wires"] == ["429.1"] * 4
    assert defaults["i_preload"] == "10.0"


def test_shared_frames_csv_writer_and_lazy_assemble_import(tmp_path):
    import csv
    from scripts.video.hp5r import assemble

    csv_path = tmp_path / "frames.csv"
    rps = np.array([[1.0, 2.0, 3.0, 4.0, 5.0], [-1.0, 0.0, 0.5, 0.25, -0.5]])
    drives.write_frames_csv(
        csv_path, [10, 30], 0.002, rps, fps=25, extra_columns=("pass",), extra_rows=[(0,), (1,)]
    )
    with csv_path.open() as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 2
    assert list(rows[0].keys()) == [*drives.FRAME_COLUMNS, "pass"]
    assert rows[1]["sample"] == "1920"
    assert rows[1]["SpoolA_rev_s"] == "-1.0"
    assert rows[1]["pass"] == "1"
    if not (assemble.ARCHIVE / "source").is_dir():
        with pytest.raises(FileNotFoundError, match="makers-cycles/source"):
            assemble._load_archive_tools()


def test_preview_print_rrd_cleans_up_temp_file_on_sigterm(tmp_path):
    import os
    import signal
    import subprocess
    import sys
    import time

    env = {**os.environ, "TMPDIR": str(tmp_path)}
    proc = subprocess.Popen(
        [sys.executable, "scripts/preview_print_rrd.py", "-"],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        env=env,
    )
    try:
        proc.stdin.write(b"partial-rrd-payload")
        proc.stdin.flush()
        deadline = time.monotonic() + 5.0
        while not list(tmp_path.glob("*.rrd")) and time.monotonic() < deadline:
            time.sleep(0.02)
        assert list(tmp_path.glob("*.rrd")), "expected temp .rrd file to be created"
        proc.send_signal(signal.SIGTERM)
        proc.wait(timeout=5)
        assert list(tmp_path.glob("*.rrd")) == []
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait(timeout=5)
