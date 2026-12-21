"""Generate matching fixed-anchor HP5r USDA and host RRF K6 inputs."""

from pathlib import Path
import math
import re
import shutil
import subprocess
import sys
import tempfile

from pxr import Gf, Sdf, Usd

from .guides import overhead, LIP, PIN_MASS

ROOT = Path(__file__).resolve().parents[3]
BASE = ROOT / "public/usd_scenes/hp5_pulley_reduced.usda"
CONFIG = ROOT / "RRF/run/vsd/sys/config_hp5_pulley_reduced.g"


def parse_base_defaults(stage, config_text):
    """Read reference geometry, mass, gravity and config parameters from the base scene and config."""
    scene = stage.GetPrimAtPath("/World/HangprinterScene")
    physics = stage.GetPrimAtPath("/World/PhysicsScene")
    gravity = float(physics.GetAttribute("physics:gravityMagnitude").Get())
    body = scene.GetChild("Effector")
    members = body.GetRelationship("rigidBody:members").GetTargets()
    base_mass = sum(float(stage.GetPrimAtPath(m).GetAttribute("physics:mass").Get() or 0.0) for m in members)
    corner_count = sum(1 for m in members if stage.GetPrimAtPath(m).GetName().startswith("Corner"))
    pinhole = scene.GetChild("PinholeAL_top").GetAttribute("xformOp:translate").Get()
    anchor = scene.GetChild("AnchorAL_top").GetAttribute("xformOp:translate").Get()
    attach_i = scene.GetChild("AttachI0").GetAttribute("xformOp:translate").Get()
    base_tool = float(pinhole[2])
    base_rail = float(anchor[2])
    base_reach = abs(float(anchor[1]) - float(pinhole[1]))
    base_crown = float(attach_i[2])
    y_match = re.search(r"^M666 Y(\S+)", config_text, flags=re.MULTILINE)
    i_match = re.search(r"^M666 I(\S+)", config_text, flags=re.MULTILINE)
    if not y_match or not i_match:
        raise ValueError("Base config must define M666 Y and M666 I")
    y_fields = y_match.group(1).split(":")
    i_fields = i_match.group(1).split(":")
    if len(y_fields) != 5 or len(i_fields) != 5 or corner_count <= 0:
        raise ValueError("Unexpected base HP5r config or scene layout")
    return dict(
        gravity=gravity,
        base_mass=base_mass,
        corner_count=corner_count,
        base_tool=base_tool,
        base_rail=base_rail,
        base_reach=base_reach,
        base_crown=base_crown,
        lateral_guy_wires=y_fields[:4],
        i_preload=i_fields[4],
    )


def fixed_machine(directory, *, reach, tool, rail, crown, reserve=8.0, mass=1.28, preload=2.5):
    """SI metres. Reach is the XY eye-to-eye distance at the home pose.

    The nozzle homes at the origin. Rail and crown are the upper lateral
    pivot and overhead wheel heights in this same frame. The total moving
    mass is in kg, preload in newtons per horizontal strand at home.
    """
    stage = Usd.Stage.Open(Sdf.Layer.OpenAsAnonymous(str(BASE)))
    base_config = CONFIG.read_text()
    defaults = parse_base_defaults(stage, base_config)
    min_mass = defaults["base_mass"] + 16 * PIN_MASS
    if (
        not all(math.isfinite(x) for x in (reach, tool, rail, crown, reserve, mass, preload))
        or min(reach, tool, crown - tool - 2 * LIP, reserve) <= 0
        or rail >= tool
        or mass < min_mass
        or preload < 0
    ):
        raise ValueError("Check the relative heights and positive dimensions")
    directory = Path(directory)
    directory.mkdir(exist_ok=True, parents=True)
    scene = stage.GetPrimAtPath("/World/HangprinterScene")
    body = scene.GetChild("Effector")
    members = set(body.GetRelationship("rigidBody:members").GetTargets())
    # Each side has two 2:1 ropes. Four 4:1 ropes share the vertical load.
    slope = (tool - rail) / math.hypot(reach, tool - rail)
    lift = mass * defaults["gravity"] / 16 + preload * slope
    for obj in scene.GetChildren():
        name = obj.GetName()
        loc = obj.GetAttribute("xformOp:translate")
        if name.startswith("CablePath"):
            attr = obj.GetAttribute("cablePath:stored")
            stored = attr.Get()
            stored[0] = reserve
            attr.Set(stored)
            tension = lift if name.startswith("CablePathI") else preload
            for field in ("initialTension", "initialStorageTension"):
                obj.CreateAttribute("cablePath:" + field, Sdf.ValueTypeNames.Double).Set(tension)
        if not loc:
            continue
        x, y, z = loc.Get()
        if obj.GetPath() in members:
            z += tool - defaults["base_tool"]
            if name.startswith("Corner"):
                attr = obj.GetAttribute("physics:mass")
                attr.Set(attr.Get() + (mass - min_mass) / defaults["corner_count"])
        elif name.startswith("Anchor") or name in ("SpoolA", "SpoolB", "SpoolC", "SpoolD"):
            x += math.copysign(1.0, x) * (reach - defaults["base_reach"]) if abs(x) > 1 else 0
            y += math.copysign(1.0, y) * (reach - defaults["base_reach"]) if abs(y) > 1 else 0
            z += rail - defaults["base_rail"]
        elif name.startswith(("WheelI", "AttachI", "SpoolI")):
            z += crown - defaults["base_crown"]
        else:
            continue
        loc.Set(Gf.Vec3d(*[round(v, 10) for v in (x, y, z)]))
    lead = overhead(scene, tool, crown)
    scene.GetChild("Extruder").GetChild("Tip").GetAttribute("xformOp:translate").Set(
        Gf.Vec3d(0, 0, -tool)
    )
    stage.GetRootLayer().Export(str(directory / "machine.usda"))
    r, z, t = [round(v * 1000, 6) for v in (reach, rail - tool, crown - tool - 2 * LIP)]
    anchors = f"M669 P{r*0.65:.3f}\nM669 A0:{-r}:{z} B{r}:0:{z} C0:{r}:{z} D{-r}:0:{z} I0:0:{t}"
    cfg, count = re.subn(r"^M669 A.*$", anchors, base_config, flags=re.MULTILINE)
    if count != 1:
        raise ValueError("Expected one M669 line with all five anchor offsets")

    def set_field(cfg, letter, value):
        updated, hits = re.subn(
            r"^M666 " + letter + r"\S+", f"M666 {letter}{value}", cfg, flags=re.MULTILINE
        )
        if hits != 1:
            raise ValueError(f"Check the base config for M666 {letter}")
        return updated

    cfg = set_field(cfg, "W", mass)
    cfg = set_field(cfg, "Y", ":".join([*defaults["lateral_guy_wires"], f"{1000*lead:.4f}"]))
    forces = ":".join([f"{4*preload:.6f}"] * 4 + [defaults["i_preload"]])
    cfg = set_field(cfg, "I", forces)
    (directory / "config.g").write_text(
        "; Isolated film setup for the host simulator only.\n" + cfg
    )


def compile_job(gcode, config, target):
    """Use a private VSD so that local film settings never change the normal setup."""
    target = Path(target)
    target.parent.mkdir(exist_ok=True, parents=True)
    with tempfile.TemporaryDirectory(dir=target.parent) as temp:
        work = Path(temp).resolve()
        shutil.copytree(CONFIG.parent, work / "sys")
        shutil.copyfile(config, work / "sys/film.g")
        (work / "gcodes").mkdir()
        shutil.copyfile(gcode, work / "gcodes/job.gcode")
        csv = work / "job.csv"
        subprocess.run(
            [
                ROOT / "RRF/build/rrf_simulator",
                "--vsd",
                work,
                "--gcode",
                "gcodes/job.gcode",
                "-c",
                "sys/film.g",
                "--can-log",
                csv,
            ],
            cwd=ROOT,
            check=True,
        )
        subprocess.run([sys.executable, ROOT / "RRF/csv2can.py", csv], check=True)
        can = csv.with_suffix(".can")
        if not can.stat().st_size:
            raise ValueError("Firmware produced no motion")
        can.replace(target)
