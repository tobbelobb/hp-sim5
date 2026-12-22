"""Shared fixture: a private RRF simulator (prebuilt firmware, shipped config) and a completed Autocal recording."""
import contextlib, io, os, re, shutil, subprocess, sys, tempfile, time
from pathlib import Path
ROOT = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(ROOT))
os.chdir(ROOT)
from autocal import autocal as cli
from autocal.headless_sim import free_port
from autocal.rough_bootstrap import JOINT_SWEEPS, write_bootstrap_state
from autocal.tests.test_joint_sweeps import measurements

ANCHOR = re.compile(r"\b([ABCDIJLO]):?\s*(-?[\d.]+)[,:]\s*(-?[\d.]+)[,:]\s*(-?[\d.]+)")

def anchors(reply):
    return {m[1]: tuple(float(v) for v in m.groups()[1:]) for m in ANCHOR.finditer(reply)}

class Firmware:
    def __init__(self, config, extra=""):
        self.dir = Path(tempfile.mkdtemp(prefix="ac-", dir="/tmp"))
        shutil.copytree(ROOT / "RRF/run/vsd/sys", self.dir / "sys")
        (self.dir / "sys/config-override.g").unlink(missing_ok=True)
        for name in ("gcodes", "logs"): (self.dir / name).mkdir()
        self.config = f"sys/{config}"
        with (self.dir / self.config).open("a") as f: f.write(f"\n{extra}\n")
        self.start()
    def start(self):
        port = free_port()
        self.url = f"http://127.0.0.1:{port}"
        self.proc = subprocess.Popen([str(ROOT / "RRF/build/rrf_simulator"), "--vsd", str(self.dir), "-c", self.config,
                                      "--server", "-p", str(port)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        cli._wait_for_rrf_server(self.url)
    def restart(self): self.stop(); self.start()
    def stop(self): self.proc.terminate(); self.proc.wait(timeout=10)
    def send(self, code): return cli._send_rrf_gcode(self.url, code).strip()
    def close(self): self.stop(); shutil.rmtree(self.dir)

def recording(directory):
    """The estimator tests' completed HP3 recording: exact ranges, known anchors."""
    path = Path(directory) / "sweeps.json"
    rough, profiles = measurements()
    cli._write_json(path, profiles)
    initial = path.with_suffix(".rough_bootstrap.json")
    cli._write_json(initial, rough)
    write_bootstrap_state(path, "complete", checked_rough_path=initial, strategy=JOINT_SWEEPS)
    return path

def autocal(machine, path, url):
    out = io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
        try: code = cli.main(["--machine-type", machine, "--dataset", str(path), "--no-collect", "--collector-args", "--server", url])
        except SystemExit as stop: code = stop.code
    return code, out.getvalue()
