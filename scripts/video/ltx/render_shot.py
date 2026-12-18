"""Generate one Hangprinter look-development shot on Colab, then stop for review."""

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(REPO / "src/python"))
sys.path.insert(0, str(REPO))

from hp_sim5_sim.colab import ColabConfig, ColabSession
from scripts.video.ltx import media, models

# Keep the worker independent of the lifetime of a single CLI websocket. The
# kernel timer is a second line of defence if the local monitor is lost.
PROBE = """
import os, shutil, subprocess as sp, sys, threading
from google.colab import runtime as hp_runtime
from pathlib import Path
hp_guard = threading.Timer(45 * 60, hp_runtime.unassign)
hp_guard.daemon = True
hp_guard.start()
print(sp.check_output(['nvidia-smi','--query-gpu=name,memory.total','--format=csv,noheader'],text=True))
print('Host memory (GiB)',os.sysconf('SC_PAGE_SIZE')*os.sysconf('SC_PHYS_PAGES')//2**30)
print('Free disk (GiB)',shutil.disk_usage('/content').free//2**30)
if shutil.disk_usage('/content').free < 80_000_000_000:
    raise RuntimeError('Insufficient space for LTX weights and dependencies')
"""
START = """
with open('/content/ltx.log','wb') as hp_log:
    hp_worker = sp.Popen([sys.executable,'-u','/content/worker.py'],cwd='/content',
        stdout=hp_log,stderr=sp.STDOUT,start_new_session=True)
print('LTX worker',hp_worker.pid)
"""
STATUS = """
hp_lines=Path('/content/ltx.log').read_text(errors='replace').splitlines()
print('\\n'.join(line[:300] for line in hp_lines[-3:] if 'https://' not in line))
print('HP_EXIT',hp_worker.poll())
"""


def kernel(vm, code):
    result = vm.exec_python(code, timeout_s=90)
    return "\n".join(
        line
        for line in result.stdout.splitlines()
        if not line.startswith("[colab]") and line.strip()
    )


def await_result(vm, out):
    deadline = time.monotonic() + 40 * 60
    last = None
    misses = 0
    while time.monotonic() < deadline:
        time.sleep(12)
        try:
            status = kernel(vm, STATUS)
        except (RuntimeError, subprocess.TimeoutExpired):
            misses += 1
            if misses >= 3:
                raise
            continue
        misses = 0
        lines, marker, code = status.rpartition("HP_EXIT ")
        if not marker:
            raise RuntimeError("Missing Colab worker status")
        if lines != last:
            print(lines.strip(), flush=True)
            last = lines
        if code == "None":
            continue
        if code == "0":
            vm.download("/content/draft-model.mp4", out / "draft-model.mp4")
            vm.download("/content/invocation.json", out / "invocation.json")
        vm.download("/content/ltx.log", out / "inference.log")
        if code != "0":
            raise RuntimeError(f"LTX exited with status {code}. See {out/'inference.log'}")
        return
    raise TimeoutError("Colab draft exceeded 40 minutes")


def generate(vm, out, links):
    print(kernel(vm, PROBE), flush=True)
    for path in [
        HERE / "worker.py",
        HERE / "models.py",
        out / "ltx.tar.gz",
        out / "layout.mp4",
        out / "look.png",
        out / "shot.json",
    ]:
        vm.upload(path, "/content/" + path.name)
    with tempfile.TemporaryDirectory() as d:
        private = Path(d) / "read-links.json"
        private.write_text(json.dumps(links))
        vm.upload(private, "/content/read-links.json")
    print(kernel(vm, START), flush=True)
    await_result(vm, out)


def run_colab(out, gpus):
    links = models.file_links()
    models.pipeline_archive(out)
    public = {k: dict(bytes=v["bytes"], sha256=v["sha256"]) for k, v in links.items()}
    (out / "components.json").write_text(json.dumps(public, indent=2) + "\n")
    for gpu in gpus:
        vm = ColabSession(ColabConfig(gpu=gpu, high_mem=False, build_portable_native=False))
        print(f"Requesting {gpu} for {vm.session_name}", flush=True)
        try:
            try:
                vm.start()
            except RuntimeError as err:
                # A failed job must never be resubmitted as a GPU fallback.
                if not any(
                    msg in str(err)
                    for msg in (
                        "Service Unavailable",
                        "Backend rejected accelerator",
                        "Allocation refused",
                        "Backend returned HTTP 503",
                    )
                ):
                    raise
                print(f"{gpu} allocation refused or unavailable", flush=True)
                continue
            generate(vm, out, links)
            return
        finally:
            vm.stop()
    raise RuntimeError("No requested Colab accelerator was available")


def interrupt(*_args):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--playblast", required=True, type=Path, help="Single constant-rate source shot"
    )
    parser.add_argument(
        "--first-frame", required=True, type=Path, help="Photorealistic edit of source frame one"
    )
    parser.add_argument(
        "--prompt", required=True, help="One or two sentences describing the finished shot"
    )
    parser.add_argument("--out", required=True, type=Path, help="Fresh local output directory")
    parser.add_argument("--width", type=int, default=768)
    parser.add_argument("--height", type=int, default=320)
    parser.add_argument(
        "--frames", type=int, default=65, help="Maximum frame count, rounded down to 8k+1"
    )
    parser.add_argument("--seed", type=int, default=7463)
    parser.add_argument(
        "--gpu",
        choices=["G4", "A100", "H100", "L4"],
        nargs="+",
        default=["G4", "A100", "L4"],
        help="Colab accelerators in order of preference",
    )
    parser.add_argument(
        "--prepare-only",
        action="store_true",
        help="Stop before accessing the Hub or allocating a GPU",
    )
    args = parser.parse_args()
    job = media.prepare(
        args.playblast,
        args.first_frame,
        args.prompt,
        args.out,
        (args.width, args.height),
        args.frames,
        args.seed,
    )
    print(f"Prepared {job['frames']} frames at {job['fps']} fps", flush=True)
    if args.prepare_only:
        return
    # Bound CLI allocation retries within the repo's per-session startup timeout.
    os.environ["COLAB_CLI_ASSIGN_RETRIES"] = "1"
    os.environ["COLAB_CLI_RETRY_BACKOFF"] = "5"
    signal.signal(signal.SIGTERM, interrupt)
    run_colab(args.out, args.gpu)
    media.compare(args.out)
    print(f"Review {args.out/'contact-sheet.png'} and {args.out/'side-by-side.mp4'}")


if __name__ == "__main__":
    main()
