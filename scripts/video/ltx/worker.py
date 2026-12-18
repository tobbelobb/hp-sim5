"""Remote side of the HP film workflow. Runs in a fresh Colab VM."""

import concurrent.futures
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess as sp
import sys
import time

# The stock Colab kernel supplies requests. Import lazily so job construction can
# be tested without Colab's environment.
PYTHON = ".venv/bin/python"
CHUNK = 128 * 1024**2


def sha(path):
    with open(path, "rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def fetch_range(path, link, start, end):
    import requests

    for attempt in range(4):
        try:
            headers = {"Range": f"bytes={start}-{end-1}"}
            with requests.get(
                link["url"], headers=headers, stream=True, timeout=(20, 85)
            ) as response:
                if response.status_code in (401, 403):
                    raise PermissionError(
                        f"Access denied for {path.name}, HTTP {response.status_code}"
                    )
                expected = f"bytes {start}-{end-1}/{link['bytes']}"
                if response.status_code != 206 or response.headers.get("Content-Range") != expected:
                    raise ValueError(f"Invalid range response {response.status_code}")
                with path.open("r+b") as dst:
                    dst.seek(start)
                    for block in response.iter_content(2 * 1024**2):
                        dst.write(block)
                    if dst.tell() != end:
                        raise ValueError("Incomplete byte range")
                return end - start
        except (requests.RequestException, ValueError) as error:
            # URLs grant temporary access. Suppress signed URLs in network exceptions.
            if attempt == 3:
                raise RuntimeError(
                    f"{path.name} range {start} failed ({type(error).__name__})"
                ) from None
            time.sleep(2**attempt)


def download():
    private = Path("read-links.json")
    links = json.loads(private.read_text())
    private.unlink()
    total = sum(item["bytes"] for item in links.values())
    if shutil.disk_usage(".").free < total + 6 * 1024**3:
        raise RuntimeError("Insufficient Colab disk space")
    root = Path("weights")
    root.mkdir(exist_ok=True)
    jobs = []
    # One verified file per component, no extra HF cache or persistent copy.
    for name, item in links.items():
        path = root / (name + ".safetensors")
        size = item["bytes"]
        with path.open("wb") as stream:
            stream.truncate(size)
        for start in range(0, size, CHUNK):
            jobs.append((path, item, start, min(size, start + CHUNK)))
    pool = concurrent.futures.ThreadPoolExecutor(max_workers=8)
    try:
        tasks = [pool.submit(fetch_range, *job) for job in jobs]
        received = last = 0
        # Consume completed ranges in file order while the other threads keep
        # downloading. Hashing all 72 GB after the transfer evicted the first
        # weights from Colab's page cache and took nearly six extra minutes.
        for (path, item, start, end), future in zip(jobs, tasks, strict=True):
            received += future.result()
            if start == 0:
                digest = hashlib.sha256()
            with path.open("rb") as stream:
                stream.seek(start)
                while stream.tell() < end:
                    block = stream.read(min(8 * 1024**2, end - stream.tell()))
                    if not block:
                        raise RuntimeError(f"Truncated checkpoint {path.name}")
                    digest.update(block)
            if end == item["bytes"]:
                if digest.hexdigest() != item["sha256"]:
                    raise RuntimeError(f"Checksum mismatch for {path.name}")
                print("Verified", path.name, flush=True)
            if received - last > 3_000_000_000 or received == total:
                print(f"Received {received/1e9:.2f} of {total/1e9:.2f} GB", flush=True)
                last = received
    finally:
        pool.shutdown(cancel_futures=True)


def install(checksum):
    if sha("ltx.tar.gz") != checksum:
        raise RuntimeError("Bad pipeline source archive")
    sp.run(
        [
            "tar",
            "-xzf",
            "ltx.tar.gz",
            "--strip-components=2",
            "--wildcards",
            "LTX-*/packages/ltx-core/*",
            "LTX-*/packages/ltx-pipelines/*",
        ],
        check=True,
    )
    sp.run(
        [sys.executable, "-m", "venv", "--without-pip", "--system-site-packages", ".venv"],
        check=True,
    )
    sp.run(
        [
            PYTHON,
            "-m",
            "pip",
            "install",
            "-q",
            "--no-cache-dir",
            "--disable-pip-version-check",
            "av",
            "tqdm",
            "pillow",
            "openimageio",
            "cloudpickle>=3.1",
            "einops>=0.8",
            "colour-science",
            "transformers==5.14.1",
            "safetensors",
            "accelerate",
            "scipy>=1.14",
            "sentencepiece",
            "protobuf",
        ],
        check=True,
    )
    os.environ.update(
        PYTHONPATH="/content/ltx-core/src:/content/ltx-pipelines/src",
        USE_TF="0",
        USE_FLAX="0",
        HF_HUB_OFFLINE="1",
        PYTORCH_ALLOC_CONF="expandable_segments:True",
    )
    sp.run(
        [
            PYTHON,
            "-c",
            "import torch, transformers, ltx_pipelines.ic_lora; print(torch.__version__, transformers.__version__, torch.cuda.get_device_name(0))",
        ],
        check=True,
    )


def command(shot, vram_mib, ram_gib):
    args = [PYTHON, "-u", "-m", "ltx_pipelines.ic_lora"]
    for name in ("transformer", "text-encoder", "video-vae", "audio-vae", "spatial-upsampler"):
        args.extend([f"--{name}-path", f"weights/{name}.safetensors"])
    args.extend(
        [
            "--lora",
            "weights/lora.safetensors",
            "1.0",
            "--stage-2-ic-lora",
            "--video-conditioning",
            "layout.mp4",
            "1.0",
            "--image",
            "look.png",
            "-1",
            "1.0",
            "--width",
            str(shot["width"]),
            "--height",
            str(shot["height"]),
            "--num-frames",
            str(shot["frames"]),
            "--frame-rate",
            str(shot["fps"]),
            "--seed",
            str(shot["seed"]),
            "--prompt",
            shot["prompt"],
            "--output-path",
            "draft-model.mp4",
        ]
    )
    if vram_mib < 70000:
        args.extend(["--offload", "cpu" if vram_mib >= 30000 and ram_gib >= 65 else "disk"])
    return args


def main():
    os.chdir("/content")
    from models import CODE_SHA256

    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
        for task in concurrent.futures.as_completed(
            [pool.submit(download), pool.submit(install, CODE_SHA256)]
        ):
            task.result()
    vram = int(
        sp.check_output(
            ["nvidia-smi", "--query-gpu=memory.total", "--format=csv,noheader,nounits"], text=True
        ).splitlines()[0]
    )
    ram = os.sysconf("SC_PAGE_SIZE") * os.sysconf("SC_PHYS_PAGES") // 2**30
    args = command(json.loads(Path("shot.json").read_text()), vram, ram)
    Path("invocation.json").write_text(json.dumps(args, indent=2))
    print("Starting native two-stage pipeline", flush=True)
    sp.run(args, check=True)
    if not Path("draft-model.mp4").stat().st_size:
        raise RuntimeError("Empty result")
    print("Draft ready", flush=True)


if __name__ == "__main__":
    main()
