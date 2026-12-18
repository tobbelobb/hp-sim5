"""Offline video workflow checks. These tests never allocate a Colab VM."""

import csv
from fractions import Fraction
import hashlib
import json
import shutil
import subprocess as sp
from types import SimpleNamespace

import pytest
from PIL import Image

from scripts.video.ltx import media, models, render_shot, worker


def test_frame_map_preserves_timestamp_and_snaps_down():
    ix = media.sample_map(Fraction(25), 125, 125)
    assert (len(ix), ix[0], ix[-1]) == (113, 0, 117)
    assert all(abs(n / 25 - i / 24) <= 0.02000001 for i, n in enumerate(ix))
    assert media.sample_map(Fraction(24), 72, 100) == list(range(65))
    assert media.sample_map(Fraction(50), 500, 65)[-1] == 133
    with pytest.raises(ValueError):
        media.sample_map(Fraction(24), 8, 65)


def test_native_two_stage_command():
    shot = dict(
        width=768,
        height=320,
        frames=113,
        fps=24,
        seed=12,
        prompt="A braided cord moves across steel.",
    )
    for mem, ram, mode in [(23034, 52, "disk"), (40960, 83, "cpu"), (96000, 175, None)]:
        args = worker.command(shot, mem, ram)
        assert args[3] == "ltx_pipelines.ic_lora"
        assert "--stage-2-ic-lora" in args
        i = args.index("--video-conditioning")
        assert args[i + 1 : i + 7] == ["layout.mp4", "1.0", "--image", "look.png", "-1", "1.0"]
        assert args[args.index("--lora") + 1] == "weights/lora.safetensors"
        assert (args[args.index("--offload") + 1] if "--offload" in args else None) == mode


def test_hub_token_does_not_follow_redirect(monkeypatch):
    monkeypatch.setattr(models, "token", lambda: "example-secret")

    class Response:
        status = 302
        headers = {
            "Location": "https://us.aws.cdn.hf.co/file?temporary=1",
            "x-linked-etag": "a" * 64,
            "x-linked-size": "99",
        }

        def __enter__(self):
            return self

        def __exit__(self, *a):
            pass

    def request(req, timeout):
        assert req.host == "huggingface.co"
        assert req.get_header("Authorization") == "Bearer example-secret"
        return Response()

    monkeypatch.setattr(
        models.urllib.request, "build_opener", lambda *a: SimpleNamespace(open=request)
    )
    links = models.file_links()
    assert "example-secret" not in json.dumps(links)
    assert len(links) == 6
    Response.headers["Location"] = "https://hf.co.example.com/file"
    with pytest.raises(ValueError, match="redirect"):
        models.file_links()


def test_weight_transfer_checks_every_byte(tmp_path, monkeypatch):
    """Keep the original single copy even with an uneven final range."""
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(worker, "CHUNK", 5)
    monkeypatch.setattr(worker.shutil, "disk_usage", lambda _: SimpleNamespace(free=8 * 1024**3))
    payload = b"one small checkpoint!"
    file = tmp_path / "read-links.json"
    link = {"bytes": len(payload), "sha256": hashlib.sha256(payload).hexdigest()}

    def fetch(path, item, start, end):
        assert not file.exists()
        with path.open("r+b") as output:
            output.seek(start)
            output.write(payload[start:end])
        return end - start

    monkeypatch.setattr(worker, "fetch_range", fetch)
    file.write_text(json.dumps({"lora": link, "video-vae": link}))
    worker.download()
    assert (tmp_path / "weights/lora.safetensors").read_bytes() == payload
    assert (tmp_path / "weights/video-vae.safetensors").read_bytes() == payload
    link["sha256"] = "0" * 64
    file.write_text(json.dumps({"lora": link}))
    with pytest.raises(RuntimeError, match="Checksum mismatch"):
        worker.download()


@pytest.mark.parametrize("exit_code", [0, 1])
def test_worker_reconnects_without_resubmitting(tmp_path, monkeypatch, exit_code):
    replies = iter([None, "HP_EXIT None", f"HP_EXIT {exit_code}"])
    files = []

    def execute(code, timeout_s):
        assert code == render_shot.STATUS
        line = next(replies)
        if line is None:
            raise sp.TimeoutExpired("colab", timeout_s)
        return SimpleNamespace(stdout=f"[colab] note\n{line}\n")

    vm = SimpleNamespace(exec_python=execute, download=lambda src, dest: files.append(dest.name))
    monkeypatch.setattr(render_shot.time, "sleep", lambda delay: None)
    if exit_code:
        with pytest.raises(RuntimeError, match="LTX exited"):
            render_shot.await_result(vm, tmp_path)
        assert files == ["inference.log"]
    else:
        render_shot.await_result(vm, tmp_path)
        assert files == ["draft-model.mp4", "invocation.json", "inference.log"]


@pytest.mark.parametrize("fail", ["on_compute", "on_start", "success"])
def test_shutdown_and_allocation_fallback(tmp_path, monkeypatch, fail):
    calls = []

    class VM:
        def __init__(self, config):
            self.session_name = config.gpu

        def start(self):
            calls.append(("start", self.session_name))
            if self.session_name == "G4":
                if fail == "on_start":
                    raise sp.TimeoutExpired("colab", 180)
                raise RuntimeError("Service Unavailable")

        def stop(self):
            calls.append(("stop", self.session_name))

    def generate(vm, out, links):
        calls.append(("compute", vm.session_name))
        if fail == "on_compute":
            raise RuntimeError("Service Unavailable")

    monkeypatch.setattr(render_shot, "ColabSession", VM)
    monkeypatch.setattr(render_shot, "generate", generate)
    monkeypatch.setattr(
        models,
        "file_links",
        lambda: {"lora": {"url": "sensitive-link", "bytes": 42, "sha256": "abc"}},
    )
    monkeypatch.setattr(models, "pipeline_archive", lambda out: None)

    def run():
        render_shot.run_colab(tmp_path, ["G4", "L4", "A100"])

    if fail == "success":
        run()
    else:
        with pytest.raises(sp.TimeoutExpired if fail == "on_start" else RuntimeError):
            run()
    expected = [("start", "G4"), ("stop", "G4")]
    if fail != "on_start":
        expected += [("start", "L4"), ("compute", "L4"), ("stop", "L4")]
    assert calls == expected
    assert "sensitive-link" not in (tmp_path / "components.json").read_text()


@pytest.mark.skipif(
    not all(shutil.which(x) for x in ["ffmpeg", "ffprobe"]), reason="Needs film utilities"
)
def test_prepare_and_side_by_side(tmp_path):
    size = (384, 192)
    original = tmp_path / "source.mp4"
    out = tmp_path / "draft"
    # Synthetic fixtures with different colours so a swapped panel cannot pass.
    with media.encode(original, size) as write:
        for i in range(18):
            write(Image.new("RGB", size, (125 + i * 6, 20, 20)))
    still = tmp_path / "still.png"
    Image.new("RGB", size, (64, 128, 255)).save(still)
    with pytest.raises(ValueError, match="multiples"):
        media.prepare(original, still, "Test", out, (383, 192), 18, 2)
    job = media.prepare(original, still, "Test", out, size, 18, 2)
    assert job["frames"] == 17
    with (out / "sample-map.csv").open() as fh:
        assert len(list(csv.DictReader(fh))) == 17
    with pytest.raises(ValueError, match="art-directed"):
        media.prepare(original, out / "source-first.png", "Test", tmp_path / "bad", size, 18, 2)
    with media.encode(out / "draft-model.mp4", size) as write:
        for i in range(17):
            write(Image.new("RGB", size, (20, 20, 125 + i * 6)))
    media.compare(out)
    assert media.probe(out / "draft.mp4") == media.probe(out / "layout.mp4")
    assert media.probe(out / "side-by-side.mp4")[2] == 17
    for i in [1, 9, 17]:
        still = Image.open(out / f"compare-{i:03}.png")
        assert abs(still.getpixel((90, 100))[0] - (125 + (i - 1) * 6)) < 8
        assert abs(still.getpixel((490, 100))[2] - (125 + (i - 1) * 6)) < 8
    assert Image.open(out / "contact-sheet.png").size == (772, 696)
