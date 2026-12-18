"""Pin the upstream pipeline and issue file-scoped, short-lived Hub downloads."""

import hashlib
import os
import re
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

REVISION = "c3a7efb18256cba2d76cc32f5b47811d7c9ad642"
CODE_SHA256 = "bd99c12eaf47bd6e70dc7911016d4dd242ad5a8c05069989b869fcc0ed920b06"
BASE = "Lightricks/LTX-2.5/resolve/69ecadd4932572caf956135d41cbcdbd697aa442/"
ADAPTER = "Lightricks/LTX-2.5-22b-IC-LoRA-Layout-To-Render/resolve/892901ee494ccc0b19b0928c68c12c230fa3a06b/"
FILES = {
    "transformer": BASE + "diffusion_models/ltx-2.5-22b-distilled-transformer-bf16.safetensors",
    "text-encoder": BASE + "text_encoders/gemma4-12b-with-proj-ltx-2.5-bf16.safetensors",
    "video-vae": BASE + "vae/ltx-2.5-video-vae-bf16.safetensors",
    "audio-vae": BASE + "vae/ltx-2.5-audio-vae-bf16.safetensors",
    "spatial-upsampler": BASE
    + "latent_upscale_models/ltx-2.5-latent-spatial-upscaler-x2-bf16-1.0.safetensors",
    "lora": ADAPTER + "ltx-2.5-22b-ic-lora-layout-to-render-1.0.safetensors",
}


class Direct(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        # A redirect is the desired result. Never forward the bearer token.
        return None


def token():
    value = os.getenv("HF_TOKEN")
    if not value:
        from dotenv import dotenv_values

        value = dotenv_values(Path(__file__).resolve().parents[3] / ".env").get("HF_TOKEN")
    if not value:
        raise RuntimeError("Set HF_TOKEN locally for both gated Lightricks repositories.")
    return value


def file_links():
    auth = token()
    opener = urllib.request.build_opener(Direct)
    links = {}
    for name, path in FILES.items():
        request = urllib.request.Request(
            "https://huggingface.co/" + path, headers={"Authorization": "Bearer " + auth}
        )
        try:
            response = opener.open(request, timeout=30)
        except urllib.error.HTTPError as error:
            response = error
        with response:
            if response.status not in (302, 307):
                raise RuntimeError(f"Hub access check failed for {path} (HTTP {response.status})")
            url = response.headers["Location"]
            parsed = urllib.parse.urlparse(url)
            digest = response.headers.get("x-linked-etag", "").strip('"')
            if (
                parsed.scheme != "https"
                or not (parsed.hostname or "").endswith((".hf.co", ".huggingface.co"))
                or auth in url
                or not re.fullmatch("[0-9a-f]{64}", digest)
            ):
                raise ValueError(f"Invalid Hub redirect or checksum for {name}")
            links[name] = dict(url=url, bytes=int(response.headers["x-linked-size"]), sha256=digest)
    return links


def pipeline_archive(out):
    dest = out / "ltx.tar.gz"
    url = f"https://codeload.github.com/Lightricks/LTX-2/tar.gz/{REVISION}"
    with urllib.request.urlopen(url, timeout=60) as response:
        data = response.read()
    if hashlib.sha256(data).hexdigest() != CODE_SHA256:
        raise RuntimeError("LTX-2 source archive checksum mismatch")
    dest.write_bytes(data)
    return dest
