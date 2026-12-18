# One LTX layout draft on Colab

Start with one uninterrupted shot whose mechanics and camera have been reviewed. A missed ceramic bore in the layout can survive the entire process. Check the [film geometry notes](../../../human_docs/film.md) first.

1. Extract the first decoded frame. Use a photo editor or image generator to create a photographic version of that frame with the same crop, viewpoint, part positions and cable topology. Inspect the result before spending compute units. The raw first frame is never an acceptable look still.
2. Describe the real object, light and materials in one or two sentences. Leave out the software and the appearance of the source.
3. Make a short draft, then inspect the comparison. The script runs a single shot. There is no automatic final or batch.

## Prerequisites

Use the repository Python environment with Pillow and python-dotenv, plus FFmpeg and ffprobe on PATH. Set up [the repo's Colab CLI and Google authentication](../../../human_docs/simulation-infrastructure.md#google-colab--drive-authentication). Each running Colab VM can consume paid units. Grant read access to both [LTX-2.5](https://huggingface.co/Lightricks/LTX-2.5) and [Layout to Render](https://huggingface.co/Lightricks/LTX-2.5-22b-IC-LoRA-Layout-To-Render) on Hugging Face. Set HF_TOKEN locally or in the repo's ignored .env file.

The repo's ColabSession allocates one VM at a time. The local process sends the VM temporary per-file download links and never uploads .env. Treat those links as credentials. The worker downloads about 72.4 GB of official BF16 weights, checks each SHA-256 digest and uses the pinned [native two-stage pipeline](https://docs.ltx.io/open-source-model/vfx-post-production/layout-to-render/). Weights stay on the temporary disk until shutdown. The runner does not mount Drive.

## Example

From the repository root, with the local Nocturne shot and an approved look still available, run

```bash
.venv/bin/python scripts/video/ltx/render_shot.py \
  --playblast output/nocturne2/reel125.mp4 \
  --first-frame output/layout-trial/look-original.png \
  --prompt "Warm sidelighting catches honey-gold braided cords, ivory ceramic guides and brushed steel sheaves against the dark workshop. The camera glides past the pale birch frame and its brick-red spacer." \
  --out output/pulley-review \
  --width 768 --height 320 --frames 113 --gpu G4 A100 L4
```

Use a new output directory each time. Add `--prepare-only` for a local check that needs no network or GPU. The example uses a 2.4:1 aperture. For a 16:9 shot try 1024 × 576. Choose two multiples of 64 matching the original aspect ratio. The script samples the nearest existing frame on the 24 Hz grid, beginning at frame one. It rounds the frame count down to 8k + 1 and saves the zero-based mapping in sample-map.csv. A 65-frame cap makes a shorter test.

An allocation failure can advance to the next listed GPU. A failed inference ends the job. The worker chooses disk or CPU offloading on smaller GPUs. On the first L4 trial with 52 GiB of RAM, disk streaming took about 104 seconds per step even at draft size. Low GPU utilization during reads is expected. Both stages use the layout adapter. LTX receives the look still at index −1 as a guide so it can generate the entire clip, including frame one.

The local process stops the runtime on completion or error, with a 40-minute worker timeout. A backup kernel timer requests disconnection after 45 minutes. If interrupted, check `colab usage` and `colab sessions`. Follow any cleanup command reported by ColabSession.

## Review

Compare the source on the left with the generated result on the right in contact-sheet.png and side-by-side.mp4. The views share timestamps and have no registration or motion compensation. Inspect the full clip for changes to hardware, line count, attachment points, camera trajectory and lighting. Three stills alone cannot establish zero motion drift.

draft.mp4 keeps the generated video packets and drops the generated audio. Use the original score and synchronized motor sounds in the edit. The original model output is draft-model.mp4. Keep shot.json, components.json, invocation.json, the source, the still and the sample map with the experiment.

Run the offline checks with `.venv/bin/python -m pytest -q tests/python/test_ltx_video.py tests/python/test_film_checks.py`.
