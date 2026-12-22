# /// script
# requires-python = ">=3.10,<3.14"
# dependencies = ["kokoro-onnx", "scipy"]
# ///
"""Make hp-sim-3d/app/sound/skippedStep.wav, the voice that reports missed steps.

The voice is synthetic: "af_heart" of Kokoro-82M (Apache 2.0). Download
kokoro-v1.0.int8.onnx and voices-v1.0.bin from
https://github.com/thewh1teagle/kokoro-onnx/releases/tag/model-files-v1.0 and run

    uv run scripts/make_skipped_step_voice.py MODEL_DIR hp-sim-3d/app/sound/skippedStep.wav
"""
import sys
from pathlib import Path

import numpy as np
from kokoro_onnx import Kokoro
from scipy.io import wavfile
from scipy.signal import butter, lfilter, sosfiltfilt


def polish(x, rate):
    """Trim, even out the syllables and set the level, so it carries over the motors."""
    x = sosfiltfilt(butter(2, 90, "high", fs=rate, output="sos"), x)
    loud = np.flatnonzero(np.abs(x) > 0.01 * np.abs(x).max())
    x = x[max(0, loud[0] - int(0.01 * rate)):loud[-1] + int(0.04 * rate)]
    # Zero-phase 3:1 compression of the smoothed level.
    smooth = 1 - np.exp(-1 / (0.012 * rate))
    power = lfilter([smooth], [1, smooth - 1], x**2)
    power = lfilter([smooth], [1, smooth - 1], power[::-1])[::-1]
    level = np.sqrt(power / power.max())
    x = x * np.maximum(level, 0.18) ** (1 / 3 - 1)
    fade_in, fade_out = int(0.004 * rate), int(0.03 * rate)
    x[:fade_in] *= np.linspace(0, 1, fade_in)
    x[-fade_out:] *= np.linspace(1, 0, fade_out)
    return 0.89 * x / np.abs(x).max()


if __name__ == "__main__":
    models, output = Path(sys.argv[1]), sys.argv[2]
    kokoro = Kokoro(str(models / "kokoro-v1.0.int8.onnx"), str(models / "voices-v1.0.bin"))
    voice, rate = kokoro.create("Skipped step.", voice="af_heart", speed=1.0, lang="en-us")
    wavfile.write(output, rate, np.round(polish(voice, rate) * 32767).astype(np.int16))
