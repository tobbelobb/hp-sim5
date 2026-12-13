"""Change only the delayed-extension basis on the same six HP5r profiles."""
import json
from pathlib import Path
import sys
from unittest.mock import patch

import numpy as np

from autocal import closure_history as history
from replay import score


def endpoint(span_mm, strain, time_ms):
    # Same pair of time filters, but assign the resulting strain to today's
    # whole span, erasing the free length at which each change occurred.
    return span_mm * integral(np.ones_like(span_mm), strain, time_ms)


def peak(span_mm, strain, time_ms):
    return span_mm * np.maximum.accumulate(strain, axis=0)


integral = history.retained_extension_mm
if __name__ == "__main__":
    folder = Path(sys.argv[1]) / "hangprinter_5_pulley_reduced_hyst_stickslip"
    for basis, recovery in ((peak, 60.), (endpoint, 60.), (integral, 30.), (integral, 60.), (integral, 120.)):
        with patch.object(history, "retained_extension_mm", basis), patch.object(history, "RECOVERY_S", recovery):
            for row in score(folder):
                if row["profiles"] == 6 and row["model"] == "both":
                    row.update(basis=basis.__name__, recovery_s=None if basis is peak else recovery)
                    print(json.dumps(row, allow_nan=False), flush=True)
                    break
