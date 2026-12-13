"""Convert collector travel to cable travel for a known firmware buildup factor."""
from dataclasses import dataclass, replace

import numpy as np

from autocal.pose_observations import dataset_line_lengths
from autocal.spool_model import linear_travel_mm, payout_mm


@dataclass(frozen=True)
class JointTravel:
    """The collector uses linear motor travel even when payout is nonlinear.

    For x = motor angle times the home scale, expanding WinchSpoolModel
    about encoder zero gives L = x - U O Q x²/(4 R²). Use the increasing
    branch in both directions. Neither the encoder phase nor the recorded
    command changes when converting a range.
    """

    curvature: np.ndarray | None = None

    @classmethod
    def from_dataset(cls, dataset):
        line = dataset["config"].get("m666_before_data_collection") or {}
        try:
            q = float(line.get("Q", 0.))
        except (ValueError, TypeError) as error:
            raise ValueError("Joint buildup requires one finite Q for all spools") from error
        if q == 0:
            return cls()
        n = dataset["num_anchors"]
        radius, advantage, lines = [np.broadcast_to(np.asarray(line.get(key), dtype=float), (n,))
                                    for key in ("R", "U", "O")]
        params = np.array([radius, advantage, lines])
        if not np.isfinite(q) or q < 0 or not np.all(np.isfinite(params) & (params > 0)):
            raise ValueError("Known spool buildup needs finite Q and positive R, U and O on every axis")
        if np.any(lines != 1) or line.get("K") or line.get("V"):
            raise ValueError("Joint buildup needs one line per spool and K0 V0")
        return cls(advantage * lines * q / (4 * radius**2))

    def payout(self, base, axes=None):
        if self.curvature is None:
            return base
        x = np.asarray(base, dtype=float)
        k = self.curvature if axes is None else self.curvature[axes]
        if np.any(2 * k * x >= 1):
            raise ValueError("Encoder travel exceeds the available spool radius")
        return payout_mm(x, k)

    def collector(self, lengths, axis):
        """Stable inverse for force table abscissae, including near zero."""
        if self.curvature is None:
            return lengths
        lengths = np.asarray(lengths, dtype=float)
        radicand = 1 - 4 * self.curvature[axis] * lengths
        if not np.all(radicand > 0):
            raise ValueError("Force profile exceeds the available spool radius")
        return linear_travel_mm(lengths, self.curvature[axis])

    def place(self, cfg):
        if self.curvature is None:
            return cfg
        values = self.payout(cfg.fixed_deltas_mm, list(cfg.fixed_anchors))
        return replace(cfg, fixed_deltas_mm=tuple(map(float, values)))


def joint_ranges(dataset, *, use_noise_mean=True):
    ranges = dataset_line_lengths(dataset, use_noise_mean=use_noise_mean)
    # Transform after adding the measured fixed-line deviations. Missing
    # extra sensors remain missing.
    ranges["lengths_mm"] = JointTravel.from_dataset(dataset).payout(ranges["lengths_mm"])
    return ranges
