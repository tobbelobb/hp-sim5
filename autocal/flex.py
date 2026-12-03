from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Union

import numpy as np


def _axis_value(values: Any, axis: int, default: float) -> float:
    if values is None:
        return float(default)
    if isinstance(values, (int, float)):
        try:
            return float(values)
        except Exception:
            return float(default)
    if isinstance(values, (list, tuple)) and axis < len(values):
        try:
            return float(values[axis])
        except Exception:
            return float(default)
    return float(default)


def _scalar_value(value: Any, default: float) -> float:
    if value is None:
        return float(default)
    if isinstance(value, (list, tuple)):
        return _axis_value(value, 0, default)
    try:
        parsed = float(value)
    except (TypeError, ValueError):
        return float(default)
    return parsed if np.isfinite(parsed) else float(default)


@dataclass(frozen=True)
class FlexModel:
    """
    Linear spring-based flex and drum-storage model matching RRF HangprinterKinematics
    and the native cable solver (`engine.rs`).

    Span elasticity (RRF):
      springK(springLength) = springKPerUnitLength / springLength
      flex = -F * springLength / (springKPerUnitLength * U**2 * N) + homeFlex

    Spool storage (`M666 K`, `M666 V`):
      rho(T_strand) = max(1 - K * T_strand / R^2, 0.5) / (1 + (T_strand / EA if V else 0))
    where `T_strand = F_axis / (U * N)`. Each mm of nominal drum rotation winds/unwinds
    `rho` mm of unstretched cable material.
    """

    spring_k_per_unit_length: float
    mechanical_advantage: Sequence[float]
    guy_wire_lengths: Sequence[float]
    lines_per_axis: Sequence[float] = ()
    spring_k_multiplier: Union[float, Sequence[float]] = 1.0
    spool_radii_mm: Sequence[float] = ()
    spool_flattening: float = 0.0
    strained_spool_storage: bool = False
    home_tension_n: Sequence[float] = ()
    _vec_cache: Dict[int, Dict[str, np.ndarray]] = field(
        default_factory=dict, init=False, repr=False, compare=False
    )

    @classmethod
    def from_m666(
        cls,
        m666: Optional[dict],
        *,
        num_axes: int,
        spring_k_multiplier: Union[float, Sequence[float]] = 1.0,
    ) -> Optional["FlexModel"]:
        if not isinstance(m666, dict):
            return None
        if num_axes <= 0:
            return None

        s = m666.get("S")
        u = m666.get("U")
        y = m666.get("Y")

        spring_k_per_unit_length = _axis_value(s, 0, np.nan)
        if not np.isfinite(spring_k_per_unit_length) or spring_k_per_unit_length <= 0:
            return None

        mechanical_advantage = [_axis_value(u, i, 1.0) for i in range(num_axes)]
        guy_wire_lengths = [_axis_value(y, i, 0.0) for i in range(num_axes)]
        spool_radii = [_axis_value(m666.get("R"), i, 0.0) for i in range(num_axes)]
        spool_flattening = max(_scalar_value(m666.get("K"), 0.0), 0.0)
        strained_spool_storage = _scalar_value(m666.get("V"), 0.0) != 0.0
        # Buildup (Q != 0) is a separate drum model in RRF and excludes K/V.
        buildup = _scalar_value(m666.get("Q"), 0.0)
        if abs(buildup) > 1e-12:
            spool_flattening = 0.0
            strained_spool_storage = False
        raw_t = m666.get("T")
        home_tension = (
            [max(_axis_value(raw_t, i, 0.0), 0.0) for i in range(num_axes)]
            if raw_t is not None
            else ()
        )
        return cls(
            spring_k_per_unit_length=float(spring_k_per_unit_length),
            mechanical_advantage=mechanical_advantage,
            guy_wire_lengths=guy_wire_lengths,
            lines_per_axis=[_axis_value(m666.get("N"), i, 1.0) for i in range(num_axes)],
            spring_k_multiplier=spring_k_multiplier,
            spool_radii_mm=spool_radii,
            spool_flattening=float(spool_flattening),
            strained_spool_storage=bool(strained_spool_storage),
            home_tension_n=home_tension,
        )

    @property
    def has_spool_physics(self) -> bool:
        return bool(self.spool_flattening > 0.0 or self.strained_spool_storage)

    @property
    def has_home_tension(self) -> bool:
        return bool(self.home_tension_n and any(float(t) > 0.0 for t in self.home_tension_n))

    def with_spring_k_multiplier(self, spring_k_multiplier: Union[float, Sequence[float]]) -> "FlexModel":
        return FlexModel(
            spring_k_per_unit_length=self.spring_k_per_unit_length,
            mechanical_advantage=self.mechanical_advantage,
            guy_wire_lengths=self.guy_wire_lengths,
            lines_per_axis=self.lines_per_axis,
            spring_k_multiplier=spring_k_multiplier,
            spool_radii_mm=self.spool_radii_mm,
            spool_flattening=self.spool_flattening,
            strained_spool_storage=self.strained_spool_storage,
            home_tension_n=self.home_tension_n,
        )

    def effective_stiffness_n(self, axis: int) -> float:
        s_mult = float(_axis_value(self.spring_k_multiplier, axis, 1.0))
        return float(self.spring_k_per_unit_length) * max(s_mult, 1e-9)

    def spool_rho(self, tension_n: np.ndarray, *, axis: int) -> np.ndarray:
        """Material rest length stored per nominal geometric drum arc (`rho <= 1`)."""
        tension_arr = np.asarray(tension_n, dtype=float)
        if not self.has_spool_physics:
            return np.ones_like(tension_arr, dtype=float)

        ma = max(float(_axis_value(self.mechanical_advantage, axis, 1.0)), 1e-9)
        strands = max(float(_axis_value(self.lines_per_axis, axis, 1.0)), 1e-9)
        tension = np.where(np.isfinite(tension_arr) & (tension_arr > 0.0), tension_arr, 0.0)
        t_strand = tension / (ma * strands)

        radius = float(_axis_value(self.spool_radii_mm, axis, 0.0)) if self.spool_radii_mm else 0.0
        if self.spool_flattening > 0.0 and np.isfinite(radius) and radius > 1e-9:
            r_scale = np.maximum(1.0 - self.spool_flattening * t_strand / (radius * radius), 0.5)
        else:
            r_scale = np.ones_like(t_strand)

        if self.strained_spool_storage:
            ea_eff = self.effective_stiffness_n(axis)
            s_scale = 1.0 / (1.0 + t_strand / ea_eff)
        else:
            s_scale = np.ones_like(t_strand)
        return r_scale * s_scale

    def home_flex_mm(self, home_distance_mm: float, *, axis: int) -> float:
        """Elastic extension already present in line `axis` at encoder zero (`M666 T`)."""
        if not self.home_tension_n:
            return 0.0
        t_home = float(_axis_value(self.home_tension_n, axis, 0.0))
        if not np.isfinite(t_home) or t_home <= 0.0:
            return 0.0
        ma = max(float(_axis_value(self.mechanical_advantage, axis, 1.0)), 1e-9)
        guy = float(_axis_value(self.guy_wire_lengths, axis, 0.0))
        strands = max(float(_axis_value(self.lines_per_axis, axis, 1.0)), 1e-9)
        s_eff = self.effective_stiffness_n(axis) * ma * strands
        return float(t_home * (float(home_distance_mm) * ma + guy) / (s_eff * ma))

    def corrected_distance_mm(
        self,
        unstretched_length_mm: np.ndarray,
        tension_n: np.ndarray,
        *,
        axis: int,
        home_distance_mm: Optional[float] = None,
    ) -> np.ndarray:
        """
        Convert an 'unstretched/material' absolute length (mm) into a geometric distance (mm).

        Uses the same spring model as RRF and assumes the measured value corresponds
        to RRF's `distance + flex` (i.e. distance minus extension plus optional homeFlex).
        """
        unstretched_length_mm = np.asarray(unstretched_length_mm, dtype=float)
        tension_n = np.asarray(tension_n, dtype=float)
        if unstretched_length_mm.shape != tension_n.shape:
            raise ValueError("unstretched_length_mm and tension_n must have the same shape")

        ma = max(float(_axis_value(self.mechanical_advantage, axis, 1.0)), 1e-9)
        guy = float(_axis_value(self.guy_wire_lengths, axis, 0.0))
        strands = max(float(_axis_value(self.lines_per_axis, axis, 1.0)), 1e-9)
        s_eff = self.effective_stiffness_n(axis) * ma * strands

        tension = np.where(np.isfinite(tension_n) & (tension_n > 0.0), tension_n, 0.0)
        home_flex = (
            self.home_flex_mm(home_distance_mm, axis=axis)
            if home_distance_mm is not None and self.has_home_tension
            else 0.0
        )

        # Solve for distance in:
        #   l_meas = d + flex(d) = d - F * (d*ma + guy) / (S_eff * ma) + home_flex
        # => d * (1 - F/S_eff) = l_meas - home_flex + F*guy/(S_eff*ma)
        denom = 1.0 - (tension / s_eff)
        denom = np.where(denom > 1e-9, denom, 1e-9)
        return (unstretched_length_mm - home_flex + (tension * guy) / (s_eff * ma)) / denom

    def _arrays_for(self, num_axes: int) -> Dict[str, np.ndarray]:
        cached = self._vec_cache.get(num_axes)
        if cached is not None:
            return cached
        ma = np.array([max(_axis_value(self.mechanical_advantage, a, 1.0), 1e-9) for a in range(num_axes)], dtype=float)
        strands = np.array([max(_axis_value(self.lines_per_axis, a, 1.0), 1e-9) for a in range(num_axes)], dtype=float)
        guy = np.array([_axis_value(self.guy_wire_lengths, a, 0.0) for a in range(num_axes)], dtype=float)
        ea_eff = np.array([self.effective_stiffness_n(a) for a in range(num_axes)], dtype=float)
        s_eff = ea_eff * ma * strands
        inv_ma_strands = 1.0 / (ma * strands)
        radii = np.array(
            [_axis_value(self.spool_radii_mm, a, 0.0) if self.spool_radii_mm else 0.0 for a in range(num_axes)],
            dtype=float,
        )
        flat_coeff = np.where(
            (self.spool_flattening > 0.0) & np.isfinite(radii) & (radii > 1e-9),
            self.spool_flattening / np.maximum(radii * radii, 1e-18),
            0.0,
        )
        t_home_raw = np.array(
            [_axis_value(self.home_tension_n, a, 0.0) if self.home_tension_n else 0.0 for a in range(num_axes)],
            dtype=float,
        )
        t_home = np.where(np.isfinite(t_home_raw) & (t_home_raw > 0.0), t_home_raw, 0.0)
        vec = {
            "ma": ma,
            "strands": strands,
            "guy": guy,
            "ea_eff": ea_eff,
            "s_eff": s_eff,
            "s_eff_ma": s_eff * ma,
            "inv_ma_strands": inv_ma_strands,
            "flat_coeff": flat_coeff,
            "t_home": t_home,
        }
        if self.has_spool_physics:
            t_strand_h = t_home * inv_ma_strands
            r_h = np.maximum(1.0 - t_strand_h * flat_coeff, 0.5) if self.spool_flattening > 0.0 else 1.0
            s_h = (1.0 / (1.0 + t_strand_h / ea_eff)) if self.strained_spool_storage else 1.0
            vec["rho_init"] = np.asarray(r_h * s_h, dtype=float)
        else:
            vec["rho_init"] = np.ones(num_axes, dtype=float)
        self._vec_cache[num_axes] = vec
        return vec

    def spool_rho_matrix(self, tensions_n: np.ndarray) -> np.ndarray:
        """Vectorized `spool_rho` across all axes for a `(P, N)` tension matrix."""
        t_arr = np.asarray(tensions_n, dtype=float)
        if not self.has_spool_physics:
            return np.ones_like(t_arr, dtype=float)
        vec = self._arrays_for(t_arr.shape[1])
        tension = np.where(np.isfinite(t_arr) & (t_arr > 0.0), t_arr, 0.0)
        t_strand = tension * vec["inv_ma_strands"][None, :]
        r_scale = (
            np.maximum(1.0 - t_strand * vec["flat_coeff"][None, :], 0.5)
            if self.spool_flattening > 0.0
            else 1.0
        )
        s_scale = (
            1.0 / (1.0 + t_strand / vec["ea_eff"][None, :])
            if self.strained_spool_storage
            else 1.0
        )
        return np.asarray(r_scale * s_scale, dtype=float)

    def corrected_distance_matrix(
        self,
        unstretched_length_mm: np.ndarray,
        tensions_n: np.ndarray,
        *,
        home_distance_mm: Optional[np.ndarray] = None,
        guy_excess_n: Optional[np.ndarray] = None,
    ) -> np.ndarray:
        """Vectorized `corrected_distance_mm` across all axes for `(P, N)` matrices.

        `guy_excess_n` is the spool-side tension the guy wire carries beyond `tensions_n`
        (sheave friction), in axis-force units.
        """
        mat = np.asarray(unstretched_length_mm, dtype=float)
        t_arr = np.asarray(tensions_n, dtype=float)
        vec = self._arrays_for(mat.shape[1])
        tension = np.where(np.isfinite(t_arr) & (t_arr > 0.0), t_arr, 0.0)
        if home_distance_mm is not None and self.has_home_tension:
            hd = np.asarray(home_distance_mm, dtype=float)
            home_flex = (vec["t_home"] * (hd * vec["ma"] + vec["guy"]) / vec["s_eff_ma"])[None, :]
        else:
            home_flex = 0.0
        guy_tension = tension if guy_excess_n is None else np.maximum(tension + guy_excess_n, 0.0)
        denom = np.maximum(1.0 - tension / vec["s_eff"][None, :], 1e-9)
        return (mat - home_flex + (guy_tension * vec["guy"][None, :]) / vec["s_eff_ma"][None, :]) / denom


class SpoolStack:
    """One axis's drum storage, mirroring the simulator's `SpoolEnd` (`engine.rs`).

    Lengths are encoder line-length changes in axis units, positive when paid out. At encoder
    zero the drum holds `base_arc_mm` of prewound rope at `rho_init` material per unit of arc,
    `rho(M666 T)`, the counterpart of the simulator's `cablePath:initialStorageTension` (0 N by
    default). Winding lays a coil at the spool-side tension of that moment; paying out unwinds the
    newest coil first, then the base. Paying out past the base leaves a deficit at `rho_init`,
    which later winding refills at `rho_init` before it lays new coils, as `SpoolEnd` does.
    """

    def __init__(self, rho_init: float = 1.0, base_arc_mm: float = float("inf")):
        self.rho_init = float(rho_init)
        self.base_arc_mm = float(base_arc_mm)  # negative: deficit below the base
        self.coils: List[List[float]] = []  # [arc, rho], newest last
        self.length_mm = 0.0
        self.material_mm = 0.0

    def move(self, length_mm: float, rho: float) -> None:
        """Move the encoder to `length_mm`, winding any take-up at `rho`."""
        step = float(length_mm) - self.length_mm
        self.length_mm = float(length_mm)
        if step < 0.0:
            refill = min(-step, max(-self.base_arc_mm, 0.0)) if not self.coils else 0.0
            self.base_arc_mm += refill
            self.material_mm -= refill * self.rho_init
            step += refill
            if step == 0.0:
                return
            self.material_mm += step * rho
            if self.coils and abs(self.coils[-1][1] - rho) < 1e-12:
                self.coils[-1][0] -= step
            else:
                self.coils.append([-step, float(rho)])
            return
        while step > 0.0 and self.coils:
            arc, coil_rho = self.coils[-1]
            taken = min(step, arc)
            self.material_mm += taken * coil_rho
            step -= taken
            if taken < arc:
                self.coils[-1][0] = arc - taken
            else:
                self.coils.pop()
        self.base_arc_mm -= step
        self.material_mm += step * self.rho_init

    @property
    def correction_mm(self) -> float:
        """Unstretched material paid out minus encoder length change."""
        return self.material_mm - self.length_mm


def spool_trace_corrections(
    model: FlexModel,
    lengths_mm: np.ndarray,
    tensions_n: np.ndarray,
    row_ends: np.ndarray,
    base_arc_mm: float = float("inf"),
) -> np.ndarray:
    """Storage correction `material - length` (mm) on every axis after each `row_ends[q]` trace rows.

    `lengths_mm` and spool-side `tensions_n` are `(R, N)` trace rows in collection order.
    The motion into a row winds at that row's tension, the force in effect when it was read.
    Rows with a non-finite length leave that axis unchanged.
    """
    lengths = np.asarray(lengths_mm, dtype=float)
    ends = np.asarray(row_ends, dtype=int)
    result = np.zeros((ends.size, lengths.shape[1]))
    if not model.has_spool_physics or not lengths.size:
        return result
    rho = model.spool_rho_matrix(np.asarray(tensions_n, dtype=float))
    stacks = [SpoolStack(r, base_arc_mm) for r in model._arrays_for(lengths.shape[1])["rho_init"]]
    done = 0
    for index in np.argsort(ends, kind="stable"):
        for row in range(done, ends[index]):
            for axis, stack in enumerate(stacks):
                if np.isfinite(lengths[row, axis]):
                    stack.move(lengths[row, axis], rho[row, axis])
        done = max(done, ends[index])
        result[index] = [stack.correction_mm for stack in stacks]
    return result
