from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import Any, Dict, List, Literal, Optional, Sequence, Tuple, Union

import numpy as np


def _axis_value(values: Any, axis: int, default: float) -> float:
    raw = values[axis] if isinstance(values, (list, tuple)) and axis < len(values) else (
        values if isinstance(values, (int, float)) else None
    )
    if raw is None:
        return float(default)
    try:
        return float(raw)
    except (TypeError, ValueError):
        return float(default)


def _scalar_value(value: Any, default: float) -> float:
    if isinstance(value, (list, tuple)):
        return _axis_value(value, 0, default)
    try:
        parsed = float(value)
    except (TypeError, ValueError):
        return float(default)
    return parsed if np.isfinite(parsed) else float(default)


def _axis_array(values: Any, num_axes: int, default: float, *, min_val: Optional[float] = None) -> np.ndarray:
    arr = np.array([_axis_value(values, a, default) if values is not None else float(default) for a in range(num_axes)], dtype=float)
    return np.maximum(arr, min_val) if min_val is not None else arr


def supports_strained_storage(m666: dict) -> bool:
    """Only enable storage automatically on a reported constant-radius model."""
    q = m666.get("Q")
    buildup = q if isinstance(q, (list, tuple)) else (q,)
    return "V" in m666 and bool(buildup) and all(value == 0 for value in buildup)


def _rope_compliance(distance_mm, advantage, guy_mm, stiffness_times_advantage):
    """Axis mm per direction N for the free span and fixed guy together."""
    return (distance_mm * advantage + guy_mm) / stiffness_times_advantage


def _loaded_distance(material_mm, forces_n, home_flex_mm, guy_mm, span_stiffness,
                     stiffness_times_advantage, structural_compliance, guy_excess_n=None):
    """Invert the loaded length law. Only the guy carries the extra drive-side load."""
    tension = np.where(np.isfinite(forces_n) & (forces_n > 0.0), forces_n, 0.0)
    guy_tension = tension if guy_excess_n is None else np.maximum(tension + guy_excess_n, 0.0)
    denom = np.maximum(1.0 - tension / span_stiffness, 1e-9)
    return (material_mm - home_flex_mm + guy_tension * guy_mm / stiffness_times_advantage
            + tension * structural_compliance) / denom


def _storage_ratio(strand_n, flattening_per_n, rope_ea_n, strained):
    """Rest material per nominal drum arc at proximal strand tension (S3/S4)."""
    finite = np.isfinite(strand_n)
    tension = np.where(finite & (strand_n > 0.0), strand_n, 0.0)
    radial = np.maximum(1.0 - tension * flattening_per_n, 0.5)
    axial = 1.0 / (1.0 + tension / rope_ea_n) if strained else 1.0
    return np.where(finite, radial * axial, np.nan)


@dataclass(frozen=True)
class FlexModel:
    """
    Linear spring-based flex (L1), series structural compliance (L3), and drum-storage
    model (S3/S4/S5/S6) matching RRF HangprinterKinematics, Klipper winch, Flex, and
    the native cable solver (`engine.rs`).

    Span elasticity (L1 + L3):
      springK(springLength) = springKPerUnitLength / springLength
      span_ext = F * (springLength / (EA_span * U^2 * N) + C_struct)
      flex = homeFlex - span_ext

    Spool storage (`M666 K`, `M666 V`):
      rho(T_strand) = max(1 - K * T_strand / R^2, 0.5) / (1 + (T_strand / EA_rope if V else 0))
    where `T_strand = F_axis / (U * N)` and `EA_rope = spring_k_per_unit_length` is strictly
    the intrinsic rope axial stiffness (L1). Neither L3 structural compliance nor an effective
    span-stiffness multiplier (`spring_k_multiplier`) ever enters spool storage (S4).
    """

    spring_k_per_unit_length: float
    mechanical_advantage: Sequence[float]
    guy_wire_lengths: Sequence[float]
    lines_per_axis: Sequence[float] = ()
    spring_k_multiplier: Union[float, Sequence[float]] = 1.0
    structural_compliance_mm_per_n: Sequence[float] = ()
    spool_radii_mm: Sequence[float] = ()
    spool_flattening: float = 0.0
    strained_spool_storage: bool = False
    home_tension_n: Sequence[float] = ()
    initial_storage_tension_n: Sequence[float] = ()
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
        structural_compliance_mm_per_n: Optional[Union[float, Sequence[float]]] = None,
        use_intrinsic_storage: bool = False,
    ) -> Optional["FlexModel"]:
        if not isinstance(m666, dict) or num_axes <= 0:
            return None
        spring_k_per_unit_length = _axis_value(m666.get("S"), 0, np.nan)
        if not np.isfinite(spring_k_per_unit_length) or spring_k_per_unit_length <= 0:
            return None

        spool_flattening = max(_scalar_value(m666.get("K"), 0.0), 0.0)
        strained_spool_storage = _scalar_value(m666.get("V"), 0.0) != 0.0 or (
            use_intrinsic_storage and supports_strained_storage(m666)
        )
        # Buildup (Q != 0) is a separate drum model in RRF and excludes K/V.
        q = m666.get("Q")
        buildup = q if isinstance(q, (list, tuple)) else (q,)
        if any(_scalar_value(value, 0.0) != 0.0 for value in buildup):
            spool_flattening, strained_spool_storage = 0.0, False

        def _nonneg_axes(raw: Any) -> Sequence[float]:
            return [max(_axis_value(raw, i, 0.0), 0.0) for i in range(num_axes)] if raw is not None else ()

        raw_struct = (
            structural_compliance_mm_per_n
            if structural_compliance_mm_per_n is not None
            else m666.get("structural_compliance")
        )
        structural_compliance: Sequence[float] = ()
        if raw_struct is not None:
            parsed_struct: List[float] = []
            for i in range(num_axes):
                val = _axis_value(raw_struct, i, np.nan)
                if not np.isfinite(val) or val < 0.0:
                    raise ValueError(f"structural_compliance must be finite and >= 0 (got {val!r} on axis {i})")
                parsed_struct.append(float(val))
            structural_compliance = parsed_struct
        return cls(
            spring_k_per_unit_length=float(spring_k_per_unit_length),
            mechanical_advantage=[_axis_value(m666.get("U"), i, 1.0) for i in range(num_axes)],
            guy_wire_lengths=[_axis_value(m666.get("Y"), i, 0.0) for i in range(num_axes)],
            lines_per_axis=[_axis_value(m666.get("N"), i, 1.0) for i in range(num_axes)],
            spring_k_multiplier=spring_k_multiplier,
            structural_compliance_mm_per_n=structural_compliance,
            spool_radii_mm=[_axis_value(m666.get("R"), i, 0.0) for i in range(num_axes)],
            spool_flattening=float(spool_flattening),
            strained_spool_storage=bool(strained_spool_storage),
            home_tension_n=_nonneg_axes(m666.get("T")),
            initial_storage_tension_n=_nonneg_axes(m666.get("Z")),
        )

    @property
    def has_spool_physics(self) -> bool:
        return bool(self.spool_flattening > 0.0 or self.strained_spool_storage)

    @property
    def has_home_tension(self) -> bool:
        return bool(self.home_tension_n and any(float(t) > 0.0 for t in self.home_tension_n))

    @property
    def has_initial_storage_tension(self) -> bool:
        return bool(
            self.initial_storage_tension_n
            and any(float(t) > 0.0 for t in self.initial_storage_tension_n)
        )

    @property
    def has_structural_compliance(self) -> bool:
        return bool(
            self.structural_compliance_mm_per_n
            and any(float(c) > 0.0 for c in self.structural_compliance_mm_per_n)
        )

    def with_spring_k_multiplier(self, spring_k_multiplier: Union[float, Sequence[float]]) -> "FlexModel":
        return replace(self, spring_k_multiplier=spring_k_multiplier)

    def with_rope_stiffness(self, spring_k_per_unit_length: float) -> "FlexModel":
        return replace(self, spring_k_per_unit_length=float(spring_k_per_unit_length))

    def with_structural_compliance(
        self, structural_compliance_mm_per_n: Sequence[float]
    ) -> "FlexModel":
        return replace(self, structural_compliance_mm_per_n=tuple(float(c) for c in structural_compliance_mm_per_n))

    def rope_stiffness_n(self, axis: int = 0) -> float:
        """Intrinsic axial stiffness EA of the rope material in N (L1 / S4).

        Independent of L3 structural compliance and span-stiffness multipliers.
        """
        _ = axis
        return float(self.spring_k_per_unit_length)

    def structural_compliance(self, axis: int) -> float:
        """Series structural compliance C_struct for `axis` in mm/N (L3)."""
        if not self.structural_compliance_mm_per_n:
            return 0.0
        val = float(_axis_value(self.structural_compliance_mm_per_n, axis, 0.0))
        return val if np.isfinite(val) and val > 0.0 else 0.0

    def effective_stiffness_n(self, axis: int) -> float:
        """Effective span axial stiffness in N used for span stretch transforms only.

        Never use this for S4 strained spool storage; structural compliance and
        fitted machine-span multipliers cannot be wound onto a drum.
        """
        s_mult = float(_axis_value(self.spring_k_multiplier, axis, 1.0))
        return float(self.spring_k_per_unit_length) * max(s_mult, 1e-9)

    def total_span_compliance_mm_per_n(
        self, distance_mm: Union[float, np.ndarray], *, axis: int
    ) -> np.ndarray:
        """Derived total span compliance (mm/N) = L1 rope compliance + L3 structural compliance."""
        dist = np.asarray(distance_mm, dtype=float)
        vec = self._arrays_for(axis + 1)
        rope = _rope_compliance(dist, vec["ma"][axis], vec["guy"][axis], vec["s_eff_ma"][axis])
        return rope + vec["c_struct"][axis]

    def span_compliance_components(
        self, distances_mm: np.ndarray, *, reference_ea_n: float | None = None,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Rope and total axis compliance in mm/N. A shared EA is used for a scalar fit basis."""
        vec = self._arrays_for(distances_mm.shape[1])
        denominator = vec["s_eff_ma"] if reference_ea_n is None else reference_ea_n * vec["ma"]**2 * vec["strands"]
        rope = _rope_compliance(distances_mm, vec["ma"], vec["guy"], denominator)
        return rope, rope + vec["c_struct"]

    def spool_rho(self, tension_n: np.ndarray, *, axis: int) -> np.ndarray:
        """Material rest length stored per nominal geometric drum arc (`rho <= 1`).

        S4 strained spool storage depends strictly on the intrinsic rope stiffness
        `rope_stiffness_n` (L1), never on L3 structural compliance or `spring_k_multiplier`.
        """
        tension_arr = np.asarray(tension_n, dtype=float)
        if not self.has_spool_physics:
            return np.ones_like(tension_arr, dtype=float)

        vec = self._arrays_for(axis + 1)
        ea = vec["ea_rope"][axis]
        strand_n = tension_arr * vec["inv_ma_strands"][axis]
        return _storage_ratio(strand_n, vec["flat_coeff"][axis], ea,
                              self.strained_spool_storage and np.isfinite(ea) and ea > 0.0)

    def home_flex_mm(self, home_distance_mm: float, *, axis: int) -> float:
        """Total elastic + structural extension already present in line `axis` at encoder zero (`M666 T`)."""
        if not self.home_tension_n:
            return 0.0
        t_home = float(_axis_value(self.home_tension_n, axis, 0.0))
        if not np.isfinite(t_home) or t_home <= 0.0:
            return 0.0
        return float(t_home * self.total_span_compliance_mm_per_n(home_distance_mm, axis=axis))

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

        Uses the same spring + series structural compliance model as RRF/Klipper/Flex and
        assumes the measured value corresponds to `distance + flex` (distance minus L1+L3
        extension plus optional homeFlex).
        """
        unstretched_length_mm = np.asarray(unstretched_length_mm, dtype=float)
        tension_n = np.asarray(tension_n, dtype=float)
        if unstretched_length_mm.shape != tension_n.shape:
            raise ValueError("unstretched_length_mm and tension_n must have the same shape")

        vec = self._arrays_for(axis + 1)
        home = self.home_flex_mm(home_distance_mm, axis=axis) if home_distance_mm is not None else 0.0
        return _loaded_distance(unstretched_length_mm, tension_n, home, vec["guy"][axis], vec["s_eff"][axis],
                                vec["s_eff_ma"][axis], vec["c_struct"][axis])

    def _arrays_for(self, num_axes: int) -> Dict[str, np.ndarray]:
        cached = self._vec_cache.get(num_axes)
        if cached is not None:
            return cached
        ma = _axis_array(self.mechanical_advantage, num_axes, 1.0, min_val=1e-9)
        strands = _axis_array(self.lines_per_axis, num_axes, 1.0, min_val=1e-9)
        guy = _axis_array(self.guy_wire_lengths, num_axes, 0.0)
        ea_rope = np.full(num_axes, float(self.spring_k_per_unit_length), dtype=float)
        ea_eff = np.array([self.effective_stiffness_n(a) for a in range(num_axes)], dtype=float)
        c_struct = np.array([self.structural_compliance(a) for a in range(num_axes)], dtype=float)
        s_eff = ea_eff * ma * strands
        inv_ma_strands = 1.0 / (ma * strands)
        radii = _axis_array(self.spool_radii_mm or None, num_axes, 0.0)
        flat_coeff = np.where(
            (self.spool_flattening > 0.0) & np.isfinite(radii) & (radii > 1e-9),
            self.spool_flattening / np.maximum(radii * radii, 1e-18),
            0.0,
        )
        t_home_raw = _axis_array(self.home_tension_n or None, num_axes, 0.0)
        t_home = np.where(np.isfinite(t_home_raw) & (t_home_raw > 0.0), t_home_raw, 0.0)
        t_storage_raw = _axis_array(self.initial_storage_tension_n or None, num_axes, 0.0)
        t_storage = np.where(np.isfinite(t_storage_raw) & (t_storage_raw > 0.0), t_storage_raw, 0.0)
        rho_init = (
            _storage_ratio(t_storage * inv_ma_strands, flat_coeff, ea_rope, self.strained_spool_storage)
            if self.has_spool_physics else np.ones(num_axes, dtype=float)
        )
        vec = {
            "ma": ma, "strands": strands, "guy": guy, "ea_rope": ea_rope, "ea_eff": ea_eff,
            "c_struct": c_struct, "s_eff": s_eff, "s_eff_ma": s_eff * ma,
            "inv_ma_strands": inv_ma_strands, "flat_coeff": flat_coeff,
            "t_home": t_home, "t_initial_storage": t_storage, "rho_init": rho_init,
        }
        self._vec_cache[num_axes] = vec
        return vec

    def proximal_strand_tension_matrix(self, direction_forces_n: np.ndarray) -> np.ndarray:
        """Ideal G2-to-S5 projection of `(P, N)` direction forces onto each drum's proximal strands.

        `T_strand = F_direction / (U * N)`: aligned equal reeving, equal parallel strands and no
        guide loss (B1). This is the declared proxy for command-basis inputs. A proximal strand
        reading is already at this station and must not pass through it.
        """
        f_arr = np.asarray(direction_forces_n, dtype=float)
        return f_arr * self._arrays_for(f_arr.shape[1])["inv_ma_strands"][None, :]

    def spool_rho_matrix(self, tensions_n: np.ndarray) -> np.ndarray:
        """Vectorized `spool_rho` across all axes for a `(P, N)` direction-force matrix."""
        t_arr = np.asarray(tensions_n, dtype=float)
        if not self.has_spool_physics:
            return np.ones_like(t_arr, dtype=float)
        return self.spool_rho_strand_matrix(self.proximal_strand_tension_matrix(t_arr))

    def spool_rho_strand_matrix(self, strand_tensions_n: np.ndarray) -> np.ndarray:
        """Drum storage `rho` from `(P, N)` proximal strand tensions, without projection."""
        t_arr = np.asarray(strand_tensions_n, dtype=float)
        if not self.has_spool_physics:
            return np.ones_like(t_arr, dtype=float)
        vec = self._arrays_for(t_arr.shape[1])
        return _storage_ratio(t_arr, vec["flat_coeff"], vec["ea_rope"], self.strained_spool_storage)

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
        home_flex = 0.0
        if home_distance_mm is not None and self.has_home_tension:
            hd = np.asarray(home_distance_mm, dtype=float)
            home_flex = vec["t_home"] * (_rope_compliance(hd, vec["ma"], vec["guy"], vec["s_eff_ma"]) + vec["c_struct"])
        return _loaded_distance(mat, t_arr, home_flex, vec["guy"], vec["s_eff"], vec["s_eff_ma"],
                                vec["c_struct"], guy_excess_n)


# Adjacent coils whose rho differs by at most this are merged, conserving material, as
# `SPOOL_COIL_MERGE_TOL` in `engine.rs` does.
SPOOL_COIL_MERGE_TOL = 1e-6
SPOOL_MAX_COILS = 256


def _clamp_rho(rho: float) -> float:
    val = float(rho)
    if not math.isfinite(val):
        return float("nan")
    return min(max(val, 1e-6), 1.0)


class SpoolStack:
    """One axis's drum storage, matching `spool_history.h` and Rust `SpoolEnd` (`engine.rs`).

    Lengths are encoder line-length changes in axis units, positive when paid out. At encoder
    zero the drum holds an unlimited prewound base at `rho_init` material per unit of arc,
    `rho(M666 Z)` (default `0 N` -> `rho_init = 1.0`), independent of `M666 T`. Winding lays a
    coil at the spool-side tension of that moment; paying out unwinds the newest coil first,
    then the base.
    """

    def __init__(self, rho_init: float = 1.0, *, max_coils: Optional[int] = SPOOL_MAX_COILS):
        clamped = _clamp_rho(rho_init)
        self.rho_init = clamped if math.isfinite(clamped) else 1.0
        self.max_coils = None if max_coils is None else max(int(max_coils), 1)
        self.coils: List[List[float]] = []  # [arc_geom_mm, rho], newest last
        self.length_mm = 0.0
        self.material_mm = 0.0

    def _merge_pair(self, idx: int, add_geom: float, rho: float) -> None:
        arc, coil_rho = self.coils[idx]
        total = arc + add_geom
        self.coils[idx] = [total, (arc * coil_rho + add_geom * rho) / total if total > 0.0 else coil_rho]

    def _push_wind(self, add_geom: float, rho: float) -> None:
        add_geom, rho = float(add_geom), _clamp_rho(rho)
        if not math.isfinite(add_geom) or not math.isfinite(rho) or not (add_geom > 0.0):
            return
        if self.coils and abs(self.coils[-1][1] - rho) <= SPOOL_COIL_MERGE_TOL:
            self._merge_pair(-1, add_geom, rho)
            return
        if self.max_coils is None or len(self.coils) < self.max_coils:
            self.coils.append([add_geom, rho])
            return
        cap = len(self.coils)
        diffs = [abs(self.coils[k][1] - self.coils[k + 1][1]) for k in range(cap - 1)]
        diffs.append(abs(self.coils[cap - 1][1] - rho))
        best = min(range(cap), key=diffs.__getitem__)
        if best == cap - 1:
            self._merge_pair(-1, add_geom, rho)
        else:
            a1, r1 = self.coils.pop(best + 1)
            self._merge_pair(best, a1, r1)
            self.coils.append([add_geom, rho])

    def _unwind_preview(self, delta: float, rho_now: float, *, from_rest: bool) -> float:
        if delta == 0.0:
            return 0.0
        if delta < 0.0:
            return delta / rho_now if from_rest else delta * rho_now
        rem, out = delta, 0.0
        for arc, coil_rho in reversed(self.coils):
            cap = arc * coil_rho if from_rest else arc
            if not (cap > 0.0) or not (arc > 0.0):
                continue
            if rem <= cap:
                out += (arc * (rem / cap)) if from_rest else (rem * coil_rho)
                return out
            out += arc if from_rest else arc * coil_rho
            rem -= cap
        return out + (rem / self.rho_init if from_rest else rem * self.rho_init)

    def preview_enc(self, target_rest_mm: float, rho_now: float) -> float:
        """Return encoder position for `target_rest_mm` without mutating stack."""
        target_rest, rho_now = float(target_rest_mm), _clamp_rho(rho_now)
        if not math.isfinite(target_rest) or not math.isfinite(rho_now):
            return float("nan")
        return self.length_mm + self._unwind_preview(target_rest - self.material_mm, rho_now, from_rest=True)

    def preview_rest(self, target_enc_mm: float, rho_now: float) -> float:
        """Return rest material position for `target_enc_mm` without mutating stack."""
        target_enc, rho_now = float(target_enc_mm), _clamp_rho(rho_now)
        if not math.isfinite(target_enc) or not math.isfinite(rho_now):
            return float("nan")
        return self.material_mm + self._unwind_preview(target_enc - self.length_mm, rho_now, from_rest=False)

    def commit_rest(self, target_rest_mm: float, rho_now: float) -> float:
        """Commit a step to `target_rest_mm` at current `rho_now` and return `target_enc_mm`."""
        target_rest, rho_now = float(target_rest_mm), _clamp_rho(rho_now)
        target_enc = self.preview_enc(target_rest, rho_now)
        if not math.isfinite(target_enc):
            return float("nan")
        d_rest = target_rest - self.material_mm
        if d_rest < 0.0:
            self._push_wind(self.length_mm - target_enc, rho_now)
        elif d_rest > 0.0:
            rem = d_rest
            while rem > 0.0 and self.coils:
                arc, coil_rho = self.coils[-1]
                rest_cap = arc * coil_rho
                if not (rest_cap > 0.0) or not (arc > 0.0) or rem >= rest_cap:
                    rem -= max(rest_cap, 0.0) if (rest_cap > 0.0 and arc > 0.0) else 0.0
                    self.coils.pop()
                else:
                    new_arc = arc * ((rest_cap - rem) / rest_cap)
                    if new_arc > 0.0:
                        self.coils[-1][0] = new_arc
                    else:
                        self.coils.pop()
                    rem = 0.0
        self.length_mm, self.material_mm = target_enc, target_rest
        return target_enc

    def move(self, length_mm: float, rho: float) -> None:
        """Move the encoder to `length_mm`, winding any take-up at `rho`."""
        target_enc, rho = float(length_mm), _clamp_rho(rho)
        target_rest = self.preview_rest(target_enc, rho)
        if not math.isfinite(target_rest):
            return
        step = target_enc - self.length_mm
        if step < 0.0:
            self._push_wind(-step, rho)
        elif step > 0.0:
            rem = step
            while rem > 0.0 and self.coils:
                arc, _ = self.coils[-1]
                if rem < arc:
                    self.coils[-1][0] = arc - rem
                    rem = 0.0
                else:
                    rem -= arc
                    self.coils.pop()
        self.length_mm, self.material_mm = target_enc, target_rest

    @property
    def correction_mm(self) -> float:
        """Unstretched material paid out minus encoder length change."""
        return self.material_mm - self.length_mm


ForceStation = Literal["direction_force", "proximal_strand"]
ReplayStart = Literal["prewound", "unknown"]
SPOOL_FORCE_STATIONS: Tuple[ForceStation, ...] = ("direction_force", "proximal_strand")
SPOOL_REPLAY_STARTS: Tuple[ReplayStart, ...] = ("prewound", "unknown")


@dataclass(frozen=True)
class MaterialReplay:
    """Drum material coordinate after replayed encoder motion (S5/S6), the one Autocal payout law.

    All arrays are `(Q, N)`: one row per requested row end, one column per axis. `length_mm` is the
    encoder line-length change and `material_mm` the unstretched rest material paid out, both positive
    outwards and measured from the replay's start reference. `unknown_payout_mm` is the cumulative
    encoder payout that unwound storage whose winding tension the replay never saw; it is converted
    1:1 (the legacy fallback). Its rest increment errs by at most `(1 - rho)` times that arc, `rho`
    being the drum's true storage density there.
    """

    length_mm: np.ndarray
    material_mm: np.ndarray
    unknown_payout_mm: np.ndarray

    @property
    def correction_mm(self) -> np.ndarray:
        """Unstretched material paid out minus encoder length change."""
        return self.material_mm - self.length_mm

    @property
    def history_known(self) -> np.ndarray:
        return self.unknown_payout_mm == 0.0


def replay_spool_material(
    model: FlexModel,
    lengths_mm: np.ndarray,
    tensions_n: np.ndarray,
    row_ends: np.ndarray,
    *,
    force_station: ForceStation,
    start: ReplayStart = "prewound",
) -> MaterialReplay:
    """Replay `(R, N)` encoder rows through one `SpoolStack` per axis and report material at `row_ends`.

    Every Autocal consumer of drum storage goes through here, so equal motion, force and start state
    give an equal rest increment. Inputs are explicit:

    - motion: `lengths_mm`, encoder line-length rows in collection order. A non-finite length leaves
      that axis unchanged.
    - force basis: `tensions_n[r]` is the force the motion into row `r` winds at. `force_station` names
      it: `"direction_force"` (G2 basis, projected ideally by `FlexModel.proximal_strand_tension_matrix`)
      or `"proximal_strand"` (tension on one strand at the drum, used as is).
    - intrinsic EA (L1) and every other storage parameter: `model`; pass
      `model.with_rope_stiffness(ea)` to replay at a candidate EA.
    - start state: `"prewound"` starts at encoder zero on the S6 base `rho(M666 Z)`, the state the
      collector's trace starts in, so all history is known. `"unknown"` starts at each axis's first
      finite row on a drum of unknown history: payout past what the replay wound is counted in
      `unknown_payout_mm` and paid out 1:1.
    """
    if force_station not in SPOOL_FORCE_STATIONS:
        raise ValueError(f"force_station must be one of {SPOOL_FORCE_STATIONS}, got {force_station!r}")
    if start not in SPOOL_REPLAY_STARTS:
        raise ValueError(f"start must be one of {SPOOL_REPLAY_STARTS}, got {start!r}")
    lengths = np.asarray(lengths_mm, dtype=float)
    ends = np.asarray(row_ends, dtype=int)
    num_axes = lengths.shape[1] if lengths.ndim == 2 else 0
    shape = (ends.size, num_axes)
    out_length, out_material, out_unknown = np.zeros(shape), np.zeros(shape), np.zeros(shape)
    if not lengths.size:
        return MaterialReplay(out_length, out_material, out_unknown)
    unknown_start = start == "unknown"
    if model.has_spool_physics:
        tensions = np.asarray(tensions_n, dtype=float)
        rho = (model.spool_rho_strand_matrix(tensions) if force_station == "proximal_strand"
               else model.spool_rho_matrix(tensions))
        rho_init = np.ones(num_axes) if unknown_start else model._arrays_for(num_axes)["rho_init"]
    else:
        rho = np.ones_like(lengths)
        rho_init = np.ones(num_axes)
    stacks = [SpoolStack(r) for r in rho_init]
    started = [not unknown_start] * num_axes
    unknown = np.zeros(num_axes)
    done = 0
    for index in np.argsort(ends, kind="stable"):
        for row in range(done, ends[index]):
            for axis, stack in enumerate(stacks):
                if not np.isfinite(lengths[row, axis]):
                    continue
                target = float(lengths[row, axis])
                if not started[axis]:
                    stack.length_mm = stack.material_mm = target
                    started[axis] = True
                    continue
                if not model.has_spool_physics:
                    stack.length_mm = stack.material_mm = target
                    continue
                de = target - stack.length_mm
                rho_val = float(rho[row, axis])
                if not np.isfinite(rho_val):
                    if de < 0.0:
                        raise ValueError(
                            f"Missing/non-finite spool tension on winding row {row}, "
                            f"axis {axis} (d_enc={de:.6f} mm); cannot synthesize 0 N drum storage."
                        )
                    rho_val = stack.rho_init
                if unknown_start and de > 0.0:
                    unknown[axis] += max(de - sum(arc for arc, _ in stack.coils), 0.0)
                stack.move(target, rho_val)
        done = max(done, ends[index])
        out_length[index] = [stack.length_mm for stack in stacks]
        out_material[index] = [stack.material_mm for stack in stacks]
        out_unknown[index] = unknown
    return MaterialReplay(out_length, out_material, out_unknown)


def spool_trace_corrections(
    model: FlexModel,
    lengths_mm: np.ndarray,
    tensions_n: np.ndarray,
    row_ends: np.ndarray,
    *,
    force_station: ForceStation,
) -> np.ndarray:
    """Storage correction `material - length` (mm) on every axis after each `row_ends[q]` trace rows.

    The collector trace starts prewound at encoder zero; see `replay_spool_material` for the inputs.
    The motion into a row winds at that row's tension, the force in effect when it was read.
    """
    return replay_spool_material(model, lengths_mm, tensions_n, row_ends, force_station=force_station,
                                 start="prewound").correction_mm
