"""Static force balance and the point-wise inverse from material payout to pose.

Forces here are axis-equivalent newtons. Winding at a proximal strand tension
is resolved upstream. Geometry and equilibrium both depend on the trial pose.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import TypedDict

import numpy as np

from autocal.flex import FlexModel
from autocal.swivel_pulley import home_line_lengths, line_geometry


class StretchInputs(TypedDict, total=False):
    """Point rows by axis. Forces are direction-equivalent N and lengths are mm.

    sensors selects each primary command in forces. known holds the extra
    drive-side commands (NaN for absent). Missing ranges use the passive
    command unless that axis has an explicit command. weight acts in the
    last Cartesian coordinate. Optional corrections retain the same row order.
    """
    model: FlexModel
    sensors: np.ndarray
    forces: np.ndarray
    known: np.ndarray
    passive: float
    weight: float
    swivel: dict | None
    sheave_basis: np.ndarray
    sheave_friction_n: float
    spool_correction_mm: np.ndarray | None
    simulator_span_forces: np.ndarray


@dataclass(frozen=True)
class StaticEquilibrium:
    """Fixed constraints for a batch of poses. A NaN force is an unknown."""

    selectors: np.ndarray
    load: np.ndarray
    ridge: np.ndarray

    @classmethod
    def from_forces(cls, known_n, weight_n, dimensions, *, ridge=1e-12):
        points, axes = known_n.shape
        selectors = np.eye(axes)[None, :, :] * np.isfinite(known_n)[:, :, None]
        gravity = np.zeros((points, dimensions))
        gravity[:, -1] = weight_n
        load = np.concatenate([gravity, np.nan_to_num(known_n)], axis=1)
        return cls(selectors, load[:, :, None], ridge * np.eye(axes))

    def _normal_system(self, directions):
        matrix = np.concatenate([directions.transpose(0, 2, 1), self.selectors], axis=1)
        transpose = matrix.transpose(0, 2, 1)
        return transpose @ matrix + self.ridge, transpose

    def solve(self, directions):
        normal, transpose = self._normal_system(directions)
        return np.linalg.solve(normal, transpose @ self.load)[:, :, 0]

    def response(self, directions):
        """Columns give axis forces per unit of Cartesian load or constrained axis force."""
        normal, transpose = self._normal_system(directions)
        return np.linalg.solve(normal, transpose)


def with_sheave_friction(stretch: dict | None, sheave_friction_n: float) -> dict | None:
    """Return a stretch dict whose predicted forces include sheave friction `sheave_friction_n` (N per wheel)."""
    if stretch is None or float(sheave_friction_n) == float(stretch.get("sheave_friction_n", 0.0)):
        return stretch
    return {**stretch, "sheave_friction_n": float(sheave_friction_n)}


def commanded_forces(stretch: StretchInputs, measured: np.ndarray) -> np.ndarray:
    """Drive-side direction-force setpoints. An excluded range can still carry a load."""
    known = np.where(measured, np.nan, stretch["passive"])
    known = np.where(np.isfinite(stretch["known"]), stretch["known"], known)
    known[np.arange(len(known)), stretch["sensors"]] = stretch["forces"]
    return known


def span_forces(stretch: StretchInputs, measured: np.ndarray) -> tuple[np.ndarray, np.ndarray | None]:
    """Known mover-side forces and the extra force carried by each guy (both in N)."""
    commanded = commanded_forces(stretch, measured)
    delta = float(stretch.get("sheave_friction_n", 0.0))
    if delta == 0.0:
        return commanded, None
    loss = delta * stretch["sheave_basis"]
    span = np.maximum(commanded - loss, 0.0)
    return span, np.where(np.isfinite(commanded), commanded - span, loss)


@dataclass(frozen=True)
class LoadedRanges:
    """Pose-independent terms of one material-to-loaded-range evaluation."""

    model: FlexModel
    material_mm: np.ndarray
    home_mm: np.ndarray | None
    guy_excess_n: np.ndarray | None
    forces: StaticEquilibrium | np.ndarray

    @classmethod
    def prepare(cls, absolute, measured, stretch, home_mm, dimensions):
        spool = stretch.get("spool_correction_mm")
        material = absolute if spool is None else absolute + np.where(measured, spool, 0.0)
        observed = stretch.get("simulator_span_forces")
        if observed is not None:
            proximal, distal = observed[..., 0], observed[..., 1]
            return cls(stretch["model"], material, home_mm, proximal - distal, distal)
        known, guy_excess = span_forces(stretch, measured)
        equilibrium = StaticEquilibrium.from_forces(known, stretch["weight"], dimensions)
        return cls(stretch["model"], material, home_mm, guy_excess, equilibrium)

    @property
    def needs_directions(self):
        return isinstance(self.forces, StaticEquilibrium)

    def distances(self, directions):
        tensions = self.forces.solve(directions) if self.needs_directions else self.forces
        return self.model.corrected_distance_matrix(
            self.material_mm, tensions, home_distance_mm=self.home_mm, guy_excess_n=self.guy_excess_n,
        )


def stretch_corrected_lengths(anchors, positions, absolute, measured, stretch):
    swivel = stretch.get("swivel")
    home = home_line_lengths(anchors, swivel=swivel) if stretch["model"].has_home_tension else None
    loaded = LoadedRanges.prepare(absolute, measured, stretch, home, anchors.shape[1])
    directions = line_geometry(anchors, positions, swivel=swivel)[1] if loaded.needs_directions else None
    return loaded.distances(directions)


def consistency_residuals(
    anchors: np.ndarray,
    lengths_mm: np.ndarray,
    home_offsets_mm: np.ndarray,
    *,
    stretch=None,
    swivel=None,
) -> np.ndarray:
    """Per-point, per-line length misfit at each point's best effector position, in mm."""
    anchors = np.asarray(anchors, dtype=float)
    eff_swivel = swivel if swivel is not None else (stretch.get("swivel") if isinstance(stretch, dict) else None)
    positions, absolute = fit_point_positions(
        anchors, lengths_mm, home_offsets_mm, stretch=stretch, swivel=eff_swivel,
    )
    measured = np.isfinite(lengths_mm)
    dist, _ = line_geometry(anchors, positions, swivel=eff_swivel)
    return np.where(measured, dist - absolute, 0.0)


def fit_point_positions(
    anchors: np.ndarray,
    lengths_mm: np.ndarray,
    home_offsets_mm,
    *,
    stretch=None,
    swivel=None,
):
    """Each point's best effector position and its stretch-corrected absolute line lengths."""
    anchors = np.asarray(anchors, dtype=float)
    dimensions = anchors.shape[1]
    eff_swivel = swivel if swivel is not None else (stretch.get("swivel") if isinstance(stretch, dict) else None)
    measured = np.isfinite(lengths_mm)
    home = home_line_lengths(anchors, swivel=eff_swivel)
    absolute = (home + np.asarray(home_offsets_mm, dtype=float)
                + np.where(measured, lengths_mm, 0.0))
    positions = np.zeros((lengths_mm.shape[0], dimensions))
    damping = 1e-9 * np.eye(dimensions)
    loaded = None
    load_swivel = None
    if stretch is not None:
        load_swivel = stretch.get("swivel")
        # A caller may explicitly use a different geometry for the range residual.
        load_home = home if load_swivel is eff_swivel else home_line_lengths(anchors, swivel=load_swivel)
        loaded = LoadedRanges.prepare(absolute, measured, stretch, load_home, dimensions)

    def corrected_ranges(at_positions, directions):
        if loaded is None:
            return absolute
        if loaded.needs_directions and load_swivel is not eff_swivel:
            directions = line_geometry(anchors, at_positions, swivel=load_swivel)[1]
        return loaded.distances(directions)

    for _ in range(25):
        distance, dir_to_anchor = line_geometry(anchors, positions, swivel=eff_swivel)
        direction = -dir_to_anchor * measured[:, :, None]
        corrected = corrected_ranges(positions, dir_to_anchor)
        misfit = np.where(measured, distance - corrected, 0.0)
        normal = np.einsum("pni,pnj->pij", direction, direction) + damping
        gradient = np.einsum("pni,pn->pi", direction, misfit)
        step = np.linalg.solve(normal, gradient[:, :, None])[:, :, 0]
        positions = positions - step
        if step.size and float(np.max(np.abs(step))) < 1e-9:
            break
    if loaded is not None:
        directions = line_geometry(anchors, positions, swivel=load_swivel)[1] if loaded.needs_directions else None
        absolute = loaded.distances(directions)
    return positions, absolute


@dataclass(frozen=True)
class LoadResponse:
    """Static force response and range compliances, evaluated at the same trial geometry."""
    distances_mm: np.ndarray
    directions: np.ndarray
    gravity_n: np.ndarray
    per_command: np.ndarray
    known_n: np.ndarray
    nominal_n: np.ndarray
    rope_mm_per_n: np.ndarray
    total_mm_per_n: np.ndarray


def force_superposition(directions, measured, basis: StretchInputs, *, force_scale=1.0):
    """Gravity, unit-command response, known span forces and nominal total at each pose."""
    dimensions = directions.shape[2]
    if force_scale != 1.0:
        basis = {**basis, "known": basis["known"] * force_scale, "forces": basis["forces"] * force_scale}
    known, _ = span_forces(basis, measured)
    is_known = np.isfinite(known)
    balance = StaticEquilibrium.from_forces(known, basis["weight"], dimensions)
    pinv = balance.response(directions)

    t_grav = pinv[:, :, dimensions - 1] * float(basis["weight"])
    t_unit = pinv[:, :, dimensions:] * is_known[:, None, :]
    t_cmd = np.einsum("pnm,pm->pn", t_unit, np.nan_to_num(known, nan=0.0))
    t_nom = t_grav + t_cmd

    return t_grav, t_unit, known, t_nom


def load_response(anchors, positions, measured, basis: StretchInputs, *, force_scale=1.0) -> LoadResponse:
    """Separate gravity from drive setpoints for stiffness and force-scale estimation."""
    anchors = np.asarray(anchors, dtype=float)
    positions = np.asarray(positions, dtype=float)
    measured = np.asarray(measured, dtype=bool)
    dist, dirs_to_anchor = line_geometry(anchors, positions, swivel=basis.get("swivel"))

    t_grav, t_unit, known, t_nom = force_superposition(dirs_to_anchor, measured, basis, force_scale=force_scale)
    model = basis["model"]
    # VarPro and its design criterion estimate one EA relative to the first axis.
    rope, total = model.span_compliance_components(dist, reference_ea_n=model.effective_stiffness_n(0))
    return LoadResponse(dist, dirs_to_anchor, t_grav, t_unit, known, t_nom, rope, total)
