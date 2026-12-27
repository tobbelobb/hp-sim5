"""Forward range observations, static force balance and point-wise pose inversion.

Forces here are axis-equivalent newtons. Winding at a proximal strand tension
is resolved upstream. Geometry and equilibrium both depend on the trial pose.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import TypedDict

import numpy as np

from autocal.flex import FlexModel, SpanLaw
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


@dataclass(frozen=True)
class StaticEquilibrium:
    """Fixed constraints for a batch of poses. A NaN force is an unknown."""

    constrained: np.ndarray
    commanded: np.ndarray
    weight_n: np.ndarray
    dimensions: int
    ridge: float

    @classmethod
    def from_forces(cls, known_n, weight_n, dimensions, *, ridge=1e-12):
        constrained = np.isfinite(known_n)
        weight = np.broadcast_to(np.asarray(weight_n, dtype=float), (len(known_n),)).copy()
        return cls(constrained, np.where(constrained, known_n, 0.), weight, dimensions, ridge)

    def _normal_system(self, directions):
        # The augmented design is [D.T; S], where S is a diagonal 0/1
        # selector. S.T @ S adds one only to each constrained diagonal.
        directions = np.asarray(directions, dtype=float)
        if directions.shape != (*self.constrained.shape, self.dimensions):
            raise ValueError("Expected one direction per pose and axis")
        normal = directions @ directions.transpose(0, 2, 1)
        diagonal = np.einsum("pii->pi", normal)  # writable view
        diagonal += self.constrained
        diagonal += self.ridge
        return normal

    def solve(self, directions):
        normal = self._normal_system(directions)
        rhs = directions[:, :, -1] * self.weight_n[:, None] + self.commanded
        return np.linalg.solve(normal, rhs[:, :, None])[:, :, 0]

    def response(self, directions):
        """Columns give axis forces per unit of Cartesian load or constrained axis force."""
        normal = self._normal_system(directions)
        selectors = np.eye(normal.shape[1]) * self.constrained[:, :, None]
        return np.linalg.solve(normal, np.concatenate([directions, selectors], axis=2))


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
    forces: StaticEquilibrium

    @classmethod
    def prepare(cls, absolute, measured, stretch, home_mm, dimensions):
        spool = stretch.get("spool_correction_mm")
        material = absolute if spool is None else absolute + np.where(measured, spool, 0.0)
        known, guy_excess = span_forces(stretch, measured)
        equilibrium = StaticEquilibrium.from_forces(known, stretch["weight"], dimensions)
        return cls(stretch["model"], material, home_mm, guy_excess, equilibrium)

    def distances(self, directions):
        tensions = self.forces.solve(directions)
        return self.model.corrected_distance_matrix(
            self.material_mm, tensions, home_distance_mm=self.home_mm, guy_excess_n=self.guy_excess_n,
        )


def stretch_corrected_lengths(anchors, positions, absolute, measured, stretch):
    swivel = stretch.get("swivel")
    home = home_line_lengths(anchors, swivel=swivel) if stretch["model"].has_home_tension else None
    loaded = LoadedRanges.prepare(absolute, measured, stretch, home, anchors.shape[1])
    directions = line_geometry(anchors, positions, swivel=swivel)[1]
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
    loaded = (LoadedRanges.prepare(absolute, measured, stretch, home, dimensions)
              if stretch is not None else None)

    for _ in range(25):
        distance, dir_to_anchor = line_geometry(anchors, positions, swivel=eff_swivel)
        direction = -dir_to_anchor * measured[:, :, None]
        corrected = absolute if loaded is None else loaded.distances(dir_to_anchor)
        misfit = np.where(measured, distance - corrected, 0.0)
        normal = np.einsum("pni,pnj->pij", direction, direction) + damping
        gradient = np.einsum("pni,pn->pi", direction, misfit)
        step = np.linalg.solve(normal, gradient[:, :, None])[:, :, 0]
        positions = positions - step
        if step.size and float(np.max(np.abs(step))) < 1e-9:
            break
    if loaded is not None:
        directions = line_geometry(anchors, positions, swivel=eff_swivel)[1]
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
    law: SpanLaw
    home_mm: np.ndarray
    spool_mm: np.ndarray | float
    reference_law: SpanLaw
    extension_per_command: np.ndarray
    drive_n: np.ndarray

    @property
    def rope_extension_mm(self):
        return self.reference_law.rope_extension_mm(self.distances_mm)

    def predict_encoder(self, offsets_mm):
        """Expected encoder travel in cable mm, conditional on the recorded winding history.

        JointTravel handles angle scale and buildup outside this range model.
        Intercepts shift the encoder datum, never the loaded home geometry.
        """
        return self.law.material_mm(self.distances_mm) - self.home_mm - offsets_mm - self.spool_mm

    def residuals(self, lengths_mm, offsets_mm):
        """Express the forward misfit in loaded mm, as in the point solver."""
        error = self.predict_encoder(offsets_mm) - lengths_mm
        return np.where(np.isfinite(lengths_mm), error / self.law.material_per_mm, 0.)

    def loaded_sensitivities(self, residual=None):
        """Negative derivatives of the loaded residual w.r.t. command and rope scale.

        For residual r = error / (1 - strain), the quotient rule evaluates
        free-span stretch at distance - r. Guy and support lengths stay fixed.
        """
        factor = self.law.material_per_mm
        if residual is None:  # Planned observation at the predicted encoder value.
            return self.extension_per_command / factor[:, :, None], self.rope_extension_mm / factor
        strain_per_n = np.divide(self.law.strain, self.nominal_n, out=np.zeros_like(self.nominal_n),
                                 where=self.nominal_n > 0.)
        command = self.extension_per_command - (residual * strain_per_n)[:, :, None] * self.per_command
        rope = self.reference_law.rope_extension_mm(self.distances_mm - residual)
        return command / factor[:, :, None], rope / factor


def load_response(anchors, positions, measured, basis: StretchInputs) -> LoadResponse:
    """Evaluate the observation and its local load derivatives at fixed poses and replay."""
    swivel = basis.get("swivel")
    dist, directions = line_geometry(anchors, positions, swivel=swivel)
    home = home_line_lengths(anchors, swivel=swivel)
    dimensions = directions.shape[2]
    known, excess = span_forces(basis, measured)
    balance = StaticEquilibrium.from_forces(known, basis["weight"], dimensions)
    response = balance.response(directions)
    gravity = response[:, :, dimensions - 1] * balance.weight_n[:, None]
    unit = response[:, :, dimensions:]
    nominal = gravity + np.einsum("pnm,pm->pn", unit, balance.commanded)

    model = basis["model"]
    law = model.span_law(nominal, home, excess)
    # The joint fit and sweep design use one relative rope column referenced
    # to axis zero. Actual command sensitivities use each span's own EA.
    ea = model.effective_stiffness_n(0)
    rope, total = model.span_compliance_components(dist, reference_ea_n=ea)
    reference_law = model.span_law(nominal, home, excess, reference_ea_n=ea)
    _, compliance = model.span_compliance_components(dist)
    drive = balance.commanded
    if excess is not None:
        # A drive below the sheave loss still stretches the guy. A held
        # line can have a taut span and a slack guy on the opposite branch.
        clipped = balance.constrained & (known <= 0.)
        unit = unit * ~clipped[:, None, :]
        guy, _ = model.span_compliance_components(np.zeros_like(dist))
        compliance = compliance - np.where(nominal + excess <= 0., guy, 0.)
        drive = np.where(balance.constrained, known + excess, 0.)
    per_command = unit * np.where(nominal > 0., compliance, 0.)[:, :, None]
    if excess is not None:
        per_command += np.eye(len(anchors)) * np.where(clipped & (drive > 0.), guy, 0.)[:, :, None]
    spool = basis.get("spool_correction_mm")
    return LoadResponse(
        distances_mm=dist, directions=directions, gravity_n=gravity, per_command=unit, known_n=known,
        nominal_n=nominal, rope_mm_per_n=rope, total_mm_per_n=total, law=law, home_mm=home,
        spool_mm=0. if spool is None else spool, reference_law=reference_law,
        extension_per_command=per_command, drive_n=drive,
    )
