"""Fast T0 executable invariants enforcing physics/semantic_registry.md and physics/force_observation.md.

Covers four core semantic contracts directly in code:
  1. Station units, sign conventions, and force-station provenance.
  2. Intrinsic-vs-effective EA and L1/L3/S4 separation.
  3. Passivity (unilateral tension, bounded dissipation, no energy creation).
  4. Rigid-rope limits (EA -> inf / 1/EA -> 0) and independent S3/L3 limits.
"""
from __future__ import annotations

import math

import numpy as np
import pytest

from autocal.flex import FlexModel, SpoolStack, replay_spool_material
from autocal.swivel_pulley import line_geometry, swivel_geometry_from_m669


# ---------------------------------------------------------------------------
# 1. Station units, signs, and force-station provenance
# ---------------------------------------------------------------------------


def test_positive_payout_releases_material_and_matches_unit_tangent_jacobian():
    """Semantic registry: length in mm, angle in rad, positive payout releases material."""
    anchors = np.array([[0.0, -1000.0, 0.0], [1000.0, 500.0, 0.0], [-1000.0, 500.0, 0.0], [0.0, 0.0, 1500.0]])
    swivel = swivel_geometry_from_m669({"V": [[0, 0, 1]] * 4, "R": [0.0] * 4}, 4)
    origin = np.array([[0.0, 0.0, 0.0]])
    moved_away = np.array([[0.0, 100.0, 0.0]])  # moves away from anchor 0 at y=-1000
    l0, _ = line_geometry(anchors, origin, swivel)
    l1, _ = line_geometry(anchors, moved_away, swivel)
    # Moving away from anchor 0 increases routed length -> positive payout releases material.
    assert l1[0, 0] - l0[0, 0] == pytest.approx(100.0, abs=1e-9)

    # SpoolStack: positive drum arc payout releases positive rest material at rho in (0, 1].
    st = SpoolStack(rho_init=0.98, max_coils=64)
    st.move(+50.0, 0.99)
    assert st.length_mm == pytest.approx(50.0, abs=1e-12)
    assert 0.0 < st.material_mm <= 50.0
    assert st.material_mm == pytest.approx(50.0 * 0.98, abs=1e-12)


def test_force_stations_are_separate_and_never_inverse_projected():
    """Force observation contract: proximal vs direction vs nominal drive proxy never cross-contaminate."""
    model = FlexModel.from_m666(
        {"S": 20000.0, "U": [2.0], "N": [2.0], "R": [30.0], "K": 0.015, "V": 1, "Z": [0.0]},
        num_axes=1,
    )
    assert model is not None
    # U=2, N=2: 80 N direction force corresponds to 20 N proximal strand only in the ideal aligned case.
    rho_dir = float(model.spool_rho_matrix(np.array([[80.0]]))[0, 0])
    rho_prox = float(model.spool_rho_strand_matrix(np.array([[20.0]]))[0, 0])
    assert rho_dir == pytest.approx(rho_prox, abs=1e-12)

    # Passing 80 N at the proximal station (without projection) must differ sharply from 20 N proximal.
    rho_wrong_station = float(model.spool_rho_strand_matrix(np.array([[80.0]]))[0, 0])
    assert abs(rho_wrong_station - rho_prox) > 1e-3

    # Unknown (NaN) vs numeric zero (0.0) are distinct values.
    rho_zero = float(model.spool_rho_strand_matrix(np.array([[0.0]]))[0, 0])
    rho_unknown = float(model.spool_rho_strand_matrix(np.array([[np.nan]]))[0, 0])
    assert rho_zero == pytest.approx(1.0, abs=1e-12)
    assert math.isnan(rho_unknown)

    # replay_spool_material requires an explicit declared force_station.
    with pytest.raises(ValueError, match="force_station"):
        replay_spool_material(
            model,
            np.array([[0.0], [-10.0]]),
            np.array([[10.0], [10.0]]),
            np.array([1]),
            force_station="untyped",  # type: ignore[arg-type]
        )


def test_negative_force_is_never_clipped_into_positive_storage_tension():
    """Force observation contract: tensile force cannot be negative; unknown != zero."""
    model = FlexModel.from_m666(
        {"S": 10000.0, "U": [1.0], "N": [1.0], "R": [30.0], "K": 0.01, "V": 1},
        num_axes=1,
    )
    assert model is not None
    # Unilateral storage ratio clamps compressive/non-positive tension to 0 strain (rho == 1.0),
    # never producing rho > 1 (which would imply tensile contraction under compression).
    rho_neg = float(model.spool_rho_strand_matrix(np.array([[-25.0]]))[0, 0])
    assert rho_neg == pytest.approx(1.0, abs=1e-12)

    # Negative structural compliance is rejected at construction.
    with pytest.raises(ValueError, match="structural_compliance"):
        FlexModel.from_m666({"S": 10000.0, "U": [1.0], "Y": [0.0]}, num_axes=1, structural_compliance_mm_per_n=[-0.01])


def test_multi_strand_direction_projection_invariant():
    """Semantic registry: direction resultant is sum(d . u_i * T_i), reducing to U*N*T only when equal & aligned."""
    d = np.array([0.0, 0.0, 1.0])
    # Equal aligned U=2, N=2 -> 4 legs all along +z at 17 N each.
    u_aligned = np.tile(d, (4, 1))
    t_equal = np.full(4, 17.0)
    assert float(np.sum((u_aligned @ d) * t_equal)) == pytest.approx(2 * 2 * 17.0, abs=1e-12)

    # Misaligned or unequal legs must NOT collapse to U * N * mean(T).
    u_splayed = np.array([[0.6, 0.0, 0.8], [-0.6, 0.0, 0.8]])
    t_unequal = np.array([10.0, 9.0])
    projected = float(np.sum((u_splayed @ d) * t_unequal))
    assert projected == pytest.approx(15.2, abs=1e-12)
    assert projected < float(np.sum(t_unequal))


# ---------------------------------------------------------------------------
# 2. Intrinsic-vs-effective EA and L1/L3/S4 separation
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("u,n", [(1.0, 1.0), (2.0, 1.0), (2.0, 2.0), (4.0, 1.0)])
def test_parallel_path_compliance_scaling_and_l1_l3_s4_separation(u: float, n: float):
    """Semantic registry: C_axis = C_path / (U^2 * N) for identical aligned paths; L3 & effective EA never enter S4."""
    ea_intrinsic = 20000.0
    guy_mm = 400.0
    d_mm = 1200.0
    c_path = 0.08  # mm/N per individual strand path
    c_axis = c_path / (u * u * n)

    base = FlexModel.from_m666(
        {"S": ea_intrinsic, "U": [u], "N": [n], "Y": [guy_mm], "R": [30.0], "K": 0.015, "V": 1, "Z": [20.0]},
        num_axes=1,
    )
    with_l3_and_eff = FlexModel.from_m666(
        {"S": ea_intrinsic, "U": [u], "N": [n], "Y": [guy_mm], "R": [30.0], "K": 0.015, "V": 1, "Z": [20.0]},
        num_axes=1,
        spring_k_multiplier=[0.65],
        structural_compliance_mm_per_n=[c_axis],
    )
    assert base is not None and with_l3_and_eff is not None

    # 1) S4 drum storage rho(T) is bit-identical regardless of effective span multiplier or L3 C_struct.
    forces = np.array([0.0, 5.0, 25.0, 80.0])
    np.testing.assert_allclose(
        base.spool_rho(forces, axis=0),
        with_l3_and_eff.spool_rho(forces, axis=0),
        atol=0.0,
        rtol=0.0,
    )
    np.testing.assert_allclose(
        base._arrays_for(1)["rho_init"],
        with_l3_and_eff._arrays_for(1)["rho_init"],
        atol=0.0,
        rtol=0.0,
    )

    # 2) Span compliance strictly adds C_axis = C_path / (U^2 * N) when L3 is added at multiplier=1.
    with_l3_only = FlexModel.from_m666(
        {"S": ea_intrinsic, "U": [u], "N": [n], "Y": [guy_mm], "R": [30.0], "K": 0.015, "V": 1, "Z": [20.0]},
        num_axes=1,
        structural_compliance_mm_per_n=[c_axis],
    )
    assert with_l3_only is not None
    c_base = float(base.total_span_compliance_mm_per_n(d_mm, axis=0))
    c_l3 = float(with_l3_only.total_span_compliance_mm_per_n(d_mm, axis=0))
    expected_rope_c = (u * d_mm + guy_mm) / (ea_intrinsic * u * u * n)
    assert c_base == pytest.approx(expected_rope_c, rel=1e-12)
    assert c_l3 - c_base == pytest.approx(c_axis, rel=1e-12)


def test_spool_replay_conserves_material_and_decouples_g5_home_tension_from_s6_prewind():
    """Semantic registry: G5 (M666 T) and S6 (M666 Z) are independent; round-trip winding conserves material."""
    m_z0 = FlexModel.from_m666(
        {"S": 10000.0, "U": [1.0], "N": [1.0], "R": [30.0], "K": 0.02, "V": 1, "T": [50.0], "Z": [0.0]},
        num_axes=1,
    )
    m_z40 = FlexModel.from_m666(
        {"S": 10000.0, "U": [1.0], "N": [1.0], "R": [30.0], "K": 0.02, "V": 1, "T": [50.0], "Z": [40.0]},
        num_axes=1,
    )
    assert m_z0 is not None and m_z40 is not None
    # Same G5 T=50 N, different S6 Z -> rho_init must differ, while payout into prewound base reflects Z only.
    assert m_z0._arrays_for(1)["rho_init"][0] == pytest.approx(1.0, abs=1e-12)
    assert m_z40._arrays_for(1)["rho_init"][0] < 0.996

    # Closed-cycle wind-in at varying tension then full unwind returns to exact zero material.
    lengths = np.array([[0.0], [-100.0], [-150.0], [-40.0], [0.0]])
    forces = np.array([[20.0], [20.0], [35.0], [10.0], [10.0]])
    replay = replay_spool_material(
        m_z0, lengths, forces, np.array([1, 5]), force_station="proximal_strand"
    )
    assert replay.material_mm[0, 0] == pytest.approx(0.0, abs=1e-12)
    assert replay.material_mm[1, 0] == pytest.approx(0.0, abs=1e-12)
    assert bool(np.all(replay.history_known))


# ---------------------------------------------------------------------------
# 3. Passivity invariants (algebraic & transform level)
# ---------------------------------------------------------------------------


def test_storage_ratio_is_monotone_and_bounded_under_tension():
    """Passivity/physicality: higher tension cannot store MORE unstretched material per nominal arc."""
    model = FlexModel.from_m666(
        {"S": 15000.0, "U": [2.0], "N": [1.0], "R": [30.0], "K": 0.015, "V": 1},
        num_axes=1,
    )
    assert model is not None
    tensions = np.linspace(0.0, 500.0, 200).reshape(-1, 1)
    rhos = model.spool_rho_strand_matrix(tensions)[:, 0]
    assert np.all(np.isfinite(rhos))
    assert np.all(np.diff(rhos) <= 1e-15)
    assert rhos[0] == pytest.approx(1.0, abs=1e-12)
    assert np.all(rhos >= 0.5 / (1.0 + tensions[:, 0] / 15000.0) - 1e-12)


def test_b1_sheave_transmission_passivity_bounds():
    """B1 passivity: friction opposes motion, obeys min(Delta, (exp(mu*theta)-1)*T_lo), net cycle work >= 0."""
    mu = 0.4
    theta = math.pi
    capstan_ratio = math.exp(mu * theta)
    delta = 0.3077  # N (HP5r worn bearing)

    # Sweep low-side tensions from near-slack (traction-limited) to high load (bearing-limited).
    for t_lo in (0.01, 0.05, 0.2, 1.0, 10.0, 50.0):
        drop = min(delta, (capstan_ratio - 1.0) * t_lo)
        assert 0.0 <= drop <= delta + 1e-15
        assert t_lo + drop <= capstan_ratio * t_lo + 1e-12

    # Closed reversal cycle: pull in by dx > 0 against T_in = T_load + drop, pay out by dx at T_out = max(T_load - drop, 0).
    t_load = 10.0
    dx = 25.0  # mm
    drop = min(delta, (capstan_ratio - 1.0) * t_load)
    work_in = (t_load + drop) * dx
    work_out = max(t_load - drop, 0.0) * dx
    # Passive dissipation: net work supplied by the drive over a closed cycle is strictly positive.
    assert work_in - work_out == pytest.approx(2.0 * drop * dx, rel=1e-12)
    assert work_in - work_out > 0.0


# ---------------------------------------------------------------------------
# 4. Rigid-rope limits (EA -> inf / 1/EA -> 0) and independent S3/L3 limits
# ---------------------------------------------------------------------------


def test_rigid_rope_limit_converges_monotonically_without_singularities():
    """As EA -> inf with C_struct=0 and K=0, extension -> 0 and S4 rho -> 1 monotonically."""
    eas = [1e4, 1e6, 1e8, 1e10, 1e12, 1e15]
    d = 1500.0
    f = 45.0
    exts = []
    omrs = []
    for ea in eas:
        m = FlexModel.from_m666(
            {"S": ea, "U": [2.0], "N": [2.0], "Y": [400.0], "R": [30.0], "K": 0.0, "V": 1},
            num_axes=1,
        )
        assert m is not None
        ext = float(f * m.total_span_compliance_mm_per_n(d, axis=0))
        loaded_dist = float(m.corrected_distance_mm(np.array([d]), np.array([f]), axis=0)[0])
        rho = float(m.spool_rho(np.array([f]), axis=0)[0])
        assert math.isfinite(ext) and ext >= 0.0
        assert math.isfinite(loaded_dist) and loaded_dist >= d
        assert math.isfinite(rho) and 0.0 < rho <= 1.0
        exts.append(ext)
        omrs.append(1.0 - rho)

    # Strictly decreasing toward zero as EA increases.
    for prev, curr in zip(exts, exts[1:]):
        assert curr < prev
    for prev, curr in zip(omrs, omrs[1:]):
        assert curr < prev
    assert exts[-1] < 1e-10
    assert omrs[-1] < 1e-12


def test_rigid_rope_preserves_independent_s3_flattening_and_l3_structural_compliance():
    """A16 invariant: rigid rope (EA -> inf) keeps S3 radial flattening and L3 structural compliance independent."""
    ea_rigid = 1e15
    k_flat = 0.015
    r_mm = 30.0
    c_struct = 0.05  # mm/N
    f_dir = 40.0
    u, n = 2.0, 1.0
    t_strand = f_dir / (u * n)

    m = FlexModel.from_m666(
        {"S": ea_rigid, "U": [u], "N": [n], "Y": [400.0], "R": [r_mm], "K": k_flat, "V": 1},
        num_axes=1,
        structural_compliance_mm_per_n=[c_struct],
    )
    assert m is not None

    # L3 structural compliance survives at EA -> inf: span extension == F * C_struct.
    ext = float(f_dir * m.total_span_compliance_mm_per_n(1200.0, axis=0))
    assert ext == pytest.approx(f_dir * c_struct, abs=1e-9)

    # Loaded distance inversion converges cleanly to material + F * C_struct at EA -> inf.
    loaded_dist = float(m.corrected_distance_mm(np.array([1200.0]), np.array([f_dir]), axis=0)[0])
    assert loaded_dist == pytest.approx(1200.0 + f_dir * c_struct, abs=1e-7)

    # S3 radial flattening survives at EA -> inf, completely independent of C_struct.
    rho = float(m.spool_rho(np.array([f_dir]), axis=0)[0])
    expected_s3 = max(1.0 - k_flat * t_strand / (r_mm * r_mm), 0.5)
    assert rho == pytest.approx(expected_s3, abs=1e-11)
    assert rho < 1.0


@pytest.mark.parametrize("u,n", [(1, 1), (2, 2)])
@pytest.mark.parametrize("limit", ["rope", "flattening", "support"])
@pytest.mark.parametrize("strained", [False, True])
def test_winding_and_loaded_range_are_continuous_at_independent_limits(u, n, limit, strained):
    """A16. Hold the other effects on and include the exact zero-compliance endpoint."""
    force = 40.
    strand = force / (u * n)
    for fraction in (1., 1e-2, 1e-5, 1e-9, 0.):
        inv_ea = (fraction if limit == "rope" else 1.) / 20000.
        k = .015 * (fraction if limit == "flattening" else 1.)
        support = .05 * (fraction if limit == "support" else 1.)
        # Firmware settings require a finite S. Take the exact rigid endpoint
        # on the model after importing the independent K, V and support terms.
        model = FlexModel.from_m666(dict(S=1. / inv_ea if inv_ea else 20000., U=u, N=n, Y=400.,
                                         R=30., K=k, V=int(strained)), num_axes=1,
                                    structural_compliance_mm_per_n=[support])
        assert model is not None
        if not inv_ea:
            model = model.with_rope_stiffness(math.inf)
        # Wind under load, then release half the coil. Compare material, then
        # invert the resulting span against the independent forward law.
        replay = replay_spool_material(model, np.array([[0.], [-100.], [-50.]]),
                                       np.full((3, 1), strand), np.array([3]), force_station="proximal_strand")
        payout = replay.material_mm.item()
        rho = (1. - k * strand / 30.**2) / (1. + strand * inv_ea if strained else 1.)
        assert payout == pytest.approx(-50. * rho, abs=1e-10)
        material = 1500. + payout
        loaded = model.corrected_distance_matrix(np.array([[material]]), np.array([[force]])).item()
        extension = force * (support + (u * loaded + 400.) * inv_ea / (u * u * n))
        assert loaded - material == pytest.approx(extension, abs=1e-10)


@pytest.mark.parametrize("machine,lower,u,n", [("hangprinter_3", 3, 1, 1), ("hangprinter_5", 4, 2, 2)])
def test_loaded_home_range_and_joint_stiffness_column_are_ea_invariant(machine, lower, u, n):
    """A13. A change of EA cannot move the zero of an already loaded encoder."""
    from autocal.closure_fit import closure_system
    from autocal.closure_history import ClosureHistory
    from autocal.range_model import fit_point_positions

    angles = 2 * np.pi * np.arange(lower) / lower
    anchors = np.vstack([np.column_stack([1900 * np.sin(angles), -1900 * np.cos(angles),
                                          np.full(lower, -280.)]), [0., 0., 1900.]])
    home = np.linalg.norm(anchors, axis=1)
    # Equal pulls around the ring cancel horizontally. The top line balances
    # their downward components and the weight.
    loads = [12.] * lower + [1. + lower * 12. * 280. / home[0]]
    offsets = np.linspace(-.4, .4, len(home))
    lengths = -offsets[None, :]

    def evaluate(ea, scale=1.):
        model = FlexModel.from_m666(dict(S=ea, U=u, N=n, Y=400., T=loads, Z=35., V=1, R=30.),
                                    num_axes=len(home), structural_compliance_mm_per_n=.02)
        current = scale * np.array([loads])
        stretch = dict(model=model, sensors=[0], forces=current[:, 0], known=current,
                       weight=scale, passive=0., swivel=None)
        _, ranges = fit_point_positions(anchors, lengths, offsets, stretch=stretch)
        _, jac, _ = closure_system(anchors, offsets, lengths, stretch, machine, .1, ClosureHistory())
        # No optional history terms, so the shared relative stiffness column is last.
        return ranges[0], jac[0, :, -1]

    for ea in (5000., 20000., 1e8):
        ranges, column = evaluate(ea)
        np.testing.assert_allclose(ranges, home, rtol=0., atol=1e-9)
        np.testing.assert_allclose(column, 0., atol=1e-9)
        derivative = (evaluate(ea + 1.)[0] - evaluate(ea - 1.)[0]) / 2.
        np.testing.assert_allclose(derivative, 0., atol=1e-11)
    # With a different current load the response must remain observable.
    changed, column = evaluate(20000., 1.5)
    assert np.linalg.norm(changed - home) > .1
    assert np.linalg.norm(column) > .1
