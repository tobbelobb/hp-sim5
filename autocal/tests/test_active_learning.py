from autocal.active_learning import generate_candidate_sweeps


def test_generate_candidate_sweeps_slideprinter_count():
    cands = generate_candidate_sweeps(num_anchors=3, dimensions=2, fixed_delta_values_mm=[-10.0, 10.0])
    # Slideprinter: choose 1 fixed anchor (3 choices), remaining 2 anchors form a single pair -> 3 * 2 = 6.
    assert len(cands) == 6


def test_generate_candidate_sweeps_respects_hangprinter_4_fixed_anchor_rules():
    cands = generate_candidate_sweeps(
        num_anchors=4,
        dimensions=3,
        fixed_delta_values_mm=[-10.0, 0.0, 10.0],
        machine_type="hangprinter_4",
    )
    assert cands
    assert len(cands) == 18
    assert all(3 in cfg.fixed_anchors for cfg in cands)
    assert all(cfg.drive_anchor != 3 for cfg in cands)
    assert all(cfg.sensor_anchor != 3 for cfg in cands)
    assert all(len(cfg.fixed_anchors) == 2 for cfg in cands)
    assert all(dict(zip(cfg.fixed_anchors, cfg.fixed_deltas_mm))[3] <= 0.0 for cfg in cands)
    assert any(-10.0 in cfg.fixed_deltas_mm for cfg in cands if cfg.fixed_deltas_mm[-1] == 0)
    assert any(
        any(delta_mm > 0.0 for anchor_idx, delta_mm in zip(cfg.fixed_anchors, cfg.fixed_deltas_mm) if anchor_idx != 3)
        for cfg in cands
    )


def test_generate_candidate_sweeps_combines_per_anchor_probe_and_carrying_bounds():
    cands = generate_candidate_sweeps(
        num_anchors=4,
        dimensions=3,
        fixed_delta_values_mm=[-10.0, 0.0, 10.0],
        machine_type="hangprinter_4",
        fixed_delta_bounds_by_anchor={0: (-5., 10.), 1: (-5., 10.), 2: (-5., 10.), 3: (-5., 10.)},
    )
    assert cands
    assert len(cands) == 6
    assert all(cfg.fixed_deltas_mm[-1] == 0.0 for cfg in cands)
    assert any(cfg.fixed_deltas_mm == (10.0, 0.0) for cfg in cands)
