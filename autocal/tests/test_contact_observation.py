import numpy as np
import pytest

from autocal.contact_observation import aligned_span_forces, simulator_contact_routes
from autocal.flex import FlexModel
from autocal.pose_fit import stretch_corrected_lengths, with_simulator_span_forces


def _snapshot():
    motors = []
    for axis_index, axis in enumerate("ABCDI"):
        strands = []
        for j, tensions in enumerate(((19., 16., 17.), (21., 17., 18.))):
            route = 2 * axis_index + j
            legs = [
                dict(path=route, segment=3 * route + i, tension_n=t, proximal=i == 0, distal=i != 0)
                for i, t in enumerate(tensions)
            ]
            # One authored route runs toward the drum. Its array order is not
            # its force transfer direction.
            strands.extend(legs if j == 0 else reversed(legs))
        motors.append(dict(axis=axis, entity=100 + axis_index, strands=strands))
    return dict(version=1, source="simulator", clock="simulation", generation=0, step=42, time_ms=84.,
                encoder_channels=[dict(axis=axis) for axis in "ABCDI"], motors=motors[::-1])


def test_contact_order_and_per_rope_loads_survive_the_snapshot():
    routes = simulator_contact_routes(_snapshot(), "ABCDI")
    first, second = routes["A"]
    assert [leg.segment for leg in second.legs] == [3, 4, 5]
    assert first.contact_drops_n == (3., -1.)
    assert second.contact_drops_n == (4., -1.)
    assert aligned_span_forces(routes["A"], reeving=2, lines=2) == (80., 68.)
    with pytest.raises(ValueError, match="count"):
        aligned_span_forces(routes["A"], reeving=1, lines=2)


@pytest.mark.parametrize("key, value", [
    ("tension_n", -1.),
    ("tension_n", None),
    ("tension_n", float("nan")),
    ("path", "unknown"),
    ("segment", 0),  # repeats A's first leg
    ("proximal", True),  # second proximal leg
    ("distal", None),
])
def test_bad_leg_cannot_turn_into_a_contact_load(key, value):
    sample = _snapshot()
    sample["motors"][-1]["strands"][1][key] = value
    with pytest.raises(ValueError):
        simulator_contact_routes(sample, "ABCDI")


def test_zero_is_valid_but_missing_observation_or_channel_fails():
    sample = _snapshot()
    sample["motors"][-1]["strands"][1]["tension_n"] = 0.
    assert simulator_contact_routes(sample, "A")["A"][0].legs[1].tension_n == 0.
    sample["encoder_channels"].append(dict(axis="A"))
    with pytest.raises(ValueError, match="one encoder channel"):
        simulator_contact_routes(sample, "A")
    with pytest.raises(ValueError, match="simulator encoder snapshot"):
        simulator_contact_routes(None, "A")


def test_contact_loads_change_span_and_guy_once_after_material_payout():
    model = FlexModel.from_m666({"S": 20000., "U": [2] * 5, "N": [2] * 5,
                                 "Y": [400.] * 5}, num_axes=5)
    payout = np.full((1, 5), -3.)
    original = dict(model=model, forces=np.array([80.]), spool_correction_mm=payout,
                    sheave_friction_n=1., sheave_basis=np.full((1, 5), 99.))
    dataset = dict(machine_type="hangprinter_5_pulley_reduced",
                   sweeps=[dict(data_points=[dict(force_observation=_snapshot())])])
    stretch = with_simulator_span_forces(dataset, original)
    assert stretch["spool_correction_mm"] is payout
    assert "simulator_span_forces" not in original

    nominal = np.full((1, 5), 1000.)
    measured = np.array([[True, True, True, True, False]])
    actual = stretch_corrected_lengths(np.zeros((5, 3)), np.zeros((1, 3)), nominal, measured, stretch)
    # Free spans, averaged per aligned leg, see 68/(2*2) = 17 N.
    # The guy sees 80/(2*2) = 20 N and projects through U = 2.
    material = nominal + np.where(measured, payout, 0.)
    expected = (material + 400. * 20. / (2. * 20000.)) / (1. - 17. / 20000.)
    np.testing.assert_allclose(actual, expected, rtol=0., atol=1e-10)
