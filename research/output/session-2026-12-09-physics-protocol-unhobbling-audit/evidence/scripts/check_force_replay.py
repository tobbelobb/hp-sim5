"""Run from the historical checkout with T1-A2-neon.patch applied."""

import numpy as np

from autocal.flex import FlexModel, spool_trace_corrections


def main():
    model = FlexModel.from_m666(
        {"R": [30.0, 30.0], "U": [2.0, 2.0], "N": [2.0, 2.0],
         "S": 1000.0, "V": 1, "T": [0.0, 0.0], "Z": [0.0, 0.0]},
        num_axes=2,
    )
    np.testing.assert_array_equal(model.mechanical_advantage, [2.0, 2.0])
    np.testing.assert_array_equal(model.lines_per_axis, [2.0, 2.0])
    lengths = np.array([[0.0, 0.0], [-1000.0, -1000.0]])

    def replay(command, observed=None):
        observations = None if observed is None else np.full(lengths.shape, observed)
        return spool_trace_corrections(
            model, lengths, np.full(lengths.shape, command), np.array([2]),
            strand_tensions_n=observations,
        )

    command_80 = replay(80.0)
    observation_20 = replay(3.0, 20.0)
    observation_80 = replay(3.0, 80.0)
    missing = replay(80.0, np.nan)

    np.testing.assert_allclose(observation_20, command_80, atol=1e-12)
    np.testing.assert_allclose(missing, command_80, atol=1e-12)
    assert not np.allclose(observation_80, command_80, atol=1e-3)
    print(f"{command_80=} {observation_20=} {observation_80=} {missing=}")


if __name__ == "__main__":
    main()
