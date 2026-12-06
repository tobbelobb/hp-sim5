"""Audit settled encoder, spool and platform increments from the controlled probes."""
from pathlib import Path
import json
import sys
import numpy as np
from autocal.compliance import _position_at_lengths, _step_terms
from autocal.flex import FlexModel

AXES = "ABCDI"
HERE = Path(__file__).resolve().parent



def changes(row):
    proximal = 2 * sum(path[0]["forceN"] for path in row["paths"])
    distal = sum(path[k]["forceN"] for path in row["paths"] for k in (1, 5))
    return np.array([-row["torque"] * 2 / 0.03, proximal, distal])


def top_excess(row):
    # Each I cable has one proximal guy followed by four platform-crossing spans.
    lines = np.array(row["axisForces"][4])
    if lines.shape != (4, 5):
        raise ValueError(f"Unexpected I routing {lines.shape}")
    return 4 * lines[:, 0].sum() - lines[:, 1:].sum()


def analyze(source, config, anchors):
    run = json.loads(source.read_text())
    m666 = config["m666_before_data_collection"]
    cfg_ea = m666["S"]
    mm_deg = np.array(config["mm_per_degree"])
    flex = FlexModel.from_m666(m666, num_axes=5)
    result = []
    for start, end in zip(run["samples"], run["samples"][1:]):
        if end["torque"] >= start["torque"]:
            continue
        force = changes(end) - changes(start)
        pos = _position_at_lengths(anchors, np.array(start["anglesDeg"]) * mm_deg, np.zeros(5))
        delta = (np.array(end["anglesDeg"]) - start["anglesDeg"]) * mm_deg
        mean_cmd = 0.5 * (changes(start)[0] + changes(end)[0])
        max_cmd = changes(end)[0]
        observed = delta[3]
        if observed < 0:
            observed *= flex.spool_rho(np.array([mean_cmd]), axis=3)[0]
        stiffnesses = []
        # Calibrated cogging amplitude (0.01 Nm), number of electrical periods (50)
        # and absolute phase (zero) are fixed scene inputs across both poses.
        phase = np.deg2rad(50 * np.array([start["anglesDeg"][3], end["anglesDeg"][3]]))
        motor_prediction = force[0] + 2 / 0.03 * 0.01 * np.diff(np.sin(phase))[0]
        for applied in [*force, motor_prediction]:
            terms = _step_terms(anchors, pos, 3, [0, 1, 4], applied, delta, cfg_ea,
                                np.array(m666["N"]), np.array(m666["U"]), np.array(m666["Y"]),
                                flex_model=flex, force_high=max_cmd)
            if terms is None:
                raise ValueError(f'Unresolved geometry for {source}')
            a, b = terms
            stiffnesses.append(cfg_ea * b / (observed - a))
        result.append(dict(
            force_step_n=force.tolist(), inferred_ea_n=stiffnesses[:3],
            motor_model_step_n=motor_prediction, motor_model_ea_n=stiffnesses[3],
            encoder_pose_mm=pos.tolist(),
            top_spool_excess_n=top_excess(end), encoder_travel_deg=delta[3] / mm_deg[3],
            settle_100ms_deg=end["last100msTravelDeg"][3],
            distal_increment_fraction=force[2] / force[0],
        ))
    return result


if __name__ == "__main__":
    files = sorted(Path(sys.argv[1]).glob("*.json"))
    config = json.loads((HERE / "evidence/config.json").read_text())
    anchors = np.array([config["configured_anchors_mm"][key] for key in AXES])
    print(json.dumps({path.stem: analyze(path, config, anchors) for path in files if path.stem.startswith(("clean-", "worn-"))}, indent=2))
