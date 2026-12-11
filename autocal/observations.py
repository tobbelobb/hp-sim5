"""Project recordings onto the hardware observation contract (physics/autocal_observation.md)."""
from pathlib import Path

from autocal.json_schema import load_json_file, validate_payload


def _fields(names, **structured):
    return dict.fromkeys(names.split()) | structured


def _select(value, shape):
    # Shape leaves are JSON scalars or arrays of scalars. No opaque objects cross this boundary.
    if value is None:
        return None
    if isinstance(shape, dict):
        if not isinstance(value, dict):
            raise ValueError("Expected an object in calibration observations")
        return {key: _select(value[key], child) for key, child in shape.items() if key in value}
    if isinstance(shape, list):
        if not isinstance(value, list):
            raise ValueError("Expected an array in calibration observations")
        return [_select(item, shape[0]) for item in value]
    if isinstance(value, list):
        return [_select(item, None) for item in value]
    return None if isinstance(value, dict) else value


_LINE_CONFIG = _fields("R H L J U O N W I X T Y S Q K V Z structural_compliance stiffness_provenance")
_TUNING = _fields(
    "active_anchor auto_tuned d_max_deg edge_at_cap edge_reason fixed_anchor force_cap force_edge "
    "force_low_n force_max_n force_mid_n force_start force_start_bracket_no force_start_bracket_yes "
    "idle_force_final idle_force_initial method noise_duration_ms noise_samples "
    "noise_sigma_deg pullout_force_n rest_anchors stall_speed_deg_per_sec stall_window_ms tuned_at "
    "torque_low_n torque_mid_n torque_max_n",
    edge_fit=_fields("dMax k nUsed ok rmse x0"),
    edge_samples=[_fields("force moved stalled travelDeg")],
    edge_saturation=_fields("highForce highTravelDeg lowForce lowTravelDeg relDiff"),
    move_thresholds_deg=_fields("active residual_active residual_sum",
                                other_by_anchor=_fields("0 1 2 3 4 5 6 7")),
)
_TRACE = _fields(
    "session_id clock encoder_rezeroed read_count read time_ms angles_deg mm_per_degree "
    "forces_n requested_forces_n command_outcomes setpoint_outcomes force_source",
)
_POINT = _fields(
    "l_drive l_sensor l_drive_mu l_sensor_mu raw_angles_deg raw_angles_zero_tension_deg approach_angles_deg "
    "clock_source clock_time_ms collection_attempt drive_setpoint_mm fixed_anchor_compensation_mm "
    "fixed_error_angles_deg fixed_error_angles_mu_deg fixed_target_angles_deg mu sigma "
    "noise_clock_end_ms noise_clock_start_ms noise_warnings sample_count sample_duration_ms "
    "sampling_hz sensor_force_n source_drive_anchor source_sensor_anchor spool_reserve_method "
    "spool_trace_reads spool_trace_session step_count step_index timestamp_ms",
    extra_sensor_ranges=[_fields("anchor force_n length_mm length_mu_mm accepted reason")],
)
_LEVEL = _fields(
    "clock_ms direction force_command_clock_ms force_n mu_deg sigma_deg spool_trace_reads spool_trace_session",
    trace=_fields("angles_deg reads t_ms"),
)
_PROBE = _fields(
    "achieved_electrical_phase_deg achieved_sensor_delta_deg antiphase_verified clock_source "
    "constant_force_anchors direction drive_anchor held_anchors pair_id phase_role sensor_anchor",
    constant_forces_n=_fields("0 1 2 3 4 5 6 7"),
    antiphase_positioning=_fields(
        "achieved_electrical_phase_deg achieved_sensor_delta_deg elapsed_ms period_deg "
        "restored_sensor_delta_deg status reason",
        moves=[_fields("drive_inward_mm drive_move_mm sensor_delta_deg")],
    ),
    levels=[_LEVEL],
    phase_levels=[_fields("companion_force_n companion_level electrical_phase_deg primary_force_n primary_level verified")],
)
_FORCES = _fields("forceLow forceMid forceMax sensorCollectionForce")
_RECOVERY = _fields("discarded_attempt anchor drift_deg direction", previous_forces=_FORCES, reduced_forces=_FORCES)
_COUPLING = _fields("accepted reason sensor_force_n sensor_response_deg tested_drive_mm")
_SWEEP = _fields(
    "id fixed_anchors fixed_lengths drive_anchor sensor_anchor",
    data_points=[_POINT],
    drive_range=_fields("start end unit"),
    metadata=_fields(
        "feed_rate sensor_force_n sensor_force_profile sensor_force_profile_model settle_ms "
        "strand_tension_n sweep_method",
        slip_recoveries=[_RECOVERY],
        mesh=_fields("id held_anchor held_length_mm visit row"),
        compliance_probes=[_PROBE],
        direction_forces=[_fields("drive_anchor pullout_force_n sensor_anchor sensor_force_n")],
        spool_reserves=[_fields(
            "direction first_drive_mm guarded_sensor_rewind_mm guarded_start_drive_mm initial_half_turn_required "
            "raw_measured_drive_interval_mm required_sensor_rewind_mm sensor_payout_mm",
            coupling_probes=[_COUPLING],
        )],
    ),
)
_DATASET = _fields(
    "version machine_type num_anchors dimensions timestamp observation_protocol",
    config=_fields(
        "angles_unit lengths_unit extra_sensors_enabled max_travel_mm mm_per_degree force_contrast_enabled stiffness_provenance "
        "encoder_noise_origin_deg encoder_noise_origin_mm",
        m666_before_data_collection=_LINE_CONFIG, m666_adjusted_by_data_collector=_LINE_CONFIG,
        m666=_LINE_CONFIG, m666_before=_LINE_CONFIG, m666_after=_LINE_CONFIG,
        m669=_fields("R V"),
        m92=_fields("X Y Z U V W A B C D E"),
        force_tuning=_TUNING, torque_tuning=_TUNING,
        noise_model=_fields("project_zero_tension"),
        encoder_noise=_fields("method min_samples sample_count sample_interval_ms sample_rate_hz sigma_floor_deg units"),
        notes=_fields("base_radii_forced_mm buildup_factor_forced"),
    ),
    sweeps=[_SWEEP],
    acquisition_rejections=[_fields(
        "fixed_anchors fixed_lengths drive_anchor sensor_anchor reason direction",
        evidence=_fields("rawDriveInterval retained_points anchor drift_deg",
                         recoveries=[_RECOVERY], coupling_probes=[_COUPLING]),
    )],
    spool_trace=[_TRACE],
)


def hardware_observations(recording: dict) -> dict:
    """Return a fresh observation tree, dropping instrumentation even from legacy recordings."""
    return _select(recording, _DATASET)


def load_observations(path: Path) -> dict:
    dataset = hardware_observations(load_json_file(path))
    validate_payload(dataset, schema="sweep_dataset", source=str(path))
    return dataset
