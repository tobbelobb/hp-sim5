#ifndef HP_CALIBRATION_H
#define HP_CALIBRATION_H

// Caller-owned calibration decisions. All angles are in motor degrees and
// targets in effector millimetres. No motion, timers or I/O live here.
#ifdef __cplusplus
extern "C" {
#endif

// Find a sustained drop in incremental travel per unit of commanded force.
// The caller owns the time window, actuator limits, slip interlock and I/O.
// Only HP_EDGE_TRIAL requests another measurement. All other states are final.
typedef enum hp_edge_action {
    HP_EDGE_INVALID, HP_EDGE_TRIAL, HP_EDGE_FOUND, HP_EDGE_LIMIT,
    HP_EDGE_BAD_READING, HP_EDGE_SLIP, HP_EDGE_CANCELLED
} hp_edge_action;

typedef struct hp_edge_config {
    double start_n, cap_n, factor, fraction;
    double minimum_travel_deg, drift_limit_deg;
    unsigned max_trials;
} hp_edge_config;

typedef struct hp_edge_point {
    double force_n, travel_deg;
} hp_edge_point;

typedef struct hp_edge_search {
    hp_edge_config config;
    hp_edge_action action;
    unsigned trials;
    double request_n;
    hp_edge_point previous, edge;  // edge is confirmed only at HP_EDGE_FOUND
    double peak_deg_per_n, slope_deg_per_n, max_travel_deg;
    int has_slope;
} hp_edge_search;

hp_edge_action hp_edge_start(hp_edge_search *s, hp_edge_config config);
hp_edge_action hp_edge_cancel(hp_edge_search *s);
hp_edge_action hp_edge_update(hp_edge_search *s, double travel_deg, int moved, double fixed_drift_deg);

// Test reversible encoder coupling over one proposed interval at one
// preload. This is not a measurement of material remaining on the spool.
typedef enum hp_probe_action {
    HP_PROBE_INVALID, HP_PROBE_BASE, HP_PROBE_AWAY, HP_PROBE_RETURN,
    HP_PROBE_TOWARD, HP_PROBE_RESTORE, HP_PROBE_ACCEPT, HP_PROBE_DRIVE_LOST,
    HP_PROBE_HYSTERESIS, HP_PROBE_UNRESOLVED, HP_PROBE_REJECT, HP_PROBE_CANCELLED
} hp_probe_action;

typedef struct hp_probe_config {
    double start_mm, away_mm, toward_mm;
    double drive_mm_per_deg, sigma_floor_deg, drive_tolerance_mm;
} hp_probe_config;

typedef struct hp_probe_reading {
    double drive_deg, sensor_deg, drive_sigma_deg, sensor_sigma_deg;
} hp_probe_reading;

typedef struct hp_spool_probe {
    hp_probe_config config;
    hp_probe_action action;
    double target_mm;
    hp_probe_reading base, excursion;
    double outward_deg, inward_deg;
} hp_spool_probe;

int hp_probe_pending(const hp_spool_probe *s);
hp_probe_action hp_probe_cancel(hp_spool_probe *s);
// Supply an optional fresh baseline taken at the same preload.
hp_probe_action hp_probe_start(hp_spool_probe *s, hp_probe_config config, const hp_probe_reading *initial);
// Supply one settled reading after each requested move. Cancel on I/O failure.
hp_probe_action hp_probe_update(hp_spool_probe *s, hp_probe_reading r);

#ifdef __cplusplus
}
#endif

#endif
