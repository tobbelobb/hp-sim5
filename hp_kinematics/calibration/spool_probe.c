#include "calibration.h"
#include <math.h>

int hp_probe_pending(const hp_spool_probe *s)
{
    return s->action >= HP_PROBE_BASE && s->action <= HP_PROBE_RESTORE;
}

hp_probe_action hp_probe_cancel(hp_spool_probe *s)
{
    if (hp_probe_pending(s))
        s->action = HP_PROBE_CANCELLED;
    return s->action;
}

static inline int hp_probe_valid(hp_probe_reading r)
{
    return isfinite(r.drive_deg) && isfinite(r.sensor_deg) &&
           isfinite(r.drive_sigma_deg) && r.drive_sigma_deg >= 0 &&
           isfinite(r.sensor_sigma_deg) && r.sensor_sigma_deg >= 0;
}

static inline int
hp_probe_tracks(const hp_probe_config *c, hp_probe_reading r, double target_mm)
{
    const double tolerance = fmax(5 * fmax(c->sigma_floor_deg, r.drive_sigma_deg),
                                  c->drive_tolerance_mm / c->drive_mm_per_deg);
    return hp_probe_valid(r) && isfinite(tolerance) &&
           fabs(r.drive_deg - target_mm / c->drive_mm_per_deg) <= tolerance;
}

static inline double hp_probe_threshold(double floor_deg, double a, double b)
{
    return 5 * hypot(fmax(floor_deg, a), fmax(floor_deg, b));
}

hp_probe_action hp_probe_start(hp_spool_probe *s, hp_probe_config config, const hp_probe_reading *initial)
{
    const hp_probe_reading none = {0, 0, 0, 0};
    s->config = config;
    s->base = s->excursion = none;
    s->outward_deg = s->inward_deg = 0;
    s->target_mm = config.start_mm;
    // The caller supplies both targets and has already checked travel
    // limits. Never invent another target or extrapolate past the probe.
    if (!isfinite(config.start_mm) || !isfinite(config.away_mm) ||
        !isfinite(config.toward_mm) || !isfinite(config.drive_mm_per_deg) ||
        !(config.drive_mm_per_deg > 0) || !isfinite(config.sigma_floor_deg) ||
        config.sigma_floor_deg < 0 || !isfinite(config.drive_tolerance_mm) ||
        config.drive_tolerance_mm < 0 ||
        !((config.away_mm < config.start_mm && config.start_mm < config.toward_mm) ||
          (config.toward_mm < config.start_mm && config.start_mm < config.away_mm)))
        return s->action = HP_PROBE_INVALID;
    if (initial && hp_probe_tracks(&config, *initial, config.start_mm)) {
        s->base = *initial;
        s->target_mm = config.away_mm;
        return s->action = HP_PROBE_AWAY;
    }
    return s->action = HP_PROBE_BASE;
}

// Supply one settled reading after each requested move. If the transport
// fails, cancel instead. A failed transport must never trigger a blind retry.
hp_probe_action hp_probe_update(hp_spool_probe *s, hp_probe_reading r)
{
    if (!hp_probe_pending(s))
        return s->action;
    const hp_probe_config *c = &s->config;
    if (s->action == HP_PROBE_BASE) {
        if (!hp_probe_valid(r))
            return s->action = HP_PROBE_INVALID;
        if (!hp_probe_tracks(c, r, c->start_mm))
            return s->action = HP_PROBE_UNRESOLVED;
        s->base = r;
        s->target_mm = c->away_mm;
        return s->action = HP_PROBE_AWAY;
    }
    if (s->action == HP_PROBE_AWAY || s->action == HP_PROBE_TOWARD) {
        s->excursion = r;
        s->target_mm = c->start_mm;
        return s->action = s->action == HP_PROBE_AWAY ? HP_PROBE_RETURN : HP_PROBE_RESTORE;
    }

    // Restore the starting drive position before accepting or rejecting
    // either excursion. A drive mismatch is a hard failure for the caller.
    const hp_probe_reading base = s->base;
    const double drive_limit = fmax(c->drive_tolerance_mm / c->drive_mm_per_deg,
        hp_probe_threshold(c->sigma_floor_deg, base.drive_sigma_deg, r.drive_sigma_deg));
    if (!isfinite(drive_limit) || !isfinite(r.drive_deg) || !isfinite(r.drive_sigma_deg) || r.drive_sigma_deg < 0 ||
        fabs(base.drive_deg - r.drive_deg) > drive_limit)
        return s->action = HP_PROBE_DRIVE_LOST;
    const double sensor_limit = hp_probe_threshold(c->sigma_floor_deg,
        base.sensor_sigma_deg, r.sensor_sigma_deg);
    if (!hp_probe_valid(r) || !isfinite(sensor_limit) || fabs(base.sensor_deg - r.sensor_deg) > sensor_limit)
        return s->action = HP_PROBE_HYSTERESIS;

    const hp_probe_reading e = s->excursion;
    const double response = e.sensor_deg - base.sensor_deg;
    const double threshold = hp_probe_threshold(c->sigma_floor_deg, base.sensor_sigma_deg,
                                                e.sensor_sigma_deg);
    if (s->action == HP_PROBE_RETURN) {
        if (!hp_probe_tracks(c, e, c->away_mm) || !isfinite(response) || !(fabs(response) > threshold))
            return s->action = HP_PROBE_UNRESOLVED;
        s->outward_deg = response;
        s->target_mm = c->toward_mm;
        return s->action = HP_PROBE_TOWARD;
    }
    s->inward_deg = response;
    const int accepted = hp_probe_tracks(c, e, c->toward_mm) && isfinite(response) && fabs(response) > threshold &&
                         s->outward_deg * response < 0;
    return s->action = accepted ? HP_PROBE_ACCEPT : HP_PROBE_REJECT;
}
