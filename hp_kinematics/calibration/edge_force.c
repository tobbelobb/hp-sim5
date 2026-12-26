#include "calibration.h"
#include <math.h>

hp_edge_action hp_edge_start(hp_edge_search *s, hp_edge_config config)
{
    const hp_edge_point none = {0, 0};
    s->config = config;
    s->trials = 0;
    s->request_n = 0;
    s->previous = s->edge = none;
    s->has_slope = 0;
    s->max_travel_deg = s->slope_deg_per_n = s->peak_deg_per_n = 0;
    if (!isfinite(config.start_n) || config.start_n <= 0 ||
        !isfinite(config.cap_n) || config.cap_n <= 0 ||
        !isfinite(config.factor) || config.factor <= 1 ||
        !(config.fraction > 0 && config.fraction < 1) ||
        !isfinite(config.minimum_travel_deg) || config.minimum_travel_deg < 0 ||
        !isfinite(config.drift_limit_deg) || config.drift_limit_deg < 0 ||
        !config.max_trials)
        return s->action = HP_EDGE_INVALID;
    s->request_n = fmin(config.start_n, config.cap_n);
    return s->action = HP_EDGE_TRIAL;
}

hp_edge_action hp_edge_cancel(hp_edge_search *s)
{
    if (s->action == HP_EDGE_TRIAL) {
        const hp_edge_point none = {0, 0};
        s->edge = none;
        s->action = HP_EDGE_CANCELLED;
    }
    return s->action;
}

hp_edge_action hp_edge_update(hp_edge_search *s, double travel_deg, int moved, double fixed_drift_deg)
{
    if (s->action != HP_EDGE_TRIAL)
        return s->action;
    const hp_edge_point none = {0, 0};
    const hp_edge_config *c = &s->config;
    ++s->trials;
    s->has_slope = 0;
    if (isfinite(travel_deg))
        s->max_travel_deg = fmax(s->max_travel_deg, travel_deg);
    if (!isfinite(travel_deg) || !isfinite(fixed_drift_deg) ||
        fabs(fixed_drift_deg) > c->drift_limit_deg) {
        // Report the last useful point for diagnostics. Never retry a slip.
        s->edge = s->previous;
        return s->action = (!isfinite(travel_deg) || !isfinite(fixed_drift_deg))
            ? HP_EDGE_BAD_READING : HP_EDGE_SLIP;
    }

    if (moved && travel_deg >= c->minimum_travel_deg) {
        if (s->previous.force_n > 0) {
            const double slope = (travel_deg - s->previous.travel_deg) /
                                 (s->request_n - s->previous.force_n);
            if (!isfinite(slope)) {
                s->edge = s->previous;
                return s->action = HP_EDGE_BAD_READING;
            }
            s->has_slope = 1;
            s->slope_deg_per_n = slope;
            s->peak_deg_per_n = fmax(s->peak_deg_per_n, slope);
            // Confirm two consecutive declines. A single flat sample can
            // also occur as the line first breaks free.
            if (slope < c->fraction * s->peak_deg_per_n) {
                if (s->edge.force_n > 0)
                    return s->action = HP_EDGE_FOUND;
                s->edge = s->previous;
            } else {
                s->edge = none;
            }
        }
        s->previous.force_n = s->request_n;
        s->previous.travel_deg = travel_deg;
    } else {
        s->previous = s->edge = none;
    }

    const double next = fmin(s->request_n * c->factor, c->cap_n);
    if (s->trials >= c->max_trials || next <= s->request_n) {
        s->edge = none;
        return s->action = HP_EDGE_LIMIT;
    }
    s->request_n = next;
    return s->action;
}
