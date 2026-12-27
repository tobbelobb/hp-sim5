// The Node host owns one native state per returned function. A call without
// arguments reads the current action. A reading advances that instance only.
#include <limits.h>
#include <math.h>
#include <node_api.h>
#include <stdlib.h>
#include <string.h>
#include "calibration.h"

static napi_value bad_args(napi_env env, const char *why)
{
    napi_throw_type_error(env, NULL, why);
    return NULL;
}

static void release(napi_env env, void *data, void *hint)
{
    (void)env;
    (void)hint;
    free(data);
}

static napi_value session(napi_env env, napi_callback fn, const void *initial, size_t size)
{
    void *state = malloc(size);
    if (!state)
        return bad_args(env, "Could not allocate calibration state");
    memcpy(state, initial, size);
    napi_value next;
    if (napi_create_function(env, "advance", NAPI_AUTO_LENGTH, fn, state, &next) != napi_ok ||
        napi_add_finalizer(env, next, state, release, NULL, NULL) != napi_ok) {
        free(state);
        return bad_args(env, "Could not create calibration session");
    }
    return next;
}

static int arguments(napi_env env, napi_callback_info info, double *out, void **state)
{
    napi_value args[11];
    size_t n = 11;
    if (napi_get_cb_info(env, info, &n, args, NULL, state) != napi_ok || n > 10)
        return -1;
    for (size_t i = 0; i < n; ++i)
        if (napi_get_value_double(env, args[i], &out[i]) != napi_ok)
            return -1;
    return (int)n;
}

static napi_value report(napi_env env, const char *action)
{
    napi_value result, label;
    if (napi_create_object(env, &result) != napi_ok ||
        napi_create_string_utf8(env, action, NAPI_AUTO_LENGTH, &label) != napi_ok ||
        napi_set_named_property(env, result, "action", label) != napi_ok)
        return NULL;
    return result;
}

static int number(napi_env env, napi_value obj, const char *name, double value)
{
    napi_value field;
    return napi_create_double(env, value, &field) == napi_ok &&
        napi_set_named_property(env, obj, name, field) == napi_ok;
}

static napi_value edge_next(napi_env env, napi_callback_info info)
{
    void *data;
    double v[10];
    const int n = arguments(env, info, v, &data);
    if (n != 0 && n != 3)
        return bad_args(env, "Expected travel, moved flag and fixed-anchor drift");
    hp_edge_search *s = data;
    if (n)
        hp_edge_update(s, v[0], v[1] != 0., v[2]);
    static const char *const labels[] = {
        [HP_EDGE_INVALID] = "invalid", [HP_EDGE_TRIAL] = "trial",
        [HP_EDGE_FOUND] = "found", [HP_EDGE_LIMIT] = "limit",
        [HP_EDGE_BAD_READING] = "badReading", [HP_EDGE_SLIP] = "slip",
        [HP_EDGE_CANCELLED] = "cancelled",
    };
    napi_value result = report(env, labels[s->action]);
    if (!result ||
        (s->action == HP_EDGE_TRIAL && !number(env, result, "force", s->request_n)) ||
        (s->has_slope && !number(env, result, "complianceDegPerN", s->slope_deg_per_n)) ||
        (s->action != HP_EDGE_TRIAL && s->edge.force_n > 0 &&
         (!number(env, result, "edgeForce", s->edge.force_n) ||
          !number(env, result, "edgeTravelDeg", s->edge.travel_deg) ||
          !number(env, result, "peakComplianceDegPerN", s->peak_deg_per_n))))
        return NULL;
    return result;
}

static napi_value start_edge(napi_env env, napi_callback_info info)
{
    double v[10];
    if (arguments(env, info, v, NULL) != 7 || !(v[6] >= 1 && v[6] <= UINT_MAX) ||
        v[6] != floor(v[6]))
        return bad_args(env, "Invalid edge-force search arguments");
    const hp_edge_config cfg = {v[0], v[1], v[2], v[3], v[4], v[5], (unsigned)v[6]};
    hp_edge_search state;
    if (hp_edge_start(&state, cfg) == HP_EDGE_INVALID)
        return bad_args(env, "Invalid edge-force search limits");
    return session(env, edge_next, &state, sizeof(state));
}

static hp_probe_reading reading(const double *v)
{
    const hp_probe_reading r = {v[0], v[1], v[2], v[3]};
    return r;
}

static napi_value probe_next(napi_env env, napi_callback_info info)
{
    void *data;
    double v[10];
    const int n = arguments(env, info, v, &data);
    if (n != 0 && n != 4)
        return bad_args(env, "Expected drive and sensor angles and both deviations");
    hp_spool_probe *s = data;
    if (n)
        hp_probe_update(s, reading(v));
    if (hp_probe_pending(s)) {
        napi_value request = report(env, "move");
        if (!request || !number(env, request, "targetMm", s->target_mm))
            return NULL;
        return request;
    }
    static const char *const labels[] = {
        [HP_PROBE_INVALID] = "invalid", [HP_PROBE_ACCEPT] = "accept",
        [HP_PROBE_DRIVE_LOST] = "driveLost", [HP_PROBE_HYSTERESIS] = "hysteresis",
        [HP_PROBE_UNRESOLVED] = "unresolved", [HP_PROBE_REJECT] = "reject",
        [HP_PROBE_CANCELLED] = "cancelled",
    };
    napi_value result = report(env, labels[s->action]);
    if (!result || !number(env, result, "sensorResponseDeg", s->inward_deg))
        return NULL;
    return result;
}

static napi_value start_probe(napi_env env, napi_callback_info info)
{
    double v[10];
    const int n = arguments(env, info, v, NULL);
    if (n != 6 && n != 10)
        return bad_args(env, "Expected probe settings and optional baseline");
    const hp_probe_config cfg = {v[0], v[1], v[2], v[3], v[4], v[5]};
    hp_spool_probe state;
    hp_probe_reading initial;
    if (n == 10)
        initial = reading(v + 6);
    if (hp_probe_start(&state, cfg, n == 10 ? &initial : NULL) == HP_PROBE_INVALID)
        return bad_args(env, "Invalid spool probe limits");
    return session(env, probe_next, &state, sizeof(state));
}

static napi_value initialize(napi_env env, napi_value exports)
{
    const napi_property_descriptor entries[] = {
        {"startEdge", NULL, start_edge, NULL, NULL, NULL, napi_default, NULL},
        {"startProbe", NULL, start_probe, NULL, NULL, NULL, napi_default, NULL}
    };
    if (napi_define_properties(env, exports, 2, entries) != napi_ok)
        return NULL;
    return exports;
}

NAPI_MODULE(hp_calibration, initialize)
