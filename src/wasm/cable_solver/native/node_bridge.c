// Node-API host for the same Rust C ABI used by Wasm. No physics lives here.
#define NAPI_VERSION 8
#include <node_api.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PATH_HEADER 9
#define PATH_LINK 5
#define PATH_JOINT 16

typedef struct PhysicsWorld PhysicsWorld;
extern PhysicsWorld *engine_create(const double *, size_t, const double *, size_t);
extern void engine_destroy(PhysicsWorld *);
extern intptr_t engine_step(PhysicsWorld *, double);
extern intptr_t engine_step_n(PhysicsWorld *, double, size_t, size_t *);
extern double *engine_entities(PhysicsWorld *);
extern double *engine_options(PhysicsWorld *);
extern double *engine_path(PhysicsWorld *, size_t);
extern size_t engine_path_len(PhysicsWorld *, size_t);
extern uint32_t engine_topology_version(const PhysicsWorld *);
extern size_t engine_options_len(void);
extern void engine_set_cable_spool_params(PhysicsWorld *, size_t, double, double, double);
extern void engine_set_cable_series_compliance(PhysicsWorld *, size_t, double);
extern void engine_set_line_contact(PhysicsWorld *, double, double, double, double);
extern size_t engine_line_contacts(const PhysicsWorld *, double *, size_t);
extern void engine_show_line_contact(PhysicsWorld *, double, double, double, double);
extern uint32_t engine_bed_lines(const PhysicsWorld *);
extern uint32_t engine_lines_inside(const PhysicsWorld *, double, double, double, double, double);
extern void engine_raise_print(PhysicsWorld *, const double *, size_t, uint32_t);
extern void engine_clear_print(PhysicsWorld *, uint32_t);
extern size_t engine_line_bends(PhysicsWorld *);
extern const double *engine_line_bends_data(const PhysicsWorld *);
extern size_t engine_spool_state_len(const PhysicsWorld *, size_t);
extern size_t engine_export_spool_state(const PhysicsWorld *, size_t, double *, size_t);
extern uint32_t engine_import_spool_state(PhysicsWorld *, size_t, const double *, size_t, uint32_t);
extern double engine_spool_geom_stored(const PhysicsWorld *, size_t, size_t);
extern double engine_predict_spool_stored_after_rotation(const PhysicsWorld *, size_t, size_t, double, uint32_t);

typedef struct {
    PhysicsWorld *world;
    size_t refs, entities, paths;
    int closed;
    // Weak references: views retain the allocation, never the JS world object.
    napi_ref *buffers;
} Host;

#define CHECK(call) do { if ((call) != napi_ok) { \
    napi_throw_error(env, NULL, "Native physics Node-API call failed"); return NULL; \
} } while (0)

static void release(Host *host) {
    if (--host->refs) return;
    engine_destroy(host->world);
    free(host->buffers);
    free(host);
}
static void finalize_buffer(napi_env env, void *data, void *hint) {
    (void)env; (void)data;
    release(hint);
}
static void finalize_host(napi_env env, void *data, void *hint) {
    (void)hint;
    Host *host = data;
    for (size_t i = 0; i < host->paths + 2; i++)
        if (host->buffers[i]) napi_delete_reference(env, host->buffers[i]);
    release(host);
}
static napi_value buffer_view(napi_env env, Host *host, size_t slot, double *data, size_t len) {
    napi_value buffer, array;
    if (host->buffers[slot]) {
        CHECK(napi_get_reference_value(env, host->buffers[slot], &buffer));
        if (buffer) {
            CHECK(napi_create_typedarray(env, napi_float64_array, len, buffer, 0, &array));
            return array;
        }
        CHECK(napi_delete_reference(env, host->buffers[slot]));
        host->buffers[slot] = NULL;
    }
    CHECK(napi_create_external_arraybuffer(env, data, len * sizeof(double), finalize_buffer, host, &buffer));
    host->refs++;
    CHECK(napi_create_reference(env, buffer, 0, &host->buffers[slot]));
    CHECK(napi_create_typedarray(env, napi_float64_array, len, buffer, 0, &array));
    return array;
}
static int detach(napi_env env, Host *host, size_t slot) {
    if (!host->buffers[slot]) return 1;
    napi_value buffer;
    bool detached;
    if (napi_get_reference_value(env, host->buffers[slot], &buffer) != napi_ok) return 0;
    if (buffer && (napi_is_detached_arraybuffer(env, buffer, &detached) != napi_ok ||
        (!detached && napi_detach_arraybuffer(env, buffer) != napi_ok))) return 0;
    if (napi_delete_reference(env, host->buffers[slot]) != napi_ok) return 0;
    host->buffers[slot] = NULL;
    return 1;
}
static Host *receiver(napi_env env, napi_callback_info info, size_t *argc, napi_value *args) {
    napi_value self;
    Host *host = NULL;
    if (napi_get_cb_info(env, info, argc, args, &self, NULL) != napi_ok ||
        napi_unwrap(env, self, (void **)&host) != napi_ok || !host) {
        napi_throw_type_error(env, NULL, "Expected a native physics world"); return NULL;
    }
    if (host->closed) { napi_throw_error(env, NULL, "Native physics world is disposed"); return NULL; }
    return host;
}
static napi_value entities(napi_env env, napi_callback_info info) {
    size_t argc = 0; Host *host = receiver(env, info, &argc, NULL);
    return host ? buffer_view(env, host, 0, engine_entities(host->world), host->entities * 160) : NULL;
}
static napi_value options(napi_env env, napi_callback_info info) {
    size_t argc = 0; Host *host = receiver(env, info, &argc, NULL);
    return host ? buffer_view(env, host, 1, engine_options(host->world), engine_options_len()) : NULL;
}
static napi_value path(napi_env env, napi_callback_info info) {
    size_t argc = 1; napi_value args[1];
    Host *host = receiver(env, info, &argc, args); if (!host) return NULL;
    double index;
    if (argc != 1 || napi_get_value_double(env, args[0], &index) != napi_ok ||
        !isfinite(index) || index < 0 || index >= host->paths || index != floor(index)) {
        napi_throw_range_error(env, NULL, "Invalid native path index"); return NULL;
    }
    return buffer_view(env, host, (size_t)index + 2, engine_path(host->world, (size_t)index),
        engine_path_len(host->world, (size_t)index));
}
static napi_value step(napi_env env, napi_callback_info info) {
    size_t argc = 1; napi_value args[1], result;
    Host *host = receiver(env, info, &argc, args); if (!host) return NULL;
    double dt;
    if (argc != 1 || napi_get_value_double(env, args[0], &dt) != napi_ok || !isfinite(dt) || dt < 0) {
        napi_throw_range_error(env, NULL, "Native timestep must be nonnegative and finite"); return NULL;
    }
    uint32_t before = engine_topology_version(host->world);
    intptr_t status = engine_step(host->world, dt);
    if (status < 0) {
        napi_throw_range_error(env, NULL, status == -2 ? "Cable constraints did not converge" : "Non-finite physics step");
        return NULL;
    }
    if (status > 0) {
        char message[96];
        snprintf(message, sizeof message, "Non-finite physics position at entity row %zu", (size_t)status - 1);
        napi_throw_range_error(env, NULL, message); return NULL;
    }
    uint32_t after = engine_topology_version(host->world);
    // Rust can reallocate path storage during split/merge. JS cannot run during
    // this synchronous call; detach old views before returning to JS.
    if (before != after) for (size_t i = 2; i < host->paths + 2; i++) {
        if (!detach(env, host, i)) {
            napi_fatal_error("native physics", NAPI_AUTO_LENGTH, "Cannot detach obsolete path view", NAPI_AUTO_LENGTH);
        }
    }
    CHECK(napi_create_uint32(env, after, &result)); return result;
}
static napi_value step_many(napi_env env, napi_callback_info info) {
    size_t argc = 2; napi_value args[2], result, steps_val, topo_val;
    Host *host = receiver(env, info, &argc, args); if (!host) return NULL;
    double dt, count_d;
    if (argc != 2 || napi_get_value_double(env, args[0], &dt) != napi_ok || !isfinite(dt) || dt < 0 ||
        napi_get_value_double(env, args[1], &count_d) != napi_ok || !isfinite(count_d) || count_d < 0 ||
        count_d != floor(count_d) || count_d > 1e9) {
        napi_throw_range_error(env, NULL, "Invalid native stepMany arguments"); return NULL;
    }
    uint32_t before = engine_topology_version(host->world);
    size_t done = 0;
    intptr_t status = engine_step_n(host->world, dt, (size_t)count_d, &done);
    uint32_t after = engine_topology_version(host->world);
    if (before != after) for (size_t i = 2; i < host->paths + 2; i++) {
        if (!detach(env, host, i)) {
            napi_fatal_error("native physics", NAPI_AUTO_LENGTH, "Cannot detach obsolete path view", NAPI_AUTO_LENGTH);
        }
    }
    if (status < 0) {
        napi_throw_range_error(env, NULL, status == -2 ? "Cable constraints did not converge" : "Non-finite physics step");
        return NULL;
    }
    if (status > 0) {
        char message[96];
        snprintf(message, sizeof message, "Non-finite physics position at entity row %zu", (size_t)status - 1);
        napi_throw_range_error(env, NULL, message); return NULL;
    }
    CHECK(napi_create_object(env, &result));
    CHECK(napi_create_uint32(env, (uint32_t)done, &steps_val));
    CHECK(napi_create_uint32(env, after, &topo_val));
    CHECK(napi_set_named_property(env, result, "steps", steps_val));
    CHECK(napi_set_named_property(env, result, "topology", topo_val));
    return result;
}
static napi_value dispose(napi_env env, napi_callback_info info) {
    size_t argc = 0; Host *host = receiver(env, info, &argc, NULL); if (!host) return NULL;
    for (size_t i = 0; i < host->paths + 2; i++) if (!detach(env, host, i)) {
        napi_throw_error(env, NULL, "Cannot detach native physics view"); return NULL;
    }
    host->closed = 1;
    napi_value result; CHECK(napi_get_undefined(env, &result)); return result;
}
static int doubles(napi_env env, napi_value value, double **data, size_t *len) {
    napi_typedarray_type type;
    if (napi_get_typedarray_info(env, value, &type, len, (void **)data, NULL, NULL) != napi_ok ||
        type != napi_float64_array) return 0;
    return 1;
}
static int index_valid(double value, size_t count) {
    return isfinite(value) && value >= 0 && value < count && value == floor(value);
}
static napi_value set_cable_spool_params(napi_env env, napi_callback_info info) {
    size_t argc = 4; napi_value args[4], result;
    Host *host = receiver(env, info, &argc, args); if (!host) return NULL;
    double index, kr, strained_mode, init_f;
    if (argc != 4 || napi_get_value_double(env, args[0], &index) != napi_ok ||
        !index_valid(index, host->paths) ||
        napi_get_value_double(env, args[1], &kr) != napi_ok ||
        napi_get_value_double(env, args[2], &strained_mode) != napi_ok ||
        napi_get_value_double(env, args[3], &init_f) != napi_ok) {
        napi_throw_range_error(env, NULL, "Invalid native cable spool params"); return NULL;
    }
    engine_set_cable_spool_params(host->world, (size_t)index, kr, strained_mode, init_f);
    CHECK(napi_get_undefined(env, &result)); return result;
}
static napi_value set_cable_series_compliance(napi_env env, napi_callback_info info) {
    size_t argc = 2; napi_value args[2], result;
    Host *host = receiver(env, info, &argc, args); if (!host) return NULL;
    double index, series_compliance;
    if (argc != 2 || napi_get_value_double(env, args[0], &index) != napi_ok ||
        !index_valid(index, host->paths) ||
        napi_get_value_double(env, args[1], &series_compliance) != napi_ok) {
        napi_throw_range_error(env, NULL, "Invalid native cable series compliance"); return NULL;
    }
    engine_set_cable_series_compliance(host->world, (size_t)index, series_compliance);
    CHECK(napi_get_undefined(env, &result)); return result;
}
static napi_value line_contact(napi_env env, napi_callback_info info, void (*set)(PhysicsWorld *, double, double, double, double)) {
    size_t argc = 4; napi_value args[4], result;
    Host *host = receiver(env, info, &argc, args); if (!host) return NULL;
    double values[4];
    for (size_t i = 0; i < 4; i++) if (argc != 4 || napi_get_value_double(env, args[i], &values[i]) != napi_ok || !isfinite(values[i])) {
        napi_throw_range_error(env, NULL, "Invalid native line contact"); return NULL;
    }
    set(host->world, values[0], values[1], values[2], values[3]);
    CHECK(napi_get_undefined(env, &result)); return result;
}
static napi_value set_line_contact(napi_env env, napi_callback_info info) { return line_contact(env, info, engine_set_line_contact); }
static napi_value show_line_contact(napi_env env, napi_callback_info info) { return line_contact(env, info, engine_show_line_contact); }
static napi_value line_contacts(napi_env env, napi_callback_info info) {
    size_t argc = 0; napi_value buffer, array;
    Host *host = receiver(env, info, &argc, NULL); if (!host) return NULL;
    size_t len = engine_line_contacts(host->world, NULL, 0);
    double *data = NULL;
    CHECK(napi_create_arraybuffer(env, len * sizeof(double), (void **)&data, &buffer));
    if (len > 0) engine_line_contacts(host->world, data, len);
    CHECK(napi_create_typedarray(env, napi_float64_array, len, buffer, 0, &array));
    return array;
}
static napi_value bed_lines(napi_env env, napi_callback_info info) {
    size_t argc = 0; napi_value result;
    Host *host = receiver(env, info, &argc, NULL); if (!host) return NULL;
    CHECK(napi_create_uint32(env, engine_bed_lines(host->world), &result)); return result;
}
static napi_value lines_inside(napi_env env, napi_callback_info info) {
    size_t argc = 5; napi_value args[5], result; double block[5];
    Host *host = receiver(env, info, &argc, args); if (!host) return NULL;
    for (size_t i = 0; i < 5; ++i) {
        if (i >= argc || napi_get_value_double(env, args[i], &block[i]) != napi_ok) {
            napi_throw_range_error(env, NULL, "Invalid native block"); return NULL;
        }
    }
    CHECK(napi_get_boolean(env, engine_lines_inside(host->world, block[0], block[1], block[2], block[3], block[4]), &result));
    return result;
}
static napi_value raise_print(napi_env env, napi_callback_info info) {
    size_t argc = 2, len = 0; napi_value args[2]; bool shown = false;
    Host *host = receiver(env, info, &argc, args); if (!host) return NULL;
    double *cells = NULL;
    if (argc != 2 || !doubles(env, args[0], &cells, &len) || napi_get_value_bool(env, args[1], &shown) != napi_ok) {
        napi_throw_range_error(env, NULL, "Invalid native print cells"); return NULL;
    }
    engine_raise_print(host->world, cells, len, shown); return NULL;
}
static napi_value clear_print(napi_env env, napi_callback_info info) {
    size_t argc = 1; napi_value args[1]; bool shown = false;
    Host *host = receiver(env, info, &argc, args); if (!host) return NULL;
    if (argc != 1 || napi_get_value_bool(env, args[0], &shown) != napi_ok) {
        napi_throw_range_error(env, NULL, "Invalid native print"); return NULL;
    }
    engine_clear_print(host->world, shown); return NULL;
}
static napi_value line_bends(napi_env env, napi_callback_info info) {
    size_t argc = 0; napi_value buffer, array;
    Host *host = receiver(env, info, &argc, NULL); if (!host) return NULL;
    size_t len = engine_line_bends(host->world);
    double *data = NULL;
    CHECK(napi_create_arraybuffer(env, len * sizeof(double), (void **)&data, &buffer));
    if (len > 0) memcpy(data, engine_line_bends_data(host->world), len * sizeof(double));
    CHECK(napi_create_typedarray(env, napi_float64_array, len, buffer, 0, &array));
    return array;
}
static napi_value export_spool_state(napi_env env, napi_callback_info info) {
    size_t argc = 1; napi_value args[1], buffer, array;
    Host *host = receiver(env, info, &argc, args); if (!host) return NULL;
    double index;
    if (argc != 1 || napi_get_value_double(env, args[0], &index) != napi_ok ||
        !index_valid(index, host->paths)) {
        napi_throw_range_error(env, NULL, "Invalid native path index"); return NULL;
    }
    size_t len = engine_spool_state_len(host->world, (size_t)index);
    double *data = NULL;
    CHECK(napi_create_arraybuffer(env, len * sizeof(double), (void **)&data, &buffer));
    if (len > 0) engine_export_spool_state(host->world, (size_t)index, data, len);
    CHECK(napi_create_typedarray(env, napi_float64_array, len, buffer, 0, &array));
    return array;
}
static napi_value import_spool_state(napi_env env, napi_callback_info info) {
    size_t argc = 3, len = 0; napi_value args[3], result;
    Host *host = receiver(env, info, &argc, args); if (!host) return NULL;
    double index, *data = NULL;
    bool restored = false;
    if (argc < 2 || (argc == 3 && napi_get_value_bool(env, args[2], &restored) != napi_ok) || napi_get_value_double(env, args[0], &index) != napi_ok ||
        !index_valid(index, host->paths) || !doubles(env, args[1], &data, &len)) {
        napi_throw_range_error(env, NULL, "Invalid native spool state import"); return NULL;
    }
    static const double empty = 0;
    uint32_t ok = engine_import_spool_state(host->world, (size_t)index, data ? data : &empty, len, restored);
    CHECK(napi_get_boolean(env, ok != 0, &result)); return result;
}
static napi_value spool_geom_stored(napi_env env, napi_callback_info info) {
    size_t argc = 2; napi_value args[2], result;
    Host *host = receiver(env, info, &argc, args); if (!host) return NULL;
    double index, side;
    if (argc != 2 || napi_get_value_double(env, args[0], &index) != napi_ok ||
        !index_valid(index, host->paths) ||
        napi_get_value_double(env, args[1], &side) != napi_ok || !index_valid(side, 2)) {
        napi_throw_range_error(env, NULL, "Invalid native spool geom query"); return NULL;
    }
    CHECK(napi_create_double(env, engine_spool_geom_stored(host->world, (size_t)index, (size_t)side), &result));
    return result;
}
static napi_value predict_spool_stored_after_rotation(napi_env env, napi_callback_info info) {
    size_t argc = 4; napi_value args[4], result;
    Host *host = receiver(env, info, &argc, args); if (!host) return NULL;
    double index, side, delta_angle;
    bool layering;
    if (argc != 4 || napi_get_value_double(env, args[0], &index) != napi_ok ||
        !index_valid(index, host->paths) ||
        napi_get_value_double(env, args[1], &side) != napi_ok || !index_valid(side, 2) ||
        napi_get_value_double(env, args[2], &delta_angle) != napi_ok ||
        napi_get_value_bool(env, args[3], &layering) != napi_ok) {
        napi_throw_range_error(env, NULL, "Invalid native spool rotation prediction"); return NULL;
    }
    double predicted = engine_predict_spool_stored_after_rotation(
        host->world, (size_t)index, (size_t)side, delta_angle, layering ? 1u : 0u);
    CHECK(napi_create_double(env, predicted, &result)); return result;
}
static napi_value create(napi_env env, napi_callback_info info) {
    size_t argc = 3, entity_len, path_len;
    napi_value args[3], object;
    double *entity_data, *path_data, path_count;
    CHECK(napi_get_cb_info(env, info, &argc, args, NULL, NULL));
    if (argc != 3 || !doubles(env, args[0], &entity_data, &entity_len) || entity_len % 160 ||
        !doubles(env, args[1], &path_data, &path_len) ||
        napi_get_value_double(env, args[2], &path_count) != napi_ok || !isfinite(path_count) ||
        path_count < 0 || path_count > path_len || path_count != floor(path_count)) {
        napi_throw_type_error(env, NULL, "Expected prepared Float64Array entity/path records and path count"); return NULL;
    }
    size_t count = entity_len / 160, cursor = 0;
    for (size_t i = 0; i < count; i++) {
        double parent = entity_data[i * 160 + 50];
        if (parent != -1 && (!index_valid(parent, count) || parent == i)) {
            napi_throw_range_error(env, NULL, "Invalid prepared parent index"); return NULL;
        }
    }
    for (size_t i = 0; i < count; i++) {
        size_t ancestor = i, depth = 0;
        while (entity_data[ancestor * 160 + 50] >= 0) {
            ancestor = (size_t)entity_data[ancestor * 160 + 50];
            if (ancestor == i || ++depth >= count) {
                napi_throw_range_error(env, NULL, "Cyclic prepared parent indices"); return NULL;
            }
        }
    }
    for (size_t p = 0; p < (size_t)path_count; p++) {
        if (cursor >= path_len || !index_valid(path_data[cursor], path_len + 1)) goto invalid;
        size_t len = (size_t)path_data[cursor++];
        if (len < PATH_HEADER + PATH_LINK || len > path_len - cursor) goto invalid;
        double n = path_data[cursor];
        if (!index_valid(n, len) || len != PATH_HEADER + ((size_t)n + 1) * PATH_LINK + (size_t)n * PATH_JOINT) goto invalid;
        for (size_t i = 0; i <= (size_t)n; i++)
            if (!index_valid(path_data[cursor + PATH_HEADER + i * PATH_LINK], 5)) goto invalid;
        for (size_t i = 0; i < (size_t)n; i++) {
            size_t joint = cursor + PATH_HEADER + ((size_t)n + 1) * PATH_LINK + i * PATH_JOINT;
            if (!index_valid(path_data[joint + 1], count) || !index_valid(path_data[joint + 2], count)) goto invalid;
        }
        cursor += len;
    }
    if (cursor != path_len) goto invalid;
    Host *host = calloc(1, sizeof(Host));
    if (!host) { napi_throw_error(env, NULL, "Cannot allocate native physics host"); return NULL; }
    host->buffers = calloc((size_t)path_count + 2, sizeof(napi_ref));
    if (!host->buffers) { free(host); napi_throw_error(env, NULL, "Cannot allocate native physics views"); return NULL; }
    static const double empty = 0; // Rust slices require aligned non-null pointers even at length zero.
    host->world = engine_create(entity_data ? entity_data : &empty, count, path_data ? path_data : &empty, (size_t)path_count);
    host->refs = 1; host->entities = count; host->paths = (size_t)path_count;
    CHECK(napi_create_object(env, &object));
    CHECK(napi_wrap(env, object, host, finalize_host, NULL, NULL));
    napi_property_descriptor properties[] = {
        {"entities", NULL, entities, NULL, NULL, NULL, napi_default, NULL},
        {"options", NULL, options, NULL, NULL, NULL, napi_default, NULL},
        {"path", NULL, path, NULL, NULL, NULL, napi_default, NULL},
        {"step", NULL, step, NULL, NULL, NULL, napi_default, NULL},
        {"stepMany", NULL, step_many, NULL, NULL, NULL, napi_default, NULL},
        {"dispose", NULL, dispose, NULL, NULL, NULL, napi_default, NULL},
        {"setCableSpoolParams", NULL, set_cable_spool_params, NULL, NULL, NULL, napi_default, NULL},
        {"setCableSeriesCompliance", NULL, set_cable_series_compliance, NULL, NULL, NULL, napi_default, NULL},
        {"setLineContact", NULL, set_line_contact, NULL, NULL, NULL, napi_default, NULL},
        {"lineContacts", NULL, line_contacts, NULL, NULL, NULL, napi_default, NULL},
        {"showLineContact", NULL, show_line_contact, NULL, NULL, NULL, napi_default, NULL},
        {"bedLines", NULL, bed_lines, NULL, NULL, NULL, napi_default, NULL},
        {"linesInside", NULL, lines_inside, NULL, NULL, NULL, napi_default, NULL},
        {"raisePrint", NULL, raise_print, NULL, NULL, NULL, napi_default, NULL},
        {"clearPrint", NULL, clear_print, NULL, NULL, NULL, napi_default, NULL},
        {"lineBends", NULL, line_bends, NULL, NULL, NULL, napi_default, NULL},
        {"exportSpoolState", NULL, export_spool_state, NULL, NULL, NULL, napi_default, NULL},
        {"importSpoolState", NULL, import_spool_state, NULL, NULL, NULL, napi_default, NULL},
        {"spoolGeomStored", NULL, spool_geom_stored, NULL, NULL, NULL, napi_default, NULL},
        {"predictSpoolStoredAfterRotation", NULL, predict_spool_stored_after_rotation, NULL, NULL, NULL, napi_default, NULL},
    };
    CHECK(napi_define_properties(env, object, sizeof properties / sizeof *properties, properties)); return object;
invalid:
    napi_throw_range_error(env, NULL, "Invalid prepared native cable path"); return NULL;
}
NAPI_MODULE_INIT() {
    napi_property_descriptor property = {"create", NULL, create, NULL, NULL, NULL, napi_default, NULL};
    CHECK(napi_define_properties(env, exports, 1, &property)); return exports;
}
