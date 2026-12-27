#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "host.h"
#include "hangprinter_homing.h"
#include "spool_history.h"

#if HPH_MAX_LINES != 8
#error Change the host report layout to match HPH_MAX_LINES
#endif

// The state keeps a pointer to its config. Keep both alive together for the
// caller's entire homing session. No shared mutable state between instances.
struct hp_host_homing {
    struct hph_config config;
    struct hph_state state;
};

hp_host_homing *hp_host_homing_new(void)
{
    return calloc(1, sizeof(hp_host_homing));
}

void hp_host_homing_free(hp_host_homing *instance)
{
    free(instance);
}

int hp_host_homing_start(hp_host_homing *instance, size_t count, const float *lines,
                         float weight_n, float min_n, float max_n, float reach_mm)
{
    struct hph_config *c = &instance->config;
    memset(c, 0, sizeof(*c));
    c->n = count <= HPH_MAX_LINES ? (int)count : 0;
    c->weight_N = weight_n;
    c->min_force = min_n;
    c->max_force = max_n;
    c->reach = reach_mm;
    for (int i = 0; i < c->n; ++i) {
        const float *line = lines + 10 * i;
        memcpy(c->anchor[i], line, 3 * sizeof(float));
        c->origin_length[i] = line[3];
        c->mm_per_turn[i] = line[4];
        c->mm_per_turn2[i] = line[5];
        c->stretch0[i] = line[6];
        c->stretch1[i] = line[7];
        c->rotor_kg[i] = line[8];
        c->hold_force[i] = line[9];
    }
    hph_start(&instance->state, c);
    return instance->state.error;
}

int hp_host_homing_tick(hp_host_homing *instance, size_t count, const float *turns,
                        uint32_t elapsed, hp_host_report *report)
{
    struct hph_state *h = &instance->state;
    if (!h->cfg || count != (size_t)h->cfg->n || count > HPH_MAX_LINES)
        return 0;
    report->status = hph_tick(h, turns, elapsed);
    report->error = h->error;
    report->ticks = h->ticks;
    report->touched = h->touched;
    report->fit_rms_mm = h->fit_rms;
    report->spread = h->spread;
    memcpy(report->force_n, h->force, sizeof(h->force));
    memcpy(report->tension_n, h->tension, sizeof(h->tension));
    memcpy(report->pos_mm, h->pos, sizeof(h->pos));
    return 1;
}

float hp_host_turns_from_origin(float a, float b, float mm)
{
    struct hph_config c = { .n = 1 };
    c.mm_per_turn[0] = a;
    c.mm_per_turn2[0] = b;
    return hph_turns_from_origin(&c, 0, mm);
}

struct replay_axis {
    hp_spool_axis_state spool;
    double origin_mm;
    double unknown_mm;
    int started;
};

// Walk rows first so the first missing winding force is reported in collection
// order. Duplicate and unsorted requests are scattered back into input order.
int hp_host_replay(size_t rows, size_t axes, size_t samples,
                   const double *lengths_mm, const double *rho, const double *rho_init,
                   const size_t *ends, const size_t *order, int unknown_start,
                   double *encoder_mm, double *material_mm, double *unknown_mm,
                   size_t *error_row, size_t *error_axis)
{
    if (!axes || rows > SIZE_MAX / axes || samples > SIZE_MAX / axes)
        return -1;
    struct replay_axis *states = calloc(axes, sizeof(*states));
    if (!states)
        return -2;
    for (size_t a = 0; a < axes; ++a) {
        hp_spool_axis_init(&states[a].spool, unknown_start ? 0 : 1 - rho_init[a], 1);
        states[a].started = !unknown_start;
    }
    size_t row = 0;
    int status = 0;
    for (size_t q = 0; q < samples; ++q) {
        const size_t index = order[q];
        if (index >= samples || ends[index] > rows || ends[index] < row) {
            status = -1;
            break;
        }
        for (; row < ends[index]; ++row) {
            for (size_t a = 0; a < axes; ++a) {
                const size_t offset = row * axes + a;
                const double target = lengths_mm[offset];
                if (!isfinite(target))
                    continue;
                struct replay_axis *axis = &states[a];
                hp_spool_axis_state *s = &axis->spool;
                if (!axis->started) {
                    axis->started = 1;
                    axis->origin_mm = s->enc_mm = s->rest_mm = target;
                    continue;
                }
                const double delta = target - s->enc_mm;
                if (delta < 0 && !isfinite(rho[offset])) {
                    *error_row = row;
                    *error_axis = a;
                    status = 1;
                    goto done;
                }
                // Only a new encoder maximum consumes unknown material. A
                // sum over the partial coils can leave a rounding remainder.
                if (unknown_start && target - axis->origin_mm > axis->unknown_mm)
                    axis->unknown_mm = target - axis->origin_mm;
                const double omr = isfinite(rho[offset]) ? 1 - rho[offset] : s->omr_init;
                if (!isfinite(hp_spool_commit_enc(s, target, omr))) {
                    *error_row = row;
                    *error_axis = a;
                    status = 2;
                    goto done;
                }
            }
        }
        for (size_t a = 0; a < axes; ++a) {
            const size_t out = index * axes + a;
            encoder_mm[out] = states[a].spool.enc_mm;
            material_mm[out] = states[a].spool.rest_mm;
            unknown_mm[out] = states[a].unknown_mm;
        }
    }
done:
    free(states);
    return status;
}
