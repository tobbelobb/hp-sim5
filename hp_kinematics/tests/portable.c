// This translation unit must also compile as freestanding-style C++17.
// No firmware, simulator, Python or third-party headers are needed.
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#ifdef HP_TEST_RRF
#define HP_SPOOL_MAX_COILS 64u
#define HP_SPOOL_COIL_SCALAR float
#define HP_PHYSICS_MAX_AXES 8u
#include "ForwardWorkspace.h"
#include "SwivelPulley.h"
#else
#ifdef HP_TEST_KLIPPER
#define HP_PHYSICS_MAX_AXES 26u
#endif
#include "forward_workspace.h"
#include "swivel_pulley.h"
#endif
#include "hangprinter_homing.h"
#include "line_transforms.h"
#include "physics_state.h"
#include "sheave_route.h"

int main(void)
{
#ifdef HP_TEST_KLIPPER
    assert(sizeof(hp_line_scalar) == sizeof(double));
#else
    assert(sizeof(hp_line_scalar) == sizeof(float));
#endif
    const double origin[3] = {0, 0, 0}, axis[3] = {0, 0, 1}, pose[3] = {3, 4, 0};
    double tangent[3];
    assert(hp_swivel_length(origin, axis, 0, pose, tangent) == 5);
    assert(hp_relative_payout(5, 6, 0.25f) == -0.75);
    assert(hp_total_span_extension(8, 2, 2, 2, 0.125f) == 1.5);
    const hp_sheave_contact wheel = {1, 2, 1};
    assert(fabs(hp_proximal_tension(19, 1, &wheel, 1) - 10) < 1e-9);

    const double anchors[4][3] = {{0, 0, 0}, {10, 0, 0}, {0, 10, 0}, {0, 0, 10}};
    const double ranges[] = {5, sqrt(65.), sqrt(45.), sqrt(125.)};
    double candidates[3][3], normal[3];
    int planar;
    assert(hp_range_candidates(anchors, ranges, 4, candidates, normal, &planar) > 0);
    assert(!planar && fabs(candidates[0][0] - 3) < 1e-9 && fabs(candidates[0][1] - 4) < 1e-9);

    hp_physics_state state;
    hp_physics_state_init_home(&state, 1, HP_PHYSICS_FLAG_SPOOL_HISTORY | HP_PHYSICS_FLAG_UNCERTAIN, NULL, 42);
    hp_spool_axis_state *spool = &state.spool[0];
    assert(fabs(hp_spool_preview_enc(spool, -9, 0.1) + 10) < 1e-9);
    assert(spool->count == 0 && spool->enc_mm == 0);
    assert(fabs(hp_spool_commit_rest(spool, -9, 0.1) + 10) < 1e-9);
    assert(spool->count == 1 && (spool->flags & HP_SPOOL_FLAG_UNCERTAIN));
    assert(fabs(hp_spool_preview_rest(spool, 0, 0.3)) < 1e-6);
    assert(spool->count == 1);

    struct hph_state homing;
    struct hph_config config;
    memset(&config, 0, sizeof(config));
    hph_start(&homing, &config);
    assert(hph_tick(&homing, NULL, 1) == HPH_FAILED && homing.error == HPH_BAD_CONFIG);
    printf("scalar %zu, coil %zu, axis %zu, state %zu, transition %zu, homing %zu bytes\n",
           sizeof(hp_line_scalar), sizeof(hp_spool_coil), sizeof(*spool), sizeof(state),
           sizeof(hp_physics_move_transition), sizeof(homing));
    return 0;
}
