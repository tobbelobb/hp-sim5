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
#include "drum_transform.h"
#ifdef HP_TEST_KLIPPER
#define HP_EQ_MAX_AXES 26
#define HP_FORWARD_MAX_AXES 26
#endif
#include "equilibrium.h"
#include "forward_solver.h"
#include "axis_prediction.h"
#include "physics_state.h"
#include "sheave_route.h"

static void check_drum(void)
{
    const hp_drum linear = hp_drum_model(30, 1800, 2, 1, 0, 1e-9f);
    assert(linear.units_per_mm == 60 && linear.k2 == 0);
    assert(hp_drum_payout(&linear, -15) == -0.25);
    assert(hp_drum_motor(&linear, 5, HP_DRUM_REJECT) == 300);
    const hp_drum tiny = hp_drum_model(30, 1800, 2, 1, 1e-12f, 1e-9f);
    assert(tiny.k0 == 0 && tiny.k2 == 0);

    // Two reeved spans and two lines sharing the drum remove 0.5 mm²
    // of squared radius per mm paid out. After 7200 units the radius
    // changes by 1 mm, so the two payout magnitudes differ by 4 mm.
    const hp_drum drum = hp_drum_model(30, 1800, 2, 2, 0.125f, 1e-9f);
    assert(drum.units_per_mm == 60 && drum.k2 == -0.5);
    assert(hp_drum_payout(&drum, 7200) == 118);
    assert(hp_drum_payout(&drum, -7200) == -122);
    assert(hp_drum_motor(&drum, 118, HP_DRUM_REJECT) == 7200);
    assert(hp_drum_motor(&drum, -122, HP_DRUM_REJECT) == -7200);
    const hp_line_scalar small = 1e-6f;
    assert(fabs(hp_drum_payout(&drum, hp_drum_motor(&drum, small, HP_DRUM_REJECT))
                - small) < 1e-12);
    assert(hp_drum_motor(&drum, 1800, HP_DRUM_REJECT) == 216000);
    assert(hp_drum_motor(&drum, 1801, HP_DRUM_CLAMP) == 216000);
    assert(isnan(hp_drum_motor(&drum, 1801, HP_DRUM_REJECT)));
}

static void check_equilibrium(void)
{
    hp_line_scalar matrix[12] = {1, -1, 0, 0, 0, 0};
    hp_wrench_moment(matrix, 2, 0, 0, 1, 0);
    assert(matrix[6] == 0 && matrix[8] == 0 && matrix[10] == -1);

    const hp_line_scalar load[3] = {8, 0, 0};
    hp_force_problem problem = {3, 2, matrix, load, 0.001f, 0.001f, 100};
    const hp_line_scalar minimum[2] = {1, 2};
    const hp_line_scalar maximum[2] = {7, 9};
    hp_force_limits limits = {minimum, maximum, 0};
    hp_box_workspace box;
    hp_soft_workspace soft;
    hp_line_scalar t[2];
    assert(hp_solve_bounded_tensions(&problem, &limits, &box, t) == HP_FORCE_SOLVED);
    assert(t[0] == 7 && t[1] == 2);
    limits.ignore_pretension = 1;
    assert(hp_solve_bounded_tensions(&problem, &limits, &box, t) == HP_FORCE_SOLVED);
    assert(t[0] == 7 && t[1] == 0);
    assert(hp_solve_soft_forces(&problem, &limits, HP_FORCE_TENSION_ONLY, 0.75f, &soft, t)
           == HP_FORCE_SOLVED);
    assert(fabs(t[0] - 8.0 / 2.001) < 1e-5 && t[1] == 0);
    problem.max_iterations = 0;
    assert(hp_solve_bounded_tensions(&problem, &limits, &box, t) == HP_FORCE_ITERATION_LIMIT);
    assert(t[0] >= 0 && t[0] <= 7 && t[1] == 0);
    problem.axes = HP_EQ_MAX_AXES + 1;
    assert(hp_solve_bounded_tensions(&problem, &limits, &box, t) == HP_FORCE_INVALID);
    problem.axes = 2;
    matrix[0] = NAN;
    assert(hp_solve_box_forces(&problem, minimum, maximum, &box, t) == HP_FORCE_INVALID);
}

static void check_axis_prediction(void)
{
    // One sheave carries two legs at 10 and 9 N. Only the 400 mm guy
    // sees the full 10 N. The additional 85.512 mm sees the mean 9.5 N.
    const hp_span_model span = {2, 2, 400, 85.512f, 20000, 0.02f, 0};
    const hp_sheave_contact wheel = {1, 2, 1};
    const hp_sheave_route route = {1, 1, &wheel};
    const hp_winding_model winding = {30, 0, 1, 1};
    hp_spool_axis_state spool;
    memset(&spool, 0, sizeof(spool));
    hp_spool_axis_init(&spool, 0., 1);
    hp_spool_axis_state before;
    memcpy(&before, &spool, sizeof(spool));
    hp_axis_prediction r;
    assert(hp_predict_axis(&span, &winding, 1920, 38, 1930, 0, &route, &spool, &r));
    const double spring = 2*1920 + 400 + 85.512;
    const double extension = (9.5 * (spring - 400) + 10 * 400) / (20000 * 2) + 38 * .02;
    assert(fabs(r.spring_length_mm - spring) < .001);
    assert(r.strand_n == 9.5 && fabs(r.proximal_n - 10) < 1e-8);
    assert(fabs(r.span_correction_mm + extension) < 1e-6);
    assert(fabs(r.rest_payout_mm + 10 + extension) < 1e-6);
    assert(fabs(r.winding_omr - 10. / 20010.) < 1e-12);
    assert(fabs(r.payout_mm - r.rest_payout_mm * (1. + 10. / 20000)) < 2e-6);
    assert(memcmp(&before, &spool, sizeof(spool)) == 0);

    // Rebase previews stop at rest payout. The separate home force
    // determines extension at the reference, independent of stored coils.
    hp_axis_prediction home;
    const hp_line_scalar stretch = hp_span_at_distance(&span, 1930, 38);
    assert(hp_predict_axis(&span, &winding, 1930, 38, 1930, stretch, NULL, NULL, &home));
    assert(home.payout_mm == 0 && home.storage_correction_mm == 0);
    assert(home.winding_omr > 0);
    assert(!hp_predict_axis(&span, &winding, NAN, 38, 1930, 0, NULL, NULL, &home));
}

// A deliberately different load model to test the derivative and solve
// independently of the controllers' tension and winding calculations.
static void linear_corrections(const void *context, const hp_line_scalar pos[3],
                               hp_line_scalar *out)
{
    const hp_line_scalar *slope = (const hp_line_scalar *)context;
    for (int i = 0; i < 4; ++i)
        out[i] = slope[i] * (pos[0] - pos[1] + pos[2]);
}

static void check_forward(void)
{
    const hp_line_scalar entries[4][3] = {
        {100, 0, 0}, {0, 100, 0}, {0, 0, 100}, {-100, 0, 0}
    };
    const hp_line_scalar axis[3] = {0, 0, 1};
    hp_line_geometry lines[4] = {
        {entries[0], axis, 5}, {entries[1], NULL, 0},
        {entries[2], NULL, 0}, {entries[3], NULL, 0}
    };
    const hp_line_scalar home[4] = {110, 100, 100, 100};
    const hp_line_scalar slope[4] = {0.015625f, -0.03125f, 0, 0.0625f};
    hp_line_scalar payout[4] = {0};
    const hp_line_scalar target[3] = {8, 4, -2};
    hp_forward_problem problem = {4, HP_ANCHORS_NONE, lines, home, payout, linear_corrections, slope};
    hp_forward_workspace w;
    assert(isfinite(hp_forward_evaluate(&problem, target, 2, &w)));
    memcpy(payout, w.residual, sizeof(payout));
    hp_line_scalar jac[4][3], hess[4][3][3];
    memcpy(jac, w.jacobian, sizeof(jac));
    memcpy(hess, w.hessian, sizeof(hess));
    // Difference the geometry only and add the exact correction gradient.
    // This avoids differencing two rounded numerical correction derivatives
    // when the known correction curvature is zero.
    problem.corrections = NULL;
    for (int j = 0; j < 3; ++j) {
        hp_line_scalar trial[3] = {target[0], target[1], target[2]};
        hp_line_scalar upper[4], upper_jac[4][3];
        trial[j] += 0.25f;
        assert(isfinite(hp_forward_evaluate(&problem, trial, 1, &w)));
        memcpy(upper, w.residual, sizeof(upper));
        memcpy(upper_jac, w.jacobian, sizeof(upper_jac));
        trial[j] -= 0.5f;
        assert(isfinite(hp_forward_evaluate(&problem, trial, 1, &w)));
        for (int i = 0; i < 4; ++i) {
            const hp_line_scalar analytic = j == 1 ? -slope[i] : slope[i];
            assert(fabs(jac[i][j] - analytic - 2 * (upper[i] - w.residual[i])) < 5e-5);
            for (int k = 0; k < 3; ++k)
                assert(fabs(hess[i][k][j] - 2 * (upper_jac[i][k] - w.jacobian[i][k])) < 1e-6);
        }
    }
    problem.corrections = linear_corrections;
    const hp_line_scalar seed[3] = {-20, 25, -10};
    hp_forward_options options = {1e-3f, 1e-4f, 3, 30, 0};
    for (int i = 0; i < 2; ++i) {
        const hp_forward_result result = hp_forward_solve(&problem, seed, &options, &w);
        assert(result.status == HP_FORWARD_CONVERGED && result.cost < 1e-8);
        assert(result.iterations > 0 && result.iterations < 30);
        for (int j = 0; j < 3; ++j)
            assert(fabs(result.pos[j] - target[j]) < 1e-4);
        options.quadratic_iterations = 0;
    }
    options.minimum_determinant = 100;
    assert(hp_forward_solve(&problem, seed, &options, &w).status == HP_FORWARD_SINGULAR);
    options.minimum_determinant = 0;
    options.max_iterations = 0;
    assert(hp_forward_solve(&problem, seed, &options, &w).status == HP_FORWARD_ITERATION_LIMIT);
    problem.axes = HP_FORWARD_MAX_AXES + 1;
    assert(hp_forward_solve(&problem, seed, &options, &w).status == HP_FORWARD_INVALID);
    problem.axes = 4;
    lines[0].swivel_axis = NULL;
    assert(hp_forward_solve(&problem, seed, &options, &w).status == HP_FORWARD_INVALID);
    lines[0] = lines[1] = lines[2] = lines[3];
    assert(hp_forward_solve(&problem, seed, &options, &w).status == HP_FORWARD_NO_SEED);
    payout[2] = NAN;
    assert(hp_forward_solve(&problem, seed, &options, &w).status == HP_FORWARD_INVALID);
}

/* A reeved top line must pay out against bearing drag. Hold the encoders
 * fixed above the bed to check both the attempted descent and the stop. */
static void check_landing(void)
{
    struct hph_config c;
    memset(&c, 0, sizeof(c));
    c.n = 5;
    c.weight_N = 0.8f;
    c.min_force = 10.0f;
    c.max_force = 40.0f;
    c.reach = 230.0f;
    const float origin[3] = {0, 0, 0}, turns[HPH_MAX_LINES] = {0};
    float dir[HPH_MAX_LINES][3];
    for (int i = 0; i < c.n; ++i) {
        if (i < 4) {
            c.anchor[i][i % 2] = i < 2 ? 1900.0f : -1900.0f;
            c.anchor[i][2] = -280.0f;
        } else {
            c.anchor[i][2] = 1900.0f;
        }
        c.mm_per_turn[i] = i < 4 ? 94.0f : 47.0f;
        c.rotor_kg[i] = i < 4 ? 0.22f : 0.89f;
        c.hold_force[i] = i < 4 ? 16.0f : 10.0f;
    }
    hph_geometry(&c, origin, c.origin_length, dir);
    /* Hold the approach state constant on either side of the old switch
     * at 4 N projected drag. Neither Z nor XY may jump there. */
    const float drag[] = {29.0f, 66.0f, 87.8f, 87.9f, 157.0f};
    float previous[HPH_MAX_LINES];
    for (int k = 0; k < 5; ++k) {
        struct hph_state h;
        hph_start(&h, &c);
        h.moving = 1;
        h.waypoint = HPH_LAST;
        h.leg_done = h.leg_time = 1.0f;
        h.from[1] = -c.reach;
        h.to[2] = HPH_LANDING_Z;
        h.pos[2] = 18.0f;
        h.push[1] = -12.0f;
        h.drag = drag[k];
        hph_geometry(&c, h.pos, h.start_length, dir);
        do {
            assert(hph_tick(&h, turns, 1) == HPH_RUNNING);
            assert(h.ticks < 10);
            assert(fabsf(h.force[1] - h.force[3]) < 0.01f);
            for (int i = 0; i < c.n; ++i) {
                assert(h.force[i] >= 0.6f * c.min_force && h.force[i] <= c.max_force);
            }
        } while (!h.quiet);
        float down = 0;
        for (int i = 0; i < c.n; ++i) {
            down += dir[i][2] * h.force[i];
            if (k == 3) { assert(fabsf(h.force[i] - previous[i]) < 0.05f); }
            previous[i] = h.force[i];
        }
        /* At 50 mm/s the projected mass is about 0.91 kg. Top tension
         * can fall only 4 N, so the low lines must take the rest. */
        /* At 3 N projected loss the correction is halfway in. */
        const float loss = k == 0 ? 0.0f : k == 1 ? 1.5f : 0.91f * 0.05f * drag[k];
        assert(fabsf(down - (10.3f + loss)) < 0.2f);
        /* Same full sink and downward motion. Once overspeed is measured
         * the shared drag estimate must have no influence on the forces. */
        struct hph_state fast = h, clean = h;
        clean.drag = 0;
        fast.vel[2] = clean.vel[2] = -400.0f;
        assert(hph_tick(&fast, turns, 1) == HPH_RUNNING);
        assert(hph_tick(&clean, turns, 1) == HPH_RUNNING);
        assert(fast.vel[2] < -2.0f * HPH_LANDING_SPEED && fast.sink > 0);
        for (int i = 0; i < c.n; ++i) {
            assert(fabsf(fast.force[i] - clean.force[i]) < 0.01f);
        }
        assert(hph_tick(&h, turns, 1) == HPH_FAILED);
        assert(h.error == HPH_OBSTRUCTED && !h.touched);
    }
}

int main(void)
{
    check_landing();
    check_drum();
    check_equilibrium();
    check_axis_prediction();
    check_forward();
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
    printf("scalar %zu, coil %zu, axis %zu, state %zu, transition %zu, homing %zu, forward %zu bytes\n",
           sizeof(hp_line_scalar), sizeof(hp_spool_coil), sizeof(*spool), sizeof(state),
           sizeof(hp_physics_move_transition), sizeof(homing), sizeof(hp_forward_workspace));
    return 0;
}
