"""Run the signed payout reference vectors with each implementation's native precision."""
import csv
import json
import math
from pathlib import Path
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[2]
HEADERS = [
    ('RRF/ReprapFirmware/src/Movement/Kinematics', 'c++'),
    ('klipper/klippy/chelper', 'cc'),
    ('hp_kinematics/include', 'c++'),
]


@pytest.mark.parametrize('directory,compiler', HEADERS)
def test_relative_payout_reference_cases(directory, compiler, tmp_path):
    source = tmp_path / ('probe.c' if compiler == 'cc' else 'probe.cpp')
    source.write_text(r'''
#include <stdio.h>
#include "line_transforms.h"

int main(void) {
    double length, home, preload, force, rate, reeving, lines, strain, sink;
    while (scanf("%lf%lf%lf%lf%lf%lf%lf%lf%lf", &length, &home, &preload,
                 &force, &rate, &reeving, &lines, &strain, &sink) == 9) {
        hp_line_scalar elastic = preload - hp_span_extension(force, rate, reeving, lines);
        hp_line_scalar rest = hp_relative_payout(length, home, elastic);
        hp_line_scalar storage = hp_storage_correction(rest, strain, sink);
        printf("%.12g %.12g %.12g\n", (double)elastic, (double)storage,
               (double)hp_relative_payout(length, home, elastic + storage));
    }
    return 0;
}
''')
    executable = tmp_path / 'probe'
    subprocess.run([compiler, '-I', ROOT / directory, source, '-o', executable], check=True)
    with (ROOT / 'tests/fixtures/kinematics/relative_payout.csv').open() as stream:
        for name, *values in list(csv.reader(stream))[1:]:
            result = subprocess.run([executable], input=' '.join(values[:-3]),
                                    text=True, capture_output=True, check=True)
            assert list(map(float, result.stdout.split())) == pytest.approx(
                list(map(float, values[-3:])), abs=1e-5), name


@pytest.mark.parametrize('directory,compiler', HEADERS)
def test_fixed_sheave_state_strands_and_inverse(directory, compiler, tmp_path):
    source = tmp_path / ('route.c' if compiler == 'cc' else 'route.cpp')
    source.write_text(r'''
#include <stdio.h>
#include "sheave_route.h"
int main(void) {
    double t, pull;
    int carrying, count;
    while (scanf("%lf%lf%d%d", &t, &pull, &carrying, &count) == 4) {
        hp_sheave_contact wheels[4];
        if (count < 1 || count > 4) return 1;
        for (int i = 0; i < count; ++i)
            if (scanf("%lf%lf%d", &wheels[i].requested_drop, &wheels[i].grip_ratio,
                      &wheels[i].carrying_after) != 3) return 2;
        printf("%.15g %.15g", hp_proximal_tension(pull, carrying, wheels, count),
               hp_rope_pull(t, carrying, wheels, count));
        for (int i = 0; i < count; ++i) {
            t = hp_distal_tension(t, wheels[i]);
            printf(" %.15g", t);
        }
        puts("");
    }
}
''')
    executable = tmp_path / 'route'
    subprocess.run([compiler, '-I', ROOT / directory, source, '-o', executable], check=True)
    with (ROOT / 'tests/fixtures/kinematics/sheave_transmission.csv').open() as stream:
        for case in csv.DictReader(stream):
            delta = 1000 * float(case['torque_nm']) / (float(case['bare_radius_mm']) + float(case['half_width_mm']))
            contacts = zip((delta * float(f) for f in case['signed_fractions'].split()),
                           case['grip_ratios'].split(), case['carrying_after'].split(), strict=True)
            row = [case['proximal_n'], case['rope_pull_n'], case['carrying_before'], len(case['distal_n'].split()),
                   *(v for contact in contacts for v in contact)]
            result = subprocess.run([executable], input=' '.join(map(str, row)), text=True,
                                    capture_output=True, check=True)
            expected = [case['proximal_n'], case['rope_pull_n'], *case['distal_n'].split()]
            assert list(map(float, result.stdout.split())) == pytest.approx(list(map(float, expected)), abs=1e-10), case

    # Traction caps both enormous drops. The sum of requested magnitudes
    # overflows double, but the only carrying tension is proximal / 4.
    for scale in (1e-250, 1., 1e250):
        row = f'{4 * scale} {scale} 0 2 1.7e308 2 0 1.7e308 2 1'
        result = subprocess.run([executable], input=row, text=True, capture_output=True, check=True)
        assert list(map(float, result.stdout.split())) == pytest.approx(
            [4 * scale, scale, 2 * scale, scale], rel=1e-12, abs=0.)

    # A finite target with no representable proximal solution must fail.
    result = subprocess.run([executable], input='0 1.7e308 0 1 1.7e308 2 1',
                            text=True, capture_output=True, check=True)
    assert math.isnan(float(result.stdout.split()[0]))


@pytest.mark.parametrize('directory,compiler', HEADERS)
@pytest.mark.parametrize('profile', ['double256', 'float64'])
def test_spool_history_reference_cases(directory, compiler, profile, tmp_path):
    defs = (
        ['-DHP_SPOOL_MAX_COILS=64', '-DHP_SPOOL_COIL_SCALAR=float']
        if profile == 'float64' else []
    )
    source = tmp_path / ('spool.c' if compiler == 'cc' else 'spool.cpp')
    source.write_text(r'''
#include <stdio.h>
#include <string.h>
#include "physics_state.h"

int main(void) {
    printf("SIZES %zu %zu %zu\n",
           sizeof(hp_spool_axis_state),
           sizeof(hp_physics_state),
           sizeof(hp_physics_move_transition));
    double ma, lines, r, k, ea, t_home;
    int strained, max_coils_ignore, nsteps;
    while (scanf("%lf%lf%lf%lf%d%lf%lf%d%d",
                 &ma, &lines, &r, &k, &strained, &ea, &t_home,
                 &max_coils_ignore, &nsteps) == 9) {
        (void)max_coils_ignore;
        double omr0 = hp_spool_axis_omr(t_home, ma, lines, r, k, strained, ea);
        printf("OMR0 %.15g\n", omr0);
        hp_spool_axis_state st;
        hp_spool_axis_init(&st, omr0, 1);
        for (int s = 0; s < nsteps; ++s) {
            char mode[16];
            double tgt, f_ax;
            int commit;
            if (scanf("%15s%lf%lf%d", mode, &tgt, &f_ax, &commit) != 4)
                return 2;
            double omr = hp_spool_axis_omr(f_ax, ma, lines, r, k, strained, ea);
            double enc, rest;
            if (strcmp(mode, "rest") == 0) {
                enc = commit ? hp_spool_commit_rest(&st, tgt, omr)
                             : hp_spool_preview_enc(&st, tgt, omr);
                rest = tgt;
            } else {
                rest = commit ? hp_spool_commit_enc(&st, tgt, omr)
                              : hp_spool_preview_rest(&st, tgt, omr);
                enc = tgt;
            }
            printf("%.15g %.15g %.15g %.15g %u\n",
                   omr, enc, rest, enc - rest, (unsigned)st.count);
        }
    }
    return 0;
}
''')
    executable = tmp_path / 'spool'
    subprocess.run([compiler, *defs, '-I', ROOT / directory, source, '-lm', '-o', executable], check=True)

    payload = json.loads((ROOT / 'tests/fixtures/kinematics/spool_history.json').read_text())
    cases = [c for c in payload['cases'] if c['params']['max_coils'] != 4]
    lines = []
    for case in cases:
        p = case['params']
        lines.append(
            f"{p['ma']} {p['lines_per_axis']} {p['spool_radius_mm']} {p['spool_flattening']} "
            f"{p['strained_storage']} {p['ea_n']} {p['initial_storage_tension_n']} {p['max_coils']} {len(case['steps'])}"
        )
        for st in case['steps']:
            lines.append(f"{st['mode']} {st['target_mm']} {st['axis_force_n']} {int(st['commit'])}")
    result = subprocess.run([executable], input='\n'.join(lines) + '\n', text=True, capture_output=True, check=True)
    out_lines = iter(result.stdout.strip().splitlines())
    tag, sz_axis, sz_phys, sz_tr = next(out_lines).split()
    assert tag == 'SIZES'
    if profile == 'float64':
        assert int(sz_axis) <= 560
        assert int(sz_phys) <= 4500
        assert int(sz_tr) <= 48

    atol = 1e-11 if profile == 'double256' else 1e-5
    for case in cases:
        omr0_tag, omr0_val = next(out_lines).split()
        assert omr0_tag == 'OMR0'
        assert float(omr0_val) == pytest.approx(case['expected_omr_init'], abs=1e-12)
        for idx, st in enumerate(case['steps']):
            omr, enc, rest, stor, cnt = map(float, next(out_lines).split())
            assert omr == pytest.approx(st['expected_omr'], abs=1e-12)
            assert enc == pytest.approx(st['expected_enc_mm'], abs=atol), (case['case'], idx)
            assert rest == pytest.approx(st['expected_rest_mm'], abs=atol), (case['case'], idx)
            assert stor == pytest.approx(st['expected_storage_mm'], abs=atol), (case['case'], idx)
            assert int(cnt) == st['expected_coil_count'], (case['case'], idx)

    cap4_defs = ['-DHP_SPOOL_MAX_COILS=4', *(
        ['-DHP_SPOOL_COIL_SCALAR=float'] if profile == 'float64' else []
    )]
    cap4_atol = 1e-11 if profile == 'double256' else 1e-5
    cap4_bin = tmp_path / f'spool_cap4_{profile}'
    subprocess.run([compiler, *cap4_defs, '-I', ROOT / directory,
                    source, '-lm', '-o', cap4_bin], check=True)
    for case in payload['cases']:
        if case['params']['max_coils'] != 4:
            continue
        p = case['params']
        cap_lines = [
            f"{p['ma']} {p['lines_per_axis']} {p['spool_radius_mm']} {p['spool_flattening']} "
            f"{p['strained_storage']} {p['ea_n']} {p['initial_storage_tension_n']} {p['max_coils']} {len(case['steps'])}"
        ]
        for st in case['steps']:
            cap_lines.append(f"{st['mode']} {st['target_mm']} {st['axis_force_n']} {int(st['commit'])}")
        res4 = subprocess.run([cap4_bin], input='\n'.join(cap_lines) + '\n', text=True, capture_output=True, check=True)
        it4 = iter(res4.stdout.strip().splitlines())
        next(it4)
        omr0_tag, omr0_val = next(it4).split()
        assert omr0_tag == 'OMR0'
        assert float(omr0_val) == pytest.approx(case['expected_omr_init'], abs=1e-12)
        for idx, st in enumerate(case['steps']):
            omr, enc, rest, stor, cnt = map(float, next(it4).split())
            assert omr == pytest.approx(st['expected_omr'], abs=1e-12)
            assert enc == pytest.approx(st['expected_enc_mm'], abs=cap4_atol), (case['case'], idx)
            assert rest == pytest.approx(st['expected_rest_mm'], abs=cap4_atol), (case['case'], idx)
            assert stor == pytest.approx(st['expected_storage_mm'], abs=cap4_atol), (case['case'], idx)
            assert int(cnt) == st['expected_coil_count'], (case['case'], idx)


@pytest.mark.parametrize('directory,compiler', HEADERS)
def test_spool_history_float_drift_and_nonfinite(directory, compiler, tmp_path):
    source = tmp_path / ('edge.c' if compiler == 'cc' else 'edge.cpp')
    source.write_text(r'''
#include <stdio.h>
#define HP_SPOOL_MAX_COILS 64
#define HP_SPOOL_COIL_SCALAR float
#include "physics_state.h"

int main(void) {
    double omr0 = hp_spool_axis_omr(20.0, 2.0, 2.0, 30.0, 0.05, 1, 50000.0);
    hp_spool_axis_state st;
    hp_spool_axis_init(&st, omr0, 1);

    // Non-finite tension or target must return NAN without mutating state.
    double r1 = hp_spool_preview_enc(&st, -10.0, NAN);
    double r2 = hp_spool_commit_rest(&st, NAN, 0.001);
    double r3 = hp_spool_commit_enc(&st, -10.0, INFINITY);
    printf("EDGE %d %d %d %.15g %.15g %u\n",
           isnan(r1) ? 1 : 0, isnan(r2) ? 1 : 0, isnan(r3) ? 1 : 0,
           st.enc_mm, st.rest_mm, (unsigned)st.count);

    // 10,000 tiny 0.05 mm wind steps + 10,000 tiny unwind steps back to origin
    for (int i = 1; i <= 10000; ++i) {
        double f = 5.0 + (i % 100) * 0.5;
        double omr = hp_spool_axis_omr(f, 2.0, 2.0, 30.0, 0.05, 1, 50000.0);
        hp_spool_commit_rest(&st, -0.05 * i, omr);
    }
    for (int i = 9999; i >= 0; --i) {
        double omr = hp_spool_axis_omr(30.0, 2.0, 2.0, 30.0, 0.05, 1, 50000.0);
        hp_spool_commit_rest(&st, -0.05 * i, omr);
    }
    printf("DRIFT %.15g %.15g %u\n", st.enc_mm, st.rest_mm, (unsigned)st.count);
    return 0;
}
''')
    executable = tmp_path / 'edge'
    subprocess.run([compiler, '-I', ROOT / directory, source, '-lm', '-o', executable], check=True)
    out = subprocess.run([executable], text=True, capture_output=True, check=True).stdout.splitlines()
    assert out[0] == 'EDGE 1 1 1 0 0 0'
    _, enc_s, rest_s, cnt_s = out[1].split()
    assert abs(float(enc_s)) < 1e-4
    assert float(rest_s) == 0.0
    assert int(cnt_s) == 0


@pytest.mark.parametrize('directory,compiler', HEADERS)
def test_l1_l3_s4_decoupling_across_shared_headers(directory, compiler, tmp_path):
    """L3 series structural compliance adds to span extension without entering S4 spool strain."""
    source = tmp_path / ('l1_l3_s4.c' if compiler == 'cc' else 'l1_l3_s4.cpp')
    source.write_text(r'''
#include <stdio.h>
#include "line_transforms.h"
#include "spool_history.h"

int main(void) {
    // Case 1: Flexible anchors (C_struct = 0.25 mm/N) + nearly inextensible rope (EA = 1e9 N).
    // At F = 40 N, L = 2000 mm, U = 2, N = 2: rope ext ~ 0.00004 mm, L3 ext = 10.0 mm.
    // Wound onto a 50 mm drum with K = 0, V = 1: drum strain is T_strand / 1e9 = 1e-8 (NOT L3!).
    double ea_stiff = 1e9;
    double c_struct = 0.25;
    double spring_rate = ea_stiff / (2.0 * 2000.0 + 200.0);
    double ext_stiff = (double)hp_total_span_extension(
        (hp_line_scalar)40.0, (hp_line_scalar)spring_rate,
        (hp_line_scalar)2.0, (hp_line_scalar)2.0, (hp_line_scalar)c_struct);
    double omr_stiff = hp_spool_axis_omr(40.0, 2.0, 2.0, 50.0, 0.0, 1, ea_stiff);

    // Case 2: Strictly inextensible rope (spring_rate = 0) + L3 = 0.25 mm/N.
    double ext_rigid_rope = (double)hp_total_span_extension(
        (hp_line_scalar)40.0, (hp_line_scalar)0.0,
        (hp_line_scalar)2.0, (hp_line_scalar)2.0, (hp_line_scalar)c_struct);

    // Case 3: Finite rope EA = 20000 N + L3 = 0.1 mm/N, check length-dependent L1 + constant L3.
    double ea_med = 20000.0;
    double ext_short = (double)hp_total_span_extension(
        (hp_line_scalar)50.0, (hp_line_scalar)(ea_med / 1000.0),
        (hp_line_scalar)1.0, (hp_line_scalar)1.0, (hp_line_scalar)0.1);
    double ext_long = (double)hp_total_span_extension(
        (hp_line_scalar)50.0, (hp_line_scalar)(ea_med / 3000.0),
        (hp_line_scalar)1.0, (hp_line_scalar)1.0, (hp_line_scalar)0.1);
    double omr_med = hp_spool_axis_omr(50.0, 1.0, 1.0, 50.0, 0.0, 1, ea_med);

    printf("%.12g %.12g %.12g %.12g %.12g %.12g\n",
           ext_stiff, omr_stiff, ext_rigid_rope, ext_short, ext_long, omr_med);
    return 0;
}
''')
    executable = tmp_path / 'l1_l3_s4'
    subprocess.run([compiler, '-I', ROOT / directory, source, '-lm', '-o', executable], check=True)
    vals = list(map(float, subprocess.run([executable], text=True, capture_output=True, check=True).stdout.split()))
    ext_stiff, omr_stiff, ext_rigid_rope, ext_short, ext_long, omr_med = vals
    assert ext_stiff == pytest.approx(10.0 + 40.0 * 4200.0 / (1e9 * 4.0 * 2.0), abs=1e-5)
    assert omr_stiff == pytest.approx((10.0 / 1e9) / (1.0 + 10.0 / 1e9), abs=1e-12)
    assert omr_stiff < 1e-7  # Structural compliance NEVER winds onto the drum!
    assert ext_rigid_rope == pytest.approx(10.0, abs=1e-6)
    assert ext_short == pytest.approx(50.0 * (1000.0 / 20000.0 + 0.1), abs=1e-5)
    assert ext_long == pytest.approx(50.0 * (3000.0 / 20000.0 + 0.1), abs=1e-5)
    assert omr_med == pytest.approx((50.0 / 20000.0) / (1.0 + 50.0 / 20000.0), abs=1e-12)


@pytest.fixture(scope='module')
def hp5r_spring_replay():
    """An instrumented, unlayered simulator fixture, kept outside Autocal."""
    from machines import machine

    machine_spec = machine('hp5_pulley_reduced')
    assert not machine_spec['line_layering']
    config = (ROOT / machine_spec['rrf_config']).read_text()
    fields = {'M666': {}, 'M669': {}}
    for line in config.splitlines():
        words = line.partition(';')[0].split()
        if words and words[0] in fields:
            for word in words[1:]:
                fields[words[0]][word[0]] = tuple(map(float, word[1:].split(':')))
    replay = subprocess.run(
        ['node', ROOT / 'tests/fixtures/kinematics/hp5r_spring_replay.mjs'],
        cwd=ROOT, check=True, text=True, capture_output=True)
    data = json.loads(replay.stdout)
    assert len(data['frames']) == 32
    assert {path['name'] for path in data['paths']} == (
        {f'CablePath{axis}{side}' for axis in 'ABCD' for side in 'LR'}
        | {f'CablePathI{i}' for i in range(4)})
    return fields['M666'], fields['M669'], data


@pytest.mark.parametrize('directory,compiler', HEADERS)
def test_hp5r_spring_length_matches_free_spans_and_realised_tension(
        directory, compiler, tmp_path, hp5r_spring_replay):
    params, anchors, data = hp5r_spring_replay
    source = tmp_path / ('spring.c' if compiler == 'cc' else 'spring.cpp')
    source.write_text(r'''
#include <stdio.h>
#include "axis_prediction.h"
int main(void) {
    double u, n, guy, extra, ea, home, distance, tension;
    while (scanf("%lf%lf%lf%lf%lf%lf%lf%lf", &u, &n, &guy, &extra, &ea, &home, &distance, &tension) == 8) {
        const hp_span_model span = {(hp_line_scalar)u, (hp_line_scalar)n, (hp_line_scalar)guy,
            (hp_line_scalar)extra, (hp_line_scalar)ea, 0, 0};
        const hp_winding_model winding = {0, 0, 0, 0};
        hp_axis_prediction result;
        if (!hp_predict_axis(&span, &winding, distance, tension * u * n, home, 0, NULL, NULL, &result))
            return 1;
        printf("%.12g %.12g\n", (double)hp_spring_length(&span, home), -result.span_correction_mm * u);
    }
    return 0;
}
''')
    binary = tmp_path / 'spring'
    subprocess.run([compiler, '-I', ROOT / directory, source, '-lm', '-o', binary], check=True)

    inputs, observations = [], []
    for path_index, path in enumerate(data['paths']):
        axis = path['name'].removeprefix('CablePath')[0]
        index = 'ABCDI'.index(axis)
        u, n, guy = (params[key][index] for key in ('U', 'N', 'Y'))
        assert params['S'][0] == path['ea']
        # A-D each have three free segments between the two effector
        # pinholes. The I paths have no such return. Exclude wheel storage.
        extra = 0. if axis == 'I' else 85.512
        if extra:
            assert sum(path['spans'][2:5]) == pytest.approx(extra, abs=.001)
        home = math.hypot(*anchors[axis])
        for frame in data['frames']:
            sample = frame['samples'][path_index]
            distance = math.dist(anchors[axis], frame['xyz'])
            for length in (extra, 0.):
                inputs.append((u, n, guy, length, path['ea'], home, distance, sample['tension']))
            observations.append((path, sample, extra))

    run = subprocess.run([binary], check=True, text=True, capture_output=True,
                         input=''.join(' '.join(map(str, row)) + '\n' for row in inputs))
    rows = [tuple(map(float, row.split())) for row in run.stdout.splitlines()]
    assert len(rows) == 2 * len(observations)
    errors, omitted = [], []
    for (path, sample, extra), (spring, stretch), (_, baseline) in zip(observations, rows[::2], rows[1::2]):
        assert spring == pytest.approx(sum(path['spans']), abs=.05)
        # Compare extension at the realised per-strand load, independent of
        # which load the static controller would have chosen for this pose.
        assert sample['stretch'] > 0
        errors.append(abs(stretch / sample['stretch'] - 1))
        if extra:
            omitted.append(1 - baseline / sample['stretch'])
    print(f'{directory}: worst relative error {max(errors):.5%}, omitted return {min(omitted):.5%}–{max(omitted):.5%}')
    assert max(errors) < .005
    assert .018 < min(omitted) <= max(omitted) < .021
