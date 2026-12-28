"""Analytic first-print reference, independent of the G-code parser and firmware."""
from dataclasses import asdict, dataclass
import math

import numpy as np


class IncompleteJob(ValueError):
    """Firmware finished without executing the complete reference."""


@dataclass(frozen=True)
class Stroke:
    name: str
    start: tuple
    end: tuple
    feed: int
    # Signed X distance to centre. All arcs are horizontal semicircles.
    i: float = 0
    clockwise: bool = False
    deposit: bool = True

    @property
    def length(self):
        return math.pi * abs(self.i) if self.i else math.dist(self.start, self.end)

    def gcode(self, dry):
        word = ('G2' if self.clockwise else 'G3') if self.i else 'G1'
        x, y, z = self.end
        command = f'{word} X{x:g} Y{y:g} Z{z:g} F{self.feed}'
        if self.i:
            command += f' I{self.i:g} J0'
        if self.deposit and not dry:
            command += f' E{self.length * 0.1:.6f}'
        return command

    def distance(self, points):
        # Distance to a *finite* stroke. Wrong-handed arcs must not score well.
        a, b = np.array(self.start), np.array(self.end)
        if not self.i:
            fraction = np.clip((points - a) @ (b - a) / self.length**2, 0, 1)
            return np.linalg.norm(points - a - fraction[:, None] * (b - a), axis=1)
        x, y, z = (points - (a + b) / 2).T
        radius_error = np.hypot(x, y) - abs(self.i)
        beyond = y * self.i * (1 if self.clockwise else -1) < 0
        return np.where(beyond, np.minimum(np.linalg.norm(points - a, axis=1), np.linalg.norm(points - b, axis=1)),
                        np.hypot(radius_error, z))

    def at(self, fraction):
        a, b = np.array(self.start), np.array(self.end)
        if not self.i:
            return a + fraction[:, None] * (b - a)
        angle = math.pi * fraction
        return (a + b) / 2 + self.i * np.column_stack((
            -np.cos(angle), np.sin(angle) * (1 if self.clockwise else -1), np.zeros_like(angle)))


def artifact(half_width=20, planar=False):
    """Two diagonals, opposite-handed circles, a vertical excursion and return."""
    w, z = half_width, 0 if planar else 0.6
    strokes = []

    def move(name, x, y, height=z, feed=2400, **kwargs):
        start = strokes[-1].end if strokes else (0, 0, 0)
        strokes.append(Stroke(name, start, (x, y, height), feed, **kwargs))

    move('approach', -w, -w, deposit=False)
    move('bottom', w, -w)
    move('right', w, w)
    move('top', -w, w, feed=4800)
    move('left', -w, -w, feed=4800)
    move('diagonal-up', w, w)
    move('travel', -w, w, deposit=False)
    move('diagonal-down', w, -w)
    move('center', 0, 0, deposit=False)
    for sign, side in ((-1, 'west'), (1, 'east')):
        move(side + '-out', sign * w, 0, i=sign * w / 2, clockwise=sign < 0)
        move(side + '-back', 0, 0, i=-sign * w / 2, clockwise=sign < 0)
    if not planar:
        move('lift', 0, 0, 25, deposit=False)
        move('reach', 2 * w, 0, 25, 6000, deposit=False)
        move('reverse', 0, 0, 25, 6000, deposit=False)
        move('return', 0, 0, z, deposit=False)
    return strokes


PROBE_MOVES = [(x, y, 8) for x, y in ((0, 0), (-80, -80), (80, -80), (80, 80), (-80, 80), (0, 0))]


def job(strokes, dry, probes=()):
    lines = ['M669', 'M666', 'G28', 'G90', 'M83']
    if probes:
        for x, y, z in probes:
            lines.extend(['G4 P300', f'G1 X{x} Y{y} Z{z} F6000'])
        lines.extend(['G4 P300', 'M400', 'M375 P"sim-probe.csv"', 'M374 P"applied.csv"', 'G1 Z0 F1200'])
    for stroke in strokes:
        lines.extend(['G4 P300', stroke.gcode(dry)])
    return '\n'.join([*lines, 'M400', '']), [asdict(s) for s in strokes]


def errors(values):
    return dict(rms_mm=float(np.sqrt(np.mean(np.square(values)))),
                p95_mm=float(np.percentile(np.abs(values), 95)), max_mm=float(np.max(np.abs(values))))


def score(trace, strokes, dry):
    """Match strokes by the deliberate firmware dwells. Never align the measured XYZ."""
    samples = np.asarray(trace['samples'], dtype=float)
    dt = trace['dt_s']
    if samples.ndim != 2 or samples.shape[1] < 7 or not np.isfinite(samples).all() or dt <= 0:
        raise IncompleteJob('Missing or invalid motion samples')
    xyz = samples[:, 1:4]
    moving = np.flatnonzero(samples[:, 4])
    # G28's last encoder query can share a bucket with its last move.
    # The first benchmark move follows a 300 ms dwell.
    if trace['home_step']:
        moving = moving[moving >= trace['home_step'] + round(.15 / dt)]
    groups = np.split(moving, np.where(np.diff(moving) * dt > .15)[0] + 1)
    if not len(moving):
        raise IncompleteJob('Incomplete motion: no strokes')
    home = xyz[moving[0] - 1] if moving[0] else np.array(trace['initial_mm'])
    result = dict(home_mm=home.tolist(), home_error_mm=float(np.linalg.norm(home)),
                  homing_and_settle_s=float(groups[0][0] * dt), machine_s=float(samples[-1, 0]))
    if alignment := trace.get('bed_alignment'):
        # Six survey moves, then return to the origin with compensation on.
        n = len(PROBE_MOVES)
        if (len(groups) != n + 1 + len(strokes) or len(alignment['readings']) != n
                or not groups[n - 1][-1] < alignment['map_step'] <= groups[n][0]):
            raise IncompleteJob('Incomplete bed survey or return')
        groups = groups[n + 1:]
        result['bed_alignment_s'] = float((groups[0][0] - moving[0]) * dt)
        moving = moving[moving >= groups[0][0]]
    if len(groups) != len(strokes):
        raise IncompleteJob(f'Incomplete motion: {len(groups)} groups for {len(strokes)} strokes')
    distances, positions, heights, deposition = [], {}, [], []
    features = {}
    deposits = np.asarray(trace['deposits'], dtype=float).reshape(-1, 5)
    if not np.isfinite(deposits).all() or np.any(deposits[:, 1] <= 0):
        raise IncompleteJob('Invalid deposited filament')
    if trace.get('print_contact'):
        beads = np.asarray(trace['beads'], dtype=float).reshape(-1, 5)
        if not np.isfinite(beads).all() or not np.array_equal(beads[:, 0], deposits[:, 0]):
            raise IncompleteJob('Missing or invalid bead measurements')
        result['peak_bed_force_n'] = float(samples[moving[0]:, 6].max())
        if len(beads):
            result['median_bead_height_mm'] = float(np.median(beads[:, 4]))
    synchronized, bead_lengths = [], {}
    max_gap = 0.
    filament = 0
    for stroke, group in zip(strokes, groups, strict=True):
        begin, end = group[0], group[-1]
        points = xyz[begin:end + 1]
        deviation = stroke.distance(points)
        distances.extend(deviation)
        arrived = xyz[min(end + round(.12 / dt), len(xyz) - 1)]
        positions[stroke.name] = arrived
        features[stroke.name] = dict(**errors(deviation), end_mm=arrived.tolist(),
            end_error_mm=math.dist(arrived, stroke.end), duration_s=len(points) * dt)
        if stroke.deposit:
            heights.extend(points[:, 2] - stroke.end[2])
        selected = deposits[(deposits[:, 0] >= begin) & (deposits[:, 0] <= end)]
        expected = 0 if dry or not stroke.deposit else stroke.length * .1
        actual = float(selected[:, 1].sum())
        if abs(actual - expected) > .015 or (expected == 0 and len(selected)):
            raise IncompleteJob(f'{stroke.name}: deposited {actual:.4f} mm, expected {expected:.4f} mm')
        if expected:
            deposition.extend(stroke.distance(selected[:, 2:]))
            # Include uncovered ends in the physical stroke, never travel
            # between strokes. A gap can hide behind a correct filament total.
            sites = np.vstack((points[0], selected[:, 2:], points[-1]))
            gap = float(np.linalg.norm(np.diff(sites, axis=0), axis=1).max())
            features[stroke.name]['deposition_gap_mm'] = gap
            max_gap = max(max_gap, gap)
            # Along-path lag is invisible to nearest-path error.
            ref = stroke.at(np.cumsum(selected[:, 1]) / actual)
            synchronized.extend(np.linalg.norm(selected[:, 2:] - ref, axis=1))
            bead_lengths[stroke.name] = math.dist(selected[0, 2:], selected[-1, 2:]) - math.dist(stroke.start, stroke.end)
        filament += actual
    if not math.isclose(filament, deposits[:, 1].sum(), abs_tol=1e-8):
        raise IncompleteJob('Unexpected extrusion between strokes')
    if synchronized:
        result.update(progress_error=errors(synchronized), deposition_gap_mm=max_gap,
                      deposited_dimension_errors_mm=bead_lengths,
                      deposited_dimensions=errors(list(bead_lengths.values())))
    result.update(features=features, path=errors(distances), first_layer=errors(heights),
                  endpoint_max_mm=max(v['end_error_mm'] for v in features.values()),
                  filament_mm=filament, deposition=errors(deposition) if deposition else None)
    dimension_errors = {}
    for stroke, prev in zip(strokes[1:], strokes):
        if not stroke.deposit:
            continue
        target = math.dist(stroke.start, stroke.end)
        dimension_errors[stroke.name] = math.dist(positions[prev.name], positions[stroke.name]) - target
    centers = [positions[name] for name in ('center', 'west-back', 'east-back')]
    result.update(dimension_errors_mm=dimension_errors, dimensions=errors(list(dimension_errors.values())),
                  center_repeat_mm=max(math.dist(a, b) for a in centers for b in centers))
    if trace['loads']:
        loads = np.array(trace['loads'])
        loads = loads[loads[:, 0] >= moving[0] * dt]
        if len(loads):
            result.update(min_tension_n=float(min(loads[:, 1])), max_tension_n=float(max(loads[:, 2])),
                          slack_sample_fraction=float(np.mean(loads[:, 1] <= 0)))
    return result
