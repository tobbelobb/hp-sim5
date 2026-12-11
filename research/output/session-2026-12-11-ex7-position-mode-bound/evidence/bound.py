"""Torque-balance bound for position-mode loss error, mirrored from position_mode_bound.rs."""
import math
R, DT, INERTIA, DAMPING, POLES, G = 0.03, 0.002, 5e-5, 0.011, 50.0, 9.81
ACCEL = 1.0 / R
SETS = {'catalog': (1.0, 1.0, 1.0), 'stress': (4.0, 2.0, 0.25), '10x': (10.0, 5.0, 0.25)}


def tau_d(losses, w):
    f, c, _ = SETS[losses]
    return 0.002 * f + 0.003 * f + 0.01 * c + DAMPING * 1e-3 * w * w


def demand(r, moving):
    """Largest drive torque the case needs without losses, N·m."""
    load = r['load_fraction'] * r['holding']
    if not moving:
        return load
    w = abs(r['speed'])
    inertial = (INERTIA + load / (R * G) * R * R) * ACCEL
    damper = DAMPING * w if (not r['closed'] and r['speed'] > 0) else 0.0
    return load + inertial + damper


def holding(r, moving):
    if r['closed'] or not moving:
        return r['holding']
    half = 0.5 * POLES * abs(r['speed']) * DT
    return r['holding'] * math.sin(half) / half


def bound(r, moving):
    td = tau_d(r['losses'], abs(r['speed']) if moving else 0.0)
    need, hold = demand(r, moving), holding(r, moving)
    if need + td > hold:
        return None
    if r['closed']:
        return td / (r['holding'] * POLES)
    return (math.asin((need + td) / hold) - math.asin(need / hold)) / POLES


def margin(r):
    """Authority left after load, inertia, damper and losses, as a fraction of holding torque."""
    return 1.0 - (demand(r, True) + tau_d(r['losses'], abs(r['speed']))) / holding(r, True)
