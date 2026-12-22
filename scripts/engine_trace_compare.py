#!/usr/bin/env python3
"""Compare observable traces written by `replay_bench --trace` against a reference.

Reports physical errors, not residuals: effector position/orientation, cable
tensions, spool cable torques, encoder angles, per-cable tension force vectors.
Usage: engine_trace_compare.py REF.bin CAND.bin [CAND2.bin ...] [--skip SAMPLES]
"""
import json, sys
import numpy as np


def load(path):
    meta = json.load(open(path + ".json"))
    raw = np.fromfile(path, dtype="<f8")
    ne, es = len(meta["entities"]), meta["entity_stride"]
    nj = sum(p["joints"] for p in meta["paths"])
    stride = ne * es + nj * meta["joint_stride"]
    n = raw.size // stride
    raw = raw[: n * stride].reshape(n, stride)
    ent = raw[:, : ne * es].reshape(n, ne, es)
    jnt = raw[:, ne * es :].reshape(n, nj, meta["joint_stride"])
    return meta, ent, jnt


def effector(meta):
    # the dynamic rigid body: gravity+body flags and positive mass
    for i, (inv, flags, _parent, _haspos) in enumerate(meta["entities"]):
        f = int(flags)
        if f & 32 and f & 4 and inv > 0:
            return i
    raise SystemExit("no effector found")


def spools(meta):
    return [i for i, (_, flags, _, _) in enumerate(meta["entities"]) if int(flags) & 8 and int(flags) & 16]


def metrics(ref, cand, skip=0):
    (m, e0, j0), (_, e1, j1) = ref, cand
    n = min(len(e0), len(e1))
    e0, e1, j0, j1 = e0[skip:n], e1[skip:n], j0[skip:n], j1[skip:n]
    eff = effector(m)
    sp = spools(m)
    out = {}
    d = e1[:, eff, 0:3] - e0[:, eff, 0:3]
    out["pos_rms_um"] = float(np.sqrt((d**2).sum(-1).mean()) * 1e6)
    out["pos_max_um"] = float(np.sqrt((d**2).sum(-1)).max() * 1e6)
    # orientation error angle between quaternions
    dq = np.abs((e1[:, eff, 3:7] * e0[:, eff, 3:7]).sum(-1)).clip(0, 1)
    out["rot_max_urad"] = float((2 * np.arccos(dq)).max() * 1e6)
    t0, t1 = j0[:, :, 1], j1[:, :, 1]  # force magnitude (N)
    out["tension_rms_mN"] = float(np.sqrt(((t1 - t0) ** 2).mean()) * 1e3)
    out["tension_max_mN"] = float(np.abs(t1 - t0).max() * 1e3)
    big = t0 > 0.05
    out["tension_relmax_%"] = float((np.abs(t1 - t0)[big] / t0[big]).max() * 100) if big.any() else 0.0
    fv = np.linalg.norm(j1[:, :, 3:6] - j0[:, :, 3:6], axis=-1)
    out["force_vec_max_mN"] = float(fv.max() * 1e3)
    out["spool_torque_max_mNm"] = float(np.abs(e1[:, sp, 14] - e0[:, sp, 14]).max() * 1e3)
    out["drive_torque_max_mNm"] = float(np.abs(e1[:, sp, 17] - e0[:, sp, 17]).max() * 1e3)
    out["encoder_max_mdeg"] = float(np.degrees(np.abs(e1[:, sp, 16] - e0[:, sp, 16])).max() * 1e3)
    out["vel_max_um_s"] = float(np.abs(e1[:, eff, 7:10] - e0[:, eff, 7:10]).max() * 1e6)
    out["finite"] = bool(np.isfinite(e1).all() and np.isfinite(j1).all())
    return out


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    skip = int(sys.argv[sys.argv.index("--skip") + 1]) if "--skip" in sys.argv else 0
    if "--skip" in sys.argv:
        args.remove(str(skip))
    ref = load(args[0])
    for p in args[1:]:
        r = metrics(ref, load(p), skip)
        print(p.split("/")[-1], json.dumps({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()}))


if __name__ == "__main__":
    main()
