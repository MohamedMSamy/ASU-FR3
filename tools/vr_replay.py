#!/usr/bin/env python3
"""vr_replay.py -- replay a recorded real VR session in the SIM (stream replay, lab-day item C8) and compare it with the real recording.

The real `rec` file of a VR session holds the target the controller received (tgt_pos_*, tgt_quat_*, about 50 Hz), the measured TCP, the
joints and the commanded torques (tau_cmd*) at 1 kHz. The replay sends the same targets to the sim at the same times (relative to the first
valid target) while logging, so the sim's response to the same human input can be laid next to the real one.

Normally run through the wrapper, which homes the arm and sets the session's gains first:
  tools/vr_replay.sh run _v4a                       # needs ./fr3 up mujoco (FR3_SCENE=... picks the model); about 6 minutes
  tools/vr_replay.sh compare _v2s _v4a              # sim against real, per suffix
Direct use (inside the stack, the arm at home, gains set):
  ./fr3 run sim vr_replay.py --log vr5min_v4a --yes
  python3 tools/vr_replay.py --compare data/logs/vr5min_v4a_sim_<time>.csv      (any machine with numpy; repo-relative paths)

SIM ONLY: the targets are streamed as recorded, without the lab box check (the real session went to z 0.095 and x 0.647, outside the sim
box); the script refuses to run in real mode. Before streaming, every target is checked against the envelope of the real recording itself.
Assumption: the real session's controller parameters other than the stiffness (900 / 30, from the file name and the lab notes) were the
defaults of the stack; the rec file has no JSON with them.
"""
import argparse
import csv
import os
import sys
import time

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
REAL_DEFAULT = "PreNov26/vr_general_movement_k30_0.5_real_20261119_085107_intro.csv"
TGT = [f"tgt_pos_{a}" for a in "xyz"] + [f"tgt_quat_{a}" for a in "xyzw"]
POS = [f"pos_{a}" for a in "xyz"]
Q = [f"q{i}" for i in range(1, 8)]
DQ = [f"dq{i}" for i in range(1, 8)]
TAU = [f"tau_cmd{i}" for i in range(1, 8)]


def read_cols(path, cols, tag_col=None, optional=()):
    """Columns of a big CSV as float arrays (empty cells -> nan; a missing column in `optional` -> all nan); optionally one text column."""
    with open(path, newline="") as fh:
        rd = csv.reader(fh)
        head = next(rd)
        miss = [c for c in cols if c not in head and c not in optional]
        if miss:
            raise SystemExit(f"{path}: no column(s) {miss}")
        ix = [head.index(c) if c in head else None for c in cols]
        it = head.index(tag_col) if tag_col else None
        vals, tags = [], []
        for row in rd:
            vals.append([float(row[i]) if i is not None and row[i] not in ("", "nan") else np.nan for i in ix])
            if it is not None:
                tags.append(row[it])
    a = np.array(vals, dtype=float)
    out = {c: a[:, k] for k, c in enumerate(cols)}
    if tag_col:
        out[tag_col] = np.array(tags)
    return out


def real_file(name):
    for base in (os.environ.get("FR3_LOG_DIR", ""), os.path.join(REPO, "data", "logs")):
        p = os.path.join(base, name) if base else name
        if os.path.isfile(p):
            return p
    if os.path.isfile(name):
        return name
    raise SystemExit(f"real recording not found: {name}")


def load_targets(path):
    d = read_cols(path, ["t"] + TGT + POS)
    ok = ~np.isnan(d["tgt_pos_x"])
    t = d["t"][ok]
    T = np.column_stack([d[c][ok] for c in TGT])
    keep = np.r_[True, np.any(np.diff(T, axis=0) != 0, axis=1)]    # one entry per new target (the file repeats it at 1 kHz)
    P = np.column_stack([d[c] for c in POS])
    return t[keep], T[keep], P


# ---------------------------------------------------------------------------- replay (in the stack)
def run(a):
    sys.path.insert(0, os.path.join(REPO, "scripts"))
    import lab_common as L
    import lab_config as C
    from scipy.spatial.transform import Rotation
    if C.MODE == "real":
        raise SystemExit("vr_replay.py is for the SIM only (it streams targets without the lab box check)")
    os.environ.setdefault("FR3_LOG_DIR", str(C.LOG_DIR))
    path = real_file(a.real)
    print(f"[vr] reading {path} (250 MB: about a minute)", flush=True)
    t, T, P = load_targets(path)
    lo, hi = np.nanmin(P, 0) - a.margin, np.nanmax(P, 0) + a.margin
    out = np.any((T[:, :3] < lo) | (T[:, :3] > hi), axis=1)
    if out.any():
        raise SystemExit(f"{out.sum()} targets outside the real session's own envelope {lo} .. {hi}: refusing")
    qn = np.linalg.norm(T[:, 3:], axis=1)
    if np.any(np.abs(qn - 1) > 1e-3):
        raise SystemExit("target quaternions not normalised in the recording: refusing")
    t = t - t[0]
    if a.duration:
        n = np.searchsorted(t, a.duration)
        t, T = t[:n], T[:n]
    print(f"[vr] {len(t)} targets over {t[-1]:.1f} s (median gap {np.median(np.diff(t)) * 1000:.1f} ms)", flush=True)

    pose = lambda k: L.Pose(T[k, :3].copy(), Rotation.from_quat(T[k, 3:]))   # noqa: E731
    with L.session(a, "vr_replay.py") as (r, lg):
        L.ramp_to(r, pose(0), a.lin_speed, a.ang_speed, lg, label="to_start")
        time.sleep(2.0)
        if lg:
            lg.meta.update({"real_file": os.path.relpath(path, REPO) if path.startswith(REPO) else path, "stream_targets": int(len(t))})
            lg.mark("stream")
        t0 = time.perf_counter()
        late = 0.0
        for k in range(len(t)):
            dt = t0 + t[k] - time.perf_counter()
            if dt > 0:
                time.sleep(dt)
            else:
                late = max(late, -dt)
            r.set_target(pose=pose(k))
        took = time.perf_counter() - t0
        if lg:
            lg.mark("after")
        print(f"[vr] streamed in {took:.1f} s; largest delay {late * 1000:.1f} ms", flush=True)
        time.sleep(1.0)


# ---------------------------------------------------------------------------- comparison (offline)
def compare(a):
    path = real_file(a.real)
    print(f"real: {path}")
    R = read_cols(path, ["t"] + TGT[:3] + POS + Q + DQ + TAU)
    ok = ~np.isnan(R["tgt_pos_x"])
    rt = R["t"] - R["t"][ok][0]
    for f in a.compare:
        S = read_cols(f, ["t"] + TGT[:3] + POS + Q + DQ + TAU, tag_col="tag", optional=TAU)
        st = S["t"]
        i0 = np.where(S["tag"] == "stream")[0]
        if not len(i0):
            print(f"{f}: no 'stream' rows")
            continue
        m = (S["tag"] == "stream")
        s_t = st[m] - st[i0[0]]
        s_t = s_t[s_t <= rt[-1]]
        m_idx = np.where(m)[0][: len(s_t)]
        Rs = {c: np.interp(s_t, rt[ok], R[c][ok]) for c in POS + TGT[:3] + Q + DQ + TAU}
        Ss = {c: S[c][m_idx] for c in POS + TGT[:3] + Q + DQ + TAU}
        Pr = np.column_stack([Rs[c] for c in POS]); Tr = np.column_stack([Rs[c] for c in TGT[:3]])
        Ps = np.column_stack([Ss[c] for c in POS]); Ts = np.column_stack([Ss[c] for c in TGT[:3]])
        er = np.linalg.norm(Pr - Tr, axis=1) * 1000
        es = np.linalg.norm(Ps - Ts, axis=1) * 1000
        dtgt = np.linalg.norm(Ts - Tr, axis=1) * 1000
        dpos = np.linalg.norm(Ps - Pr, axis=1) * 1000
        rms = lambda x: float(np.sqrt(np.nanmean(np.square(x))))   # noqa: E731
        print(f"\n== {os.path.basename(f)}   {s_t[-1]:.0f} s compared, {len(s_t)} samples")
        print(f"  target sim vs real (timing check)  rms {rms(dtgt):6.2f} mm  max {np.nanmax(dtgt):6.2f} mm")
        print(f"  tracking error |TCP - target|      real rms {rms(er):6.2f} max {np.nanmax(er):6.2f}   sim rms {rms(es):6.2f} max {np.nanmax(es):6.2f} mm"
              f"   sim/real rms {rms(es) / rms(er):.3f}")
        print(f"  TCP sim vs real                    rms {rms(dpos):6.2f} mm  max {np.nanmax(dpos):6.2f} mm  p95 {np.nanpercentile(dpos, 95):6.2f}")
        print("  per joint     q diff rms [mrad]   tau_cmd real rms   sim rms   diff rms [N m]   corr")
        for j in range(7):
            qd = (Ss[Q[j]] - Rs[Q[j]]) * 1000
            tr, ts = Rs[TAU[j]], Ss[TAU[j]]
            okk = ~np.isnan(tr) & ~np.isnan(ts)
            cc = float(np.corrcoef(tr[okk], ts[okk])[0, 1]) if okk.sum() > 10 else float("nan")
            print(f"    j{j + 1}          {rms(qd):8.2f}            {rms(tr):7.3f}        {rms(ts):7.3f}     {rms(ts - tr):7.3f}         {cc:5.2f}")
        w = 60.0
        line = "  tracking rms per minute sim/real:"
        for k in range(int(np.ceil(s_t[-1] / w))):
            mm = (s_t >= k * w) & (s_t < (k + 1) * w)
            if mm.sum() > 10:
                line += f"  {rms(es[mm]):.1f}/{rms(er[mm]):.1f}"
        print(line)
        # wrist oscillation (vr_1 at k_rot 60): ripple of joint 7 above 1.5 Hz (1 s moving mean removed), per 2 s window, and its peak frequency
        print("  joint 7 ripple >1.5 Hz per 2 s, tau_cmd7 rms [N m] sim/real, peak Hz sim/real; max |dq7| sim/real %.2f/%.2f rad/s"
              % (np.nanmax(np.abs(Ss[DQ[6]])), np.nanmax(np.abs(Rs[DQ[6]]))))
        dt = float(np.median(np.diff(s_t)))
        nw = max(3, int(round(0.2 / dt)))
        def ripple(x):
            x = np.nan_to_num(x - np.nanmean(x))
            return x - np.convolve(x, np.ones(nw) / nw, "same")
        line = "   "
        for k in range(int(np.ceil(s_t[-1] / 2.0))):
            mm = (s_t >= 2 * k) & (s_t < 2 * k + 2)
            if mm.sum() < 4 * nw:
                continue
            out = []
            for X in (Ss, Rs):
                x = ripple(X[TAU[6]][mm])[nw:-nw]
                fr = np.fft.rfftfreq(len(x), dt); A = np.abs(np.fft.rfft(x)); sel = fr > 1.5
                out.append((rms(x), fr[sel][np.argmax(A[sel])] if sel.any() else np.nan))
            line += f" {2 * k:3d}s {out[0][0]:.2f}/{out[1][0]:.2f} ({out[0][1]:.0f}/{out[1][1]:.0f} Hz)"
        print(line)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--real", default=REAL_DEFAULT, help=f"the real rec file (relative to the log folder; default {REAL_DEFAULT})")
    ap.add_argument("--duration", type=float, default=None, help="replay only the first N seconds (default: all)")
    ap.add_argument("--margin", type=float, default=0.005, help="targets may lie this far [m] outside the real TCP envelope (default 0.005)")
    ap.add_argument("--compare", nargs="+", metavar="SIM_CSV", help="compare these sim logs with the real recording (no robot needed)")
    if "--compare" in sys.argv:
        a = ap.parse_args()
        return compare(a)
    sys.path.insert(0, os.path.join(REPO, "scripts"))
    import lab_common as L
    L.add_common_args(ap)
    a = ap.parse_args()
    run(a)


if __name__ == "__main__":
    main()
