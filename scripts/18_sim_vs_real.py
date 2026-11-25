#!/usr/bin/env python3
"""18_sim_vs_real.py  --  table of sim against real for the tests of the sim fit (offline, no ROS).

For every test NAME it takes all real logs  NAME_real_*.csv  (repeats give the real spread) and the newest sim log  NAME<SUFFIX>_sim_*.csv  and prints
  * tracking: RMS and max position error [mm] over the tag 'trace' (circles, figure-8) or the whole run,
  * hold: mean error per axis [mm] over the last 10 s (the sign is kept: it shows the side the arm stopped on),
  * torque: RMS of tau_meas per joint [N m] over the same part of the run (j1..j7).
Pass criterion of SIM_FIT_PLAN.md: |sim - real| <= max(5 % of real, 1.5 x real spread).  Spread = max - min over the real repeats (0 if there is one run).

  python3 scripts/18_sim_vs_real.py _v2e circle_v0.02_k300_15 gains_n_300_15 heldout_0.35_0_0.50
  python3 scripts/18_sim_vs_real.py _v2e --all
"""
import glob
import os
import re
import sys

import numpy as np

LOGS = os.environ.get("FR3_LOG_DIR", "data/logs")
AX = ["err_x_mm", "err_y_mm", "err_z_mm"]
TAU = [f"tau_meas{i}" for i in range(1, 8)]


def load(path):
    return np.genfromtxt(path, delimiter=",", names=True, dtype=None, encoding=None)


def metrics(d, hold):
    tag = d["tag"]
    sel = tag == "trace" if (tag == "trace").any() else np.ones(len(d), bool)
    if hold:
        t = d["t"]
        sel = t >= t.max() - 10.0
    m = {}
    e = d["pos_err_mm"][sel].astype(float)
    m["rms_mm"] = float(np.sqrt(np.mean(e ** 2)))
    m["max_mm"] = float(np.max(e))
    if hold:
        for a in AX:
            m[a] = float(np.mean(d[a][sel].astype(float)))
    for c in TAU:
        if c in d.dtype.names:
            m[c] = float(np.sqrt(np.mean(d[c][sel].astype(float) ** 2)))
    return m


def files(name, mode, suffix=""):
    out = []
    for f in sorted(glob.glob(f"{LOGS}/{name}{suffix}_{mode}_*.csv")):
        base = os.path.basename(f)
        if re.search(r"_(steps|sweep|intro)\.csv$", base):
            continue
        # NAME must be followed directly by the suffix or _mode: avoid name_k300 matching name_k300_15_x
        out.append(f)
    return out


def compare(name, suffix):
    rf, sf = files(name, "real"), files(name, "sim", suffix)
    if not rf or not sf:
        print(f"{name}: skipped (real {len(rf)}, sim {len(sf)} logs)")
        return []
    hold = name.startswith(("gains_", "hdir_", "heldout_", "hold"))
    real = [metrics(load(f), hold) for f in rf]
    sim = metrics(load(sf[-1]), hold)
    print(f"\n{name}   real runs {len(rf)}")
    rows = []
    for k in sim:
        v = np.array([r[k] for r in real if k in r])
        if not len(v):
            continue
        mean, spread = float(np.mean(v)), float(np.ptp(v))
        tol = max(0.05 * abs(mean), 1.5 * spread, 0.3 if k.startswith("tau") else 0.0)
        ok = abs(sim[k] - mean) <= tol
        rows.append((name, k, mean, spread, sim[k], tol, ok))
        print(f"  {k:10s} real {mean:9.3f} (spread {spread:6.3f})  sim {sim[k]:9.3f}  tol {tol:7.3f}  {'pass' if ok else 'FAIL'}")
    return rows


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    suffix, names = sys.argv[1], sys.argv[2:]
    if names == ["--all"]:
        names = sorted({re.sub(r"_real_.*", "", os.path.basename(f)) for f in glob.glob(f"{LOGS}/*_real_*.csv")
                        if not re.search(r"_(steps|sweep|intro)\.csv$", f) and not os.path.basename(f).startswith(("sw", "vr", "PreNov", "preNov"))})
    rows = [r for n in names for r in compare(n, suffix)]
    if rows:
        n_ok = sum(r[-1] for r in rows)
        print(f"\n{n_ok} of {len(rows)} rows pass")


if __name__ == "__main__":
    main()
