#!/usr/bin/env python3
"""17_sweep_timefit.py  --  time-domain fit of ONE joint (inertia, viscous, Coulomb friction, delay) to several sweeps of 13_sine_sweep.py (offline, no ROS).

14_sweep_fit.py fits a LINEAR model to the gain and phase per frequency. That cannot see friction (it shows as a low gain and a phase lead at low
frequency) and it cannot find the inertia when the loop is heavily damped (D_j = 75: no resonance). This script simulates the joint

    I q'' = K (q_t(t - T) - q) - D q' - b q' - Fc tanh(q' / v0)

for every frequency segment, starting from the measured q and q' at the start of the segment, and minimises the position error against the
measured q over ALL the given files at once. Different amplitudes and D_j in one fit are what separate Coulomb friction (grows relatively
with 1/amplitude) from viscous damping and inertia. Fc is the NET friction: the controller's own friction compensation (use_friction) is inside it.

  python3 scripts/17_sweep_timefit.py 1 "data/logs/sw*_j1_real_*_sweep.csv"
  python3 scripts/17_sweep_timefit.py 4 "data/logs/sw*_j4_real_*_sweep.csv" --mjj 0.9
"""
import argparse
import glob
import json

import numpy as np
from scipy.optimize import least_squares

DT = 0.001
V0 = 0.005   # rad/s, width of the smooth sign


def load(path):
    d = np.genfromtxt(path, delimiter=",", names=True)
    meta = json.load(open(path[: -len("_sweep.csv")] + "_sweep.json"))
    segs = []
    for f in sorted(set(d["f_hz"])):
        s = d[d["f_hz"] == f]
        m = s["t"] >= max(1.0 / f, 1.0)           # skip the ramp-in cycle
        segs.append(dict(f=f, t=s["t"][m], qt=s["q_target"][m], q=s["q"][m], dq=s["dq"][m]))
    return segs, float(meta["K_j"]), float(meta["D_j"])


def simulate(seg, K, D, I, b, Fc, T):
    t = seg["t"]
    tt = np.arange(t[0], t[-1], DT)
    qt = np.interp(tt - T, t, seg["qt"])
    q, v = seg["q"][0], seg["dq"][0]
    out = np.empty(len(tt))
    for i in range(len(tt)):
        a = (K * (qt[i] - q) - (D + b) * v - Fc * np.tanh(v / V0)) / I
        v += a * DT
        q += v * DT
        out[i] = q
    return np.interp(t, tt, out)


def residual(p, data, fixed_I=None):
    I, b, Fc, T = p if fixed_I is None else (fixed_I, *p)
    r = []
    for segs, K, D in data:
        for s in segs:
            amp = np.ptp(s["q"]) / 2 + 1e-6
            r.append((simulate(s, K, D, I, b, Fc, T) - s["q"]) / amp)   # error relative to the motion amplitude
    return np.concatenate(r)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("joint", type=int)
    ap.add_argument("sweeps", nargs="+")
    ap.add_argument("--mjj", type=float, help="link inertia at the sweep pose [kg m^2] (Pinocchio, inside the image): prints armature = I - M_jj")
    a = ap.parse_args()
    files = sorted(f for p in a.sweeps for f in glob.glob(p))
    data = [load(f) for f in files]
    print(f"joint {a.joint}: {len(files)} files")
    for f, (segs, K, D) in zip(files, data):
        print(f"  {f.split('/')[-1]}  K_j {K:g}  D_j {D:g}  amplitude {np.mean([np.ptp(s['q']) / 2 for s in segs]) * 1000:.1f} mrad")
    best = None
    for I0 in (0.05, 0.3, 1.0):
        sol = least_squares(residual, [I0, 1.0, 0.5, 0.02], args=(data,), bounds=([1e-3, 0.0, 0.0, 0.0], [20.0, 100.0, 10.0, 0.06]), x_scale=[0.3, 1.0, 0.5, 0.01])
        if best is None or sol.cost < best.cost:
            best = sol
    I, b, Fc, T = best.x
    rms = np.sqrt(2 * best.cost / len(best.fun))
    base = np.sqrt(np.mean(np.concatenate([residual([I, 0.0, 0.0, T], data)]) ** 2))
    print(f"fit: I_eff = {I:.4f} kg m^2   b = {b:.3f} N m s/rad   Fc(net) = {Fc:.3f} N m   delay = {T * 1000:.1f} ms")
    print(f"     relative position error rms {rms:.3f}   (same I and delay without friction and damping: {base:.3f})")
    if a.mjj:
        print(f"     armature ~ I_eff - M_jj = {I - a.mjj:+.4f} kg m^2")
    # which parameters are pinned by their bounds
    lo, hi = [1e-3, 0, 0, 0], [20.0, 100.0, 10.0, 0.06]
    for n, v, l, h in zip(("I", "b", "Fc", "T"), best.x, lo, hi):
        if abs(v - l) < 1e-6 * max(1, abs(h)) or abs(v - h) < 1e-3 * abs(h):
            print(f"     WARNING: {n} sits on its bound ({v:g}): not identified by these files")


if __name__ == "__main__":
    main()
