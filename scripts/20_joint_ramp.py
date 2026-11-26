#!/usr/bin/env python3
"""20_joint_ramp.py  --  friction against VELOCITY of ONE joint: the joint target moves at a constant speed, forward and back, at several speeds.

Why: a single friction level cannot describe the arm (static friction is higher than sliding friction, and it falls with speed, the Stribeck curve).
This is the measurement that gives that curve per joint: the torque the joint needs to keep moving at 0.005, 0.01 ... 0.15 rad/s.

How: the joint_impedance_controller is a spring-damper on the joint, torque = K_j (q_target - q) - D_j dq. The target runs at constant speed v
for `--travel` rad (default 0.06) and comes back at the same speed. Once the joint slides at a steady speed, the measured joint torque is
gravity + friction(v) + viscous. Gravity is the same going and coming back, so  F(v) = (tau_forward - tau_back) / 2  is the friction at that speed.
The first part of each forward ramp (before the joint moves) gives the breakaway (static) torque.

  ./fr3 run fake 20 --joint 4 --dry-run            # print the plan, no ROS
  ./fr3 run 20 --joint 4 --log ramp_j4              # the sim
  ./fr3 run real 20 --joint 4 --log ramp_j4_real    # the real arm, from home (08), user stop in hand

Use LOW damping, otherwise the damper alone passes the torque cap at the higher speeds (those speeds are then DROPPED and the script says so):
  ./fr3 ros2 real param set /joint_impedance_controller nullspace.damping 0.1       # D_j = 15 N m s/rad (default 0.5 = 75)
  (set it back to 0.5 afterwards)

Safety: the travel is at most 0.15 rad and goes to the side with more room; every sample checks K_j x lag against --max-torque (default 3.5 N m,
the controller clips the nullspace torque at 5): if it is passed the script holds the joint where it is and stops. Ctrl+C holds the pose.
Output: data/logs/<log>_<mode>_<time>_ramp.csv (every sample) and _ramp.json (plan, gains, the table and the fit).
"""
import argparse
import csv
import json
import time

import numpy as np
from scipy.optimize import least_squares

import lab_common as L
import lab_config as C

DEFAULT_K = {1: 750.0, 2: 750.0, 3: 750.0, 4: 750.0, 5: 250.0, 6: 150.0, 7: 50.0}   # as in 13_sine_sweep.py
SPEEDS = [0.005, 0.01, 0.02, 0.04, 0.08, 0.15]
F_MARGIN = 1.5      # N m left for friction + gravity change when judging whether D_j x v alone fits under the torque cap
PRE_S = 1.0         # s at rest before each ramp (the torque at rest is measured in its last 0.5 s)


class TorqueCap(Exception):
    pass


def ramp_law(v, travel):
    """The target moves with a short smooth start (acceleration for ta seconds) and then at the constant speed v. Returns (ta, total seconds, distance(t))."""
    ta = min(0.3, 0.5 * travel / v)
    total = travel / v + ta / 2

    def dist(t):
        t = min(max(t, 0.0), total)
        return 0.5 * (v / ta) * t * t if t < ta else 0.5 * v * ta + v * (t - ta)
    return ta, total, dist


def plan(speeds, travel, k, d, max_torque):
    """[(speed, ramp_seconds, kept, note)]. A speed is dropped when D_j x v + F_MARGIN would pass the torque cap."""
    out = []
    for v in sorted(speeds):
        if d * v + F_MARGIN > max_torque:
            out.append((v, ramp_law(v, travel)[1], False, f"dropped: D_j x v = {d * v:.1f} N m + margin {F_MARGIN} passes the cap {max_torque}"))
        else:
            out.append((v, ramp_law(v, travel)[1], True, ""))
    return out


def analyse(rows, plan_rows, side, travel):
    """rows: array (speed, seg_dir, is_ramp, t, q_target, q, dq, tau); seg_dir +1 = the ramp away from the start, -1 = the way back; `side` = the physical
    direction of the first ramp (+1 or -1). Everything is turned into the frame where "away" is positive, so friction opposes the motion in both.
    Returns [(v_cmd, v_meas, F, breakaway_away, breakaway_back)]."""
    table = []
    for v, _, kept, _ in plan_rows:
        if not kept:
            continue
        res = {}
        for sgn in (+1, -1):
            seg = rows[(np.abs(rows[:, 0] - v) < 1e-12) & (rows[:, 1] == sgn)]
            pre, ramp = seg[seg[:, 2] == 0], seg[seg[:, 2] == 1]
            if len(pre) < 10 or len(ramp) < 10:
                break
            tau_rest = float(np.mean(side * pre[pre[:, 3] >= pre[-1, 3] - 0.5][:, 7]))
            frac = np.clip(np.abs(ramp[:, 4] - ramp[0, 4]) / travel, 0, 1)
            mid, first = (frac >= 0.4) & (frac <= 0.9), frac < 0.25
            if mid.sum() < 3:
                break
            res[sgn] = dict(v=float(np.mean(sgn * side * ramp[mid, 6])), tau=float(np.mean(side * ramp[mid, 7])),
                            brk=float(np.max(sgn * (side * ramp[first, 7] - tau_rest))) if first.any() else float("nan"))
        if +1 in res and -1 in res:
            table.append((v, 0.5 * (res[+1]["v"] + res[-1]["v"]), 0.5 * (res[+1]["tau"] - res[-1]["tau"]), res[+1]["brk"], res[-1]["brk"]))
    return table


def stribeck(v, fc, ex, vs, dv):
    return fc + ex * np.exp(-(v / vs) ** 2) + dv * v


def fit_stribeck(table):
    """F(v) = Fc + (Fs - Fc) exp(-(v/vs)^2) + Dv v on the measured points. Rough: needs 5 or more speeds."""
    if len(table) < 5:
        return None
    v, f = np.array([t[1] for t in table]), np.array([t[2] for t in table])
    best = None
    for vs0 in (0.005, 0.02, 0.05):
        sol = least_squares(lambda p: stribeck(v, *p) - f, [max(float(f.min()), 0.05), 0.3, vs0, 1.0],
                            bounds=([0, 0, 1e-3, 0], [5, 5, 0.2, 50]))
        if best is None or sol.cost < best.cost:
            best = sol
    fc, ex, vs, dv = best.x
    rms = float(np.sqrt(np.mean((stribeck(v, *best.x) - f) ** 2)))
    return dict(Fc=float(fc), Fs=float(fc + ex), vs=float(vs), Dv=float(dv), rms_N_m=rms)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--joint", type=int, choices=range(1, 8), required=True)
    ap.add_argument("--speeds", nargs="+", type=float, default=SPEEDS, help="joint speeds [rad/s], each 0 < v <= 0.3")
    ap.add_argument("--travel", type=float, default=0.06, help="rad moved at each speed, forward and back (0.01 to 0.15)")
    ap.add_argument("--side", type=int, choices=(-1, 1), default=None, help="direction of the first excursion (default: the side with more room)")
    ap.add_argument("--max-torque", type=float, default=3.5, help="stop and hold if K_j x lag passes this [N m] (the controller clips at 5; at most 4.5)")
    ap.add_argument("--rate", type=float, default=100.0, help="sampling and target update rate [Hz]")
    ap.add_argument("--k-joint", type=float, default=None, help="joint stiffness K_j for the plan [N m/rad] (default: read from the controller, else the table)")
    ap.add_argument("--d-joint", type=float, default=None, help="joint damping D_j for the plan (default: read; in a dry run 15, the low-damping setting)")
    ap.add_argument("--dry-run", action="store_true", help="print the plan and stop; no ROS, no robot")
    L.add_common_args(ap, controller_switch=False)
    a = ap.parse_args()
    if not a.speeds or min(a.speeds) <= 0 or max(a.speeds) > 0.3:
        raise SystemExit("--speeds: every value must be in (0, 0.3] rad/s")
    if not 0.01 <= a.travel <= 0.15:
        raise SystemExit("--travel must be in [0.01, 0.15] rad")
    if not 0 < a.max_torque <= 4.5:
        raise SystemExit("--max-torque must be in (0, 4.5] N m")
    if not 10 <= a.rate <= 200:
        raise SystemExit("--rate must be in [10, 200] Hz")
    j = a.joint - 1

    def show(rows, k, d, extra=""):
        total = sum(2 * (PRE_S + r[1]) for r in rows if r[2])
        print(f"joint {a.joint}: K_j = {k:g} N m/rad, D_j = {d:g} N m s/rad{extra}; travel {a.travel} rad; about {total:.0f} s in all")
        print(f"{'speed [rad/s]':>14} {'ramp [s]':>9}  note")
        for v, t, kept, note in rows:
            print(f"{v:14.4f} {t:9.1f}  {note if not kept else 'ok'}")

    if a.dry_run:
        k0, d0 = a.k_joint or DEFAULT_K[a.joint], a.d_joint if a.d_joint else 15.0
        show(plan(a.speeds, a.travel, k0, d0, a.max_torque), k0, d0, "  (K_j from the table, D_j assumed 15 = nullspace.damping 0.1; the real run reads them)")
        print("dry run: nothing was sent to a robot.")
        return

    with L.session(a, "20_joint_ramp.py", controller=C.JOINT_CONTROLLER) as (r, lg):
        name_j = C.JOINT_NAMES[j]
        ks = ds = None
        try:
            vals = r.joint_controller_parameters_client.get_parameters(
                ["nullspace.stiffness", "nullspace.damping", f"nullspace.weights.{name_j}.value"])
            if vals[0] is not None and vals[2] is not None:
                ks = float(vals[0]) * float(vals[2])
                ds = (float(vals[1]) * float(vals[2])) if (vals[1] is not None and float(vals[1]) > 0) else 2.0 * np.sqrt(ks)
        except Exception as exc:  # noqa: BLE001
            print(f"(could not read the joint gains: {exc})")
        ks = a.k_joint or ks or DEFAULT_K[a.joint]
        ds = a.d_joint or ds or 2.0 * np.sqrt(ks)
        rows_plan = plan(a.speeds, a.travel, ks, ds, a.max_torque)
        show(rows_plan, ks, ds)
        if not any(p[2] for p in rows_plan):
            raise SystemExit("every speed is dropped: lower the damping (nullspace.damping 0.1) or raise --max-torque; nothing moved")
        time.sleep(1.0)
        q0 = np.asarray(r.joint_values, dtype=float).copy()
        lo, hi = C.HEAT_GUARD["joint_lower"][j] + 0.15, C.HEAT_GUARD["joint_upper"][j] - 0.15
        side = a.side if a.side else (1 if (hi - q0[j]) >= (q0[j] - lo) else -1)
        if not lo <= q0[j] + side * a.travel <= hi:
            raise SystemExit(f"joint {a.joint} at {q0[j]:+.3f} rad has no room for {a.travel} rad on side {side:+d} (allowed {lo:.2f}..{hi:.2f}): use --side or a smaller --travel")
        print(f"start {q0[j]:+.3f} rad, first excursion {'+' if side > 0 else '-'}{a.travel} rad (range allowed {lo:.2f}..{hi:.2f})")
        dt = 1.0 / a.rate
        data = []
        print(f"\n{'speed':>8} {'dir':>4} {'mean dq':>9} {'mean tau':>9}")
        try:
            for v, _, kept, _ in rows_plan:
                if not kept:
                    continue
                for sgn in (+1, -1):                                   # +1: away from q0 on `side`, -1: back
                    start = q0[j] if sgn == +1 else q0[j] + side * a.travel
                    direction = side * sgn
                    seg_id = len(data)
                    t0 = time.perf_counter()
                    n_pre = int(PRE_S * a.rate)
                    _, t_ramp, dist = ramp_law(v, a.travel)
                    n_ramp = int(round(t_ramp * a.rate))
                    for k in range(1, n_pre + n_ramp + 1):
                        ramp = k > n_pre
                        te = (k - n_pre) * dt if ramp else 0.0
                        qt = q0.copy()
                        qt[j] = start + (direction * dist(te) if ramp else 0.0)
                        r.set_target_joint(qt)
                        L._sleep_until(t0 + k * dt)
                        eff = getattr(r, "_lab_effort", None)
                        qj, dqj = float(r.joint_values[j]), float(r.joint_velocities[j])
                        tau = float(eff[j]) if eff is not None and np.isfinite(eff[j]) else float("nan")
                        if ks * abs(qt[j] - qj) > 1.15 * a.max_torque:
                            raise TorqueCap(f"K_j x lag = {ks * abs(qt[j] - qj):.2f} N m passed {a.max_torque} at speed {v}, direction {direction:+d}")
                        data.append((v, sgn, 1 if ramp else 0, (k - n_pre) * dt if ramp else k * dt, qt[j], qj, dqj, tau))
                    seg = np.array(data[-(n_pre + n_ramp):])
                    rm = seg[seg[:, 2] == 1]
                    print(f"{v:8.4f} {direction:+4d} {np.nanmean(rm[len(rm) // 3:, 6]):9.4f} {np.nanmean(rm[len(rm) // 3:, 7]):9.3f}")
        except TorqueCap as exc:
            r.set_target_joint(np.asarray(r.joint_values, dtype=float))
            print(f"\n[ramp] STOPPED: {exc}. The joint holds where it is; the data so far is saved.")
        else:
            r.set_target_joint(q0)
            time.sleep(1.5)

        table = analyse(np.array(data), rows_plan, side, a.travel) if data else []
        fit = fit_stribeck(table)
        print("\nRESULT  (F = (tau forward - tau back) / 2 at the same speed; breakaway = the largest extra torque before the joint moved)")
        print(f"{'cmd speed':>10} {'measured':>10} {'F [N m]':>9} {'breakaway fwd':>14} {'breakaway back':>15}")
        for v, vm, f, bf, bb in table:
            print(f"{v:10.4f} {vm:10.4f} {f:9.3f} {bf:14.3f} {bb:15.3f}")
        if fit:
            print(f"rough Stribeck fit: Fc (sliding) {fit['Fc']:.3f} N m, Fs (static) {fit['Fs']:.3f} N m, vs {fit['vs']:.4f} rad/s, viscous {fit['Dv']:.2f} N m s/rad (rms {fit['rms_N_m']:.3f} N m)")
            for nm, val, lo_, hi_ in (("Fc", fit["Fc"], 0, 5), ("Fs", fit["Fs"], 0, 10), ("vs", fit["vs"], 1e-3, 0.2), ("Dv", fit["Dv"], 0, 50)):
                if abs(val - lo_) < 1e-6 or abs(val - hi_) < 1e-3 * max(abs(hi_), 1):
                    print(f"  WARNING: {nm} sits on its bound: not identified by these speeds")
        elif table:
            print("(fewer than 5 speeds kept: no Stribeck fit)")
        name = a.log or f"ramp_j{a.joint}"
        C.LOG_DIR.mkdir(parents=True, exist_ok=True)
        base = C.LOG_DIR / f"{name}_{C.MODE}_{time.strftime('%Y%m%d_%H%M%S')}"
        with open(f"{base}_ramp.csv", "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(["speed_cmd", "segment_dir", "is_ramp", "t", "q_target", "q", "dq", "tau"])
            w.writerows(data)
        with open(f"{base}_ramp.json", "w") as fh:
            json.dump({"script": "20_joint_ramp.py", "mode": C.MODE, "joint": a.joint, "K_j": ks, "D_j": ds, "q0": q0.tolist(), "side": side, "travel": a.travel,
                       "max_torque": a.max_torque, "plan": [dict(v=p[0], kept=p[2], note=p[3]) for p in rows_plan],
                       "table": [list(t) for t in table], "stribeck_fit": fit,
                       "controller_params": L.controller_params(r, which="joint")}, fh, indent=2, default=str)
        print(f"\nramps written: {base}_ramp.csv")


if __name__ == "__main__":
    main()
