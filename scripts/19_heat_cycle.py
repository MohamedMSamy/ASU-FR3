#!/usr/bin/env python3
"""19_heat_cycle.py  --  the digital twin team's joint-space tests: static holds, constant-speed joint sweeps, and the joint-loop heat runs.

Everything runs in JOINT mode (joint_impedance_controller). Start `./fr3 rec real NAME SECONDS` first (plain 1 kHz, no --period / --mean for M1 to M4)
and line the two up with the events file (ROS clock of every phase, pose, speed and direction) written by default to data/logs/<name>_<mode>_<time>_events.csv.

  --mode M1          static holds: 5 joint poses (low reach to extended reach), --settle-s (3) then --hold-s (10) seconds each, dq = 0.
  --mode M2          from MEASURE_Q, one joint at a time, back and forth at constant speed (--speeds, default 0.05 0.10 0.20 0.40 rad/s), the other joints hold; stiff gains
                     (nullspace.stiffness 5, damping 0.1 unless --stiffness / --damping). The joint impedance controller clips its torque (nullspace.max_tau 5):
                     a speed whose damper torque D_j x v plus a 1.5 N m margin passes --max-torque (3.5) is DROPPED for that joint and the script says so
                     (the dry run shows it). Lower --damping to keep the fast speeds (j1 to j4: 0.03 keeps 0.40 rad/s, but the joint is then lightly damped).
  --mode M3          the same sweeps with LOW gains (stiffness 2, damping 0.05 unless given).
  --mode M4          the twin_A joint loop (4 joint set points, all 7 joints move on every leg) for --duration (120) seconds.
  --mode unlocked-low | unlocked-high
                     the arm just sits there with the brakes open (the twin team's P1A / P1B), no motion: low = the ready pose (small gravity torque),
                     high = extended out (TCP 0.71 0 0.21 m, j2 about 48 N m). --duration (600) seconds, an IR cue at --pit-first (120) s and then every
                     --pit-every (180) s; type the 7 temperatures any time until the next cue (same _temps.csv and events file as twin_*).
  --mode twin_low | twin_med | twin_high
                     the same loop with the set points scaled about the centre of the loop: delta q x 0.25 / 0.5 / 1.0 (--delta-scale overrides),
                     same joint speed (--joint-speed-fraction, default 0.20), --duration (900) seconds, a pit-stop at POSE_MEASURE (MEASURE_Q) first
                     at --pit-first (120) s and then every --pit-every (180) s for the IR temperatures (typed: j1..j7 in C; see below).

HOMING. By default the script first sends the arm to the ready pose (joint trajectory like 08_home.py, --home-speed, skipped when already there; --no-home skips it).

PIT-STOPS (twin_* only; unlocked-* have cues instead: the arm does not move, so the temperatures are typed while it sits). The arm goes to MEASURE_Q (POSE_MEASURE 0.42 0 0.32 m, hand down), holds, and
        --pit-stop enter   (default) holds at least --pause-s (15 s), asks for the 7 joint temperatures (j1 ... j7, C, spaces or commas, '-' = not read,
                           Enter alone = skip, q + Enter = stop with the arm holding), then waits for Enter. The schedule slides by the extra time.
        --pit-stop auto    holds exactly --pause-s seconds and carries on by itself (no temperatures asked).
        --no-temps         enter mode without the temperature questions.
  The typed readings go to data/logs/<name>_<mode>_<time>_temps.csv and to the events file (same clock as rec). Ctrl+C at any moment holds the arm.
  The brakes-locked phases (cold baseline, cool-down) are not done by this script: scripts/log_ir_locked.py logs their IR readings.

SAFETY. Guards (lab_config.py HEAT_GUARD, printed at the start): abort and hold when a joint speed exceeds 70 % of its limit, a joint comes within 0.10 rad
of its range, or a joint is more than JOINT_LEAD_MAX (0.20 rad) from its streamed target. The sweeps also stop a joint when K_j x lag passes the torque cap.
Check every number in HEAT_GUARD against Desk before the first real run. The payload must be set in Desk (--payload-kg only records it).

  ./fr3 run fake 19 --mode M2 --dry-run --check-reach      # the plan: legs, sweeps, dropped speeds, reach and joint ranges, no robot
  ./fr3 run 19 --mode M1 --hold-s 2 --settle-s 1            # the sim
  ./fr3 run real 19 --mode M2 --payload-kg 1.2
  ./fr3 run real 19 --mode twin_med --duration 900
"""
import argparse
import csv
import datetime
import importlib
import os
import select
import sys
import time

import numpy as np

import lab_config as C

C.use_profile("heat")        # the heat profile is chosen BEFORE lab_common builds the argument defaults (they read C.LIM)

import lab_common as L  # noqa: E402

JR = importlib.import_module("20_joint_ramp")        # the single-joint ramp logic: ramp_law, plan, TorqueCap, DEFAULT_K, F_MARGIN, PRE_S


class GuardTrip(Exception):
    """A guard limit was exceeded: the arm is held where it is."""


class StopRequested(Exception):
    """The operator typed q at a pit-stop."""


# ----------------------------------------------------------------------------
# Joint set points
# ----------------------------------------------------------------------------
# the joint loop (twin_A until 2026-12-02): 4 joint set points [rad], every joint moves on every leg.
# Checked along the straight joint-space legs (FK of the v8f model, archive/work/twin_joint_fk.py): TCP radius 0.30..0.63 m, azimuth
# within +-40 deg, z 0.29..0.49 m, every joint at least 0.44 rad from its range; travel per round j1..j7 2.2 2.8 1.8 2.1 5.6 3.3 8.6 rad.
JLOOP = [("J1", np.array([0.55, 0.10, -0.45, -2.10, 0.70, 2.20, 1.70])),
         ("J2", np.array([-0.15, -0.55, 0.40, -2.55, -0.70, 1.40, -0.30])),
         ("J3", np.array([-0.55, 0.15, 0.45, -2.00, 0.70, 2.30, 1.50])),
         ("J4", np.array([0.15, -0.60, -0.40, -2.60, -0.70, 1.45, -0.80]))]
JLOOP_CENTRE = np.mean([q for _, q in JLOOP], axis=0)
TWIN_SCALE = {"twin_low": 0.25, "twin_med": 0.5, "twin_high": 1.0}          # delta q about the loop centre, as a fraction of the full loop
MEASURE_Q = np.array([0.0, -0.3774, 0.0, -2.4884, 0.0, 2.1111, 0.7854])   # POSE_MEASURE (0.42, 0, 0.32 m), hand down (FK error < 0.1 mm)
POSE_MEASURE_POS = (0.42, 0.00, 0.32)
# M1: five holds from low reach to extended reach (FK of the v8f model, 2026-12-02: TCP radius 0.28 / 0.31 / 0.42 / 0.58 / 0.62 m, every joint at least 0.34 rad from its range)
M1_POSES = [("low reach: tucked", np.array([0.0, -0.9, 0.0, -2.7, 0.0, 1.8, 0.7854])),
            ("ready", C.READY_Q.copy()),
            ("mid reach: POSE_MEASURE", MEASURE_Q.copy()),
            ("far, to the side", JLOOP[0][1].copy()),
            ("extended reach, low", np.array([0.0, 0.3, 0.0, -1.9, 0.0, 2.2, 0.7854]))]
# unlocked-low / unlocked-high: the arm just sits there with the brakes open (the twin team's P1A / P1B, no motion). Low = the ready pose (TCP 0.31 0 0.49 m: gravity
# torque j2 3.9, j4 22 N m); high = extended out (TCP 0.71 0 0.21 m, hand down, every joint at least 1.18 rad from its range: j2 48, j4 22 N m). FK + gravity torque of the v8f model, 2026-12-03.
FAR_Q = np.array([0.0, 0.6, 0.0, -1.5, 0.0, 2.1, 0.7854])
UNLOCKED = {"unlocked-low": ("low torque: the ready pose", C.READY_Q.copy()), "unlocked-high": ("high torque: extended out", FAR_Q)}
M1_FRAC = 0.15            # the speed of the moves between holds (fraction of the joint limits)
JOINT_LEAD_MAX = 0.20     # rad: the joint lead guard (the gate itself clips a joint target at 0.25 rad from the joint)
WEIGHTS = np.array([150.0, 150.0, 150.0, 150.0, 50.0, 30.0, 10.0])      # nullspace.weights of controllers_real.yaml (K_j = stiffness x weight)
DEFAULT_STIFFNESS, DEFAULT_DAMPING = 5.0, 0.5                            # the controller's own values (controllers_real.yaml)
MODES = ["M1", "M2", "M3", "M4", "unlocked-low", "unlocked-high", "twin_low", "twin_med", "twin_high"]
GAINS = {"M2": (None, 0.1), "M3": (2.0, 0.05)}                           # (stiffness, damping): None = leave the controller's stiffness


def ramp_law(v, travel, accel):
    """The target accelerates at `accel` rad/s^2 (at least 0.3 s, at most half the travel) and then moves at the constant speed v. Returns (ta, total s, distance(t)).
    (20_joint_ramp.ramp_law starts in 0.3 s whatever the speed: at 0.40 rad/s that is 1.3 rad/s^2, and the joint's inertia alone then passes the torque cap on j1 to j4.)"""
    ta = min(max(0.3, v / accel), 0.5 * travel / v)
    total = travel / v + ta / 2

    def dist(t):
        t = min(max(t, 0.0), total)
        return 0.5 * (v / ta) * t * t if t < ta else 0.5 * v * ta + v * (t - ta)
    return ta, total, dist


def plan_speeds(speeds, travel, accel, d, max_torque):
    """[(speed, ramp_seconds, kept, note)]: a speed is dropped when D_j x v + F_MARGIN would pass the torque cap (as 20_joint_ramp.plan)."""
    return [(v, ramp_law(v, travel, accel)[1], d * v + JR.F_MARGIN <= max_torque,
             "" if d * v + JR.F_MARGIN <= max_torque else f"dropped: D_j x v = {d * v:.1f} N m + margin {JR.F_MARGIN} passes the cap {max_torque}")
            for v in sorted(speeds)]


def scaled_loop(scale):
    return [(nm, JLOOP_CENTRE + scale * (q - JLOOP_CENTRE)) for nm, q in JLOOP]


class JLeg:
    """Straight line in joint space from q0 to q1, all joints starting and stopping together (minimum-jerk s(u) = 10u^3 - 15u^4 + 6u^5,
    peak speed 1.875 x average). The duration makes the busiest joint peak at `frac` of its speed limit (HEAT_GUARD joint_speed_limit)."""

    def __init__(self, q0, q1, frac):
        self.q0, self.q1 = np.asarray(q0, float), np.asarray(q1, float)
        dq = np.abs(self.q1 - self.q0)
        lim = frac * C.HEAT_GUARD["joint_speed_limit"]
        self.duration = max(1.0, 1.875 * float(np.max(dq / lim)))
        self.peak = 1.875 * dq / self.duration                              # rad/s per joint
        self.peak_frac = self.peak / C.HEAT_GUARD["joint_speed_limit"]
        self.acc = 5.7735 * dq / self.duration ** 2                         # peak acceleration of the minimum-jerk law [rad/s^2]

    def q(self, t):
        u = min(max(t / self.duration, 0.0), 1.0)
        return self.q0 + (10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5) * (self.q1 - self.q0)


# ----------------------------------------------------------------------------
# Guards, events
# ----------------------------------------------------------------------------
class Guard:
    def __init__(self, enabled=True):
        self.g, self.enabled, self.bad = C.HEAT_GUARD, enabled, 0
        self.peak_dq = np.zeros(7)
        self.peak_jl = np.zeros(7)
        self.min_margin = np.full(7, np.inf)

    def check(self, r, q_tgt):
        """q_tgt: the streamed joint target."""
        try:
            dq, q = np.abs(r.joint_velocities), np.asarray(r.joint_values)
        except Exception:  # noqa: BLE001  (no state yet: nothing to judge)
            return
        jl = np.abs(np.asarray(q_tgt) - q)
        jlead, jj = float(np.max(jl)), int(np.argmax(jl))
        with np.errstate(invalid="ignore"):
            self.peak_jl = np.fmax(self.peak_jl, np.nan_to_num(jl))
            self.peak_dq = np.fmax(self.peak_dq, np.nan_to_num(dq))
            margin = np.minimum(q - self.g["joint_lower"], self.g["joint_upper"] - q)
            self.min_margin = np.fmin(self.min_margin, margin)
        if not self.enabled:
            return
        why = []
        lim = self.g["speed_fraction"] * self.g["joint_speed_limit"]
        for j in np.where(dq > lim)[0]:
            why.append(f"joint {j + 1} speed {dq[j]:.2f} rad/s > {lim[j]:.2f} ({100 * self.g['speed_fraction']:.0f} % of {self.g['joint_speed_limit'][j]:.2f})")
        for j in np.where(margin < self.g["range_margin"])[0]:
            why.append(f"joint {j + 1} at {q[j]:+.3f} rad is within {margin[j]:.3f} rad of its range (margin {self.g['range_margin']})")
        if jlead > JOINT_LEAD_MAX:
            why.append(f"joint {jj + 1} is {jlead:.3f} rad from its streamed target (limit {JOINT_LEAD_MAX})")
        self.bad = self.bad + 1 if why else 0
        if self.bad >= 3:
            raise GuardTrip("; ".join(why))

    def summary(self):
        return (f"peak |dq| per joint [rad/s]: {np.round(self.peak_dq, 2).tolist()}   "
                f"peak joint lead per joint [rad] {np.round(self.peak_jl, 3).tolist()}   closest approach to a joint limit [rad]: {np.round(self.min_margin, 2).tolist()}")


class Events:
    """data/logs/<name>_<mode>_<time>_events.csv, flushed row by row (a crash keeps everything)."""

    def __init__(self, r, name, meta, enabled=True):
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        self.path = C.LOG_DIR / f"{name}_{C.MODE}_{stamp}_events.csv"      # the temps file is named after it
        self.r, self.t0 = r, time.time()
        self.tf, self.tw, self.temps_path = None, None, None
        self.f = None
        if enabled:
            C.LOG_DIR.mkdir(parents=True, exist_ok=True)
            self.f = open(self.path, "w", newline="")
            self.w = csv.writer(self.f)
            self.f.write("# " + " ".join(f"{k}={v}" for k, v in meta.items()) + "\n")
            self.w.writerow(["wall", "ros_stamp", "protocol_s", "phase", "event", "detail"])
            self.f.flush()

    def ros_now(self):
        try:
            return self.r.node.get_clock().now().nanoseconds * 1e-9
        except Exception:  # noqa: BLE001
            return time.time()

    def add(self, phase, event, detail=""):
        if self.f is None:
            return
        now = time.time()
        self.w.writerow([f"{now:.3f}", f"{self.ros_now():.3f}", f"{now - self.t0:.1f}", phase, event, detail])
        self.f.flush()

    def temps(self, n, phase, values):
        """One row of <name>_<mode>_<time>_temps.csv (the typed temperatures), created at the first reading. NaN = joint not read."""
        if self.tf is None:
            C.LOG_DIR.mkdir(parents=True, exist_ok=True)
            self.temps_path = self.path.with_name(self.path.name.replace("_events.csv", "_temps.csv"))
            self.tf = open(self.temps_path, "w", newline="")
            self.tw = csv.writer(self.tf)
            self.tw.writerow(["reading", "wall", "ros_stamp", "protocol_s", "phase"] + [f"T{j}_C" for j in range(1, 8)])
        now = time.time()
        self.tw.writerow([n, f"{now:.3f}", f"{self.ros_now():.3f}", f"{now - self.t0:.1f}", phase] + [("" if v != v else f"{v:g}") for v in values])
        self.tf.flush()
        self.add(phase, "temps", f"#{n} " + " ".join(f"j{j}={'-' if v != v else format(v, 'g')}" for j, v in enumerate(values, 1)))

    def close(self):
        if self.f is not None:
            self.f.close()
        if self.tf is not None:
            self.tf.close()


TEMP_MIN, TEMP_MAX = -20.0, 150.0


def parse_temps(line):
    """'31.5 32 30.1 29 28.5 27 26' (spaces or commas; '-' = not read) -> 7 floats (NaN where '-'). ValueError with a readable message."""
    tok = [t for t in line.replace(",", " ").replace(";", " ").split() if t]
    if len(tok) != 7:
        raise ValueError(f"I need 7 numbers (j1..j7), got {len(tok)}; use '-' for a joint you did not read")
    out = []
    for j, t in enumerate(tok, 1):
        if t == "-":
            out.append(float("nan"))
            continue
        try:
            v = float(t)
        except ValueError:
            raise ValueError(f"j{j}: '{t}' is not a number") from None
        if v != v or not TEMP_MIN <= v <= TEMP_MAX:
            raise ValueError(f"j{j}: {t} is outside {TEMP_MIN:.0f}..{TEMP_MAX:.0f} C")
        out.append(v)
    return out


def _drain_stdin():
    """Throw away whatever was typed before now, so a stray Enter pressed earlier does not skip a pit-stop."""
    try:
        while select.select([sys.stdin], [], [], 0)[0]:
            if sys.stdin.readline() == "":
                return
    except (ValueError, OSError):
        return


def _stdin_line():
    """The line the operator typed (lower case, may be '' for a bare Enter); False if nothing was typed yet; None on end of input."""
    try:
        ready, _, _ = select.select([sys.stdin], [], [], 0)
    except (ValueError, OSError):
        return None
    if not ready:
        return False
    line = sys.stdin.readline()
    return None if line == "" else line.strip().lower()


# ----------------------------------------------------------------------------
# The arm
# ----------------------------------------------------------------------------
class Run:
    """Everything that moves the arm (joint mode only). `qcur` is the last joint target streamed."""

    def __init__(self, r, args, guard, events):
        self.r, self.a, self.guard, self.ev = r, args, guard, events
        self.extra = 0.0                  # pit-stop waiting time beyond --pause-s: removed from the nominal schedule clock
        self.pitstops = 0
        self.phase = "start"
        self.pending = None               # reading number waiting for typed temperatures during a hold (enter mode)
        self.readings = []                # [(n, phase, [T1..T7])]
        self.use_temps = (args.mode in TWIN_SCALE or args.mode in UNLOCKED) and args.pit_stop == "enter" and not args.no_temps
        self.jfrac = 0.15
        self.qcur = None
        self.k_j = (DEFAULT_STIFFNESS * WEIGHTS)
        self.d_j = (DEFAULT_DAMPING * WEIGHTS)

    def to_joint_mode(self):
        self.ev.add(self.phase, "mode", "joint_impedance_controller")
        L.ensure_controller(self.r, "joint_impedance_controller")      # targets synced to the measured state before the switch
        self.qcur = np.asarray(self.r.joint_values, dtype=float).copy()

    def _jtick(self, q):
        self.r.set_target_joint(q)
        self.guard.check(self.r, q)

    def _hold_tick(self):
        self._jtick(self.qcur)

    def go_q(self, q1, frac, label=""):
        """Joint move to q1, all joints together, the busiest at `frac` of its speed limit."""
        leg = JLeg(self.qcur, q1, frac)
        self.ev.add(self.phase, "leg", f"{label}: largest joint move {np.abs(leg.q1 - leg.q0).max():.2f} rad, {leg.duration:.1f} s, "
                                      f"peak {100 * leg.peak_frac.max():.0f} % of a joint's limit")
        n = max(1, int(round(leg.duration * C.PUBLISH_HZ)))
        t0 = time.perf_counter()
        for k in range(1, n + 1):
            self.qcur = leg.q(k / C.PUBLISH_HZ)
            self._jtick(self.qcur)
            L._sleep_until(t0 + k / C.PUBLISH_HZ)
        self.qcur = leg.q1.copy()
        return leg

    def hold_for(self, secs, cues=(), label="hold", countdown=False):
        """Hold the current target for `secs`, firing (offset_s, text, n) cues once each."""
        cues = sorted(cues)
        t0 = time.perf_counter()
        last_print = -1
        try:
            self._hold_loop(secs, cues, label, countdown, t0, last_print)
        finally:
            if self.pending is not None:
                self.ev.add(self.phase, "temps_missing", f"#{self.pending} not typed before the hold ended")
                self.pending = None

    def _hold_loop(self, secs, cues, label, countdown, t0, last_print):
        while True:
            el = time.perf_counter() - t0
            while cues and el >= cues[0][0]:
                off, text, n = cues.pop(0)
                if self.pending is not None:
                    self.ev.add(self.phase, "temps_missing", f"#{self.pending} not typed before the next cue")
                self.cue(text, off)
                if self.use_temps:
                    _drain_stdin()
                    self.pending = n
                    print(f"  type the 7 temperatures of reading #{n} (j1..j7, C) and Enter any time during the hold (Enter alone = skip, q = stop):", flush=True)
            if self.pending is not None:
                line = _stdin_line()
                if line is None:
                    self.ev.add(self.phase, "temps_missing", f"#{self.pending}: stdin closed")
                    self.pending = None
                elif line in ("q", "quit", "stop"):
                    self.ev.add(self.phase, "hold_stop", "operator typed q")
                    raise StopRequested("q")
                elif line is not False:
                    if self.take_temps(self.pending, line):
                        self.pending = None
            if el >= secs:
                return
            self._hold_tick()
            # the ticking clock rewrites its own line with \r: while temperatures can be typed it would overwrite what the operator types
            typing = self.use_temps and (self.pending is not None or getattr(self, "in_pitstop", False))
            if countdown and int(el) != last_print and not typing:
                last_print = int(el)
                print(f"\r  {label}: {el:5.0f} / {secs:.0f} s ", end="", flush=True)
            elif countdown and typing and last_print != -2:
                last_print = -2
                print(f"\n  ({label}: holding {secs - el:.0f} s more; the clock is hidden while you type)", flush=True)
            time.sleep(1.0 / C.PUBLISH_HZ)

    def cue(self, text, offset=None):
        print(f"\n>>> {text}\a", flush=True)
        self.ev.add(self.phase, "cue", text)

    def take_temps(self, n, line):
        """Handle one typed line of temperatures. True = reading finished (stored or skipped), False = typed wrongly, ask again."""
        if line == "":
            self.ev.add(self.phase, "temps_skipped", f"#{n}")
            print(f"  reading #{n}: skipped", flush=True)
            return True
        try:
            vals = parse_temps(line)
        except ValueError as exc:
            print(f"  !! {exc}. Type the 7 temperatures again (Enter alone = skip, q = stop):", flush=True)
            return False
        self.readings.append((n, self.phase, vals))
        self.ev.temps(n, self.phase, vals)
        print(f"  reading #{n} stored: " + "  ".join(f"j{j} {('-' if v != v else format(v, 'g'))}" for j, v in enumerate(vals, 1)), flush=True)
        return True

    def nominal(self, t_phase0):
        return time.perf_counter() - t_phase0 - self.extra

    def pitstop(self, n_reading, text):
        self.pitstops += 1
        self.ev.add(self.phase, "pitstop_travel", f"to POSE_MEASURE ({text})")
        self.go_q(MEASURE_Q, self.jfrac, label="to POSE_MEASURE (joint move)")
        pause = self.a.pause_s
        if self.a.pit_stop == "enter":
            _drain_stdin()
        self.cue(f"IR READING #{n_reading} NOW at POSE_MEASURE ({text})", None)
        t0 = time.perf_counter()
        self.ev.add(self.phase, "pitstop_start", f"#{n_reading}")
        if self.use_temps:                 # ask straight away: the typed line waits until the minimum hold is over (no clock over the typing)
            print(f"  type the 7 temperatures of reading #{n_reading} (j1..j7, C, spaces or commas, '-' = not read) and Enter;"
                  f" Enter alone = skip, q + Enter = stop (the arm keeps holding). The arm holds at least {pause:.0f} s.", flush=True)
        self.in_pitstop = True
        try:
            self.hold_for(pause, label=f"pit-stop #{n_reading}", countdown=True)
        finally:
            self.in_pitstop = False
        if self.a.pit_stop == "enter":
            if not self.use_temps:
                print("\n  readings done? press Enter to continue, q + Enter to stop (the arm keeps holding) ", flush=True)
            while True:
                self._hold_tick()
                line = _stdin_line()
                if line is None or line in ("q", "quit", "stop"):
                    self.ev.add(self.phase, "pitstop_stop", "operator typed q" if line is not None else "stdin closed")
                    raise StopRequested("q" if line is not None else "stdin closed")
                if line is not False:                      # Enter (or anything else but q) continues
                    if not self.use_temps or self.take_temps(n_reading, line):
                        break
                time.sleep(1.0 / C.PUBLISH_HZ)
        spent = time.perf_counter() - t0
        self.extra += max(0.0, spent - pause)
        self.ev.add(self.phase, "pitstop_end", f"#{n_reading} held {spent:.1f} s (nominal {pause:.0f} s), schedule slid by {max(0.0, spent - pause):.1f} s")
        print(f"\n  pit-stop #{n_reading}: held {spent:.1f} s, schedule slid by {max(0.0, spent - pause):.1f} s", flush=True)


# ----------------------------------------------------------------------------
# Modes
# ----------------------------------------------------------------------------
def hold_mode(run):
    """M1: the five holds."""
    a = run.a
    for i, (nm, q) in enumerate(M1_POSES, 1):
        run.phase = f"M1_pose{i}"
        print(f"\n=== M1 pose {i}/{len(M1_POSES)}: {nm}", flush=True)
        run.go_q(q, M1_FRAC, label=f"to pose {i} ({nm})")
        run.ev.add(run.phase, "settle_start", f"{nm}, {a.settle_s * a.time_scale:.0f} s")
        run.hold_for(a.settle_s * a.time_scale, label="settling")
        run.ev.add(run.phase, "hold_start", f"{nm}, {a.hold_s * a.time_scale:.0f} s, dq = 0")
        run.hold_for(a.hold_s * a.time_scale, label=f"hold {i}", countdown=True)
        run.ev.add(run.phase, "hold_end", "")
        print()


def unlocked_mode(run):
    """unlocked-low / unlocked-high: go to the pose and sit there, brakes open, for `--duration`; an IR cue at --pit-first, then every --pit-every seconds
    (the arm does not move: type the 7 temperatures any time until the next cue; unanswered readings are logged as temps_missing)."""
    a = run.a
    nm, q = UNLOCKED[a.mode]
    ts = a.time_scale
    run.phase = a.mode
    print(f"\n=== {a.mode}: {nm}; moving there, then sitting for {a.duration * ts:.0f} s, IR cues at {a.pit_first * ts:.0f} s then every {a.pit_every * ts:.0f} s", flush=True)
    run.go_q(q, M1_FRAC, label=f"to the pose ({nm})")
    cues, t, n = [], a.pit_first * ts, 1
    while t < a.duration * ts:
        cues.append((t, f"IR READING #{n} NOW ({a.mode}, nominal {t:.0f} s of {a.duration * ts:.0f} s)", n))
        t += a.pit_every * ts
        n += 1
    run.ev.add(a.mode, "phase_start", f"{nm}, sitting {a.duration * ts:.0f} s, {len(cues)} IR cues")
    run.hold_for(a.duration * ts, cues=cues, label=a.mode, countdown=True)
    run.ev.add(a.mode, "phase_end", "")


def sweep_mode(run, label):
    """M2 / M3: one joint at a time, forward and back at constant speed, for every kept speed. The others hold."""
    a, r = run.a, run.r
    run.phase = f"{label}_start"
    run.go_q(MEASURE_Q, M1_FRAC, label="to the sweep start pose (MEASURE_Q: every joint's excursion stays inside the workspace there)")
    q0 = run.qcur.copy()
    dt = 1.0 / a.rate
    for j0 in a.joints:
        j = j0 - 1
        run.phase = f"{label}_j{j0}"
        rows = plan_speeds(a.speeds, a.travel, a.ramp_accel, run.d_j[j], a.max_torque)
        kept = [p for p in rows if p[2]]
        dropped = [p[0] for p in rows if not p[2]]
        print(f"\n=== {label} joint {j0}: K_j {run.k_j[j]:g}, D_j {run.d_j[j]:g}; speeds kept {[p[0] for p in kept]}"
              + (f", DROPPED {dropped} (damper torque passes the cap)" if dropped else ""), flush=True)
        run.ev.add(run.phase, "joint_plan", f"K_j={run.k_j[j]:g} D_j={run.d_j[j]:g} kept={[p[0] for p in kept]} dropped={dropped}")
        if not kept:
            continue
        lo, hi = C.HEAT_GUARD["joint_lower"][j] + 0.15, C.HEAT_GUARD["joint_upper"][j] - 0.15
        side = 1 if (hi - q0[j]) >= (q0[j] - lo) else -1
        if not lo <= q0[j] + side * a.travel <= hi:
            print(f"  joint {j0} at {q0[j]:+.3f} rad has no room for {a.travel} rad (allowed {lo:.2f}..{hi:.2f}): skipped", flush=True)
            run.ev.add(run.phase, "joint_skipped", "no room")
            continue
        try:
            for v, _, _, _ in kept:
                _, t_ramp, dist = ramp_law(v, a.travel, a.ramp_accel)
                for cyc in range(a.cycles):
                    for sgn in (+1, -1):                               # +1: away from q0 on `side`, -1: back
                        start = q0[j] if sgn == +1 else q0[j] + side * a.travel
                        direction = side * sgn
                        n_pre, n_ramp = int(JR.PRE_S * a.rate), int(round(t_ramp * a.rate))
                        run.ev.add(run.phase, "rest_start", f"v={v} dir={direction:+d} cycle={cyc + 1}")
                        t0 = time.perf_counter()
                        for k in range(1, n_pre + n_ramp + 1):
                            ramp = k > n_pre
                            if k == n_pre + 1:
                                run.ev.add(run.phase, "ramp_start", f"v={v} dir={direction:+d} cycle={cyc + 1}")
                            qt = q0.copy()
                            qt[j] = start + (direction * dist((k - n_pre) * dt) if ramp else 0.0)
                            run.qcur = qt
                            run._jtick(qt)
                            L._sleep_until(t0 + k * dt)
                            lag = abs(qt[j] - float(r.joint_values[j]))
                            if run.k_j[j] * lag > 1.15 * a.max_torque:
                                raise JR.TorqueCap(f"K_j x lag = {run.k_j[j] * lag:.2f} N m passed {a.max_torque} at speed {v}, direction {direction:+d}")
                        run.ev.add(run.phase, "ramp_end", f"v={v} dir={direction:+d} cycle={cyc + 1}")
                print(f"  v {v:5.2f} rad/s done ({a.cycles} cycle(s))", flush=True)
        except JR.TorqueCap as exc:
            print(f"\n  STOPPED joint {j0}: {exc}. Back to the start pose, next joint.", flush=True)
            run.ev.add(run.phase, "torque_cap", str(exc))
            run.qcur = np.asarray(r.joint_values, dtype=float).copy()
            run.go_q(q0, 0.05, label=f"back to the start pose after the torque cap")
        else:
            run.qcur = q0.copy()
            run._jtick(run.qcur)
        run.ev.add(run.phase, "joint_end", "")


def joint_loop_phase(run, name, pts, frac, duration, first_round, round_s, ir_first):
    """The joint loop through `pts` for `duration` nominal seconds, the busiest joint of each leg at `frac` of its speed limit; pit-stops at
    first_round, +round_s, ... (the pit-stop is a joint move to MEASURE_Q). first_round = inf: no pit-stops."""
    run.phase = name
    run.jfrac = frac
    t0 = time.perf_counter()
    due, n_ir, idx, legs = first_round, ir_first, 0, 0
    run.ev.add(name, "phase_start", f"joint loop of {len(pts)} set points at {100 * frac:.0f} % of the joint speed limits, {duration:.0f} s"
                                    + (f", pit-stops at {due:.0f}+k*{round_s:.0f} s" if due <= duration else ", no pit-stops"))
    print(f"\n=== {name}: joint loop ({len(pts)} set points) at {100 * frac:.0f} % of the joint speed limits for {duration:.0f} s"
          + (f" (pit-stop first at {due:.0f} s, then every {round_s:.0f} s)" if due <= duration else ""), flush=True)
    while True:
        nm, q = pts[idx % len(pts)]
        nxt = JLeg(run.qcur, q, frac)
        nom = run.nominal(t0)
        if due <= duration and nom + nxt.duration >= due:
            run.pitstop(n_ir, f"{name}, nominal {nom:.0f} s of {duration:.0f} s")
            n_ir += 1
            due += round_s
            continue
        if nom >= duration:
            break
        run.go_q(q, frac, label=f"{name} {nm}")
        legs += 1
        idx += 1
    run.ev.add(name, "phase_end", f"{legs} legs, {run.pitstops} pit-stops so far")
    return n_ir


# ----------------------------------------------------------------------------
# Plan (dry run)
# ----------------------------------------------------------------------------
def gains_for(a):
    """(stiffness, damping) the mode will run with: the mode's default unless --stiffness / --damping; None = the controller's own."""
    ks0, ds0 = GAINS.get(a.mode, (None, None))
    return (a.stiffness if a.stiffness is not None else ks0), (a.damping if a.damping is not None else ds0)


def mode_legs(a):
    """[(name, q0, q1, frac)]: every straight joint-space move of the mode's motion between set points (the sweeps' excursions are listed
    with frac None: their speed is the sweep speed). The arm starts from the ready pose (homing)."""
    legs = []
    if a.mode == "M1":
        seq = [("ready", C.READY_Q)] + M1_POSES
        for (_, q0), (n1, q1) in zip(seq[:-1], seq[1:]):
            legs.append((f"to {n1}", q0, q1, M1_FRAC))
    elif a.mode in ("M2", "M3"):
        legs.append(("to the sweep start pose", C.READY_Q, MEASURE_Q, M1_FRAC))
        for j0 in a.joints:
            j = j0 - 1
            lo, hi = C.HEAT_GUARD["joint_lower"][j] + 0.15, C.HEAT_GUARD["joint_upper"][j] - 0.15
            q0 = MEASURE_Q.copy()
            side = 1 if (hi - q0[j]) >= (q0[j] - lo) else -1
            q1 = q0.copy()
            q1[j] += side * a.travel
            legs.append((f"sweep j{j0}", q0, q1, None))
    elif a.mode in UNLOCKED:
        legs.append((f"to {a.mode} pose", C.READY_Q, UNLOCKED[a.mode][1], M1_FRAC))
    else:
        pts = scaled_loop(1.0 if a.mode == "M4" else a.delta_scale)
        legs.append(("to " + pts[0][0], C.READY_Q, pts[0][1], a.joint_speed_fraction))
        seq = pts + [pts[0]]
        for (n0, q0), (n1, q1) in zip(seq[:-1], seq[1:]):
            legs.append((f"{n0} to {n1}", q0, q1, a.joint_speed_fraction))
        if a.mode in TWIN_SCALE:
            for k, (nm, q) in enumerate(pts):
                legs.append((f"{nm} to POSE_MEASURE", q, MEASURE_Q, a.joint_speed_fraction))
                legs.append((f"POSE_MEASURE to {pts[(k + 1) % len(pts)][0]}", MEASURE_Q, pts[(k + 1) % len(pts)][1], a.joint_speed_fraction))
    return legs


def describe(a):
    print(f"\nMODE {a.mode}")
    ts = a.time_scale
    if a.mode == "M1":
        print(f"  {len(M1_POSES)} holds of {a.settle_s * ts:.0f} s settling + {a.hold_s * ts:.0f} s logged, moves at {100 * M1_FRAC:.0f} % of the joint limits: "
              + ", ".join(n for n, _ in M1_POSES))
    elif a.mode in ("M2", "M3"):
        ks, ds = gains_for(a)
        print(f"  joints {a.joints}, speeds {a.speeds} rad/s, travel {a.travel} rad, {a.cycles} cycle(s) of forward + back per speed, rest {JR.PRE_S:.0f} s before each ramp")
        print(f"  gains: nullspace.stiffness {'(controller)' if ks is None else ks}, nullspace.damping {'(controller)' if ds is None else ds}; "
              f"torque cap {a.max_torque} N m (damper torque D_j v + {JR.F_MARGIN} N m margin must stay under it)")
    elif a.mode in UNLOCKED:
        print(f"  {UNLOCKED[a.mode][0]}: the arm sits at the pose with the brakes open (no motion) for {a.duration * ts:.0f} s, IR cue at {a.pit_first * ts:.0f} s then every "
              f"{a.pit_every * ts:.0f} s ({a.pit_stop}: {'type the 7 temperatures any time until the next cue' if a.pit_stop == 'enter' and not a.no_temps else 'cues only, no temperatures asked'})")
    else:
        print(f"  joint loop of {len(JLOOP)} set points, delta q x {1.0 if a.mode == 'M4' else a.delta_scale:g} about the loop centre, joint speed fraction "
              f"{a.joint_speed_fraction:g}, {a.duration * ts:.0f} s"
              + (f", pit-stop at {a.pit_first * ts:.0f} s then every {a.pit_every * ts:.0f} s ({a.pit_stop})" if a.mode in TWIN_SCALE else ", no pit-stops"))
    print(f"  start: {'from where the arm is (--no-home)' if a.no_home else 'homes first (joint move to the ready pose, skipped if already there)'}")


def sweep_plan_table(a, problems):
    ks_s, ds_s = gains_for(a)
    ks = (ks_s if ks_s is not None else DEFAULT_STIFFNESS) * WEIGHTS
    ds = (ds_s if ds_s is not None else DEFAULT_DAMPING) * WEIGHTS
    total = 0.0
    print(f"\nSWEEPS (K_j = stiffness x weight, D_j = damping x weight; a speed is dropped when D_j x v + {JR.F_MARGIN} N m passes {a.max_torque} N m)")
    print(f"  {'joint':>5} {'K_j':>7} {'D_j':>6}  " + "  ".join(f"{v:>6.2f}" for v in a.speeds) + "   [s per speed: forward + back, all cycles]")
    for j0 in a.joints:
        j = j0 - 1
        rows = plan_speeds(a.speeds, a.travel, a.ramp_accel, ds[j], a.max_torque)
        cells = []
        for v, t, kept, _ in rows:
            cells.append(f"{2 * a.cycles * (JR.PRE_S + t):6.0f}" if kept else "  drop")
            total += 2 * a.cycles * (JR.PRE_S + t) if kept else 0
        print(f"  {j0:5d} {ks[j]:7.1f} {ds[j]:6.1f}  " + "  ".join(cells))
        if a.max_torque / ks[j] > JOINT_LEAD_MAX:
            problems.append(f"sweep j{j0}: the torque cap {a.max_torque} N m allows a lag of {a.max_torque / ks[j]:.2f} rad > the lead guard {JOINT_LEAD_MAX}: raise the stiffness or lower --max-torque")
    top = max(a.speeds)
    d_ok = (a.max_torque - JR.F_MARGIN) / top          # largest D_j [N m s/rad] that keeps the top speed
    print(f"  about {total / 60:.1f} min of sweeping. To keep {top:g} rad/s the joint damping D_j must be at most {d_ok:.2f} N m s/rad: nullspace.damping at most "
          f"{d_ok / WEIGHTS[0]:.3f} (j1 to j4), {d_ok / WEIGHTS[4]:.3f} (j5), {d_ok / WEIGHTS[5]:.3f} (j6), {d_ok / WEIGHTS[6]:.3f} (j7)")
    if all(plan_speeds(a.speeds, a.travel, a.ramp_accel, ds[j0 - 1], a.max_torque)[i][2] is False for j0 in a.joints for i in range(len(a.speeds))):
        problems.append("every speed is dropped for every joint: lower --damping")


def table_of_legs(a):
    """Every straight joint move of the mode with its planned time and the joints' peak speed and acceleration; refuses a plan outside the limits."""
    problems, jrows = [], []
    legs = mode_legs(a)
    g = C.HEAT_GUARD
    for name, q0, q1, frac in legs:
        for q in (q0, q1):
            m_ = np.minimum(q - g["joint_lower"], g["joint_upper"] - q)
            if np.any(m_ < g["range_margin"] + 0.1):
                problems.append(f"{name}: a joint within {g['range_margin'] + 0.1:.2f} rad of its range")
                break
        if frac is None:
            continue
        leg = JLeg(q0, q1, frac)
        jrows.append((name, leg))
        if np.any(leg.peak_frac > g["speed_fraction"]):
            problems.append(f"{name}: joint speed above the guard")
    if a.mode in ("M2", "M3"):
        sweep_plan_table(a, problems)
        for name, q0, q1, _ in legs:
            m_ = np.minimum(q1 - g["joint_lower"], g["joint_upper"] - q1)
            if np.any(m_ < 0.15):
                problems.append(f"{name}: the excursion ends within 0.15 rad of a joint range")
    if jrows:
        print("\nJOINT MOVES (joint_impedance_controller; every joint starts and stops together; % = of that joint's speed limit, the guard stops at "
              f"{100 * g['speed_fraction']:.0f} %)")
        print(f"  {'move':34s} {'takes':>6s}   peak speed j1..j7 [% of limit]           peak accel j1..j7 [rad/s^2]")
        for name, leg in jrows:
            print(f"  {name:34s} {leg.duration:5.1f}s   " + " ".join(f"{100 * v:3.0f}" for v in leg.peak_frac) + "      " + " ".join(f"{v:4.1f}" for v in leg.acc))
    return problems


def check_reach(a):
    """Forward kinematics (Pinocchio, inside the image) along every straight joint-space leg: the TCP against the workspace."""
    try:
        import pinocchio as pin
    except ImportError:
        print("\n(--check-reach needs Pinocchio: run it inside the image, './fr3 run fake 19 ... --dry-run --check-reach')")
        return []
    urdf = os.environ.get("FR3_URDF", "/home/ros/data/urdf/fr3.urdf")
    if not os.path.exists(urdf):
        print(f"\n(--check-reach: {urdf} missing: run ./fr3 urdf first)")
        return []
    model = pin.buildModelFromUrdf(urdf)
    model = pin.buildReducedModel(model, [model.getJointId(n) for n in model.names if n.startswith("fr3_finger")], np.zeros(model.nq))
    data = model.createData()
    fid = model.getFrameId("fr3_hand_tcp")
    problems = []
    print("\nCAN THE ARM DO IT? (forward kinematics along every straight joint-space move: the hand against the workspace)")
    bad, rmin, rmax, azmax, zmin, zmax = 0, 9.0, 0.0, 0.0, 9.0, 0.0
    for name, q0, q1, _ in mode_legs(a):
        for u in np.linspace(0, 1, 101):
            pin.framesForwardKinematics(model, data, q0 + u * (q1 - q0))
            p = data.oMf[fid].translation
            rr, az = float(np.hypot(p[0], p[1])), float(abs(np.degrees(np.arctan2(p[1], p[0]))))
            rmin, rmax, azmax, zmin, zmax = min(rmin, rr), max(rmax, rr), max(azmax, az), min(zmin, p[2]), max(zmax, p[2])
            if C.workspace_violation(p):
                bad += 1
    print(f"  TCP along all moves: radius {rmin:.3f}..{rmax:.3f} m, azimuth within +-{azmax:.0f} deg, z {zmin:.3f}..{zmax:.3f} m: "
          + (f"OUTSIDE the workspace at {bad} sample(s)" if bad else "inside the workspace"))
    if bad:
        problems.append(f"the TCP leaves the workspace at {bad} sample(s)")
    if a.mode in TWIN_SCALE:
        pin.framesForwardKinematics(model, data, MEASURE_Q)
        dm = float(np.linalg.norm(data.oMf[fid].translation - np.array(POSE_MEASURE_POS)))
        print(f"  MEASURE_Q gives POSE_MEASURE within {dm * 1000:.1f} mm")
        if dm > 0.005:
            problems.append(f"MEASURE_Q is {dm * 1000:.0f} mm from POSE_MEASURE in this URDF")
    return problems


# ----------------------------------------------------------------------------
def home_first(r, ev, speed):
    """Go to the READY joint configuration (like 08_home.py: joint trajectory, slow), then the joint impedance controller takes over."""
    q = np.asarray(r.joint_values, dtype=float)
    err = float(np.abs(C.READY_Q - q).max())
    if err < 0.05:
        print(f"[heat] already at the ready pose (largest joint difference {np.degrees(err):.1f} deg): no homing needed")
        ev.add("start", "home_skipped", f"largest joint difference {np.degrees(err):.1f} deg")
        return
    T = max(5.0, err / speed)
    print(f"[heat] HOMING first: largest joint move {np.degrees(err):.0f} deg, {T:.0f} s, then the test starts. Workspace clear, user stop in hand. (--no-home skips this)", flush=True)
    ev.add("start", "home_start", f"largest joint move {np.degrees(err):.0f} deg, {T:.0f} s")
    L.ensure_controller(r, "joint_trajectory_controller")
    try:
        L.send_trajectory(r, C.READY_Q, T)       # through the safety gate (whole path checked first)
    except KeyboardInterrupt:
        print("\n[heat] interrupted: the trajectory was cancelled, the arm stops here.")
        raise
    L.hold(r)
    ev.add("start", "home_end", f"q {np.round(np.asarray(r.joint_values, dtype=float), 3).tolist()}")
    print("[heat] home reached", flush=True)


def set_joint_gains(r, stiffness, damping):
    """Set nullspace.stiffness / nullspace.damping of the joint impedance controller (None = leave it), through the same parameter client that reads them
    (the `ros2 param set` command line failed with 'Node not found' on a stack with its own domain, 2026-12-03)."""
    params = [(f"nullspace.{name}", float(val)) for name, val in (("stiffness", stiffness), ("damping", damping)) if val is not None]
    if params:
        try:
            r.joint_controller_parameters_client.set_parameters(params)
        except Exception as exc:  # noqa: BLE001
            raise SystemExit(f"could not set {[n for n, _ in params]}: {exc}") from None
    print(f"[heat] joint gains set: nullspace.stiffness {stiffness if stiffness is not None else '(unchanged)'}, nullspace.damping {damping if damping is not None else '(unchanged)'}")


def read_joint_gains(r):
    """(stiffness, damping, weights) of the joint impedance controller as far as they can be read, else the controllers_real.yaml defaults."""
    names = ["nullspace.stiffness", "nullspace.damping"] + [f"nullspace.weights.{n}.value" for n in C.JOINT_NAMES]
    try:
        v = r.joint_controller_parameters_client.get_parameters(names)
    except Exception as exc:  # noqa: BLE001
        print(f"(could not read the joint gains: {exc}; using the file defaults)")
        v = [None] * len(names)
    st = float(v[0]) if v[0] is not None else DEFAULT_STIFFNESS
    dm = float(v[1]) if v[1] is not None else DEFAULT_DAMPING
    w = np.array([float(x) if x is not None else d for x, d in zip(v[2:], WEIGHTS)])
    return st, dm, w


def build_parser():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mode", choices=MODES, required=True, help="M1 holds, M2 stiff sweeps, M3 low-gain sweeps, M4 the joint loop, unlocked-low / unlocked-high the arm just sitting (low / high torque pose), twin_low / twin_med / twin_high the joint loop with a small / medium / full delta q")
    ap.add_argument("--hold-s", type=float, default=10.0, help="M1: seconds of each hold")
    ap.add_argument("--settle-s", type=float, default=3.0, help="M1: seconds of settling before each logged hold")
    ap.add_argument("--speeds", nargs="+", type=float, default=[0.05, 0.10, 0.20, 0.40], help="M2 / M3: joint speeds [rad/s], each 0 < v <= 0.6")
    ap.add_argument("--joints", nargs="+", type=int, default=list(range(1, 8)), help="M2 / M3: joints to sweep (default 1 to 7)")
    ap.add_argument("--travel", type=float, default=0.5, help="M2 / M3: rad moved at each speed, forward and back (0.1 to 0.8)")
    ap.add_argument("--ramp-accel", type=float, default=0.5, help="M2 / M3: acceleration of the target at the start of each ramp [rad/s^2] (a gentle start keeps the spring-damper torque under the cap at 0.40 rad/s)")
    ap.add_argument("--cycles", type=int, default=2, help="M2 / M3: forward + back cycles per speed")
    ap.add_argument("--max-torque", type=float, default=3.5, help="M2 / M3: drop a speed / stop a joint when the spring-damper torque would pass this [N m] (the controller clips at 5; at most 4.5)")
    ap.add_argument("--rate", type=float, default=100.0, help="M2 / M3: target update rate [Hz]")
    ap.add_argument("--stiffness", type=float, default=None, help="M2 / M3: nullspace.stiffness to set (M2 keeps the controller's, M3 uses 2.0); restored at the end")
    ap.add_argument("--damping", type=float, default=None, help="M2 / M3: nullspace.damping to set (M2 0.1, M3 0.05); restored at the end")
    ap.add_argument("--delta-scale", type=float, default=None, help="twin_*: delta q about the loop centre as a fraction of the full loop (twin_low 0.25, twin_med 0.5, twin_high 1.0)")
    ap.add_argument("--duration", type=float, default=None, help="M4 / twin_* / unlocked-*: seconds of the joint loop or of the sitting (M4 120, unlocked-* 600, twin_* 900)")
    ap.add_argument("--joint-speed-fraction", type=float, default=0.20, help="M4 / twin_*: the busiest joint of each leg peaks at this fraction of its speed limit")
    ap.add_argument("--pit-first", type=float, default=120.0, help="twin_* / unlocked-*: seconds until the first pit-stop / IR cue")
    ap.add_argument("--pit-every", type=float, default=180.0, help="twin_* / unlocked-*: seconds between pit-stops / IR cues")
    ap.add_argument("--pit-stop", choices=["enter", "auto"], default="enter", help="twin_*: enter (default): wait for Enter after --pause-s; auto: exactly --pause-s")
    ap.add_argument("--pause-s", type=float, default=15.0, help="twin_*: seconds held at POSE_MEASURE before Enter counts / the automatic pause")
    ap.add_argument("--no-temps", action="store_true", help="twin_* / unlocked-*, enter mode: do not ask for the 7 joint temperatures at the pit-stops")
    ap.add_argument("--no-home", action="store_true", help="do not go to the ready pose first: start from where the arm is (default: home first, like 08_home.py)")
    ap.add_argument("--home-speed", type=float, default=0.2, help="largest joint speed of the homing move [rad/s] (minimum 5 s)")
    ap.add_argument("--time-scale", type=float, default=1.0, help="multiply the hold, duration and pit-stop times: 0.05 = a 20 times faster rehearsal. Speeds are not scaled")
    ap.add_argument("--guard-speed-fraction", type=float, default=None, help="fraction of the joint speed limits at which the guard aborts (default from lab_config.HEAT_GUARD, 0.70)")
    ap.add_argument("--guard-lead-rad", type=float, default=None, help="the lead guard: abort when a joint is further than this from its streamed target [rad] (default 0.20; the gate clips at 0.25). Lower it to test the guard")
    ap.add_argument("--no-guard", action="store_true", help="do not abort on the guards (they are still measured and printed): sim only")
    ap.add_argument("--payload-kg", type=float, default=None, help="the weight in the gripper: only recorded. Set it in Desk too")
    ap.add_argument("--name", default="heat", help="name of the output files (events and temperatures)")
    ap.add_argument("--no-events", action="store_true", help="do not write the events file")
    ap.add_argument("--dry-run", action="store_true", help="print the plan, no robot, no ROS")
    ap.add_argument("--check-reach", action="store_true", help="with --dry-run, inside the image: forward kinematics along the moves")
    L.add_common_args(ap)
    return ap


def check_args(a):
    if a.home_speed <= 0 or a.home_speed > 0.5:
        raise SystemExit("--home-speed must be in (0, 0.5] rad/s")
    if a.time_scale <= 0:
        raise SystemExit("--time-scale must be > 0")
    if a.pause_s < 0:
        raise SystemExit("--pause-s must be >= 0")
    if not 0 < a.joint_speed_fraction <= 0.5:
        raise SystemExit("--joint-speed-fraction must be in (0, 0.5] (the guard stops at 0.70)")
    if not a.speeds or min(a.speeds) <= 0 or max(a.speeds) > 0.6:
        raise SystemExit("--speeds: every value must be in (0, 0.6] rad/s")
    if any(j not in range(1, 8) for j in a.joints):
        raise SystemExit("--joints: values 1 to 7")
    if not 0.1 <= a.travel <= 0.8:
        raise SystemExit("--travel must be in [0.1, 0.8] rad")
    if not 0.05 <= a.ramp_accel <= 3.0:
        raise SystemExit("--ramp-accel must be in [0.05, 3] rad/s^2")
    if a.cycles < 1:
        raise SystemExit("--cycles must be >= 1")
    if not 0 < a.max_torque <= 4.5:
        raise SystemExit("--max-torque must be in (0, 4.5] N m")
    if not 10 <= a.rate <= 200:
        raise SystemExit("--rate must be in [10, 200] Hz")
    if a.stiffness is not None and not 0 < a.stiffness <= 20:
        raise SystemExit("--stiffness must be in (0, 20]")
    if a.damping is not None and not 0 < a.damping <= 2:
        raise SystemExit("--damping must be in (0, 2]")
    if a.delta_scale is None:
        a.delta_scale = TWIN_SCALE.get(a.mode, 1.0)
    if not 0 < a.delta_scale <= 1.0:
        raise SystemExit("--delta-scale must be in (0, 1]")
    if a.duration is None:
        a.duration = 120.0 if a.mode == "M4" else 600.0 if a.mode in UNLOCKED else 900.0
    if a.duration <= 0:
        raise SystemExit("--duration must be > 0")
    if a.hold_s <= 0 or a.settle_s < 0:
        raise SystemExit("--hold-s must be > 0 and --settle-s >= 0")
    if a.payload_kg is not None:
        C.HEAT_GUARD["payload_kg"] = a.payload_kg
    if a.guard_lead_rad is not None:
        if not 0.02 <= a.guard_lead_rad <= 0.25:
            raise SystemExit("--guard-lead-rad must be in [0.02, 0.25] (the safety gate clips a joint target at 0.25 rad from the joint)")
        global JOINT_LEAD_MAX
        JOINT_LEAD_MAX = a.guard_lead_rad
    if a.guard_speed_fraction is not None:
        if not 0 < a.guard_speed_fraction <= 1:
            raise SystemExit("--guard-speed-fraction must be in (0, 1]")
        C.HEAT_GUARD["speed_fraction"] = a.guard_speed_fraction


def main():
    a = build_parser().parse_args()
    check_args(a)
    g = C.HEAT_GUARD
    print(f"[heat] SAFETY STOP: the script stops and holds the arm where it is if a joint turns faster than {g['speed_fraction'] * 100:.0f} % of its limit "
          f"({', '.join(f'j{k + 1} {v:.2f}' for k, v in enumerate(g['speed_fraction'] * g['joint_speed_limit']))} rad/s), if a joint gets within {g['range_margin']} rad of its end, "
          f"or if a joint lags more than {JOINT_LEAD_MAX} rad behind its target{'  (SWITCHED OFF: --no-guard)' if a.no_guard else ''}.")
    print(f"[heat] payload: {str(g['payload_kg']) + ' kg' if g['payload_kg'] is not None else 'not given (--payload-kg only writes it down)'}; the real weight must be set in Desk, the script cannot")
    describe(a)
    problems = table_of_legs(a)
    if a.check_reach:
        problems += check_reach(a)
    for p in problems:
        print("  !!", p)
    if a.dry_run:
        print("\ndry run done: nothing was sent to a robot." + ("  PROBLEMS FOUND (see !!)" if problems else "  No problems found."))
        sys.exit(1 if problems else 0)
    if problems:
        raise SystemExit("refusing to run: fix the !! lines above (lab_config.py HEAT_GUARD, or the arguments)")
    if a.log:
        print("[heat] WARNING: --log keeps every 100 Hz row in memory until the end; record with ./fr3 rec NAME SECONDS instead")
    print("[heat] start ./fr3 rec NAME SECONDS (plain 1 kHz) BEFORE this script, so the events file lines up with it (ROS clock)." if a.mode in ("M1", "M2", "M3", "M4")
          else "[heat] for the heat run record ./fr3 rec NAME SECONDS --period 1 --mean in another terminal.")

    guard = Guard(enabled=not a.no_guard)
    stopped, run, old_gains = None, None, None
    with L.session(a, "19_heat_cycle.py", controller=None) as (r, lg):
        ev = Events(r, a.name, dict(mode=a.mode, speeds=a.speeds if a.mode in ("M2", "M3") else "", time_scale=a.time_scale, pit_stop=a.pit_stop,
                                    payload_kg=g["payload_kg"], run_mode=C.MODE, argv=" ".join(sys.argv[1:])), enabled=not a.no_events)
        if ev.f is not None:
            print(f"[heat] events file: {ev.path}")
        try:
            if not a.no_home:
                home_first(r, ev, a.home_speed)
            run = Run(r, a, guard, ev)
            run.to_joint_mode()
            ev.add("start", "run_start", f"mode {a.mode} q {np.round(run.qcur, 3).tolist()}")
            if a.mode in ("M2", "M3"):
                ks, ds = gains_for(a)
                old_gains = read_joint_gains(r)
                print(f"[heat] gains before: nullspace.stiffness {old_gains[0]:g}, damping {old_gains[1]:g}, weights {old_gains[2].tolist()}")
                if not L.FAKE:
                    set_joint_gains(r, ks, ds)
                st = ks if ks is not None else old_gains[0]
                dm = ds if ds is not None else old_gains[1]
                run.k_j, run.d_j = st * old_gains[2], dm * old_gains[2]
                ev.add("start", "gains", f"stiffness {st:g} damping {dm:g} K_j {np.round(run.k_j, 1).tolist()} D_j {np.round(run.d_j, 1).tolist()}")
            print("\nstart conditions: workspace clear, user stop in hand. Ctrl+C holds the arm.\n", flush=True)
            if a.mode == "M1":
                hold_mode(run)
            elif a.mode in ("M2", "M3"):
                sweep_mode(run, a.mode)
            elif a.mode in UNLOCKED:
                unlocked_mode(run)
                print("\nSITTING DONE. The arm holds where it is. Take the last IR reading, then stop the controller (Ctrl+C the stack) and LOCK the brakes in Desk "
                      "for the cool-down readings (scripts/log_ir_locked.py logs them).", flush=True)
            elif a.mode == "M4":
                joint_loop_phase(run, "M4", scaled_loop(1.0), a.joint_speed_fraction, a.duration * a.time_scale, float("inf"), 0.0, 1)
            else:
                joint_loop_phase(run, a.mode, scaled_loop(a.delta_scale), a.joint_speed_fraction, a.duration * a.time_scale,
                                 a.pit_first * a.time_scale, a.pit_every * a.time_scale, 1)
                run.phase = "end"
                run.go_q(MEASURE_Q, run.jfrac, label="final move to POSE_MEASURE (joint move)")
                print("\nRUN FINISHED. The arm holds at POSE_MEASURE. Now: take the last IR reading, stop the controller (Ctrl+C the stack) and LOCK the brakes in Desk "
                      "for the cool-down readings (scripts/log_ir_locked.py logs them; the script cannot lock brakes).", flush=True)
            ev.add("end", "mode_end", a.mode)
        except StopRequested as exc:
            stopped = f"stopped at a pit-stop ({exc}); the arm keeps holding"
            print(f"\n[heat] {stopped}")
        except GuardTrip as exc:
            ev.add(run.phase if run is not None else "start", "GUARD_TRIP", str(exc))
            print(f"\n[heat] GUARD TRIPPED: {exc}\n[heat] holding where the arm is.")
            raise
        finally:
            if old_gains is not None and not L.FAKE:
                try:
                    set_joint_gains(r, old_gains[0], old_gains[1])
                except SystemExit as exc:
                    print(f"[heat] !! could not restore the joint gains ({exc}): set nullspace.stiffness {old_gains[0]:g} and nullspace.damping {old_gains[1]:g} by hand")
            print(f"\n[heat] {guard.summary()}")
            ev.add("end", "summary", guard.summary())
            if ev.temps_path is not None:
                print(f"[heat] temperatures: {len(run.readings) if run is not None else 0} reading(s) in {ev.temps_path}")
            ev.close()
    if stopped:
        sys.exit(0)


if __name__ == "__main__":
    try:
        main()
    except GuardTrip:
        sys.exit(2)
