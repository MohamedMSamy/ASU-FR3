#!/usr/bin/env python3
"""19_heat_cycle.py  --  drive the arm hard on a schedule, with pit-stops for temperature readings (data for the thermal digital twin).

Two ways to use it:

  --protocol run1 | run2     the digital twin team's two thermal scenarios (FR3_Thermal_Lab_Scenarios.docx):
        run1  calibration: hold at a low-torque pose (9 min), hold at a high-torque pose with the wrist tilted (11 min), the 4-corner loop at
              0.16 m/s (15 min) and at 0.26 m/s (15 min), with a pit-stop at POSE_MEASURE for the IR readings on the same minutes as their sheet.
        run2  validation: the 3-waypoint pick-and-insert triangle at 0.20 m/s for 24 min, pit-stop every 3 min.
        The phases where the brakes are LOCKED (cold baseline before, cool-down after) are not done by this script: it cannot lock brakes
        (that is Desk, with the stack stopped). It prints what to do at the end.
  --pattern NAME             ad-hoc: xy_circle, xy_fig8, xz_circle, yz_fig8, twin_A (the 4-corner loop with wrist tilt) or mix (all of them in turn).
        WIDER and harder: xy_ellipse_wide, xy_fig8_wide, xz_ellipse_tall, yz_fig8_wide or mix_wide (they use the full y width and z height of the box);
        FASTER: --profile heat_hard (cap 0.45 m/s, 1.2 m/s^2) with --lin-speed / --accel / --guard-lead-mm.
        Each segment lasts a random time in [--seg-min, --seg-max] seconds (default 120 to 180), then a pit-stop.

HOMING. By default the script first sends the arm to the ready pose (joint trajectory like 08_home.py, --home-speed, skipped when already there; --no-home skips it).

PIT-STOPS. The arm goes to POSE_MEASURE (0.42, 0, 0.32 m, hand down), holds, and
        --pit-stop enter   (default) holds at least --pause-s (15 s), then waits for YOU: Enter = continue, q + Enter = stop (arm keeps holding).
                           The IR readings are never rushed; the schedule then slides by the extra time (it is logged).
        --pit-stop auto    holds exactly --pause-s seconds and carries on by itself (the twin team's fixed 3-minute grid).
  Enter mode needs the terminal (a closed stdin counts as q). Ctrl+C at any moment stops and holds the arm where it is.
  TEMPERATURES (enter mode, --no-temps turns it off): at every reading type the 7 joint temperatures j1..j7 [C] and Enter ('-' = not read, Enter alone = skip);
  stored in data/logs/<name>_<mode>_<time>_temps.csv and in the events file. In run 1's hold phases the question is open until the next cue.

WITH --events it also writes data/logs/<name>_<mode>_<time>_events.csv (wall clock, ROS clock, protocol seconds, phase, event, detail): every phase, leg,
IR cue and pit-stop with its start and end. Use the ROS-clock column against the `stamp` column of `./fr3 rec` to line the temperatures up with the data.
Record the long run with rec, not --log (the logger keeps every row in memory):   ./fr3 rec real heat1 4500 --period 1 --mean

SAFETY. The script uses the "heat" limits profile (lab_config.py LIMITS["heat"], the box of the real arm, 0.25 m/s, cap 0.30, 0.8 m/s^2); the
"real" limits of every other script are untouched. Guards (lab_config.py HEAT_GUARD, printed at the start): abort and hold when a joint speed exceeds
70 % of its limit, a joint comes within 0.10 rad of its range, or the hand is more than 0.08 m behind the streamed target. EVERY number there must be
checked against Desk before the first real run. The payload must be set in Desk (the script cannot do it); --payload-kg only records it.

  ./fr3 run fake 19_heat_cycle.py --protocol run1 --dry-run --check-reach      # the whole schedule, leg times, accelerations, reach and joint speeds, no robot
  ./fr3 run 19_heat_cycle.py --protocol run1 --time-scale 0.05 --pit-stop auto  # the sim, 20 times faster schedule (logic test)
  ./fr3 run real 19_heat_cycle.py --protocol run1 --payload-kg 1.2
  ./fr3 run 19_heat_cycle.py --pattern mix --segments 2 --seg-min 15 --seg-max 20
"""
import argparse
import csv
import datetime
import os
import random
import select
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

import lab_config as C

# the heat profile is chosen BEFORE lab_common builds the argument defaults (they read C.LIM)
try:
    if "--profile" in sys.argv:
        _i = sys.argv.index("--profile")
        C.use_profile(sys.argv[_i + 1] if _i + 1 < len(sys.argv) else "heat")
    else:
        C.use_profile("heat")
except KeyError as _exc:
    sys.exit(f"--profile: {_exc.args[0]}")

import lab_common as L  # noqa: E402
from lab_geometry import TrapezoidProfile, make_path  # noqa: E402

POSE_MEASURE = dict(pos=(0.42, 0.00, 0.32), roll=0.0, pitch=0.0, yaw=0.0)


class GuardTrip(Exception):
    """A guard limit was exceeded: the arm is held where it is."""


class StopRequested(Exception):
    """The operator typed q at a pit-stop."""


# ----------------------------------------------------------------------------
# Poses and legs
# ----------------------------------------------------------------------------
def rel_pose(pos, roll=0.0, pitch=0.0, yaw=0.0) -> "L.Pose":
    """TCP pose: `pos` and the hand tilted roll/pitch/yaw degrees RELATIVE TO STRAIGHT DOWN, about the BASE axes (extrinsic x-y-z).
    The same convention as the roll, pitch, yaw columns of `./fr3 rec`: 0, 0, 0 is the hand pointing down."""
    return L.Pose(np.asarray(pos, dtype=float), Rotation.from_euler("xyz", [roll, pitch, yaw], degrees=True) * C.DOWN)


class Wp:
    def __init__(self, name, pos, roll=0.0, pitch=0.0, yaw=0.0, dwell=0.0):
        self.name, self.pos, self.roll, self.pitch, self.yaw, self.dwell = name, tuple(pos), roll, pitch, yaw, dwell

    def pose(self):
        return rel_pose(self.pos, self.roll, self.pitch, self.yaw)

    def tilt_deg(self):
        return L.down_angle_deg(self.pose().orientation)


# the twin team's waypoints (FR3_Thermal_Lab_Scenarios.docx, tables 1.1 and 2.1)
LOOP4 = [Wp("WP1 front-left-low", (0.50, +0.30, 0.18), +25, +15),
         Wp("WP2 back-left-high", (0.34, +0.25, 0.48), -25, -15),
         Wp("WP3 front-right-low", (0.50, -0.30, 0.18), +25, -15),
         Wp("WP4 back-right-high", (0.34, -0.25, 0.48), -25, +15)]
TRIANGLE = [Wp("VP1 pick bin", (0.38, -0.28, 0.16), -30, 0, dwell=1.0),
            Wp("VP2 high transit", (0.44, 0.00, 0.45), 0, 0),
            Wp("VP3 insertion", (0.50, +0.22, 0.16), +30, +20, dwell=4.0)]
MEASURE = Wp("POSE_MEASURE", **{"pos": POSE_MEASURE["pos"]})

# ad-hoc patterns: (shape, plane, centre, width, height)
SHAPES = {
    "xy_circle": ("circle", "xy", (0.42, 0.00, 0.38), 0.20, 0.20),
    "xy_fig8": ("figure8", "xy", (0.42, 0.00, 0.38), 0.24, 0.12),
    "xz_circle": ("circle", "xz", (0.44, 0.00, 0.38), 0.16, 0.16),     # kept away from the base and low: j4 (folded elbow, lower limit -3.04) came within 0.11 rad of its limit at (0.42, 0, 0.32) / 0.20 in the sim
    "yz_fig8": ("figure8", "yz", (0.42, 0.00, 0.38), 0.30, 0.15),
    # WIDE versions (use the whole width of the box in y and the height in z; x is only 0.24 m wide, so x stays at <= 0.22 m): longer legs at
    # the same speed, so longer strokes with harder reversals. Run --dry-run --check-reach first: the reach check warns about joint limits.
    "xy_ellipse_wide": ("ellipse", "xy", (0.42, 0.00, 0.38), 0.20, 0.70),
    "xy_fig8_wide": ("figure8", "xy", (0.42, 0.00, 0.38), 0.24, 0.60),
    "xz_ellipse_tall": ("ellipse", "xz", (0.44, 0.00, 0.36), 0.18, 0.36),
    "yz_fig8_wide": ("figure8", "yz", (0.42, 0.00, 0.36), 0.60, 0.30),
}
PATTERNS = list(SHAPES) + ["twin_A", "mix", "mix_wide"]
MIX = ["xy_circle", "xz_circle", "yz_fig8", "xy_fig8", "twin_A"]
MIX_WIDE = ["xy_ellipse_wide", "xz_ellipse_tall", "yz_fig8_wide", "xy_fig8_wide", "twin_A"]


def pattern_shapes(pattern):
    """The shape keys a --pattern value covers (twin_A is the waypoint loop, not a shape)."""
    if pattern == "mix":
        return [k for k in MIX if k in SHAPES]
    if pattern == "mix_wide":
        return [k for k in MIX_WIDE if k in SHAPES]
    return [pattern] if pattern in SHAPES else []


def shape_speed(key, v_req):
    """Speed for a shape: the requested one, lowered where the tightest curve would exceed max_accel (centripetal v^2 * curvature, 10 % margin)."""
    shape, plane, centre, w_, h_ = SHAPES[key]
    path = make_path(shape, plane, centre, w_, h_)
    kappa, _ = path.curvature_and_corners()
    v = min(v_req, float(np.sqrt(0.9 * C.LIM["max_accel"] / kappa))) if kappa > 0 else v_req
    return path, v, kappa


class Leg:
    """Straight line from pose p0 to pose p1 (position) with a slerp (orientation), at rest at both ends.

    Position follows a trapezoid (accelerate at `accel`, cruise at `v`, brake). If the rotation would be faster than `w` rad/s the leg is
    stretched in time; the peak orientation rate is ang * v_peak / length."""

    def __init__(self, p0, p1, v, accel, w):
        self.p0, self.p1 = p0, p1
        self.length = float(np.linalg.norm(p1.position - p0.position))
        self.ang = float((p0.orientation.inv() * p1.orientation).magnitude())
        if self.length > 1e-6:
            prof = TrapezoidProfile(self.length, v, accel)
            scale = max(1.0, self.ang * prof.v_max / (self.length * w)) if self.ang > 0 else 1.0
            self.prof, self.scale, self.v_peak = prof, scale, prof.v_max / scale
            self.duration = prof.duration * scale
            self.a_peak = accel / scale ** 2
        else:                                           # pure rotation: minimum-jerk time law, peak rate 1.875 x average
            self.prof, self.scale, self.v_peak, self.a_peak = None, 1.0, 0.0, 0.0
            self.duration = max(1.875 * self.ang / w, 0.3)
        self.w_peak = (self.ang * (self.v_peak / self.length) if self.length > 1e-6 else 1.875 * self.ang / self.duration)
        self._slerp = Slerp([0.0, 1.0], Rotation.concatenate([p0.orientation, p1.orientation])) if self.ang > 1e-9 else None

    def fraction(self, t):
        t = min(max(t, 0.0), self.duration)
        if self.prof is not None:
            return self.prof.dist(t / self.scale) / self.length
        return L._smooth(t / self.duration)

    def pose(self, t):
        s = self.fraction(t)
        rot = self._slerp([s])[0] if self._slerp is not None else self.p0.orientation
        return L.Pose((1 - s) * self.p0.position + s * self.p1.position, rot)


# ----------------------------------------------------------------------------
# Guards, events, pit-stops
# ----------------------------------------------------------------------------
class Guard:
    def __init__(self, enabled=True):
        self.g, self.enabled, self.bad = C.HEAT_GUARD, enabled, 0
        self.peak_dq = np.zeros(7)
        self.peak_lead = 0.0
        self.min_margin = np.full(7, np.inf)

    def check(self, r, tgt_pos):
        try:
            dq, q, cur = np.abs(r.joint_velocities), np.asarray(r.joint_values), r.end_effector_pose
        except Exception:  # noqa: BLE001  (no state yet: nothing to judge)
            return
        lead = float(np.linalg.norm(cur.position - tgt_pos))
        with np.errstate(invalid="ignore"):
            self.peak_dq = np.fmax(self.peak_dq, np.nan_to_num(dq))
            self.peak_lead = max(self.peak_lead, lead if lead == lead else 0.0)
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
        if lead > self.g["max_lead"]:
            why.append(f"the hand is {lead * 1000:.0f} mm from the streamed target (limit {self.g['max_lead'] * 1000:.0f} mm)")
        self.bad = self.bad + 1 if why else 0
        if self.bad >= 3:
            raise GuardTrip("; ".join(why))

    def summary(self):
        return (f"peak |dq| per joint [rad/s]: {np.round(self.peak_dq, 2).tolist()}   peak lead {self.peak_lead * 1000:.0f} mm   "
                f"closest approach to a joint limit [rad]: {np.round(self.min_margin, 2).tolist()}")


class Events:
    """data/logs/<name>_<mode>_<time>_events.csv, flushed row by row (a crash keeps everything)."""

    def __init__(self, r, name, meta, enabled=False):
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        self.path = C.LOG_DIR / f"{name}_{C.MODE}_{stamp}_events.csv"      # the events file is written only with --events; the temps file is named after it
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


class Run:
    """Everything that moves the arm. `pos`/`rot` is the last pose streamed as the target."""

    def __init__(self, r, args, guard, events):
        self.r, self.a, self.guard, self.ev = r, args, guard, events
        cur = r.target_pose
        self.cur = L.Pose(np.array(cur.position, dtype=float), cur.orientation)
        self.extra = 0.0                  # pit-stop waiting time beyond --pause-s: removed from the nominal schedule clock
        self.pitstops = 0
        self.phase = "start"
        self.t_start = time.perf_counter()
        self.pending = None               # reading number waiting for typed temperatures during a hold phase (enter mode)
        self.readings = []                # [(n, phase, [T1..T7])]
        self.use_temps = args.pit_stop == "enter" and not args.no_temps

    # -- streaming ---------------------------------------------------------
    def _tick(self, pose):
        L.check_bounds(pose.position)
        self.r.set_target(pose=pose)
        self.guard.check(self.r, pose.position)

    def stream(self, fn, duration, hz=C.PUBLISH_HZ):
        n = max(1, int(round(duration * hz)))
        t0 = time.perf_counter()
        pose = self.cur
        for k in range(1, n + 1):
            pose = fn(k / hz)
            self._tick(pose)
            L._sleep_until(t0 + k / hz)
        self.cur = L.Pose(np.array(pose.position, dtype=float), pose.orientation)

    def go(self, wp, v=None, w=None, label=""):
        goal = wp.pose() if isinstance(wp, Wp) else wp
        leg = Leg(self.cur, goal, v or self.a.lin_speed, self.a.accel, w or self.a.ang_speed)
        self.ev.add(self.phase, "leg", f"{label or getattr(wp, 'name', '')}: {leg.length:.3f} m, {np.degrees(leg.ang):.0f} deg, {leg.duration:.1f} s")
        self.stream(leg.pose, leg.duration)
        self.cur = L.Pose(goal.position.copy(), goal.orientation)
        return leg

    def hold_for(self, secs, cues=(), label="hold", countdown=False):
        """Hold the current target for `secs`, firing (offset_s, text) cues once each."""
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
            self._tick(self.cur)
            if countdown and int(el) != last_print:
                last_print = int(el)
                print(f"\r  {label}: {el:5.0f} / {secs:.0f} s ", end="", flush=True)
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

    # -- pit-stop -----------------------------------------------------------
    def pitstop(self, n_reading, text):
        self.pitstops += 1
        self.ev.add(self.phase, "pitstop_travel", f"to POSE_MEASURE ({text})")
        self.go(MEASURE, label="to POSE_MEASURE")
        pause = self.a.pause_s
        if self.a.pit_stop == "enter":
            _drain_stdin()
        self.cue(f"IR READING #{n_reading} NOW at POSE_MEASURE ({text})", None)
        t0 = time.perf_counter()
        self.ev.add(self.phase, "pitstop_start", f"#{n_reading}")
        self.hold_for(pause, label=f"pit-stop #{n_reading}", countdown=True)
        if self.a.pit_stop == "enter":
            if self.use_temps:
                print(f"\n  type the 7 temperatures of reading #{n_reading} (j1..j7, C, spaces or commas, '-' = not read) and Enter;"
                      " Enter alone = skip, q + Enter = stop (the arm keeps holding):", flush=True)
            else:
                print("\n  readings done? press Enter to continue, q + Enter to stop (the arm keeps holding) ", flush=True)
            while True:
                self._tick(self.cur)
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
# Phases
# ----------------------------------------------------------------------------
def hold_phase(run, name, wp, duration, cue_offsets, ir_first):
    run.phase = name
    run.ev.add(name, "phase_start", f"hold at {wp.pos} roll {wp.roll} pitch {wp.pitch} for {duration:.0f} s")
    print(f"\n=== {name}: moving to {wp.pos} (roll {wp.roll:+.0f}, pitch {wp.pitch:+.0f}), then hold {duration:.0f} s", flush=True)
    run.go(wp, v=run.a.approach_speed, w=0.3, label="approach")
    cues = [(off, f"IR READING #{ir_first + i} NOW ({name}, +{off:.0f} s into the hold)", ir_first + i) for i, off in enumerate(cue_offsets)]
    run.hold_for(duration, cues, label=name, countdown=True)
    run.ev.add(name, "phase_end", "")


def loop_phase(run, name, wps, v, w, duration, first_round, round_s, ir_first, final_pitstop_at_end=False):
    """Visit the waypoints in turn (stopping at each, dwell if it has one) for `duration` nominal seconds, pit-stop at first_round, +round_s, ..."""
    run.phase = name
    saved_v, saved_w = run.a.lin_speed, run.a.ang_speed
    run.a.lin_speed, run.a.ang_speed = v, w
    t0 = time.perf_counter()
    due, n_ir, idx, legs = first_round, ir_first, 0, 0
    run.ev.add(name, "phase_start", f"{len(wps)} waypoints, v {v} m/s, w {w} rad/s, {duration:.0f} s, pit-stops at {due:.0f}+k*{round_s:.0f} s")
    print(f"\n=== {name}: {len(wps)} waypoints at {v} m/s / {w} rad/s for {duration:.0f} s (pit-stop first at {due:.0f} s, then every {round_s:.0f} s)", flush=True)
    try:
        while True:
            wp = wps[idx % len(wps)]
            nxt = Leg(run.cur, wp.pose(), v, run.a.accel, w)
            nom = run.nominal(t0)
            if due <= duration and nom + nxt.duration >= due:           # the leg would end after the pit-stop is due: stop for it now
                run.pitstop(n_ir, f"{name}, nominal {nom:.0f} s of {duration:.0f} s")
                n_ir += 1
                due += round_s
                continue
            if nom >= duration:
                break
            run.go(wp, label=f"{name} {wp.name}")
            legs += 1
            if wp.dwell > 0:
                run.ev.add(name, "dwell", f"{wp.name} {wp.dwell:.0f} s")
                run.hold_for(wp.dwell, label=f"dwell {wp.name}")
            idx += 1
    finally:
        run.a.lin_speed, run.a.ang_speed = saved_v, saved_w
    run.ev.add(name, "phase_end", f"{legs} legs, {run.pitstops} pit-stops so far")
    return n_ir


def shape_segment(run, key, target_s, v, ir_n):
    """One ad-hoc segment: a closed shape traced a whole number of times, the hand pointing down, ~target_s seconds."""
    path, v_eff, kappa = shape_speed(key, v)
    if v_eff < v - 1e-9:
        print(f"  {key}: speed lowered from {v:.3f} to {v_eff:.3f} m/s (the tightest curve would give {v * v * kappa:.2f} m/s^2, limit {C.LIM['max_accel']})")
    v = v_eff
    t_loop = path.length / v
    n = max(1, int(round(target_s / t_loop)))
    prof = TrapezoidProfile(path.length * n, v, run.a.accel)
    start = L.Pose(path.point(0.0), C.DOWN)
    run.phase = key
    run.ev.add(key, "segment_start", f"{n} loops of {path.length:.2f} m, {prof.duration:.0f} s (asked {target_s:.0f} s)")
    print(f"\n=== {key}: {n} loop(s), {prof.duration:.0f} s (asked {target_s:.0f}), v {v} m/s", flush=True)
    run.go(start, v=run.a.approach_speed, label="to start of the shape")
    run.stream(lambda t: L.Pose(path.point(prof.dist(t)), C.DOWN), prof.duration)
    run.cur = L.Pose(path.point(path.length * n), C.DOWN)
    run.ev.add(key, "segment_end", "")


def loop_segment(run, wps, target_s, v, w, ir_n, name="twin_A"):
    """The waypoint loop for about target_s seconds, then rest at a waypoint."""
    run.phase = name
    t0 = time.perf_counter()
    run.ev.add(name, "segment_start", f"waypoint loop, asked {target_s:.0f} s")
    print(f"\n=== {name}: waypoint loop at {v} m/s for about {target_s:.0f} s", flush=True)
    saved = run.a.lin_speed, run.a.ang_speed
    run.a.lin_speed, run.a.ang_speed = v, w
    try:
        i = 0
        while time.perf_counter() - t0 < target_s:
            wp = wps[i % len(wps)]
            run.go(wp, label=wp.name)
            if wp.dwell > 0:
                run.hold_for(wp.dwell, label=f"dwell {wp.name}")
            i += 1
    finally:
        run.a.lin_speed, run.a.ang_speed = saved
    run.ev.add(name, "segment_end", f"{i} legs")


# ----------------------------------------------------------------------------
# Schedules (dry run, time scale)
# ----------------------------------------------------------------------------
def protocol_plan(name, s):
    """[(phase, kind, params)] with every time multiplied by the time scale s."""
    if name == "run1":
        return [("P1A hold low torque", "hold", dict(wp=Wp("hold low", (0.32, 0.00, 0.48)), duration=540 * s, cues=[60 * s, 240 * s, 420 * s])),
                ("P1B hold high torque", "hold", dict(wp=Wp("hold high", (0.52, 0.25, 0.22), pitch=25), duration=660 * s, cues=[60 * s, 240 * s, 420 * s, 600 * s])),
                ("P2A moderate motion", "loop", dict(wps=LOOP4, v=0.16, w=0.25, duration=900 * s, first=120 * s, rnd=180 * s)),
                ("P2B fast motion", "loop", dict(wps=LOOP4, v=0.26, w=0.45, duration=900 * s, first=120 * s, rnd=180 * s))]
    if name == "run2":
        return [("R2 assembly duty cycle", "loop", dict(wps=TRIANGLE, v=0.20, w=0.35, duration=1440 * s, first=180 * s, rnd=180 * s))]
    raise KeyError(name)


def describe(args):
    print("\nSCHEDULE (seconds counted from the start of each phase)")
    if args.protocol:
        plan = protocol_plan(args.protocol, args.time_scale)
        for ph, kind, p in plan:
            if kind == "hold":
                print(f"  {ph:24s} hold at {p['wp'].pos} pitch {p['wp'].pitch:+.0f}  {p['duration']:.0f} s, IR cues at +{[round(c) for c in p['cues']]} s")
            else:
                print(f"  {ph:24s} {len(p['wps'])}-waypoint loop at {p['v']} m/s / {p['w']} rad/s  {p['duration']:.0f} s, pit-stops at {p['first']:.0f} s then every {p['rnd']:.0f} s")
    else:
        print(f"  pattern {args.pattern}: segments of {args.seg_min * args.time_scale:.0f} to {args.seg_max * args.time_scale:.0f} s, a pit-stop after each; "
              f"{'until q / Ctrl+C' if not args.segments else str(args.segments) + ' segment(s)'}")
    print(f"  start: {'from where the arm is (--no-home)' if args.no_home else 'homes first (joint move to the ready pose, skipped if already there)'}")
    print(f"  pit-stop: {args.pit_stop}, minimum {args.pause_s:.0f} s at POSE_MEASURE {POSE_MEASURE['pos']}")


def table_of_legs(args):
    """Every distinct leg of the chosen schedule with its planned time, peak speed, acceleration and rotation rate; refuses a plan outside the limits."""
    problems, rows = [], []

    def add(name, wps, v, w):
        prev = rel_pose(POSE_MEASURE["pos"])
        seq = list(wps) + [MEASURE]
        poses = [wp.pose() for wp in seq]
        cur = prev
        for wp, pose in zip(seq, poses):
            leg = Leg(cur, pose, v, args.accel, w)
            rows.append((name, wp.name, leg.length, np.degrees(leg.ang), leg.duration, leg.v_peak, leg.a_peak, np.degrees(leg.w_peak)))
            try:                          # the whole straight line, not just its end: the workspace is not convex (inner radius)
                L.check_bounds(pose.position)
                L.check_path(np.linspace(cur.position, pose.position, max(2, int(leg.length / 0.005) + 1)), f"the move to {wp.name}")
            except ValueError as exc:
                problems.append(f"{name} {wp.name}: {exc}")
            cur = pose
            if v > C.LIM["max_lin_speed"] + 1e-9:
                problems.append(f"{name}: speed {v} above the cap {C.LIM['max_lin_speed']}")
            if args.accel > C.LIM["max_accel"] + 1e-9:
                problems.append(f"{name}: --accel {args.accel} above max_accel {C.LIM['max_accel']}")
            if w > C.LIM["ang_speed"] + 1e-9 and w > 0.45:
                problems.append(f"{name}: angular speed {w} unusually high")

    if args.protocol == "run1":
        add("P2A", LOOP4, 0.16, 0.25)
        add("P2B", LOOP4, 0.26, 0.45)
        for nm, wp in (("P1A", Wp("hold low", (0.32, 0.00, 0.48))), ("P1B", Wp("hold high", (0.52, 0.25, 0.22), pitch=25))):
            rows.append((nm, wp.name, float(np.linalg.norm(np.array(wp.pos) - np.array(POSE_MEASURE["pos"]))), wp.tilt_deg(), float("nan"), args.approach_speed, float("nan"), float("nan")))
            try:
                L.check_bounds(wp.pos)
            except ValueError as exc:
                problems.append(f"{nm}: {exc}")
    elif args.protocol == "run2":
        add("R2", TRIANGLE, 0.20, 0.35)
    else:
        if args.pattern in ("twin_A", "mix", "mix_wide"):
            add("twin_A", LOOP4, args.lin_speed, args.ang_speed)
        for key in pattern_shapes(args.pattern):
            path, v_eff, kappa = shape_speed(key, args.lin_speed)
            lo, hi = path.pts.min(axis=0), path.pts.max(axis=0)
            rows.append((key + ("*" if v_eff < args.lin_speed - 1e-9 else ""), "shape", path.length, 0.0, path.length / v_eff, v_eff, v_eff ** 2 * kappa, 0.0))
            try:                          # every point of the shape, not its box (lab_common.check_path)
                L.check_bounds(path.pts[0])
                L.check_path(path.pts, f"the shape {key}")
            except ValueError as exc:
                problems.append(f"{key}: {exc}")
    print("\nMOTIONS (what the arm will do, one line per move; the hand always stops at the end of a move)")
    print(f"  {'motion':8s} {'moves to':22s} {'length':>8s} {'wrist turn':>10s} {'takes':>7s} {'top speed':>10s} {'top accel':>10s} {'wrist rate':>11s}")
    print(f"  {'':8s} {'':22s} {'(m)':>8s} {'(deg)':>10s} {'(s)':>7s} {'(m/s)':>10s} {'(m/s^2)':>10s} {'(deg/s)':>11s}")
    nn = lambda v, f: "-" if v != v else format(v, f)
    for r_ in rows:
        print(f"  {r_[0]:8s} {r_[1]:22s} {nn(r_[2], '8.3f'):>8s} {nn(r_[3], '10.1f'):>10s} {nn(r_[4], '7.1f'):>7s} {nn(r_[5], '10.3f'):>10s} {nn(r_[6], '10.2f'):>10s} {nn(r_[7], '11.1f'):>11s}")
    if any(r_[0].endswith("*") for r_ in rows):
        print("  * = slower than you asked: the curve is tight, so the script lowers the speed to keep the acceleration under the limit")
    print("  '-' = not applicable (a hold has no timing here; its length is the way from the measuring pose)")
    print("  wrist tilt at the corners (degrees from straight down): " + ", ".join(f"{wp.name.split()[0]} {wp.tilt_deg():.0f}" for wp in LOOP4 + TRIANGLE))
    return problems


def _reach_line(name, fails, peak, lim, margin_min, warn):
    """One plain line per motion: reachable?, the fastest joint against its stop speed, the joint nearest its end against the warning distance."""
    if fails:
        return f"  {name:16s} NOT REACHABLE at {fails} point(s) of the path"
    jf = int(np.argmax(peak / lim))
    jm = int(np.argmin(margin_min))
    flag = []
    if peak[jf] > lim[jf]:
        flag.append("TOO FAST for the guard")
    if margin_min[jm] < warn:
        flag.append("TOO CLOSE to a joint end")
    return (f"  {name:16s} reachable. Furthest joint: j{jf + 1} {peak[jf]:.2f} rad/s (stop at {lim[jf]:.2f}). "
            f"Closest to its end: j{jm + 1} {margin_min[jm]:.2f} rad (warns under {warn:.2f}).  " + ("; ".join(flag) if flag else "OK"))


def check_reach(args):
    """Inverse kinematics along every leg (Pinocchio, inside the image): joint-range proximity and an ESTIMATE of the joint speeds."""
    try:
        import pinocchio as pin
    except ImportError:
        print("\n(--check-reach needs Pinocchio: run it inside the image, './fr3 run fake 19_heat_cycle.py ... --dry-run --check-reach')")
        return []
    urdf = os.environ.get("FR3_URDF", "/home/ros/data/urdf/fr3.urdf")
    if not os.path.exists(urdf):
        print(f"\n(--check-reach: {urdf} missing: run ./fr3 urdf first)")
        return []
    model = pin.buildModelFromUrdf(urdf)
    model = pin.buildReducedModel(model, [model.getJointId(n) for n in model.names if n.startswith("fr3_finger")], np.zeros(model.nq))
    data = model.createData()
    fid = model.getFrameId("fr3_hand_tcp")
    g = C.HEAT_GUARD

    def ik(pose, q0):
        target = pin.SE3(pose.orientation.as_matrix(), np.asarray(pose.position))
        q = q0.copy()
        for _ in range(200):
            pin.framesForwardKinematics(model, data, q)
            err = pin.log6(data.oMf[fid].actInv(target)).vector
            if np.linalg.norm(err) < 1e-5:
                return q, True
            J = pin.computeFrameJacobian(model, data, q, fid, pin.LOCAL)
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), err)
            nul = (np.eye(7) - np.linalg.pinv(J) @ J) @ (0.2 * (C.READY_Q - q))        # drift toward the ready pose in the nullspace (what CRISP's nullspace does)
            q = pin.integrate(model, q, 0.5 * dq + nul * 0.05)
        return q, False

    legs = []
    def seq(name, wps, v, w):
        legs.append((name, wps, v, w))
    if args.protocol == "run1":
        seq("P2A", LOOP4 * 2, 0.16, 0.25), seq("P2B", LOOP4 * 2, 0.26, 0.45)
        seq("P1A", [Wp("hold low", (0.32, 0.00, 0.48))], args.approach_speed, 0.3)
        seq("P1B", [Wp("hold high", (0.52, 0.25, 0.22), pitch=25)], args.approach_speed, 0.3)
    elif args.protocol == "run2":
        seq("R2", TRIANGLE * 2, 0.20, 0.35)
    elif args.pattern in ("twin_A", "mix", "mix_wide"):
        seq("twin_A", LOOP4 * 2, args.lin_speed, args.ang_speed)
    shapes = pattern_shapes(args.pattern)
    problems, hz = [], 50.0
    print("\nCAN THE ARM DO IT? (the arm's joint angles are calculated along every move; the joint speeds are only an ESTIMATE)")
    print("  'furthest joint' = the joint turning fastest, against the speed at which this script would stop the run;")
    print("  'closest to its end' = the joint that comes nearest to its mechanical end, against the distance at which the script stops the run")
    for name, wps, v, w in legs:
        q = C.READY_Q.copy()
        cur = rel_pose(POSE_MEASURE["pos"])
        q, ok = ik(cur, q)
        peak, margin_min, fails, qs = np.zeros(7), np.full(7, np.inf), 0, []
        for wp in list(wps) + [MEASURE]:
            leg = Leg(cur, wp.pose(), v, args.accel, w)
            ts = np.arange(0, leg.duration, 1.0 / hz)
            for t in ts:
                q2, ok = ik(leg.pose(t), q)
                if not ok:
                    fails += 1
                else:
                    peak = np.fmax(peak, np.abs(q2 - q) * hz)
                    margin_min = np.fmin(margin_min, np.minimum(q2 - g["joint_lower"], g["joint_upper"] - q2))
                    q = q2
            cur = wp.pose()
        lim = g["speed_fraction"] * g["joint_speed_limit"]
        print(_reach_line(name, fails, peak, lim, margin_min, g["range_margin"] + 0.15 if False else g["range_margin"]))
        if fails:
            problems.append(f"{name}: not reachable at {fails} sample(s)")
        if np.any(peak > lim):
            problems.append(f"{name}: estimated joint speed above the guard on joint(s) {(np.where(peak > lim)[0] + 1).tolist()}")
        if np.any(margin_min < g["range_margin"]):
            problems.append(f"{name}: within {g['range_margin']} rad of a joint limit on joint(s) {(np.where(margin_min < g['range_margin'])[0] + 1).tolist()}")
    for key in shapes:                                  # circles and figure-8s: the whole closed path, hand down, at the speed the script will use
        path, v_eff, _ = shape_speed(key, args.lin_speed)
        prof = TrapezoidProfile(path.length, v_eff, args.accel)
        q, ok = ik(L.Pose(path.point(0.0), C.DOWN), C.READY_Q.copy())
        peak, margin_min, fails = np.zeros(7), np.full(7, np.inf), 0
        for t in np.arange(0, prof.duration, 1.0 / hz):
            q2, ok = ik(L.Pose(path.point(prof.dist(t)), C.DOWN), q)
            if not ok:
                fails += 1
            else:
                peak = np.fmax(peak, np.abs(q2 - q) * hz)
                margin_min = np.fmin(margin_min, np.minimum(q2 - g["joint_lower"], g["joint_upper"] - q2))
                q = q2
        lim = g["speed_fraction"] * g["joint_speed_limit"]
        print(_reach_line(key, fails, peak, lim, margin_min, g["range_margin"] + 0.15))
        if fails:
            problems.append(f"{key}: not reachable at {fails} sample(s)")
        if np.any(peak > lim):
            problems.append(f"{key}: estimated joint speed above the guard on joint(s) {(np.where(peak > lim)[0] + 1).tolist()}")
        warn = g["range_margin"] + 0.15                 # the IK estimate is optimistic by up to 0.12 rad on j4 (the real nullspace posture differs): sim measured 0.11 where this said 0.23
        if np.any(margin_min < warn):
            problems.append(f"{key}: within {warn:.2f} rad of a joint limit on joint(s) {(np.where(margin_min < warn)[0] + 1).tolist()} (the guard aborts at {g['range_margin']})")
    return problems


# ----------------------------------------------------------------------------
def home_first(r, ev, speed):
    """Go to the READY joint configuration (like 08_home.py: joint trajectory, slow, unchecked against obstacles), then hand over to the Cartesian controller."""
    q = np.asarray(r.joint_values, dtype=float)
    err = float(np.abs(C.READY_Q - q).max())
    if err < 0.05:
        print(f"[heat] already at the ready pose (largest joint difference {np.degrees(err):.1f} deg): no homing needed")
        ev.add("start", "home_skipped", f"largest joint difference {np.degrees(err):.1f} deg")
        return
    T = max(5.0, err / speed)
    print(f"[heat] HOMING first: largest joint move {np.degrees(err):.0f} deg, {T:.0f} s, then the pattern starts. Workspace clear, user stop in hand. (--no-home skips this)", flush=True)
    ev.add("start", "home_start", f"largest joint move {np.degrees(err):.0f} deg, {T:.0f} s")
    L.ensure_controller(r, "joint_trajectory_controller")
    try:
        r.joint_trajectory_controller_client.send_joint_config(list(C.JOINT_NAMES), [float(x) for x in C.READY_Q], T, blocking=True)
    except KeyboardInterrupt:
        print("\n[heat] interrupted: stopping the trajectory here.")
        r.joint_trajectory_controller_client.send_joint_config(list(C.JOINT_NAMES), [float(x) for x in r.joint_values], 1.0, blocking=False)
        time.sleep(1.2)
        raise
    L.hold(r)
    L.settle_target(r, r.end_effector_pose)       # the Cartesian controller latches the home pose, not an older target
    L.ensure_controller(r, C.CARTESIAN_CONTROLLER)
    ev.add("start", "home_end", f"TCP {np.round(r.end_effector_pose.position, 3).tolist()}")
    print("[heat] home reached, Cartesian controller active", flush=True)


def set_gains(kp, kr):
    import subprocess
    for kind, val in (("k_pos", kp), ("k_rot", kr)):
        for ax in "xyz":
            out = subprocess.run(["ros2", "param", "set", "/cartesian_impedance_controller", f"task.{kind}_{ax}", f"{float(val):.1f}"],
                                 capture_output=True, text=True, timeout=30)
            if "successful" not in out.stdout:
                raise SystemExit(f"could not set task.{kind}_{ax}: {out.stdout.strip()} {out.stderr.strip()}")
    print(f"[heat] Cartesian gains set: k_pos {kp:g} N/m, k_rot {kr:g} N m/rad")


def build_parser():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--protocol", choices=["run1", "run2"], help="the digital twin team's scenario")
    g.add_argument("--pattern", choices=PATTERNS, help="ad-hoc pattern (default mix when neither is given)")
    ap.add_argument("--profile", default="heat", help="limits profile of lab_config.py (default heat; real = the slow real caps)")
    ap.add_argument("--segments", type=int, default=0, help="--pattern: number of segments (0 = until q or Ctrl+C)")
    ap.add_argument("--seg-min", type=float, default=120.0, help="--pattern: shortest segment [s]")
    ap.add_argument("--seg-max", type=float, default=180.0, help="--pattern: longest segment [s]")
    ap.add_argument("--seed", type=int, default=None, help="--pattern: seed of the random segment lengths")
    ap.add_argument("--pit-stop", choices=["enter", "auto"], default="enter", help="enter (default): wait for Enter after --pause-s; auto: exactly --pause-s")
    ap.add_argument("--no-home", action="store_true", help="do not go to the ready pose first: start from where the arm is (default: home first, like 08_home.py)")
    ap.add_argument("--home-speed", type=float, default=0.2, help="largest joint speed of the homing move [rad/s] (minimum 5 s)")
    ap.add_argument("--no-temps", action="store_true", help="enter mode: do not ask for the 7 joint temperatures at the readings (Enter alone then just continues)")
    ap.add_argument("--pause-s", type=float, default=15.0, help="seconds held at POSE_MEASURE before Enter counts / the automatic pause")
    ap.add_argument("--time-scale", type=float, default=1.0, help="multiply every schedule time (phases, rounds, cues, segments): 0.05 = a 20 times faster rehearsal. Speeds are not scaled")
    ap.add_argument("--accel", type=float, default=0.5, help="acceleration of the legs [m/s^2] (must not exceed max_accel of the profile)")
    ap.add_argument("--approach-speed", type=float, default=0.08, help="speed of the approach to the first pose and the holds [m/s]")
    ap.add_argument("--k-pos", type=float, default=900.0, help="Cartesian stiffness set before the run [N/m] (900 is the controller's maximum; in the sim the lag at 0.25 m/s is 70 mm at 600, the guard allows 80)")
    ap.add_argument("--k-rot", type=float, default=20.0, help="Cartesian rotational stiffness [N m/rad]")
    ap.add_argument("--keep-gains", action="store_true", help="do not change the controller gains")
    ap.add_argument("--guard-speed-fraction", type=float, default=None, help="fraction of the joint speed limits at which the guard aborts (default from lab_config.HEAT_GUARD, 0.70); lower it to test the guard")
    ap.add_argument("--guard-lead-mm", type=float, default=None, help="the lead guard: abort when the hand is further than this behind the streamed target [mm] (default 80 from HEAT_GUARD; the controller itself clips at 100). Faster runs lag more")
    ap.add_argument("--no-guard", action="store_true", help="do not abort on the guards (they are still measured and printed): sim only")
    ap.add_argument("--payload-kg", type=float, default=None, help="the weight in the gripper: only recorded. Set it in Desk too")
    ap.add_argument("--name", default="heat", help="name of the output files (events and temperatures)")
    ap.add_argument("--events", action="store_true", help="also write the events file (a timeline of every phase, move and pause; off by default: only the typed temperatures are saved)")
    ap.add_argument("--dry-run", action="store_true", help="print the schedule and the leg table, no robot, no ROS")
    ap.add_argument("--check-reach", action="store_true", help="with --dry-run, inside the image: inverse kinematics along the legs")
    L.add_common_args(ap)
    return ap


def main():
    a = build_parser().parse_args()
    if a.protocol is None and a.pattern is None:
        a.pattern = "mix"
    if a.home_speed <= 0 or a.home_speed > 0.5:
        raise SystemExit("--home-speed must be in (0, 0.5] rad/s")
    if a.time_scale <= 0:
        raise SystemExit("--time-scale must be > 0")
    if a.pause_s < 0:
        raise SystemExit("--pause-s must be >= 0")
    if a.seg_min <= 0 or a.seg_max < a.seg_min:
        raise SystemExit("--seg-min and --seg-max must satisfy 0 < seg-min <= seg-max")
    if a.accel > C.LIM["max_accel"]:
        raise SystemExit(f"--accel {a.accel} above max_accel {C.LIM['max_accel']} of the '{a.profile}' profile")
    if a.lin_speed > C.LIM["max_lin_speed"]:
        raise SystemExit(f"--lin-speed {a.lin_speed} above the cap {C.LIM['max_lin_speed']} of the '{a.profile}' profile")
    if a.k_pos > 900 or a.k_rot > 60 or a.k_pos <= 0 or a.k_rot <= 0:
        raise SystemExit("--k-pos must be in (0, 900] and --k-rot in (0, 60] (the controller's own clamps)")
    if a.payload_kg is not None:
        C.HEAT_GUARD["payload_kg"] = a.payload_kg
    if a.guard_lead_mm is not None:
        if not 10 <= a.guard_lead_mm <= 100:
            raise SystemExit("--guard-lead-mm must be in [10, 100] (the controller clips the error at 100 mm)")
        C.HEAT_GUARD["max_lead"] = a.guard_lead_mm / 1000.0
    if a.guard_speed_fraction is not None:
        if not 0 < a.guard_speed_fraction <= 1:
            raise SystemExit("--guard-speed-fraction must be in (0, 1]")
        C.HEAT_GUARD["speed_fraction"] = a.guard_speed_fraction

    g = C.HEAT_GUARD
    w = C.WORKSPACE
    print(f"[heat] LIMITS ('{a.profile}' profile): the hand stays inside the workspace: radius {w['r_min']}..{w['r_max']} m, azimuth {w['az_min_deg']}..{w['az_max_deg']} deg, z {w['z_min']}..{w['z_max']} m. "
          f"Speed asked {C.LIM['lin_speed']} m/s (never above {C.LIM['max_lin_speed']}), acceleration {a.accel} m/s^2 (never above {C.LIM['max_accel']}), wrist turn {C.LIM['ang_speed']} rad/s.")
    print(f"[heat] SAFETY STOP: the script stops and holds the arm where it is if a joint turns faster than {g['speed_fraction'] * 100:.0f} % of its limit "
          f"({', '.join(f'j{k + 1} {v:.2f}' for k, v in enumerate(g['speed_fraction'] * g['joint_speed_limit']))} rad/s), if a joint gets within {g['range_margin']} rad of its end, "
          f"or if the hand lags more than {g['max_lead'] * 1000:.0f} mm behind where it is told to go{'  (SWITCHED OFF: --no-guard)' if a.no_guard else ''}.")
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
        raise SystemExit("refusing to run: fix the !! lines above (lab_config.py LIMITS / HEAT_GUARD, or the arguments)")
    if a.log and not a.dry_run:
        print("[heat] WARNING: --log keeps every 100 Hz row in memory until the end; for a long run use ./fr3 rec NAME SECONDS --period 1 --mean")

    rng = random.Random(a.seed)
    guard = Guard(enabled=not a.no_guard)
    stopped, run = None, None
    with L.session(a, "19_heat_cycle.py") as (r, lg):
        ev = Events(r, a.name, dict(protocol=a.protocol, pattern=a.pattern, pit_stop=a.pit_stop, pause_s=a.pause_s, time_scale=a.time_scale,
                                    payload_kg=g["payload_kg"], k_pos=a.k_pos, k_rot=a.k_rot, mode=C.MODE, argv=" ".join(sys.argv[1:])), enabled=a.events)
        if a.events:
            print(f"[heat] events file: {ev.path}")
        try:
            if not a.no_home:
                home_first(r, ev, a.home_speed)
            if not a.keep_gains:
                old = L.controller_params(r)
                print(f"[heat] gains before: k_pos {old.get('task.k_pos_x')}, k_rot {old.get('task.k_rot_x')}")
                set_gains(a.k_pos, a.k_rot)
            run = Run(r, a, guard, ev)
            ev.add("start", "run_start", f"TCP {np.round(run.cur.position, 3).tolist()}")
            print("\nstart conditions: workspace clear, user stop in hand. Ctrl+C holds the arm.\n", flush=True)
            n_ir = 1
            if a.protocol:
                for ph, kind, p in protocol_plan(a.protocol, a.time_scale):
                    if kind == "hold":
                        hold_phase(run, ph, p["wp"], p["duration"], p["cues"], n_ir)
                        n_ir += len(p["cues"])
                    else:
                        n_ir = loop_phase(run, ph, p["wps"], p["v"], p["w"], p["duration"], p["first"], p["rnd"], n_ir)
                run.phase = "end"
                run.go(MEASURE, label="final move to POSE_MEASURE")
                ev.add("end", "protocol_end", "")
                print("\nPROTOCOL FINISHED. The arm holds at POSE_MEASURE. Now: take the last IR reading, stop the controller (Ctrl+C the stack) and LOCK the brakes in Desk "
                      "for the cool-down readings (the script cannot lock brakes).", flush=True)
            else:
                names = MIX if a.pattern == "mix" else MIX_WIDE if a.pattern == "mix_wide" else [a.pattern]
                k = 0
                while not a.segments or k < a.segments:
                    key = names[k % len(names)]
                    target = rng.uniform(a.seg_min, a.seg_max) * a.time_scale
                    if key == "twin_A":
                        loop_segment(run, LOOP4, target, a.lin_speed, a.ang_speed, n_ir)
                    else:
                        shape_segment(run, key, target, a.lin_speed, n_ir)
                    k += 1
                    run.pitstop(n_ir, f"segment {k} ({key}) done")
                    n_ir += 1
                ev.add("end", "pattern_end", f"{k} segments")
        except StopRequested as exc:
            stopped = f"stopped at a pit-stop ({exc}); the arm keeps holding"
            print(f"\n[heat] {stopped}")
        except GuardTrip as exc:
            ev.add(run.phase if run is not None else "start", "GUARD_TRIP", str(exc))
            print(f"\n[heat] GUARD TRIPPED: {exc}\n[heat] holding where the arm is.")
            raise
        finally:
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
