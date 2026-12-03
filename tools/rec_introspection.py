"""rec_introspection.py  --  runs INSIDE the stack container (see bin/rec.sh, used by ./fr3 rec).

Records /controller_manager/introspection_data (names + values, 1 kHz) to a CSV:
  state_interface.*   joint position / velocity / effort (real arm: measured torque)
  command_interface.* effort actually sent to the arm (+ .is_limited flag)
  cartesian_impedance_controller.*  tau_desired / tau_task / error / targets / nullspace refs
  *.failed_triggers   missed controller cycles
Needs enable_introspection: true in the cartesian controller block for the cartesian_impedance_controller.* columns; the rest is always recorded.

Column ORDER of the CSV (the order the digital twin team asked for):
  t, then per joint  qN, dqN, tau_measN  (N = 1 to 7), then thetaN (motor-side encoder position [rad]) and tau_J_dN (desired link-side torque
                         without gravity [N m]) of Franka's robot state (/franka_robot_state_broadcaster/robot_state): SAMPLE-AND-HOLD, each row carries the
                         newest message, so values repeat between updates (in --mean rows: the last value of the window); NaN until the first message,
                         and the MuJoCo sim does not fill them (zeros or NaN there),
  x,y,z                  TCP position [m] (/current_pose)         des_x,des_y,des_z  target position [m] (/target_pose)
  ex,ey,ez               des - actual [m]
  roll,pitch,yaw         TCP orientation RELATIVE TO HAND STRAIGHT DOWN, degrees: R_rel = R_tcp * R_down^-1 about the BASE axes, extrinsic
                         x-y-z (roll about x, pitch about y, yaw about z). Hand pointing straight down = 0,0,0; yaw = turn about the vertical
  des_roll,des_pitch,des_yaw   the same for the target orientation
  e_roll,e_pitch,e_yaw   orientation error [deg]: rotation vector of R_des * R_tcp^-1 about the base axes, per axis (same convention as err_rx/ry/rz in the --log files)
  then everything else, unchanged: stamp, tau_cmdN, cmd_limitedN, cycles_/missed_*, rec_*, quat_x..w, tgt_quat_x..w, vr_* (if a headset sent data),
  safe_pos/quat_* (the target after the safety gate), gate_state/trips/clips/lead_mm (scripts/lab_columns.py),
  cartesian_impedance_controller.* (if enabled), and in --mean mode the summary columns.
  (x,y,z and des_x,des_y,des_z are pos_x..z and tgt_pos_x..z of the --log files.) NaN until the first /current_pose or /target_pose arrives.

Column names in the CSV (N = joint number 1 to 7):
  t                      seconds since the first sample          stamp   absolute ROS time of the sample
  qN, dqN                measured joint position [rad] and speed [rad/s]
  tau_measN              REPORTED torque [N m] (real arm: Franka's measured joint torque, gravity included)
  thetaN, tau_J_dN       motor-side encoder position [rad] / Franka's desired link-side torque without gravity [N m] (sample-and-hold, see above)
  tau_cmdN               COMMANDED torque [N m]: what the controller sent to the hardware
  extK_fx_N .. extK_mz_Nm, extO_fx_N .. extO_mz_Nm   the EXTERNAL wrench on the hand (what pushes on it, without gravity or friction), Franka's
                         estimate on the real arm (the sim: MuJoCo's contact forces): K = stiffness frame (the TCP), O = base frame; force [N]
                         then moment [N m]; sample-and-hold, NaN until the first message
  extT1 .. extT7         the EXTERNAL torque of each joint [N m] (Franka's estimate; the sim: sum of J^T f over the contacts)
  cmd_limitedN           1 when that command was clipped to a limit
  cycles_<controller>    control cycles run, missed_<controller>  cycles missed (failed triggers)
  rec_*                  statistics of the recording itself (dropped messages)
  anything else          kept under its original name (the cartesian_impedance_controller.* columns)

The file is written WHILE recording (one row at a time, flushed every 2 s): a long recording needs no memory, and if the process is killed
the rows written so far are in the file. Ctrl+C stops early and finishes the file (the vr_* columns are dropped at the end if no headset sent data).

Slow recording (a long session where 1 kHz is far too much, e.g. an hour of temperature data):
  --period S    write one row every S seconds (default 0 = every 1 kHz sample). The row is the instantaneous sample.
  --mean        with --period: each row summarises ALL samples of its window instead of one sample. t is the END of the window.
                q, dq, tau_meas, tau_cmd, cmd_limited and the other value columns are window means; cycles_*, missed_*, rec_* and the
                pose columns are the last value of the window. Extra columns, per joint N:
                  tau_rmsN      sqrt(mean(tau_meas^2))   (heating goes with torque squared)
                  tau_cmd_rmsN  sqrt(mean(tau_cmd^2))    (what the motor is asked for)
                  dq_absmeanN   mean(|dq|)               (friction heat goes with torque x speed; dq alone averages to ~0 on a sine)
                  n_samples     how many 1 kHz samples the row summarises (a window with fewer than expected had dropped samples)

usage (inside the container):  python3 - OUTPUT.csv SECONDS [--period S] [--mean]   (script text on stdin; a bare NAME writes /tmp/NAME.csv)
"""
import csv
import math
import os
import re
import sys
import time

import rclpy
from lab_columns import PoseTap, friendly       # shared with the --log logger (scripts/lab_columns.py; ./fr3 puts scripts/ on PYTHONPATH)
from pal_statistics_msgs.msg import StatisticsNames, StatisticsValues
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from scipy.spatial.transform import Rotation

target, seconds = sys.argv[1], float(sys.argv[2])
out = target if "/" in target else f"/tmp/{target}.csv"
period, use_mean = 0.0, False
_USAGE = "usage: rec NAME SECONDS [--period S] [--mean]"


def _number(text, what):
    try:
        v = float(text)
    except ValueError:
        sys.exit(f"{what}: '{text}' is not a number ({_USAGE})")
    if v != v or v in (float("inf"), float("-inf")):
        sys.exit(f"{what}: '{text}' is not a finite number ({_USAGE})")
    return v


_args = sys.argv[3:]
while _args:
    _a = _args.pop(0)
    if _a == "--period":
        if not _args:
            sys.exit(f"--period needs a value in seconds ({_USAGE})")
        period = _number(_args.pop(0), "--period")
    elif _a.startswith("--period="):
        period = _number(_a.split("=", 1)[1], "--period")
    elif _a == "--mean":
        use_mean = True
    else:
        sys.exit(f"unknown argument '{_a}' ({_USAGE})")
if period < 0 or (use_mean and period <= 0):
    sys.exit("--period must be >= 0, and --mean needs --period S (the window length)")

rclpy.init()
node = rclpy.create_node("lab_rec_introspection")
pose = PoseTap(node, names=("tcp", "target", "vr", "safe", "gate", "franka", "wrench"))   # TCP, target, VR hand pose, the gate's output target and state, theta and tau_J_d of the robot state: sampled and held at every row
names = {}                # names_version -> controller-manager column names
pending = []              # rows that arrived before their names did
st = dict(file=None, writer=None, ver=None, ncols=0, n=0, t_first=None, last=None, skipped=0, last_pv=None, part=1, t0=None, paths=[],
          flushed=time.time(), win=None, win_t0=None, win_pv=None, win_last_stamp=None)
vr_idx = [i for i, c in enumerate(pose.columns) if c.startswith("vr_")]
vr_seen = set()


def on_names(m):
    names[m.names_version] = list(m.names)


CALC_NAMES = (["x", "y", "z", "des_x", "des_y", "des_z", "ex", "ey", "ez", "roll", "pitch", "yaw",
               "des_roll", "des_pitch", "des_yaw", "e_roll", "e_pitch", "e_yaw"])
DROPPED_POSE = {"pos_x", "pos_y", "pos_z", "tgt_pos_x", "tgt_pos_y", "tgt_pos_z"}   # replaced by x,y,z and des_x,des_y,des_z
R_DOWN_INV = Rotation.from_quat([1.0, 0.0, 0.0, 0.0]).inv()                        # hand straight down (lab_config.DOWN)
_pi = {c: i for i, c in enumerate(pose.columns)}
_calc_cache = [None, None]                                                          # [pose tuple, its computed columns]
NAN = float("nan")


def _quat_ok(q):
    return all(v == v for v in q) and sum(v * v for v in q) > 1e-12


def calc_columns(pv):
    """x,y,z, des_*, e*, roll..yaw, des_roll.., e_roll.. from one pose snapshot (cached: the snapshot is the same tuple until a pose message arrives)."""
    if _calc_cache[0] is pv:
        return _calc_cache[1]
    pos = [pv[_pi[f"pos_{a}"]] for a in "xyz"]
    des = [pv[_pi[f"tgt_pos_{a}"]] for a in "xyz"]
    err = [d - p_ for d, p_ in zip(des, pos)]                                       # NaN while either is missing
    qc = [pv[_pi[f"quat_{a}"]] for a in "xyzw"]
    qd = [pv[_pi[f"tgt_quat_{a}"]] for a in "xyzw"]
    rpy_c, rpy_d, e_rot = [NAN] * 3, [NAN] * 3, [NAN] * 3
    rc = Rotation.from_quat(qc) if _quat_ok(qc) else None
    rd = Rotation.from_quat(qd) if _quat_ok(qd) else None
    if rc is not None:
        rpy_c = list((rc * R_DOWN_INV).as_euler("xyz", degrees=True))
    if rd is not None:
        rpy_d = list((rd * R_DOWN_INV).as_euler("xyz", degrees=True))
    if rc is not None and rd is not None:
        e_rot = list((rd * rc.inv()).as_rotvec(degrees=True))
    out = pos + des + err + rpy_c + rpy_d + e_rot
    _calc_cache[0], _calc_cache[1] = pv, out
    return out


def note_pose(pv):
    if pv is not st["last_pv"]:                       # a new pose snapshot: remember which vr columns ever had data
        st["last_pv"] = pv
        for i in vr_idx:
            if pv[i] == pv[i]:
                vr_seen.add(i)


def write_row(stamp, values, pv, extra=()):
    note_pose(pv)
    base = ([f"{stamp - st['t_first']:.4f}", f"{stamp:.6f}"] + [f"{v:.6g}" for v in values] + [f"{v:.7g}" for v in pv]
            + [f"{v:.6g}" for v in extra] + [f"{v:.7g}" for v in calc_columns(pv)])
    st["writer"].writerow([base[i] for i in st["perm"]])                           # the order of the header: see the docstring
    st["n"] += 1
    st["last"] = stamp
    if time.time() - st["flushed"] > 2.0:             # flush by wall time: a slow recording (--period) must not wait for N rows
        st["file"].flush()
        st["flushed"] = time.time()


def open_file(version, first_stamp):
    cols = names[version]
    path = out if st["part"] == 1 else out[:-4] + f"_part{st['part']}.csv" if out.endswith(".csv") else out + f"_part{st['part']}"
    st["paths"].append(path)
    st["file"] = open(path, "w", newline="")
    st["writer"] = csv.writer(st["file"])
    if st["t0"] is None:
        st["t0"] = first_stamp
    st["ver"], st["ncols"], st["t_first"] = version, len(cols), st["t0"]          # t counts from the start of the whole recording
    fr = [friendly(c) for c in cols]
    st["friendly"] = fr
    # indexes for the --mean summaries
    st["idx_dq"] = [fr.index(f"dq{j}") if f"dq{j}" in fr else None for j in range(1, 8)]
    st["idx_tau"] = [fr.index(f"tau_meas{j}") if f"tau_meas{j}" in fr else None for j in range(1, 8)]
    st["idx_cmd"] = [fr.index(f"tau_cmd{j}") if f"tau_cmd{j}" in fr else None for j in range(1, 8)]
    st["last_kind"] = [bool(re.match(r"(cycles_|missed_|rec_)", c)) for c in fr]      # counters and statistics: keep the last value
    extra = ([f"tau_rms{j}" for j in range(1, 8)] + [f"tau_cmd_rms{j}" for j in range(1, 8)] + [f"dq_absmean{j}" for j in range(1, 8)]
             + ["n_samples"]) if use_mean else []
    base_names = ["t", "stamp"] + fr + pose.columns + extra + CALC_NAMES
    first = ["t"] + [f"{k}{j}" for j in range(1, 8) for k in ("q", "dq", "tau_meas")] + [f"theta{j}" for j in range(1, 8)] + [f"tau_J_d{j}" for j in range(1, 8)] + CALC_NAMES
    first = [n for n in first if n in base_names]
    rest = [n for n in base_names if n not in first and n not in DROPPED_POSE]
    order = first + rest
    st["perm"] = [base_names.index(n) for n in order]
    st["order"] = order
    st["writer"].writerow(order)


def add_to_window(values):
    w = st["win"]
    if w is None:
        w = st["win"] = dict(n=0, sum=[0.0] * st["ncols"], tau2=[0.0] * 7, cmd2=[0.0] * 7, dqabs=[0.0] * 7, last=None)
    w["n"] += 1
    s_ = w["sum"]
    for i, v in enumerate(values):
        s_[i] += v
    for j in range(7):
        a, b, c = st["idx_dq"][j], st["idx_tau"][j], st["idx_cmd"][j]
        if a is not None:
            w["dqabs"][j] += abs(values[a])
        if b is not None:
            w["tau2"][j] += values[b] ** 2
        if c is not None:
            w["cmd2"][j] += values[c] ** 2
    w["last"] = list(values)


def flush_window(stamp, pv):
    w = st["win"]
    if w is None or w["n"] == 0:
        return
    n = w["n"]
    vals = [w["last"][i] if st["last_kind"][i] else w["sum"][i] / n for i in range(st["ncols"])]
    extra = ([math.sqrt(x / n) for x in w["tau2"]] + [math.sqrt(x / n) for x in w["cmd2"]] + [x / n for x in w["dqabs"]] + [n])
    write_row(stamp, vals, pv, extra)
    st["win"] = None


def on_values(m):
    stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    pv = pose.snapshot()
    if st["writer"] is None:
        if m.names_version not in names:              # names not here yet: keep a few rows
            if len(pending) < 5000:
                pending.append((stamp, m.names_version, list(m.values), pv))
            return
        queued = [r for r in pending if r[1] == m.names_version and len(r[2]) == len(names[m.names_version])]
        open_file(m.names_version, queued[0][0] if queued else stamp)
        for r in queued:
            handle(r[0], r[2], r[3])
        pending.clear()
    if m.names_version != st["ver"] or len(m.values) != st["ncols"]:
        # the controller-manager column set changed (a controller was switched): this file is finished, the recording goes on in <name>_part2.csv, ...
        if m.names_version not in names or len(m.values) != len(names[m.names_version]):
            if len(pending) < 5000:
                pending.append((stamp, m.names_version, list(m.values), pv))
            st["skipped"] += 1                        # names of the new set not here yet (the first rows of a part can be lost)
            return
        if use_mean and st["win"] is not None:
            flush_window(st["win_last_stamp"] if st.get("win_last_stamp") else st["last"] or st["t_first"], st.get("win_pv") or pv)
        st["file"].close()
        finalize(st["paths"][-1])
        st["part"] += 1
        st["win"], st["win_t0"], st["last"] = None, None, None
        open_file(m.names_version, stamp)
        queued = [r for r in pending if r[1] == m.names_version and len(r[2]) == len(names[m.names_version])]
        for r in queued:
            handle(r[0], r[2], r[3])
        pending.clear()
        print(f"[rec] controller set changed at {stamp - st['t0']:.1f} s: continuing in {st['paths'][-1]}", flush=True)
    handle(stamp, m.values, pv)


def handle(stamp, values, pv):
    """One 1 kHz sample: write it (period 0), keep it if its time has come (--period), or add it to the window (--mean)."""
    if period <= 0:
        write_row(stamp, values, pv)
        return
    if use_mean:
        if st["win_t0"] is None:
            st["win_t0"] = stamp
        add_to_window(values)
        note_pose(pv)
        st["win_last_stamp"] = stamp
        if stamp - st["win_t0"] >= period - 5e-4:
            flush_window(stamp, pv)
            st["win_t0"] += period          # windows sit on a fixed grid: no drift of 1 ms per row over an hour
        else:
            st["win_pv"] = pv
        return
    if st["last"] is None or stamp - st["last"] >= period - 5e-4:     # 0.5 ms tolerance: a 2.0 s period must not drift to 2.001 s
        write_row(stamp, values, pv)


def finalize(path):
    """drop the vr_* columns that never had data from one finished file"""
    dead = [i for i in vr_idx if i not in vr_seen]
    if not dead:
        return
    dead_names = {pose.columns[i] for i in dead}
    with open(path) as fin, open(path + ".tmp", "w", newline="") as fout:
        w = csv.writer(fout)
        keep = None
        for row in csv.reader(fin):
            if keep is None:                               # header: drop the dead vr_* columns by NAME (their position moves with the layout)
                keep = [j for j, c in enumerate(row) if c not in dead_names]
            w.writerow([row[j] for j in keep])
    os.replace(path + ".tmp", path)


qos_n = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
qos_v = QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT)
node.create_subscription(StatisticsNames, "/controller_manager/introspection_data/names", on_names, qos_n)
node.create_subscription(StatisticsNames, "/controller_manager/introspection_data/names", on_names, 10)
node.create_subscription(StatisticsValues, "/controller_manager/introspection_data/values", on_values, qos_v)

t0 = time.time()
try:
    while time.time() - t0 < seconds:
        rclpy.spin_once(node, timeout_sec=0.05)
except KeyboardInterrupt:        # Ctrl+C: stop early and finish the file
    print(f"stopped after {time.time() - t0:.1f} s")

if st["file"] is None:
    print("no introspection data received (is a controller active? are the names published?)")
    sys.exit(1)
if use_mean and st["win"] is not None:           # the last, shorter window is written too: the end of the recording is not lost
    flush_window(st["win_last_stamp"] if st.get("win_last_stamp") else st["last"] or st["t_first"], st.get("win_pv") or pose.snapshot())
st["file"].close()
finalize(st["paths"][-1])
n = st["n"]
dt = (st["last"] - st["t_first"]) / max(1, n - 1) * 1000
mode = "every 1 kHz sample" if period <= 0 else (f"one row every {period:g} s, " + ("window mean" if use_mean else "instantaneous"))
print(f"recorded {n} rows ({mode}), mean row period {dt:.3f} ms, -> {', '.join(st['paths'])}"
      + (f"  ({st['skipped']} rows skipped: the names of a new column set had not arrived yet)" if st["skipped"] else ""))
