"""lab_common.py  --  helpers shared by every script in scripts/.

You normally do not edit this.  Settings live in lab_config.py.

Key ideas
  * connect()   builds a crisp_py Robot (or a FakeRobot if CRISP_LAB_FAKE=1)
  * session()   connect + safety confirmation + controller switch + optional CSV log,
                and ALWAYS leaves the robot holding its current pose when the script ends
  * ramp_to / stream   smooth target streaming at 50 Hz, with the safety box enforced
  * Logger      100 Hz CSV of pose, target, joints, velocities, joint efforts
"""
from __future__ import annotations

import argparse
import csv
import datetime
import json
import os
import signal
import sys
import threading
import time
from contextlib import contextmanager

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

import lab_config as C

FAKE = os.environ.get("CRISP_LAB_FAKE", "0") == "1"

if FAKE:
    from lab_fake import Pose  # noqa: F401
else:
    try:
        from crisp_py.utils.geometry import Pose  # noqa: F401
    except ImportError:
        # No ROS/crisp_py on this machine: fine for --dry-run checks.  connect() will fail loudly
        # if you try to talk to a robot without them.
        from lab_fake import Pose  # noqa: F401


# ----------------------------------------------------------------------------
# Geometry helpers
# ----------------------------------------------------------------------------
def make_pose(pos, yaw_deg: float = 0.0) -> Pose:
    """Hand pointing down, rotated `yaw_deg` about the vertical (base z) axis."""
    rot = Rotation.from_euler("z", yaw_deg, degrees=True) * C.DOWN
    return Pose(np.asarray(pos, dtype=float), rot)


def down_angle_deg(rot: Rotation) -> float:
    """Angle between the tool z axis and straight down, degrees."""
    z = rot.apply([0.0, 0.0, 1.0])
    return float(np.degrees(np.arccos(np.clip(-z[2], -1.0, 1.0))))


def orientation_error_deg(a: Rotation, b: Rotation) -> float:
    """Smallest rotation angle between two orientations, degrees."""
    return float(np.degrees((a.inv() * b).magnitude()))


def error_axes(cur_pos, cur_rot: Rotation, tgt_pos, tgt_rot: Rotation):
    """Error per axis, in the base frame: target minus current.

    Returns (dp, dr): dp = target - current position in mm (x, y, z); dr = the rotation that takes the current orientation
    to the target, as a rotation vector in degrees about the base x, y, z axes. Positive dp_x means the hand is still short
    of the target along +x; positive dr_z means it still has to turn counter-clockwise about +z (seen from above).
    """
    dp = (np.asarray(tgt_pos, dtype=float) - np.asarray(cur_pos, dtype=float)) * 1000.0
    dr = np.degrees((tgt_rot * cur_rot.inv()).as_rotvec())
    return dp, dr


def check_bounds(p) -> None:
    """Refuse a point outside the WORKSPACE of lab_config.py (one radial region for sim and real)."""
    p = np.asarray(p, dtype=float)
    why = C.workspace_violation(p)
    if why:
        raise ValueError(f"point {np.round(p, 3)} is outside the workspace ({why}; mode={C.MODE}). Edit WORKSPACE in lab_config.py if intended.")


START_SLACK = 0.015   # m: a path may START this far outside the workspace (an arm resting just past an edge, e.g. after the gate
                      # clamped it at 300/15) as long as it never goes further out and, once inside, stays inside


def outside_by(p) -> float:
    """How far a point is outside the WORKSPACE [m]; 0 inside."""
    p = np.asarray(p, dtype=float)
    if not C.workspace_violation(p):     # inside is decided by the workspace test itself (the clamp's iterations leave ~1e-12 m)
        return 0.0
    return max(float(np.linalg.norm(p - C.clamp_to_workspace(p))), 1e-9)


def check_path(points, what: str = "path") -> None:
    """Refuse a whole path BEFORE anything moves. The WORKSPACE is not convex (inner radius, reach sphere): a straight line between two
    allowed points can leave it, so every point of the path is checked, not just its ends or its bounding box. The first point may
    be up to START_SLACK outside (see there)."""
    pts = np.asarray(points, dtype=float).reshape(-1, 3)
    if not len(pts):
        return
    d0 = outside_by(pts[0])
    if d0 > START_SLACK:
        raise ValueError(f"{what} starts {d0 * 1000:.0f} mm outside the workspace at {np.round(pts[0], 3)} "
                         f"({C.workspace_violation(pts[0])}); bring the arm in first (./fr3 run {C.MODE} 08)")
    worst, came_in = d0, d0 == 0.0
    for i, p in enumerate(pts[1:], 1):
        d = outside_by(p)
        if d == 0.0:
            came_in = True
            continue
        if came_in or d > worst + 1e-6:
            raise ValueError(f"{what} leaves the workspace at point {i} of {len(pts)}, {np.round(p, 3)} ({C.workspace_violation(p)}); "
                             f"nothing was moved. Edit WORKSPACE in lab_config.py if intended.")
        worst = d


def _smooth(u: float) -> float:
    """Minimum-jerk time scaling 0..1."""
    return 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5


# ----------------------------------------------------------------------------
# Connecting
# ----------------------------------------------------------------------------
def connect(timeout: float = 10.0):
    """Return a ready robot object."""
    if FAKE:
        from lab_fake import FakeRobot
        print("[lab] FAKE robot (CRISP_LAB_FAKE=1): no ROS, no sim.")
        return FakeRobot()
    import rclpy
    from crisp_py.robot import Robot
    from crisp_py.robot.robot_config import FrankaConfig
    from rclpy.signals import SignalHandlerOptions

    if not rclpy.ok():
        # Ctrl+C must raise KeyboardInterrupt and leave ROS running. With rclpy's default handler it shuts ROS down at once and the
        # hold target of session() below is never published (measured: the controller kept the last streamed target).
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    cfg = FrankaConfig(
        joint_names=C.JOINT_NAMES,
        target_frame=C.TARGET_FRAME,
        base_frame=C.BASE_FRAME,
        current_joint_topic=C.JOINT_STATE_TOPIC,
        use_tf_pose=False,
    )
    r = Robot(namespace="", robot_config=cfg)
    r.wait_until_ready(timeout=timeout)
    _attach_effort_listener(r)
    return r


def _attach_effort_listener(r) -> None:
    """crisp_py does not expose joint efforts, so listen to the joint-state topic ourselves."""
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState

    r._lab_effort = np.full(len(C.JOINT_NAMES), np.nan)

    def cb(msg):
        e = np.full(len(C.JOINT_NAMES), np.nan)
        for name, val in zip(msg.name, msg.effort):
            if name in C.JOINT_NAMES:
                e[C.JOINT_NAMES.index(name)] = val
        r._lab_effort = e

    r.node.create_subscription(JointState, C.JOINT_STATE_TOPIC, cb, qos_profile_sensor_data)


def hold(r) -> None:
    """Make the controller hold wherever the arm is right now (pose and joint targets)."""
    prev = getattr(r, "_lab_gate_check", False)
    r._lab_gate_check = False         # holding must work even after a trip (restored after: hold() also runs at every controller switch)
    try:
        r.set_target(pose=r.end_effector_pose)
        r.set_target_joint(r.joint_values)
    except Exception as exc:  # noqa: BLE001
        print(f"[lab] could not set hold target: {exc}")
    finally:
        r._lab_gate_check = prev


GATE_TRAJ_ACTION = "/safety_gate/follow_joint_trajectory"


def send_trajectory(r, q_goal, T: float, timeout: float = 10.0) -> None:
    """Move the joints to q_goal in T seconds on the joint_trajectory_controller, THROUGH the safety gate (it checks the whole path
    first; a goal sent straight to the controller trips the gate). Blocks until done. Ctrl-C cancels the goal: the arm stops where it
    is. Raises RuntimeError with the gate's reason if the goal is refused."""
    if FAKE:
        r.home(np.asarray(q_goal, dtype=float))
        return
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionClient
    from trajectory_msgs.msg import JointTrajectoryPoint
    ac = getattr(r, "_lab_traj_ac", None)
    if ac is None:                      # one client per session, kept (removing entities while crisp_py spins its node is unsafe)
        ac = r._lab_traj_ac = ActionClient(r.node, FollowJointTrajectory, GATE_TRAJ_ACTION)
    if not ac.wait_for_server(timeout_sec=timeout):
        raise RuntimeError(f"no {GATE_TRAJ_ACTION}: is the safety gate running? (./fr3 gate {C.MODE})")
    g = FollowJointTrajectory.Goal()
    g.trajectory.joint_names = list(C.JOINT_NAMES)
    pt = JointTrajectoryPoint()
    pt.positions = [float(x) for x in q_goal]
    pt.velocities = [0.0] * len(C.JOINT_NAMES)
    pt.time_from_start = Duration(sec=int(T), nanosec=int((T - int(T)) * 1e9))
    g.trajectory.points = [pt]

    def wait(fut, t):
        t0 = time.monotonic()
        while not fut.done():
            if time.monotonic() - t0 > t:
                raise RuntimeError(f"no answer from {GATE_TRAJ_ACTION} within {t:.0f} s")
            time.sleep(0.01)
        return fut.result()

    gh = wait(ac.send_goal_async(g), timeout)
    if not gh.accepted:
        raise RuntimeError("the safety gate rejected the trajectory goal")
    try:
        res = wait(gh.get_result_async(), T + 30.0)
    except KeyboardInterrupt:
        gh.cancel_goal_async()          # the controller stops where the arm is
        time.sleep(1.0)
        raise
    if res.result.error_code != 0 or res.status != 4:   # 4 = STATUS_SUCCEEDED
        raise RuntimeError(res.result.error_string or f"trajectory ended with status {res.status}, error code {res.result.error_code}")


def settle_target(r, pose=None, secs: float = 1.0) -> None:
    """Publish `pose` (default: the current pose) as the Cartesian target repeatedly for `secs` seconds.

    hold() sends the target once; a single best-effort message right before the script exits can be missed,
    and the controller then keeps an older target (it jumps there when it is switched on).  Repeating it for a
    second makes sure the latched target is this one.
    """
    pose = pose if pose is not None else r.end_effector_pose
    n = max(1, int(round(secs * C.PUBLISH_HZ)))
    t0 = time.perf_counter()
    for k in range(1, n + 1):
        r.set_target(pose=pose)
        _sleep_until(t0 + k / C.PUBLISH_HZ)


MOTION_CONTROLLERS = ["cartesian_impedance_controller", "joint_impedance_controller",
                      "gravity_compensation", "joint_trajectory_controller"]


def list_controllers(r):
    """[(name, state)] from the controller manager, or None if the answer is garbled.

    In the old stack the client (pixi, humble) differed from the stack (jazzy) and the ListControllers reply changed
    between the two, giving blank names ("string data is not null-terminated").  This image runs both on jazzy, but
    the check is kept: it returns None if the answer is garbled instead of wrong data.
    """
    try:
        lst = r.controller_switcher_client.get_controller_list()
    except Exception:  # noqa: BLE001
        return None
    out = [(c.name, c.state) for c in lst]
    if not out or any((not n) or (st not in ("active", "inactive", "unconfigured", "finalized")) for n, st in out):
        return None
    return out


def verify_active(name: str) -> None:
    """Independently check that `name` is really the active motion controller.

    After the switch (sent without reading the list, see ensure_controller) this asks the controller
    manager with `ros2 control list_controllers`.  Raises if `name` is not active or another motion
    controller still is.  If the check itself cannot run (timeout) it only warns.  Skip it with
    CRISP_LAB_NO_VERIFY=1.
    """
    if FAKE or os.environ.get("CRISP_LAB_NO_VERIFY", "0") == "1":
        return
    import re
    import subprocess

    try:
        out = subprocess.run(["ros2", "control", "list_controllers"], capture_output=True, text=True, timeout=30).stdout
    except Exception as exc:  # noqa: BLE001
        print(f"[lab] WARNING: could not verify the active controller ({exc}); run `./fr3 ctl` yourself")
        return
    states = {}
    for line in re.sub(r"\x1b\[[0-9;]*m", "", out).splitlines():
        parts = line.split()
        if len(parts) >= 3 and parts[-1] in ("active", "inactive", "unconfigured", "finalized"):
            states[parts[0]] = parts[-1]
    if not states:
        print(f"[lab] WARNING: could not read the controller list via ros2 control; verify by hand")
        return
    if states.get(name) != "active":
        raise RuntimeError(f"{name} is NOT active after the switch (state: {states.get(name)}). "
                           f"Controller states: {states}")
    others = [c for c in MOTION_CONTROLLERS if c != name and states.get(c) == "active"]
    if others:
        raise RuntimeError(f"more than one motion controller is active: {[name] + others}")
    print(f"[lab] verified via ros2 control: {name} is the only active motion controller")


def ensure_controller(r, name: str) -> None:
    """Make `name` the active motion controller (other motion controllers get deactivated).

    Targets are synced to the current state FIRST, so the controller never sees a stale
    target at the instant it activates.  If the controller list can be read (same ROS
    distro on both sides) crisp_py's normal switch is used.  If it is garbled (humble client
    vs jazzy stack, see list_controllers) we send the switch request without looking at the
    list: deactivate every other known motion controller, activate `name`, BEST_EFFORT.
    """
    hold(r)
    time.sleep(0.3)
    # The old (humble) client could not decode this stack's ListControllers reply and printed rcutils errors, so:
    # switch without reading the list, then verify with `ros2 control list_controllers`.
    # Set CRISP_LAB_READ_LIST=1 to use crisp_py's normal switch when client and stack versions match (untested here).
    if os.environ.get("CRISP_LAB_READ_LIST", "0") == "1" and list_controllers(r) is not None:
        r.controller_switcher_client.switch_controller(name)
    else:
        others = [c for c in MOTION_CONTROLLERS if c != name]
        ok = r.controller_switcher_client._switch_controller(others, [name])
        if not ok:
            raise RuntimeError(f"switch to {name} failed; check `./fr3 ctl` and `./fr3 logs`")
        time.sleep(0.5)
        verify_active(name)
    time.sleep(0.5)
    hold(r)
    print(f"[lab] active motion controller: {name}")


def controller_params(r, which: str = "cartesian") -> dict:
    """Read the controller's ROS parameters (best effort)."""
    client = (r.cartesian_controller_parameters_client if which == "cartesian"
              else r.joint_controller_parameters_client)
    try:
        values = client.get_parameters(C.SNAPSHOT_PARAMS)
        return dict(zip(C.SNAPSHOT_PARAMS, values))
    except Exception as exc:  # noqa: BLE001
        return {"error": str(exc)}


# ----------------------------------------------------------------------------
# Streaming targets
# ----------------------------------------------------------------------------
def _sleep_until(t_abs: float) -> None:
    dt = t_abs - time.perf_counter()
    if dt > 0:
        time.sleep(dt)


def stream(r, pose_fn, duration: float, hz: float = C.PUBLISH_HZ) -> None:
    """Send pose_fn(t) as the target at `hz` for `duration` seconds. The whole path is computed and checked against the workspace
    first (check_path): a path that leaves it is refused before anything moves, never halfway."""
    n = max(1, int(round(duration * hz)))
    start = getattr(r, "target_pose", None)
    poses = [pose_fn(k / hz) for k in range(1, n + 1)]
    check_path(([start.position] if start is not None else []) + [p.position for p in poses])
    t0 = time.perf_counter()
    for k, pose in enumerate(poses, 1):
        r.set_target(pose=pose)
        _sleep_until(t0 + k / hz)


def ramp_to(r, goal: Pose, lin_speed: float | None = None, ang_speed: float | None = None,
            logger=None, label: str = "") -> float:
    """Move the TARGET smoothly from its current value to `goal`.  Returns the duration."""
    lin_speed = lin_speed or C.LIM["lin_speed"]
    ang_speed = ang_speed or C.LIM["ang_speed"]
    if lin_speed > C.LIM["max_lin_speed"]:
        raise ValueError(f"lin_speed {lin_speed} m/s above cap {C.LIM['max_lin_speed']} (lab_config.py)")
    check_bounds(goal.position)
    start = r.target_pose
    dist = float(np.linalg.norm(goal.position - start.position))
    ang = float((start.orientation.inv() * goal.orientation).magnitude())
    T = max(dist / lin_speed, ang / ang_speed, 0.3)
    slerp = Slerp([0.0, 1.0], Rotation.concatenate([start.orientation, goal.orientation]))
    if logger:
        logger.mark(label or "ramp")

    def fn(t):
        s = _smooth(min(t / T, 1.0))
        return Pose((1 - s) * start.position + s * goal.position, slerp([s])[0])

    stream(r, fn, T)
    r.set_target(pose=goal)
    return T


# ----------------------------------------------------------------------------
# Logging
# ----------------------------------------------------------------------------
class Logger:
    """Samples the robot at C.LOG_HZ in a background thread and writes a CSV on stop()."""

    COLS = (["t", "tag", "stamp"]
            + [f"pos_{a}" for a in "xyz"] + [f"quat_{a}" for a in "xyzw"]
            + [f"tgt_pos_{a}" for a in "xyz"] + [f"tgt_quat_{a}" for a in "xyzw"]
            + ["pos_err_mm", "ang_err_deg", "down_angle_deg"]
            + ["err_x_mm", "err_y_mm", "err_z_mm", "err_rx_deg", "err_ry_deg", "err_rz_deg"]
            + ["f_x_N", "f_y_N", "f_z_N", "m_x_Nm", "m_y_Nm", "m_z_Nm"]
            + [f"q{i}" for i in range(1, 8)] + [f"dq{i}" for i in range(1, 8)]
            + [f"tau_meas{i}" for i in range(1, 8)]
            + [f"tgt_q{i}" for i in range(1, 8)])
    # tgt_qN (2026-11-30): the joint target the script has set (crisp_py's target_joint, what it republishes at 50 Hz), NaN while none
    # is set; on the main log's clock, so joint tests can be replayed offline with exact target timing (optimizer/README.md).
    # Besides COLS the file gets every column `./fr3 rec` records (tau_cmdN, cmd_limitedN, cycles_/missed_<controller>, ...): same names, see lab_columns.py

    def __init__(self, r, name: str, script: str = "", extra_meta: dict | None = None):
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        C.LOG_DIR.mkdir(parents=True, exist_ok=True)
        self.base = C.LOG_DIR / f"{name}_{C.MODE}_{stamp}"
        self.r = r
        self.rows: list[list] = []
        self.extra: list[dict] = []          # per row: the introspection columns (same names as ./fr3 rec)
        self.tap = None
        self.vr = None
        if not FAKE:
            try:
                from lab_columns import IntrospectionTap, PoseTap
                self.tap = IntrospectionTap(r.node)
                self.vr = PoseTap(r.node, names=("vr",))      # raw headset hand pose and buttons; the columns appear only if a headset sent data
            except Exception as exc:  # noqa: BLE001
                print(f"[lab] no introspection columns in the log: {exc}")
        self.tag = ""
        self._stop = threading.Event()
        self._t0 = time.perf_counter()
        self.meta = {
            "name": name, "script": script, "mode": C.MODE, "fake": FAKE,
            "started": stamp, "ros_domain_id": os.environ.get("ROS_DOMAIN_ID"),
            "argv": sys.argv, "controller_params": controller_params(r),
        }
        if extra_meta:
            self.meta.update(extra_meta)
        self._k = self._spring_gains(self.meta["controller_params"])
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    @staticmethod
    def _spring_gains(params: dict):
        """(k_pos[3], k_rot[3]) the controller really uses (the stiffness is clamped at variable_max_stiffness), or None if unknown."""
        try:
            num = lambda key, default=None: default if params.get(key) is None else float(params[key])  # noqa: E731  (None = not readable)
            kp = [num(f"task.k_pos_{a}") for a in "xyz"]
            kr = [num(f"task.k_rot_{a}") for a in "xyz"]
            if None in kp or None in kr:
                return None
            return np.minimum(kp, num("variable_max_stiffness.translational", 900.0)), np.minimum(kr, num("variable_max_stiffness.rotational", 60.0))
        except Exception:  # noqa: BLE001
            return None

    def mark(self, tag: str) -> None:
        self.tag = tag

    def _sample(self) -> list | None:
        r = self.r
        try:
            cur = r.end_effector_pose
            tgt = r.target_pose
            q, dq = r.joint_values, r.joint_velocities
        except Exception:  # noqa: BLE001
            return None
        tau = getattr(r, "_lab_effort", np.full(7, np.nan))
        try:
            tq = np.asarray(r.target_joint, dtype=float).reshape(7)
        except Exception:  # noqa: BLE001  (no joint target set yet)
            tq = np.full(7, np.nan)
        stamp, self._snap = self.tap.snapshot() if self.tap is not None else (None, {})
        if self.vr is not None:
            self._snap = {**self._snap, **dict(zip(self.vr.columns, self.vr.snapshot()))}
        if all(f"{k}{i}" in self._snap for k in ("q", "dq", "tau_meas") for i in range(1, 8)):    # the very sample ./fr3 rec writes
            q, dq, tau = ([self._snap[f"{k}{i}"] for i in range(1, 8)] for k in ("q", "dq", "tau_meas"))
        pos_err = float(np.linalg.norm(cur.position - tgt.position) * 1000.0)
        ang_err = orientation_error_deg(cur.orientation, tgt.orientation)
        dp, dr = error_axes(cur.position, cur.orientation, tgt.position, tgt.orientation)
        # spring force/torque the controller asks for, F = K e and M = K_rot e_rot (an estimate: gains read at the start of the log, error in
        # the base frame while the controller works in the tool frame and clips the error at 0.1 m / 0.5 rad)
        if self._k is None:
            fm = [float("nan")] * 6
        else:
            fm = list(self._k[0] * dp / 1000.0) + list(self._k[1] * np.radians(dr))
        return ([time.perf_counter() - self._t0, self.tag, round(stamp, 6) if stamp is not None else round(time.time(), 6)]
                + list(cur.position) + list(cur.orientation.as_quat())
                + list(tgt.position) + list(tgt.orientation.as_quat())
                + [pos_err, ang_err, down_angle_deg(cur.orientation)]
                + list(dp) + list(dr) + fm
                + list(q) + list(dq) + list(tau) + list(tq))

    def _run(self) -> None:
        period = 1.0 / C.LOG_HZ
        k = 0
        t0 = time.perf_counter()
        while not self._stop.is_set():
            row = self._sample()
            if row is not None:
                self.rows.append(row)
                self.extra.append(self._snap)
            k += 1
            _sleep_until(t0 + k * period)

    def stop(self) -> str:
        self._stop.set()
        self._thread.join(timeout=2.0)
        csv_path = f"{self.base}.csv"
        have = set(self.COLS)         # q, dq and tau_meas come from the joint states already; the rest from the introspection stream
        vr_live = {k for d in self.extra for k, v in d.items() if k.startswith("vr_") and v == v}      # vr_* only if a headset sent data
        extra_cols = []
        for d in self.extra:
            for k in d:
                if k not in have and (not k.startswith("vr_") or k in vr_live):
                    have.add(k)
                    extra_cols.append(k)
        with open(csv_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(self.COLS + extra_cols)
            for row, d in zip(self.rows, self.extra):
                w.writerow(row + [d.get(k, float("nan")) for k in extra_cols])
        with open(f"{self.base}.json", "w") as f:
            json.dump(self.meta, f, indent=2, default=str)
        return csv_path

    def column(self, name: str, tag: str | None = None) -> np.ndarray:
        i = self.COLS.index(name)
        rows = [row for row in self.rows if tag is None or row[1] == tag]
        return np.array([row[i] for row in rows], dtype=float)


# ----------------------------------------------------------------------------
# Script scaffolding
# ----------------------------------------------------------------------------
def add_common_args(ap: argparse.ArgumentParser, controller_switch: bool = True) -> None:
    g = ap.add_argument_group("common")
    g.add_argument("--log", metavar="NAME", default=None,
                   help="write data/logs/NAME_<mode>_<time>.csv (+ .json with controller parameters)")
    g.add_argument("--lin-speed", type=float, default=C.LIM["lin_speed"], help="m/s for ramps")
    g.add_argument("--ang-speed", type=float, default=C.LIM["ang_speed"], help="rad/s for ramps")
    g.add_argument("--yes", action="store_true", help="skip the real-robot confirmation prompt")
    if controller_switch:
        g.add_argument("--no-switch", action="store_true",
                       help="do not switch controllers (use whatever is already active)")


def confirm_real(args) -> None:
    if C.MODE != "real" or FAKE or getattr(args, "yes", False):
        return
    print("\n*** REAL ROBOT MODE ***")
    w = C.WORKSPACE
    print(f"Workspace: r {w['r_min']}..{w['r_max']} m, azimuth {w['az_min_deg']}..{w['az_max_deg']} deg, z {w['z_min']}..{w['z_max']} m, "
          f"reach {w['reach']} m from the shoulder; max ramp speed {C.LIM['max_lin_speed']} m/s")
    print("Check: workspace clear, user stop in hand, FCI/brakes OK, low gains set.")
    if input("Type 'go' to continue: ").strip().lower() != "go":
        print("aborted.")
        sys.exit(1)


def gate_state(r, wait: float = 2.0):
    """The safety gate's status (dict) from /safety_gate/status, or None if none arrives within `wait` s (gate not running)."""
    if FAKE:
        return {"state": "PASS"}
    import json
    import threading
    from std_msgs.msg import String
    st = getattr(r, "_lab_gate", None)
    if st is None:            # subscribe ONCE and keep it: destroying a subscription while crisp_py's thread spins the node can kill
        st = {"got": {}, "ev": threading.Event()}      # that thread (seen 2026-11-27: an exception in _spin_node)

        def cb(m):
            try:
                st["got"] = json.loads(m.data)
                st["ev"].set()
            except ValueError:
                pass
        st["sub"] = r.node.create_subscription(String, "/safety_gate/status", cb, 10)
        r._lab_gate = st
    st["ev"].wait(wait)
    return dict(st["got"]) or None


class GateTripped(RuntimeError):
    """The safety gate tripped while a script was sending targets: nothing reaches the controllers any more, the run is not valid."""


def close(r) -> None:
    """Shut ROS down and give crisp_py's spin thread time to leave spin_once: exiting while it is inside crashed (SIGSEGV, exit 139)."""
    try:
        r.shutdown()
    except Exception:  # noqa: BLE001
        pass
    time.sleep(0.25)


def enforce_gate(r) -> None:
    """From now on every target this script sends first checks the gate's last status (10 Hz): if it TRIPPED, raise GateTripped, so a
    run stops at once with an error instead of finishing 'successfully' with the arm still (found 2026-11-28: a trip on a killed
    script's lingering publisher). hold() bypasses the check."""
    st = getattr(r, "_lab_gate", None)
    if FAKE or st is None or getattr(r, "_lab_enforced", False):
        return
    r._lab_enforced, r._lab_gate_check = True, True
    set_t, set_j = r.set_target, r.set_target_joint

    def chk():
        g = st["got"]
        if r._lab_gate_check and g.get("state") == "TRIPPED":
            raise GateTripped(f"the safety gate TRIPPED during the run ({g.get('reason', '')}): the arm got no new targets, the run is NOT "
                              f"valid. Fix the cause, ./fr3 gate {C.MODE} reset, then run it again.")

    def set_target(*a, **k):
        chk()
        return set_t(*a, **k)

    def set_target_joint(*a, **k):
        chk()
        return set_j(*a, **k)
    r.set_target, r.set_target_joint = set_target, set_target_joint


def check_gate(r) -> None:
    """Refuse to run while the safety gate is TRIPPED: the controllers would get no new target and the script would 'succeed'
    without the arm moving (found in the lab-day rehearsal, 2026-11-27). Warn if the gate is not running at all."""
    g = gate_state(r)
    if g is None:
        close(r)
        raise SystemExit("[lab] no safety gate status (/safety_gate/status): the gate is not running, so nothing would move. "
                         "Restart the stack (stack log: [gate]); 08 still works without it.")
    if g.get("state") == "TRIPPED":
        close(r)
        raise SystemExit(f"[lab] the safety gate is TRIPPED ({g.get('reason', '')}): nothing would move. Fix the cause, then "
                         f"./fr3 gate {C.MODE} reset (to bring the arm back in first: ./fr3 run {C.MODE} 08).")
    enforce_gate(r)


@contextmanager
def session(args, script: str, controller: str | None = C.CARTESIAN_CONTROLLER, allow_tripped: bool = False):
    """connect + confirm + switch controller + logger.

    Normal end: the target is left exactly as the script commanded it (nothing changes, nothing can jump).
    Ctrl+C or an error: the target is set to where the arm is NOW and published for 0.3 s, so the arm stops and holds there.
    A second Ctrl+C during this cleanup is ignored.
    """
    confirm_real(args)
    r = connect()
    if not allow_tripped:
        check_gate(r)
    lg = None
    stop_here = False
    try:
        if controller and not getattr(args, "no_switch", False):
            ensure_controller(r, controller)
        if args.log:
            lg = Logger(r, args.log, script=script)
        yield r, lg
    except KeyboardInterrupt:
        stop_here = True
        print("\n[lab] interrupted: holding current pose.")
    except GateTripped as exc:
        stop_here = True
        print(f"\n[lab] STOPPED: {exc}")
        raise SystemExit(3) from None
    except BaseException:
        stop_here = True
        raise
    finally:
        old_sigint = signal.signal(signal.SIGINT, signal.SIG_IGN)
        if stop_here:
            hold(r)
            time.sleep(0.3)           # about 15 messages at 50 Hz: the controller now holds HERE
        if lg:
            print(f"[lab] log written: {lg.stop()}")
        close(r)
        signal.signal(signal.SIGINT, old_sigint)
