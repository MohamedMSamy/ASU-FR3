#!/usr/bin/env python3
"""safety_gate.py -- the one node between every tool and the controllers (archive/docs/SAFETY_GATE.md). Started by the stack in every mode.

  any tool -> /target_pose  -> [gate] -> /target_pose_safe  -> cartesian / joint impedance controllers
  any tool -> /target_joint -> [gate] -> /target_joint_safe -> (the controllers read only the *_safe topics: config/controllers*.yaml)

Cartesian targets, in order: sanity (NaN, quaternion norm, frame) -> WORKSPACE clamp (lab_config.py, radial, the same in sim and real)
-> speed limit of the output (any step becomes a ramp) -> lead limit (at most max_lead_pos / max_lead_rot from the MEASURED pose, so the
spring force stays <= k x lead). Joint targets: sanity -> joint range minus a margin -> lead limit from the measured joints.

States: PASS (nothing changed) / LIMITING (a clamp or limit is active) / HOLD (no fresh measured pose or no input: nothing new forwarded)
/ TRIPPED (output frozen at the last safe target, joint targets not forwarded, stiffness set to GATE["safe_stiffness"]; only
`./fr3 gate reset` clears it). A TRIP comes from: a joint faster than joint_speed_fraction of its limit (the controller is going
unstable), the measured TCP outside the workspace by trip_margin, the external force estimate above force_trip on any axis
or a joint's external torque above ext_torque_trip (3 samples; below the real arm's 20 N collision reflex, so the gate stops first; on
such a trip the output target is moved to the MEASURED pose and joints, so the arm stops pushing), a stiffness above its ceiling (STIFFNESS_CEILING; the "vr"
row while a VR node publishes), or a second publisher on a target topic.

Also:
  * idle sync: while no CRISP motion controller is active (the joint trajectory controller holds or moves the arm), the gate publishes
    the MEASURED pose and joints on the *_safe topics (10 Hz), so a controller switched on later starts from where the arm is, not from
    an old target. Tool targets are not forwarded meanwhile (no controller would follow them).
  * trajectory guard: while the joint trajectory controller is active the gate reads its reference (controller_state) and, on a
    reference outside the joint ranges minus joint_margin, faster than joint_speed_fraction of the joint limit, or with its TCP (forward
    kinematics of the reference, pinocchio on /robot_description) outside the WORKSPACE, TRIPS and cancels every trajectory goal (the
    controller then holds where it is, at the edge). Any other trip while it is active cancels the goals too.
  * a publisher other than the gate on /target_pose_safe or /target_joint_safe TRIPS (it would bypass every check).

Trajectories: goals go to the gate's action /safety_gate/follow_joint_trajectory (FollowJointTrajectory, the same
messages), which checks the WHOLE path before the arm moves (sampled every 10 ms the way the controller interpolates it, from the
joints now: joint ranges minus joint_margin, joint speeds, the TCP in the workspace on every 3rd sample and the last), then forwards it
to the trajectory controller and relays feedback, cancel and result. A refused goal aborts with the reason in error_string. While
TRIPPED only a goal that ends at READY_Q (homing, 08) is accepted. A goal sent straight to the controller (not through the gate) or a
publisher on its joint_trajectory topic TRIPS and is cancelled. The runtime trajectory guard above stays as the second check, and
keeps cancelling a bad reference while TRIPPED too. A reference outside the joint margin or the workspace is allowed while it is not
further out than the arm (it leads the arm back in).

RViz: /safety_gate/workspace_markers (MarkerArray, transient local, 1 Hz) draws the WORKSPACE as a wireframe in `base`: green, red
while TRIPPED (config/asu_fr3.rviz shows it with the raw and the safe target).

If the gate dies, the controllers receive nothing new and hold the last target. Status: /safety_gate/status (JSON string, 10 Hz);
events: data/logs/gate_<mode>_<time>.csv (one row per state change or new kind of limit, flushed). Every limit is in lab_config.GATE.
"""
import csv
import json
import os
import sys
import time

import numpy as np

for d in ("/ws_override/config", "/opt/asu_fr3/config", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config")):
    if os.path.isfile(os.path.join(d, "lab_config.py")):
        sys.path.insert(0, d)
        break
import lab_config as C  # noqa: E402

import rclpy  # noqa: E402
from geometry_msgs.msg import PoseStamped, WrenchStamped  # noqa: E402
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue  # noqa: E402
from action_msgs.srv import CancelGoal  # noqa: E402
from action_msgs.msg import GoalStatus, GoalStatusArray  # noqa: E402
from control_msgs.action import FollowJointTrajectory  # noqa: E402
from rclpy.action import ActionClient, ActionServer, CancelResponse  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.qos import qos_profile_action_status_default  # noqa: E402
from trajectory_msgs.msg import JointTrajectory  # noqa: E402
from control_msgs.msg import JointTrajectoryControllerState  # noqa: E402
from controller_manager_msgs.srv import ListControllers  # noqa: E402
from rcl_interfaces.srv import GetParameters, SetParameters  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data  # noqa: E402
from scipy.spatial.transform import Rotation, Slerp  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from visualization_msgs.msg import Marker, MarkerArray  # noqa: E402
from geometry_msgs.msg import Point  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

G = dict(C.GATE)      # live copy: TIGHTER values may be set with ros2 param set /safety_gate <name> <value> (never looser than lab_config)
# Hold integrator (2026-12-04, OFF by default): at standstill the hand settles short of the target by (joint friction / stiffness), 4.5 mm at 900 N/m on the
# real arm. While the target stands still the gate integrates that error and sends target + I, so the spring force grows until the friction breaks away.
# ros2 param set /safety_gate hold_ki 0.5 (1/s) switches it on; 0 = off. Bounded: |I| <= hold_imax per axis, integrates only inside the hold regime
# (target still for hold_wait, error < hold_emax), reset whenever the target moves more than hold_move_tol, the result stays inside the workspace and the
# lead limit. Position only. G["hold_*"] below are the defaults; the caps live in lab_config.GATE (hold_ki_max, hold_imax).
G["hold_ki"] = 0.0
G["hold_ki_rot"] = 0.0          # the same for the orientation (rotation vector of the error, world frame); hold_amax / hold_adead / hold_aemax / hold_move_tol_rot in lab_config.GATE
TUNABLE = ("max_lead_pos", "max_lead_rot", "max_lin_speed", "max_ang_speed", "max_lin_decel", "max_joint_lead", "joint_speed_fraction",
           "force_trip", "ext_torque_trip")      # ROS parameters of the gate: can be LOWERED at run time, never raised above lab_config
CTRL = "/" + C.CARTESIAN_CONTROLLER
K_NAMES = [f"task.k_pos_{a}" for a in "xyz"] + [f"task.k_rot_{a}" for a in "xyz"]
OSC_NAME = "use_operational_space"
JN = C.JOINT_NAMES
JTC = "joint_trajectory_controller"
CRISP = (C.CARTESIAN_CONTROLLER, C.JOINT_CONTROLLER, "gravity_compensation")   # the controllers that read the *_safe topics
SAFE_TOPICS = ("target_pose_safe", "target_joint_safe")
LO = C.HEAT_GUARD["joint_lower"] + G["joint_margin"]
HI = C.HEAT_GUARD["joint_upper"] - G["joint_margin"]
VMAX = C.HEAT_GUARD["joint_speed_limit"]
RANGE_LO, RANGE_HI = C.HEAT_GUARD["joint_lower"], C.HEAT_GUARD["joint_upper"]   # the hard joint ranges (the model's)


def unit(v):
    n = np.linalg.norm(v)
    return v / n if n > 0 else v


def toward(a: Rotation, b: Rotation, max_angle: float):
    """Rotation from a towards b by at most max_angle [rad]; (result, limited?)."""
    ang = float(np.linalg.norm((b * a.inv()).as_rotvec()))
    if ang <= max_angle or ang == 0.0:
        return b, False
    return Slerp([0.0, 1.0], Rotation.concatenate([a, b]))(max_angle / ang), True


class Gate(Node):
    def __init__(self):
        super().__init__("safety_gate")
        self.mode = os.environ.get("CRISP_LAB_MODE", "sim")
        self.state, self.reason = "HOLD", "starting"
        self.raw = None             # last valid raw target (pos, Rotation, time)
        self.v_raw = np.zeros(3)    # the raw target's velocity, estimated per message (the braking follower uses it)
        self.raw_j = None           # last valid raw joint target (q, time)
        self.out = None             # last output target (pos, Rotation)
        self.meas = None            # measured TCP (pos, Rotation, time)
        self.ws_armed = False       # the workspace trip is armed once the measured TCP has been inside the workspace (start-up readings
        self.meas_outside = False   # can be wrong for a moment); before that an outside TCP only holds
        self.q = self.dq = None     # measured joints
        self.q_armed = False        # the joint-range watch is armed once every joint has been inside its margin
        self.t_out = None
        self.over = np.zeros(7, int)
        self.k = None               # last read stiffness (k_pos max, k_rot max)
        self.count = {k: 0 for k in ("forwarded", "dropped", "clip_workspace", "clip_speed", "clip_lead", "clip_joint_range",
                                     "clip_joint_lead", "trips", "idle_sync", "traj_cancel",
                                     "traj_goals", "traj_refused", "traj_bypass")}
        self.traj_check_ms = None   # how long the last whole-path check took
        self.own_goals = set()      # goal ids the gate forwarded to the trajectory controller
        self.seen_goals = {}        # other goal ids seen executing on the controller -> first time seen
        self.t_cancel_tripped = 0.0
        self.active = None          # names of the active controllers (None until the controller manager answered)
        self.t_sync = 0.0
        self.last_logged = {}
        self.max_dq_frac = 0.0

        logdir = os.environ.get("FR3_LOG_DIR", "/home/ros/data/logs")
        os.makedirs(logdir, exist_ok=True)
        self.evpath = os.path.join(logdir, f"gate_{self.mode}_{time.strftime('%Y%m%d_%H%M%S')}.csv")
        self.evfile = open(self.evpath, "w", newline="")
        self.ev = csv.writer(self.evfile)
        self.ev.writerow(["t", "state", "event", "detail"])

        rel = QoSProfile(depth=1)
        self.pub_pose = self.create_publisher(PoseStamped, "target_pose_safe", rel)
        self.pub_joint = self.create_publisher(JointState, "target_joint_safe", rel)
        self.pub_status = self.create_publisher(String, "safety_gate/status", 10)
        self.pub_ws = self.create_publisher(MarkerArray, "safety_gate/workspace_markers",
                                            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.ws_lines = self.workspace_lines()
        self.create_timer(1.0, self.publish_workspace)
        # best effort subscriptions accept both reliable and best-effort publishers
        self.create_subscription(PoseStamped, "target_pose", self.on_target, qos_profile_sensor_data)
        self.create_subscription(JointState, "target_joint", self.on_target_joint, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "current_pose", self.on_pose, qos_profile_sensor_data)
        self.create_subscription(JointState, C.JOINT_STATE_TOPIC, self.on_joints, qos_profile_sensor_data)
        # external load estimate (Franka's, or the sim plugin's emulation of it): the force trip
        self.ext_bad = {"force": 0, "torque": 0}     # consecutive samples over the limit, per signal (they arrive interleaved)
        self.ext_peak = 0.0
        self.ext_f, self.ext_t, self.ext_tf, self.ext_tt = None, None, None, None   # filtered force / torques and their last time
        self.create_subscription(WrenchStamped, "/franka_robot_state_broadcaster/external_wrench_in_stiffness_frame", self.on_ext_wrench,
                                 qos_profile_sensor_data)
        self.create_subscription(JointState, "/franka_robot_state_broadcaster/external_joint_torques", self.on_ext_torques,
                                 qos_profile_sensor_data)
        self.create_subscription(JointTrajectoryControllerState, f"/{JTC}/controller_state", self.on_jtc, qos_profile_sensor_data)
        self.jtc_bad = ""           # what is wrong with the trajectory controller's current reference ("" = nothing)
        self.fk = None              # (pinocchio model, data, TCP frame id, q index per arm joint) once /robot_description arrived
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/robot_description", self.on_description, latched)
        self.cancel_cli = self.create_client(CancelGoal, f"/{JTC}/follow_joint_trajectory/_action/cancel_goal")
        # their own (reentrant) group: a goal's execute coroutine waits seconds for the result, and in the node's default
        # (mutually exclusive) group that wait would block every other callback of the gate
        grp = ReentrantCallbackGroup()
        self.jtc_ac = ActionClient(self, FollowJointTrajectory, f"/{JTC}/follow_joint_trajectory", callback_group=grp)
        self.traj_srv = ActionServer(self, FollowJointTrajectory, "safety_gate/follow_joint_trajectory", self.execute_traj,
                                     cancel_callback=self.cancel_traj, callback_group=grp)
        self.fwd = {}               # our goal handle id -> the forwarded goal handle
        self.create_subscription(GoalStatusArray, f"/{JTC}/follow_joint_trajectory/_action/status", self.on_jtc_status,
                                 qos_profile_action_status_default)
        self.create_service(Trigger, "safety_gate/reset", self.on_reset)
        for k in TUNABLE:
            self.declare_parameter(k, float(G[k]))
        self.declare_parameter("hold_ki", 0.0)
        self.declare_parameter("hold_ki_rot", 0.0)
        for k in C.HOLD_RANGE:
            self.declare_parameter(k, float(G[k]))
        self.hold_i, self.hold_ref, self.hold_t0 = np.zeros(3), None, None
        self.hold_ir, self.hold_rref, self.hold_rt0 = np.zeros(3), None, None
        self.k_row = "scripts"
        self.osc = False
        self.add_on_set_parameters_callback(self.on_params)
        self.get_cli = self.create_client(GetParameters, CTRL + "/get_parameters")
        self.set_cli = self.create_client(SetParameters, CTRL + "/set_parameters")
        self.cm_cli = self.create_client(ListControllers, "/controller_manager/list_controllers")
        self.joint_ctrl_active = False   # the joint lead limit applies only while the joint impedance controller runs (for the
                                         # Cartesian one, target_joint is just the nullspace posture, often far from the joints)
        self.create_timer(0.01, self.step)          # 100 Hz output
        self.create_timer(0.1, self.publish_status)
        self.create_timer(1.0, self.watch_slow)     # stiffness and publishers
        self.create_timer(0.25, self.poll_controllers)
        self.create_timer(0.1, self.watch_bypass)
        w = C.WORKSPACE
        self.event("start", f"workspace r {w['r_min']}..{w['r_max']} az {w['az_min_deg']}..{w['az_max_deg']} z {w['z_min']}..{w['z_max']} "
                   f"reach {w['reach']}; lead {G['max_lead_pos']} m / {G['max_lead_rot']} rad; speed {G['max_lin_speed']} m/s; "
                   f"ceilings {C.STIFFNESS_CEILING}; events {self.evpath}", force=True)

    # ------------------------------------------------------------------ bookkeeping
    def event(self, kind, detail, force=False, level="info"):
        now = time.time()
        if not force and now - self.last_logged.get(kind, 0.0) < 1.0:
            return
        self.last_logged[kind] = now
        self.ev.writerow([f"{now:.3f}", self.state, kind, detail])
        self.evfile.flush()
        msg = f"[gate] {self.state} {kind}: {detail}"
        lg = self.get_logger()
        if level == "error":           # one call site per severity (rclpy refuses a changing severity at one call site)
            lg.error(msg)
        elif level == "warn":
            lg.warning(msg)
        else:
            lg.info(msg)

    def set_state(self, s, reason):
        if s != self.state:
            old = self.state
            self.state, self.reason = s, reason
            self.event("state", f"{old} -> {s} ({reason})", force=True, level="error" if s == "TRIPPED" else "info")
        else:
            self.reason = reason

    def trip(self, reason, unload=False):
        if self.state == "TRIPPED":
            return
        self.count["trips"] += 1
        self.set_state("TRIPPED", reason)
        if unload and self.meas is not None:
            # a force trip: freeze the output at the MEASURED pose and joints, not at the last target (a target inside the table would keep
            # the arm pressing, up to safe_stiffness x max_lead_pos = 15 N)
            self.out = (self.meas[0].copy(), self.meas[1])
            self.publish_pose(*self.out)
            if self.q is not None:
                self.publish_joint(self.q)
        self.set_stiffness(*G["safe_stiffness"])
        if self.active is not None and JTC in self.active:
            self.cancel_trajectories()

    def cancel_trajectories(self):
        if not self.cancel_cli.service_is_ready():
            self.event("traj_cancel", "trajectory cancel service not ready: goals NOT cancelled", force=True, level="error")
            return
        self.cancel_cli.call_async(CancelGoal.Request())      # zero goal id and stamp: cancel every goal
        self.count["traj_cancel"] += 1
        self.event("traj_cancel", f"all {JTC} goals cancelled: the arm holds where it is", force=True, level="warn")

    def idle(self):
        """True while no controller that reads the *_safe topics is active (and the controller list is known)."""
        return self.active is not None and not any(c in self.active for c in CRISP)

    def on_params(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for p in params:
            if p.name in ("hold_ki", "hold_ki_rot"):
                cap = C.GATE["hold_ki_max"] if p.name == "hold_ki" else C.GATE["hold_ki_rot_max"]
                if not (0.0 <= float(p.value) <= cap + 1e-12):
                    return SetParametersResult(successful=False, reason=f"{p.name} must be in [0, {cap}] (lab_config.GATE)")
                continue
            if p.name in C.HOLD_RANGE:
                lo_, hi_ = C.HOLD_RANGE[p.name]
                if not (lo_ <= float(p.value) <= hi_):
                    return SetParametersResult(successful=False, reason=f"{p.name} must be in [{lo_}, {hi_}] (lab_config.HOLD_RANGE)")
                continue
            if p.name not in TUNABLE:
                continue
            v = float(p.value)
            if not (0.0 < v <= C.GATE[p.name] + 1e-12):
                self.event("param", f"{p.name} {v} refused: only tighter than lab_config ({C.GATE[p.name]}) is allowed live", force=True, level="warn")
                return SetParametersResult(successful=False, reason=f"only 0 < value <= {C.GATE[p.name]} (lab_config.GATE)")
        for p in params:
            if p.name in ("hold_ki", "hold_ki_rot"):
                G[p.name] = float(p.value)
                if float(p.value) == 0.0:
                    (self.hold_i if p.name == "hold_ki" else self.hold_ir)[:] = 0.0
                self.event("param", f"{p.name} = {float(p.value)}", force=True, level="warn")
            elif p.name in C.HOLD_RANGE or p.name in TUNABLE:
                G[p.name] = float(p.value)
                self.event("param", f"{p.name} = {float(p.value)}", force=True, level="warn")
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------------ inputs
    def on_pose(self, m):
        p = m.pose.position
        o = m.pose.orientation
        self.meas = (np.array([p.x, p.y, p.z]), Rotation.from_quat([o.x, o.y, o.z, o.w]), time.monotonic())
        d = float(np.linalg.norm(self.meas[0] - C.clamp_to_workspace(self.meas[0])))
        self.meas_outside = d > G["trip_margin"]
        if not self.meas_outside and not self.ws_armed:
            self.ws_armed = True
            self.event("armed", f"measured TCP {np.round(self.meas[0], 3).tolist()} inside the workspace: workspace trip armed", force=True)
        elif self.meas_outside and not self.ws_armed:
            self.event("not_armed", f"measured TCP {np.round(self.meas[0], 3).tolist()} is {d * 1000:.0f} mm outside the workspace "
                       "before it was ever inside (start-up reading, or the arm starts outside): holding, not tripping", level="warn")
        elif self.meas_outside:
            self.trip(f"measured TCP {np.round(self.meas[0], 3).tolist()} is {d * 1000:.0f} mm outside the workspace "
                      f"({C.workspace_violation(self.meas[0])})")

    def _ext_check(self, kind, over, what):
        if self.state == "TRIPPED":
            return
        self.ext_bad[kind] = self.ext_bad[kind] + 1 if over else 0
        if self.ext_bad[kind] >= 3:
            self.ext_bad[kind] = 0
            self.trip(f"external load: {what} (the real arm's own reflex stops at about 20 N)", unload=True)

    @staticmethod
    def _lowpass(prev, t_prev, x):
        now = time.monotonic()
        if prev is None or t_prev is None:
            return x, now
        a = min(1.0, (now - t_prev) / (G["ext_filter_s"] + 1e-9))
        return prev + a * (x - prev), now

    def on_ext_wrench(self, m):
        f = np.array([m.wrench.force.x, m.wrench.force.y, m.wrench.force.z])
        if not np.all(np.isfinite(f)):
            return
        self.ext_f, self.ext_tf = self._lowpass(self.ext_f, self.ext_tf, f)
        f = self.ext_f
        a = float(np.abs(f).max())
        self.ext_peak = max(self.ext_peak, a)
        self._ext_check("force", a > G["force_trip"], f"force {np.round(f, 1).tolist()} N ({G['ext_filter_s'] * 1000:.0f} ms filter), limit {G['force_trip']:g} N per axis")

    def on_ext_torques(self, m):
        idx = {n: i for i, n in enumerate(m.name)}
        if not all(n in idx for n in JN) or len(m.effort) < len(m.name):
            return
        t = np.array([m.effort[idx[n]] for n in JN])
        if not np.all(np.isfinite(t)):
            return
        self.ext_t, self.ext_tt = self._lowpass(self.ext_t, self.ext_tt, t)
        t = self.ext_t
        j = int(np.argmax(np.abs(t)))
        self._ext_check("torque", abs(t[j]) > G["ext_torque_trip"], f"joint {j + 1} external torque {t[j]:+.1f} N m, limit {G['ext_torque_trip']:g}")

    def on_joints(self, m):
        idx = {n: i for i, n in enumerate(m.name)}
        if not all(n in idx for n in JN) or len(m.velocity) < len(m.name):
            return
        self.q = np.array([m.position[idx[n]] for n in JN])
        self.dq = np.array([m.velocity[idx[n]] for n in JN])
        frac = np.abs(self.dq) / VMAX
        self.max_dq_frac = max(self.max_dq_frac, float(frac.max()))   # largest since start or reset
        near = (self.q < RANGE_LO + G["joint_trip_margin"]) | (self.q > RANGE_HI - G["joint_trip_margin"])
        if not self.q_armed:          # armed once all joints were seen inside (a start-up reading of zeros puts j4 and j6 'at the range')
            self.q_armed = not np.any(near)
        elif np.any(near):
            j = int(np.argmax(near))
            self.trip(f"joint {j + 1} at {self.q[j]:+.3f} rad, within {G['joint_trip_margin']} rad of its range "
                      f"{RANGE_LO[j]:+.3f}..{RANGE_HI[j]:+.3f} (bring it back with 08)")
        self.over = np.where(frac > G["joint_speed_fraction"], self.over + 1, 0)
        if np.any(self.over >= 3) and self.q_armed and self.ws_armed:   # armed once the state was valid (start-up readings can be wrong)
            j = int(np.argmax(frac))
            self.trip(f"joint {j + 1} at {self.dq[j]:+.2f} rad/s, above {G['joint_speed_fraction']:.0%} of its limit {VMAX[j]:.2f} "
                      "(the controller is going unstable)")

    def on_description(self, m):
        try:
            import pinocchio as pin
            model = pin.buildModelFromXML(m.data)
            fid = model.getFrameId(C.TARGET_FRAME)
            if fid >= model.nframes:
                raise ValueError("no fr3_hand_tcp frame")
            idx = [model.joints[model.getJointId(n)].idx_q for n in JN]
            self.fk = (pin, model, model.createData(), fid, idx)
            self.event("fk", f"forward kinematics ready ({model.nq} joints): trajectory references are checked against the workspace", force=True)
        except Exception as exc:  # noqa: BLE001
            self.event("fk", f"no forward kinematics ({exc}): trajectory references are checked for ranges and speeds only", force=True, level="warn")

    def ref_tcp(self, q):
        pin, model, data, fid, idx = self.fk
        full = pin.neutral(model)
        full[idx] = q
        pin.framesForwardKinematics(model, data, full)
        return np.array(data.oMf[fid].translation)

    def on_jtc(self, m):
        if self.active is None or JTC not in self.active:
            self.jtc_bad = ""
            return
        idx = {n: i for i, n in enumerate(m.joint_names)}
        if not all(n in idx for n in JN) or len(m.reference.positions) < len(m.joint_names):
            return
        q = np.array([m.reference.positions[idx[n]] for n in JN])
        if len(m.feedback.positions) == len(m.joint_names):
            fb = np.array([m.feedback.positions[idx[n]] for n in JN])
            if np.any(np.abs(q - fb) > 0.5):   # not a real reference (seen at start-up: j1 48 rad); real tracking is never 0.5 rad off
                self.event("jtc_ignored", f"trajectory reference {np.round(q, 2).tolist()} is far from the joints {np.round(fb, 2).tolist()}: "
                           "sample ignored", level="warn")
                return
        bad = []
        out = (q < LO) | (q > HI)
        if self.q is not None:                # outside the margin is allowed while not further out than the joint (leading it back in)
            out &= ((q < LO) & (q < self.q - 0.005)) | ((q > HI) & (q > self.q + 0.005))
        if np.any(out):
            j = int(np.argmax(out))
            bad.append(f"joint {j + 1} reference {q[j]:+.3f} rad outside {LO[j]:+.3f}..{HI[j]:+.3f} (range minus {G['joint_margin']})")
        if self.fk is not None:
            p = self.ref_tcp(q)
            d = float(np.linalg.norm(p - C.clamp_to_workspace(p))) if C.workspace_violation(p) else 0.0
            d_arm = float(np.linalg.norm(self.meas[0] - C.clamp_to_workspace(self.meas[0]))) if (self.meas is not None and C.workspace_violation(self.meas[0])) else 0.0
            # more than 5 mm out is allowed only while the reference is NOT further out than the arm (it leads the arm back in: 08 from an
            # arm resting outside). Only a fixed 1 mm slack: an allowance that grew with the arm would let an outward trajectory through.
            if d > 0.005 and d > d_arm + 0.001:
                bad.append(f"reference TCP {np.round(p, 3).tolist()} {d * 1000:.0f} mm outside the workspace ({C.workspace_violation(p)})")
        if len(m.reference.velocities) == len(m.joint_names):
            v = np.abs(np.array([m.reference.velocities[idx[n]] for n in JN])) / VMAX
            if np.any(v > G["joint_speed_fraction"]):
                j = int(np.argmax(v))
                bad.append(f"joint {j + 1} reference speed {v[j] * VMAX[j]:.2f} rad/s above {G['joint_speed_fraction']:.0%} of {VMAX[j]:.2f}")
        self.jtc_bad = "; ".join(bad)
        if bad and self.state != "TRIPPED":
            self.trip("trajectory: " + "; ".join(bad))
        elif bad and time.monotonic() - self.t_cancel_tripped > 0.5:   # already TRIPPED: no new trip, but the goal must still stop
            self.t_cancel_tripped = time.monotonic()
            self.event("traj_tripped", "bad trajectory reference while TRIPPED: " + "; ".join(bad), force=True, level="error")
            self.cancel_trajectories()

    # ------------------------------------------------------------------ trajectory goals (whole-path check, then forwarded)
    def check_trajectory(self, tr):
        """'' if the trajectory is safe from the joints now, else why not. Sampled every 10 ms as the controller interpolates it
        (from the current joints to the first point, then point to point: cubic with velocities, linear without)."""
        if self.q is None:
            return "no joint state yet"
        idx = {n: i for i, n in enumerate(tr.joint_names)}
        if not all(n in idx for n in JN):
            return f"the trajectory must name all of {', '.join(JN)}"
        if not tr.points:
            return "no points"
        T, Q, V = [0.0], [self.q.copy()], [np.zeros(7)]
        withvel = True
        for k, pt in enumerate(tr.points):
            t = pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9
            if len(pt.positions) != len(tr.joint_names):
                return f"point {k}: {len(pt.positions)} positions for {len(tr.joint_names)} joints"
            q = np.array([pt.positions[idx[n]] for n in JN])
            if not np.all(np.isfinite(q)):
                return f"point {k}: NaN or inf"
            if t <= T[-1] + 1e-6:
                if k == 0 and t <= 1e-6 and np.abs(q - self.q).max() < 0.01:
                    continue                  # a first point at the joints now, at time 0: the controller's own start
                return f"point {k}: time {t:.3f} s does not increase (from the joints now the first point needs a time > 0)"
            withvel &= len(pt.velocities) == len(tr.joint_names)
            T.append(t)
            Q.append(q)
            V.append(np.array([pt.velocities[idx[n]] for n in JN]) if len(pt.velocities) == len(tr.joint_names) else np.zeros(7))
        T, Q, V = np.array(T), np.array(Q), np.array(V)
        if len(T) < 2:
            return ""
        ts = np.append(np.arange(0.0, T[-1], 0.01), T[-1])
        seg = np.clip(np.searchsorted(T, ts, side="right") - 1, 0, len(T) - 2)
        h = (T[seg + 1] - T[seg])[:, None]
        u = ((ts - T[seg])[:, None]) / h
        if withvel:                           # cubic Hermite, as the controller's spline with positions and velocities
            h00, h10, h01, h11 = 2 * u ** 3 - 3 * u ** 2 + 1, u ** 3 - 2 * u ** 2 + u, -2 * u ** 3 + 3 * u ** 2, u ** 3 - u ** 2
            S = h00 * Q[seg] + h10 * h * V[seg] + h01 * Q[seg + 1] + h11 * h * V[seg + 1]
        else:
            S = Q[seg] + u * (Q[seg + 1] - Q[seg])
        lo_ok = np.minimum(LO, self.q - 0.005)        # outside the margin only where the joint already is (leading it back in)
        hi_ok = np.maximum(HI, self.q + 0.005)
        bad = (S < lo_ok) | (S > hi_ok)
        if bad.any():
            i, j = np.argwhere(bad)[0]
            return f"joint {j + 1} at {S[i, j]:+.3f} rad at t {ts[i]:.2f} s, outside {LO[j]:+.3f}..{HI[j]:+.3f} (range minus {G['joint_margin']})"
        if len(ts) > 1:
            vel = np.abs(np.diff(S, axis=0)) / np.maximum(np.diff(ts), 1e-6)[:, None] / VMAX
            if vel.max() > G["joint_speed_fraction"]:
                i, j = np.unravel_index(int(np.argmax(vel)), vel.shape)
                return (f"joint {j + 1} at {vel[i, j] * VMAX[j]:.2f} rad/s at t {ts[i]:.2f} s, above {G['joint_speed_fraction']:.0%} "
                        f"of {VMAX[j]:.2f}")
        if self.fk is not None:
            d_arm = float(np.linalg.norm(self.meas[0] - C.clamp_to_workspace(self.meas[0]))) if self.meas is not None else 0.0
            for i in sorted(set(range(0, len(ts), 3)) | {len(ts) - 1}):
                p = self.ref_tcp(S[i])
                if C.workspace_violation(p):
                    d = float(np.linalg.norm(p - C.clamp_to_workspace(p)))
                    if d > 0.005 and d > d_arm + 0.001:
                        return f"TCP {np.round(p, 3).tolist()} at t {ts[i]:.2f} s is {d * 1000:.0f} mm outside the workspace ({C.workspace_violation(p)})"
        return ""

    def cancel_traj(self, gh):
        f = self.fwd.get(bytes(gh.goal_id.uuid))
        if f is not None:
            f.cancel_goal_async()
        return CancelResponse.ACCEPT

    async def execute_traj(self, gh):
        R = FollowJointTrajectory.Result
        goal = gh.request
        self.count["traj_goals"] += 1
        t0 = time.perf_counter()
        why = ""
        if self.active is None or JTC not in self.active:
            why = f"{JTC} is not active"
        elif self.state == "TRIPPED":
            last = goal.trajectory.points[-1] if goal.trajectory.points else None
            idx = {n: i for i, n in enumerate(goal.trajectory.joint_names)}
            if last is None or not all(n in idx for n in JN) or \
                    np.abs(np.array([last.positions[idx[n]] for n in JN]) - C.READY_Q).max() > 0.05:
                why = "the gate is TRIPPED: only a trajectory to READY_Q (homing, 08) is accepted"
        if not why:
            why = self.check_trajectory(goal.trajectory)
        self.traj_check_ms = round((time.perf_counter() - t0) * 1000, 2)
        if why:
            self.count["traj_refused"] += 1
            self.event("traj_refused", why, force=True, level="warn")
            gh.abort()
            return R(error_code=R.INVALID_GOAL, error_string="safety gate: " + why)
        self.event("traj_goal", f"{len(goal.trajectory.points)} points checked in {self.traj_check_ms} ms: forwarded", force=True)
        if not self.jtc_ac.server_is_ready():
            gh.abort()
            return R(error_code=R.INVALID_GOAL, error_string=f"safety gate: {JTC} action server not ready")
        fh = await self.jtc_ac.send_goal_async(goal, feedback_callback=lambda f: gh.publish_feedback(f.feedback))
        if not fh.accepted:
            gh.abort()
            return R(error_code=R.INVALID_GOAL, error_string=f"safety gate: {JTC} rejected the goal")
        key = bytes(gh.goal_id.uuid)
        self.own_goals.add(bytes(fh.goal_id.uuid))
        self.fwd[key] = fh
        if gh.is_cancel_requested:
            fh.cancel_goal_async()
        res = await fh.get_result_async()
        self.fwd.pop(key, None)
        if res.status == GoalStatus.STATUS_SUCCEEDED:
            gh.succeed()
        elif res.status == GoalStatus.STATUS_CANCELED:
            gh.canceled()
        else:
            gh.abort()
        return res.result

    def on_jtc_status(self, m):
        now = time.monotonic()
        live = set()
        for st in m.status_list:
            u = bytes(st.goal_info.goal_id.uuid)
            if st.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING) and u not in self.own_goals:
                live.add(u)
                self.seen_goals.setdefault(u, now)
        self.seen_goals = {u: t for u, t in self.seen_goals.items() if u in live}

    def watch_bypass(self):
        """A goal executing on the trajectory controller that the gate did not forward (0.3 s grace: its accept can arrive before
        ours), or a publisher on the controller's trajectory topic: that path skips the whole-path check."""
        now = time.monotonic()
        late = [u for u, t in self.seen_goals.items() if now - t > 0.3 and u not in self.own_goals]
        if late:
            self.count["traj_bypass"] += 1
            self.seen_goals.clear()
            why = f"a trajectory goal was sent straight to /{JTC}, not through /safety_gate/follow_joint_trajectory"
            if self.state == "TRIPPED":
                self.event("traj_bypass", why + ": cancelled", force=True, level="error")
                self.cancel_trajectories()
            else:
                self.trip(why)
        pubs = [i.node_namespace.rstrip('/') + '/' + i.node_name for i in self.get_publishers_info_by_topic(f"/{JTC}/joint_trajectory")]
        if pubs:
            self.trip(f"{', '.join(pubs)} publishes on /{JTC}/joint_trajectory: that bypasses the trajectory check")
            if self.state == "TRIPPED" and self.active is not None and JTC in self.active:
                self.cancel_trajectories()

    def sane_frame(self, frame):
        return frame in ("", C.BASE_FRAME, "/" + C.BASE_FRAME)

    def on_target(self, m):
        p, o = m.pose.position, m.pose.orientation
        v = np.array([p.x, p.y, p.z, o.x, o.y, o.z, o.w])
        why = ""
        if not np.all(np.isfinite(v)):
            why = "NaN or inf"
        elif abs(np.linalg.norm(v[3:]) - 1.0) > 1e-3:
            why = f"quaternion norm {np.linalg.norm(v[3:]):.4f}"
        elif not self.sane_frame(m.header.frame_id):
            why = f"frame '{m.header.frame_id}' is not '{C.BASE_FRAME}'"
        if why:
            self.count["dropped"] += 1
            self.event("dropped", f"target_pose: {why}", level="warn")
            return
        now = time.monotonic()
        if self.raw is not None and now - self.raw[2] > 1e-3:   # the target's own velocity, per MESSAGE (a 50 Hz stream seen by a 100 Hz
            vr = (v[:3] - self.raw[0]) / (now - self.raw[2])      # tick looks like 0 / 2v; per message it is v)
            if np.linalg.norm(vr) > 1.5 * G["max_lin_speed"] or now - self.raw[2] > 0.2:
                vr = np.zeros(3)                                  # a jump (or the first message after a pause): the target now stands still
            if np.linalg.norm(v[:3] - self.raw[0]) < 1e-6:
                self.v_raw = np.zeros(3)                          # the same position again: stopped NOW (a fading estimate overshot by 6 mm)
            else:
                self.v_raw = 0.5 * self.v_raw + 0.5 * vr
        else:
            self.v_raw = np.zeros(3)
        self.raw = (v[:3], Rotation.from_quat(v[3:]), now)

    def on_target_joint(self, m):
        idx = {n: i for i, n in enumerate(m.name)}
        if not all(n in idx for n in JN) or len(m.position) < len(m.name):
            self.count["dropped"] += 1
            self.event("dropped", "target_joint: not all 7 joints named", level="warn")
            return
        q = np.array([m.position[idx[n]] for n in JN])
        if not np.all(np.isfinite(q)):
            self.count["dropped"] += 1
            self.event("dropped", "target_joint: NaN or inf", level="warn")
            return
        self.raw_j = (q, time.monotonic(), m)
        self.forward_joint()

    # ------------------------------------------------------------------ output
    def step(self):
        now = time.monotonic()
        if self.meas is None or now - self.meas[2] > G["pose_max_age"]:
            if self.state != "TRIPPED":
                self.set_state("HOLD", "no fresh measured pose")
            return
        if self.meas_outside and not self.ws_armed:
            if self.state != "TRIPPED":
                self.set_state("HOLD", "measured TCP outside the workspace before it was ever inside (bring it in with 08 home)")
            self.out, self.t_out = None, None
            return
        if self.idle():                       # nothing follows the *_safe topics: keep them at the measured state
            self.out, self.t_out = None, None
            if now - self.t_sync >= 0.1:
                self.t_sync = now
                self.publish_pose(self.meas[0], self.meas[1])
                if self.q is not None:
                    self.publish_joint(self.q)
                self.count["idle_sync"] += 1
            if self.state != "TRIPPED":
                self.set_state("HOLD", "no CRISP controller active: the *_safe targets follow the measured arm")
            return
        if self.state == "TRIPPED":
            if self.out is not None:          # keep the frozen target fresh (the controller would hold it anyway)
                self.publish_pose(*self.out)
            return
        if self.raw is None or now - self.raw[2] > 0.5:
            self.set_state("HOLD", "no target input")
            self.out, self.t_out = None, None     # the next input engages again from the measured pose
            return
        if self.out is None:                  # engage: start from the measured pose, then ramp
            self.out = (self.meas[0].copy(), self.meas[1])
            self.t_out = now

        dt = float(np.clip(now - (self.t_out or now), 0.001, 0.05))
        self.t_out = now
        limits = []

        tgt = C.clamp_to_workspace(self.raw[0])
        if np.linalg.norm(tgt - self.raw[0]) > 1e-6:
            limits.append("workspace")
            self.count["clip_workspace"] += 1
            self.event("clip_workspace", f"raw {np.round(self.raw[0], 3).tolist()} -> {np.round(tgt, 3).tolist()} "
                       f"({C.workspace_violation(self.raw[0])})", level="warn")
        rot = self.raw[1]

        # Position follower with braking: follow the target's own velocity, and close the remaining gap no faster than the
        # output can stop at max_lin_decel. A target that stands still (a clamped edge, a jump) is reached decelerating instead of at
        # full speed, which overshoots an edge (15 mm at 0.45 m/s and 300 N/m) and trips the gate.
        vmax, adec = G["max_lin_speed"], G["max_lin_decel"]
        v_tgt = self.v_raw if ("workspace" not in limits and now - self.raw[2] < 0.06) else np.zeros(3)   # clamped or no fresh message: still
        e = tgt - self.out[0]
        d = float(np.linalg.norm(e))
        v = v_tgt + unit(e) * min(vmax, float(np.sqrt(2.0 * adec * d)))
        if np.linalg.norm(v) > vmax:
            v = unit(v) * vmax
        step = v * dt
        if float(np.linalg.norm(step)) >= d:
            step = e                                       # never run ahead of the newest target received (no prediction past it):
                                                           # a target that stops dead is then never overshot
        new = C.clamp_to_workspace(self.out[0] + step)     # the output never leaves the workspace, braking or not
        if float(np.linalg.norm(tgt - new)) > 0.001:
            limits.append("speed")
        tgt = new
        rot, lim = toward(self.out[1], rot, G["max_ang_speed"] * dt)
        if lim:
            limits.append("speed")
        if "speed" in limits:
            self.count["clip_speed"] += 1

        lead = tgt - self.meas[0]
        if np.linalg.norm(lead) > G["max_lead_pos"]:
            tgt = self.meas[0] + unit(lead) * G["max_lead_pos"]
            limits.append("lead")
        rot, lim = toward(self.meas[1], rot, G["max_lead_rot"])
        if lim or "lead" in limits:
            if "lead" not in limits:
                limits.append("lead")
            self.count["clip_lead"] += 1
            self.event("clip_lead", f"target {np.linalg.norm(self.raw[0] - self.meas[0]) * 1000:.0f} mm from the hand: limited to "
                       f"{G['max_lead_pos'] * 1000:.0f} mm / {G['max_lead_rot']} rad", level="warn")

        self.out = (tgt, rot)
        hp, hr = self.hold_offset(tgt, rot, now, dt)
        self.publish_pose(hp, hr)
        self.count["forwarded"] += 1
        self.set_state("LIMITING" if limits else "PASS", ",".join(limits) if limits else "")

    def hold_offset(self, tgt, rot, now, dt):
        """(position, orientation) of the target + the integrated hold corrections (see the comment at G["hold_ki"]); the target itself when an
        integrator is off or not in the hold regime. The orientation correction is Exp(I) * target, I the integrated rotation-vector error."""
        pos = self._hold_pos(tgt, now, dt)
        return pos, self._hold_rot(rot, now, dt)

    def _hold_rot(self, rot, now, dt):
        ki = G["hold_ki_rot"]
        if ki <= 0.0 or self.meas is None:
            self.hold_ir[:] = 0.0
            self.hold_rref = None
            return rot
        if self.hold_rref is None or float((rot * self.hold_rref.inv()).magnitude()) > G["hold_move_tol_rot"]:
            self.hold_rref, self.hold_rt0 = rot, now
            self.hold_ir[:] = 0.0
            return rot
        if now - self.hold_rt0 >= G["hold_wait"]:                    # the target orientation has stood still
            e = (rot * self.meas[1].inv()).as_rotvec()
            if float(np.linalg.norm(e)) < G["hold_aemax"]:
                for i in range(3):
                    if abs(e[i]) > G["hold_adead"]:
                        self.hold_ir[i] = float(np.clip(self.hold_ir[i] + ki * e[i] * dt, -G["hold_amax"], G["hold_amax"]))
        out = Rotation.from_rotvec(self.hold_ir) * rot
        out, _ = toward(self.meas[1], out, G["max_lead_rot"])
        return out

    def _hold_pos(self, tgt, now, dt):
        ki = G["hold_ki"]
        if ki <= 0.0 or self.meas is None:
            self.hold_i[:] = 0.0
            self.hold_ref = None
            return tgt
        if self.hold_ref is None or float(np.linalg.norm(tgt - self.hold_ref)) > G["hold_move_tol"]:
            self.hold_ref, self.hold_t0 = tgt.copy(), now          # a new target: restart, forget the old correction
            self.hold_i[:] = 0.0
            return tgt
        if now - self.hold_t0 >= G["hold_wait"]:
            e = tgt - self.meas[0]
            if float(np.linalg.norm(e)) < G["hold_emax"]:
                for i in range(3):
                    if abs(e[i]) > G["hold_deadband"]:
                        self.hold_i[i] = float(np.clip(self.hold_i[i] + ki * e[i] * dt, -G["hold_imax"], G["hold_imax"]))
        out = C.clamp_to_workspace(tgt + self.hold_i)
        lead = out - self.meas[0]
        if float(np.linalg.norm(lead)) > G["max_lead_pos"]:
            out = self.meas[0] + unit(lead) * G["max_lead_pos"]
        return out

    def publish_pose(self, p, r):
        m = PoseStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = C.BASE_FRAME
        m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in p)
        x, y, z, w = r.as_quat()
        m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = float(x), float(y), float(z), float(w)
        self.pub_pose.publish(m)

    def forward_joint(self):
        if self.state == "TRIPPED" or self.q is None or self.idle():
            return
        q, _, msg = self.raw_j
        out = np.clip(q, LO, HI)
        if np.any(out != q):
            self.count["clip_joint_range"] += 1
            self.event("clip_joint_range", f"raw {np.round(q, 3).tolist()} kept {G['joint_margin']} rad inside the range", level="warn")
        lead = out - self.q
        big = (np.abs(lead) > G["max_joint_lead"]) & self.joint_ctrl_active
        if np.any(big):
            out = np.where(big, self.q + np.sign(lead) * G["max_joint_lead"], out)
            self.count["clip_joint_lead"] += 1
            self.event("clip_joint_lead", f"joint target {np.round(np.abs(lead).max(), 3)} rad from the joint: limited to "
                       f"{G['max_joint_lead']} rad", level="warn")
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = list(JN)
        m.position = [float(v) for v in out]
        if len(msg.velocity) == len(msg.name):
            idx = {n: i for i, n in enumerate(msg.name)}
            m.velocity = [float(msg.velocity[idx[n]]) for n in JN]
        if len(msg.effort) == len(msg.name):
            idx = {n: i for i, n in enumerate(msg.name)}
            m.effort = [float(msg.effort[idx[n]]) for n in JN]
        self.pub_joint.publish(m)

    def publish_joint(self, q):
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = list(JN)
        m.position = [float(v) for v in q]
        self.pub_joint.publish(m)

    # ------------------------------------------------------------------ slow watches
    def watch_slow(self):
        if self.fk is not None and self.q is not None and self.meas is not None and not getattr(self, "fk_checked", False):
            self.fk_checked = True    # once: the forward kinematics must give the measured TCP (same model, same base frame)
            d = float(np.linalg.norm(self.ref_tcp(self.q) - self.meas[0])) * 1000
            self.event("fk_check", f"forward kinematics vs measured TCP: {d:.2f} mm", force=True, level="info" if d < 2.0 else "warn")
        names = []
        for topic in ("target_pose", "target_joint"):
            infos = self.get_publishers_info_by_topic(topic)
            names += [i.node_name for i in infos]
            if len(infos) > 1:
                self.trip(f"{len(infos)} publishers on /{topic}: {', '.join(i.node_namespace.rstrip('/') + '/' + i.node_name for i in infos)}")
        vr = any(G["vr_node_pattern"] in n.lower() for n in names)
        for topic in SAFE_TOPICS:
            other = [i.node_namespace.rstrip('/') + '/' + i.node_name for i in self.get_publishers_info_by_topic(topic)
                     if i.node_name != self.get_name()]
            if other:
                self.trip(f"{', '.join(other)} publishes on /{topic}: that bypasses the gate")
        if self.get_cli.service_is_ready():
            fut = self.get_cli.call_async(GetParameters.Request(names=K_NAMES + [OSC_NAME]))
            fut.add_done_callback(lambda f, vr=vr: self.check_k(f, vr))

    def poll_controllers(self):
        if self.cm_cli.service_is_ready():
            self.cm_cli.call_async(ListControllers.Request()).add_done_callback(self.on_controllers)

    def on_controllers(self, fut):
        try:
            cs = fut.result().controller
        except Exception:  # noqa: BLE001
            return
        act = {c.name for c in cs if c.state == "active"}
        if self.active is not None and act != self.active:
            self.event("controllers", f"active: {', '.join(sorted(act & (set(CRISP) | {JTC}))) or 'none of ours'}", force=True)
        self.active = act
        self.joint_ctrl_active = C.JOINT_CONTROLLER in act

    def check_k(self, fut, vr):
        try:
            res = fut.result().values
            vals = [v.double_value for v in res[:6]]
            self.osc = bool(res[6].bool_value) if len(res) > 6 else False
        except Exception:  # noqa: BLE001
            return
        if len(vals) != 6:
            return
        kp, kr = max(vals[:3]), max(vals[3:])
        self.k = (kp, kr)
        row = "osc" if self.osc else ("vr" if vr else "scripts")
        self.k_row = row
        cp, cr = C.STIFFNESS_CEILING[row]
        if kp > cp + 1e-6 or kr > cr + 1e-6:
            self.trip(f"stiffness {kp:g}/{kr:g} above the {row} ceiling {cp:g}/{cr:g} (lab_config.STIFFNESS_CEILING)")

    def set_stiffness(self, kp, kr):
        if not self.set_cli.service_is_ready():
            self.event("stiffness", "controller parameter service not ready: stiffness NOT lowered", force=True, level="error")
            return
        ps = [Parameter(name=n, value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(kp if "pos" in n else kr)))
              for n in K_NAMES]
        self.set_cli.call_async(SetParameters.Request(parameters=ps))
        self.event("stiffness", f"set to {kp:g}/{kr:g}", force=True, level="warn")

    def on_reset(self, req, res):
        if self.state != "TRIPPED":
            res.success, res.message = True, f"not tripped (state {self.state})"
            return res
        why = []
        if self.meas is None:
            why.append("no measured pose")
        elif np.linalg.norm(self.meas[0] - C.clamp_to_workspace(self.meas[0])) > G["trip_margin"]:
            why.append("the TCP is still outside the workspace")
        if self.dq is not None and np.any(np.abs(self.dq) / VMAX > G["joint_speed_fraction"]):
            why.append("a joint is still fast")
        if self.q is not None and np.any((self.q < RANGE_LO + G["joint_trip_margin"]) | (self.q > RANGE_HI - G["joint_trip_margin"])):
            why.append("a joint is still at its range: bring it back with 08 first")
        if self.k is not None:
            cp, cr = C.STIFFNESS_CEILING[self.k_row]
            if self.k[0] > cp + 1e-6 or self.k[1] > cr + 1e-6:
                why.append("the stiffness is still above the ceiling")
        for topic in ("target_pose", "target_joint"):
            if self.count_publishers(topic) > 1:
                why.append(f"still more than one publisher on /{topic}")
        for topic in SAFE_TOPICS:
            if any(i.node_name != self.get_name() for i in self.get_publishers_info_by_topic(topic)):
                why.append(f"something other than the gate still publishes on /{topic}")
        if self.jtc_bad:
            why.append(f"the trajectory controller holds a reference outside the limits ({self.jtc_bad[:80]}): bring the arm back with 08 first")
        if why:
            res.success, res.message = False, "reset refused: " + "; ".join(why)
            self.event("reset", res.message, force=True, level="warn")
            return res
        self.out, self.t_out, self.over[:] = None, None, 0
        self.set_state("HOLD", "reset: the next target starts from the measured pose")
        res.success, res.message = True, "reset: output restarts from the measured pose"
        return res

    def workspace_lines(self):
        """Segments (pairs of points) outlining the WORKSPACE: radius r_min..r_max(z) about the base axis, azimuth az_min..az_max,
        z_min..z_max, r_max(z) cut by the reach sphere around the shoulder. Slices at several heights, the corners joined."""
        w = C.WORKSPACE
        sh, reach = np.asarray(w["shoulder"], float), float(w["reach"])
        az = np.radians(np.linspace(w["az_min_deg"], w["az_max_deg"], 40))
        def r_out(z):
            dz = z - sh[2]
            return min(w["r_max"], float(np.sqrt(max(reach ** 2 - dz ** 2, 0.0))))
        zs = np.linspace(w["z_min"], w["z_max"], 7)
        P = lambda r, a, z: (r * np.cos(a), r * np.sin(a), z)  # noqa: E731
        seg = []
        for z in zs:
            ro = r_out(z)
            if ro <= w["r_min"]:
                continue
            for r in (w["r_min"], ro):                                   # inner and outer arc at this height
                seg += [(P(r, a0, z), P(r, a1, z)) for a0, a1 in zip(az[:-1], az[1:])]
            for a in (az[0], az[-1]):                                    # the two azimuth edges
                seg.append((P(w["r_min"], a, z), P(ro, a, z)))
        zf = np.linspace(w["z_min"], w["z_max"], 30)                     # vertical edges, the outer ones following the reach cut
        for a in (az[0], az[-1]):
            for rf in (lambda z: w["r_min"], r_out):
                seg += [(P(rf(z0), a, z0), P(rf(z1), a, z1)) for z0, z1 in zip(zf[:-1], zf[1:]) if r_out(z0) > w["r_min"]]
        return seg

    def publish_workspace(self):
        m = Marker()
        m.header.frame_id = C.BASE_FRAME
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = "workspace", 0, Marker.LINE_LIST, Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = 0.003
        tripped = self.state == "TRIPPED"
        m.color.r, m.color.g, m.color.b, m.color.a = (1.0, 0.15, 0.1, 0.9) if tripped else (0.2, 0.85, 0.35, 0.6)
        for a, b in self.ws_lines:
            m.points += [Point(x=float(a[0]), y=float(a[1]), z=float(a[2])), Point(x=float(b[0]), y=float(b[1]), z=float(b[2]))]
        t = Marker()
        t.header = m.header
        t.ns, t.id, t.type, t.action = "workspace", 1, Marker.TEXT_VIEW_FACING, Marker.ADD
        w = C.WORKSPACE
        t.pose.position.x, t.pose.position.z = float(w["r_max"]) * 0.8, float(w["z_max"]) + 0.05
        t.pose.orientation.w = 1.0
        t.scale.z = 0.03
        t.color = m.color
        t.text = f"workspace (gate {self.state})"
        self.pub_ws.publish(MarkerArray(markers=[m, t]))

    def publish_status(self):
        s = dict(state=self.state, reason=self.reason, counts=self.count, stiffness=self.k, max_dq_frac=round(self.max_dq_frac, 3),
                 active=sorted(self.active & (set(CRISP) | {JTC})) if self.active is not None else None,
                 traj_check_ms=self.traj_check_ms)
        if self.meas is not None:
            s["tcp"] = np.round(self.meas[0], 4).tolist()
        if G["hold_ki"] > 0.0:
            s["hold_i_mm"] = np.round(self.hold_i * 1000, 2).tolist()
        if G["hold_ki_rot"] > 0.0:
            s["hold_i_deg"] = np.round(np.degrees(self.hold_ir), 3).tolist()
        if self.out is not None and self.raw is not None:
            s["out_minus_raw_mm"] = round(float(np.linalg.norm(self.out[0] - self.raw[0])) * 1000, 1)
        self.pub_status.publish(String(data=json.dumps(s)))


def main():
    rclpy.init()
    n = Gate()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.evfile.close()


if __name__ == "__main__":
    main()
