"""Column names and the introspection tap shared by `./fr3 rec` (tools/rec_introspection.py) and the `--log` logger (lab_common.Logger).

Both write the same names for the same values, so a `--log` file and a `rec` file of the same test can be laid side by side. Exception (since 2026-11-25):
`rec` writes its columns in a fixed ORDER (t, q/dq/tau_meas per joint, x,y,z, des_x.., ex.., roll,pitch,yaw relative to hand-down, ...) and names the
TCP position x,y,z / des_x,des_y,des_z instead of pos_x.. / tgt_pos_x..: see the docstring of tools/rec_introspection.py. The `--log` files keep the names below.
  qN, dqN        measured position [rad] and speed [rad/s] of joint N (1 to 7)
  tau_measN      REPORTED torque [N m] (real arm: Franka's measured joint torque, gravity included)
  tau_cmdN       COMMANDED torque [N m]: what the controller sent to the hardware
  cmd_limitedN   1 when that command was clipped to a limit
  cycles_<controller> / missed_<controller>   control cycles run / missed
  rec_*          statistics of the introspection stream itself
  pos_x..z, quat_x..w, tgt_pos_x..z, tgt_quat_x..w   TCP pose (/current_pose) and the target pose (/target_pose) [m, quaternion]
  vr_pos_x..z, vr_quat_x..w   the raw headset hand pose (q2r_right_hand_pose, before scaling and clutch); vr_clutch = press_middle,
                 vr_trigger = press_index (NaN while no headset is connected)
  safe_pos_x..z, safe_quat_x..w   the target the controller actually follows (/target_pose_safe, after the safety gate) [m, quaternion]
  gate_state     safety gate state: 0 PASS, 1 LIMITING, 2 HOLD, 3 TRIPPED (/safety_gate/status, 10 Hz, sample and hold)
  gate_trips, gate_clips   trips since the stack started; target corrections so far (workspace + speed + lead + joint range + joint lead)
  gate_lead_mm   distance between the gate's output and the raw target [mm] (0 when nothing is limited)
  anything else  kept under its controller-manager name (the cartesian_impedance_controller.* columns, if enable_introspection is on)
"""
import re
import threading

NAMES_TOPIC = "/controller_manager/introspection_data/names"
VALUES_TOPIC = "/controller_manager/introspection_data/values"


def friendly(col: str) -> str:
    """Controller-manager column name -> short name (unknown names are returned unchanged)."""
    m = re.fullmatch(r"state_interface\.fr3_joint(\d)/(position|velocity|effort)", col)
    if m:
        return {"position": "q", "velocity": "dq", "effort": "tau_meas"}[m.group(2)] + m.group(1)
    m = re.fullmatch(r"command_interface\.fr3_joint(\d)/effort", col)
    if m:
        return "tau_cmd" + m.group(1)
    m = re.fullmatch(r"command_interface\.fr3_joint(\d)/effort\.is_limited", col)
    if m:
        return "cmd_limited" + m.group(1)
    m = re.fullmatch(r"(.+)\.(total|failed)_triggers", col)
    if m:
        return ("cycles_" if m.group(2) == "total" else "missed_") + m.group(1)
    m = re.fullmatch(r"topic_stats\.~/introspection_data\.(.+)", col)
    if m:
        return "rec_" + m.group(1)
    return col


class IntrospectionTap:
    """Keeps the latest introspection sample (friendly name -> value) of a running stack. Subscribes on the given rclpy node."""

    def __init__(self, node):
        from pal_statistics_msgs.msg import StatisticsNames, StatisticsValues
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        self._lock = threading.Lock()
        self._names = {}          # names_version -> friendly names
        self._latest = {}
        self._stamp = None
        qn = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        qv = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(StatisticsNames, NAMES_TOPIC, self._on_names, qn)
        node.create_subscription(StatisticsNames, NAMES_TOPIC, self._on_names, 10)
        node.create_subscription(StatisticsValues, VALUES_TOPIC, self._on_values, qv)

    def _on_names(self, m):
        self._names[m.names_version] = [friendly(n) for n in m.names]

    def _on_values(self, m):
        names = self._names.get(m.names_version)
        if names and len(names) == len(m.values):
            d = dict(zip(names, m.values))
            with self._lock:
                self._latest, self._stamp = d, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def snapshot(self):
        """(stamp, {name: value}) of the newest sample; (None, {}) if nothing has arrived."""
        with self._lock:
            return self._stamp, dict(self._latest)


class PoseTap:
    """Sample-and-hold of the pose topics, so a row of a 1 kHz recording carries the newest TCP / target / VR values.

    `names` picks the groups: "tcp" (pos_*, quat_* from /current_pose), "target" (tgt_pos_*, tgt_quat_* from /target_pose),
    "vr" (vr_*: the raw headset hand pose and the two buttons), "safe" (safe_pos_*, safe_quat_* from /target_pose_safe), "gate"
    (gate_state, gate_trips, gate_clips, gate_lead_mm from /safety_gate/status), "franka" (theta1..7, the motor-side encoder positions [rad], and
    tau_J_d1..7, the desired link-side torques without gravity [N m], from /franka_robot_state_broadcaster/robot_state; NOT in the default groups:
    only `rec` asks for it; sample-and-hold, so rows repeat the last value between messages), "wrench" (the external wrench estimate, Franka's
    observer on the real arm, MuJoCo's contacts in the sim: extK_fx_N .. extK_mz_Nm in the stiffness frame (the TCP) and extO_* in the base frame,
    from /franka_robot_state_broadcaster/external_wrench_in_{stiffness,base}_frame, and extT1..7, the external joint torques [N m] from
    .../external_joint_torques, joints matched by name; NOT in the default groups: only `rec` asks for it).
    Values not received yet are NaN. snapshot() returns the same tuple
    object until a new message arrives, so a long recording shares it between rows (small memory).
    """
    NAN = float("nan")

    GATE_STATES = {"PASS": 0.0, "LIMITING": 1.0, "HOLD": 2.0, "TRIPPED": 3.0}

    def __init__(self, node, names=("tcp", "target", "vr", "safe", "gate")):
        from geometry_msgs.msg import PoseStamped
        from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data, qos_profile_system_default
        self.columns = []
        self._vals = {}
        self._cache = None
        self._order = []
        best = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)

        def pose_group(prefix, topic, qos):
            cols = [f"{prefix}pos_{a}" for a in "xyz"] + [f"{prefix}quat_{a}" for a in "xyzw"]
            self._order.extend(cols)
            node.create_subscription(PoseStamped, topic, lambda m: self._on_pose(cols, m), qos)

        if "tcp" in names:
            pose_group("", "/current_pose", qos_profile_sensor_data)
        if "target" in names:
            pose_group("tgt_", "/target_pose", best)
        if "vr" in names:
            pose_group("vr_", "q2r_right_hand_pose", qos_profile_system_default)
            self._order.extend(["vr_clutch", "vr_trigger"])
            try:
                from quest2ros.msg import OVR2ROSInputs
                node.create_subscription(OVR2ROSInputs, "q2r_right_hand_inputs", self._on_inputs, qos_profile_system_default)
            except Exception:  # noqa: BLE001  (no quest2ros in this environment: the button columns stay NaN)
                pass
        if "safe" in names:
            pose_group("safe_", "/target_pose_safe", best)
        if "gate" in names:
            from std_msgs.msg import String
            self._order.extend(["gate_state", "gate_trips", "gate_clips", "gate_lead_mm"])
            node.create_subscription(String, "/safety_gate/status", self._on_gate, 10)
        if "franka" in names:
            self._theta_cols = [f"theta{j}" for j in range(1, 8)]
            self._taud_cols = [f"tau_J_d{j}" for j in range(1, 8)]
            self._order.extend(self._theta_cols + self._taud_cols)
            try:
                from franka_msgs.msg import FrankaRobotState
                node.create_subscription(FrankaRobotState, "/franka_robot_state_broadcaster/robot_state", self._on_franka, best)
            except Exception:  # noqa: BLE001  (no franka_msgs in this environment: the theta / tau_J_d columns stay NaN)
                pass
        if "wrench" in names:
            from geometry_msgs.msg import WrenchStamped
            for tag, frame in (("K", "stiffness"), ("O", "base")):
                cols = [f"ext{tag}_{k}" for k in ("fx_N", "fy_N", "fz_N", "mx_Nm", "my_Nm", "mz_Nm")]
                self._order.extend(cols)
                node.create_subscription(WrenchStamped, f"/franka_robot_state_broadcaster/external_wrench_in_{frame}_frame",
                                         lambda m, cols=cols: self._on_wrench(cols, m), qos_profile_sensor_data)
            from sensor_msgs.msg import JointState
            self._ext_t_cols = [f"extT{j}" for j in range(1, 8)]
            self._order.extend(self._ext_t_cols)
            node.create_subscription(JointState, "/franka_robot_state_broadcaster/external_joint_torques", self._on_ext_torques,
                                     qos_profile_sensor_data)
        self.columns = list(self._order)
        self._vals = {c: self.NAN for c in self._order}

    def _on_ext_torques(self, m):
        idx = {n: i for i, n in enumerate(m.name)}
        names = [f"fr3_joint{j}" for j in range(1, 8)]
        if len(m.effort) >= len(m.name) and all(n in idx for n in names):
            self._vals.update(zip(self._ext_t_cols, (m.effort[idx[n]] for n in names)))
            self._cache = None

    def _on_wrench(self, cols, m):
        f, t = m.wrench.force, m.wrench.torque
        self._vals.update(zip(cols, (f.x, f.y, f.z, t.x, t.y, t.z)))
        self._cache = None

    def _on_franka(self, m):
        theta, taud = list(m.measured_joint_motor_state.position), list(m.desired_joint_state.effort)
        if len(theta) >= 7:
            self._vals.update(zip(self._theta_cols, theta[:7]))
        if len(taud) >= 7:
            self._vals.update(zip(self._taud_cols, taud[:7]))
        self._cache = None

    def _on_pose(self, cols, m):
        p, o = m.pose.position, m.pose.orientation
        self._vals.update(zip(cols, (p.x, p.y, p.z, o.x, o.y, o.z, o.w)))
        self._cache = None

    def _on_gate(self, m):
        import json
        try:
            g = json.loads(m.data)
        except ValueError:
            return
        c = g.get("counts", {})
        self._vals["gate_state"] = self.GATE_STATES.get(g.get("state"), self.NAN)
        self._vals["gate_trips"] = float(c.get("trips", self.NAN))
        self._vals["gate_clips"] = float(sum(c.get(k, 0) for k in ("clip_workspace", "clip_speed", "clip_lead", "clip_joint_range", "clip_joint_lead")))
        self._vals["gate_lead_mm"] = float(g.get("out_minus_raw_mm", 0.0))
        self._cache = None

    def _on_inputs(self, m):
        self._vals["vr_clutch"], self._vals["vr_trigger"] = float(m.press_middle), float(m.press_index)
        self._cache = None

    def snapshot(self):
        """Values in the order of `columns` (a tuple, shared until something new arrives)."""
        c = self._cache
        if c is None:
            c = self._cache = tuple(self._vals[k] for k in self._order)
        return c
