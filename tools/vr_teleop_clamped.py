"""vr_teleop.py with ONE addition: the target position is clamped to the WORKSPACE of config/lab_config.py.

Same node, same name (/vr_teleop, so ./fr3 scale still works), same parameters, same features as vr_teleop.py: grip clutch, scales, lead limits,
the B-button reset to home, the hand tilt limit (max_tilt_deg). The only differences:
  * every target_pose is moved into the WORKSPACE of lab_config.py (radial, the same in sim and real) before it is published. If the TCP is outside,
    the safety gate walks the target back at its speed and lead limits (no jump).
  * the tilt limit shrinks near the workspace faces: it is max_tilt_deg (default 20) when the target is at least edge_margin (default 0.05 m) inside the workspace and falls
    linearly to edge_tilt_deg (default 8) at its faces. At the edge of the workspace the hand may therefore tilt less (that is where a hand
    turned toward the robot base made the arm unstable).
The mode (sim or real) comes from CRISP_LAB_MODE, which the stack sets (./fr3 run / vr).
"""

import os
import sys

import rclpy
from rclpy.executors import ExternalShutdownException

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))
import lab_config as C  # noqa: E402
from vr_teleop import VRTeleop  # noqa: E402


class ClampedPublisher:
    """Stands in for VRTeleop.pub: moves the position of each PoseStamped into the WORKSPACE (lab_config.py), then publishes it."""

    def __init__(self, node, pub):
        self.node, self.pub = node, pub

    def publish(self, msg):
        p = msg.pose.position
        raw = [p.x, p.y, p.z]
        why = C.workspace_violation(raw)
        if why:
            p.x, p.y, p.z = (float(v) for v in C.clamp_to_workspace(raw))
            self.node.get_logger().warn(f"target moved into the workspace ({why})", throttle_duration_sec=2.0)
        self.pub.publish(msg)


class ClampedVRTeleop(VRTeleop):
    def __init__(self):
        super().__init__()
        self.pub = ClampedPublisher(self, self.pub)
        self.declare_parameter("edge_margin", 0.05)  # m inside the workspace where the tilt limit starts to shrink
        self.declare_parameter("edge_tilt_deg", 8.0)  # tilt limit at the workspace faces
        w = C.WORKSPACE
        self.get_logger().info(
            f"Target kept in the workspace (lab_config.py WORKSPACE, the same in sim and real): r {w['r_min']}..{w['r_max']} m, "
            f"azimuth {w['az_min_deg']}..{w['az_max_deg']} deg, z {w['z_min']}..{w['z_max']} m, reach {w['reach']} m. Tilt limit "
            f"{self.get_parameter('max_tilt_deg').value} deg, {self.get_parameter('edge_tilt_deg').value} deg at the workspace faces."
        )
        home = self.get_parameter("home_pos").value
        if C.workspace_violation(home):
            self.get_logger().warn(
                f"home_pos {home} is OUTSIDE the workspace: the reset will stop at its edge. "
                "Change READY_POS in lab_config.py or the home_pos parameter."
            )

    def tilt_limit_deg(self, position):
        base = super().tilt_limit_deg(position)
        if base <= 0.0:
            return base
        margin = max(float(self.get_parameter("edge_margin").value), 1e-6)
        edge = float(self.get_parameter("edge_tilt_deg").value)
        d = max(C.workspace_margin(position), 0.0)
        if d >= margin:
            return base
        return min(base, edge + (base - edge) * d / margin)


def main(args=None):
    rclpy.init(args=args)
    node = ClampedVRTeleop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
