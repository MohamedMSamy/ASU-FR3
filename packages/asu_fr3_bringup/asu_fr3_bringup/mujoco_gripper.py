"""mujoco_gripper -- the Franka Hand's ROS interface (franka_gripper_node) for the MuJoCo sim.

Started by stack.launch.py in the mujoco mode under the real node's name (franka_gripper), so scripts see the same interface as on
the real arm: actions ~/homing, ~/move, ~/grasp (franka_msgs) and ~/gripper_action (control_msgs/GripperCommand), service ~/stop,
topic ~/joint_states (15 Hz like the real node; the stack launches it at 100 Hz for rendering) with each finger at width/2, velocity and effort 0 (the real hand reports no force either).

The fingers themselves are moved by the MuJoCo plugin's finger controller (/mujoco_hand/command [target width, speed, max force],
/mujoco_hand/state [width, width rate, force per finger, reference]); this node only turns actions into those commands and decides
when an action has finished, like libfranka's Gripper does on the real hand:
  move(width, speed)     closes or opens to width at speed, with at most MOVE_FORCE per finger; fails if the fingers are blocked.
  grasp(width, speed, force, eps)  closes at speed until something blocks the fingers (then the force rises to `force` and stays),
                         success if the width it stopped at is inside the epsilon window around `width`.
  homing()               closes fully, then opens fully (the real hand calibrates its maximum width this way).
  stop()                 no force any more (the finger springs alone): a held object is released.
Scenes without a simulated hand (the v1/v2 models): the old fake behaviour, a constant width of 0.07 m and every action fails.
"""
import threading
import time

import rclpy
from control_msgs.action import GripperCommand
from franka_msgs.action import Grasp, Homing, Move
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger

MAX_WIDTH = 0.08        # m, fully open (franka_description: 2 x 0.04)
MOVE_FORCE = 30.0       # N per finger during a move. Assumed: libfranka gives no number for a move; the next lab day can check it
WIDTH_TOL = 0.0005      # m, a move counts as arrived within this
STALL_SPEED = 0.002     # m/s, slower than this counts as stopped ...
STALL_TIME = 0.1        # s ... for this long
FAKE_WIDTH = 0.07       # m, reported when the scene has no simulated hand (franka_gripper's fake publisher used 2 x 0.035)


def grasp_succeeded(width_now: float, target: float, eps_inner: float, eps_outer: float) -> bool:
    """libfranka's grasp result: success if the fingers stopped between  target - eps_inner  and  target + eps_outer
    (so an empty hand that closed to 0 fails a grasp of a 12 mm part unless eps_inner is 12 mm or more)."""
    return target - eps_inner <= width_now <= target + eps_outer


class MujocoGripper(Node):
    def __init__(self):
        super().__init__("franka_gripper")
        self.declare_parameter("arm_id", "fr3")      # finger joints <arm_id>_finger_joint1/2, as franka_gripper's launch names them
        self.declare_parameter("state_publish_rate", 15)
        self.declare_parameter("feedback_publish_rate", 30)
        self.declare_parameter("default_speed", 0.1)
        self.declare_parameter("default_grasp_epsilon.inner", 0.005)
        self.declare_parameter("default_grasp_epsilon.outer", 0.005)
        self.declare_parameter("robot_ip", "")
        arm = self.get_parameter("arm_id").value
        self.joint_names = [f"{arm}_finger_joint1", f"{arm}_finger_joint2"]
        self.feedback_period = 1.0 / self.get_parameter("feedback_publish_rate").value
        self.default_speed = self.get_parameter("default_speed").value
        self.default_eps = (self.get_parameter("default_grasp_epsilon.inner").value, self.get_parameter("default_grasp_epsilon.outer").value)

        self.lock = threading.Lock()
        self.state = None            # (width, width rate, force, reference, time received)
        self.generation = 0          # a new goal or stop makes the running one give up
        cb = ReentrantCallbackGroup()
        self.cmd_pub = self.create_publisher(Float64MultiArray, "/mujoco_hand/command", 10)
        self.create_subscription(Float64MultiArray, "/mujoco_hand/state", self._on_state, 10, callback_group=cb)
        self.js_pub = self.create_publisher(JointState, "~/joint_states", 1)
        self.create_timer(1.0 / self.get_parameter("state_publish_rate").value, self._publish_joint_states, callback_group=cb)
        for name, typ, fn in (("homing", Homing, self._exec_homing), ("move", Move, self._exec_move),
                              ("grasp", Grasp, self._exec_grasp), ("gripper_action", GripperCommand, self._exec_gripper_command)):
            ActionServer(self, typ, f"~/{name}", execute_callback=fn, callback_group=cb,
                         goal_callback=lambda _g, n=name: self._accept(n), cancel_callback=lambda _h: CancelResponse.ACCEPT)
        self.create_service(Trigger, "~/stop", self._on_stop, callback_group=cb)
        self.get_logger().info("simulated Franka Hand: franka_gripper actions on the MuJoCo fingers (waiting for /mujoco_hand/state)")

    # ---- state
    def _on_state(self, msg):
        if len(msg.data) == 4:
            with self.lock:
                self.state = (*msg.data, time.monotonic())

    def _live_state(self):
        with self.lock:
            s = self.state
        return s if s is not None and time.monotonic() - s[4] < 0.5 else None

    def _publish_joint_states(self):
        s = self._live_state()
        w = s[0] if s else FAKE_WIDTH
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = self.joint_names
        js.position = [w / 2, w / 2]
        js.velocity = [0.0, 0.0]
        js.effort = [0.0, 0.0]
        self.js_pub.publish(js)

    # ---- commands
    def _accept(self, name):
        self.get_logger().info(f"Received {name} request")
        return GoalResponse.ACCEPT

    def _command(self, target, speed, fmax):
        self.cmd_pub.publish(Float64MultiArray(data=[float(target), float(speed), float(fmax)]))

    def _new_generation(self):
        with self.lock:
            self.generation += 1
            return self.generation

    def _run(self, goal_handle, fb_cls, target, speed, fmax, done):
        """Send one command and wait until done(state, stalled) returns True/False (finished) or None (keep going).
        Returns (finished, width, error)."""
        gen = self._new_generation()
        if self._live_state() is None:
            return False, FAKE_WIDTH, "no simulated hand in this scene (the model has no fr3_hand_motor) or the simulator is not running"
        self._command(target, speed, fmax)
        time.sleep(0.02)
        t0 = time.monotonic()
        travel = abs(self._live_state()[0] - target) if self._live_state() else MAX_WIDTH
        timeout = travel / speed + 5.0
        slow_since = None
        while rclpy.ok():
            s = self._live_state()
            if s is None:
                return False, FAKE_WIDTH, "lost /mujoco_hand/state (simulator stopped?)"
            with self.lock:
                if self.generation != gen:
                    return False, s[0], "preempted by another gripper command"
            if goal_handle is not None and goal_handle.is_cancel_requested:
                self._command(s[0], 0.1, 0.0)
                return None, s[0], "canceled"
            now = time.monotonic()
            slow_since = (slow_since or now) if abs(s[1]) < STALL_SPEED and now - t0 > STALL_TIME else None
            stalled = slow_since is not None and now - slow_since >= STALL_TIME
            r = done(s, stalled)
            if r is not None:
                return r, s[0], "" if r else "the fingers stopped before the target width (blocked)"
            if now - t0 > timeout:
                return False, s[0], f"no result after {timeout:.1f} s"
            if goal_handle is not None and fb_cls is not None:
                fb = fb_cls()
                if hasattr(fb, "current_width"):
                    fb.current_width = s[0]
                else:
                    fb.position, fb.effort = s[0], 0.0
                goal_handle.publish_feedback(fb)
            time.sleep(self.feedback_period)
        return False, 0.0, "shutting down"

    def move(self, goal_handle, fb_cls, width, speed):
        if not 0.0 <= width <= MAX_WIDTH or speed <= 0.0:
            return False, self._width_or_fake(), f"move: width must be 0 to {MAX_WIDTH} m and speed > 0 (got {width}, {speed})"

        def done(s, stalled):
            if abs(s[3] - width) > 1e-9 or not stalled:      # the reference is still on its way, or the fingers still move
                return None
            return abs(s[0] - width) <= WIDTH_TOL
        return self._run(goal_handle, fb_cls, width, speed, MOVE_FORCE, done)

    def grasp(self, goal_handle, fb_cls, width, speed, force, eps_inner, eps_outer):
        if not 0.0 < force <= 100.0 or speed <= 0.0:
            return False, self._width_or_fake(), f"grasp: force must be 0 to 100 N and speed > 0 (got {force}, {speed})"

        def done(s, stalled):
            holding = abs(s[2]) >= 0.95 * force          # blocked: the force reached the requested grasp force
            closed = s[0] <= WIDTH_TOL                   # nothing between the fingers: fully closed
            if not (stalled and (holding or closed)):
                return None
            return grasp_succeeded(s[0], width, eps_inner, eps_outer)
        return self._run(goal_handle, fb_cls, 0.0, speed, force, done)   # close until blocked; the force cap makes it a grasp

    def _width_or_fake(self):
        s = self._live_state()
        return s[0] if s else FAKE_WIDTH

    # ---- action servers
    def _finish(self, goal_handle, result_cls, ok, width, err, name):
        res = result_cls()
        if hasattr(res, "success"):
            res.success, res.error = bool(ok), err
        else:
            res.position, res.effort, res.stalled, res.reached_goal = float(width), 0.0, False, bool(ok)
        if ok is None:
            goal_handle.canceled()
            self.get_logger().info(f"Gripper {name} canceled")
        elif ok:
            goal_handle.succeed()
            self.get_logger().info(f"Gripper {name} succeeded (width {width * 1000:.1f} mm)")
        else:
            goal_handle.abort()
            self.get_logger().info(f"Gripper {name} failed: {err} (width {width * 1000:.1f} mm)")
        return res

    def _exec_move(self, gh):
        g = gh.request
        ok, w, err = self.move(gh, Move.Feedback, g.width, g.speed)
        return self._finish(gh, Move.Result, ok, w, err, "move")

    def _exec_grasp(self, gh):
        g = gh.request
        ok, w, err = self.grasp(gh, Grasp.Feedback, g.width, g.speed, g.force, g.epsilon.inner, g.epsilon.outer)
        return self._finish(gh, Grasp.Result, ok, w, err, "grasp")

    def _exec_homing(self, gh):
        ok, w, err = self.move(gh, Homing.Feedback, 0.0, self.default_speed)
        if ok:
            ok, w, err = self.move(gh, Homing.Feedback, MAX_WIDTH, self.default_speed)
        return self._finish(gh, Homing.Result, ok, w, err, "homing")

    def _exec_gripper_command(self, gh):
        # the same rules as franka_gripper's onExecuteGripperCommand: position = half the width; opening = move, closing = grasp
        target = 2.0 * gh.request.command.position
        now = self._width_or_fake()
        if not 0.0 <= target <= MAX_WIDTH:
            return self._finish(gh, GripperCommand.Result, False, now, f"out of range width {target}", "gripper_action")
        if abs(target - now) < 1e-4:
            return self._finish(gh, GripperCommand.Result, True, now, "", "gripper_action")
        if target >= now:
            ok, w, err = self.move(gh, GripperCommand.Feedback, target, self.default_speed)
        else:
            ok, w, err = self.grasp(gh, GripperCommand.Feedback, target, self.default_speed, gh.request.command.max_effort, *self.default_eps)
        return self._finish(gh, GripperCommand.Result, ok, w, err, "gripper_action")

    def _on_stop(self, _req, resp):
        self._new_generation()
        s = self._live_state()
        if s is not None:
            self._command(s[0], 0.1, 0.0)
        resp.success, resp.message = s is not None, "" if s is not None else "no simulated hand"
        self.get_logger().info("Gripper stopped" if s is not None else "Gripper could not be stopped: no simulated hand")
        return resp


def main(args=None):
    rclpy.init(args=args)
    node = MujocoGripper()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
