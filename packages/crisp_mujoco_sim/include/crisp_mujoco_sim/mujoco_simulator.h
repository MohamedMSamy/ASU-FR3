#pragma once

#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>
#include <vector>

#include <franka/robot_state.h>
#include <mujoco/mujoco.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace crisp_mujoco_sim
{
class MuJoCoSimulator
{
private:
  MuJoCoSimulator();

  // Lock the mutex for these calls
  void syncStates();

public:
  // Modern singleton approach
  MuJoCoSimulator(const MuJoCoSimulator &) = delete;
  MuJoCoSimulator & operator=(const MuJoCoSimulator &) = delete;
  MuJoCoSimulator(MuJoCoSimulator &&) = delete;
  MuJoCoSimulator & operator=(MuJoCoSimulator &&) = delete;

  // Use this in ROS2 code
  static MuJoCoSimulator & getInstance()
  {
    static MuJoCoSimulator simulator;
    return simulator;
  }

  // MuJoCo data structures
  mjModel * m = NULL;  // MuJoCo model
  mjData * d = NULL;   // MuJoCo data

  // Name-based mapping between the ros2_control joints and the MuJoCo model (set before simulate()).
  // Entry i belongs to joint_names[i]: its qpos address, dof address and the one actuator that drives it.
  // Anything else in the model (free objects, other joints, other actuators) is left alone.
  std::vector<std::string> joint_names;
  std::vector<int> qpos_adr;
  std::vector<int> dof_adr;
  std::vector<int> act_id;
  void setJointNames(const std::vector<std::string> & names);
  bool buildMapping(const rclcpp::Logger & logger);

  // Hybrid joint friction, per mapped joint (off unless the model has <custom><numeric name="friction_<joint>" data="Fc vs"/>):
  // the static level Fs is the joint's own frictionloss (MuJoCo's dry-friction constraint: it sticks), and while the joint moves an
  // assist force +sign(v) (Fs - Fc) (1 - exp(-(v/vs)^2)) lowers the friction towards the sliding level Fc. Viscous friction = the joint damping.
  std::vector<char> fric_on;
  std::vector<double> fric_fs;
  std::vector<double> fric_fc;
  std::vector<double> fric_vs;
  bool buildFriction(const rclcpp::Logger & logger);
  // Joint torque reading (eff_state, robot state tau_J): link side like the real torque sensors (after the gearbox) if the model has
  // <numeric name="link_side_torque" data="1"/>, else the actuator torque alone (the old reading, which includes the joint friction).
  bool link_side = false;
  std::vector<double> tau_link;
  void updateLinkTorque();
  // Torque command delay: ring buffer of the last N+1 commands (empty: no delay), <numeric name="command_delay_steps" data="N"/>.
  std::vector<std::vector<double>> cmd_hist;
  size_t hist_pos = 0;

  // Emulated Franka robot state (the fr3/robot_state interface of franka_hardware), so franka_broadcasters'
  // ExternalTorquesBroadcaster and ExternalWrenchBroadcaster run unchanged in the sim. Filled after every step:
  // q, dq, tau_J (actuator torque), tau_J_d (command), O_T_EE (site hand_tcp), and the EXTERNAL load from MuJoCo's contacts
  // between robot bodies and anything else: tau_ext_hat_filtered = sum J_c^T f_c over those contacts (no gravity, friction or
  // commanded torque in it), O_F_ext_hat_K / K_F_ext_hat_K = the TCP wrench that explains those torques, (J J^T)^-1 J tau,
  // the way Franka maps joint torques to the stiffness frame (here K = the TCP). Not filtered, no noise, no bias.
  franka::RobotState robot_state_sim{};
  int robot_root = -1;
  int tcp_site = -1;
  int flange_site = -1;   // site "attachment_site" on link 7 (the flange frame F)
  int hand_body = -1;     // body "hand" (its subtree, fingers included, is the end effector's mass and inertia)
  void updateRobotState();
  void readRobotState(franka::RobotState & out);

  // Simulated Franka Hand (only if the model has joints fr3_finger_joint1/2 and the actuator fr3_hand_motor, ctrl = closing force
  // per finger). A finger controller runs every physics step: a reference width moves towards the target at the commanded speed,
  // and the force per finger kp (w - ref) + kd (dw - dref) is capped at the commanded maximum force. When an object blocks the
  // fingers the force rises to the cap and stays there (a grasp). Max force 0 = no force (the finger springs alone).
  // ROS side: /mujoco_hand/command [target width m, speed m/s, max force N], /mujoco_hand/state [width, width rate, force, reference]
  // at 200 Hz. The franka_gripper actions on top of it are the node asu_fr3_bringup/mujoco_gripper.
  int hand_act = -1, hand_q1 = -1, hand_q2 = -1, hand_d1 = -1, hand_d2 = -1;
  double hand_kp = 2000.0, hand_kd = 60.0;          // N/m and N s/m per finger (model numeric "hand_gains" data="kp kd" overrides)
  std::mutex hand_mutex;
  double hand_target = 0.08, hand_speed = 0.1, hand_fmax = 0.0;   // command
  bool hand_new_cmd = false;
  double hand_ref = 0.08;                                           // sim thread only
  double hand_width = 0.0, hand_rate = 0.0, hand_force = 0.0, hand_ref_out = 0.0;  // state
  rclcpp::Node::SharedPtr sim_node;   // node "mujoco_sim": the hand topics and the object poses (only if the model has either)
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr hand_pub;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr hand_sub;
  rclcpp::TimerBase::SharedPtr hand_timer;
  bool buildHand(const rclcpp::Logger & logger);
  void startSimNode();
  void controlHand(const mjModel * m, mjData * d);

  // Free objects (bodies whose joint is a free joint): their poses go to /tf as base -> object/<body name> at 100 Hz
  // (the MuJoCo world frame is the robot's base frame: the body "base" sits at the origin).
  std::vector<int> obj_body;
  std::vector<std::string> obj_frame;
  std::vector<double> obj_pose;   // 7 per object: x y z qw qx qy qz, copied after every step
  std::mutex obj_mutex;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr obj_pub;
  rclcpp::TimerBase::SharedPtr obj_timer;
  // RViz markers (/mujoco/object_markers, 30 Hz, frame base): every box, cylinder, sphere or capsule geom of the free objects and of
  // the world body (tables; planes are left out), so the scene's objects can be seen next to the robot model.
  std::vector<int> mk_geom;
  std::vector<double> mk_pose;    // 7 per geom: x y z qw qx qy qz, fixed, in the frame of its body (mk_frame)
  std::vector<std::string> mk_frame;   // "base" (world geom) or the object's /tf frame
  std::vector<std::string> mk_text;    // the geom's name
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr mk_pub;
  rclcpp::TimerBase::SharedPtr mk_timer;
  void buildObjects(const rclcpp::Logger & logger);
  void copyObjectPoses();

  // Buffers for data exchange with ROS2-control (one entry per ros2_control joint)
  std::vector<double> eff_cmd;
  std::vector<double> pos_state;
  std::vector<double> vel_state;
  std::vector<double> eff_state;

  // Safety guards for buffers
  std::mutex state_mutex;
  std::mutex command_mutex;

  // Control input callback for the solver
  static void controlCB(const mjModel * m, mjData * d);
  void controlCBImpl(const mjModel * m, mjData * d);
  void controlCBImplTorque(const mjModel * m, mjData * d);

  // Call this in a separate thread
  static int simulate(const std::string & model_xml);
  int simulateImpl(const std::string & model_xml);

  // Non-blocking
  void read(std::vector<double> & pos, std::vector<double> & vel, std::vector<double> & eff);
  void write(const std::vector<double> & eff);
};

}  // namespace crisp_mujoco_sim
