#pragma once

#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>
#include <vector>

#include <franka/robot_state.h>
#include <mujoco/mujoco.h>
#include <rclcpp/rclcpp.hpp>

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
