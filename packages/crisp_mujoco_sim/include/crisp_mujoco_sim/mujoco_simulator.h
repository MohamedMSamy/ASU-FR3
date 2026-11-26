#pragma once

#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>
#include <vector>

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
