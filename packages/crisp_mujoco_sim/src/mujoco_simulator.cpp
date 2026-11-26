#include "crisp_mujoco_sim/mujoco_simulator.h"


#include <cmath>
#include <iostream>
#include <memory>
#include <ostream>
#include <rclcpp/duration.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>


namespace crisp_mujoco_sim
{
MuJoCoSimulator::MuJoCoSimulator() {}

void MuJoCoSimulator::controlCB(const mjModel * m, mjData * d)
{
  getInstance().controlCBImplTorque(m, d);
}

void MuJoCoSimulator::controlCBImplTorque([[maybe_unused]] const mjModel * m, mjData * d)
{
  command_mutex.lock();

  // torque control, through the actuator that drives each ros2_control joint (found by name in buildMapping)
  for (size_t i = 0; i < eff_cmd.size() && i < act_id.size(); ++i)
  {
    d->ctrl[act_id[i]] = eff_cmd[i];
  }
  command_mutex.unlock();

  // hybrid friction: the assist force of each joint that has one, rewritten every step (d->qvel is already this step's velocity)
  for (size_t i = 0; i < fric_on.size(); ++i)
  {
    if (!fric_on[i])
    {
      continue;
    }
    const double v = d->qvel[dof_adr[i]];
    const double sgn = (v > 0.0) ? 1.0 : ((v < 0.0) ? -1.0 : 0.0);
    const double r = v / fric_vs[i];
    d->qfrc_applied[dof_adr[i]] = sgn * (fric_fs[i] - fric_fc[i]) * (1.0 - std::exp(-r * r));
  }
}

bool MuJoCoSimulator::buildFriction(const rclcpp::Logger & logger)
{
  const size_t n = joint_names.size();
  fric_on.assign(n, 0);
  fric_fs.assign(n, 0.0);
  fric_fc.assign(n, 0.0);
  fric_vs.assign(n, 1.0);
  int count = 0;
  for (size_t i = 0; i < n; ++i)
  {
    const std::string key = "friction_" + joint_names[i];
    const int id = mj_name2id(m, mjOBJ_NUMERIC, key.c_str());
    if (id < 0)
    {
      continue;
    }
    const int dof = dof_adr[i];
    if (m->numeric_size[id] != 2)
    {
      RCLCPP_ERROR_STREAM(logger, "<numeric name=\"" << key << "\"> needs data=\"Fc vs\" (2 numbers), it has " << m->numeric_size[id]);
      return false;
    }
    const double fc = m->numeric_data[m->numeric_adr[id]];
    const double vs = m->numeric_data[m->numeric_adr[id] + 1];
    const double fs = m->dof_frictionloss[dof];
    if (!(vs > 0.0) || fc < 0.0 || fc > fs)
    {
      RCLCPP_ERROR_STREAM(logger, key << ": needs 0 <= Fc <= frictionloss (" << fs << ") and vs > 0, got Fc " << fc << ", vs " << vs);
      return false;
    }
    fric_on[i] = 1;
    fric_fs[i] = fs;
    fric_fc[i] = fc;
    fric_vs[i] = vs;
    ++count;
    RCLCPP_INFO_STREAM(logger, "friction: " << joint_names[i] << " static " << fs << " N m (frictionloss), sliding " << fc << " N m, vs " << vs
                       << " rad/s, solreffriction " << m->dof_solref[mjNREF * dof] << " " << m->dof_solref[mjNREF * dof + 1]
                       << ", damping " << m->dof_damping[dof]);
  }
  RCLCPP_INFO_STREAM(logger, "friction: hybrid law on " << count << " of " << n << " joints" << (count ? "" : " (none: frictionloss alone, as before)"));
  return true;
}

void MuJoCoSimulator::setJointNames(const std::vector<std::string> & names)
{
  joint_names = names;
}

bool MuJoCoSimulator::buildMapping(const rclcpp::Logger & logger)
{
  qpos_adr.clear();
  dof_adr.clear();
  act_id.clear();
  if (joint_names.empty())
  {
    RCLCPP_ERROR(logger, "No ros2_control joints given to the simulator");
    return false;
  }
  for (const auto & name : joint_names)
  {
    const int jid = mj_name2id(m, mjOBJ_JOINT, name.c_str());
    if (jid < 0)
    {
      RCLCPP_ERROR_STREAM(logger, "Joint '" << name << "' is not in the MuJoCo model");
      return false;
    }
    if (m->jnt_type[jid] != mjJNT_HINGE && m->jnt_type[jid] != mjJNT_SLIDE)
    {
      RCLCPP_ERROR_STREAM(logger, "Joint '" << name << "' is not a hinge or slide joint (one degree of freedom needed)");
      return false;
    }
    int found = -1, count = 0;
    for (int a = 0; a < m->nu; ++a)
    {
      if (m->actuator_trntype[a] == mjTRN_JOINT && m->actuator_trnid[2 * a] == jid)
      {
        found = a;
        ++count;
      }
    }
    if (count != 1)
    {
      RCLCPP_ERROR_STREAM(logger, "Joint '" << name << "' needs exactly one actuator in the MuJoCo model, found " << count);
      return false;
    }
    qpos_adr.push_back(m->jnt_qposadr[jid]);
    dof_adr.push_back(m->jnt_dofadr[jid]);
    act_id.push_back(found);
    const char * aname = mj_id2name(m, mjOBJ_ACTUATOR, found);
    RCLCPP_INFO_STREAM(logger, "mapping: " << name << " -> qpos " << m->jnt_qposadr[jid] << ", dof " << m->jnt_dofadr[jid]
                       << ", actuator " << found << " (" << (aname ? aname : "unnamed") << ")");
  }
  if (static_cast<int>(act_id.size()) < m->nu)
  {
    RCLCPP_INFO_STREAM(logger, "mapping: " << (m->nu - static_cast<int>(act_id.size()))
                       << " actuator(s) of the model are not driven by ros2_control (their ctrl stays as the model sets it)");
  }
  return true;
}

int MuJoCoSimulator::simulate(const std::string & model_xml)
{
  return getInstance().simulateImpl(model_xml);
}

int MuJoCoSimulator::simulateImpl(const std::string & model_xml)
{
  // Make sure that the ROS2-control system_interface only gets valid data in read().
  // We lock until we are done with simulation setup.
  state_mutex.lock();
  rclcpp::Logger logger = rclcpp::get_logger("MuJoCoSimulator");

  // load and compile model
  char error[1000] = "Could not load binary model";
  m = mj_loadXML(model_xml.c_str(), nullptr, error, 1000);
  if (!m)
  {
    RCLCPP_ERROR_STREAM(logger, "Could not start the simulation: "  << error);
    /*mju_error_s("Load model error: %s", error);*/
    state_mutex.unlock();
    return 1;
  }
  if (!buildMapping(logger))
  {
    RCLCPP_ERROR(logger, "Could not start the simulation: the ros2_control joints do not match the MuJoCo model (see above)");
    state_mutex.unlock();
    return 1;
  }
  if (!buildFriction(logger))
  {
    RCLCPP_ERROR(logger, "Could not start the simulation: friction numerics wrong (see above)");
    state_mutex.unlock();
    return 1;
  }

  RCLCPP_INFO_STREAM(logger, "Creating data for simulation");
  // Set initial state with the keyframe mechanism from xml (the first keyframe, if the model has one)
  d = mj_makeData(m);
  if (m->nkey > 0)
  {
    mju_copy(d->qpos, m->key_qpos, m->nq);
  }

  // Initialize buffers for ROS2-control: one entry per ros2_control joint.
  const size_t n = joint_names.size();
  pos_state.assign(n, 0.0);
  vel_state.assign(n, 0.0);
  eff_state.assign(n, 0.0);
  eff_cmd.assign(n, 0.0);

  RCLCPP_INFO_STREAM(logger, "Syncing states.");
  syncStates();
  state_mutex.unlock();

  // Connect our specific control input callback for MuJoCo's engine.
  mjcb_control = MuJoCoSimulator::controlCB;

  rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);

  RCLCPP_INFO(logger, "Starting simulation");
  /*auto previous_time = clock->now();*/
  /*auto dt = (double)m->opt.timestep;*/

  auto starting_time = clock->now();

  // Simulate in realtime
  while (true)
  {
    mj_step1(m, d);
    /*mj_step(m, d);*/

    // Provide fresh data for ROS2-control
    state_mutex.lock();
    syncStates();
    RCLCPP_DEBUG_STREAM_THROTTLE(logger, *clock, 1000, "Control: " << d->ctrl[0] << ", " << d->ctrl[1] << ", " << d->ctrl[2] << ", " << d->ctrl[3] << ", " << d->ctrl[4] << ", " << d->ctrl[5] << ", " << d->ctrl[6]);
    if (std::any_of(eff_cmd.begin(), eff_cmd.end(), [](double value) { return value > 0.0; }))
    {
      RCLCPP_DEBUG_STREAM_THROTTLE(logger, *clock, 1000, "Command: " << eff_cmd[0] << ", " << eff_cmd[1] << ", " << eff_cmd[2] << ", " << eff_cmd[3] << ", " << eff_cmd[4] << ", " << eff_cmd[5] << ", " << eff_cmd[6]);
    }

    RCLCPP_DEBUG_STREAM_THROTTLE(logger, *clock, 1000, "State: " << d->qpos[0] << ", " << d->qpos[1] << ", " << d->qpos[2] << ", " << d->qpos[3] << ", " << d->qpos[4] << ", " << d->qpos[5] << ", " << d->qpos[6]);

    state_mutex.unlock();

    // Sync time
    while (clock->now() < starting_time + rclcpp::Duration::from_seconds(d->time))
    {
      rclcpp::sleep_for(100 * rclcpp::nanoseconds(1));
    }


    RCLCPP_DEBUG_STREAM_THROTTLE(logger, *clock, 1000, "Time: " << d->time);

    mj_step2(m, d);
    /*previous_time = clock->now();*/
  }

  return 0;
}

void MuJoCoSimulator::read(std::vector<double> & pos, std::vector<double> & vel,
                           std::vector<double> & eff)
{
  // Copy element by element: the caller's vectors are what the ros2_control state interfaces point at, so they must never be resized here.
  if (state_mutex.try_lock())
  {
    for (size_t i = 0; i < pos.size() && i < pos_state.size(); ++i)
    {
      pos[i] = pos_state[i];
      vel[i] = vel_state[i];
      eff[i] = eff_state[i];
    }
    state_mutex.unlock();
  }
}

void MuJoCoSimulator::write(const std::vector<double> & eff)
{
  if (command_mutex.try_lock())
  {
    for (size_t i = 0; i < eff.size() && i < eff_cmd.size(); ++i)
    {
      eff_cmd[i] = eff[i];
    }
    command_mutex.unlock();
  }
}

void MuJoCoSimulator::syncStates()
{
  for (size_t i = 0; i < qpos_adr.size(); ++i)
  {
    pos_state[i] = d->qpos[qpos_adr[i]];
    vel_state[i] = d->qvel[dof_adr[i]];
    eff_state[i] = d->qfrc_actuator[dof_adr[i]];
  }
}

}  // namespace crisp_mujoco_sim
