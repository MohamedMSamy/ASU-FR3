#include "crisp_mujoco_sim/mujoco_simulator.h"


#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <memory>
#include <ostream>
#include <thread>
#include <rclcpp/executors/single_threaded_executor.hpp>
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
  // with <numeric name="command_delay_steps" data="N"/> the torque applied is the command of N physics steps ago (N = 0: as before)
  const size_t nd = cmd_hist.size();
  for (size_t i = 0; i < eff_cmd.size() && i < act_id.size(); ++i)
  {
    if (nd > 1)
    {
      cmd_hist[hist_pos][i] = eff_cmd[i];
      d->ctrl[act_id[i]] = cmd_hist[(hist_pos + 1) % nd][i];
    }
    else
    {
      d->ctrl[act_id[i]] = eff_cmd[i];
    }
  }
  if (nd > 1)
  {
    hist_pos = (hist_pos + 1) % nd;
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
  controlHand(m, d);
}

void MuJoCoSimulator::controlHand(const mjModel * m, mjData * d)
{
  if (hand_act < 0)
  {
    return;
  }
  double target, speed, fmax;
  bool fresh;
  {
    std::lock_guard<std::mutex> lock(hand_mutex);
    target = hand_target;
    speed = hand_speed;
    fmax = hand_fmax;
    fresh = hand_new_cmd;
    hand_new_cmd = false;
  }
  const double w = d->qpos[hand_q1] + d->qpos[hand_q2];
  const double wd = d->qvel[hand_d1] + d->qvel[hand_d2];
  if (fresh)
  {
    hand_ref = w;   // every new command starts its ramp from where the fingers are
  }
  const double step = speed * m->opt.timestep;
  double dref = 0.0;
  if (hand_ref > target + step)
  {
    hand_ref -= step;
    dref = -speed;
  }
  else if (hand_ref < target - step)
  {
    hand_ref += step;
    dref = speed;
  }
  else
  {
    hand_ref = target;
  }
  double u = hand_kp * (w - hand_ref) + hand_kd * (wd - dref);   // positive = closing
  u = std::max(-fmax, std::min(fmax, u));
  d->ctrl[hand_act] = u;
  std::lock_guard<std::mutex> lock(hand_mutex);
  hand_width = w;
  hand_rate = wd;
  hand_force = u;
  hand_ref_out = hand_ref;
}

bool MuJoCoSimulator::buildHand(const rclcpp::Logger & logger)
{
  hand_act = mj_name2id(m, mjOBJ_ACTUATOR, "fr3_hand_motor");
  const int j1 = mj_name2id(m, mjOBJ_JOINT, "fr3_finger_joint1");
  const int j2 = mj_name2id(m, mjOBJ_JOINT, "fr3_finger_joint2");
  if (hand_act < 0 || j1 < 0 || j2 < 0)
  {
    hand_act = -1;
    RCLCPP_INFO(logger, "hand: no fr3_hand_motor / fr3_finger_joint1/2 in the model, no simulated hand (the fingers stay as the model sets them)");
    return true;
  }
  hand_q1 = m->jnt_qposadr[j1];
  hand_q2 = m->jnt_qposadr[j2];
  hand_d1 = m->jnt_dofadr[j1];
  hand_d2 = m->jnt_dofadr[j2];
  const int g = mj_name2id(m, mjOBJ_NUMERIC, "hand_gains");
  if (g >= 0)
  {
    if (m->numeric_size[g] != 2 || !(m->numeric_data[m->numeric_adr[g]] > 0.0) || m->numeric_data[m->numeric_adr[g] + 1] < 0.0)
    {
      RCLCPP_ERROR(logger, "<numeric name=\"hand_gains\"> needs data=\"kp kd\" with kp > 0, kd >= 0");
      return false;
    }
    hand_kp = m->numeric_data[m->numeric_adr[g]];
    hand_kd = m->numeric_data[m->numeric_adr[g] + 1];
  }
  hand_target = hand_ref = d ? d->qpos[hand_q1] + d->qpos[hand_q2] : 0.08;
  RCLCPP_INFO_STREAM(logger, "hand: fingers simulated (actuator fr3_hand_motor, force range " << m->actuator_ctrlrange[2 * hand_act] << " to "
                     << m->actuator_ctrlrange[2 * hand_act + 1] << " N per finger), kp " << hand_kp << " N/m, kd " << hand_kd
                     << " N s/m; topics /mujoco_hand/command and /mujoco_hand/state");
  return true;
}

void MuJoCoSimulator::buildObjects(const rclcpp::Logger & logger)
{
  obj_body.clear();
  obj_frame.clear();
  std::string list;
  for (int b = 1; b < m->nbody; ++b)
  {
    if (m->body_jntnum[b] >= 1 && m->jnt_type[m->body_jntadr[b]] == mjJNT_FREE)
    {
      const char * name = mj_id2name(m, mjOBJ_BODY, b);
      obj_body.push_back(b);
      obj_frame.push_back(std::string("object/") + (name ? name : ("body" + std::to_string(b))));
      list += " " + obj_frame.back();
    }
  }
  obj_pose.assign(7 * obj_body.size(), 0.0);
  mk_geom.clear();
  for (int g = 0; g < m->ngeom; ++g)
  {
    const int b = m->geom_bodyid[g];
    const int t = m->geom_type[g];
    const bool shape = t == mjGEOM_BOX || t == mjGEOM_CYLINDER || t == mjGEOM_SPHERE || t == mjGEOM_CAPSULE;
    if (shape && (b == 0 || std::find(obj_body.begin(), obj_body.end(), b) != obj_body.end()))
    {
      mk_geom.push_back(g);
    }
  }
  // each marker in the frame of its body (an object's /tf frame, or base for the world), at the geom's fixed offset in that body:
  // a renderer (Isaac) can attach the shape to the frame once and move it with /tf. ns = the frame, text = the geom's name.
  mk_pose.assign(7 * mk_geom.size(), 0.0);
  mk_frame.assign(mk_geom.size(), "base");
  mk_text.assign(mk_geom.size(), "");
  for (size_t i = 0; i < mk_geom.size(); ++i)
  {
    const int g = mk_geom[i];
    const int b = m->geom_bodyid[g];
    for (int k = 0; k < 3; ++k)
    {
      mk_pose[7 * i + k] = m->geom_pos[3 * g + k];
    }
    for (int k = 0; k < 4; ++k)
    {
      mk_pose[7 * i + 3 + k] = m->geom_quat[4 * g + k];
    }
    const auto it = std::find(obj_body.begin(), obj_body.end(), b);
    if (it != obj_body.end())
    {
      mk_frame[i] = obj_frame[it - obj_body.begin()];
    }
    const char * gname = mj_id2name(m, mjOBJ_GEOM, g);
    mk_text[i] = gname ? gname : "";
  }
  RCLCPP_INFO_STREAM(logger, "markers: " << mk_geom.size() << " geoms (objects and world boxes/cylinders/spheres) on /mujoco/object_markers");
  RCLCPP_INFO_STREAM(logger, "objects: " << obj_body.size() << " free bod" << (obj_body.size() == 1 ? "y" : "ies")
                     << (obj_body.empty() ? "" : ", poses on /tf (base -> object/<name>, 100 Hz):") << list);
}

void MuJoCoSimulator::copyObjectPoses()
{
  if (obj_body.empty() && mk_geom.empty())
  {
    return;
  }
  std::lock_guard<std::mutex> lock(obj_mutex);
  for (size_t i = 0; i < obj_body.size(); ++i)
  {
    const int b = obj_body[i];
    for (int k = 0; k < 3; ++k)
    {
      obj_pose[7 * i + k] = d->xpos[3 * b + k];
    }
    for (int k = 0; k < 4; ++k)
    {
      obj_pose[7 * i + 3 + k] = d->xquat[4 * b + k];
    }
  }
}

void MuJoCoSimulator::startSimNode()
{
  if (hand_act < 0 && obj_body.empty() && mk_geom.empty())
  {
    return;
  }
  sim_node = rclcpp::Node::make_shared("mujoco_sim");
  if (!mk_geom.empty())
  {
    mk_pub = sim_node->create_publisher<visualization_msgs::msg::MarkerArray>("/mujoco/object_markers", 10);
    mk_timer = sim_node->create_wall_timer(std::chrono::milliseconds(33), [this]() {
      visualization_msgs::msg::MarkerArray arr;
      std::lock_guard<std::mutex> lock(obj_mutex);
      for (size_t i = 0; i < mk_geom.size(); ++i)
      {
        const int g = mk_geom[i];
        const double * sz = m->geom_size + 3 * g;
        visualization_msgs::msg::Marker k;
        // stamp 0 = "the latest transform": stamped with now, the marker was always a few ms newer than the newest object pose on
        // /tf, so RViz could not place it at that time and dropped it now and then (the peg flickered, 2026-11-28). frame_locked:
        // RViz moves it with its frame every frame, not only when a new marker array arrives.
        k.header.stamp = builtin_interfaces::msg::Time();
        k.frame_locked = true;
        k.header.frame_id = mk_frame[i];
        k.ns = mk_frame[i] == "base" ? "world" : mk_frame[i];
        k.text = mk_text[i];
        k.id = g;
        k.action = visualization_msgs::msg::Marker::ADD;
        switch (m->geom_type[g])
        {
          case mjGEOM_BOX:
            k.type = visualization_msgs::msg::Marker::CUBE;
            k.scale.x = 2 * sz[0]; k.scale.y = 2 * sz[1]; k.scale.z = 2 * sz[2];
            break;
          case mjGEOM_SPHERE:
            k.type = visualization_msgs::msg::Marker::SPHERE;
            k.scale.x = k.scale.y = k.scale.z = 2 * sz[0];
            break;
          case mjGEOM_CAPSULE:   // drawn as a cylinder over its whole length
            k.type = visualization_msgs::msg::Marker::CYLINDER;
            k.scale.x = k.scale.y = 2 * sz[0]; k.scale.z = 2 * (sz[1] + sz[0]);
            break;
          default:
            k.type = visualization_msgs::msg::Marker::CYLINDER;
            k.scale.x = k.scale.y = 2 * sz[0]; k.scale.z = 2 * sz[1];
        }
        k.pose.position.x = mk_pose[7 * i];
        k.pose.position.y = mk_pose[7 * i + 1];
        k.pose.position.z = mk_pose[7 * i + 2];
        k.pose.orientation.w = mk_pose[7 * i + 3];
        k.pose.orientation.x = mk_pose[7 * i + 4];
        k.pose.orientation.y = mk_pose[7 * i + 5];
        k.pose.orientation.z = mk_pose[7 * i + 6];
        const float * c = m->geom_rgba + 4 * g;
        k.color.r = c[0]; k.color.g = c[1]; k.color.b = c[2]; k.color.a = c[3] > 0.0f ? c[3] : 1.0f;
        arr.markers.push_back(k);
      }
      mk_pub->publish(arr);
    });
  }
  if (!obj_body.empty())
  {
    obj_pub = sim_node->create_publisher<tf2_msgs::msg::TFMessage>("/tf", 100);
    obj_timer = sim_node->create_wall_timer(std::chrono::milliseconds(10), [this]() {
      tf2_msgs::msg::TFMessage msg;
      const auto stamp = sim_node->now();
      std::lock_guard<std::mutex> lock(obj_mutex);
      for (size_t i = 0; i < obj_body.size(); ++i)
      {
        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = stamp;
        t.header.frame_id = "base";
        t.child_frame_id = obj_frame[i];
        t.transform.translation.x = obj_pose[7 * i];
        t.transform.translation.y = obj_pose[7 * i + 1];
        t.transform.translation.z = obj_pose[7 * i + 2];
        t.transform.rotation.w = obj_pose[7 * i + 3];
        t.transform.rotation.x = obj_pose[7 * i + 4];
        t.transform.rotation.y = obj_pose[7 * i + 5];
        t.transform.rotation.z = obj_pose[7 * i + 6];
        msg.transforms.push_back(t);
      }
      obj_pub->publish(msg);
    });
  }
  if (hand_act >= 0)
  {
  hand_pub = sim_node->create_publisher<std_msgs::msg::Float64MultiArray>("/mujoco_hand/state", 10);
  hand_sub = sim_node->create_subscription<std_msgs::msg::Float64MultiArray>(
    "/mujoco_hand/command", 10, [this](const std_msgs::msg::Float64MultiArray & msg) {
      if (msg.data.size() != 3 || !(msg.data[1] > 0.0) || msg.data[2] < 0.0)
      {
        RCLCPP_WARN(sim_node->get_logger(), "/mujoco_hand/command needs [target width, speed > 0, max force >= 0]; ignored");
        return;
      }
      std::lock_guard<std::mutex> lock(hand_mutex);
      hand_target = msg.data[0];
      hand_speed = msg.data[1];
      hand_fmax = msg.data[2];
      hand_new_cmd = true;
    });
  hand_timer = sim_node->create_wall_timer(std::chrono::milliseconds(5), [this]() {
    std_msgs::msg::Float64MultiArray s;
    {
      std::lock_guard<std::mutex> lock(hand_mutex);
      s.data = {hand_width, hand_rate, hand_force, hand_ref_out};
    }
    hand_pub->publish(s);
  });
  }
  std::thread([node = sim_node]() {
    rclcpp::executors::SingleThreadedExecutor ex;
    ex.add_node(node);
    ex.spin();
  }).detach();
}

void MuJoCoSimulator::updateRobotState()
{
  franka::RobotState & rs = robot_state_sim;
  const int n = std::min<int>(7, static_cast<int>(qpos_adr.size()));
  for (int i = 0; i < n; ++i)
  {
    rs.q[i] = d->qpos[qpos_adr[i]];
    rs.dq[i] = d->qvel[dof_adr[i]];
    rs.tau_J[i] = link_side ? tau_link[i] : d->qfrc_actuator[dof_adr[i]];
    rs.tau_J_d[i] = d->ctrl[act_id[i]];
  }
  // external joint torques: every contact between a robot body and something that is not the robot
  std::vector<mjtNum> jacp(3 * m->nv), jacr(3 * m->nv);
  std::array<double, 7> tau{};
  for (int c = 0; c < d->ncon; ++c)
  {
    const mjContact & con = d->contact[c];
    const int b1 = m->geom_bodyid[con.geom1], b2 = m->geom_bodyid[con.geom2];
    const bool r1 = m->body_rootid[b1] == robot_root, r2 = m->body_rootid[b2] == robot_root;
    if (r1 == r2)
    {
      continue;  // not touching the robot, or the robot touching itself
    }
    mjtNum f[6], fw[3], tw[3];
    mj_contactForce(m, d, c, f);           // in the contact frame: the force of geom1 on geom2 (the normal points from geom1 to geom2)
    mju_mulMatTVec(fw, con.frame, f, 3, 3);
    mju_mulMatTVec(tw, con.frame, f + 3, 3, 3);
    const double sgn = r2 ? 1.0 : -1.0;    // the load ON the robot body
    const int body = r2 ? b2 : b1;
    mj_jac(m, d, jacp.data(), jacr.data(), con.pos, body);
    for (int i = 0; i < n; ++i)
    {
      const int k = dof_adr[i];
      tau[i] += sgn * (jacp[k] * fw[0] + jacp[m->nv + k] * fw[1] + jacp[2 * m->nv + k] * fw[2] +
                       jacr[k] * tw[0] + jacr[m->nv + k] * tw[1] + jacr[2 * m->nv + k] * tw[2]);
    }
  }
  for (int i = 0; i < 7; ++i)
  {
    rs.tau_ext_hat_filtered[i] = (i < n) ? tau[i] : 0.0;
  }
  if (tcp_site < 0 || n != 7)
  {
    return;
  }
  // TCP pose, column-major 4x4 like libfranka
  const mjtNum * R = d->site_xmat + 9 * tcp_site;
  const mjtNum * p = d->site_xpos + 3 * tcp_site;
  for (int col = 0; col < 3; ++col)
  {
    for (int row = 0; row < 3; ++row)
    {
      rs.O_T_EE[4 * col + row] = R[3 * row + col];
    }
    rs.O_T_EE[4 * col + 3] = 0.0;
  }
  rs.O_T_EE[12] = p[0]; rs.O_T_EE[13] = p[1]; rs.O_T_EE[14] = p[2]; rs.O_T_EE[15] = 1.0;

  // ---- the other fields of franka::RobotState (2026-11-26). Groups: (1) the same quantity exists in the sim; (2) taken from the
  // model, matches the real arm if Desk's end-effector preset is the standard Franka Hand; (3) status while an external torque
  // controller runs; (4) GUESS for torque control (no position command exists): set to the measured value until a recorded real
  // robot_state message shows what libfranka reports there.
  // (1) elbow = {q3, sign(q4)} (libfranka's definition); time since the start
  rs.elbow[0] = rs.q[2];
  rs.elbow[1] = (rs.q[3] < 0.0) ? -1.0 : 1.0;
  rs.time = franka::Duration(static_cast<uint64_t>(d->time * 1000.0));
  // (3) status
  rs.robot_mode = franka::RobotMode::kMove;
  rs.control_command_success_rate = 1.0;
  // (4) guesses: desired / commanded = measured; motor side = link side (the sim has no joint elasticity)
  rs.O_T_EE_d = rs.O_T_EE;
  rs.O_T_EE_c = rs.O_T_EE;
  rs.q_d = rs.q;
  rs.dq_d = rs.dq;
  rs.theta = rs.q;
  rs.dtheta = rs.dq;
  rs.elbow_d = rs.elbow;
  rs.elbow_c = rs.elbow;
  // (2) frames: F_T_EE = flange to TCP, from the model; NE = EE (no extra end effector); EE_T_K = identity (Desk default)
  static const std::array<double, 16> kIdentity{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
  rs.EE_T_K = kIdentity;
  rs.NE_T_EE = kIdentity;
  if (flange_site >= 0)
  {
    const mjtNum * Rf = d->site_xmat + 9 * flange_site;
    const mjtNum * pf = d->site_xpos + 3 * flange_site;
    mjtNum Rrel[9], dp[3], prel[3];
    mju_mulMatTMat(Rrel, Rf, R, 3, 3, 3);   // Rf^T R
    mju_sub3(dp, p, pf);
    mju_mulMatTVec(prel, Rf, dp, 3, 3);     // Rf^T (p - pf)
    for (int col = 0; col < 3; ++col)
    {
      for (int row = 0; row < 3; ++row)
      {
        rs.F_T_EE[4 * col + row] = Rrel[3 * row + col];
      }
      rs.F_T_EE[4 * col + 3] = 0.0;
    }
    rs.F_T_EE[12] = prel[0]; rs.F_T_EE[13] = prel[1]; rs.F_T_EE[14] = prel[2]; rs.F_T_EE[15] = 1.0;
    rs.F_T_NE = rs.F_T_EE;
    // (2) end-effector mass, centre of mass (flange frame) and inertia about it (flange frame): the hand's subtree, fingers included
    if (hand_body >= 0)
    {
      const double mass = m->body_subtreemass[hand_body];
      const mjtNum * c = d->subtree_com + 3 * hand_body;
      mjtNum Iw[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
      for (int b = hand_body; b < m->nbody; ++b)
      {
        int a = b;
        while (a > hand_body)
        {
          a = m->body_parentid[a];
        }
        if (a != hand_body)
        {
          continue;   // not in the hand's subtree
        }
        const mjtNum * Ri = d->ximat + 9 * b;
        const mjtNum * Id = m->body_inertia + 3 * b;
        mjtNum r[3];
        mju_sub3(r, d->xipos + 3 * b, c);
        const double mb = m->body_mass[b], rr = mju_dot3(r, r);
        for (int i = 0; i < 3; ++i)
        {
          for (int j = 0; j < 3; ++j)
          {
            double rot = 0.0;
            for (int k = 0; k < 3; ++k)
            {
              rot += Ri[3 * i + k] * Id[k] * Ri[3 * j + k];   // R diag(I) R^T
            }
            Iw[3 * i + j] += rot + mb * ((i == j ? rr : 0.0) - r[i] * r[j]);
          }
        }
      }
      mjtNum tmp[9], If[9], dc[3], cf[3];
      mju_mulMatTMat(tmp, Rf, Iw, 3, 3, 3);   // Rf^T Iw
      mju_mulMatMat(If, tmp, Rf, 3, 3, 3);    // Rf^T Iw Rf
      mju_sub3(dc, c, pf);
      mju_mulMatTVec(cf, Rf, dc, 3, 3);
      rs.m_ee = mass;
      rs.m_total = mass;                       // no load: the payload is a Desk setting, not in the model
      rs.m_load = 0.0;
      for (int i = 0; i < 3; ++i)
      {
        rs.F_x_Cee[i] = cf[i];
        rs.F_x_Ctotal[i] = cf[i];
        rs.F_x_Cload[i] = 0.0;
        for (int j = 0; j < 3; ++j)
        {
          rs.I_ee[3 * j + i] = If[3 * i + j];  // column-major
          rs.I_total[3 * j + i] = If[3 * i + j];
          rs.I_load[3 * j + i] = 0.0;
        }
      }
    }
  }
  // the TCP wrench that explains tau: least squares of J^T F = tau, F = (J J^T)^-1 J tau (J = 6 x 7 at the TCP, base frame)
  mj_jacSite(m, d, jacp.data(), jacr.data(), tcp_site);
  mjtNum J[6 * 7], A[36], b[6], F[6];
  for (int i = 0; i < 7; ++i)
  {
    for (int r = 0; r < 3; ++r)
    {
      J[r * 7 + i] = jacp[r * m->nv + dof_adr[i]];
      J[(r + 3) * 7 + i] = jacr[r * m->nv + dof_adr[i]];
    }
  }
  for (int r = 0; r < 6; ++r)
  {
    b[r] = 0.0;
    for (int i = 0; i < 7; ++i)
    {
      b[r] += J[r * 7 + i] * tau[i];
    }
    for (int q = 0; q < 6; ++q)
    {
      double sum = 0.0;
      for (int i = 0; i < 7; ++i)
      {
        sum += J[r * 7 + i] * J[q * 7 + i];
      }
      A[r * 6 + q] = sum + (r == q ? 1e-9 : 0.0);
    }
  }
  mju_cholFactor(A, 6, 0);
  mju_cholSolve(F, A, b, 6);
  mjtNum fk[3], tk[3];
  mju_mulMatTVec(fk, R, F, 3, 3);
  mju_mulMatTVec(tk, R, F + 3, 3, 3);
  for (int i = 0; i < 6; ++i)
  {
    rs.O_F_ext_hat_K[i] = F[i];
  }
  for (int i = 0; i < 3; ++i)
  {
    rs.K_F_ext_hat_K[i] = fk[i];
    rs.K_F_ext_hat_K[i + 3] = tk[i];
  }
}

void MuJoCoSimulator::readRobotState(franka::RobotState & out)
{
  if (state_mutex.try_lock())
  {
    out = robot_state_sim;
    state_mutex.unlock();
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
  // link-side joint torque (off unless the model has <numeric name="link_side_torque" data="1"/>)
  const int lst = mj_name2id(m, mjOBJ_NUMERIC, "link_side_torque");
  link_side = lst >= 0 && m->numeric_size[lst] >= 1 && m->numeric_data[m->numeric_adr[lst]] != 0.0;
  tau_link.assign(n, 0.0);
  RCLCPP_INFO_STREAM(logger, "joint torque reading: " << (link_side ? "link side (actuator + joint friction + damping - rotor inertia x acceleration)"
                                                                     : "actuator torque (as before)"));
  // torque command delay (off unless the model has <numeric name="command_delay_steps" data="N"/>, N >= 1)
  const int cds = mj_name2id(m, mjOBJ_NUMERIC, "command_delay_steps");
  const int delay = (cds >= 0 && m->numeric_size[cds] >= 1) ? static_cast<int>(std::lround(m->numeric_data[m->numeric_adr[cds]])) : 0;
  if (delay < 0 || delay > 100)
  {
    RCLCPP_ERROR_STREAM(logger, "<numeric name=\"command_delay_steps\"> must be 0 to 100, it is " << delay);
    return false;
  }
  cmd_hist.assign(delay > 0 ? delay + 1 : 0, std::vector<double>(n, 0.0));
  hist_pos = 0;
  RCLCPP_INFO_STREAM(logger, "torque command delay: " << delay << " physics steps (" << delay * m->opt.timestep * 1000.0 << " ms)"
                                                      << (delay ? "" : ", none (as before)"));
  return true;
}

void MuJoCoSimulator::updateLinkTorque()
{
  // The real FR3's joint torque sensors sit after the gearbox: they read the load on the link, not the motor's effort. The gearbox friction,
  // the viscous part and the rotor inertia (armature) are paid on the motor side. So: link torque = actuator + friction forces (they oppose
  // the motion, or carry part of the load at rest) + damping force - armature x acceleration. Called after mj_step2 (constraint forces valid).
  if (!link_side)
  {
    return;
  }
  std::vector<double> fl(m->nv, 0.0);
  for (int r = 0; r < d->nefc; ++r)
  {
    if (d->efc_type[r] == mjCNSTR_FRICTION_DOF)
    {
      fl[d->efc_id[r]] += d->efc_force[r];   // the dof-friction row's Jacobian is the unit vector of its dof
    }
  }
  for (size_t i = 0; i < tau_link.size(); ++i)
  {
    const int k = dof_adr[i];
    tau_link[i] = d->qfrc_actuator[k] + fl[k] + d->qfrc_damper[k] + d->qfrc_applied[k] - m->dof_armature[k] * d->qacc[k];
  }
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
  robot_root = m->body_rootid[m->jnt_bodyid[mj_name2id(m, mjOBJ_JOINT, joint_names[0].c_str())]];
  tcp_site = mj_name2id(m, mjOBJ_SITE, "hand_tcp");
  flange_site = mj_name2id(m, mjOBJ_SITE, "attachment_site");
  hand_body = mj_name2id(m, mjOBJ_BODY, "hand");
  if (tcp_site < 0)
  {
    RCLCPP_WARN(logger, "no site 'hand_tcp' in the model: the emulated external wrench stays zero (the joint torques still work)");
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
  if (!buildHand(logger))
  {
    RCLCPP_ERROR(logger, "Could not start the simulation: hand numerics wrong (see above)");
    state_mutex.unlock();
    return 1;
  }
  buildObjects(logger);
  copyObjectPoses();
  startSimNode();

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

    // the contact forces of this step exist now: refresh the emulated Franka robot state
    state_mutex.lock();
    updateLinkTorque();
    updateRobotState();
    state_mutex.unlock();
    copyObjectPoses();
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
    // link side: the value of the last full step (computed in updateLinkTorque after mj_step2; mj_step1 has no constraint forces yet)
    eff_state[i] = (link_side && i < tau_link.size()) ? tau_link[i] : d->qfrc_actuator[dof_adr[i]];
  }
}

}  // namespace crisp_mujoco_sim
