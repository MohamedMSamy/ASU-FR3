#!/usr/bin/env bash
# try_trip.sh -- trip the safety gate on purpose in YOUR running sim, watch it in RViz, then reset. Nothing here is meant for the real arm.
#   tools/try_trip.sh               the joint-speed trip (default)
#   tools/try_trip.sh speed         joint-speed trip: the limit is tightened live to 3 %, a 5 cm move trips it
#   tools/try_trip.sh stiffness     a stiffness above the ceiling set directly (setk itself refuses): trips, stiffness drops to 300/15
#   tools/try_trip.sh publisher     two publishers on /target_pose: trips; the reset is refused while both run, accepted after
#   tools/try_trip.sh trajectory    a trajectory goal past joint 7's range: the gate cancels it at the range and trips
#   tools/try_trip.sh all           the four, one after the other
# Uses the stack of this terminal (FR3_PROJECT / ROS_DOMAIN_ID as exported), so start it first, with RViz to see it:
#   ./fr3 up mujoco --rviz          (the workspace wireframe turns red while the gate is TRIPPED)
# Each trip: status before, the trip, status after, a pause to look, then the reset and home. About 30 s per trip.
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
R() { ./fr3 ros2 sim "$@" 2>/dev/null; }
status() { ./fr3 gate sim status | python3 -c "import json,sys; d=json.loads(sys.stdin.read()); print('  gate:', d['state'], '|', d['reason'][:110], '| trips', d['counts']['trips'])" 2>/dev/null || echo "  gate: no status (is the stack up in this terminal's FR3_PROJECT / ROS_DOMAIN_ID?)"; }
look() { echo "  -> look at RViz now (wireframe red); reset in ${1:-5} s"; sleep "${1:-5}"; }
back() { ./fr3 setk sim 300 15 >/dev/null 2>&1; ./fr3 run sim 08 --yes >/dev/null 2>&1; echo -n "  home, then reset: "; ./fr3 gate sim reset | grep -oE "success=(True|False)[^)]*" | head -1; status; echo; }
start() { echo "== $1"; ./fr3 run sim 08 --yes >/dev/null 2>&1; ./fr3 setk sim 300 15 >/dev/null 2>&1
          ./fr3 run sim 15 --xyz 0.40 0 0.45 --down --activate --yes >/dev/null 2>&1 || { echo "  could not move to the start pose (gate tripped already? ./fr3 gate sim reset)"; return 1; }; status; }
POSE="{header: {frame_id: base}, pose: {position: {x: 0.40, y: 0.0, z: 0.45}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}}"

speed() { start "joint-speed trip" || return
  R param set /safety_gate joint_speed_fraction 0.03 >/dev/null; echo "  speed limit tightened to 3 % of the joint limits; moving 5 cm"
  ./fr3 run sim 15 --xyz 0.40 0.05 0.45 --down --yes >/dev/null 2>&1; status; look
  R param set /safety_gate joint_speed_fraction 0.7 >/dev/null; back; }
stiffness() { start "stiffness trip" || return
  echo -n "  setk 300 80: "; ./fr3 setk sim 300 80 2>&1 | tail -1
  echo "  setting k_rot 80 directly (what setk refuses)"
  for a in x y z; do R param set /cartesian_impedance_controller task.k_rot_$a 80.0 >/dev/null; done; sleep 2; status
  echo -n "  k_rot_x now: "; R param get /cartesian_impedance_controller task.k_rot_x | tail -1; look; back; }
publisher() { start "second-publisher trip" || return
  echo "  two publishers of the same pose (nothing moves)"
  R topic pub -w 0 -r 50 -t 400 /target_pose geometry_msgs/msg/PoseStamped "$POSE" >/dev/null & sleep 1
  R topic pub -w 0 -r 50 -t 250 /target_pose geometry_msgs/msg/PoseStamped "$POSE" >/dev/null & sleep 2; status
  echo -n "  reset while both run: "; ./fr3 gate sim reset | grep -oE "success=(True|False)[^)]*" | head -1; wait; look 2; back; }
trajectory() { echo "== trajectory trip"; ./fr3 run sim 08 --yes >/dev/null 2>&1; status
  echo "  goal: joint 7 to 3.0 rad in 6 s (its range ends at 3.016; the gate stops at 2.916)"
  timeout 15 ./fr3 ros2 sim action send_goal /joint_trajectory_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
    "{trajectory: {joint_names: [fr3_joint1, fr3_joint2, fr3_joint3, fr3_joint4, fr3_joint5, fr3_joint6, fr3_joint7], points: [{positions: [0.0, -0.7853, 0.0, -2.3561, 0.0, 1.5708, 3.0], time_from_start: {sec: 6}}]}}" 2>/dev/null \
    | grep -E "Goal finished" | sed 's/^/  /'; status; look; back; }

case "${1:-speed}" in
  speed|stiffness|publisher|trajectory) "$1";;
  all) speed; stiffness; publisher; trajectory;;
  *) echo "usage: $0 [speed|stiffness|publisher|trajectory|all]"; exit 2;;
esac
