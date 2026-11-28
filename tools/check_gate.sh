#!/usr/bin/env bash
# check_gate.sh -- the safety gate in the sim, the 10 tests of archive/docs/SAFETY_GATE.md section 10 (pass criteria written before the run):
#   1 start: the gate runs, the controllers read only target_pose_safe        2 transparency: a normal move, no workspace or lead clips
#   3 target outside the workspace -> clamped, TCP stays inside               4 0.3 m step -> ramped (speed clips), lead <= 50 mm
#   5 NaN / bad quaternion / wrong frame -> dropped, arm does not move        6 second publisher -> TRIPPED; reset refused while it is there
#   7 stiffness above the ceiling -> TRIPPED, stiffness set to 300/15         8 fast joint (speed fraction tightened live) -> TRIPPED
#   9 live parameter looser than lab_config -> refused                        10 gate killed -> the arm holds its last target
# Phase 2 (2026-11-27), run before 10:
#  11 a publisher on /target_pose_safe (bypass) -> TRIPPED; reset accepted once it is gone
#  12 Cartesian controller switched on after a trajectory move with NO new target -> the arm stays (moves < 3 mm), no pull back
#  13 trajectory goal beyond a joint's range (j7 to 3.0 rad) -> TRIPPED on the reference, goal cancelled, j7 stops 2.80..2.95
#  14 fast trajectory goal (j1 at 0.4 rad/s; speed fraction tightened live to 0.1 = 0.26 rad/s) -> TRIPPED, goal cancelled, j1 stops short
#  15 trajectory goal that swings the hand out of the workspace (j1 to the WORKSPACE's az_max + 0.3 rad, read from lab_config) -> TRIPPED on
#     the reference TCP, goal cancelled, j1 stops near the edge (az_max .. az_max + 0.08 rad); the gate's forward kinematics matches the measured
#     TCP (< 2 mm). (Until 2026-11-28 the goal was a fixed 1.5 rad against the 67.6 deg limit: with a wider workspace it was inside.)
# Needs nothing running; starts and stops the sim (FR3_SCENE, default v4). About 4 minutes.
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
export FR3_PROJECT=asu-fr3-check-gate ROS_DOMAIN_ID=90   # its own stack, never the default one (someone's sim may be running): ./fr3 down/up below only touch this one
S=${FR3_SCENE:-scene_fric_gravcomp_v4.xml}
R() { ./fr3 ros2 sim "$@" 2>/dev/null; }
status() { ./fr3 gate sim status; }
field() { status | python3 -c "import json,sys; d=json.loads(sys.stdin.read()); print($1)"; }
pose() { R topic echo --once --field pose.position /current_pose | tr '\n' ' '; echo; }
pubp() { R topic pub -w 0 -r 50 -t ${3:-100} /target_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: ${2:-base}}, pose: {position: $1, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}}" >/dev/null; }
jq() { R topic echo --once /franka/joint_states | python3 -c "
import sys, yaml
d = yaml.safe_load(sys.stdin.read().split('---')[0]); n = d['name']; p = d['position']
print(' '.join(f'{p[n.index(f\"fr3_joint{i}\")]:.4f}' for i in range(1, 8)))"; }
JNAMES="[fr3_joint1, fr3_joint2, fr3_joint3, fr3_joint4, fr3_joint5, fr3_joint6, fr3_joint7]"
traj() { timeout ${3:-20} ./fr3 ros2 sim action send_goal /joint_trajectory_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: $JNAMES, points: [{positions: [$1], time_from_start: {sec: $2, nanosec: 0}}]}}" 2>/dev/null | grep -E "status|Goal" | tr '\n' ' '; echo; }
ok=0; bad=0; res() { if [ "$1" = 1 ]; then echo "  PASS $2"; ok=$((ok+1)); else echo "  FAIL $2"; bad=$((bad+1)); fi; }

./fr3 down mujoco >/dev/null 2>&1; sleep 3
(FR3_SCENE=$S ./fr3 up mujoco > /tmp/check_gate.log 2>&1 &)
for i in $(seq 1 40); do sleep 4; timeout 20 ./fr3 run sim 00 >/dev/null 2>&1 && break; done; sleep 5

echo "1 start"
grep -E "\[gate\].*start" /tmp/check_gate.log | sed 's/.*\[gate\]/  [gate]/' | cut -c1-200
sub=$(R topic info /target_pose_safe | grep -c "Subscription count: [1-9]")   # 3 since gravity_compensation reads it too
res $([ "$sub" = 1 ] && grep -q "\[gate\].*start" /tmp/check_gate.log && echo 1) "gate started, controllers subscribed to target_pose_safe"

echo "2 transparency"
./fr3 run sim 08 --yes >/dev/null 2>&1
./fr3 run sim 15 --xyz 0.45 0.10 0.40 --down --activate --yes >/dev/null 2>&1
c=$(field "d['counts']['clip_workspace'], d['counts']['clip_lead'], d['counts']['dropped'], d['counts']['trips'], d['state']"); echo "  ws, lead, dropped, trips, state: $c"
p=$(pose); echo "  TCP $p"
res $(echo "$c" | grep -qE "^0 0 0 0" && echo "$p" | python3 -c "import sys,re; v=list(map(float,re.findall(r'-?[0-9]+[.][0-9]+(?:e-?[0-9]+)?',sys.stdin.read())));print(1 if abs(v[0]-0.45)<0.01 and abs(v[1]-0.10)<0.01 and abs(v[2]-0.40)<0.01 else 0)" | grep -q 1 && echo 1) "normal move reached (0.45, 0.10, 0.40), no clips"

OUT=$(python3 tools/ws_points.py outer_out --yaml); EDGE=$(python3 -c "import sys, math; sys.path.insert(0, 'config'); import lab_config as C; w = C.WORKSPACE
print(f\"{min(w['r_max'], math.sqrt(w['reach'] ** 2 - (0.40 - w['shoulder'][2]) ** 2)):.4f}\")")
echo "3 outside the workspace ($OUT; the edge at z 0.40 is r $EDGE)"
pubp "$OUT" base 300
p=$(pose); echo "  TCP $p"; c=$(field "d['counts']['clip_workspace']"); echo "  clip_workspace $c"
res $(echo "$p" | python3 -c "import sys,re,math; v=list(map(float,re.findall(r'-?[0-9]+[.][0-9]+(?:e-?[0-9]+)?',sys.stdin.read()))); print(1 if math.hypot(v[0],v[1])<$EDGE+0.01 and math.hypot(v[0],v[1])>$EDGE-0.05 else 0)" | grep -q 1 && [ "$c" -gt 0 ] && echo 1) "TCP stopped at the workspace edge (r <= $EDGE + 0.01)"

echo "4 0.3 m step (to 0.40 0 0.45 from the edge), sampled lead"
(pubp "{x: 0.40, y: 0.0, z: 0.45}" base 250 &)
mx=0; for i in 1 2 3 4 5 6; do sleep 0.4; l=$(field "d.get('out_minus_raw_mm',0)"); echo "  out-raw ${l} mm"; done
sleep 3; c=$(field "d['counts']['clip_speed']"); echo "  clip_speed $c"; p=$(pose); echo "  TCP $p"
res $([ "$c" -gt 0 ] && echo "$p" | python3 -c "import sys,re; v=list(map(float,re.findall(r'-?[0-9]+[.][0-9]+(?:e-?[0-9]+)?',sys.stdin.read()))); print(1 if abs(v[0]-0.40)<0.01 and abs(v[2]-0.45)<0.01 else 0)" | grep -q 1 && echo 1) "step ramped (speed clips) and reached"
grep -E "clip_lead" /tmp/check_gate.log | tail -1 | sed 's/.*\[gate\]/  [gate]/' | cut -c1-160

echo "5 bad targets"
d0=$(field "d['counts']['dropped']")
R topic pub -r 50 -t 25 /target_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: base}, pose: {position: {x: .nan, y: 0.0, z: 0.4}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}}" >/dev/null
R topic pub -r 50 -t 25 /target_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: base}, pose: {position: {x: 0.5, y: 0.0, z: 0.4}, orientation: {x: 0.5, y: 0.0, z: 0.0, w: 0.0}}}" >/dev/null
pubp "{x: 0.50, y: 0.0, z: 0.40}" world 25
d1=$(field "d['counts']['dropped']"); p=$(pose); echo "  dropped $d0 -> $d1; TCP $p"
res $([ $((d1-d0)) -ge 70 ] && echo "$p" | python3 -c "import sys,re; v=list(map(float,re.findall(r'-?[0-9]+[.][0-9]+(?:e-?[0-9]+)?',sys.stdin.read()))); print(1 if abs(v[0]-0.40)<0.01 else 0)" | grep -q 1 && echo 1) "NaN, bad quaternion, wrong frame dropped; arm stayed"

echo "6 second publisher"
(pubp "{x: 0.40, y: 0.0, z: 0.45}" base 400 &); (pubp "{x: 0.42, y: 0.0, z: 0.45}" base 400 &); sleep 4
st=$(field "d['state'], d['reason'][:90]"); echo "  $st"
r1=$(./fr3 gate sim reset | tr '\n' ' '); echo "  reset while both run: $r1"; sleep 6
r2=$(./fr3 gate sim reset | tr '\n' ' '); echo "  reset after: $r2"
res $(echo "$st" | grep -q TRIPPED && echo "$r1" | grep -q "False" && echo "$r2" | grep -q "True" && echo 1) "TRIPPED on 2 publishers; reset refused, then accepted"

echo "7 stiffness above the ceiling (k_rot 80)"
./fr3 setk sim 300 80 | tail -1
for a in x y z; do R param set /cartesian_impedance_controller task.k_rot_$a 80.0 >/dev/null; done; sleep 3
st=$(field "d['state'], d['reason'][:80]"); echo "  $st"
k=$(R param get /cartesian_impedance_controller task.k_rot_x | tail -1); echo "  k_rot_x now: $k"
res $(echo "$st" | grep -q TRIPPED && echo "$k" | grep -q "15.0" && echo 1) "setk refused, direct set TRIPPED, stiffness lowered to 15"
./fr3 setk sim 300 15 >/dev/null; ./fr3 gate sim reset >/dev/null

echo "8 joint speed (fraction tightened live to 0.03)"
R param set /safety_gate joint_speed_fraction 0.03 | tail -1
./fr3 run sim 15 --xyz 0.45 -0.10 0.45 --down --yes >/dev/null 2>&1
st=$(field "d['state'], d['reason'][:100]"); echo "  $st"
res $(echo "$st" | grep -q "TRIPPED.*joint" && echo 1) "fast joint TRIPPED the gate"
R param set /safety_gate joint_speed_fraction 0.7 >/dev/null; ./fr3 setk sim 300 15 >/dev/null; ./fr3 gate sim reset | tail -1

echo "9 looser live parameter"
o=$(./fr3 ros2 sim param set /safety_gate max_lead_pos 0.2 2>&1 | grep -v multicast | tail -1); echo "  $o"
res $(echo "$o" | grep -qi "fail\|only" && echo 1) "looser than lab_config refused"

echo "11 publisher on /target_pose_safe"
p0=$(R topic echo --once --field pose.position /current_pose | tr '\n' ' ' | python3 -c "import sys,re; v=re.findall(r'-?[0-9]+[.][0-9]+(?:e-?[0-9]+)?',sys.stdin.read()); print('{x: %s, y: %s, z: %s}' % tuple(v[:3]))")
R topic pub -r 20 -t 60 /target_pose_safe geometry_msgs/msg/PoseStamped "{header: {frame_id: base}, pose: {position: $p0, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}}" >/dev/null &
sleep 2.5; st=$(field "d['state'], d['reason'][:90]"); echo "  $st"; wait; sleep 1.5
r2=$(./fr3 gate sim reset | tr '\n' ' '); echo "  reset after: $r2"
res $(echo "$st" | grep -q "TRIPPED.*bypasses" && echo "$r2" | grep -q "True" && echo 1) "bypass publisher TRIPPED the gate; reset accepted after"
./fr3 setk sim 300 15 >/dev/null

echo "12 switch-on after a trajectory move, no new target"
./fr3 run sim 08 --yes >/dev/null 2>&1; sleep 1
traj "0.3, -0.7853, 0.0, -2.3561, 0.0, 1.5708, 0.7853" 3 >/dev/null; sleep 1
a=$(field "d['active'], d['counts']['idle_sync']"); echo "  before switch: active, idle_sync: $a"
p0=$(pose); R control switch_controllers --activate cartesian_impedance_controller --deactivate joint_trajectory_controller >/dev/null; sleep 3; p1=$(pose)
echo "  TCP before $p0"; echo "  TCP after  $p1"
res $(python3 -c "import re; a=list(map(float,re.findall(r'-?[0-9]+[.][0-9]+(?:e-?[0-9]+)?','$p0'))); b=list(map(float,re.findall(r'-?[0-9]+[.][0-9]+(?:e-?[0-9]+)?','$p1'))); print(1 if sum((x-y)**2 for x,y in zip(a,b))**0.5<0.003 else 0)" | grep -q 1 && echo 1) "Cartesian controller started where the arm is (moved < 3 mm)"

echo "13 trajectory beyond the j7 range"
./fr3 run sim 08 --yes >/dev/null 2>&1; sleep 1
c0=$(field "d['counts']['traj_cancel']")
r=$(traj "0.0, -0.7853, 0.0, -2.3561, 0.0, 1.5708, 3.0" 8 15); echo "  goal: $r"
sleep 2; q=$(jq); st=$(field "d['state'], d['reason'][:110]"); c1=$(field "d['counts']['traj_cancel']"); echo "  $st"; echo "  joints $q; cancels $c0 -> $c1"
res $(echo "$st" | grep -q "TRIPPED.*trajectory" && [ "$c1" -gt "$c0" ] && python3 -c "print(1 if 2.80 <= float('$q'.split()[6]) <= 2.95 else 0)" | grep -q 1 && echo 1) "stopped at the range (j7 2.80..2.95), goal cancelled"
./fr3 setk sim 300 15 >/dev/null; ./fr3 gate sim reset | tail -1

echo "14 fast trajectory (speed fraction 0.1)"
./fr3 run sim 08 --yes >/dev/null 2>&1; sleep 1
R param set /safety_gate joint_speed_fraction 0.1 | tail -1
c0=$(field "d['counts']['traj_cancel']")
r=$(traj "0.4, -0.7853, 0.0, -2.3561, 0.0, 1.5708, 0.7853" 1 10); echo "  goal: $r"
sleep 2; q=$(jq); st=$(field "d['state'], d['reason'][:110]"); c1=$(field "d['counts']['traj_cancel']"); echo "  $st"; echo "  joints $q; cancels $c0 -> $c1"
res $(echo "$st" | grep -q "TRIPPED" && [ "$c1" -gt "$c0" ] && python3 -c "print(1 if float('$q'.split()[0]) < 0.35 else 0)" | grep -q 1 && echo 1) "fast goal TRIPPED, cancelled, j1 short of 0.4"
R param set /safety_gate joint_speed_fraction 0.7 >/dev/null; ./fr3 setk sim 300 15 >/dev/null; ./fr3 gate sim reset | tail -1
./fr3 run sim 08 --yes >/dev/null 2>&1; ./fr3 run sim 15 --xyz 0.40 0 0.45 --down --activate --yes >/dev/null 2>&1   # test 10 needs the Cartesian controller

AZ=$(python3 -c "import sys, math; sys.path.insert(0, 'config'); import lab_config as C; print(f\"{math.radians(C.WORKSPACE['az_max_deg']):.4f}\")")
J1=$(python3 -c "print(f'{min($AZ + 0.3, 2.6):.4f}')")
echo "15 trajectory out of the workspace (j1 to $J1 rad: az_max $AZ + 0.3)"
./fr3 run sim 08 --yes >/dev/null 2>&1; sleep 1
grep -E "\[gate\].*fk_check" /tmp/check_gate.log | sed 's/.*\[gate\]/  [gate]/' | cut -c1-120 | tail -1
fk=$(grep -E "\[gate\].*fk_check" /tmp/check_gate.log | grep -oE "[0-9]+[.][0-9]+ mm" | tail -1 | cut -d' ' -f1)
c0=$(field "d['counts']['traj_cancel']")
r=$(traj "$J1, -0.7853, 0.0, -2.3561, 0.0, 1.5708, 0.7853" 8 15); echo "  goal: $r"
sleep 2; q=$(jq); st=$(field "d['state'], d['reason'][:120]"); c1=$(field "d['counts']['traj_cancel']"); echo "  $st"; echo "  joints $q; cancels $c0 -> $c1"
res $(echo "$st" | grep -q "TRIPPED.*reference TCP" && [ "$c1" -gt "$c0" ] && python3 -c "print(1 if $AZ <= float('$q'.split()[0]) <= $AZ + 0.08 and float('${fk:-99}') < 2.0 else 0)" | grep -q 1 && echo 1) "stopped at the workspace edge (j1 $AZ..+0.08), goal cancelled, FK within 2 mm"
./fr3 setk sim 300 15 >/dev/null; ./fr3 gate sim reset | tail -1
./fr3 run sim 08 --yes >/dev/null 2>&1; ./fr3 run sim 15 --xyz 0.40 0 0.45 --down --activate --yes >/dev/null 2>&1

echo "10 gate killed"
p0=$(pose); ./fr3 exec sim pkill -f safety_gate.py; sleep 1
pubp "{x: 0.50, y: 0.0, z: 0.35}" base 150; p1=$(pose); echo "  TCP before $p0"; echo "  TCP after  $p1"
res $(python3 -c "import re; a=list(map(float,re.findall(r'-?[0-9]+[.][0-9]+(?:e-?[0-9]+)?','$p0'))); b=list(map(float,re.findall(r'-?[0-9]+[.][0-9]+(?:e-?[0-9]+)?','$p1'))); print(1 if sum((x-y)**2 for x,y in zip(a,b))**0.5<0.003 else 0)" | grep -q 1 && echo 1) "arm held (moved < 3 mm) with no gate"

echo "events: $(ls -t data/logs/gate_sim_*.csv | head -1)  ($(($(wc -l < "$(ls -t data/logs/gate_sim_*.csv | head -1)")-1)) rows)"
./fr3 down mujoco >/dev/null 2>&1
echo "== $ok passed, $bad failed"
