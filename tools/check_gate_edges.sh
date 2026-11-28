#!/usr/bin/env bash
# check_gate_edges.sh -- edge cases of the safety gate and the scripts beyond tools/check_gate.sh. Pass criteria (written before the
# first run, 2026-11-28):
#   E1 08 from an arm resting ~7 mm outside the workspace (after a gate clamp): it homes (within 1 deg), the gate does not trip
#   E2 15 --down --yaw -170 (drives joint 7 toward its range; +170 turns the short way, to j7 -2.07: tested, changed 2026-11-28): TRIPPED "joint 7 ... range"; j7 stops >= 0.025 rad inside the range;
#      the reset is refused while it is there; after 08 the reset is accepted
#   E3 five scripts back to back: no trip
#   E4 a script killed (kill -9) mid-move, the next one started at once: the arm does not jump (< 6 cm); either no trip, or a
#      "2 publishers" trip that a reset clears within 15 s AND the second script stops with an error (exit != 0), not a silent success
#      (added after the first run, which showed exit 0 with the arm still)
#   E5 the gate killed: 01 refused (exit 1, not a crash), the arm unchanged (< 2 mm); 08 still runs
# Starts its own stack (FR3_PROJECT asu-fr3-edges, ROS_DOMAIN_ID 89: never the default one). About 6 minutes.
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
export FR3_PROJECT=asu-fr3-edges ROS_DOMAIN_ID=89
trap './fr3 down mujoco >/dev/null 2>&1' EXIT
R() { ./fr3 ros2 sim "$@" 2>/dev/null; }
ok=0; bad=0; res() { if [ "$1" = 1 ]; then echo "  PASS $2"; ok=$((ok+1)); else echo "  FAIL $2"; bad=$((bad+1)); fi; }
num='-?[0-9]+[.][0-9]+(e-?[0-9]+)?'
tcp() { R topic echo --once --field pose.position /current_pose | grep -oE -- "$num" | tr '\n' ' '; }
jq() { R topic echo --once /franka/joint_states | python3 -c "
import sys, yaml
d = yaml.safe_load(sys.stdin.read().split('---')[0]); n = d['name']; p = d['position']
print(' '.join(f'{p[n.index(f\"fr3_joint{i}\")]:.4f}' for i in range(1, 8)))"; }
dist_mm() { python3 -c "import math; a=list(map(float,'$1'.split())); b=list(map(float,'$2'.split())); print(f'{math.dist(a[:3], b[:3]) * 1000:.1f}')"; }
state() { ./fr3 gate sim status | python3 -c "import json,sys; d=json.loads(sys.stdin.read()); print(d['state'], '|', d['reason'][:110], '| trips', d['counts']['trips'])" 2>/dev/null || echo "none"; }
trips() { ./fr3 gate sim status | python3 -c "import json,sys; print(json.loads(sys.stdin.read())['counts']['trips'])" 2>/dev/null || echo -1; }
home_err() { python3 -c "
import math; q=list(map(float,'$1'.split())); h=[0.0,-0.7853,0.0,-2.3561,0.0,1.5708,0.7853]; print(f'{max(abs(a-b) for a,b in zip(q,h)) * 180 / math.pi:.2f}')"; }

./fr3 down mujoco >/dev/null 2>&1; sleep 2
(./fr3 up mujoco > /tmp/check_gate_edges_stack.log 2>&1 &)
for i in $(seq 1 40); do sleep 4; timeout 20 ./fr3 run sim 00 >/dev/null 2>&1 && break; done; sleep 5
./fr3 setk sim 300 15 >/dev/null 2>&1
./fr3 run sim 15 --xyz 0.40 0 0.45 --down --activate --yes >/dev/null 2>&1

echo "E1 08 from an arm resting outside the workspace"
R param set /safety_gate max_lin_speed 0.10 >/dev/null   # approach the edge slowly: at 300/15 a fast approach overshoots it by up to 19 mm (sim, 2026-11-28) and trips the gate
R topic pub -w 0 -r 50 -t 300 /target_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: base}, pose: {position: $(python3 tools/ws_points.py inner_out --yaml), orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}}" >/dev/null   # 3 cm inside the inner radius (from WORKSPACE)
R param set /safety_gate max_lin_speed "$(python3 -c "import sys; sys.path.insert(0, 'config'); import lab_config as C; print(C.GATE['max_lin_speed'])")" >/dev/null
sleep 1; p=$(tcp); echo "  TCP $p (r $(python3 -c "import math; v=list(map(float,'$p'.split())); print(round(math.hypot(v[0], v[1]), 4))"))"
t0=$(trips); ./fr3 run sim 08 --yes >/dev/null 2>&1; rc=$?; q=$(jq); e=$(home_err "$q"); t1=$(trips); echo "  08 rc $rc, home error $e deg, trips $t0 -> $t1; gate $(state)"
res "$([ $rc -eq 0 ] && [ "$t0" = "$t1" ] && python3 -c "print(1 if $e < 1.0 else 0)")" "08 homed from outside, no trip"

echo "E2 joint 7 toward its range (yaw -170)"
./fr3 run sim 15 --xyz 0.40 0 0.45 --down --activate --yes >/dev/null 2>&1
./fr3 run sim 15 --xyz 0.40 0 0.45 --down --yaw -170 --yes > /tmp/e2.txt 2>&1; sleep 2; tail -1 /tmp/e2.txt | cut -c1-150 | sed 's/^/  15: /'
st=$(state); q=$(jq); j7=$(echo "$q" | cut -d' ' -f7); echo "  $st"; echo "  j7 $j7 (range end 3.0159)"
r1=$(./fr3 gate sim reset | grep -oE "success=(True|False)[^)]*" | head -1); echo "  reset while there: $r1"
./fr3 run sim 08 --yes >/dev/null 2>&1; r2=$(./fr3 gate sim reset | grep -oE "success=(True|False)" | head -1); echo "  after 08: $r2"
res "$(echo "$st" | grep -q "TRIPPED.*joint 7.*range" && python3 -c "print(1 if abs($j7) <= 3.0159 - 0.025 else 0)" | grep -q 1 && echo "$r1" | grep -q False && echo "$r2" | grep -q True && echo 1)" "tripped before the range, reset refused there, accepted after 08"

echo "E3 five scripts back to back"
./fr3 setk sim 300 15 >/dev/null 2>&1; ./fr3 run sim 15 --xyz 0.40 0 0.45 --down --activate --yes >/dev/null 2>&1
t0=$(trips)
for x in 0.42 0.40 0.43 0.41 0.40; do ./fr3 run sim 15 --xyz $x 0 0.45 --down --yes >/dev/null 2>&1; done
t1=$(trips); echo "  trips $t0 -> $t1; gate $(state)"
res "$([ "$t0" = "$t1" ] && echo 1)" "no trip"

echo "E4 a script killed mid-move, the next one at once"
./fr3 run sim 15 --xyz 0.40 0 0.45 --down --yes >/dev/null 2>&1; t0=$(trips)
(./fr3 run sim 15 --xyz 0.40 0.15 0.45 --down --lin-speed 0.02 --yes >/dev/null 2>&1 &); sleep 4
./fr3 exec sim pkill -9 -f 15_set_target.py >/dev/null 2>&1; sleep 0.3; p0=$(tcp)
./fr3 run sim 15 --xyz 0.40 0 0.45 --down --yes > /tmp/e4.txt 2>&1; rc=$?; p1=$(tcp); t1=$(trips); st=$(state)
echo "  second script rc $rc; trips $t0 -> $t1; gate $st"
jump=$(dist_mm "$p0" "$p1")
if [ "$t0" = "$t1" ]; then
  res "$(python3 -c "print(1 if $jump < 60 else 0)")" "no trip; the arm moved $jump mm (back to the start, no jump)"
else
  ok4=0; for i in $(seq 1 15); do ./fr3 gate sim reset 2>/dev/null | grep -q "success=True" && { ok4=1; break; }; sleep 1; done
  grep -E "STOPPED|refus" /tmp/e4.txt | head -1 | cut -c1-150 | sed 's/^/  /'
  res "$([ $ok4 = 1 ] && [ $rc -ne 0 ] && echo "$st" | grep -q "publishers" && python3 -c "print(1 if $jump < 60 else 0)")" "trip on the dead publisher, the second script stopped (rc $rc), reset after ${i} s; the arm moved $jump mm"
fi

echo "E5 the gate killed"
./fr3 setk sim 300 15 >/dev/null 2>&1; ./fr3 run sim 15 --xyz 0.40 0 0.45 --down --activate --yes >/dev/null 2>&1
./fr3 exec sim pkill -f safety_gate.py >/dev/null 2>&1; sleep 2; p0=$(tcp)
o=$(./fr3 run sim 01 --duration 2 --yes 2>&1); rc=$?; p1=$(tcp); d=$(dist_mm "$p0" "$p1")
echo "  01 rc $rc: $(echo "$o" | grep -oE "no safety gate status[^.]*" | head -1); moved $d mm"
./fr3 run sim 08 --yes >/dev/null 2>&1; rc8=$?; echo "  08 rc $rc8"
res "$([ $rc -ne 0 ] && [ $rc -ne 139 ] && echo "$o" | grep -q "no safety gate status" && python3 -c "print(1 if $d < 2.0 else 0)" | grep -q 1 && [ $rc8 -eq 0 ] && echo 1)" "01 refused without the gate, 08 still runs"
echo "== $ok passed, $bad failed"
