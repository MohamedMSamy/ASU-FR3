#!/usr/bin/env bash
# check_paths.sh -- the scripts check a WHOLE path against the workspace before anything moves (lab_common.check_path), at every edge.
# Pass criteria (written before the first run, 2026-11-27):
#   refused, TCP unchanged (< 2 mm):  a circle crossing the inner radius (03); two waypoints both inside whose straight line cuts inside
#     the inner radius (02); straight moves (15) past the outer radius, the top, the floor, an azimuth edge, and past only the reach sphere
#   runs:     a circle fully inside (03); a move inward from an arm resting a few mm outside after a gate clamp (the start slack)
#   refused:  a move further out from that position
# Starts its own stack (FR3_PROJECT asu-fr3-paths, ROS_DOMAIN_ID 88: never the default one). About 4 minutes.
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
export FR3_PROJECT=asu-fr3-paths ROS_DOMAIN_ID=88
WP=data/check_paths_wp.csv
trap 'rm -f "$WP"; ./fr3 down mujoco >/dev/null 2>&1' EXIT
ok=0; bad=0; res() { if [ "$1" = 1 ]; then echo "  PASS $2"; ok=$((ok+1)); else echo "  FAIL $2"; bad=$((bad+1)); fi; }
tcp() { ./fr3 ros2 sim topic echo --once --field pose.position /current_pose 2>/dev/null | grep -oE -- "-?[0-9]+[.][0-9]+(e-?[0-9]+)?" | tr '\n' ' '; }
moved_mm() { python3 -c "import math; a=list(map(float,'$1'.split())); b=list(map(float,'$2'.split())); print(f'{math.dist(a[:3], b[:3]) * 1000:.1f}')"; }
# run a script; expect "refuse" (exit != 0 and TCP unchanged) or "run" (exit 0)
try() { local expect=$1 what=$2; shift 2; local p0 p1 out rc
  p0=$(tcp); out=$(./fr3 run sim "$@" --yes 2>&1); rc=$?; sleep 1; p1=$(tcp); local d; d=$(moved_mm "$p0" "$p1")
  local msg; msg=$(echo "$out" | grep -E "^(ValueError|SystemExit)|^  !!|refusing" | head -1 | sed -E 's/^(ValueError|SystemExit): //; s/^  !! //' | cut -c1-120)
  if [ "$expect" = refuse ]; then res "$([ $rc -ne 0 ] && python3 -c "print(1 if $d < 2.0 else 0)")" "$what: refused, moved $d mm ($msg)"
  else res "$([ $rc -eq 0 ] && echo 1)" "$what: ran (rc $rc, moved $d mm)"; fi; }

./fr3 down mujoco >/dev/null 2>&1; sleep 2
(./fr3 up mujoco > /tmp/check_paths_stack.log 2>&1 &)
for i in $(seq 1 40); do sleep 4; timeout 20 ./fr3 run sim 00 >/dev/null 2>&1 && break; done; sleep 5
./fr3 setk sim 300 15 >/dev/null 2>&1
./fr3 run sim 15 --xyz 0.40 0 0.45 --down --activate --yes >/dev/null 2>&1

echo "refused before moving"
try refuse "03 circle through the inner radius (0.5 m wide at 0.40)" 03 --shape circle --width 0.5
printf "0.25, -0.14, 0.45\n0.25, 0.14, 0.45\n" > "$WP"      # both at r 0.287 (inside); the line between them passes r 0.25 (inside the inner radius)
try refuse "02 two inside waypoints, the line between them cuts the inner radius" 02 --file check_paths_wp.csv --no-return
try refuse "15 past the outer radius (x 0.80)"            15 --xyz 0.80 0 0.40 --down
try refuse "15 past the top (z 0.80)"                     15 --xyz 0.40 0 0.80 --down
try refuse "15 past the floor (z 0.02)"                   15 --xyz 0.45 0 0.02 --down
try refuse "15 past an azimuth edge (y 0.45 at x 0.10)"    15 --xyz 0.10 0.45 0.45 --down
try refuse "15 past only the reach sphere (0.72, 0, 0.72)" 15 --xyz 0.72 0 0.72 --down

echo "runs"
try run "03 circle fully inside (0.10 m at 0.45)" 03 --shape circle --center 0.45 0 0.45 --width 0.10 --speed 0.05
./fr3 run sim 15 --xyz 0.40 0 0.45 --down --yes >/dev/null 2>&1
echo "start slack: the gate clamps a target at x 0.25 to the inner radius; the arm rests a few mm outside"
./fr3 ros2 sim topic pub -w 0 -r 50 -t 200 /target_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: base}, pose: {position: {x: 0.25, y: 0.0, z: 0.45}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}}" >/dev/null 2>&1
sleep 1; echo "  TCP $(tcp)"
try refuse "15 further out from there (x 0.26)" 15 --xyz 0.26 0 0.45 --down
try run "15 inward from there (x 0.35)" 15 --xyz 0.35 0 0.45 --down
echo "== $ok passed, $bad failed"
