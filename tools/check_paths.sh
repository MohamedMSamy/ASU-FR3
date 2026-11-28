#!/usr/bin/env bash
# check_paths.sh -- the scripts check a WHOLE path against the workspace before anything moves (lab_common.check_path), at every edge.
# Pass criteria (written before the first run, 2026-11-27):
#   refused, TCP unchanged (< 2 mm):  a circle crossing the inner radius (03); two waypoints both inside whose straight line cuts inside
#     the inner radius (02); straight moves (15) past the outer radius, the top, the floor, an azimuth edge, and past only the reach sphere
#   runs:     a circle fully inside (03); a move inward from an arm resting a few mm outside after a gate clamp (the start slack)
#   refused:  a move further out from that position
# Every point comes from WORKSPACE (tools/ws_points.py), so the test follows the workspace whatever its numbers.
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

P() { python3 tools/ws_points.py "$@"; }
echo "workspace: $(P show)"
echo "refused before moving"
try refuse "03 circle through the inner radius (0.30 m at $(P circle_center))" 03 --shape circle --center $(P circle_center) --width 0.30
printf "%s\n%s\n" "$(P chord_a | tr ' ' ',')" "$(P chord_b | tr ' ' ',')" > "$WP"    # both just inside the inner radius; their line cuts 3 cm inside it
try refuse "02 two inside waypoints, the line between them cuts the inner radius" 02 --file check_paths_wp.csv --no-return
try refuse "15 past the outer radius ($(P outer_out))"     15 --xyz $(P outer_out) --down
try refuse "15 past the top ($(P top_out))"                15 --xyz $(P top_out) --down
try refuse "15 past the floor ($(P floor_out))"            15 --xyz $(P floor_out) --down
try refuse "15 past an azimuth edge ($(P az_out))"         15 --xyz $(P az_out) --down
if [ "$(P reach_out)" != none ]; then try refuse "15 past only the reach sphere ($(P reach_out))" 15 --xyz $(P reach_out) --down
else echo "  (the reach sphere never binds inside this workspace: no reach-only point)"; fi

echo "runs"
try run "03 circle fully inside (0.10 m at $(P inside_center))" 03 --shape circle --center $(P inside_center) --width 0.10 --speed 0.05
./fr3 run sim 15 --xyz $(P ready) --down --yes >/dev/null 2>&1
echo "start slack: the gate clamps a target 3 cm inside the inner radius to it; the arm rests a few mm outside"
R() { ./fr3 ros2 sim "$@" 2>/dev/null; }
R param set /safety_gate max_lin_speed 0.10 >/dev/null   # approach the edge slowly: at 300/15 a fast approach overshoots it by up to 19 mm (sim, 2026-11-28) and trips the gate
./fr3 ros2 sim topic pub -w 0 -r 50 -t 300 /target_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: base}, pose: {position: $(P inner_out --yaml), orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}}" >/dev/null 2>&1
R param set /safety_gate max_lin_speed "$(python3 -c "import sys; sys.path.insert(0, 'config'); import lab_config as C; print(C.GATE['max_lin_speed'])")" >/dev/null
sleep 1; echo "  TCP $(tcp)"
try refuse "15 further out from there ($(P inner_further))" 15 --xyz $(P inner_further) --down
try run "15 inward from there ($(P ready))" 15 --xyz $(P ready) --down
echo "== $ok passed, $bad failed"
