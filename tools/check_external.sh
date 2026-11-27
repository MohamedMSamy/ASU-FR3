#!/usr/bin/env bash
# check_external.sh -- regression test of the external torque and wrench topics in the MuJoCo sim (the plugin's emulated fr3/robot_state).
# Builds a scene with a fixed table under the hand, starts a mujoco stack with it, and checks: no start-up controller errors, the
# franka_robot_state_broadcaster active, its torque and wrench topics publishing, zero load in free air, and a press on the table: the wrench equals the Cartesian spring
# force K x (TCP height - target height) within 10 %, pointing the right way, and the joint torques are not zero.
#   tools/check_external.sh       (stops any mujoco stack, about 2 minutes, stops it again; the generated scene is deleted at the end)
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
export FR3_PROJECT=asu-fr3-check-external ROS_DOMAIN_ID=91   # its own stack, never the default one (someone's sim may be running): ./fr3 down/up below only touch this one
FAIL=0
LOG=$(mktemp); exec > >(tee "$LOG") 2>&1
ok()  { echo "PASS  $1"; }
bad() { echo "FAIL  $1  ($2)"; FAIL=1; }
SCENE=models/scene_fric_gravcomp_pushtest.xml
STACK_LOG=/tmp/check_external_stack.log
cleanup() { rm -f "$SCENE"; ./fr3 down mujoco >/dev/null 2>&1; }
trap cleanup EXIT

# the v4 scene (the sim default) plus a fixed table: top surface at z = 0.40 m under (0.40, 0, z)
python3 - "$SCENE" <<'E'
import sys
s = open("models/scene_fric_gravcomp_v4.xml").read()
assert s.count("<worldbody>") == 1
s = s.replace("<worldbody>", '<worldbody>\n    <geom name="pushtable" type="box" pos="0.40 0 0.38" size="0.08 0.08 0.02" rgba="0.6 0.4 0.2 1"/>', 1)
open(sys.argv[1], "w").write(s)
E
./fr3 down mujoco >/dev/null 2>&1; sleep 3
(FR3_SCENE=scene_fric_gravcomp_pushtest.xml ./fr3 up mujoco > "$STACK_LOG" 2>&1 &)
for i in $(seq 1 40); do sleep 4; timeout 20 ./fr3 run sim 00 >/dev/null 2>&1 && break; done
sleep 5

# 1. start-up: no controller errors, both broadcasters active
if grep -qE "'type' param was not defined|Failed loading controller" "$STACK_LOG"; then bad "start-up without controller errors" "$(grep -m1 -E "type' param|Failed loading" "$STACK_LOG" | sed 's/.*\] //' | cut -c1-120)"; else ok "start-up without controller errors"; fi
st=$(./fr3 run sim 00 2>&1)
for c in franka_robot_state_broadcaster; do
  grep -qE "^ *$c +active" <<<"$st" && ok "$c active" || bad "$c active" "$(grep "$c" <<<"$st" | head -1)"
done

# 2. both topics publish at the control rate (expect about 1000 Hz; at least 300)
for t in /franka_robot_state_broadcaster/external_wrench_in_base_frame /franka_robot_state_broadcaster/external_joint_torques; do
  hz=$(timeout 8 ./fr3 ros2 sim topic hz "$t" 2>&1 | grep -m1 "average rate" | awk '{print $3}')
  python3 -c "import sys; sys.exit(0 if float('${hz:-0}') > 300 else 1)" 2>/dev/null && ok "$t publishes at ${hz} Hz" || bad "$t rate" "rate '${hz}'"
done

wrench() { timeout 10 ./fr3 ros2 sim topic echo "$1" --once 2>/dev/null | python3 -c "
import sys, yaml
d = yaml.safe_load(sys.stdin.read().split('---')[0]) or {}
if not isinstance(d, dict) or not d: print('')
elif 'wrench' in d: w = d['wrench']; print(w['force']['x'], w['force']['y'], w['force']['z'], w['torque']['x'], w['torque']['y'], w['torque']['z'])
else: print(' '.join(str(x) for x in d['effort']))"; }
tcp_z() { ./fr3 run sim 00 2>&1 | python3 -c "
import re, sys
t = sys.stdin.read(); i = t.find('TCP position'); j = t.find(':', i)
print(re.findall(r'-?\d+\.?\d*', t[j + 1:t.find(']', j)])[2])"; }

# 3. free air (at home, nothing touches the arm): zero load
./fr3 run sim 08 --yes >/dev/null 2>&1; sleep 2
w=$(wrench /franka_robot_state_broadcaster/external_wrench_in_base_frame); tq=$(wrench /franka_robot_state_broadcaster/external_joint_torques); wk=$(wrench /franka_robot_state_broadcaster/external_wrench_in_stiffness_frame)
python3 - "$w" "$tq" <<'E'
import sys
w = [float(x) for x in sys.argv[1].split()]; t = [float(x) for x in sys.argv[2].split()]
ok = len(w) == 6 and len(t) == 7 and max(map(abs, w)) < 0.01 and max(map(abs, t)) < 0.01
print(("PASS  free air: wrench and torques zero" if ok else "FAIL  free air  ") + f" (max |wrench| {max(map(abs, w)) if w else 'n/a'}, max |tau| {max(map(abs, t)) if t else 'n/a'})")
E

# 4. press on the table: K = 300 N/m, target 3 cm below the surface
./fr3 setk sim 300 15 >/dev/null 2>&1
# approach at 0.10 m/s (the speed this test was written with): at the slower default since 2026-11-27 (0.05) the hand lands 3.6 mm short in x
# and the table's friction holds it there, so a real 2 N sideways force appears (measured) and the sideways check below would fail
./fr3 run sim 15 --xyz 0.40 0 0.44 --down --activate --lin-speed 0.10 --yes >/dev/null 2>&1; sleep 2
./fr3 run sim 15 --xyz 0.40 0 0.37 --down --lin-speed 0.10 --yes >/dev/null 2>&1; sleep 4
z=$(tcp_z); w=$(wrench /franka_robot_state_broadcaster/external_wrench_in_base_frame); tq=$(wrench /franka_robot_state_broadcaster/external_joint_torques); wk=$(wrench /franka_robot_state_broadcaster/external_wrench_in_stiffness_frame)
python3 - "$z" "$w" "$tq" "$wk" <<'E'
import sys
z = float(sys.argv[1]); w = [float(x) for x in sys.argv[2].split()]; t = [float(x) for x in sys.argv[3].split()]; wk = [float(x) for x in sys.argv[4].split()]
if len(w) != 6 or len(t) != 7:
    print(f"FAIL  press: no wrench or torque message (wrench {w}, torques {t})"); sys.exit()
spring = 300.0 * (z - 0.37)                      # N, the Cartesian spring pulls the hand down this hard; the table pushes back as much
fz_base = w[2]                                   # base frame: the table pushes the hand up
print(f"      TCP z {z:.4f} m, spring {spring:.2f} N; wrench, base frame {[round(x, 2) for x in w]}; TCP frame {[round(x, 2) for x in wk]}; joint torques {[round(x, 2) for x in t]}")
print(("PASS" if len(wk) == 6 and abs(wk[2] + fz_base) <= 0.02 * max(abs(fz_base), 1) else "FAIL") + f"  press: stiffness-frame z = minus base z (hand points down): {wk[2] if wk else 'n/a'}")
print(("PASS" if spring > 3 and abs(fz_base - spring) <= 0.10 * spring else "FAIL") + f"  press: upward force {fz_base:.2f} N against the spring {spring:.2f} N (10 %)")
print(("PASS" if max(abs(w[0]), abs(w[1])) < 0.1 * max(spring, 1) else "FAIL") + f"  press: sideways force small ({w[0]:.2f}, {w[1]:.2f} N)")
print(("PASS" if max(map(abs, t)) > 0.5 else "FAIL") + f"  press: joint torques not zero (largest {max(map(abs, t)):.2f} N m)")
E
./fr3 setk sim 300 15 >/dev/null 2>&1

sleep 1; grep -q "^FAIL" "$LOG" && FAIL=1
echo; [ $FAIL -eq 0 ] && echo "ALL PASS" || { echo "SOME CHECKS FAILED"; exit 1; }
