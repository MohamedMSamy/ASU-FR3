#!/usr/bin/env bash
# check_mapping.sh -- regression test of the MuJoCo plugin's joint mapping (crisp_mujoco_sim).
# Builds a test model where the arm is NOT first: a free box (7 qpos, 6 dof) and a slider joint with its own actuator come BEFORE the arm
# in the model, and the slider's motor is the FIRST actuator. A plugin that maps by index reads the box as joints 1 to 7 and drives the wrong
# actuators; a plugin that maps by joint name must behave exactly like the normal model.
#   tools/check_mapping.sh          (stops any mujoco stack, starts one with the test scene, about 2 minutes, stops it again)
# Prints PASS/FAIL per check, exit code 1 if any failed. The generated model files are deleted at the end.
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
export FR3_PROJECT=asu-fr3-check-mapping ROS_DOMAIN_ID=93   # its own stack, never the default one (someone's sim may be running): ./fr3 down/up below only touch this one
FAIL=0
LOG=$(mktemp); exec > >(tee "$LOG") 2>&1     # FAIL lines printed by the python blocks count too
ok()  { echo "PASS  $1"; }
bad() { echo "FAIL  $1  ($2)"; FAIL=1; }
ROBOT=models/fr3_fric_gravcomp_maptest.xml; SCENE=models/scene_fric_gravcomp_maptest.xml
cleanup() { rm -f "$ROBOT" "$SCENE"; ./fr3 down mujoco >/dev/null 2>&1; }
trap cleanup EXIT

python3 - "$ROBOT" "$SCENE" <<'E'
import re, sys
robot, scene = sys.argv[1], sys.argv[2]
s = open("models/fr3_fric_gravcomp_v1.xml").read()
extra_bodies = ('<body name="maptest_box" pos="0.6 0.5 0.03"><freejoint name="maptest_free"/>'
                '<geom type="box" size="0.02 0.02 0.02" mass="0.1"/></body>'
                '<body name="maptest_slider" pos="0.6 -0.5 0.05"><joint name="maptest_slide" type="slide" axis="1 0 0" range="-0.01 0.01" damping="1"/>'
                '<geom type="box" size="0.02 0.02 0.02" mass="0.1"/></body>')
assert s.count("<worldbody>") == 1 and s.count("<actuator>") == 1
s = s.replace("<worldbody>", "<worldbody>" + extra_bodies, 1)
s = s.replace("<actuator>", '<actuator><motor name="maptest_motor" joint="maptest_slide" gear="1" ctrlrange="-1 1"/>', 1)
s = re.sub(r'<key name="home" qpos="([^"]*)"[^/]*/>', lambda m: f'<key name="home" qpos="0.6 0.5 0.03 1 0 0 0  0  {m.group(1)}"/>', s, 1)
open(robot, "w").write(s)
open(scene, "w").write(open("models/scene_fric_gravcomp_v1.xml").read().replace("fr3_fric_gravcomp_v1.xml", "fr3_fric_gravcomp_maptest.xml"))
E
# the model itself: the arm is not first (checked with MuJoCo in the image, no stack)
out=$(docker run --rm -v "$PWD/models:/m:ro" --entrypoint python3 "${ASU_FR3_IMAGE:-asu-fr3:0.1.0-dev}" -c "
import mujoco
m = mujoco.MjModel.from_xml_path('/m/scene_fric_gravcomp_maptest.xml')
j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, 'fr3_joint1')
print(m.nq, m.nv, m.nu, m.jnt_qposadr[j], m.jnt_dofadr[j], [int(m.actuator_trnid[a][0]) == j for a in range(m.nu)].index(True))" 2>&1)
read nq nv nu qadr dadr act <<<"$out"
if [ "$nq" = "15" ] && [ "$nv" = "14" ] && [ "$nu" = "8" ] && [ "$qadr" = "8" ] && [ "$dadr" = "7" ] && [ "$act" = "1" ]; then
  ok "test model: arm after a free box and a slider (nq 15, nv 14, nu 8; joint1 qpos 8, dof 7, actuator 1)"
else bad "test model" "$out"; exit 1; fi

./fr3 down mujoco >/dev/null 2>&1; sleep 3
(FR3_SCENE=scene_fric_gravcomp_maptest.xml ./fr3 up mujoco > /tmp/check_mapping_stack.log 2>&1 &)
for i in $(seq 1 40); do sleep 4; timeout 20 ./fr3 run sim 00 >/dev/null 2>&1 && break; done
joints() { ./fr3 run sim 00 2>&1 | python3 -c "
import re, sys
t = sys.stdin.read(); i = t.find('joints [rad]')
print(' '.join(re.findall(r'-?\d+\.?\d*(?:e-?\d+)?', t[t.find(':', i) + 1:t.find(']', t.find(':', i))])) if i >= 0 else '')"; }
HOME_Q="0.0 -0.7853 0.0 -2.3561 0.0 1.5708 0.7853"
near_home() { python3 - "$1" "$HOME_Q" "$2" <<'E'
import sys
q = [float(x) for x in sys.argv[1].split()]; h = [float(x) for x in sys.argv[2].split()]
print("yes" if len(q) == 7 and max(abs(a - b) for a, b in zip(q, h)) < float(sys.argv[3]) else "no", q)
E
}
a=$(joints); r=$(near_home "$a" 0.02)
[[ $r == yes* ]] && ok "after start the joints read the home pose (${r#yes })" || bad "joints after start" "$r"
sleep 5; b=$(joints); r=$(near_home "$b" 0.02)
[[ $r == yes* ]] && ok "5 s later still at home: the commands drive the arm's own actuators" || bad "joints 5 s later" "$r"
./fr3 run sim 08 --yes >/dev/null 2>&1; rc=$?; c=$(joints); r=$(near_home "$c" 0.0175)
[ $rc -eq 0 ] && [[ $r == yes* ]] && ok "08 homes within 1 deg" || bad "08 home" "rc=$rc $r"
./fr3 run sim 01 --duration 5 --lin-speed 0.05 --yes > /tmp/check_mapping_hold.txt 2>&1; rc=$?
p=$(./fr3 run sim 00 2>&1 | python3 -c "
import re, sys
t = sys.stdin.read(); i = t.find('TCP position')
print(' '.join(re.findall(r'-?\d+\.?\d*', t[t.find(':', i) + 1:t.find(']', t.find(':', i))])) if i >= 0 else '')")
python3 - "$p" "$rc" <<'E'
import sys
p = [float(x) for x in sys.argv[1].split()] if sys.argv[1].strip() else []
d = (sum((a - b) ** 2 for a, b in zip(p, (0.40, 0.0, 0.45))) ** 0.5) * 1000 if len(p) == 3 else None
print(f"PASS  01 hold at (0.40, 0, 0.45): TCP within {d:.1f} mm" if (sys.argv[2] == "0" and d is not None and d < 30) else f"FAIL  01 hold  (rc {sys.argv[2]}, TCP {p})")
E
sleep 1; grep -q "^FAIL" "$LOG" && FAIL=1
echo; [ $FAIL -eq 0 ] && echo "ALL PASS" || { echo "SOME CHECKS FAILED"; exit 1; }
