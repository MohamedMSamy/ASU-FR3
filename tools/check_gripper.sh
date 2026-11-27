#!/usr/bin/env bash
# check_gripper.sh -- regression test of the simulated Franka Hand (plugin finger controller + mujoco_gripper node, model v5; GRIP_BASE=v3 for v3).
# Builds a scene with a 12 mm peg (50 g) standing on a small table, starts a mujoco stack with it, and drives the hand with the
# same commands as on the real arm (./fr3 gripper mujoco ...): open, close on nothing (must fail a 12 mm grasp), move to 40 mm,
# then lowers the hand around the peg, grasps it (20 N), lifts it 10 cm (the width must stay at the peg's), and releases it.
# The peg's height is read from /tf (base -> object/peg, published by the plugin): on the table, 10 cm up with the lift, down again.
#   tools/check_gripper.sh       (stops any mujoco stack, about 3 minutes, stops it again; the generated scene is deleted at the end)
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
export FR3_PROJECT=asu-fr3-check-gripper ROS_DOMAIN_ID=92   # its own stack, never the default one (someone's sim may be running): ./fr3 down/up below only touch this one
FAIL=0
LOG=$(mktemp); exec > >(tee "$LOG") 2>&1
ok()  { echo "PASS  $1"; }
bad() { echo "FAIL  $1  ($2)"; FAIL=1; }
SCENE=models/scene_fric_gravcomp_griptest.xml; ROBOT=models/fr3_fric_gravcomp_griptest.xml
STACK_LOG=/tmp/check_gripper_stack.log
cleanup() { rm -f "$SCENE" "$ROBOT"; ./fr3 down mujoco >/dev/null 2>&1; }
trap cleanup EXIT

# the v5 scene (GRIP_BASE=v3 for v3) plus a table (top at z = 0.30) and a free peg standing on it at (0.45, 0)
# (the robot is included first, so the peg's 7 qpos come last: the keyframe gets them appended)
python3 - "$SCENE" "$ROBOT" "${GRIP_BASE:-v5}" <<'P'
import re, sys
v = sys.argv[3]
r = open(f"models/fr3_fric_gravcomp_{v}.xml").read()
r, n = re.subn(r'(<key name="home" qpos="[^"]*)"', r'\1  0.45 0 0.33 1 0 0 0"', r, 1)
assert n == 1
open(sys.argv[2], "w").write(r)
s = open(f"models/scene_fric_gravcomp_{v}.xml").read().replace(f"fr3_fric_gravcomp_{v}.xml", "fr3_fric_gravcomp_griptest.xml")
assert s.count("<worldbody>") == 1
s = s.replace("<worldbody>", '<worldbody>\n    <geom name="griptable" type="box" pos="0.45 0 0.29" size="0.05 0.05 0.01" rgba="0.6 0.4 0.2 1"/>'
              '\n    <body name="peg" pos="0.45 0 0.33"><freejoint name="peg_free"/><inertial pos="0 0 0" mass="0.05" diaginertia="2e-5 2e-5 2e-6"/>'
              '<geom type="cylinder" size="0.006 0.03" condim="4" friction="1 0.02 0.0001" rgba="0.2 0.6 0.9 1"/></body>', 1)
open(sys.argv[1], "w").write(s)
P
./fr3 down mujoco >/dev/null 2>&1; sleep 3
(FR3_SCENE=scene_fric_gravcomp_griptest.xml ./fr3 up mujoco > "$STACK_LOG" 2>&1 &)
for i in $(seq 1 40); do sleep 4; timeout 20 ./fr3 run sim 00 >/dev/null 2>&1 && break; done
sleep 5

grep -q "hand: fingers simulated" "$STACK_LOG" && ok "plugin: fingers simulated" || bad "plugin: fingers simulated" "no 'hand: fingers simulated' line in the stack log"
g() { timeout 40 ./fr3 gripper mujoco "$@" 2>&1; }
width() { g status | sed -n 's/^hand width \([0-9.]*\) m.*/\1/p'; }
peg_z() { timeout 4 ./fr3 ros2 sim topic echo /tf 2>/dev/null | grep -m1 -A8 "child_frame_id: object/peg" | sed -n 's/^ *z: \(-\?[0-9.e-]*\)$/\1/p' | head -1; }
inrange() { python3 -c "import sys; w=float('${1:-nan}'); sys.exit(0 if $2 <= w <= $3 else 1)" 2>/dev/null; }

# 1. open (from the model's open position: "already open" or done), width about 80 mm
g open >/dev/null; w=$(width); inrange "$w" 0.078 0.0805 && ok "open: width $w m" || bad "open" "width '$w'"
# 2. close on nothing with a 12 mm grasp, inner tolerance 5 mm: libfranka reports a failure; the fingers end fully closed (about 0)
out=$(g close --width 0.012 --epsilon-inner 0.005 --epsilon-outer 0.005); w=$(width)
grep -q "FAILED" <<<"$out" && inrange "$w" 0 0.001 && ok "empty grasp fails, width $w m" || bad "empty grasp" "$(tail -1 <<<"$out"), width '$w'"
# 3. move to 40 mm (a move, no grasp), then open again
out=$(g move 0.04); w=$(width)
grep -q "^done" <<<"$out" && inrange "$w" 0.0393 0.0407 && ok "move to 40 mm: width $w m" || bad "move 40 mm" "$(tail -1 <<<"$out"), width '$w'"
g open >/dev/null

# 0. object pose: the peg stands on the table (centre 0.33 m)
grep -q "objects: 1 free body, poses on /tf" "$STACK_LOG" && ok "plugin: 1 free object published" || bad "plugin: objects" "$(grep -m1 'objects:' "$STACK_LOG" | sed 's/.*\] //')"
z0=$(peg_z); inrange "$z0" 0.327 0.333 && ok "peg on the table: z $z0 m" || bad "peg pose on the table" "z '$z0'"
# 4. grasp the peg: hand above it, lower around it, grasp 12 mm at 20 N (round peg on two pad columns: 11.3 to 12 mm)
./fr3 run sim 15 --xyz 0.45 0 0.42 --down --activate --yes >/dev/null 2>&1; sleep 2
./fr3 run sim 15 --xyz 0.45 0 0.335 --down --yes >/dev/null 2>&1; sleep 3
out=$(g close --width 0.012 --force 20 --epsilon-inner 0.005 --epsilon-outer 0.005); w=$(width)
grep -q "^done" <<<"$out" && inrange "$w" 0.011 0.0123 && ok "peg grasp succeeds, width $w m" || bad "peg grasp" "$(tail -1 <<<"$out"), width '$w'"
# 5. lift 10 cm and hold 5 s: a dropped peg would let the fingers close to 0
./fr3 run sim 15 --xyz 0.45 0 0.435 --down --yes >/dev/null 2>&1; sleep 5; w=$(width)
inrange "$w" 0.011 0.0123 && ok "peg held after the lift, width $w m" || bad "peg held after the lift" "width '$w'"
z1=$(peg_z); python3 -c "import sys; sys.exit(0 if abs(float('${z1:-nan}') - float('${z0:-nan}') - 0.10) < 0.006 else 1)" 2>/dev/null \
  && ok "peg pose rose with the lift: z $z1 m" || bad "peg pose after the lift (expected about z0 + 0.10)" "z '$z1', before '$z0'"
# 6. release
out=$(g open); w=$(width)
grep -q "^done" <<<"$out" && inrange "$w" 0.078 0.0805 && ok "release: width $w m" || bad "release" "$(tail -1 <<<"$out"), width '$w'"
sleep 2; z2=$(peg_z); inrange "$z2" 0.0 0.34 && ok "peg fell after the release: z $z2 m" || bad "peg pose after the release" "z '$z2'"
./fr3 run sim 08 --yes >/dev/null 2>&1

sleep 1; grep -q "^FAIL" "$LOG" && FAIL=1
echo; [ $FAIL -eq 0 ] && echo "ALL PASS" || { echo "SOME CHECKS FAILED"; exit 1; }
