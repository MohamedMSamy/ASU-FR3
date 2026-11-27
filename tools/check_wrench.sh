#!/usr/bin/env bash
# check_wrench.sh -- is the sim's external wrench right, forces AND moments? Three presses on FRICTIONLESS surfaces (condim 1: the contact
# pushes only along the surface normal, so the true force direction is known), spring 300 N/m:
#   A  only the LEFT fingertip pressed down on a small plate (yaw 0): a known moment r x F (r = fingertip centre - TCP)
#   B  both fingers pushed along +x into a wall (yaw 0)
#   C  one finger pushed along +y into a wall (yaw 45: a second hand orientation)
# Pass criteria (written before the first run, 2026-11-27):
#   P1 force along the push within 10 % of the spring force 300 x (target - TCP)     P2 force across the push < 10 % of it
#   P3 A: the force's line of action meets the plate top inside the left fingertip's footprint (+-1 mm); B, C: implied contact height
#      (moment / force) on the fingers, -1 to +4.5 cm from the TCP.  (A was first "moment within 15 % of r x F, r = the tip's centre"; the
#      first run failed it on the y moment because the tip landed tilted and touched along its +x edge: the line of action met the plate
#      0.2 mm from that edge. The criterion was changed after that run, 2026-11-27, to test where the force acts, not an assumed point.)
#   P4 J^T wrench = the reported joint torques within 2 % (J of the model's hand_tcp site at the measured joints)
#   P5 the TCP-frame (stiffness-frame) wrench = the base-frame wrench rotated by the measured TCP orientation, within 1 %
# Needs nothing running; starts and stops the sim with a generated v4 test scene. About 5 minutes. The raw snapshots stay in
# data/logs/check_wrench_<time>/; `tools/check_wrench.sh --analyse <that folder>` re-runs only the analysis.
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
export FR3_PROJECT=asu-fr3-check-wrench ROS_DOMAIN_ID=94   # its own stack, never the default one (someone's sim may be running): ./fr3 down/up below only touch this one
ANALYSE_ONLY=0; [ "$1" = "--analyse" ] && { ANALYSE_ONLY=1; shift; }
SCENE=models/scene_fric_gravcomp_wrenchtest.xml; OUT=${1:-data/logs/check_wrench_$(date +%Y%m%d_%H%M%S)}; mkdir -p "$OUT"
cleanup() { rm -f "$SCENE"; ./fr3 down mujoco >/dev/null 2>&1; }
trap cleanup EXIT
if [ $ANALYSE_ONLY = 0 ]; then
python3 - "$SCENE" <<'E'
import sys
s = open("models/scene_fric_gravcomp_v4.xml").read()
g = ('<geom name="plateA" type="box" condim="1" pos="0.404 -0.0476 0.39" size="0.012 0.012 0.01" rgba="0.8 0.3 0.3 1"/>'
     '<geom name="wallB" type="box" condim="1" pos="0.44 0 0.44" size="0.01 0.08 0.03" rgba="0.3 0.8 0.3 1"/>'
     '<geom name="wallC" type="box" condim="1" pos="0.36 0.215 0.44" size="0.06 0.01 0.03" rgba="0.3 0.3 0.8 1"/>')
assert s.count("<worldbody>") == 1
open(sys.argv[1], "w").write(s.replace("<worldbody>", "<worldbody>" + g, 1))
E
./fr3 down mujoco >/dev/null 2>&1; sleep 3
(FR3_SCENE=scene_fric_gravcomp_wrenchtest.xml ./fr3 up mujoco > /tmp/check_wrench_stack.log 2>&1 &)
for i in $(seq 1 40); do sleep 4; timeout 20 ./fr3 run sim 00 >/dev/null 2>&1 && break; done; sleep 5
E1() { timeout 10 ./fr3 ros2 sim topic echo --once "$1" 2>/dev/null | sed '/^---/q'; }
snap() {  # $1 name, $2-$4 the raw target
  sleep 4
  { echo "target: $2 $3 $4"; echo "== pose"; E1 /current_pose; echo "== base"; E1 /franka_robot_state_broadcaster/external_wrench_in_base_frame
    echo "== tcp"; E1 /franka_robot_state_broadcaster/external_wrench_in_stiffness_frame; echo "== tau"; E1 /franka_robot_state_broadcaster/external_joint_torques
    echo "== js"; E1 /franka/joint_states; } > "$OUT/$1.txt"
}
mv15() { ./fr3 run sim 15 --xyz "$@" --down --lin-speed 0.10 --yes >/dev/null 2>&1; }
./fr3 run sim 08 --yes >/dev/null 2>&1; ./fr3 setk sim 300 15 >/dev/null 2>&1
./fr3 run sim 15 --xyz 0.40 0 0.44 --down --activate --lin-speed 0.10 --yes >/dev/null 2>&1; sleep 2
mv15 0.40 0 0.37;                  snap A 0.40 0 0.37
mv15 0.40 0 0.44; sleep 2
mv15 0.46 0 0.44;                  snap B 0.46 0 0.44
mv15 0.40 0 0.44; sleep 2
mv15 0.393 0.144 0.44 --yaw 45; sleep 2
mv15 0.393 0.20 0.44 --yaw 45;     snap C 0.393 0.20 0.44
mv15 0.393 0.144 0.44 --yaw 45
./fr3 down mujoco >/dev/null 2>&1
fi
docker run -i --rm -v "$PWD/models:/m:ro" -v "$PWD/$OUT:/o:ro" --entrypoint python3 "${ASU_FR3_IMAGE:-asu-fr3:0.1.0-dev}" - <<'E'
import re, numpy as np, mujoco
from scipy.spatial.transform import Rotation
m = mujoco.MjModel.from_xml_path("/m/scene_fric_gravcomp_v4.xml"); d = mujoco.MjData(m)
JN = [f"fr3_joint{i}" for i in range(1, 8)]; site = m.site("hand_tcp").id
TIP = np.array([0.0, 0.0476, 0.0095])     # left fingertip box centre - TCP, in the TCP frame (finger body + tip geom, minus the TCP site)
def nums(block): return [float(x) for x in re.findall(r"-?\d+(?:\.\d+)?(?:e[-+]?\d+)?", block)]
def sect(t, name): return t.split(f"== {name}\n", 1)[1].split("\n== ", 1)[0]
def field(block, key):  # the numbers after "key:" (a YAML sub-block)
    return nums(block.split(key + ":", 1)[1])
bad = 0
def res(ok, what):
    global bad; bad += 0 if ok else 1; print(("  PASS " if ok else "  FAIL ") + what)
AX = {"A": 2, "B": 0, "C": 1}
for name in "ABC":
    t = open(f"/o/{name}.txt").read()
    tgt = np.array(nums(t.splitlines()[0])); ps = sect(t, "pose")
    p = np.array(field(ps, "position")[:3]); q4 = field(ps, "orientation")[:4]; R = Rotation.from_quat(q4).as_matrix()
    wb = sect(t, "base"); Fb = np.array(field(wb, "force")[:3]); Mb = np.array(field(wb, "torque")[:3])
    wt = sect(t, "tcp"); Ft = np.array(field(wt, "force")[:3]); Mt = np.array(field(wt, "torque")[:3])
    tau = np.array(field(sect(t, "tau"), "effort")[:7])
    js = sect(t, "js"); names = re.findall(r"- (fr3_joint\d)", js.split("position:")[0]); pos = field(js, "position")
    qm = np.array([pos[names.index(n)] for n in JN])
    spring = 300.0 * (tgt - p); ax = AX[name]; S = abs(spring[ax])
    print(f"{name}: TCP {np.round(p, 4)}  spring {np.round(spring, 2)} N\n   F base {np.round(Fb, 3)}  M base {np.round(Mb, 4)}\n   F tcp  {np.round(Ft, 3)}  M tcp  {np.round(Mt, 4)}\n   tau {np.round(tau, 3)}")
    res(abs(abs(Fb[ax]) - S) <= 0.10 * S and np.sign(Fb[ax]) == -np.sign(spring[ax]) and S > 3, f"P1 force along the push {Fb[ax]:+.2f} N against the spring {spring[ax]:+.2f} N (10 %)")
    off = [abs(Fb[i]) for i in range(3) if i != ax]
    res(max(off) < 0.10 * S, f"P2 force across the push {max(off):.2f} N < {0.10 * S:.2f} N")
    if name == "A":
        r = R @ TIP; Mx = np.cross(r, Fb)              # for the record: r x F with the force at the tip's centre
        r0 = np.cross(Fb, Mb) / np.dot(Fb, Fb); u = Fb / np.linalg.norm(Fb)
        hit = p + r0 + u * ((0.40 - (p[2] + r0[2])) / u[2])          # the line of action at the plate top (z 0.40)
        c = p + r; hx, hy = 0.00875 + 0.001, 0.0076 + 0.001          # tip centre and its half footprint (+1 mm)
        res(abs(hit[0] - c[0]) <= hx and abs(hit[1] - c[1]) <= hy,
            f"P3 force acts at {np.round(hit[:2], 4)} on the plate, tip footprint {np.round(c[:2], 4)} +- ({hx * 1000:.1f}, {hy * 1000:.1f}) mm"
            f"  (moment {np.round(Mb, 3)}, r x F at the tip centre {np.round(Mx, 3)})")
    else:
        # F along one axis: the moment's parts across it give the contact point's offset from the TCP; its height is z
        r_ = np.cross(Fb, Mb) / np.dot(Fb, Fb)       # the point on the force's line of action closest to the TCP, minus the TCP
        h = float(np.dot(r_, R[:, 2])) * -1.0        # height above the TCP along -z of the TCP frame (the hand points down)
        res(-0.010 <= h <= 0.045, f"P3 implied contact {np.round(r_ * 1000, 1)} mm from the TCP, height {h * 1000:+.1f} mm (-10 to +45)")
    for i, n in enumerate(JN): d.qpos[m.joint(n).qposadr[0]] = qm[i]
    mujoco.mj_forward(m, d); jp = np.zeros((3, m.nv)); jr = np.zeros((3, m.nv)); mujoco.mj_jacSite(m, d, jp, jr, site)
    J = np.vstack([jp, jr])[:, [m.joint(n).dofadr[0] for n in JN]]
    tj = J.T @ np.concatenate([Fb, Mb])
    res(np.linalg.norm(tj - tau) <= 0.02 * np.linalg.norm(tau) + 1e-3, f"P4 J^T wrench vs joint torques: residual {np.linalg.norm(tj - tau):.4f} of {np.linalg.norm(tau):.3f} N m")
    ef = np.linalg.norm(R.T @ Fb - Ft); em = np.linalg.norm(R.T @ Mb - Mt)
    res(ef <= 0.01 * np.linalg.norm(Fb) + 1e-3 and em <= 0.01 * np.linalg.norm(Mb) + 1e-3, f"P5 TCP frame = R^T base frame: force off by {ef:.4f} N, moment by {em:.5f} N m")
print(f"== {bad} failed" if bad else "== ALL PASS")
E
