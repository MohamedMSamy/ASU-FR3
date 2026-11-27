#!/usr/bin/env bash
# check_render_topics.sh -- can a renderer (Isaac Sim, for the VLA team) rebuild and follow the sim from the topics alone?
# Starts the play scene (v5 with a table, peg, box24, box30, ball) on its own stack. Pass criteria (written before the first run, 2026-11-27):
#   R1 rates: /franka/joint_states >= 900 Hz, /franka_gripper/joint_states >= 90 Hz, every object frame on /tf >= 90 Hz,
#      /mujoco/object_markers >= 25 Hz; /robot_description present (the URDF, with fr3_link7 and the hand)
#   R2 the markers alone rebuild the scene: one marker per shape of the scene file (table and objects), type, size and colour equal to
#      the model's, each in its object's /tf frame (or base for the table) at the geom's offset in that body (1e-6)
#   R3 object poses: every object's /tf pose within 3 mm of the scene file's start pose (they settle on the table)
#   R4 finger states: 2 x /franka_gripper/joint_states position = /mujoco_hand/state width within 1 mm, after a close to 40 mm
# About 3 minutes.
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
export FR3_PROJECT=asu-fr3-check-render-topics ROS_DOMAIN_ID=95   # its own stack, never the default one (someone's sim may be running): ./fr3 down/up below only touch this one
OUT=$(mktemp -d); trap 'rm -rf "$OUT"; ./fr3 down mujoco >/dev/null 2>&1' EXIT
R() { ./fr3 ros2 sim "$@" 2>/dev/null; }
python3 tools/sim_scene.py --objects peg box24 box30 ball >/dev/null || exit 1
cp models/scene_play.xml models/fr3_play.xml "$OUT/"
./fr3 down mujoco >/dev/null 2>&1; sleep 3
(FR3_SCENE=scene_play.xml ./fr3 up mujoco > /tmp/check_render_stack.log 2>&1 &)
for i in $(seq 1 40); do sleep 4; timeout 20 ./fr3 run sim 00 >/dev/null 2>&1 && break; done; sleep 5
hz() { timeout 8 ./fr3 ros2 sim topic hz "$1" 2>/dev/null | grep -m1 "average rate" | awk '{print $3}'; }
for t in /franka/joint_states /franka_gripper/joint_states /mujoco/object_markers; do echo "$t $(hz $t)"; done > "$OUT/rates.txt"
# object frames on /tf: a 4 s bag, counted per child frame (`ros2 topic echo` itself cannot keep up and showed 49 Hz for 100)
TFB=data/bags/.check_tf_$$; mkdir -p data/bags
./fr3 exec sim bash -c "timeout -s INT 4 ros2 bag record -s mcap -o /home/ros/data/bags/.check_tf_$$ /tf >/dev/null 2>&1"
docker run --rm -v "$PWD/data/bags:/b:ro" --entrypoint bash "${ASU_FR3_IMAGE:-asu-fr3:0.1.0-dev}" -c "source /opt/ros/*/setup.bash; python3 -c \"
import rosbag2_py, collections
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri='/b/.check_tf_$$', storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
c = collections.Counter(); ts = []
while r.has_next():
    _, data, t = r.read_next(); ts.append(t)
    for tr in deserialize_message(data, TFMessage).transforms: c[tr.child_frame_id] += 1
dur = (ts[-1] - ts[0]) / 1e9
[print(f'{v / dur:.1f} {k}') for k, v in c.items() if k.startswith('object/')]
\"" 2>/dev/null > "$OUT/tf_rates.txt"
rm -rf "$TFB"
R topic echo --once /robot_description --full-length > "$OUT/urdf.txt"
R topic echo --once /mujoco/object_markers > "$OUT/markers.txt"
for f in peg box24 box30 ball; do echo "== object/$f"; timeout 8 ./fr3 ros2 sim run tf2_ros tf2_echo base object/$f 2>/dev/null | grep -m2 -E "Translation|Quaternion"; done > "$OUT/tf_poses.txt"
./fr3 gripper mujoco move 0.04 >/dev/null 2>&1; sleep 1
R topic echo --once /franka_gripper/joint_states > "$OUT/fingers.txt"
R topic echo --once /mujoco_hand/state > "$OUT/hand.txt"
./fr3 down mujoco >/dev/null 2>&1
docker run -i --rm -v "$OUT:/o:ro" -v "$PWD/models:/m:ro" --entrypoint python3 "${ASU_FR3_IMAGE:-asu-fr3:0.1.0-dev}" - <<'E'
import re, yaml, numpy as np, mujoco, shutil, os
bad = 0
def res(ok, what):
    global bad; bad += 0 if ok else 1; print(("  PASS " if ok else "  FAIL ") + what)
def num(s):
    try: return float(s)
    except (TypeError, ValueError): return 0.0
rates = dict(l.split() if len(l.split()) == 2 else (l.split()[0], "0") for l in open("/o/rates.txt") if l.strip())
need = {"/franka/joint_states": 900, "/franka_gripper/joint_states": 90, "/mujoco/object_markers": 25}
print("R1 rates")
for t, lo in need.items():
    res(num(rates.get(t)) >= lo, f"{t} {num(rates.get(t)):.0f} Hz (>= {lo})")
tfr = {l.split()[1]: float(l.split()[0]) for l in open("/o/tf_rates.txt") if len(l.split()) == 2}
for f in ("object/peg", "object/box24", "object/box30", "object/ball"):
    res(tfr.get(f, 0) >= 90, f"/tf {f} {tfr.get(f, 0):.0f} Hz (>= 90)")
u = open("/o/urdf.txt").read()
res("fr3_link7" in u and "fr3_hand" in u, f"/robot_description: URDF with fr3_link7 and the hand ({len(u)} characters)")

print("R2 the markers rebuild the scene")
shutil.copy("/o/scene_play.xml", "/tmp/scene_play.xml"); shutil.copy("/o/fr3_play.xml", "/tmp/fr3_play.xml")
os.symlink("/m/assets", "/tmp/assets")
m = mujoco.MjModel.from_xml_path("/tmp/scene_play.xml")
free = {b for b in range(1, m.nbody) if m.body_jntnum[b] >= 1 and m.jnt_type[m.body_jntadr[b]] == mujoco.mjtJoint.mjJNT_FREE}
shapes = {mujoco.mjtGeom.mjGEOM_BOX: 1, mujoco.mjtGeom.mjGEOM_SPHERE: 2, mujoco.mjtGeom.mjGEOM_CYLINDER: 3, mujoco.mjtGeom.mjGEOM_CAPSULE: 3}
want = {g for g in range(m.ngeom) if m.geom_type[g] in shapes and (m.geom_bodyid[g] == 0 or m.geom_bodyid[g] in free)}
mk = yaml.safe_load(open("/o/markers.txt").read().split("\n---")[0])["markers"]
got = {k["id"]: k for k in mk}
res(set(got) == want, f"{len(got)} markers for {len(want)} shapes in the scene file (table and objects)")
for g in sorted(want & set(got)):
    k = got[g]; b = m.geom_bodyid[g]; sz = m.geom_size[g]; t = m.geom_type[g]
    frame = "base" if b == 0 else "object/" + mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b)
    scale = {1: 2 * sz[:3], 2: [2 * sz[0]] * 3, 3: [2 * sz[0], 2 * sz[0], 2 * sz[1]]}[shapes[t]]
    p, q = k["pose"]["position"], k["pose"]["orientation"]
    pose = np.array([p["x"], p["y"], p["z"], q["w"], q["x"], q["y"], q["z"]])
    ok = (k["type"] == shapes[t] and k["header"]["frame_id"] == frame
          and np.allclose([k["scale"]["x"], k["scale"]["y"], k["scale"]["z"]], scale, atol=1e-6)
          and np.allclose(pose, np.r_[m.geom_pos[g], m.geom_quat[g]], atol=1e-6)
          and np.allclose([k["color"]["r"], k["color"]["g"], k["color"]["b"]], m.geom_rgba[g][:3], atol=1e-3))
    res(ok, f"geom {g} '{k.get('text', '')}' in {k['header']['frame_id']}: type {k['type']}, size {np.round(scale, 4).tolist()}")

print("R3 object poses against the scene file")
d = mujoco.MjData(m); mujoco.mj_resetDataKeyframe(m, d, 0); mujoco.mj_forward(m, d)
blocks = open("/o/tf_poses.txt").read().split("== ")[1:]
for blk in blocks:
    name = blk.split()[0]; v = [float(x) for x in re.findall(r"-?\d+\.\d+", blk.split("Translation", 1)[1].split("\n")[0])] if "Translation" in blk else []
    b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, name.split("/")[1])
    err = np.linalg.norm(np.array(v) - d.xpos[b]) * 1000 if len(v) == 3 else 1e9
    res(err <= 3.0, f"{name} at {np.round(v, 4).tolist()}, {err:.1f} mm from the start pose")

print("R4 finger states")
fj = yaml.safe_load(open("/o/fingers.txt").read().split("\n---")[0]); hs = yaml.safe_load(open("/o/hand.txt").read().split("\n---")[0])
w2 = 2 * fj["position"][0]; w = hs["data"][0]
res(abs(w2 - w) <= 0.001 and abs(w - 0.04) <= 0.002, f"2 x finger joint {w2:.4f} m, hand width {w:.4f} m (after a move to 0.040)")
print(f"== {bad} failed" if bad else "== ALL PASS")
E
