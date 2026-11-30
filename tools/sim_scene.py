#!/usr/bin/env python3
"""sim_scene.py -- make a MuJoCo play scene with objects to grasp by hand (model v8f by default, the sim default: arm + simulated Franka Hand).

Writes models/scene_play.xml and models/fr3_play.xml (a copy of the chosen model, fr3_fric_gravcomp_v8f.xml by default, whose start
pose also holds the objects: every free object adds 7 numbers to it, so the objects cannot simply be added to its scene). Both files are git-ignored; run
the tool again to change the scene. Then:
  FR3_SCENE=scene_play.xml ./fr3 up mujoco --rviz
and in another terminal, for example (peg at the default place):
  ./fr3 gripper mujoco open
  ./fr3 run sim 15 --xyz 0.45 0 0.42 --down --activate --yes
  ./fr3 run sim 15 --xyz 0.45 0 0.335 --down --yes
  ./fr3 gripper mujoco close --width 0.012 --force 20
  ./fr3 run sim 15 --xyz 0.45 0 0.435 --down --yes
RViz shows the table and the objects (topic /mujoco/object_markers); their poses are on /tf as base -> object/<name>.

  tools/sim_scene.py                          a table and the 12 mm peg (the default)
  tools/sim_scene.py --objects peg box24 box30   the peg and two boxes in a row along y (10 cm apart: 0, +0.1, -0.1, +0.2)
  tools/sim_scene.py --x 0.5 --table-top 0.25    table elsewhere / lower
  tools/sim_scene.py --friction 0.6             the objects' friction coefficient (the pads have 1; MuJoCo uses the larger of the two)
  tools/sim_scene.py --model v3                 another model with fingers (v8f is the default)

Objects (sizes in mm, square in x and y, so the hand can grasp them at any yaw):
  peg     cylinder 12 diameter, 60 tall, 50 g (the same peg as the gripper test)
  box24   24 x 24 x 30, 150 g
  box30   30 x 30 x 40, 500 g
  ball    sphere 40 diameter, 100 g
"""
import argparse
import os
import re
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
MODELS = os.path.join(ROOT, "models")
ROBOT_OUT, SCENE_OUT = "fr3_play.xml", "scene_play.xml"
SPACING = 0.10   # m between objects: the open hand spans about 10 cm across its fingers; at 6 cm it tipped the neighbour over

# Contact of the table and the objects: stiff (time constant 0.002 s = 2 physics steps, the shortest MuJoCo allows stably). With
# MuJoCo's default (0.02) a 50 g peg pressed by the arm sank 0.8 mm per newton into the table, tilted up to 50 deg, pried the fingers
# open and went through the 2 cm table at 35 N (2026-11-28); with 0.002 it stays on the table top up to the grip's limit (2 pads x
# friction 1 x 20 N = 40 N, where it slides in the hand, as it should).
CONTACT = 'solref="0.002 1" solimp="0.95 0.99 0.001"'
TABLE_HALF = 0.025   # m: a 5 cm slab under the table top (was 1 cm half: a hard push could tunnel through)

# name: (geom type, MuJoCo size (half sizes / radius, half height), height above the table of its centre, mass kg, inertia, rgba)
OBJECTS = {
    "peg":   ("cylinder", "0.006 0.03",          0.03,  0.05, "2e-5 2e-5 2e-6", "0.2 0.6 0.9 1"),
    "box24": ("box",      "0.012 0.012 0.015",   0.015, 0.15, "2e-5 2e-5 2e-5", "0.9 0.6 0.2 1"),
    "box30": ("box",      "0.015 0.015 0.02",    0.02,  0.5,  "1e-4 1e-4 1e-4", "0.8 0.2 0.2 1"),
    "ball":  ("sphere",   "0.02",                0.02,  0.1,  "2e-5 2e-5 2e-5", "0.3 0.8 0.3 1"),
}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--objects", nargs="+", default=["peg"], choices=sorted(OBJECTS))
    ap.add_argument("--x", type=float, default=0.45, help="table centre x in m (default 0.45)")
    ap.add_argument("--table-top", type=float, default=0.30, help="height of the table top in m (default 0.30)")
    ap.add_argument("--friction", type=float, default=1.0, help="the objects' sliding friction (default 1)")
    ap.add_argument("--model", default="v8f", help="the model with fingers to build on: v8f (default, the sim default), v5 or v3")
    a = ap.parse_args()
    global ROBOT_SRC, SCENE_SRC
    ROBOT_SRC, SCENE_SRC = f"fr3_fric_gravcomp_{a.model}.xml", f"scene_fric_gravcomp_{a.model}.xml"
    if not os.path.isfile(os.path.join(MODELS, ROBOT_SRC)) or "fr3_hand_motor" not in open(os.path.join(MODELS, ROBOT_SRC)).read():
        sys.exit(f"models/{ROBOT_SRC} is missing or has no simulated hand (fr3_hand_motor): use v8f, v5 or v3")
    if len(set(a.objects)) != len(a.objects):
        sys.exit("each object once (they are named after their kind)")
    if not 0.2 <= a.x <= 0.7 or not 0.05 <= a.table_top <= 0.5:
        sys.exit("keep the table in reach: --x 0.2 to 0.7, --table-top 0.05 to 0.5")

    robot = open(os.path.join(MODELS, ROBOT_SRC)).read()
    scene = open(os.path.join(MODELS, SCENE_SRC)).read()
    n = len(a.objects)
    ys = [0.0] + [SPACING * k * s for k in range(1, n) for s in (1, -1)][: n - 1]
    half_w = max(abs(y) for y in ys) + 0.05
    bodies, keys = [], []
    for name, y in zip(a.objects, ys):
        typ, size, h, mass, inertia, rgba = OBJECTS[name]
        z = a.table_top + h
        bodies.append(f'    <body name="{name}" pos="{a.x} {y:.3f} {z:.4f}"><freejoint name="{name}_free"/>'
                      f'<inertial pos="0 0 0" mass="{mass}" diaginertia="{inertia}"/>'
                      f'<geom type="{typ}" size="{size}" condim="4" friction="{a.friction} 0.02 0.0001" {CONTACT} rgba="{rgba}"/></body>')
        keys.append(f"{a.x} {y:.3f} {z:.4f} 1 0 0 0")
    table = (f'    <geom name="play_table" type="box" pos="{a.x} 0 {a.table_top - TABLE_HALF:.4f}" size="0.06 {half_w:.3f} {TABLE_HALF}" '
             f'{CONTACT} rgba="0.6 0.4 0.2 1"/>')

    # the robot is included first, so the objects' qpos come after the robot's in the start pose
    robot, k = re.subn(r'(<key name="home" qpos="[^"]*)"', lambda mm: mm.group(1) + "  " + "  ".join(keys) + '"', robot, count=1)
    if k != 1:
        sys.exit(f"no <key name=\"home\"> in {ROBOT_SRC}")
    robot = robot.replace('<mujoco model="', '<!-- generated by tools/sim_scene.py from ' + ROBOT_SRC + ': do not edit -->\n<mujoco model="', 1)
    if scene.count(ROBOT_SRC) != 1 or scene.count("<worldbody>") != 1:
        sys.exit(f"{SCENE_SRC} changed: expected one include of {ROBOT_SRC} and one <worldbody>")
    scene = scene.replace(ROBOT_SRC, ROBOT_OUT).replace("<worldbody>", "<worldbody>\n" + table + "\n" + "\n".join(bodies), 1)
    scene = scene.replace("<mujoco model=", f"<!-- generated by tools/sim_scene.py from {ROBOT_SRC}, options: {' '.join(sys.argv[1:]).replace('--', '') or 'defaults'} (do not edit) -->\n<mujoco model=", 1)
    open(os.path.join(MODELS, ROBOT_OUT), "w").write(robot)
    open(os.path.join(MODELS, SCENE_OUT), "w").write(scene)

    print(f"wrote models/{SCENE_OUT} and models/{ROBOT_OUT}: table top at z {a.table_top} m, x {a.x} m")
    for name, y in zip(a.objects, ys):
        typ, size, h, *_ = OBJECTS[name]
        print(f"  {name:6s} at ({a.x}, {y:.3f}), centre z {a.table_top + h:.3f} m")
    print(f"start:  FR3_SCENE={SCENE_OUT} ./fr3 up mujoco --rviz")


if __name__ == "__main__":
    main()
