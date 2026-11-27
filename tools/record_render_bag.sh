#!/usr/bin/env bash
# record_render_bag.sh -- a ROS 2 bag of everything a renderer (Isaac Sim, for the VLA team) needs, recorded from the play scene while
# the arm picks up the peg and puts it back. The VLA team can build and test their Isaac side from it without our stack.
#   tools/record_render_bag.sh                    -> data/bags/play_pick_<time>/ (mcap) and a printed summary (topics, counts, rates)
# Topics: /robot_description, /franka/joint_states (arm, 1 kHz), /franka_gripper/joint_states (fingers, 100 Hz), /tf (object poses,
# 100 Hz; also the arm's links), /tf_static, /mujoco/object_markers (the shapes, 30 Hz), /current_pose (TCP, 250 Hz).
# Interface description: docs/RENDER_INTERFACE.md. Starts and stops its own play-scene stack. About 3 minutes.
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
export FR3_PROJECT=asu-fr3-record-render-bag ROS_DOMAIN_ID=96   # its own stack, never the default one (someone's sim may be running): ./fr3 down/up below only touch this one
NAME=play_pick_$(date +%Y%m%d_%H%M%S); mkdir -p data/bags
TOPICS="/robot_description /franka/joint_states /franka_gripper/joint_states /tf /tf_static /mujoco/object_markers /current_pose"
python3 tools/sim_scene.py --objects peg box24 box30 ball >/dev/null || exit 1
./fr3 down mujoco >/dev/null 2>&1; sleep 3
(FR3_SCENE=scene_play.xml ./fr3 up mujoco > /tmp/record_render_stack.log 2>&1 &)
for i in $(seq 1 40); do sleep 4; timeout 20 ./fr3 run sim 00 >/dev/null 2>&1 && break; done; sleep 5
go() { ./fr3 run sim 15 --xyz "$@" --down --yes >/dev/null 2>&1; }
./fr3 gripper mujoco open >/dev/null 2>&1
./fr3 run sim 15 --xyz 0.45 0 0.42 --down --activate --yes >/dev/null 2>&1   # above the peg, before the recording starts
./fr3 exec sim bash -c "timeout -s INT 60 ros2 bag record -s mcap -o /home/ros/data/bags/$NAME $TOPICS > /tmp/bag.log 2>&1" &
BAG=$!; sleep 4
go 0.45 0 0.335                                        # down to the peg
./fr3 gripper mujoco close --width 0.012 --force 20 >/dev/null 2>&1
go 0.45 0 0.435; sleep 2                               # lift it 10 cm
go 0.45 0 0.337                                        # put it back
./fr3 gripper mujoco open >/dev/null 2>&1
go 0.45 0 0.42
wait $BAG
./fr3 down mujoco >/dev/null 2>&1
echo "bag: data/bags/$NAME"
docker run --rm -v "$PWD/data/bags:/b:ro" --entrypoint bash "${ASU_FR3_IMAGE:-asu-fr3:0.1.0-dev}" -c "source /opt/ros/*/setup.bash; ros2 bag info /b/$NAME" 2>/dev/null \
  | grep -vE "multicast" | sed -n '/Duration/,$p'
du -sh "data/bags/$NAME" | cut -f1 | sed 's/^/size: /'
