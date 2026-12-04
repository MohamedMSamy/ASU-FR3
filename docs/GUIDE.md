# ASU-FR3: guide

A Franka FR3 with the CRISP Cartesian impedance controllers, in one Docker image. You start it, you send targets, you stop it.

Contents: 1 build, 2 `./fr3` commands, 3 the numbered scripts (00 to 20), 4 the other tools (safety gate, monitor, VR, play scene), 5 settings you can change, 6 defaults (scene, controllers, gains, models, limits), 7 how to change a default, 8 recording a terminal session, 9 where things end up, 10 if something goes wrong, 11 sharing the topics with another computer.

## 1. Build it (once, about an hour the first time)

You need Docker with the compose plugin. From this folder:

```bash
./fr3 build
```

That is `docker build --target final -t asu-fr3:0.1.0-dev .` (the `Dockerfile` in this folder). `compose.yaml` starts the image: `./fr3` calls `docker compose` for you, so you never type it yourself. To use another image name or tag: `ASU_FR3_IMAGE=name:tag ./fr3 build` and the same variable on every later command (or put it in `.env`, see section 5).

If someone gave you the image as a file instead of the folder: `docker load < asu-fr3-0.1.0-dev.tar`, then skip the build.

## 2. Every `./fr3` command

Notation: `[mode]` is optional and is one of `sim` (the simulated arm in MuJoCo, same as `mujoco`), `isaac` or `real`. Leave it out and you get `sim`, except where noted. `./fr3 --help` prints the list.

| Command                                                                | What it does                                                                                                                                                                                                                  |
| ---------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `./fr3 build`                                                          | builds the image from the `Dockerfile`                                                                                                                                                                                        |
| `./fr3 up sim`                                                         | starts the simulated arm. It keeps running in this terminal (Ctrl+C stops it): use a second terminal for everything else                                                                                                      |
| `./fr3 up sim --rviz`                                                  | the same with an RViz window                                                                                                                                                                                                  |
| `./fr3 up real`                                                        | the real arm. Prints a safety checklist and waits for you to type `go`. Needs the robot's IP (section 5). Never start it without the user stop in your hand                                                                   |
| `./fr3 up real --rviz`                                                 | the real arm with RViz                                                                                                                                                                                                        |
| `./fr3 up isaac`                                                       | the controllers only, for Isaac Sim (Isaac exchanges joint states and efforts over ROS topics)                                                                                                                                |
| `./fr3 up isaac --standin`                                             | the same plus a MuJoCo stand-in that plays the part of Isaac Sim                                                                                                                                                              |
| `./fr3 down [mode]`                                                    | stops and removes the stack of that mode                                                                                                                                                                                      |
| `./fr3 logs [mode]`                                                    | follows the stack's output (Ctrl+C to leave)                                                                                                                                                                                  |
| `./fr3 shell [mode]`                                                   | opens a shell inside the running container with ROS ready                                                                                                                                                                     |
| `./fr3 run [mode] <number or name> [arguments]`                        | runs a script from `scripts/` (or `tools/`) inside the running stack: section 3. `./fr3 run 01` runs `01_hold_test.py` in the sim. `./fr3 run real 01` runs it on the real arm (asks for confirmation unless you add `--yes`) |
| `./fr3 run fake <number or name> [arguments]`                          | rehearsal: runs the script against a fake robot, no stack, no ROS. Good for `--help` and `--dry-run`                                                                                                                          |
| `./fr3 monitor [mode] [--once]`                                        | live dashboard in a second terminal: the safety gate, forces, joint torques, errors, who publishes the targets. `--once` prints one frame as text and exits |
| `./fr3 setk [mode] <k_pos> <k_rot>`                                    | changes the Cartesian stiffness live, for example `./fr3 setk 300 15` (k_pos in N/m, k_rot in N m/rad). Refuses more than the ceiling in `config/lab_config.py` (900 and 60; VR 30). Lost when the stack restarts |
| `./fr3 gate [mode] [status\|reset]`                                    | the safety gate (section 4): its state and counters, or clear a trip                                                                                                                                                         |
| `./fr3 gripper [mode] [open\|close\|toggle\|move W\|status] [options]` | Franka Hand. No argument = toggle. The default mode is **real**; in the sim the default model (v8f) has the hand (section 6). Options: section 3, script 16 |
| `./fr3 vr [mode] [--pos S] [--rot S] [--ip IP] [--port P] [--unclamped]` | Quest 2 teleop, section 4                                                                                                                                                                                                     |
| `./fr3 scale [mode] --pos S --rot S`                                   | changes the VR scales while `./fr3 vr` runs                                                                                                                                                                                   |
| `./fr3 rec [mode] NAME SECONDS [--period S] [--mean]` | records the controller's 1 kHz stream (joint positions, speeds and torques, the pose and its error, missed cycles) to `data/logs/NAME_<mode>_<time>_intro.csv`. It writes while recording, so SECONDS can be as long as the session; Ctrl+C stops it and keeps everything. `--period S` writes one row every S seconds instead of every millisecond; `--mean` (with `--period`) makes each row the mean of its window and adds the heating columns `tau_rmsN`, `tau_cmd_rmsN`, `dq_absmeanN`. Columns come in a fixed order: `t`, then `qN, dqN, tau_measN` for each joint, then `thetaN` (motor-side encoder) and `tau_J_dN` (Franka's desired torque, no gravity) for each joint (from the robot state: each row carries the newest message, so values repeat between updates; the sim does not fill them), then `x,y,z`, the target `des_*`, the error `ex..`, and `roll,pitch,yaw` (degrees, relative to the hand pointing straight down), then the rest, including the target after the safety gate (`safe_pos_*`, `safe_quat_*`) and its state (`gate_state` 0 PASS, 1 LIMITING, 2 HOLD, 3 TRIPPED; `gate_trips`, `gate_clips`, `gate_lead_mm`), and the external wrench on the hand (`extK_fx_N` … `extK_mz_Nm` in the stiffness frame, `extO_*` in the base frame: Franka's estimate on the real arm, MuJoCo's contact forces in the sim) and the 7 external joint torques `extT1` … `extT7`. When a script switches the active controller during a recording (08, 08.1, 15 `--activate`, 19 ...), the controller-manager's column set changes; the recording then continues in `<name>_<mode>_<time>_intro_part2.csv`, `_part3.csv`, ... with `t` counting on from the start (before 2026-12-03 the rest of the recording was silently dropped) |
| `./fr3 cmp NAME [--tag T] [--steps]`                                   | compares the latest sim log and the latest real log named NAME (offline). `--tag` limits it to one phase, `--steps` is for the dead-band `_steps.csv` files. The plot goes to `data/logs/cmp/NAME.png`                        |
| `./fr3 cmp-all`                                                        | the same for the whole standard set of tests (`GAINS=k600_20 ./fr3 cmp-all` for another gain tag)                                                                                                                             |
| `./fr3 ctl [mode] [verb ...]`                                          | `ros2 control` inside the container: no verb lists the controllers; `./fr3 ctl switch_controllers --deactivate A --activate B` switches                                                                                       |
| `./fr3 ros2 [mode] <arguments>`                                        | any `ros2` command inside the container, for example `./fr3 ros2 topic info /target_pose -v`                                                                                                                                  |
| `./fr3 exec [mode] <command ...>`                                      | any command inside the container, for example `./fr3 exec bash -c 'ros2 node list'`                                                                                                                                           |
| `./fr3 urdf [--keep-ros2-control]`                                     | exports a plain URDF with meshes to `data/urdf/` (for Isaac Sim, MoveIt and so on)                                                                                                                                            |
| `./fr3 bundle`                                                         | packs the image, `compose.yaml` and `fr3` into `dist/` to copy to another machine                                                                                                                                             |

Only one stack of each mode runs at a time. The running stack has its own ROS domain (100 for sim and isaac, 101 for real), so a sim and a real stack do not see each other.

## 3. The numbered scripts

`./fr3 run [mode] <number> [arguments]`. The number is the two digits at the start of the file name (`1` works as `01`; `08.1` is its own script). You can also type the whole name (`01_hold_test.py`). Everything after the number goes to the script. `./fr3 run 01 --help` prints the script's own help.

**Arguments every script shares.** Where a script has them, they are repeated in its table below, so you never have to look back here:

| Argument | Default | Meaning |
|---|---|---|
| `--log NAME` | none (no log) | save the run to `data/logs/NAME_<mode>_<time>.csv` (100 Hz) plus a `.json` next to it with the controller settings. The CSV has the same readable columns as `./fr3 rec` (`qN`, `dqN`, `tau_measN`, `tau_cmdN`, `cmd_limitedN`, `cycles_/missed_<controller>`, `stamp`) plus pose, target and error columns (and the `vr_*` columns when a headset is connected) |
| `--lin-speed V` | 0.05 m/s | speed of the target when it moves (m/s); refused above 0.10 |
| `--ang-speed W` | 0.25 rad/s | rotation speed of the target (rad/s) |
| `--yes` | off | skip the "are you sure" question on the real arm |
| `--no-switch` | off | do not change controllers: use whichever one is active now |

`--no-switch` exists only on the scripts that switch to the Cartesian controller by themselves (01, 02, 03, 04, 09, 10). Scripts 00, 06, 11, 12, 14 and 16 take none of these (they do not move the arm, or they are offline).

Units everywhere: metres, radians for joints, degrees where the argument name says so, positions in the robot's base frame (x forward, y left, z up). The limits are the same in sim and real: the scripts refuse a target outside the workspace (`WORKSPACE` in `config/lab_config.py`, section 6) or a speed above the cap, and every target also passes the safety gate (section 4). Every point of a path is checked before anything moves (the workspace is not a box: a straight line between two allowed points can cut inside the inner radius), so a script refuses a bad path at the start, never halfway; a path may start up to 15 mm outside (an arm resting just past an edge) if it moves inward. While the gate is TRIPPED, or not running, the scripts refuse to start (`08` excepted, to bring the arm back), and a script that is running when the gate trips stops at once with `[lab] STOPPED: the safety gate TRIPPED ...` (exit code 3): its run is not valid. After killing a script (`kill -9`), its publisher can linger for a moment and trip the gate as a second publisher: reset.

Overview:

| Number | Name | One line |
|---|---|---|
| 00 | `00_status.py` | Status check |
| 01 | `01_hold_test.py` | Hold a pose |
| 02 | `02_waypoints.py` | Waypoints from a file |
| 03 | `03_geometry.py` | Trace a shape |
| 04 | `04_deadband_cartesian.py` | Dead-band test, Cartesian |
| 05 | `05_deadband_joint.py` | Dead-band test, one joint |
| 06 | `06_compare_logs.py` | Compare two logs |
| 07 | `07_record_waypoints.py` | Teach waypoints by hand |
| 08 | `08_home.py` | Go home (joint trajectory) |
| 08.1 | `08.1_home.py` | Go home (joint impedance) |
| 09 | `09_rviz_goal.py` | Drag the hand in RViz |
| 10 | `10_template.py` | Template for your own script |
| 11 | `11_axis_errors.py` | Per-axis errors of a log |
| 12 | `12_sweep_figure.py` | Stiffness-sweep figures |
| 13 | `13_sine_sweep.py` | Sine sweep of one joint |
| 14 | `14_sweep_fit.py` | Fit a sine sweep |
| 15 | `15_set_target.py` | Set the target by hand |
| 16 | `16_gripper.py` | Franka Hand |
| 17 | `17_sweep_timefit.py` | Time-domain fit of one joint (inertia, damping, friction, delay) |
| 18 | `18_sim_vs_real.py` | Sim against real: a pass/fail table per test |
| 19 | `19_heat_cycle.py` | Digital twin tests: static holds (M1), constant-speed joint sweeps (M2, M3), the joint loop (M4, twin_low/med/high with pit-stops for IR temperatures) |
| 20 | `20_joint_ramp.py` | Friction against speed of one joint (constant-speed ramps, both ways) |

### 00: Status check (`00_status.py`)

Read only: nothing moves. Prints which controllers exist and which is active, where the hand is and how far it is from pointing straight down, the joint positions and efforts, and the main controller settings. Run it first, in the sim and on the real arm.

Commands:

```bash
./fr3 run 00
./fr3 run real 00
```

Arguments: none.

### 01: Hold a pose (`01_hold_test.py`)

Moves to a pose, holds it for N seconds and prints the error once per second, then the final error and how fast it is still drifting. The basic "is the controller good" test.

Commands:

```bash
./fr3 run 01
./fr3 run 01 --duration 10 --pos 0.45 0.2 0.45 --log hold
./fr3 run real 01 --duration 20 --lin-speed 0.05 --ang-speed 0.25
```

| Argument | Default | Meaning |
|---|---|---|
| `--pos X Y Z` | 0.40 0 0.45 | where to hold (metres, robot base frame) |
| `--yaw-deg D` | 0 | turn the hand about the vertical axis by D degrees |
| `--duration S` | 20 | seconds to hold and watch |
| `--log NAME` | none (no log) | save the run to `data/logs/NAME_<mode>_<time>.csv` (100 Hz) and the controller settings to a `.json` beside it |
| `--lin-speed V` | 0.05 m/s | speed of the target when it moves (m/s); refused above 0.10 |
| `--ang-speed W` | 0.25 rad/s | rotation speed of the target (rad/s) |
| `--yes` | off | skip the "are you sure" question on the real arm |
| `--no-switch` | off | do not change controllers: use whichever one is active now |

### 02: Waypoints from a file (`02_waypoints.py`)

Visits the points of a CSV file one after the other, hand pointing down. Every point is checked against the workspace before anything moves. One point per line: `x, y, z, [yaw_deg], [settle_seconds]` (`#` starts a comment). A relative file name is looked up in `data/` first, then in `examples/`.

Commands:

```bash
./fr3 run 02 --dry-run
./fr3 run 02 --file waypoints_example.csv --log wp
./fr3 run real 02 --file my_points.csv --lin-speed 0.03
```

| Argument | Default | Meaning |
|---|---|---|
| `--file FILE` | waypoints_example.csv | the CSV with the points |
| `--repeat N` | 1 | run the whole list N times |
| `--no-return` | off | do not go back to the first point at the end |
| `--dry-run` | off | only check the file and print the plan; no robot, no ROS |
| `--log NAME` | none (no log) | save the run to `data/logs/NAME_<mode>_<time>.csv` (100 Hz) and the controller settings to a `.json` beside it |
| `--lin-speed V` | 0.05 m/s | speed of the target when it moves (m/s); refused above 0.10 |
| `--ang-speed W` | 0.25 rad/s | rotation speed of the target (rad/s) |
| `--yes` | off | skip the "are you sure" question on the real arm |
| `--no-switch` | off | do not change controllers: use whichever one is active now |

### 03: Trace a shape (`03_geometry.py`)

Moves the hand along a shape at constant speed (it speeds up, cruises and brakes smoothly). At the end it prints the tracking error. Preview first with `--dry-run`: it prints the length, the time and the accelerations and needs no robot.

Commands:

```bash
./fr3 run fake 03 --shape circle --center 0.45 0 0.45 --width 0.10 --speed 0.05 --dry-run
./fr3 run 03 --shape circle --center 0.45 0 0.45 --width 0.10 --speed 0.05 --loops 3 --log circle
./fr3 run 03 --shape circle --plane xz --center 0.45 0 0.5 --width 0.12 --yaw-deg 30
```

| Argument | Default | Meaning |
|---|---|---|
| `--shape NAME` | required | one of: line, square, rectangle, triangle, circle, ellipse, figure8, spiral |
| `--plane P` | xy | xy (flat), xz or yz (upright planes); the hand keeps pointing down |
| `--center X Y Z` | 0.40 0 0.45 | centre of the shape (m) |
| `--width W` | 0.10 | width in metres (for a circle this is the diameter) |
| `--height H` | = width (figure8: width/2) | height in metres |
| `--turns N` | 2 | spiral only: number of turns |
| `--r-inner R` | 0.01 | spiral only: inner radius (m) |
| `--speed V` | 0.05 | cruise speed along the path (m/s) |
| `--accel A` | 0.10 | speed-up and braking acceleration (m/s²) |
| `--loops N` | 1 | how many times the shape is traced |
| `--yaw-deg D` | 0 | turn the hand about the vertical axis by D degrees |
| `--dry-run` | off | preview only; no robot, no ROS |
| `--log NAME` | none (no log) | save the run to `data/logs/NAME_<mode>_<time>.csv` (100 Hz) and the controller settings to a `.json` beside it |
| `--lin-speed V` | 0.05 m/s | speed of the target when it moves (m/s); refused above 0.10 |
| `--ang-speed W` | 0.25 rad/s | rotation speed of the target (rad/s) |
| `--yes` | off | skip the "are you sure" question on the real arm |
| `--no-switch` | off | do not change controllers: use whichever one is active now |

### 04: Dead-band test, Cartesian (`04_deadband_cartesian.py`)

Measures the friction dead band along one axis: the target moves in tiny steps 0 → +A → −A → 0 and the script records where the hand really ends up. Writes a `_steps.csv` file next to the log. Run the same command on the sim and the real arm and compare with 06.

Commands:

```bash
./fr3 run 04 --axis ry --amplitude 3 --step 0.25 --log db_ry
./fr3 run real 04 --axis x --amplitude 5 --step 0.5 --log db_x
```

| Argument | Default | Meaning |
|---|---|---|
| `--axis A` | ry | x, y, z (millimetres) or rx, ry, rz (degrees, about the base axes) |
| `--amplitude A` | 5 mm / 3 deg | largest offset |
| `--step S` | 0.5 mm / 0.25 deg | size of one step |
| `--dwell S` | 2.0 | seconds to wait at each step |
| `--pos X Y Z` | 0.40 0 0.45 | where to do the test |
| `--allow-large` | off | allow amplitudes above 10 mm / 8 deg |
| `--log NAME` | none (no log) | save the run to `data/logs/NAME_<mode>_<time>.csv` (100 Hz) and the controller settings to a `.json` beside it |
| `--lin-speed V` | 0.05 m/s | speed of the target when it moves (m/s); refused above 0.10 |
| `--ang-speed W` | 0.25 rad/s | rotation speed of the target (rad/s) |
| `--yes` | off | skip the "are you sure" question on the real arm |
| `--no-switch` | off | do not change controllers: use whichever one is active now |

### 05: Dead-band test, one joint (`05_deadband_joint.py`)

The same staircase test on one joint, through the joint impedance controller. Units are radians.

Commands:

```bash
./fr3 run 05 --joint 2 --amplitude 0.01 --step 0.0005 --log dbj2
./fr3 run real 05 --joint 4 --log dbj4
```

| Argument | Default | Meaning |
|---|---|---|
| `--joint N` | required | joint number 1 to 7 |
| `--amplitude A` | 0.01 | largest offset (rad) |
| `--step S` | 0.0005 | size of one step (rad) |
| `--dwell S` | 1.5 | seconds to wait at each step |
| `--allow-large` | off | allow amplitudes above 0.05 rad |
| `--log NAME` | none (no log) | save the run to `data/logs/NAME_<mode>_<time>.csv` (100 Hz) and the controller settings to a `.json` beside it |
| `--lin-speed V` | 0.05 m/s | speed of the target when it moves (m/s); refused above 0.10 |
| `--ang-speed W` | 0.25 rad/s | rotation speed of the target (rad/s) |
| `--yes` | off | skip the "are you sure" question on the real arm |

### 06: Compare two logs (`06_compare_logs.py`)

Offline (no robot, no stack needed): puts a sim log and a real log side by side, prints tracking error, joint positions and torques, and can draw a plot. For dead-band files (`*_steps.csv`) it overlays the hysteresis loops. `./fr3 cmp NAME` does the file-finding for you.

Commands:

```bash
./fr3 cmp hold_k300_15 --tag hold
./fr3 run fake 06 /home/ros/data/logs/a_sim_....csv /home/ros/data/logs/a_real_....csv --png /home/ros/data/logs/out.png
```

| Argument | Default | Meaning |
|---|---|---|
| `files` | required | the log CSV files to compare (paths inside the container: `/home/ros/data/logs/...`) |
| `--tag T` | all rows | only rows whose tag starts with T (for example `hold` or `trace`) |
| `--png FILE` | no plot | write a comparison plot to FILE |

### 07: Teach waypoints by hand (`07_record_waypoints.py`)

Real arm only in practice: switches to the gravity-compensation controller so you can push the arm by hand. Move the hand, press Enter to record the pose, repeat, type `q` to finish. The CSV plays back with 02. The user stop stays in your hand.

Commands:

```bash
./fr3 run real 07 --out my_points.csv
```

| Argument | Default | Meaning |
|---|---|---|
| `--out FILE` | my_points.csv | CSV to write (a relative name goes into `data/`) |
| `--append` | off | add to the file instead of overwriting it |
| `--log NAME` | none (no log) | save the run to `data/logs/NAME_<mode>_<time>.csv` (100 Hz) and the controller settings to a `.json` beside it |
| `--lin-speed V` | 0.05 m/s | speed of the target when it moves (m/s); refused above 0.10 |
| `--ang-speed W` | 0.25 rad/s | rotation speed of the target (rad/s) |
| `--yes` | off | skip the "are you sure" question on the real arm |

### 08: Go home (joint trajectory) (`08_home.py`)

Switches to the joint trajectory controller and moves all joints to the "ready" pose. The duration is picked so no joint is faster than `--max-joint-speed` (at least 5 s). Afterwards the Cartesian target is set to the home pose. Clear the area first: the move is not checked against obstacles; the safety gate cancels it if a joint leaves its range or goes too fast.

Commands:

```bash
./fr3 run 08
./fr3 run real 08 --max-joint-speed 0.15
./fr3 run 08 --dry-run
```

| Argument | Default | Meaning |
|---|---|---|
| `--max-joint-speed V` | 0.2 | largest joint speed on the way (rad/s) |
| `--dry-run` | off | print the plan, do not move |
| `--no-settle` | off | do not set the Cartesian target to the home pose afterwards |
| `--log NAME` | none (no log) | save the run to `data/logs/NAME_<mode>_<time>.csv` (100 Hz) and the controller settings to a `.json` beside it |
| `--lin-speed V` | 0.05 m/s | speed of the target when it moves (m/s); refused above 0.10 |
| `--ang-speed W` | 0.25 rad/s | rotation speed of the target (rad/s) |
| `--yes` | off | skip the "are you sure" question on the real arm |

### 08.1: Go home (joint impedance) (`08.1_home.py`)

The same destination as 08, but through the joint impedance controller: the target is moved smoothly, and the controller carries the gravity term. Same options as 08. Use 08 or 08.1, not both at once.

Commands:

```bash
./fr3 run 08.1
./fr3 run 08.1 --max-joint-speed 0.1
./fr3 run 08.1 --dry-run
```

| Argument | Default | Meaning |
|---|---|---|
| `--max-joint-speed V` | 0.2 | largest joint speed on the way (rad/s) |
| `--dry-run` | off | print the plan, do not move |
| `--no-settle` | off | do not set the Cartesian target to the home pose afterwards |
| `--log NAME` | none (no log) | save the run to `data/logs/NAME_<mode>_<time>.csv` (100 Hz) and the controller settings to a `.json` beside it |
| `--lin-speed V` | 0.05 m/s | speed of the target when it moves (m/s); refused above 0.10 |
| `--ang-speed W` | 0.25 rad/s | rotation speed of the target (rad/s) |
| `--yes` | off | skip the "are you sure" question on the real arm |

### 09: Drag the hand in RViz (`09_rviz_goal.py`)

A marker in RViz: drag it and the hand follows (arrows = x/y/z, square = horizontal plane, ring = turn about the vertical; right-click for tilt). The goal is clamped to the workspace and the target moves only at the speed limits. Start the stack with `--rviz` first (`./fr3 up sim --rviz`). Do not run another script at the same time: two publishers on `/target_pose` trip the safety gate (reset with `./fr3 gate reset`).

Commands:

```bash
./fr3 run 09
./fr3 run 09 --tilt --max-tilt 10
./fr3 run real 09 --lin-speed 0.03 --max-tilt 8
```

| Argument | Default | Meaning |
|---|---|---|
| `--duration S` | 0 | seconds to run (0 = until Ctrl+C) |
| `--ns NAME` | lab_goal | name of the interactive marker (topics `/NAME/update`, `/NAME/feedback`) |
| `--tilt` | off | start with the two tilt rings visible |
| `--max-tilt D` | 15 | largest tilt away from straight down (degrees) |
| `--log NAME` | none (no log) | save the run to `data/logs/NAME_<mode>_<time>.csv` (100 Hz) and the controller settings to a `.json` beside it |
| `--lin-speed V` | 0.05 m/s | speed of the target when it moves (m/s); refused above 0.10 |
| `--ang-speed W` | 0.25 rad/s | rotation speed of the target (rad/s) |
| `--yes` | off | skip the "are you sure" question on the real arm |
| `--no-switch` | off | do not change controllers: use whichever one is active now |

### 10: Template for your own script (`10_template.py`)

Start here for your own experiments: copy it (`cp scripts/10_template.py scripts/20_mine.py`) and edit `my_trajectory()`. The file explains the helper functions in its header.

Commands:

```bash
./fr3 run fake 10
./fr3 run 10 --duration 10 --log tmpl
```

| Argument | Default | Meaning |
|---|---|---|
| `--duration S` | 10 | seconds the template runs |
| `--log NAME` | none (no log) | save the run to `data/logs/NAME_<mode>_<time>.csv` (100 Hz) and the controller settings to a `.json` beside it |
| `--lin-speed V` | 0.05 m/s | speed of the target when it moves (m/s); refused above 0.10 |
| `--ang-speed W` | 0.25 rad/s | rotation speed of the target (rad/s) |
| `--yes` | off | skip the "are you sure" question on the real arm |
| `--no-switch` | off | do not change controllers: use whichever one is active now |

### 11: Per-axis errors of a log (`11_axis_errors.py`)

Offline: the error on each axis for one or more log files (works on old logs too).

Commands:

```bash
./fr3 run fake 11 "/home/ros/data/logs/hold_*_sim_*.csv" --tag hold
```

| Argument | Default | Meaning |
|---|---|---|
| `logs` | required | one or more log CSV files (wildcards allowed) |
| `--tag T` | all rows | only rows with this tag, for example `hold` |
| `--forces` | off | also print the spring force and torque K·e (needs the `.json` next to each log) |

### 12: Stiffness-sweep figures (`12_sweep_figure.py`)

Offline: figures and a table of sim versus real over a stiffness sweep. For the logs of a gain sweep named `<prefix>...`.

Commands:

```bash
./fr3 run fake 12 kswp_p
```

| Argument | Default | Meaning |
|---|---|---|
| `prefix` | required | the log-name prefix, for example `kswp_p` |
| `--out DIR` | data/logs/figures | where the figures go |
| `--ts-skip-k K ...` | 300 | gains left out of the time-series figure |

### 13: Sine sweep of one joint (`13_sine_sweep.py`)

Moves one joint's target on a small sine wave at several frequencies and records the response, to find the joint's effective inertia and damping (14 does the fitting). Start from home (08). Caps keep the torque and the speed small. Writes a `_sweep.csv` file.

Commands:

```bash
./fr3 run 13 --joint 4 --log sw_j4
./fr3 run fake 13 --joint 2 --dry-run
./fr3 run real 13 --joint 4 --log sw_j4_k300_15
```

| Argument | Default | Meaning |
|---|---|---|
| `--joint N` | required | joint number 1 to 7 |
| `--freqs F ...` | 0.2 0.4 0.8 1.5 2.5 4.0 6.0 9.0 | frequencies in Hz |
| `--amplitude A` | 0.02 | largest amplitude (rad), reduced per frequency by the caps |
| `--max-torque T` | 3.0 | peak spring torque K·A (N m); the controller clips at 5 |
| `--max-speed V` | 0.4 | peak joint speed (rad/s) |
| `--cycles N` | 6 | cycles per frequency (each at least 4 s) |
| `--rate HZ` | 100 | sampling and target rate |
| `--k-joint K` | read from the controller | joint stiffness used for the plan (N m/rad) |
| `--dry-run` | off | print the plan, do not move |
| `--log NAME` | none (no log) | save the run to `data/logs/NAME_<mode>_<time>.csv` (100 Hz) and the controller settings to a `.json` beside it |
| `--lin-speed V` | 0.05 m/s | speed of the target when it moves (m/s); refused above 0.10 |
| `--ang-speed W` | 0.25 rad/s | rotation speed of the target (rad/s) |
| `--yes` | off | skip the "are you sure" question on the real arm |

### 14: Fit a sine sweep (`14_sweep_fit.py`)

Offline: fits effective inertia, damping and delay to the `_sweep.csv` files of 13. With a URDF it also gives the armature (make the URDF with `./fr3 urdf`).

Commands:

```bash
./fr3 run fake 14 "/home/ros/data/logs/sw_j4_*_sweep.csv"
```

| Argument | Default | Meaning |
|---|---|---|
| `sweeps` | required | one or more `_sweep.csv` files (wildcards allowed; the newest match of each is used) |
| `--urdf FILE` | /home/ros/data/urdf/fr3.urdf | the URDF for the link inertia |

### 15: Set the target by hand (`15_set_target.py`)

Sets the Cartesian target: the current pose (no argument), or a new position the target moves to smoothly. `--activate` first switches to the Cartesian controller. Without `--activate` the target only moves the arm if the Cartesian controller is already active.

Commands:

```bash
./fr3 run 15
./fr3 run 15 --xyz 0.45 0 0.35 --activate
./fr3 run 15 --xyz 0.45 0 0.35 --down --yaw 20 --duration 10
./fr3 run 15 --xyz 0.45 0 0.35 --activate --keep         # keeps publishing until Ctrl+C: the hold integrator runs
./fr3 run real 15 --xyz 0.45 0 0.35 --activate --lin-speed 0.03
```

| Argument | Default | Meaning |
|---|---|---|
| `--keep` | off | keep publishing the final target until Ctrl+C. Without it the script publishes for `--secs` and exits, and the gate then holds the last target (`HOLD`, "no target input"), which holds the pose but stops the hold integrator; with it the integrator keeps running |
| `--xyz X Y Z` | current position | target position (m, base frame) |
| `--down` | off | hand straight down (with `--yaw`); otherwise the current orientation is kept |
| `--yaw D` | 0 | degrees about the vertical, only with `--down` |
| `--instant` | off | no ramp: one jump of the target (the arm snaps there if the Cartesian controller is active) |
| `--duration S` | from the speeds | seconds for the move; overrides the speeds |
| `--activate` | off | switch to the Cartesian controller and ramp to the target |
| `--secs S` | 1.0 | how long the target message is repeated |
| `--dry-run` | off | print only, publish nothing |
| `--log NAME` | none (no log) | save the run to `data/logs/NAME_<mode>_<time>.csv` (100 Hz) and the controller settings to a `.json` beside it |
| `--lin-speed V` | 0.05 m/s | speed of the target when it moves (m/s); refused above 0.10 |
| `--ang-speed W` | 0.25 rad/s | rotation speed of the target (rad/s) |
| `--yes` | off | skip the "are you sure" question on the real arm |

### 16: Franka Hand (`16_gripper.py`)

Open, close or toggle the hand (the same as `./fr3 gripper`). It reads the width first, so toggle always does the opposite and open on an open hand does nothing. Works on the real arm and in the sim: the default sim model (v8f) has the fingers and the simulated gripper (`./fr3 gripper mujoco ...`). The hand closes at the given force without checking what is between the fingers.

Commands:

```bash
./fr3 gripper
./fr3 gripper open
./fr3 gripper close --width 0.012 --force 20
./fr3 gripper move 0.04
./fr3 gripper status
./fr3 run fake 16
```

| Argument | Default | Meaning |
|---|---|---|
| `action` | toggle | `toggle`, `open`, `close`, `move` or `status` |
| `value` | none | width in metres, only for `move` |
| `--width W` | 0.0 | grasp width (m): 0 closes fully; for a part give its width |
| `--force F` | 20 | grasp force (N); refused above 70 |
| `--speed V` | 0.05 | closing speed (m/s); refused above 0.1 |
| `--epsilon-inner E` | 0.01 | the grasp succeeds if the fingers stop between width−E and width+epsilon-outer |
| `--epsilon-outer E` | 0.08 | see above |
| `--open-width W` | 0.08 | width `open` goes to (m) |
| `--open-speed V` | 0.1 | opening speed (m/s) |
| `--open-above W` | 0.07 | widths above this count as open (m) |
| `--timeout T` | 15 | seconds to wait for the hand |
| `--namespace NS` | franka_gripper | namespace of the hand's action servers |
| `--dry-run` | off | print what would be sent, send nothing |

### 17: Time-domain fit of one joint (`17_sweep_timefit.py`)

Offline, no robot, no ROS. Simulates one joint, `I q'' = K (q_target(t - T) - q) - D q' - b q' - Fc tanh(q'/v0)`, for every frequency segment of the sine sweeps of script 13, starting from the measured state, and fits the inertia `I`, the viscous damping `b`, the Coulomb friction `Fc` (net: the controller's own friction compensation is inside it) and the delay `T`, over ALL the given sweeps of that joint at once (different amplitudes and different damping settings are what separate friction from damping). It replaces script 14 where the loop is heavily damped: 14 cannot find the inertia when there is no resonance (D_j 75), 17 can use every sweep. Slow (a plain Python loop: a few minutes per joint). It warns when a parameter sits on its bound ("not identified by these files"): believe such a number only as "at least / at most".

```bash
python3 scripts/17_sweep_timefit.py 1 "data/logs/sw*_j1_real_*_sweep.csv"
python3 scripts/17_sweep_timefit.py 4 "data/logs/sw*_j4_real_*_sweep.csv" --mjj 0.9
```

| Argument | Default | Meaning |
|---|---|---|
| `JOINT` | required | joint number 1 to 7 |
| `SWEEPS` | required | one or more `*_sweep.csv` files or globs of that joint |
| `--mjj X` | none | link inertia of the joint at the sweep pose (kg m^2, from Pinocchio inside the image): prints `armature ~ I_eff - M_jj`. Careful: with a wrong link inertia in the model this can come out negative (it did for joint 4); then calibrate the sim directly against the real sweep |

### 18: Sim against real, a table per test (`18_sim_vs_real.py`)

Offline. For every test name it takes the real logs (`NAME_real_*.csv`, several runs give the real spread) and the newest sim log (`NAME<SUFFIX>_sim_*.csv`), and prints RMS and maximum position error (over the `trace` tag, or the whole run), for holds the mean error per axis over the last 10 s, and the RMS torque per joint, with the pass rule `|sim - real| <= max(5 % of real, 1.5 x real spread)` (torque: at least 0.3 N m). Tests with one real run have a spread of 0, so the bare 5 % applies: harsh, read the pattern, not each FAIL.

```bash
python3 scripts/18_sim_vs_real.py _v4 --all
python3 scripts/18_sim_vs_real.py _v4 circle_v0.02_k300_15 gains_n_300_15
```

| Argument | Default | Meaning |
|---|---|---|
| `SUFFIX` | required | what you added to the sim `--log` name (for example `_v4` for a sim run `--log circle_v0.02_k300_15_v4`); use `""` for none |
| `NAMES` or `--all` | required | test names, or every test that has a real log |

### 19: Joint-space tests for the digital twin (`19_heat_cycle.py`)

The twin team's Session A (static holds, constant-speed joint sweeps) and the joint-loop heat runs, all through the joint impedance controller. Start `./fr3 rec` first (plain 1 kHz for M1 to M4) and line it up with the **events file** (written by default: the ROS-clock time of every pose, joint, speed and direction, the same clock as the `stamp` column of `rec`). The script homes the arm first. It stops and holds the arm if a joint gets too fast (70 % of its limit), within 0.10 rad of its end, or more than 0.20 rad from its target (the numbers are printed at the start; check them against Desk first). The payload is set in Desk; `--payload-kg` only records it.

| `--mode` | What it does |
|---|---|
| `M1` | static holds: 5 joint poses from low to extended reach, 3 s settling + 10 s logged each (`--settle-s`, `--hold-s`), `dq = 0` |
| `M2` | from the measuring pose, one joint at a time back and forth at constant speed (`--speeds`, default 0.05 0.10 0.20 0.40 rad/s, `--travel` 0.5 rad, `--cycles` 2), the other joints hold. Stiff gains (`nullspace.damping` 0.1) |
| `M3` | the same sweeps with low gains (`nullspace.stiffness` 2, `nullspace.damping` 0.05) |
| `M4` | the joint loop (formerly `twin_A`): 4 joint set points, all 7 joints move on every leg, `--duration` 120 s |
| `unlocked-low`, `unlocked-high` | the arm just sits there with the brakes open, no motion: low = the ready pose, high = extended out (TCP 0.71 0 0.21 m, hand down, j2 about 48 N m). `--duration` 600 s, an IR cue at `--pit-first` (120 s) then every `--pit-every` (180 s); type the 7 temperatures any time until the next cue (same `_temps.csv` and events file as twin_*) |
| `twin_low`, `twin_med`, `twin_high` | the same loop with the set points scaled about the loop's centre (delta q x 0.25, 0.5, 1.0; `--delta-scale`), same joint speed, `--duration` 900 s, with pit-stops at the measuring pose for the IR temperatures |

**M2/M3 speeds.** The joint impedance controller clips its torque (`nullspace.max_tau` 5 N m). A speed whose damper torque `D_j x v` plus a 1.5 N m margin passes `--max-torque` (3.5) is **dropped for that joint** (the dry run shows which, and the damping that would keep the top speed), and a joint whose spring torque `K_j x lag` passes the cap stops its sweeps and the script goes on to the next joint. In the sim 0.40 rad/s on j1 to j4 hit that cap even at `--damping 0.03` and `--max-torque 4.5`; 0.05 to 0.20 rad/s run on all joints. The gains are set with `ros2 param set` and restored at the end (a failed restore is printed with the values to set by hand).

**Pit-stops (twin_*; the unlocked-* modes use cues instead: the arm does not move, so you type the temperatures while it sits).** The arm goes to the measuring pose (0.42 0 0.32 m, hand down), first at `--pit-first` (120 s), then every `--pit-every` (180 s). `--pit-stop enter` (default) asks for the 7 temperatures (j1 to j7 in C, spaces between, `-` for one you did not read, Enter alone skips, `q` stops), the arm holds at least `--pause-s` (15 s), then waits for Enter; the readings go to `data/logs/<name>_<mode>_<time>_temps.csv`. `--pit-stop auto` holds exactly `--pause-s` and asks nothing. The brakes-locked phases are not done by this script: `scripts/log_ir_locked.py` logs their IR readings.

```bash
./fr3 run fake 19 --mode M2 --dry-run --check-reach          # look at the plan first: no robot
./fr3 rec real m1 120                                         # terminal 2: record, then in terminal 1:
./fr3 run real 19 --mode M1 --payload-kg 1.2
./fr3 run real 19 --mode M2 --damping 0.1 --payload-kg 1.2
./fr3 run 19 --mode twin_med --time-scale 0.05 --pit-stop auto --pause-s 2   # sim, 20 times faster
./fr3 rec real heat1 4500 --period 1 --mean                   # the heat runs: slow recording
```

| Argument | Default | Meaning |
|---|---|---|
| `--mode M1\|M2\|M3\|M4\|unlocked-low\|unlocked-high\|twin_low\|twin_med\|twin_high` | required | see above |
| `--hold-s S`, `--settle-s S` | 10, 3 | M1: logged and settling seconds of each hold |
| `--speeds V...`, `--joints J...` | 0.05 0.10 0.20 0.40, 1 to 7 | M2/M3: sweep speeds [rad/s] and joints |
| `--travel R`, `--cycles N` | 0.5, 2 | M2/M3: rad per excursion, forward + back cycles per speed |
| `--stiffness K`, `--damping D` | M2: -, 0.1; M3: 2, 0.05 | M2/M3: `nullspace.stiffness` / `nullspace.damping` to set (restored at the end) |
| `--max-torque T` | 3.5 | M2/M3: spring-damper torque cap [N m] (at most 4.5) |
| `--ramp-accel A` | 0.5 | M2/M3: acceleration of the target at the start of each ramp [rad/s²] |
| `--delta-scale F` | 0.25 / 0.5 / 1.0 | twin_*: delta q about the loop centre |
| `--duration S` | M4 120, unlocked-* 600, twin_* 900 | M4/twin_*/unlocked-*: seconds of the loop or of the sitting |
| `--joint-speed-fraction F` | 0.20 | M4/twin_*: the busiest joint of each move peaks at this fraction of its speed limit (0 to 0.5) |
| `--pit-first S`, `--pit-every S`, `--pit-stop enter\|auto`, `--pause-s S`, `--no-temps` | 120, 180, enter, 15 | twin_*: pit-stops and temperature questions |
| `--no-home`, `--home-speed W` | off, 0.2 | start from where the arm is / speed of the homing move |
| `--time-scale F` | 1.0 | multiplies the hold, duration and pit-stop times (speeds are not scaled) |
| `--dry-run`, `--check-reach` | off | print the plan, no robot (exit code 1 if something is wrong); with `--check-reach`, inside the image, the hand against the workspace along every move |
| `--guard-speed-fraction F`, `--guard-lead-rad R`, `--no-guard` | 0.70, 0.20, off | the guards: speed fraction, joint lag behind its target (0.02 to 0.25), off (sim only) |
| `--name N`, `--no-events`, `--payload-kg W`, `--yes` | `heat` | output file name, no events file, the weight (only recorded), skip the real-arm question |

### 20: Friction against speed of one joint (`20_joint_ramp.py`)

Moves one joint's target at a constant speed, forward and back, at several speeds (0.005 to 0.15 rad/s), and measures the torque the joint needs. The result is the friction-against-speed curve of that joint (static friction, sliding friction, how fast it falls), which the sim's friction law is fitted to. Start from home (08). Use low joint damping so the faster speeds fit under the torque cap: `./fr3 ros2 real param set /joint_impedance_controller nullspace.damping 0.1` (set 0.5 back afterwards). Speeds that would pass the cap are dropped and the script says so; if the torque passes the cap during a ramp it stops and holds. Writes `_ramp.csv` and `_ramp.json`.

Commands:

```bash
./fr3 run fake 20 --joint 4 --dry-run
./fr3 run 20 --joint 4 --log ramp_j4
./fr3 run real 20 --joint 4 --log ramp_j4
```

| Argument | Default | Meaning |
|---|---|---|
| `--joint N` | required | joint number 1 to 7 |
| `--speeds V ...` | 0.005 0.01 0.02 0.04 0.08 0.15 | joint speeds in rad/s (each up to 0.3) |
| `--travel R` | 0.06 | rad moved at each speed (0.01 to 0.15); it goes to the side with more room |
| `--side 1\|-1` | automatic | direction of the first move |
| `--max-torque T` | 3.5 | stop if K·lag passes this (N m, at most 4.5) |
| `--dry-run` | off | print the plan, do not move |
| `--log NAME` | `ramp_jN` | name of the output files |
| `--yes` | off | skip the "are you sure" question on the real arm |

## 4. The other tools

**Safety gate** (`tools/safety_gate.py`, started with the stack in every mode; limits in `config/lab_config.py`, `GATE`). Tools publish `/target_pose` and `/target_joint`; the gate checks them and passes them on as `/target_pose_safe` and `/target_joint_safe`, the only topics the controllers read.

| It does | Limit |
|---|---|
| moves a target outside the workspace to its edge | `WORKSPACE` |
| turns a jump into a ramp | 0.45 m/s (the fastest profile, `heat_hard`), 1.0 rad/s |
| keeps the target near the hand | 5 cm, 0.35 rad |
| drops NaN, a bad quaternion or another frame than `base` | |
| keeps the controllers' targets at the measured arm while only the trajectory controller runs, so switching to an impedance controller never jumps | |
| checks a trajectory goal's whole path before the arm moves: send goals to `/safety_gate/follow_joint_trajectory` (the same `FollowJointTrajectory` action as the controller's; 08 does). A path that leaves the joint ranges (minus 0.1 rad), moves a joint too fast or takes the hand more than 5 mm out of the workspace is refused, with the reason in `error_string`. While tripped, only a path to home (08) is accepted | 70 % of the joint speed limit; `WORKSPACE` |
| still watches a running trajectory and cancels it if its reference goes bad (also while tripped) | the same |
| **trips**: a joint above 70 % of its speed limit, a joint within 0.05 rad of its range, the hand 15 mm outside the workspace, a stiffness above the ceiling, a second publisher on a target topic, anything but the gate on a `_safe` topic, a trajectory goal sent straight to `/joint_trajectory_controller` | |

RViz (`--rviz`) draws the workspace as a wireframe, green, red while TRIPPED, with the raw target (red axes) and the safe target the controller follows (green axes). It also TRIPS when the external force at the hand (Franka's estimate; in the sim the same topic filled from MuJoCo's contacts, 30 ms filter) passes 15 N on any axis or a joint's external torque passes 15 N m (`GATE["force_trip"]`, `ext_torque_trip`; never above 20, the real arm's own collision reflex, so the gate stops first; then the target jumps to where the hand is, so it stops pushing). Lower it for a run: `./fr3 ros2 param set /safety_gate force_trip 10`; in the sim a first touch at 2 cm/s already reads about 12 N. A trip holds the arm, sets the stiffness to 300/15 and cancels trajectory goals; `./fr3 gate [mode] reset` clears it once the cause is gone. `./fr3 gate [mode] status` prints the state and counters; every event goes to `data/logs/gate_<mode>_<time>.csv`. Limits can be tightened live (`./fr3 ros2 param set /safety_gate joint_speed_fraction 0.5`), never loosened. If the gate is not running, nothing reaches the controllers: the arm holds. Delay it adds (sim, measured 2026-11-28): Cartesian targets 5 ms (it sends at 100 Hz), joint targets under 1 ms, trajectory goals about 1 to 5 ms before the start (the path check).

**Hold integrator and OSC (tested in the sim only, 2026-12-04; never on the real arm).**

*Hold integrator, in the gate, OFF by default.* At standstill the hand settles short of the target by joint friction divided by the stiffness (4.5 mm at 900 N/m on the real arm, 17 mm at 300). While the target stands still the gate can integrate that error and send `target + correction`, so the spring force grows until the friction gives way:

```bash
./fr3 ros2 mujoco param set /safety_gate hold_ki 0.5      # on, in 1/s (0 = off; real arm: use `real` instead of `mujoco`)
./fr3 ros2 mujoco param set /safety_gate hold_ki 0.0      # off again
./fr3 gate mujoco status                                  # `hold_i_mm` shows the correction while it is on
```
The gain is capped at 2.0 (`GATE["hold_ki_max"]` in `config/lab_config.py`, a larger value is refused). It integrates only while the target has stood still for 0.3 s and the hand is within 30 mm of it; the correction is limited to 10 mm per axis (`hold_imax`), errors under 0.05 mm are ignored (`hold_deadband`), a target that moves more than 2 mm resets it (`hold_move_tol`), and the result stays inside the workspace and the lead limit. It needs a target that is published continuously (a script, VR or the dead-band tests do; after a script exits the gate holds the last target and the integrator stops). **An orientation version, `hold_ki_rot` (same gain cap 2.0, off by default, correction limited to 8.6 degrees per axis by `hold_amax`, `hold_i_deg` in the status), works the same way.** With both on (0.5 and 0.5), the hold orientation error at 900 N/m goes from 1.6 to 0.2 degrees in the sim (position 6.0 to 0.25 mm). Sim result (v8f, hold error against the target): 900 N/m 5.9 -> 0.15 mm, 600 N/m 8.8 -> 0.16 mm within 8 s with Ki 0.5 (Ki 1.0 is faster with more early overshoot);  At 300 N/m the 10 mm cap limits it (17 -> 3 to 5 mm); with `hold_imax` 25 mm it reaches 0.1 mm.

**Tuning values are live parameters** (`ros2 param set /safety_gate <name> <value>`, each refused outside its range in `HOLD_RANGE`, `config/lab_config.py`; the `GATE` values are the defaults):

| Parameter | Default | Range | What it does; when to change it |
|---|---|---|---|
| `hold_ki`, `hold_ki_rot` | 0 (off) | 0 to 2 | integrator gain (1/s), position and orientation; see the table below |
| `hold_imax` | 0.01 m | 0.0005 to 0.03 | most the position correction may shift the target per axis; raise it at soft stiffness (about 17 mm needed at 300 N/m) |
| `hold_amax` | 0.15 rad | 0.005 to 0.3 | the same for orientation |
| `hold_deadband`, `hold_adead` | 5e-5 m, 3e-4 rad | 0 to 0.002, 0 to 0.01 | errors below this are not integrated (stick-slip hunting) |
| `hold_wait` | 0.3 s | 0.05 to 3 | the target must have stood still this long before integrating; lower it for a search that moves in small steps |
| `hold_emax`, `hold_aemax` | 0.03 m, 0.3 rad | 0.005 to 0.06, 0.05 to 0.5 | integrate only while the hand is this close to the target |
| `hold_move_tol`, `hold_move_tol_rot` | 0.002 m, 0.01 rad | 0.0002 to 0.02, 0.001 to 0.1 | a target that moves more than this restarts the integrator; a search whose steps are smaller than this keeps the old correction, larger resets it |

Gain against settling (sim, v8f, hold error against the target; time to get under 1 mm / 0.25 mm, overshoot past the target):

| Stiffness | Ki 0.5 | Ki 1 | Ki 2 | Ki 4 | Ki 8 |
|---|---|---|---|---|---|
| 900 N/m | 4.3 s / 7.0 s, 0.1 mm | 2.3 s / 3.5 s, 0.1 mm | **1.3 s / 1.8 s, 0.1 mm** | 0.8 s / 4.8 s, 1.5 mm | 2.0 s / 4.8 s, 2.7 mm |
| 600 N/m | 5.0 s / 7.8 s, 0.1 mm | 2.8 s / 4.0 s, 0.2 mm | 1.3 s / 13.5 s, 0.4 mm | 3.3 s / 8.0 s, 3.1 mm | 2.8 s / 9.3 s, 4.5 mm |
| 300 N/m (`hold_imax` 25 mm) | 6.3 s / 9.0 s, 0.1 mm | **3.8 s / 4.5 s, 0.2 mm** | 5.3 s / never, 3.5 mm | 5.3 s / 20 s, 9.9 mm | n/a |

The usable gain falls with the stiffness: up to about 2 at 900 N/m, about 1 at 600, about 1 at 300 N/m. Above that the integrator winds up while the joints stick, then they break away and the hand overshoots and rings; the cap of 2.0 sits at that edge. The sim is repeatable where the real arm is not, so treat these as the shape of the curve, not as the real numbers.

*OSC (operational-space control).* The controller's mass-normalised mode (`use_operational_space`), off in every shipped config. Switch it on and off live, or start the stack with it on:
```bash
./fr3 ros2 mujoco param set /cartesian_impedance_controller use_operational_space true     # false = back to the default
CONTROLLERS_FILE=controllers_osc_test.yaml ./fr3 up mujoco                                  # or start the stack with it on
```
In OSC the gains act on the operational-space mass, so the same numbers are NOT the same stiffness. In the simulation (v8f, same gain numbers) it is stable at 300/15, 600/20 and 900/30, holds position better (hold error 17.1 -> 3.4 mm at 300 N/m, 5.9 -> 1.5 mm at 900 N/m) and tracks paths better (circle rms 19.5 -> 7.9 mm); with the hold integrator on top the hold error is about 0.1 mm. Its limits:
- **Orientation holds are weaker than without OSC, until the orientation integrator is on.** The controller clamps `k_rot` at `variable_max_stiffness.rotational` (60; the parameter's own bound is 100, and the log prints "clamping" when you ask for more), and in OSC the yaw stiffness is `k_rot` times the yaw mass (about 0.055 kg m^2), so the most you get is about 5.5 N m/rad. At 900 N/m the hold orientation error is 4.5 degrees at `k_rot` 100, against 1.6 degrees for the standard controller at `k_rot` 30. With `hold_ki` 0.5 and `hold_ki_rot` 2.0 on top, the sim holds 0.2 degrees and 0.2 mm in OSC as well.
- **It needs the rotor inertia in the controller's model.** The controller builds its model from the URDF, which has none; with the stock inertials the yaw loop does not respond at all. The rotor inertia of each joint is therefore added to its link's inertia by default (`models/fr3_inertials_armature.yaml`; `FR3_ARMATURE_INERTIALS=0` turns it off). It does not change the standard controller's behaviour.
- While OSC is on, the gate checks the stiffness against its own ceiling row (`STIFFNESS_CEILING["osc"]`: 900 N/m and 100 N m/rad) and `./fr3 setk` follows it.
- It has not been tried on the real arm.

**Live monitor** `./fr3 monitor [mode] [--once]`: a terminal dashboard of the safety gate's state, the target the controller follows, the spring force and torque, joint torques and speeds, and who publishes the targets. Run it in a second terminal.

**VR teleop** (Quest 2): `./fr3 vr [mode] [--pos S] [--rot S] [--ip IP] [--port P] [--unclamped]`. The headset app comes from the official store; this only starts the receiving side inside the stack. **By default every target is clamped to the workspace** (`config/lab_config.py`, sim and real alike; the safety gate clamps it again). While a VR node publishes, the stiffness ceiling is 900/30: the gate trips above `k_rot` 30. The start line prints `handler=vr_teleop_clamped.py` and that the target is clamped.

| Argument | Default | Meaning |
|---|---|---|
| `--pos S` | 0.5 (or `$POS`) | position scale: how many centimetres the arm moves per centimetre of your hand |
| `--rot S` | 0.2 (or `$ROT`) | rotation scale (0 keeps the orientation fixed) |
| `--ip IP` | first address of `hostname -I` (or `$VR_IP`) | the computer's address that the headset connects to. On a machine with the robot cable plugged in, pass the Wi-Fi address |
| `--port P` | 10000 | TCP port of the endpoint |
| `--unclamped` | off | use the plain handler (`vr_teleop.py`) that does **not** limit the target to the workspace (the safety gate still clamps it). It prints a warning at start, and a second one on the real arm. Only for tests of the clamp itself |

Switch to the Cartesian controller first, with a target at the current pose so nothing jumps: `./fr3 run <mode> 15 --activate` (for example `./fr3 run real 15 --activate`). While it runs, `./fr3 scale --pos 0.5 --rot 0.3` changes the scales (positions up to the limits printed by the tool). `VR_TELEOP=<file in tools/> ./fr3 vr` picks any other handler.

Other files in `tools/` are used by the verbs above (`monitor.py`, `rec_introspection.py`, `vr_*.py`, `safety_gate.py`) or by the lab work (`ksweep_summary.py`). Run any of them with `./fr3 run <name>.py`.

**External torque and wrench** (read-only, `real` and `mujoco` modes): `franka_robot_state_broadcaster` publishes about 1000 times a second `/franka_robot_state_broadcaster/external_joint_torques` (JointState, the effort field), `.../external_wrench_in_base_frame` and `.../external_wrench_in_stiffness_frame` (WrenchStamped, the stiffness frame is the TCP). On the real arm it is Franka's own estimate; in the sim it is the load of the contacts on the robot (no noise, bias or filter). In the sim the wrench is the exact contact wrench at the TCP, the moments included; a contact on the arm instead of the hand is still reported as a TCP wrench, as on the real arm.

**Play scene with objects (sim).** `tools/sim_scene.py --objects peg box24 box30 ball` writes `models/scene_play.xml`: model v8f (the default arm, with fingers) with a table and the objects (`--model v5` or `v3` for those; run it again to change the scene, `--help` for sizes). Start it with `FR3_SCENE=scene_play.xml ./fr3 up mujoco --rviz`: this replaces the default scene (v8f without objects) for that start. RViz shows the objects; their poses are on `/tf` (`base -> object/<name>`). The table and the objects have stiff contacts: a held peg pressed onto the table stays on its top and slides in the hand at about 40 N (2 pads, friction 1, 20 N grip). The pads' friction coefficient (1) is not measured yet. Pick up the peg:

```bash
./fr3 gripper mujoco open
./fr3 run sim 15 --xyz 0.45 0 0.42 --down --activate --yes
./fr3 run sim 15 --xyz 0.45 0 0.335 --down --yes
./fr3 gripper mujoco close --width 0.012 --force 20
./fr3 run sim 15 --xyz 0.45 0 0.435 --down --yes
```

**Rendering in Isaac Sim (VLA team):** everything a renderer needs is on topics (the robot description, arm joints at 1 kHz, finger joints at 100 Hz, object poses on `/tf`, the shapes on `/mujoco/object_markers`). `tools/record_render_bag.sh` records them while the arm picks up the peg (`data/bags/`), so the Isaac side can be built without our stack.

## 5. Settings you can change

Copy `.env.example` to `.env`; compose reads it automatically. Every line is optional.

| Variable                | Default                      | What it is                                                                                              |
| ----------------------- | ---------------------------- | ------------------------------------------------------------------------------------------------------- |
| `FR3_PROJECT`           | asu-fr3                      | prefix of the compose project. Another value plus another `ROS_DOMAIN_ID` runs a second, separate stack |
| `ASU_FR3_IMAGE`         | asu-fr3:0.1.0-dev            | image name and tag                                                                                      |
| `ROS_DOMAIN_ID`         | 100 (sim, isaac), 101 (real) | ROS domain                                                                                              |
| `RMW`                   | cyclone                      | `cyclone` or `fastdds`                                                                                  |
| `ROS_NETWORK_INTERFACE` | lo                           | network interface for Cyclone                                                                           |
| `FR3_SCENE`             | set by the mode (sim: v8f)   | the MuJoCo scene in `models/`; the scene names the model (section 6)                                    |
| `CONTROLLERS_FILE`      | set by the mode              | the gains file in `config/`                                                                             |
| `RVIZ_CONFIG`           | asu_fr3.rviz                 | RViz profile in `config/` (used with `--rviz`)                                                          |
| `ROBOT_IP`              | 172.16.0.2                   | the real arm's address                                                                                  |
| `CYCLONE_CONFIG`        | cyclone_config.xml           | Cyclone file in `config/` (isaac mode uses `cyclone_isaac.xml`)                                         |

Isaac mode only: `ISAAC_JOINT_STATES_TOPIC` (default `/isaac_joint_states`, Isaac to controllers), `ISAAC_JOINT_COMMANDS_TOPIC` (default `/isaac_joint_commands`, controllers to Isaac, effort), `ISAAC_SUM_WRAPPED_JOINT_STATES` (true if Isaac reports angles wrapped to ±2π), `ISAAC_EFFORT_INITIAL_VALUE` (effort sent before a controller writes; `none` = NaN), `ISAAC_COMMAND_THRESHOLD` (empty = plugin default; −1 = publish every cycle), `BRIDGE_PHYSICS_HZ` (stand-in physics rate, 1000), `BRIDGE_REALTIME_FACTOR` (stand-in speed, 1.0; 0.2 emulates a slow Isaac).

Which gravity set-up each mode uses is chosen for you: the sim holds the arm up by itself, the real arm is held by the robot, Isaac mode lets the controllers do it. The launch refuses a wrong combination.

## 6. Defaults: scene, controllers, gains, model

**What each mode starts with** (when you set nothing):

| Mode | Scene (`models/`) | Controllers file (`config/`) | Who holds the arm against gravity | `enable_overrun` |
|---|---|---|---|---|
| `sim` | `scene_fric_gravcomp_v8f.xml` | `controllers.yaml` | the simulator (gravity on, `gravcomp` on every body) | true |
| `isaac` | `scene_fric_gravity_v1.xml` (only for the `--standin`) | `controllers_gravity.yaml` | the controllers (`use_gravity_compensation: true`) | true |
| `real` | none (the real arm loads no scene) | `controllers_real.yaml` | libfranka, in the robot | false |

`controllers.yaml` and `controllers_real.yaml` differ only in `enable_overrun`. `controllers_gravity.yaml` is `controllers.yaml` plus `use_gravity_compensation: true` in the three CRISP controller blocks. The three CRISP controllers (Cartesian, joint impedance, gravity compensation) read `target_pose_safe` and `target_joint_safe`, which only the safety gate publishes. In every mode the **joint trajectory controller is the one active at start**; the other motion controllers are loaded but inactive. The lab protocol lowers the Cartesian stiffness first (`./fr3 setk 300 15`).

**Controller values** (the same in the three files unless noted; units N/m, N m/rad, N m):

| Controller | Value |
|---|---|
| controller manager | `update_rate` 1000 Hz |
| `cartesian_impedance_controller` | tool frame `fr3_hand_tcp`, base frame `base`. Stiffness `k_pos` 900 N/m on x, y, z; `k_rot` 30 N m/rad on x, y, z. Nullspace stiffness 2.0. Filters `q` 0.5, `dq` 0.5, `output_torque` 0.5. `use_friction` true, `use_coriolis_compensation` true, `use_operational_space` false, `use_local_jacobian` true |
| `joint_impedance_controller` | task stiffness 0 (joint space only). Nullspace stiffness 5.0, damping 0.5, `max_tau` 5.0, weights 150, 150, 150, 150, 50, 30, 10, so the spring is 750, 750, 750, 750, 250, 150, 50 N m/rad per joint and the damper 75, 75, 75, 75, 25, 15, 5. `limit_error` and `limit_torques` true, `max_delta_tau` 0.5, `use_friction` true |
| `gravity_compensation` | `k_pos` 0, `k_rot` 30, nullspace stiffness 0 (a hand-guiding mode) |
| `joint_trajectory_controller` | effort commands. P 600, 600, 600, 600, 250, 150, 50; D 30, 30, 30, 30, 10, 10, 5; I 0 (clamp 1) |

Not set in the files, so the controller's built-in values apply (from reading the CRISP source): the Cartesian stiffness is clamped at 900 N/m and 60 N m/rad whatever you set, damping is 2 times the square root of the stiffness, `filter.target_pose` is 0.1, and the target error is clipped at 0.1 m and 0.5 rad.

**The MuJoCo models** (`models/`; each scene file includes one model file):

| Model | Scene | What it is | Used for |
|---|---|---|---|
| **v8f** | `scene_fric_gravcomp_v8f.xml` | **the sim default since 2026-12-01.** v8's arm with the fingers, pads and working gripper (physics every 1 ms, command delay 2 steps = 2 ms). Scores like v8 against the real runs. Contacts: `impratio` 100, so a gripped object creeps at most about 0.1 mm/s below the grip limit and slips at about 41 N (without `noslip`, which the arm's creeping friction needs) | **the default** (`./fr3 up mujoco`), grasping, the play scene |
| **v9f** | `scene_fric_gravcomp_v9f.xml` | v8f with the **custom fin-ray gripper** (TPU fingers on the Franka Hand, camera holder, RealSense D405) instead of the stock fingers: the arm is v8f's, the hand, its masses, contacts and TCP are the new gripper's. RViz draws the new gripper too. See "The custom fin-ray gripper" below | the custom gripper: `FR3_SCENE=scene_fric_gravcomp_v9f.xml ./fr3 up mujoco` |
| v8 | `scene_fric_gravcomp_v8.xml` | the arm of v8f without fingers (2 ms step): v7 with the friction, rotor inertia and damping of all seven joints fitted to the real arm's recorded runs (CMA-ES on an offline replay of the stack); friction that creeps near standstill like the real joints (no `noslip`, `solreffriction` 0.01, `solimpfriction` 0.999). 196 of 261 checks against the real runs (v4 190) | arm-only runs, comparisons |
| v7 | `scene_fric_gravcomp_v7.xml` | v6 with the creeping friction | comparisons |
| v6 | `scene_fric_gravcomp_v6.xml` | v4 with the friction of joints 1 to 5 from the 2026-11-29 very slow ramps | comparisons |
| v4 | `scene_fric_gravcomp_v4.xml` | the most realistic arm: joints 1 and 4 fitted to the real sine sweeps (friction, damping, rotor inertia), the hand's mass and inertia from Desk, the joint torque read after the gearbox like the real sensor, and a 2 ms torque-command delay (with it the sim shows the real wrist chatter at `k_rot` 60). Physics every 2 ms. Hand welded open, no fingers | the previous default |
| v5 | `scene_fric_gravcomp_v5.xml` | v4's arm with fingers and pads and a working gripper; physics every 1 ms, so the delay is 2 steps. Same as v4 on the replayed 5-min VR session; it does not show the wrist chatter at `k_rot` 60, so it is not the default yet | grasping: the play scene, `./fr3 gripper mujoco` |
| v3 | `scene_fric_gravcomp_v3.xml` | v5 without the torque reading and the delay (the first model with fingers) | comparisons only |
| v1 | `scene_fric_gravcomp_v1.xml`, `scene_fric_gravity_v1.xml`, `scene_fric_v1.xml` | the first friction-tuned arm (one friction level, 2.3 x the real sliding friction) | the Isaac stand-in (`scene_fric_gravity_v1.xml`), old comparisons |

`scene_play.xml` is written by `tools/sim_scene.py` (v8f with a table and objects, section 4).

v8f's (and v8's) joint values (v4 in brackets):

| Joint | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|
| `frictionloss` [N m] | 0.70 (0.61) | 0.743 (0.61) | 1.035 (1.58) | 0.876 (0.50) | 0.464 (0.77) | 0.649 (0.54) | 0.352 (0.43) |
| `damping` [N m s/rad] | 0.64 (4.7) | 1.52 (0.003) | 3.10 (0.003) | 2.79 (5.0) | 1.40 (0.003) | 0.25 (0.003) | 0.14 (0.003) |
| `armature` [kg m²] | 0.152 (0.22) | 0.69 (0.45) | 0.264 (0.35) | 0.397 (0.24) | 0.088 (0.06) | 0.082 (0.06) | 0.053 (0.06) |
| torque limit [N m] | 87 | 87 | 87 | 87 | 12 | 12 | 12 |

**The custom fin-ray gripper (v9f).** Two settings follow the gripper, and `./fr3` sets both by itself for a v9f scene:

| Setting | Stock hand | Custom gripper | What it changes |
|---|---|---|---|
| `FR3_CUSTOM_HAND` | `0` | `1` | the robot description: the fin-ray fingers, the carriage tongues they bolt onto, the camera holder and the D405 (with its optical frame `fr3_d405_optical_frame`) instead of the stock fingers. RViz, `./fr3 urdf` and the controllers' model use it |
| `FR3_ARMATURE_INERTIALS` | `1` | `0` | adds the fitted rotor inertia of each joint to its link in the controller's mass model (`models/fr3_inertials_armature.yaml`). No effect on the standard controller; the operational-space mode needs it. `0` = stock franka_description inertials |
| `FR3_TCP_XYZ` | `0 0 0.1034` | `-0.00135 0 0.12012` | the TCP `fr3_hand_tcp` in the hand frame (m): the frame the Cartesian controller, the safety gate and every script move. For the fin-rays: centred between the pads, 16.7 mm further out than the stock TCP |

```bash
FR3_SCENE=scene_fric_gravcomp_v9f.xml ./fr3 up mujoco --rviz                     # sim: both set automatically
FR3_CUSTOM_HAND=1 FR3_TCP_XYZ="-0.00135 0 0.12012" ./fr3 up real                 # real arm: set BOTH by hand
```

On the **real arm**, Desk must know the new end effector too: the robot compensates the hand's gravity with Desk's numbers, not with ours. In Desk, Settings > End Effector, a custom end effector (or the Franka Hand preset edited) with:

| Field | Value |
|---|---|
| Mass | 0.777 kg |
| Centre of mass (flange frame) | x -0.0059, y -0.0035, z 0.0286 m |
| Inertia about the centre of mass (flange frame) | Ixx 0.00095, Iyy 0.00251, Izz 0.00176, Ixy 0.00019, Ixz -0.00001, Iyz 0.00002 kg m² |
| Flange to TCP ("F_T_EE") | translation x -0.00095, y 0.00095, z 0.12012 m; rotation as the Franka Hand preset (-45 deg about z). The stock hand's preset is 0, 0, 0.1034 m: the fin-ray TCP is 16.7 mm further out and centred between the pads |

The masses come from the gripper team's CAD (fingers 10 g each, holder 27 g, D405 58 g on the Franka Hand); weigh the real assembly if you can and
correct the mass. Desk's TCP is for Desk's own displays and the robot's Cartesian frame (the external wrench in the stiffness frame); our controllers use `FR3_TCP_XYZ`, so keep the two the same.

A play scene built on it works too: `python3 tools/sim_scene.py --objects peg --model v9f`, then `FR3_SCENE=scene_play.xml ./fr3 up mujoco --rviz` (`./fr3` recognises the custom gripper from the model file the scene includes, not only from the scene's name).

Notes: the fin-ray tips are 25 mm beyond the TCP (the stock tips 9 mm), so leave more room above a surface (a fast 8.5 cm drop to 3.5 cm above a
table undershoots by 10 mm and touches it with the tips). The gripper's widths are as the stock hand's (0 closed to 0.08 m open). The camera holder
and the fingers were placed against photos of the real gripper (the gripper team's URDF had them a few mm off).

Two switches in the model file's `<custom>` block, read by the simulator: `link_side_torque` (1 = report the torque after the gearbox: motor torque minus friction, damping and rotor inertia) and `command_delay_steps` (N = each torque command acts N physics steps late: v4 1 step of 2 ms, v5 2 steps of 1 ms). The solver setting `noslip_iterations="5"` keeps the arm from creeping under friction; the integrator is `implicitfast`. The gravcomp scenes add `gravcomp="1"` on every body and `actuatorgravcomp="true"` on the joints. The home pose (`READY_Q`) is 0, -45°, 0, -135°, 0, 90°, 45°; the test position `READY_POS` is `0.40 0 0.45` m. The friction numbers are tuned for MuJoCo's soft friction constraint; do not copy them to another simulator as measured values.

**Safety limits** (`config/lab_config.py`; the scripts refuse a target outside the workspace or a speed above the cap). Since 2026-11-27 `sim` and `real` are the same, so a test written in the sim runs unchanged on the arm:

| Limit | `sim` and `real` | `heat` (only `19_heat_cycle.py`) |
|---|---|---|
| workspace (`WORKSPACE`) | a radius range around the base axis (`r_min`, `r_max`), an azimuth range, a z range, and at most `reach` from the shoulder; the numbers in use: `python3 tools/ws_points.py show`; whether the arm reaches all of it (hand down, joint ranges, self-collision, table): `tools/ws_from_limits.sh check`. The tests and the lab-day checks compute their points from it (`tools/ws_points.py`), so it can be tuned freely | the same |
| default target speed `lin_speed` | 0.05 m/s | 0.25 m/s |
| default rotation speed `ang_speed` | 0.25 rad/s | 0.45 rad/s |
| speed cap `max_lin_speed` | 0.10 m/s | 0.30 m/s |
| acceleration cap `max_accel` (scripts refuse a path that needs more) | 0.4 m/s² | 0.8 m/s² |
| corner velocity jump `max_corner_jump` | 0.05 m/s | 0.30 m/s (the heat script stops at every waypoint) |
| stiffness ceiling (`STIFFNESS_CEILING`; `setk` refuses above, the gate trips above) | 900 / 60 for scripts, 900 / 30 under VR | the same |

Only script 19 uses the `heat` profile (`lab_config.use_profile("heat")`). **Joint limits** (`HEAT_GUARD` in the same file, used by script 19 and the safety gate; placeholders until checked against Desk's Watchman): speed 2.62 rad/s (joints 1 to 4), 5.26 (5 and 7), 4.18 (6), of which 70 % is allowed; the model's joint ranges minus 0.10 rad; script 19 also stops at 0.20 rad between a joint and its target.

**Constants every script shares** (`config/lab_config.py`):

| Constant | Value |
|---|---|
| test position `READY_POS` | 0.307, 0.00, 0.487 m, hand pointing down: the TCP at `READY_Q`, where script 08 leaves the arm (before 2026-12-03 it was 0.40, 0.00, 0.45); the VR home button goes here too |
| home pose `READY_Q` | 0, -45°, 0, -135°, 0, 90°, 45° |
| frames and topics | base frame `base`, tool frame `fr3_hand_tcp`, joint states `franka/joint_states`, joint names `fr3_joint1` to `fr3_joint7` |
| `PUBLISH_HZ` (how fast scripts stream targets) | 50 Hz |
| `LOG_HZ` (the `--log` rate) | 100 Hz |
| `rec` rate | 1000 Hz (`--period S`: one row every S seconds), flushed to disk every 2 s |
| `SETTLE_S` (wait at each waypoint before measuring) | 3.0 s |
| folders | logs `data/logs`, data `data`, samples `examples` (change with `FR3_LOG_DIR`, `FR3_DATA_DIR`) |

**Timings built into the scripts:** connecting waits up to 10 s for the robot. Switching to a controller does: hold the pose, wait 0.3 s, switch, wait 0.5 s, check with `ros2 control` (up to 30 s), wait 0.5 s, hold again. On Ctrl+C or an error the hold target is published for 0.3 s, then the script exits. A second Ctrl+C during that is ignored.

**VR defaults** (`./fr3 vr`, the files in `tools/`):

| Setting | Default |
|---|---|
| position scale, rotation scale (`--pos`, `--rot`) | 0.5, 0.2 (the handler itself defaults to 0.5 and 0.5, the launcher sets 0.2) |
| handler | `vr_teleop_clamped.py` (`--unclamped`: `vr_teleop.py`) |
| clutch: hold the right grip (`press_middle`) above | 0.5 |
| headset pose older than this drops the clutch (`stale_after`) | 0.3 s |
| target rate | 50 Hz |
| target may lead the real hand pose by (`max_lead`, `max_rot_lead`) | 0.03 m and 0.10 rad (set by the launcher; the handler's own defaults are 0.15 m and 0.5 rad) |
| largest tilt of the hand from straight down (`max_tilt_deg`) | 20°; the clamped handler shrinks it to 8° within 0.05 m of the workspace edges (`edge_tilt_deg`, `edge_margin`) |
| home button | the upper button (B or Y), goes to `READY_POS` at the mode's default speeds |
| Franka Hand: toggle with the right index trigger (`press_index`) above | 0.7, at most one press per 0.6 s; grasp width 0.0 m, force 20 N, speed 0.05 m/s, tolerance 0.01 / 0.08 m; open to 0.08 m at 0.1 m/s. Start with `GRIPPER=0` to skip the hand handler |
| endpoint port | 10000 |
| `./fr3 scale` limits | at most 1.0 for the position scale and for the rotation scale |

**Command defaults.** Most commands take an optional mode first and default to `sim` (`down`, `logs`, `shell`, `run`, `monitor`, `setk`, `gate`, `rec`, `scale`, `vr`, `ros2`, `exec`, `ctl`); `up` needs a mode, and `gripper` defaults to **real**. `./fr3 ctl` with no verb lists the controllers (`CTL_TIMEOUT` 10 s for `ros2` calls). `./fr3 rec` needs a name and the seconds. `./fr3 cmp` compares all rows unless you give `--tag`; `./fr3 cmp-all` uses the gains tag `k300_15` (`GAINS=...` to change it). `./fr3 urdf` writes to `data/urdf/`.

**Environment variables the tools read** (besides the ones in section 5):

| Variable | Default | What it does |
|---|---|---|
| `FR3_LOG_DIR`, `FR3_DATA_DIR` | `data/logs`, `data` | where logs and data files go |
| `GAINS` | `k300_15` | gains tag for `./fr3 cmp-all` |
| `CMP_A`, `CMP_B` | `sim`, `real` | which two modes `./fr3 cmp` compares (`CMP_B=sim` compares sim with sim) |
| `CTL_TIMEOUT` | 10 | seconds before a `ros2` call through `./fr3 ctl` is stopped |
| `VR_IP`, `POS`, `ROT`, `VR_TELEOP`, `GRIPPER` | first address of `hostname -I`, 0.5, 0.2, `vr_teleop_clamped.py`, 1 | the VR launcher's settings (the `--ip`, `--pos`, `--rot`, `--unclamped` options override them) |
| `CRISP_LAB_NO_VERIFY` | 0 | 1 skips the check that the right controller is active after a switch |
| `CRISP_LAB_READ_LIST` | 0 | 1 uses crisp_py's own controller switch when the controller list can be read |
| `CRISP_LAB_FAKE_DEADBAND_MM`, `CRISP_LAB_FAKE_DEADBAND_DEG` | 1.0, 1.0 | the dead band of the fake robot in `./fr3 run fake` |
| `ASU_FR3_ALLOW_GRAVITY_MISMATCH` | unset | 1 turns the launch guard's refusal into a warning, in the simulator modes only, never on the real arm |

## 7. How to change a default

Which folders your edits reach without a rebuild: `config/`, `models/`, `scripts/`, `tools/`, `bin/` and `data/` are mounted into the container from your copy, so an edit is used at the next start (scripts and tools: at the next run). `packages/`, `examples/` and the `Dockerfile` are baked into the image: after editing those run `./fr3 build`.

| You want to change | How | When it takes effect |
|---|---|---|
| a script's arguments (speed, position, duration, joint, ...) | add the flag: `./fr3 run 01 --pos 0.45 0.2 0.45 --duration 10`. `./fr3 run fake 01 --help` prints every flag of script 01 without a stack | that run |
| the default speeds, the home pose, the logging rate | edit `config/lab_config.py` (`LIMITS` for the speeds and caps, `READY_POS`, `READY_Q`, `LOG_HZ`, ...) | the next script run |
| the Cartesian stiffness, live | `./fr3 setk [mode] 300 15` (k_pos in N/m, k_rot in N m/rad) | at once; lost when the stack restarts |
| any other controller parameter, live | `./fr3 ros2 [mode] param set /cartesian_impedance_controller <name> <value>`, for example `task.k_pos_x 300.0`, `use_friction false`, `filter.target_pose 0.5`. Numbers with a decimal point (`300.0`, not `300`). List them with `./fr3 ros2 [mode] param list /cartesian_impedance_controller`, read one with `param get`. The joint controller is `/joint_impedance_controller` (for example `nullspace.stiffness 5.0`) | at once; lost when the stack restarts |
| a controller parameter for good | edit the file of the mode in `config/` (`controllers.yaml` for sim, `controllers_gravity.yaml` for isaac, `controllers_real.yaml` for real), then `./fr3 down` and `./fr3 up <mode>`. Another file for one start: `CONTROLLERS_FILE=name.yaml ./fr3 up sim` | the next start |
| the simulated arm (friction, armature, mass) | edit a model in `models/` (`fr3_fric_gravcomp_v8f.xml` is the sim default; `v8` is the same arm without fingers); a change worth keeping goes into a new file (`v9`) with its own scene. Another scene for one start: `FR3_SCENE=name.xml ./fr3 up sim`; for good: `scene_for` in `./fr3`. The launch refuses a scene and controllers file that would compensate gravity twice or not at all | the next start |
| the workspace (sim and real) | edit `WORKSPACE` in `config/lab_config.py` (radius, azimuth, z, reach; the comment above it says where each number came from), or let `tools/ws_from_limits.sh fit --write` set the largest one the arm reaches with the hand down inside its joint ranges (`--fix az_min_deg=-90,az_max_deg=90,z_min=0.035` keeps numbers you choose, e.g. for fixtures; `--help`) | the next script run; the gate at the next stack start |
| a safety gate limit | edit `GATE` in `config/lab_config.py`; tighter for one session: `./fr3 ros2 param set /safety_gate <name> <value>` | the next stack start; live: at once |
| ports, domain, image name, RViz profile, robot address | a line in `.env` (copy `.env.example`), see section 5 | the next start |
| the VR scales | `./fr3 scale [mode] --pos 0.5 --rot 0.3` while it runs, or `--pos` and `--rot` when starting it | at once |

## 8. Recording a terminal session

`./fr3 rec` and `--log` record **data**. To keep what the terminal printed (errors, the checklist, the script's own summary), record the text:

| What | Command |
|---|---|
| Whole session: everything typed and printed, in one file | `script -q -f data/logs/terminal_$(date +%Y%m%d_%H%M%S).txt` — everything after this is recorded; type `exit` to stop |
| The stack's own log (it is gone after `./fr3 down`) | `ROBOT_IP=<ip> ./fr3 up real 2>&1 \| tee -i data/logs/stack_real_$(date +%Y%m%d_%H%M%S).log` |
| A running stack's log, from now on | `./fr3 logs real 2>&1 \| tee -i data/logs/stack_real_$(date +%Y%m%d_%H%M%S).log` |
| Catch the moment of a communication error live | `./fr3 logs real \| grep --line-buffered -iE "communication\|overrun\|reflex"` |
| Take the colour codes out of a saved file | `sed 's/\x1b\[[0-9;]*m//g' data/logs/stack_real_<time>.log > clean.log` |

Use `tee -i`, not plain `tee`: Ctrl+C goes to the whole pipe, and without `-i` `tee` can quit before the stack's last lines (the shutdown messages, often the interesting ones) are written. The file fills as the stack runs; follow it from another terminal with `tail -f <file>`. This file holds only the stack's output; what a script prints in another terminal goes into the `script` file, or add `2>&1 \| tee -i data/logs/run_01.txt` to that run.

Start `script` first when you sit down (one terminal for the whole lab day), start the stack with `tee` in the next terminal, and run `./fr3 rec` for the data. Name the files with the date: nobody remembers which run is which a week later. All of these go into `data/logs/`, which is never shared.

## 9. Where things end up

- Logs of your runs: `data/logs/` (created on your machine, never shared).
- Waypoint files you make: `data/` (`./fr3 run 02 --file my_points.csv` finds them there). Samples: `examples/`.
- Exported URDF: `data/urdf/`.
- Comparison plots: `data/logs/cmp/`; figures from script 12: `data/logs/figures/`.
- Your own changes to `scripts/`, `tools/`, `config/`, `models/`, `bin/` are used immediately: the stack reads these folders from your copy, no rebuild needed.

## 10. If something goes wrong

- `./fr3 logs` shows the stack's output; `./fr3 run 00` shows what is running.
- "no script numbered N": the message lists the numbered scripts.
- `./fr3 setk` or `./fr3 ros2 ... param ...` says "Node not found" or "FAILED to set", although the stack is running (the monitor and `./fr3 ctl` work): the ROS daemon inside the container went stale. Reset it and try again: `./fr3 exec <mode> ros2 daemon stop` (for example `./fr3 exec isaac ros2 daemon stop`).
- Nothing moves although a script runs: `./fr3 gate status`. `TRIPPED`: read the reason, fix it, `./fr3 gate reset`. No status: the gate is not running (stack log: `[gate]`); restart the stack.
- A script says another controller is active: `./fr3 ctl` lists them.
- The gate TRIPPED with "external load: force ... N": the force estimate at the hand passed `GATE["force_trip"]` (15 N per axis) or a joint's external torque passed `ext_torque_trip` (15 N m), 3 samples in a row (30 ms filter). The gate stops first so the real arm's own collision reflex (20 N; 11-29) never fires; the target is moved to where the hand is, so the arm stops pushing. Fix the cause, `./fr3 gate reset`. Lower the limit for a run: `./fr3 ros2 param set /safety_gate force_trip 10` (lower only; `config/lab_config.py` sets it, never above 20).
- `./fr3 gripper mujoco ...` fails with "no simulated hand": the stack runs a model without fingers (v8, v4: `FR3_SCENE` set); start it without `FR3_SCENE` (v8f) or with the play scene.
- Real arm: the user stop stays in your hand, always.

## 11. Sharing the topics with another computer on the same network

Another computer can list and read the stack's topics when three things match: it can reach your computer over the network (same LAN, wired is the safest; Wi-Fi often blocks the discovery traffic), it uses the same `ROS_DOMAIN_ID` (101 for `real`, 100 for `sim` and `isaac`), and it uses the same RMW as your stack. Your stack uses the RMW it was started with, so choose first, then start it.

**Check which RMW your running stack uses** (it only prints a variable):

```bash
./fr3 exec real printenv RMW_IMPLEMENTATION
```

`rmw_fastrtps_cpp` is Fast DDS, `rmw_cyclonedds_cpp` is Cyclone. The default is Cyclone, pinned to the `lo` interface, which means other computers cannot see it. If you see the line `selected interface "lo" is not multicast-capable` when you run a `./fr3` command, you are on Cyclone with `lo`.

### With Fast DDS (tested)

On your computer, start the stack with it:

```bash
RMW=fastdds ./fr3 up real
```

On the other computer, with ROS 2 Jazzy installed:

```bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=101
unset ROS_LOCALHOST_ONLY
ros2 topic list
```

Or with this repository's image (no `up`, only a tool command):

```bash
RMW=fastdds ROS_DOMAIN_ID=101 ./fr3 ros2 real topic list
```

### With Cyclone

**1. Your computer (the stack).** Start the stack on a real network interface instead of `lo` (find its name with `ip -br addr`, for example `enp3s0`):

```bash
RMW=cyclone ROS_NETWORK_INTERFACE=enp3s0 ./fr3 up real
```

Check that it took the interface (it prints the file Cyclone reads and the interface in it):

```bash
./fr3 exec real bash -c 'echo $CYCLONEDDS_URI; echo $ROS_NETWORK_INTERFACE'
```

**2. The other computer: install Cyclone for ROS 2.** The stack runs ROS 2 Jazzy; use Jazzy there too (a different ROS 2 version may not exchange every message: not tested here).

```bash
sudo apt update
```

```bash
sudo apt install ros-jazzy-rmw-cyclonedds-cpp
```

**3. The other computer: a Cyclone settings file.** Save this as `~/cyclone.xml`, with that computer's OWN interface name (from `ip -br addr`) in place of `wlp2s0`. It is the same as the stack's `config/cyclone_config.xml`:

```xml
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain>
    <General>
      <AllowMulticast>true</AllowMulticast>
      <Interfaces>
        <NetworkInterface name="wlp2s0" />
      </Interfaces>
    </General>
    <Discovery>
      <ParticipantIndex>none</ParticipantIndex>
    </Discovery>
  </Domain>
</CycloneDDS>
```

**4. The other computer: point ROS 2 at Cyclone and the file, then list the topics:**

```bash
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$HOME/cyclone.xml
export ROS_DOMAIN_ID=101
unset ROS_LOCALHOST_ONLY
ros2 daemon stop
ros2 topic list
```

(`ros2 daemon stop` throws away an old discovery daemon that still runs with the previous settings.) To keep the settings, add the `source` and the three `export` lines to that computer's `~/.bashrc`. Use `ROS_DOMAIN_ID=100` for a `mujoco` or `isaac` stack.

**5. If nothing shows up although both use Cyclone on the same domain:** the network probably drops multicast (common on Wi-Fi and managed networks). Then switch both sides to unicast discovery, where each side is told the other's address:
- the other computer's `~/cyclone.xml`: `<AllowMulticast>false</AllowMulticast>`, and in `<Discovery>` replace `<ParticipantIndex>none</ParticipantIndex>` with `<ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>30</MaxAutoParticipantIndex><Peers><Peer address="IP_OF_YOUR_COMPUTER"/></Peers>`;
- your stack: a copy of `config/cyclone_isaac.xml` (that file already uses unicast) with `<Peer address="IP_OF_THE_OTHER_COMPUTER"/>` in place of `localhost`, saved as for example `config/cyclone_lan.xml`, and the stack started with it: `RMW=cyclone ROS_NETWORK_INTERFACE=enp3s0 CYCLONE_CONFIG=cyclone_lan.xml ./fr3 up real`.

This unicast variant is not tested between two computers here (it is the set-up that made our container and Isaac Sim find each other on one machine).

### Notes

- Some topics use message types from packages that a plain ROS 2 install may not have (the controller introspection topics, for example). The topic is listed but cannot be printed. This repository's image has them.
- Allow UDP between the two computers in the firewall. If the list stays empty on Wi-Fi, use a cable.
- Anyone on the same domain can also publish to the arm's topics (`/target_pose` and the others). Tell the other person to use only `topic list`, `echo`, `hz` and `info`, and never to run `pub`, `./fr3 setk`, `./fr3 vr` or `./fr3 up` on that domain. To share data without that risk, send a recording from `data/logs/`.
- Set `RMW` in `.env` (section 5) to make your choice permanent.
