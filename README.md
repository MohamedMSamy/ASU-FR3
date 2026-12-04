# ASU-FR3

CRISP Cartesian impedance controllers for the Franka FR3 (ROS 2 Jazzy, ros2_control) in **one Docker image**, with MuJoCo models calibrated against the real arm, a controller interface for Isaac Sim, and a real-arm mode on franka_hardware (libfranka).

```bash
./fr3 build           # once
./fr3 up sim          # start the simulated arm
./fr3 run 01          # run script 01 (hold a pose) in the running stack
./fr3 down            # stop
```

Full reference (every command, every script, every argument): [docs/GUIDE.md](docs/GUIDE.md). `./fr3 --help` lists the commands.

## Why this exists

Running the CRISP controllers used to mean several repositories, a pixi environment, a pile of launch files and a lot of tribal knowledge. This project replaces that with one image and one command:

- **One image, three modes.** `sim` (MuJoCo), `isaac` (controllers only, Isaac Sim exchanges joint states and efforts over ROS topics) and `real` (the physical FR3). The same controllers, gains files and scripts run in all three.
- **Built for people who just want the controller.** `./fr3 up`, `./fr3 run 01`, `./fr3 down`. No ROS workspace to build, no environment to activate, no launch files to read.
- **Numbered scripts.** Twenty-two ready-made scripts (`00` status check to `20` joint friction ramps, plus `08.1`): hold a pose, follow waypoints, trace circles and figure-8s, measure friction dead bands, sweep a joint and fit it, compare sim with real, run timed heat-up protocols with pit-stops for temperature readings, drag the hand in RViz, home the arm. Each documents every argument and prints its own `--help`.
- **Safety by default.** A safety box and speed caps in every script, a checklist and a confirmation before anything touches the real arm, a stack that always leaves the arm holding its pose when a script ends or you press Ctrl+C, and a launch-time guard that refuses a double-counted gravity setup.

## What was built

- **A reproducible image** pinning CRISP v2.4.1, franka_ros2 v3.0.0 and ROS 2 Jazzy, with a CLI (`./fr3`) over docker compose: start, stop, run, monitor, record, compare, live stiffness changes, URDF export.
- **MuJoCo models fitted to the real arm.** Measured on the physical FR3 over several lab days: joint friction (slow ramps, dwell staircases), joint inertia (sine sweeps), the control delay, holds and moving paths. An optimiser then fitted the friction, rotor inertia and damping of all 7 joints against the recorded runs (a fast offline replay of the stack made that practical), with runs held out. Result (default model `v8f`): 196 of 261 checks against the recorded real tests pass (the first model: 178), 69 of 91 joint tests (first model 45). Hold error at 300 / 600 / 900 N/m: 17.1 / 8.8 / 5.9 mm in the sim against 16 to 17 / 8.1 to 8.6 / 4.5 mm on the real arm. Not an exact copy: the sim is more repeatable than the real arm and does not reproduce its static-friction history, and the break-away checks still fail.
- **A safety gate** between every program and the controllers: workspace from the arm's joint limits, speed and lead limits, whole-trajectory checks before a move, a force trip below the robot's own 20 N reflex.
- **The custom fin-ray gripper** (`v9f`): the team's TPU fingers, camera holder and D405 in the simulation, the robot description and RViz (`FR3_SCENE=scene_fric_gravcomp_v9f.xml`; the real-arm settings are in the guide).
- **Two opt-in controller experiments, sim-tested only, off by default:** a hold integrator in the gate (hold error 5.9 to 0.15 mm at 900 N/m) and the controller's OSC mode (better position tracking in the sim, but its orientation hold is not solved yet). Neither has run on the real arm.
- **Start-up lock.** The simulated arm no longer falls at launch or sags when controllers switch: gravity is on and the simulator compensates it, and the reported torques include gravity like the real arm's.
- **Gravity guard.** Exactly one party may compensate gravity (the simulator, the controllers or libfranka). The launch refuses any other combination, and refuses a gravity-compensating controllers file on the real arm outright.
- **Isaac Sim interface.** Joint states in, effort commands out, over named topics, with Cyclone DDS (unicast file included) or Fast DDS, plus a MuJoCo stand-in that plays the part of Isaac Sim for testing our side.
- **Real-arm tooling.** A safety checklist, a hand-guiding waypoint recorder, a gripper command, a live monitor, a 1 kHz recorder, and sim-versus-real log comparison.
- **VR teleoperation** with a Quest 2 headset (the headset app comes from the official store; the receiving side is ours).
- **Documented behaviour.** The sim-versus-real differences, the controller's limits and the open problems were measured and written down instead of hidden (the longer write-ups are internal and not part of this repository).

## Status

| Mode | State |
|---|---|
| `sim` | Works, fitted to the real arm (see above): holds, start-up, gravity and tracking agree closely on the recorded tests; torques of the wrist joints agree within the measurement noise. Not an exact copy (static-friction history, break-away). The real arm's wrist oscillation at high damping is not reproduced. |
| `isaac` | Our side is complete (topics, DDS options, gravity handling, stand-in). It has not been run against a real Isaac Sim session yet. Until the Isaac scene stops applying gravity to the robot's bodies, the arm can still fall at launch and sag when controllers switch. |
| `real` | Tested on a physical FR3 in the lab (holds, dead bands, sweeps, gains). One known fault: a `communication_constraints_violation` right after a homing move finishes, cause not found yet. Whether libfranka already compensates motor friction is also open. Use it with the user stop in your hand, as with any robot code. |

## What is in this folder

| Folder      | Contents                                                                          |
| ----------- | --------------------------------------------------------------------------------- |
| `scripts/`  | the numbered scripts and their helper modules                                     |
| `tools/`    | the live monitor and the VR tools                                                 |
| `bin/`      | the helpers behind the `./fr3` commands                                           |
| `config/`   | controller gains files, DDS files, RViz profiles, safety limits (`lab_config.py`) |
| `models/`   | MuJoCo models and scenes, URDF, meshes                                            |
| `packages/` | the ROS 2 packages (launch files, simulator plugin)                               |
| `examples/` | sample waypoint files                                                             |

## Built on

[CRISP controllers](https://github.com/utiasDSL/crisp_controllers) and crisp_py (TUM LSY), franka_ros2 and libfranka (Franka Robotics), MuJoCo and the MuJoCo Menagerie FR3 model (Google DeepMind), ros_tcp_endpoint (Unity) and quest2ros. Licences and notices: `LICENSE` and `NOTICE`.
