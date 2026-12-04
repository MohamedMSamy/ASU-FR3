"""lab_config.py  --  EDIT ME.

Settings shared by every script in scripts/.  Nothing here talks to ROS,
so you can change it freely.  Scripts pick the "sim" or "real" column of LIMITS
from the CRISP_LAB_MODE environment variable, which ./fr3 run sets for you
(sim for mujoco and isaac, real for real).
"""
import os
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

# ----------------------------------------------------------------------------
# Where things live
# ----------------------------------------------------------------------------
# Inside the image this file may be loaded from /ws_override/config, so the root comes from ASU_FR3_DIR (default /opt/asu_fr3).
# Logs go to FR3_LOG_DIR and your own files (waypoint CSVs ...) to FR3_DATA_DIR, both in ./data on the host.
LAB_ROOT = Path(os.environ.get("ASU_FR3_DIR", str(Path(__file__).resolve().parent.parent)))
DATA_DIR = Path(os.environ.get("FR3_DATA_DIR", str(LAB_ROOT / "data")))
LOG_DIR = Path(os.environ.get("FR3_LOG_DIR", str(DATA_DIR / "logs")))
EXAMPLES_DIR = LAB_ROOT / "examples"


def find_data_file(name):
    """A relative file name means: ./data/<name> if it exists, else the shipped examples/<name>, else ./data/<name>."""
    p = Path(name)
    if p.is_absolute() or p.exists():
        return p
    for d in (DATA_DIR, EXAMPLES_DIR):
        if (d / p).exists():
            return d / p
    return DATA_DIR / p

# "sim" or "real".  Set by ./fr3 run (real only for the real mode).  Defaults to sim.
MODE = os.environ.get("CRISP_LAB_MODE", "sim")

# ----------------------------------------------------------------------------
# Names that must match controllers.yaml and the URDF (fr3 description)
# ----------------------------------------------------------------------------
JOINT_NAMES = [f"fr3_joint{i}" for i in range(1, 8)]
BASE_FRAME = "base"
TARGET_FRAME = "fr3_hand_tcp"
JOINT_STATE_TOPIC = "franka/joint_states"          # remapped by franka.launch.py
CARTESIAN_CONTROLLER = "cartesian_impedance_controller"
JOINT_CONTROLLER = "joint_impedance_controller"

# ----------------------------------------------------------------------------
# Reference poses
# ----------------------------------------------------------------------------
# Franka "ready" joint configuration (same as the srdf group_state "ready").
READY_Q = np.array([0.0, -np.pi / 4, 0.0, -3 * np.pi / 4, 0.0, np.pi / 2, np.pi / 4])

# Hand pointing straight down.  Quaternion in scipy order (x, y, z, w).
DOWN = Rotation.from_quat([1.0, 0.0, 0.0, 0.0])

# Default Cartesian start point for the tests and the VR home button (base frame, m): the TCP at READY_Q, hand DOWN.
# The VR reset gets there through the Cartesian controller, so the joint posture there is not guaranteed to be READY_Q.
READY_POS = np.array([0.307, 0.00, 0.487])

# ----------------------------------------------------------------------------
# Safety limits.  The scripts REFUSE to command anything outside the workspace, and cap speeds.
# ----------------------------------------------------------------------------
# WORKSPACE: one region for sim and real, radial because the arm's reach is round: a slice of a thick ring around the base axis
# (radius r = sqrt(x^2 + y^2), azimuth atan2(y, x), height z) cut by a sphere (reach) around 'shoulder'. r_min, azimuth and z_min
# are chosen; the rest is the largest such region the arm reaches with the hand down inside its joint ranges, without hitting
# itself or the table (from tools/ws_from_limits.sh; `tools/ws_from_limits.sh check` verifies it after an edit).
# Used by the scripts (check_bounds), the VR clamp handler and the safety gate, in every mode.
WORKSPACE = dict(
    r_min=0.24, r_max=0.778,
    az_min_deg=-75.0, az_max_deg=75.0,
    z_min=0.035, z_max=0.71,
    shoulder=np.array([0.0, 0.0, 0.080]), reach=0.778,
)


def workspace_violation(p, ws=None):
    """'' if p (base frame, m) is inside the workspace, else what it breaks (for messages)."""
    w = ws or WORKSPACE
    x, y, z = (float(v) for v in p)
    r, az = float(np.hypot(x, y)), float(np.degrees(np.arctan2(y, x)))
    bad = []
    if r < w["r_min"] - 1e-9 or r > w["r_max"] + 1e-9:
        bad.append(f"radius {r:.3f} outside {w['r_min']}..{w['r_max']}")
    if az < w["az_min_deg"] - 1e-6 or az > w["az_max_deg"] + 1e-6:
        bad.append(f"azimuth {az:.1f} deg outside {w['az_min_deg']}..{w['az_max_deg']}")
    if z < w["z_min"] - 1e-9 or z > w["z_max"] + 1e-9:
        bad.append(f"z {z:.3f} outside {w['z_min']}..{w['z_max']}")
    d = float(np.linalg.norm(np.asarray(p, float) - w["shoulder"]))
    if d > w["reach"] + 1e-9:
        bad.append(f"{d:.3f} m from the shoulder, reach {w['reach']}")
    return "; ".join(bad)


def clamp_to_workspace(p, ws=None):
    """The nearest-ish point inside the workspace: r, azimuth and z clamped, then pulled towards the shoulder onto the reach sphere."""
    w = ws or WORKSPACE
    q = np.asarray(p, dtype=float).copy()
    for _ in range(3):
        r = float(np.hypot(q[0], q[1]))
        az = float(np.clip(np.degrees(np.arctan2(q[1], q[0])), w["az_min_deg"], w["az_max_deg"]))
        r = float(np.clip(r, w["r_min"], w["r_max"]))
        q = np.array([r * np.cos(np.radians(az)), r * np.sin(np.radians(az)), float(np.clip(q[2], w["z_min"], w["z_max"]))])
        v = q - w["shoulder"]
        d = float(np.linalg.norm(v))
        if d > w["reach"]:
            q = w["shoulder"] + v * (w["reach"] / d)
        if not workspace_violation(q, w):
            break
    return q


def workspace_margin(p, ws=None):
    """Distance [m] from p to the nearest workspace face (negative outside); azimuth faces measured as arc length at p's radius."""
    w = ws or WORKSPACE
    x, y, z = (float(v) for v in p)
    r, az = float(np.hypot(x, y)), float(np.arctan2(y, x))
    d = float(np.linalg.norm(np.asarray(p, float) - w["shoulder"]))
    return min(r - w["r_min"], w["r_max"] - r, r * (az - np.radians(w["az_min_deg"])), r * (np.radians(w["az_max_deg"]) - az),
               z - w["z_min"], w["z_max"] - z, w["reach"] - d)


def workspace_box(ws=None):
    """Axis-aligned box around the workspace (for drawings and old code that wants a box); the workspace itself is NOT this box."""
    w = ws or WORKSPACE
    a = np.radians(np.linspace(w["az_min_deg"], w["az_max_deg"], 200))
    xs = np.concatenate([w["r_min"] * np.cos(a), w["r_max"] * np.cos(a)])
    ys = np.concatenate([w["r_min"] * np.sin(a), w["r_max"] * np.sin(a)])
    return np.array([xs.min(), ys.min(), w["z_min"]]), np.array([xs.max(), ys.max(), w["z_max"]])


def _check_workspace(w):
    """Impossible WORKSPACE numbers (a typo) must stop everything at start with a clear message, not make the clamp behave strangely."""
    bad = []
    try:
        r0, r1, a0, a1, z0, z1, reach = (float(w[k]) for k in ("r_min", "r_max", "az_min_deg", "az_max_deg", "z_min", "z_max", "reach"))
        sh = np.asarray(w["shoulder"], dtype=float).reshape(3)
    except Exception as exc:  # noqa: BLE001
        return [f"WORKSPACE needs r_min, r_max, az_min_deg, az_max_deg, z_min, z_max, reach and shoulder (x, y, z) ({exc})"]
    if not 0.0 <= r0 < r1:
        bad.append(f"r_min {r0} must be >= 0 and below r_max {r1}")
    if not -180.0 < a0 < a1 < 180.0:
        bad.append(f"azimuth {a0}..{a1} deg must be increasing and inside -180..180")
    if not z0 < z1:
        bad.append(f"z_min {z0} must be below z_max {z1}")
    if reach <= 0.0:
        bad.append(f"reach {reach} must be positive")
    elif not bad:
        zs = np.linspace(z0, z1, 60)
        room = np.sqrt(np.clip(reach ** 2 - (zs - sh[2]) ** 2, 0.0, None))      # the largest radius the reach sphere allows at each height
        if not np.any(np.minimum(room, r1) > r0 + 0.01):
            bad.append(f"the reach sphere ({reach} m around {sh.tolist()}) leaves no room between r_min {r0} and r_max {r1} at any height")
        elif workspace_violation(READY_POS, w):
            bad.append(f"the test position READY_POS {READY_POS.tolist()} is outside it ({workspace_violation(READY_POS, w)})")
    return bad


_bad = _check_workspace(WORKSPACE)
if _bad:
    raise ValueError("lab_config.py: WORKSPACE is not possible: " + "; ".join(_bad) + ". Fix the numbers (nothing will run until then).")


# ----------------------------------------------------------------------------
# STIFFNESS CEILINGS: k_pos [N/m], k_rot [N m/rad] of the cartesian_impedance_controller. VR streams at most k_rot 30 (k_rot 60
# under VR drove the wrist into the real arm's velocity reflex), scripts at most 60. `./fr3 setk` refuses above the "scripts" row;
# the safety gate trips if a VR publisher is live with k_rot above the "vr" row. Raise only here (recorded in git and every log JSON).
# ----------------------------------------------------------------------------
# osc: the row the gate uses while the controller runs in OSC mode (use_operational_space true). There the gains act on the operational-space mass, and the
# rotational mass is small, so a held orientation needs a large k_rot, but the controller itself clamps k_rot at variable_max_stiffness.rotational
# (default 60, the parameter's own bound is 100): 100 is the most that can be asked for.
STIFFNESS_CEILING = dict(scripts=(900.0, 60.0), vr=(900.0, 30.0), osc=(900.0, 100.0))

# ----------------------------------------------------------------------------
# SAFETY GATE (tools/safety_gate.py; archive/docs/SAFETY_GATE.md). The controllers listen on target_pose_safe / target_joint_safe;
# only the gate publishes there. Same numbers in every mode.
# ----------------------------------------------------------------------------
# The real arm's collision reflex (a hand push stopped it with cartesian_reflex at Fx 20 N): the gate's force trips must stay
# below these. The joint value is not measured: libfranka's examples use 20 N m.
REFLEX_FORCE = 20.0     # N, per axis
REFLEX_TORQUE = 20.0    # N m, per joint

GATE = dict(
    max_lead_pos=0.05,       # m: target at most this far from the measured TCP (force <= k_pos x 0.05: 45 N at 900, 15 N at 300)
    max_lead_rot=0.35,       # rad: the same for the orientation (the controller clips at 0.5)
    max_lin_speed=0.45,      # m/s: the output target moves at most this fast (any step becomes a ramp). Must be >= the fastest
                             # LIMITS profile, or the gate throttles it and script 19's lag guard stops the run
    max_ang_speed=1.0,       # rad/s
    max_lin_decel=1.5,       # m/s^2: the output slows down at most this hard as it reaches a target that stands still (no full-speed arrival)
    max_joint_lead=0.25,     # rad: joint target at most this far from the measured joint
    joint_margin=0.10,       # rad: joint targets kept this far inside the joint range (HEAT_GUARD joint_lower/upper)
    joint_speed_fraction=0.70,   # TRIP when |dq| of any joint passes this fraction of its limit (HEAT_GUARD joint_speed_limit), 3 samples
    trip_margin=0.015,       # m: TRIP when the measured TCP is this far outside the workspace (a push, a fault)
    joint_trip_margin=0.05,  # rad: TRIP when a MEASURED joint comes this close to its hard range (before the robot's own reflex)
    force_trip=15.0,         # N: TRIP when the external force estimate (franka_robot_state_broadcaster, stiffness frame) passes this
                             # on any axis, 3 samples in a row. Must stay below REFLEX_FORCE so the gate stops before the arm's reflex.
                             # Can be lowered at run time (the gate's ROS parameter, lower only). The sim fills it from MuJoCo's contacts
    ext_torque_trip=15.0,    # N m: the same for the external torque estimate of any joint (below REFLEX_TORQUE)
    ext_filter_s=0.03,       # s: low-pass on both estimates before the trip test; the raw sim signal spikes for ~10 ms on any first
                             # contact. Franka filters its own estimate too (tau_ext_hat_filtered)
    hold_ki_rot_max=2.0,     # 1/s: the same for the orientation integrator (the gate's ROS parameter hold_ki_rot, default 0 = off)
    hold_amax=0.15,          # rad: the most the orientation integrator may turn the target, about each axis (8.6 degrees)
    hold_adead=3e-4,         # rad: no integration of orientation errors below this (0.017 degrees)
    hold_aemax=0.3,          # rad: the orientation integrator runs only while the hand is closer than this to the target orientation
    hold_move_tol_rot=0.01,  # rad: a target orientation that turns more than this resets the orientation integrator
    hold_ki_max=2.0,          # 1/s: the largest hold-integrator gain that can be set (the gate's ROS parameter hold_ki, 0 = off, default off)
    hold_imax=0.01,          # m: the most the integrator may shift the target, per axis
    hold_wait=0.3,           # s: the target must have stood still this long before the integrator runs
    hold_emax=0.03,          # m: the integrator runs only while the hand is closer than this to the target (a hold, not a move)
    hold_deadband=5e-5,      # m: no integration of errors below this (stick-slip hunting)
    hold_move_tol=0.002,     # m: a target that moves more than this resets the integrator
    pose_max_age=0.10,       # s: no fresh measured pose -> HOLD (nothing new forwarded)
    safe_stiffness=(300.0, 15.0),  # set on every TRIP (calms an oscillating controller)
    vr_node_pattern="vr",    # a publisher whose node name contains this is treated as VR (ceiling "vr")
)

# The hold integrator's tuning values are ROS parameters of the gate (`ros2 param set /safety_gate hold_imax 0.02`), free inside these ranges
# (lo, hi); the GATE values above are the defaults. A value outside its range is refused. The gains (hold_ki, hold_ki_rot) have their own caps above.
HOLD_RANGE = dict(
    hold_imax=(0.0005, 0.03),        # m: position correction per axis
    hold_amax=(0.005, 0.30),         # rad: orientation correction per axis
    hold_deadband=(0.0, 0.002),      # m
    hold_adead=(0.0, 0.01),          # rad
    hold_wait=(0.05, 3.0),           # s
    hold_emax=(0.005, 0.06),         # m
    hold_aemax=(0.05, 0.5),          # rad
    hold_move_tol=(0.0002, 0.02),    # m
    hold_move_tol_rot=(0.001, 0.1),  # rad
)

LIMITS = {
    # Every profile uses the workspace (bounds_* is only its bounding box; the real check is workspace_violation).
    "real": dict(
        bounds_min=workspace_box()[0],
        bounds_max=workspace_box()[1],
        lin_speed=0.05,      # m/s   default speed for ramps
        ang_speed=0.25,      # rad/s
        max_lin_speed=0.10,  # hard cap, scripts refuse above this
        max_accel=0.4,       # m/s^2 refuse geometry above this (centripetal / speed-up)
        max_corner_jump=0.05,  # m/s  sudden velocity change allowed at polygon corners
    ),
}

# The "heat" profile (19_heat_cycle.py): the speeds the digital twin team asked for. A script chooses it by calling
# use_profile("heat") before it builds its argument defaults; no other script gets faster.
LIMITS["heat"] = dict(
    bounds_min=workspace_box()[0],
    bounds_max=workspace_box()[1],
    lin_speed=0.25,
    ang_speed=0.45,
    max_lin_speed=0.30,
    max_accel=0.80,
    max_corner_jump=0.30,   # the heat script stops at every waypoint, so no velocity jump is ever commanded
)
# "heat_hard": the same box, but higher caps, for runs that must heat the motors harder. Chosen explicitly (--profile heat_hard); nothing uses it
# by default. Faster means a longer lag behind the target (about 0.17 s x speed at K 900) and more joint speed: the guards of HEAT_GUARD still apply.
LIMITS["heat_hard"] = dict(LIMITS["heat"], lin_speed=0.35, ang_speed=0.80, max_lin_speed=0.45, max_accel=1.20, max_corner_jump=0.45)

LIMITS["sim"] = dict(LIMITS["heat_hard"])


LIM = LIMITS.get(MODE, LIMITS["sim"])
BOUNDS_MIN = LIM["bounds_min"]
BOUNDS_MAX = LIM["bounds_max"]


def use_profile(name: str) -> None:
    """Switch LIM, BOUNDS_MIN and BOUNDS_MAX to LIMITS[name] (for this process only). lab_common reads them at call time."""
    global LIM, BOUNDS_MIN, BOUNDS_MAX
    if name not in LIMITS:
        raise KeyError(f"unknown limits profile '{name}' (have: {', '.join(LIMITS)})")
    LIM = LIMITS[name]
    BOUNDS_MIN = LIM["bounds_min"]
    BOUNDS_MAX = LIM["bounds_max"]


# ----------------------------------------------------------------------------
# Guards of the heat script (19_heat_cycle.py). EVERY number here is a placeholder to be confirmed against Desk (joint limits, the
# force and speed settings) before the first real run: the script prints this table at the start. Sources: joint speed limits from
# Franka's robot specification (A1-A4 150 deg/s, A5 and A7 301 deg/s, A6 239 deg/s; libfranka makes them position dependent, so only a
# fraction is used); joint ranges from models/*.xml; the 0.1 m error clip is the CRISP controller's (limit_error).
# ----------------------------------------------------------------------------
HEAT_GUARD = dict(
    joint_speed_limit=np.array([2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26]),   # rad/s, fixed values of the specification
    speed_fraction=0.70,            # abort-and-hold when |dq| of any joint exceeds this fraction of its limit (3 ticks in a row)
    joint_lower=np.array([-2.7437, -1.7837, -2.9007, -3.0421, -2.8065, 0.5445, -3.0159]),
    joint_upper=np.array([2.7437, 1.7837, 2.9007, -0.1518, 2.8065, 4.5169, 3.0159]),
    range_margin=0.10,              # rad: abort-and-hold when a joint gets closer than this to its range
    max_lead=0.08,                  # m: abort-and-hold when the hand is further than this from the streamed target (the controller clips at 0.1)
    payload_kg=None,                # informational: set with --payload-kg, must also be set in Desk
)

SETTLE_S = 3.0      # seconds to wait after each waypoint before measuring
PUBLISH_HZ = 50.0   # how fast scripts stream targets (crisp_py publishes at 50 Hz)
LOG_HZ = 100.0      # CSV logging rate

# ----------------------------------------------------------------------------
# Controller parameters recorded next to every log (so you always know what
# gains a log was taken with).  Names are ROS parameter names of the
# cartesian_impedance_controller node.  Add any you care about.
# ----------------------------------------------------------------------------
SNAPSHOT_PARAMS = [
    "task.k_pos_x", "task.k_pos_y", "task.k_pos_z",
    "task.k_rot_x", "task.k_rot_y", "task.k_rot_z",
    "task.d_pos_x", "task.d_pos_y", "task.d_pos_z",
    "task.d_rot_x", "task.d_rot_y", "task.d_rot_z",
    "nullspace.stiffness", "nullspace.damping", "nullspace.max_tau",
    "use_operational_space", "use_friction", "use_coriolis_compensation",
    "use_gravity_compensation", "use_local_jacobian",
    "limit_error", "limit_torques", "max_delta_tau",
    "filter.target_pose", "filter.q", "filter.dq", "filter.output_torque",
    "variable_max_stiffness.translational", "variable_max_stiffness.rotational",
    "variable_stiffness.enabled",
]


def _check_limits():
    """The same for the speed limits, the stiffness ceilings, the gate and the joint guards."""
    bad = []
    for name, lim in LIMITS.items():
        if not 0.0 < lim["lin_speed"] <= lim["max_lin_speed"]:
            bad.append(f"LIMITS['{name}']: lin_speed {lim['lin_speed']} must be > 0 and <= max_lin_speed {lim['max_lin_speed']}")
        for k in ("ang_speed", "max_accel", "max_corner_jump"):
            if not lim[k] > 0.0:
                bad.append(f"LIMITS['{name}']: {k} {lim[k]} must be > 0")
    for row, (kp, kr) in STIFFNESS_CEILING.items():
        kr_max = 100.0 if row == "osc" else 60.0     # the controller clamps k_rot at variable_max_stiffness.rotational (default 60, parameter bound 100)
        if not (0.0 < kp <= 900.0 and 0.0 < kr <= kr_max):
            bad.append(f"STIFFNESS_CEILING['{row}'] {kp}/{kr} must be > 0 and <= 900/{kr_max:g}")
    if STIFFNESS_CEILING["vr"][1] > STIFFNESS_CEILING["scripts"][1]:
        bad.append("STIFFNESS_CEILING: the VR rotation ceiling must not be above the scripts' one")
    for k, v in GATE.items():
        if isinstance(v, (int, float)) and not v > 0:
            bad.append(f"GATE['{k}'] {v} must be > 0")
    fastest = max(lim["max_lin_speed"] for lim in LIMITS.values())
    if GATE["max_lin_speed"] < fastest:
        bad.append(f"GATE['max_lin_speed'] {GATE['max_lin_speed']} is below the fastest LIMITS profile ({fastest} m/s): the gate would throttle "
                   "it and the script's own lag guard would stop it")
    if not 0.0 < GATE["force_trip"] < REFLEX_FORCE:
        bad.append(f"GATE['force_trip'] {GATE['force_trip']} must be in (0, {REFLEX_FORCE}): the gate must trip before the real arm's reflex")
    if not 0.0 < GATE["ext_torque_trip"] < REFLEX_TORQUE:
        bad.append(f"GATE['ext_torque_trip'] {GATE['ext_torque_trip']} must be in (0, {REFLEX_TORQUE})")
    for k, (lo_, hi_) in HOLD_RANGE.items():
        if not lo_ <= GATE[k] <= hi_:
            bad.append(f"GATE['{k}'] {GATE[k]} must be inside HOLD_RANGE {lo_}..{hi_}")
    if not 0.0 < GATE["joint_speed_fraction"] <= 1.0:
        bad.append(f"GATE['joint_speed_fraction'] {GATE['joint_speed_fraction']} must be in (0, 1]")
    lo, hi = np.asarray(HEAT_GUARD["joint_lower"]), np.asarray(HEAT_GUARD["joint_upper"])
    if np.any(lo + 2 * GATE["joint_margin"] >= hi):
        bad.append("HEAT_GUARD: every joint_lower must be well below its joint_upper (more than twice GATE joint_margin)")
    return bad


_bad = _check_limits()
if _bad:
    raise ValueError("lab_config.py: " + "; ".join(_bad) + ". Fix the numbers (nothing will run until then).")
