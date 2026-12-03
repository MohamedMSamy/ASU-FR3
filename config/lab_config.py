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
# ASU-FR3: inside the image this file may be loaded from /ws_override/config, so the root is taken from ASU_FR3_DIR
# (the baked defaults, /opt/asu_fr3).  Logs go to FR3_LOG_DIR and your own files (waypoint CSVs ...) to FR3_DATA_DIR,
# both on the host in ./data (mounted at /home/ros/data).  Example files shipped with the image are in examples/.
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

# Default Cartesian start point for the tests and the VR home button (base frame, metres): the TCP at READY_Q (script 08's home), hand
# pointing DOWN (the TCP orientation at READY_Q is DOWN exactly, yaw 0; FK of the v8f model: 0.30689 0 0.48688). Until 2026-12-03 it
# was 0.40 0.00 0.45, 9 cm away from where 08 leaves the arm. The VR reset gets there by the Cartesian controller, so the joint posture
# is not guaranteed to be READY_Q.
READY_POS = np.array([0.307, 0.00, 0.487])

# ----------------------------------------------------------------------------
# Safety limits, per mode.  The scripts REFUSE to command anything outside the
# box, and cap speeds.  Tighten the "real" column for your table/fixtures.
# ----------------------------------------------------------------------------
# ----------------------------------------------------------------------------
# WORKSPACE: ONE region for sim and real (Mohamed, 2026-11-27), radial because the arm's reach is round: a slice of a thick ring
# around the base axis (radius r = sqrt(x^2 + y^2), azimuth atan2(y, x), height z) cut by a sphere (reach) around 'shoulder'.
# Numbers from tools/ws_from_limits.sh (2026-11-28): the largest such region the arm reaches with the hand down inside its joint
# ranges, without hitting itself or the table (check: tools/ws_from_limits.sh check). Azimuth, z_min and r_min chosen.
# Before: from data/box_points.csv (12 points moved to by hand on 2026-11-26, 2 cm inside): r 0.28..0.747, azimuth -73.9..67.6,
# z 0.033..0.771, reach 0.802 about the shoulder (0, 0, 0.333); 3987 of its grid points are not reachable with the hand down.
# Used by the scripts (check_bounds), the VR clamp handler and the safety gate (tools/safety_gate.py), in every mode.
# ----------------------------------------------------------------------------
# Last set 2026-11-28 (Mohamed): r_min 0.24 and azimuth +-75 chosen, the rest from tools/ws_from_limits.sh fit; `check` passes.
#   was: r_min 0.22, r_max 0.747, az_min_deg -90.0, az_max_deg 90.0, z_min 0.035, z_max 0.771, reach 0.802, centre z 0.333 (an untested edit)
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
# STIFFNESS CEILINGS (Mohamed, 2026-11-27): k_pos [N/m], k_rot [N m/rad] of the cartesian_impedance_controller. VR streams at most
# k_rot 30 (11-19: k_rot 60 under VR spun the wrist into the velocity reflex; the sim shows the same 20 Hz chatter with its 2 ms delay),
# scripts at most 60. `./fr3 setk` refuses above the "scripts" row; the safety gate trips if a VR publisher is live with k_rot above 30.
# Raise only here (a file edit, recorded in git and in every log JSON).
# ----------------------------------------------------------------------------
STIFFNESS_CEILING = dict(scripts=(900.0, 60.0), vr=(900.0, 30.0))

# ----------------------------------------------------------------------------
# SAFETY GATE (tools/safety_gate.py; archive/docs/SAFETY_GATE.md). The controllers listen on target_pose_safe / target_joint_safe;
# only the gate publishes there. Same numbers in every mode.
# ----------------------------------------------------------------------------
# The real arm's collision reflex (11-29: a hand push reached Fx 20.0 N and Franka stopped with cartesian_reflex): the gate's force
# trips may never be set above these. The joint value is not measured: libfranka's examples use 20 N m.
REFLEX_FORCE = 20.0     # N, per axis
REFLEX_TORQUE = 20.0    # N m, per joint

GATE = dict(
    max_lead_pos=0.05,       # m: target at most this far from the measured TCP (force <= k_pos x 0.05: 45 N at 900, 15 N at 300)
    max_lead_rot=0.35,       # rad: the same for the orientation (the controller clips at 0.5)
    max_lin_speed=0.45,      # m/s: the output target moves at most this fast (any step becomes a ramp). 0.45 = the fastest profile
                             # (heat_hard; Mohamed 2026-11-28): at 0.30 it throttled heat_hard and script 19's lag guard stopped it
    max_ang_speed=1.0,       # rad/s
    max_lin_decel=1.5,       # m/s^2: the output slows down at most this hard as it reaches a target that stands still (no full-speed arrival)
    max_joint_lead=0.25,     # rad: joint target at most this far from the measured joint
    joint_margin=0.10,       # rad: joint targets kept this far inside the joint range (HEAT_GUARD joint_lower/upper)
    joint_speed_fraction=0.70,   # TRIP when |dq| of any joint passes this fraction of its limit (HEAT_GUARD joint_speed_limit), 3 samples
    trip_margin=0.015,       # m: TRIP when the measured TCP is this far outside the workspace (a push, a fault)
    joint_trip_margin=0.05,  # rad: TRIP when a MEASURED joint comes this close to its hard range (before the robot's own reflex)
    force_trip=15.0,         # N: TRIP when the external force estimate (franka_robot_state_broadcaster, stiffness frame) passes this on any
                             # axis, 3 samples in a row. Never above REFLEX_FORCE (checked below): the gate must stop before the real arm's
                             # own collision reflex. Lower as you like (here, or at run time: the gate's ROS parameter, lower only).
                             # Mohamed 2026-11-30. Same signal in the sim (the plugin fills Franka's robot state from MuJoCo's contacts)
    ext_torque_trip=15.0,    # N m: the same for the external torque estimate of any joint (never above REFLEX_TORQUE)
    ext_filter_s=0.03,       # s: first-order low-pass on both estimates before the trip test. The sim's first touch of the table is a 10 ms
                             # impact spike (0 -> 107 N -> under 3 N in 10 ms at 0.02 m/s, 2026-11-30) that tripped the raw signal at any
                             # contact; Franka's own estimate is filtered too (tau_ext_hat_filtered)
    pose_max_age=0.10,       # s: no fresh measured pose -> HOLD (nothing new forwarded)
    safe_stiffness=(300.0, 15.0),  # set on every TRIP (calms an oscillating controller)
    vr_node_pattern="vr",    # a publisher whose node name contains this is treated as VR (ceiling "vr")
)

LIMITS = {
    # sim and real share EVERYTHING since 2026-11-27 (Mohamed): the same workspace (bounds_* = its bounding box, the check itself is
    # workspace_violation) and the same speeds, so a sim test is the test the real arm will get. (Before: sim box x 0.20..0.65, z 0.25..0.75,
    # speed 0.10/cap 0.30; real box x 0.30..0.54, y -0.38..0.38, z 0.10..0.55.)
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

# The "heat" profile (19_heat_cycle.py): the box of the REAL arm in both modes, and the speeds the digital twin team asked for
# (lin 0.25 m/s, cap 0.30, accel 0.8, ang 0.45 rad/s). The "real" column above is NOT touched: no other script gets faster. A script chooses
# the profile by calling use_profile("heat") before it builds its argument defaults; nothing else changes unless a script asks.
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
        if not (0.0 < kp <= 900.0 and 0.0 < kr <= 60.0):
            bad.append(f"STIFFNESS_CEILING['{row}'] {kp}/{kr} must be > 0 and <= 900/60 (the controller clamps there anyway)")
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
    if not 0.0 < GATE["joint_speed_fraction"] <= 1.0:
        bad.append(f"GATE['joint_speed_fraction'] {GATE['joint_speed_fraction']} must be in (0, 1]")
    lo, hi = np.asarray(HEAT_GUARD["joint_lower"]), np.asarray(HEAT_GUARD["joint_upper"])
    if np.any(lo + 2 * GATE["joint_margin"] >= hi):
        bad.append("HEAT_GUARD: every joint_lower must be well below its joint_upper (more than twice GATE joint_margin)")
    return bad


_bad = _check_limits()
if _bad:
    raise ValueError("lab_config.py: " + "; ".join(_bad) + ". Fix the numbers (nothing will run until then).")
