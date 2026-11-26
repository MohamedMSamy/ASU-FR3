#!/usr/bin/env python3
"""sim_replay.py -- replay the 2026-11-19 real tests in the SIM with the same scripts and arguments, so scripts/18_sim_vs_real.py can compare them.

Every test: home (08), the Cartesian gains of the real run (setk), the real run's arguments (from its JSON next to the real log) with the log name
NAME + SUFFIX, and for the two *_nofric tests use_friction switched off on the joint controller (restored after). Needs a running sim stack
(./fr3 up mujoco; the scene decides the model: FR3_SCENE=scene_fric_gravcomp_v2.xml ./fr3 up mujoco). Sim time is real time: the whole set takes about 35 minutes.

  python3 tools/sim_replay.py --suffix _v2s --list            # print the plan, run nothing
  python3 tools/sim_replay.py --suffix _v2s                   # the 25 tests
  python3 tools/sim_replay.py --suffix _v2r --only circle_v0.04_k300_15 gains_n_300_15
Output: the sim logs go to data/logs like any test; move them to a dated folder data/logs/Replay_<date>/ afterwards (compare finds them there).
Procedure notes: the hold-direction tests first move to their start pose with 15_set_target (as in the real run); speeds default to the real mode's (0.05 m/s, 0.25 rad/s). (Fixed 2026-11-26: the first version of this driver left both out.)
Known refusal: heldout_0.35_0.25_0.20 (z 0.20 is outside the sim safety box) is not in the set.
"""
import argparse
import glob
import json
import os
import subprocess
import sys
import time

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
TESTS = ["circle_v0.02_k300_15", "circle_v0.04_k300_15", "circle_v0.06_k300_15", "fig8_k300_15", "wp_k300_15",
         "gains_n_300_15", "gains_n_600_20", "gains_n_900_30",
         "hdir_from_0.32_0_0.45", "hdir_from_0.40_-0.08_0.45", "hdir_from_0.40_0.08_0.45", "hdir_from_0.40_0_0.37", "hdir_from_0.40_0_0.53", "hdir_from_0.48_0_0.45",
         "heldout_0.35_0_0.50", "heldout_0.48_-0.30_0.40", "heldout_0.52_0_0.30",
         "dbj1_nofric", "dbj4_nofric", "dbj5_v2", "dbj6_v2", "dbj7_v2", "db_x_k900_30", "db_y_k900_30", "db_z_k900_30"]


def real_json(name):
    for d in ("data/logs/PreNov26", "data/logs/PreNov19", "data/logs"):
        for f in sorted(glob.glob(os.path.join(REPO, d, f"{name}_real_2026111*.json"))):
            if not f.endswith(("_steps.json", "_sweep.json")):
                return f
    raise SystemExit(f"no real run found for {name}")


def build(name, suffix):
    meta = json.load(open(real_json(name)))
    argv = list(meta["argv"])
    script, args = os.path.basename(argv[0]), argv[1:]
    i = args.index("--log")
    args[i + 1] = args[i + 1] + suffix
    if "--yes" not in args:
        args.append("--yes")
    # the real runs used the REAL mode's default speeds (0.05 m/s, 0.25 rad/s); the sim's defaults are 0.10 and 0.50, so add them when the real run did not set them
    if "--lin-speed" not in args:
        args += ["--lin-speed", "0.05"]
    if "--ang-speed" not in args:
        args += ["--ang-speed", "0.25"]
    cp = meta["controller_params"]
    pre = None
    if name.startswith("hdir_from_"):               # the real procedure: home; 15_set_target --xyz <start> --activate; then the hold (the ramp starts from the pre-position)
        x, y, z = name[len("hdir_from_"):].split("_")
        pre = ["15_set_target.py", "--xyz", x, y, z, "--activate", "--yes", "--lin-speed", "0.05"]
    return dict(name=name, script=script, args=args, pre=pre, kpos=float(cp["task.k_pos_x"]), krot=float(cp["task.k_rot_x"]), nofric="nofric" in name)


def sh(cmd, timeout=900):
    return subprocess.run(cmd, cwd=REPO, capture_output=True, text=True, timeout=timeout)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--suffix", required=True, help="added to every log name, e.g. _v2s")
    ap.add_argument("--only", nargs="+", help="run only these test names")
    ap.add_argument("--list", action="store_true", help="print the plan and stop")
    a = ap.parse_args()
    if not a.suffix.startswith("_"):
        raise SystemExit("--suffix must start with an underscore, e.g. _v2s")
    names = a.only or TESTS
    bad = [n for n in names if n not in TESTS]
    if bad:
        raise SystemExit(f"unknown test(s): {bad}")
    plan = [build(n, a.suffix) for n in names]
    for p in plan:
        print(f"{p['name']:28s} {p['script']:22s} K {p['kpos']:g}/{p['krot']:g}{' (friction compensation off)' if p['nofric'] else ''}{'  after ' + ' '.join(p['pre'][:5]) if p['pre'] else ''}  {' '.join(p['args'])}")
    if a.list:
        return
    if sh(["./fr3", "run", "sim", "00"], 120).returncode != 0:
        raise SystemExit("no sim stack answering: start it with ./fr3 up mujoco (and FR3_SCENE=... for another model)")
    t_all, failed = time.time(), []
    for k, p in enumerate(plan, 1):
        t0 = time.time()
        sh(["./fr3", "run", "sim", "08", "--yes"], 300)
        sh(["./fr3", "setk", "sim", f"{p['kpos']:g}", f"{p['krot']:g}"], 120)
        if p["nofric"]:
            sh(["./fr3", "ros2", "sim", "param", "set", "/joint_impedance_controller", "use_friction", "false"], 120)
        if p["pre"]:
            sh(["./fr3", "run", "sim"] + p["pre"], 300)
        r = sh(["./fr3", "run", "sim", p["script"]] + p["args"], 900)
        if p["nofric"]:
            sh(["./fr3", "ros2", "sim", "param", "set", "/joint_impedance_controller", "use_friction", "true"], 120)
        ok = r.returncode == 0
        if not ok:
            failed.append(p["name"])
        print(f"[{k:2d}/{len(plan)}] {p['name']:28s} {'ok' if ok else 'FAILED rc=%d' % r.returncode}  {time.time() - t0:5.0f} s", flush=True)
        if not ok:
            print("      " + (r.stdout + r.stderr).strip().splitlines()[-1][:200] if (r.stdout + r.stderr).strip() else "      (no output)", flush=True)
    sh(["./fr3", "setk", "sim", "300", "15"], 120)
    print(f"done in {(time.time() - t_all) / 60:.1f} min; failed: {failed or 'none'}")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
