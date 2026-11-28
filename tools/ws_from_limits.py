#!/usr/bin/env python3
"""ws_from_limits.py -- the WORKSPACE from the arm itself: which hand positions the FR3 can reach with the hand pointing down, inside
its joint ranges (minus the gate's joint margin), without hitting itself or the table. Checks the WORKSPACE in config/lab_config.py
against that, or fits a new one and writes it there.

  tools/ws_from_limits.sh check                 is every point of the current WORKSPACE reachable? (per face, with examples)
  tools/ws_from_limits.sh fit                   the largest WORKSPACE whose every point is reachable, next to the current one
  tools/ws_from_limits.sh fit --write           ... and write it into config/lab_config.py (the old numbers go into the comment)
  tools/ws_from_limits.sh fit --fix z_min=0.035,az_max_deg=90     keep some numbers as you set them, fit the others

How (all from the model files, no recorded points): the MuJoCo model of the arm with the hand (models/fr3_fric_gravcomp_v5.xml; the
same kinematics as the URDF) on a grid of positions (radius, azimuth, height; 2 cm, 5 deg, 2 cm). Each grid point is solved for joint
angles (damped least squares, hand down = lab_config DOWN, joints kept --joint-margin inside the HEAT_GUARD ranges), then checked
for self-collision and for the links and fingers coming closer than --clearance to the table plane (z --floor; the base stands on it)
using the model's collision shapes (convex hulls: a little larger than the real links, so on the safe side).
"Reachable" also holds --pad beyond every face (the gate's trip_margin, 15 mm): the hand may overshoot the face by that much before
the gate trips, and it must still be inside the joint ranges there.

Not covered: other hand orientations (VR may tilt the hand; a tilted hand near a face can need more joint range than a down one),
fixtures on the table (cameras, the box): lower z_min / tighten by hand for those (--fix).
With the hand down the reach is round about a point 0.21 m below the shoulder (the wrist sits that far above the TCP), so the fit
also moves the reach sphere's centre ('shoulder' in WORKSPACE). Home (the TCP at READY_Q) and READY_POS stay 2 cm inside.
Needs mujoco (in the image): the .sh runs it in the image. The reach map takes about 8 minutes on 8 cores the first time and is
cached in data/ws_reach_map.npz (recomputed when the model, the margins or MAP_VERSION change); check and fit then take seconds.
"""
import argparse
import os
import re
import sys
from multiprocessing import Pool

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(REPO, "config"))
import lab_config as C  # noqa: E402

MODEL = os.path.join(REPO, "models", "fr3_fric_gravcomp_v5.xml")
KEYS = ("r_min", "r_max", "az_min_deg", "az_max_deg", "z_min", "z_max", "reach")
R_GRID = np.round(np.arange(0.06, 0.94, 0.02), 4)
A_GRID = np.arange(-175.0, 175.1, 5.0)
Z_GRID = np.round(np.arange(-0.01, 1.11, 0.02), 4)

MAP_VERSION = 3          # raise when the map computation changes (the cache in data/ws_reach_map.npz is then recomputed)
_M = {}


def _setup(joint_margin, clearance, floor):
    import mujoco
    m = mujoco.MjModel.from_xml_path(MODEL)
    d = mujoco.MjData(m)
    arm = [m.joint(f"fr3_joint{i}").id for i in range(1, 8)]
    qadr = np.array([m.jnt_qposadr[j] for j in arm])
    dadr = np.array([m.jnt_dofadr[j] for j in arm])
    for n in ("fr3_finger_joint1", "fr3_finger_joint2"):          # fingers open: the widest hand
        d.qpos[m.jnt_qposadr[m.joint(n).id]] = 0.04
    coll = [g for g in range(m.ngeom) if m.geom_contype[g] or m.geom_conaffinity[g]]
    m.geom_margin[coll] = clearance                                  # contacts reported from this distance on
    body = {g: m.body(m.geom_bodyid[g]).name for g in coll}
    par = m.body_parentid
    adjacent = {(int(m.geom_bodyid[a]), int(m.geom_bodyid[b])) for a in coll for b in coll
                if par[m.geom_bodyid[a]] == m.geom_bodyid[b] or par[m.geom_bodyid[b]] == m.geom_bodyid[a] or m.geom_bodyid[a] == m.geom_bodyid[b]}
    low = {g for g in coll if body[g] in ("fr3_link0", "fr3_link1", "fr3_link2", "base")}   # these stand on / next to the table
    lo = C.HEAT_GUARD["joint_lower"] + joint_margin
    hi = C.HEAT_GUARD["joint_upper"] - joint_margin
    _M.update(mj=mujoco, m=m, d=d, qadr=qadr, dadr=dadr, site=m.site("hand_tcp").id, lo=lo, hi=hi, mid=(lo + hi) / 2,
              coll=coll, low=low, body=body, adjacent=adjacent, clearance=clearance, floor=floor, Rd=C.DOWN.as_matrix())


def _fk(q):
    mj, m, d = _M["mj"], _M["m"], _M["d"]
    d.qpos[_M["qadr"]] = q
    mj.mj_kinematics(m, d)
    mj.mj_comPos(m, d)
    return d.site_xpos[_M["site"]].copy(), d.site_xmat[_M["site"]].reshape(3, 3).copy()


def _ik(p, q0, iters=80):
    mj, m, d = _M["mj"], _M["m"], _M["d"]
    lo, hi, Rd = _M["lo"], _M["hi"], _M["Rd"]
    jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
    q = np.clip(q0.copy(), lo, hi)
    for _ in range(iters):
        x, R = _fk(q)
        ep = p - x
        Re = Rd @ R.T                                                # rotation error (world frame), as an axis-angle vector
        ang = np.arccos(np.clip((np.trace(Re) - 1) / 2, -1, 1))
        er = np.zeros(3) if ang < 1e-9 else ang / (2 * np.sin(ang)) * np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
        if np.linalg.norm(ep) < 5e-4 and ang < np.radians(0.5):
            return q
        mj.mj_jacSite(m, d, jp, jr, _M["site"])
        J = np.vstack([jp[:, _M["dadr"]], 0.3 * jr[:, _M["dadr"]]])
        e = np.concatenate([ep, 0.3 * er])
        free = np.ones(7, bool)
        for _k in range(3):                                          # joints at a range end that would be pushed further: locked
            Jf = J * free
            JJ = Jf @ Jf.T + 0.02 ** 2 * np.eye(6)
            dq = Jf.T @ np.linalg.solve(JJ, e)
            dq += (np.eye(7) - Jf.T @ np.linalg.solve(JJ, Jf)) @ (0.02 * (_M["mid"] - q)) * free   # spare motion: towards mid-range
            stuck = free & (((q <= lo + 1e-6) & (dq < 0)) | ((q >= hi - 1e-6) & (dq > 0)))
            if not stuck.any():
                break
            free &= ~stuck
        n = np.linalg.norm(dq)
        if n > 0.3:
            dq *= 0.3 / n
        q = np.clip(q + dq, lo, hi)
    return None


def _clear(q):
    """No self-collision and nothing but the base links closer than the clearance to the table plane."""
    mj, m, d = _M["mj"], _M["m"], _M["d"]
    d.qpos[_M["qadr"]] = q
    mj.mj_forward(m, d)
    for i in range(d.ncon):
        c = d.contact[i]
        if (c.dist < _M["clearance"] and c.geom1 in _M["body"] and c.geom2 in _M["body"]
                and (int(m.geom_bodyid[c.geom1]), int(m.geom_bodyid[c.geom2])) not in _M["adjacent"]):   # neighbours touch by design
            return False
    zfloor = _M["floor"] + _M["clearance"]
    for g in _M["coll"]:
        if g in _M["low"]:
            continue
        if m.geom_type[g] == mj.mjtGeom.mjGEOM_MESH:
            mid = m.geom_dataid[g]
            v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
            zs = d.geom_xpos[g][2] + v @ d.geom_xmat[g].reshape(3, 3)[2]
        else:
            zs = np.array([d.geom_xpos[g][2] - np.abs(d.geom_xmat[g].reshape(3, 3)[2]) @ m.geom_size[g]])
        if zs.min() < zfloor:
            return False
    return True


def _sector(args):
    """Flood fill over the grid cells of an azimuth sector, from the ready pose turned to the sector's middle: each cell is solved
    starting from the joints of a solved neighbour (6 neighbours, the azimuth ones with joint 1 turned by the step), so the IK always
    starts close; a cell that fails is tried again from each further neighbour that gets solved (at most 6 times)."""
    from collections import deque
    (ia0, ia1), cfg = args
    if not _M:
        _setup(*cfg)
    sh = np.asarray(C.WORKSPACE["shoulder"], float)
    nr, nz = len(R_GRID), len(Z_GRID)
    na = ia1 - ia0
    ok = np.zeros((nr, na, nz), bool)
    tries = np.zeros((nr, na, nz), np.int8)
    Q = {}

    def P(ir, ja, iz):
        a = np.radians(A_GRID[ia0 + ja])
        return np.array([R_GRID[ir] * np.cos(a), R_GRID[ir] * np.sin(a), Z_GRID[iz]])

    ja = na // 2
    a = np.radians(A_GRID[ia0 + ja])
    q = C.READY_Q.copy()
    q[0] = np.clip(a, -2.6, 2.6)
    start = (int(np.argmin(abs(R_GRID - 0.40))), ja, int(np.argmin(abs(Z_GRID - 0.45))))
    for f in np.linspace(0, 1, 11):                                  # turn the ready pose to this azimuth in small steps
        q = _ik(np.array([0.40 * np.cos(a * f), 0.40 * np.sin(a * f), 0.45]) if f else C.READY_POS, q, 80) if q is not None else None
    QA = np.full((nr, na, nz, 7), np.nan)
    if q is None or not _clear(q):
        return ok, QA
    ok[start] = True
    Q[start] = q
    todo = deque([start])
    dA = np.radians(A_GRID[1] - A_GRID[0])
    while todo:
        c = todo.popleft()
        for k, dl in ((0, 1), (0, -1), (1, 1), (1, -1), (2, 1), (2, -1)):
            n = list(c)
            n[k] += dl
            n = tuple(n)
            if not (0 <= n[0] < nr and 0 <= n[1] < na and 0 <= n[2] < nz) or ok[n] or tries[n] >= 6:
                continue
            p = P(*n)
            if np.linalg.norm(p - sh) > 0.90:                          # beyond the FR3's 855 mm reach
                continue
            tries[n] += 1
            q0 = Q[c].copy()
            if k == 1:
                q0[0] += dl * dA
            q = _ik(p, q0, 60)
            if q is not None and _clear(q):
                ok[n] = True
                Q[n] = q
                todo.append(n)
    for c, q in Q.items():
        QA[c] = q
    return ok, QA


def reach_map(cfg):
    """Sectors in parallel, then one flood fill over the whole grid from every solved cell next to an unsolved one: a point found
    in one sector (one IK branch) seeds its neighbours in the others."""
    from collections import deque
    n = len(A_GRID)
    cuts = np.linspace(0, n, 9).astype(int)
    with Pool(min(8, os.cpu_count() or 4)) as pool:
        parts = pool.map(_sector, [((int(a), int(b)), cfg) for a, b in zip(cuts[:-1], cuts[1:])])
    ok = np.concatenate([p[0] for p in parts], axis=1)               # [r, a, z]
    QA = np.concatenate([p[1] for p in parts], axis=1)
    _setup(*cfg)
    sh = np.asarray(C.WORKSPACE["shoulder"], float)
    shape = ok.shape
    nbrs = ((0, 1), (0, -1), (1, 1), (1, -1), (2, 1), (2, -1))
    dA = np.radians(A_GRID[1] - A_GRID[0])

    def P(c):
        a = np.radians(A_GRID[c[1]])
        return np.array([R_GRID[c[0]] * np.cos(a), R_GRID[c[0]] * np.sin(a), Z_GRID[c[2]]])

    def neighbours(c):
        for k, dl in nbrs:
            m = list(c)
            m[k] += dl
            if 0 <= m[k] < shape[k]:
                yield tuple(m), k, dl

    tries = np.zeros(shape, np.int8)

    def flood(todo):
        found = 0
        while todo:
            c = todo.popleft()
            for m, k, dl in neighbours(c):
                if ok[m] or tries[m] >= 6:
                    continue
                p = P(m)
                if np.linalg.norm(p - sh) > 0.90:
                    continue
                tries[m] += 1
                q0 = QA[c].copy()
                if k == 1:
                    q0[0] += dl * dA
                q = _ik(p, q0, 60)
                if q is not None and _clear(q):
                    ok[m] = True
                    QA[m] = q
                    todo.append(m)
                    found += 1
        return found

    frontier = lambda: deque(c for c in zip(*np.nonzero(ok)) if any(not ok[m] for m, _, _ in neighbours(c)))   # noqa: E731
    print(f"  cross-sector pass: {flood(frontier())} more points", flush=True)
    # the arm is mirror-symmetric about the x-z plane: a cell at -azimuth starts from its twin's joints, mirrored
    # (j1, j3, j5 negated; j7 negated and turned by the hand's -45 deg mounting, both ways tried)
    na = shape[1]
    for _ in range(3):
        new = deque()
        for c in zip(*np.nonzero(~ok)):
            t = (c[0], na - 1 - c[1], c[2])
            if not ok[t] or np.linalg.norm(P(c) - sh) > 0.90:
                continue
            qm = QA[t] * np.array([-1, 1, -1, 1, -1, 1, -1])
            for off in (np.pi / 2, -np.pi / 2, 0.0):
                q0 = qm.copy()
                q0[6] += off
                q = _ik(P(c), q0, 80)
                if q is not None and _clear(q):
                    ok[c] = True
                    QA[c] = q
                    new.append(c)
                    break
        if not new:
            break
        print(f"  mirror pass: {len(new)} points, then {flood(new) + flood(frontier())} more from them", flush=True)
    return ok


def _grid(cz):
    R, A, Z = np.meshgrid(R_GRID, A_GRID, Z_GRID, indexing="ij")
    D = np.sqrt(R ** 2 + (Z - cz) ** 2)
    return R, A, Z, D


def inside(w, G, pad):
    """Grid points inside the workspace grown by pad (m; arc length on the azimuth faces)."""
    R, A, Z, D = G
    apad = np.degrees(pad / np.maximum(R, 0.05))
    return ((R >= w["r_min"] - pad) & (R <= w["r_max"] + pad) & (A >= w["az_min_deg"] - apad) & (A <= w["az_max_deg"] + apad)
            & (Z >= w["z_min"] - pad) & (Z <= w["z_max"] + pad) & (D <= w["reach"] + pad))


def face_of(w, r, a, z, d):
    f = {"r_min": r - w["r_min"], "r_max": w["r_max"] - r, "az_min_deg": r * np.radians(a - w["az_min_deg"]),
         "az_max_deg": r * np.radians(w["az_max_deg"] - a), "z_min": z - w["z_min"], "z_max": w["z_max"] - z, "reach": w["reach"] - d}
    return min(f, key=f.get)


def volume(w):
    zs = np.linspace(w["z_min"], w["z_max"], 200)
    cz = float(w["shoulder"][2])
    rmax = np.minimum(w["r_max"], np.sqrt(np.clip(w["reach"] ** 2 - (zs - cz) ** 2, 0, None)))
    ring = np.clip(rmax ** 2 - w["r_min"] ** 2, 0, None) * np.radians(w["az_max_deg"] - w["az_min_deg"]) / 2
    return float(np.trapz(ring, zs))


def fit(ok, pad, fixed, home):
    """The largest workspace (volume) inside the reachable map: the map is first shrunk by one grid cell in every direction
    (2 cm, 5 deg: more than the pad), then every combination of azimuth range (10 deg steps), z range, r_min, reach-sphere centre and
    reach is tried, r_max taken as large as it can be. --fix pins any of them. Home (the TCP at READY_Q: the arm rests there) and
    READY_POS stay at least 2 cm inside, or the gate would clamp or trip at home."""
    keep = [(float(np.hypot(*q[:2])), float(q[2])) for q in (home, np.asarray(C.READY_POS, float))]
    E = ok.copy()
    for ax in range(3):                                               # erosion by one cell
        for sh_ in (1, -1):
            E &= np.roll(ok, sh_, axis=ax)
    E[[0, -1], :, :] = False
    E[:, :, [0, -1]] = False
    cand = lambda k, vals: [fixed[k]] if k in fixed else vals      # noqa: E731
    best, bestv = None, 0.0
    zs = np.linspace(0, 1, 101)
    R1 = np.array([r for r in R_GRID if r >= 0.3]) if "r_max" not in fixed else np.array([fixed["r_max"]])

    def search(a0s, a1s):
        nonlocal best, bestv
        for a0 in a0s:
            for a1 in a1s:
                ia = (A_GRID >= a0 - 1e-6) & (A_GRID <= a1 + 1e-6)
                if a1 <= a0 or not ia.any():
                    continue
                E2 = E[:, ia, :].all(axis=1)                          # [r, z]: good for every azimuth of the range
                bad_r, bad_z = np.nonzero(~E2)
                br, bz = R_GRID[bad_r], Z_GRID[bad_z]
                arc = np.radians(a1 - a0) / 2
                for z0 in cand("z_min", [z for z in Z_GRID if 0.0 <= z <= 0.16]):
                    for z1 in cand("z_max", [z for z in Z_GRID[::2] if 0.4 <= z <= 0.95]):
                        inz = (bz >= z0 - 1e-6) & (bz <= z1 + 1e-6)
                        zz = z0 + (z1 - z0) * zs
                        if any(z < z0 + 0.02 or z > z1 - 0.02 for _, z in keep):
                            continue
                        for r0 in cand("r_min", [r for r in R_GRID if 0.1 <= r <= 0.36]):
                            if any(r < r0 + 0.02 for r, _ in keep):
                                continue
                            sel = inz & (br >= r0 - 1e-6)
                            rb = br[sel]
                            o = np.argsort(rb)
                            rb = rb[o]
                            for cz in cand("centre_z", (0.333, 0.28, 0.23, 0.18, 0.123, 0.08)):
                                d = np.sqrt(rb ** 2 + (bz[sel][o] - cz) ** 2)
                                cm = np.minimum.accumulate(d) if len(d) else d
                                k = np.searchsorted(rb, R1 + 1e-6, side="right")      # bad cells with r <= r_max
                                reach = np.where(k > 0, cm[np.maximum(k - 1, 0)] - 0.011 if len(d) else 1.2, 1.2)
                                if "reach" in fixed:
                                    reach = np.where(reach >= fixed["reach"], fixed["reach"], -1.0)
                                need = max(np.hypot(r, z - cz) for r, z in keep) + 0.02
                                good = (reach >= need) & (R1 > r0 + 0.1) & (R1 >= max(r for r, _ in keep) + 0.02)
                                if not good.any():
                                    continue
                                rr = np.minimum(R1[:, None], np.sqrt(np.clip(reach[:, None] ** 2 - (zz[None, :] - cz) ** 2, 0, None)))
                                v = np.trapz(np.clip(rr ** 2 - r0 ** 2, 0, None), zz, axis=1) * arc
                                v[~good] = 0
                                b = int(np.argmax(v))
                                if v[b] > bestv:
                                    bestv = float(v[b])
                                    best = dict(r_min=float(r0), r_max=float(R1[b]), az_min_deg=float(a0), az_max_deg=float(a1),
                                                z_min=float(z0), z_max=float(z1), reach=round(float(min(reach[b], 1.2)), 3),
                                                shoulder=np.array([0.0, 0.0, cz]))

    search(cand("az_min_deg", list(np.arange(-170.0, -9.0, 20.0))), cand("az_max_deg", list(np.arange(10.0, 171.0, 20.0))))
    if best is not None and not {"az_min_deg", "az_max_deg"} <= set(fixed):       # then the azimuth in 5 deg steps around it
        b = dict(best)
        search(cand("az_min_deg", sorted({max(b["az_min_deg"] + d, -175.0) for d in (-15, -10, -5, 0, 5, 10, 15)})),
               cand("az_max_deg", sorted({min(b["az_max_deg"] + d, 175.0) for d in (-15, -10, -5, 0, 5, 10, 15)})))
    if best is not None:                                              # trim faces the sphere makes useless
        cz = float(best["shoulder"][2])
        best["r_max"] = round(min(best["r_max"], best["reach"]), 3)
        best["z_max"] = round(min(best["z_max"], cz + best["reach"]), 3)
    return best


def report(w, ok, pad, title):
    G = _grid(float(w["shoulder"][2]))
    R, A, Z, D = G
    ins = inside(w, G, pad)
    bad = ins & ~ok
    print(f"{title}: r {w['r_min']}..{w['r_max']} m, azimuth {w['az_min_deg']}..{w['az_max_deg']} deg, z {w['z_min']}..{w['z_max']} m, "
          f"reach {w['reach']} m from (0, 0, {float(w['shoulder'][2]):.3f}); volume {volume(w) * 1000:.0f} litres")
    print(f"  {int(ins.sum())} grid points inside (grown by {pad * 1000:.0f} mm), {int(bad.sum())} NOT reachable"
          + (" -> OK" if not bad.any() else ""))
    if bad.any():
        by = {}
        for r, a, z, d in zip(R[bad], A[bad], Z[bad], D[bad]):
            by.setdefault(face_of(w, r, a, z, d), []).append((r, a, z))
        for f, pts in sorted(by.items(), key=lambda kv: -len(kv[1])):
            ex = ", ".join(f"(r {r:.2f}, az {a:+.0f}, z {z:.2f})" for r, a, z in pts[:3])
            print(f"    nearest face {f:10s} {len(pts):5d} points, e.g. {ex}")
    return not bad.any()


def write(w, old, how):
    path = os.path.join(REPO, "config", "lab_config.py")
    s = open(path).read()
    block = (f"WORKSPACE = dict(\n    r_min={w['r_min']}, r_max={w['r_max']},\n    az_min_deg={w['az_min_deg']}, az_max_deg={w['az_max_deg']},\n"
             f"    z_min={w['z_min']}, z_max={w['z_max']},\n    shoulder=np.array([0.0, 0.0, {float(w['shoulder'][2]):.3f}]), reach={w['reach']},\n)")
    s2, n = re.subn(r"WORKSPACE = dict\(\n.*?\n\)", block, s, count=1, flags=re.S)
    if n != 1:
        sys.exit("could not find the WORKSPACE = dict(...) block in config/lab_config.py: nothing written")
    oldtxt = ", ".join(f"{k} {old[k]}" for k in KEYS) + f", centre z {float(old['shoulder'][2]):.3f}"
    s2 = re.sub(r"# Last written by tools/ws_from_limits.py .*\n(# .*\n)*?(?=WORKSPACE = dict)", "", s2)
    note = (f"# Last written by tools/ws_from_limits.py fit ({how}); 'shoulder' is the centre of the reach sphere.\n"
            f"#   was: {oldtxt}\n")
    s2 = s2.replace("WORKSPACE = dict(\n", note + "WORKSPACE = dict(\n", 1)
    open(path, "w").write(s2)
    print("written: config/lab_config.py")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("check", "fit"))
    ap.add_argument("--write", action="store_true", help="fit: write the fitted WORKSPACE into config/lab_config.py")
    ap.add_argument("--fix", default="", help="fit: keep these numbers, e.g. z_min=0.035,az_min_deg=-90,az_max_deg=90 (also centre_z)")
    ap.add_argument("--joint-margin", type=float, default=C.GATE["joint_margin"], help="rad inside the joint ranges (default: the gate's)")
    ap.add_argument("--pad", type=float, default=C.GATE["trip_margin"], help="m beyond each face that must be reachable too (default: the gate's trip margin)")
    ap.add_argument("--clearance", type=float, default=0.01, help="m: closest the links may come to each other and to the table")
    ap.add_argument("--fresh", action="store_true", help="recompute the reach map (it is cached in data/ws_reach_map.npz)")
    ap.add_argument("--floor", type=float, default=0.0, help="m: height of the table plane the base stands on")
    a = ap.parse_args()
    fixed = {}
    for item in filter(None, a.fix.split(",")):
        k, v = item.split("=")
        if k not in KEYS + ("centre_z",):
            sys.exit(f"--fix: unknown {k} (one of {', '.join(KEYS)}, centre_z)")
        fixed[k] = float(v)
    print(f"joints {a.joint_margin} rad inside their ranges, hand down, clearance {a.clearance} m (links and table at z {a.floor}), "
          f"faces grown by {a.pad} m; grid r {R_GRID[1] - R_GRID[0]:.2f} m, azimuth {A_GRID[1] - A_GRID[0]:.0f} deg, "
          f"z {Z_GRID[1] - Z_GRID[0]:.2f} m", flush=True)
    cfg = (a.joint_margin, a.clearance, a.floor)
    cache = os.path.join(REPO, "data", "ws_reach_map.npz")                  # the map depends only on these, the model and the grid
    key = np.array([*cfg, os.path.getmtime(MODEL), MAP_VERSION, len(R_GRID), len(A_GRID), len(Z_GRID)])
    ok = None
    if os.path.isfile(cache) and not a.fresh:
        c = np.load(cache)
        if c["key"].shape == key.shape and np.array_equal(c["key"], key):
            ok = c["ok"]
            print("(reach map from data/ws_reach_map.npz; --fresh recomputes it)")
    if ok is None:
        print("computing the reach map (a few minutes) ...", flush=True)
        ok = reach_map(cfg)
        os.makedirs(os.path.dirname(cache), exist_ok=True)
        np.savez(cache, ok=ok, key=key)
    print(f"reachable grid points: {int(ok.sum())}\n", flush=True)
    cur = {k: float(C.WORKSPACE[k]) for k in KEYS}
    cur["shoulder"] = np.asarray(C.WORKSPACE["shoulder"], float)
    good = report(cur, ok, a.pad, "current WORKSPACE")
    if a.what == "check":
        sys.exit(0 if good else 1)
    _setup(*cfg)
    home = _fk(C.READY_Q)[0]
    print(f"home (READY_Q) TCP at r {np.hypot(*home[:2]):.3f} m, z {home[2]:.3f} m; READY_POS r {np.hypot(*C.READY_POS[:2]):.3f}, z {C.READY_POS[2]:.3f}")
    w = fit(ok, a.pad, fixed, home)
    print()
    if w is None:
        sys.exit("no workspace fits with those --fix numbers (they include unreachable points near the ready pose): loosen them")
    report(w, ok, a.pad, "fitted WORKSPACE" + (f" (fixed: {', '.join(fixed)})" if fixed else ""))
    if C.workspace_violation(C.READY_POS, w):
        print(f"  READY_POS {C.READY_POS.tolist()} is outside it: {C.workspace_violation(C.READY_POS, w)}")
    if a.write:
        bad = C._check_workspace(w)
        if bad:
            sys.exit("not written: " + "; ".join(bad))
        write(w, cur, f"joint margin {a.joint_margin} rad, pad {a.pad} m, clearance {a.clearance} m"
              + (f", fixed {a.fix}" if a.fix else ""))


if __name__ == "__main__":
    main()
