#!/usr/bin/env python3
"""ws_points.py -- test points computed from WORKSPACE in config/lab_config.py, so the tests and the lab-day checks follow the workspace
whatever its numbers (tune it in the lab, nothing else changes).

  tools/ws_points.py show                 the workspace numbers now
  tools/ws_points.py NAME                 "x y z" (for --xyz)
  tools/ws_points.py NAME --yaml          "{x: .., y: .., z: ..}" (for ros2 topic pub)
  tools/ws_points.py NAME --r             the point's radius about the base axis

Points (a = azimuth, all at a = 0 unless said; "in" = inside the workspace, "out" = outside):
  ready          READY_POS (in; lab_config checks it)
  inner_out      3 cm inside the inner radius, z 0.45 (out: the gate clamps it to r_min)
  inner_further  2 cm inside the inner radius, z 0.45 (out: further out than an arm resting at the clamped edge)
  inner_low      2 cm outside the inner radius, z 0.10 (in: the low corner by the base)
  floor_near     z_min + 2 mm at r 0.45 (in: the lowest the hand may go)
  outer_out      5 cm past the outer radius (or the reach sphere if that is closer), z 0.40 (out)
  top_out        3 cm above z_max at r 0.40 (out)
  floor_out      1.3 cm below z_min at r 0.45 (out)
  az_out         10 deg past az_max at r 0.46, z 0.45 (out)
  reach_out      inside the radius, azimuth and z ranges but 1.5 cm past the reach sphere (out; "none" if the sphere never binds)
  chord_a, chord_b   two points just inside the inner radius at -/+ azimuth, whose straight line cuts 3 cm inside it (both in)
  circle_center  centre of a 0.30 m circle whose inner side cuts 3 cm inside the inner radius (with --width 0.30)
  inside_center  centre of a 0.10 m circle well inside (r_min + 0.17)
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config"))
import lab_config as C  # noqa: E402

W = C.WORKSPACE
SH = np.asarray(W["shoulder"], dtype=float)


def at(r, a_deg, z):
    a = math.radians(a_deg)
    return np.array([r * math.cos(a), r * math.sin(a), z])


def reach_out():
    for z in np.linspace(W["z_max"] - 0.005, W["z_min"] + 0.005, 200):           # from the top: where the sphere cuts the radius
        dz = z - SH[2]
        r = math.sqrt(max((W["reach"] + 0.015) ** 2 - dz ** 2, 0.0))
        if W["r_min"] + 0.005 < r < W["r_max"] - 0.005:
            return at(r, 0.0, z)
    return None


def points():
    r0, r1 = W["r_min"], W["r_max"]
    out_r = min(r1 + 0.05, math.sqrt(max((W["reach"] + 0.05) ** 2 - (0.40 - SH[2]) ** 2, 0.0)))
    half = math.degrees(math.acos((r0 - 0.03) / (r0 + 0.007)))                 # chord midpoint at r0 - 0.03
    if not (W["az_min_deg"] < -half and half < W["az_max_deg"]):
        half = min(-W["az_min_deg"], W["az_max_deg"]) - 1.0                      # narrow azimuth range: the widest chord it allows
    return {
        "ready": np.asarray(C.READY_POS, dtype=float),
        "inner_out": at(r0 - 0.03, 0.0, 0.45),
        "inner_further": at(r0 - 0.02, 0.0, 0.45),
        "inner_low": at(r0 + 0.02, 0.0, max(0.10, W["z_min"] + 0.02)),
        "floor_near": at(0.45, 0.0, W["z_min"] + 0.002),
        "outer_out": at(out_r, 0.0, 0.40),
        "top_out": at(0.40, 0.0, W["z_max"] + 0.03),
        "floor_out": at(0.45, 0.0, W["z_min"] - 0.013),
        "az_out": at(0.46, W["az_max_deg"] + 10.0, 0.45),
        "reach_out": reach_out(),
        "chord_a": at(r0 + 0.007, -half, 0.45),
        "chord_b": at(r0 + 0.007, half, 0.45),
        "circle_center": at(r0 + 0.12, 0.0, 0.45),
        "inside_center": at(r0 + 0.17, 0.0, 0.45),
    }


def main():
    if len(sys.argv) < 2 or sys.argv[1] in ("-h", "--help"):
        print(__doc__)
        return
    name = sys.argv[1]
    if name == "show":
        print(f"r {W['r_min']}..{W['r_max']} m, azimuth {W['az_min_deg']}..{W['az_max_deg']} deg, z {W['z_min']}..{W['z_max']} m, "
              f"reach {W['reach']} m from the shoulder {SH.tolist()}")
        return
    p = points().get(name, "missing")
    if isinstance(p, str):
        sys.exit(f"unknown point '{name}' (see --help)")
    if p is None:
        print("none")
        return
    if "--yaml" in sys.argv:
        print(f"{{x: {p[0]:.4f}, y: {p[1]:.4f}, z: {p[2]:.4f}}}")
    elif "--r" in sys.argv:
        print(f"{math.hypot(p[0], p[1]):.4f}")
    else:
        print(f"{p[0]:.4f} {p[1]:.4f} {p[2]:.4f}")


if __name__ == "__main__":
    main()
