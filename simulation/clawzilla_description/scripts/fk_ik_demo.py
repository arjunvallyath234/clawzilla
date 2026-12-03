#!/usr/bin/env python3
"""
Forward and inverse kinematics of your Clawzilla, no ROS needed (only numpy).

    python3 scripts/fk_ik_demo.py                       # FK of the home pose, then an IK round trip
    python3 scripts/fk_ik_demo.py --angles 0 20 -40 0 30 0      # FK for your own joint angles (degrees)
    python3 scripts/fk_ik_demo.py --target 0.20 0.05 0.25       # IK: where must the joints be to put the tool there? (metres)
"""
import argparse
import math
import pathlib
import sys

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from clawzilla_description.kinematics import Arm, load_info, rotvec_from_R  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--urdf", default=str(ROOT / "urdf" / "clawzilla.urdf"))
ap.add_argument("--angles", type=float, nargs="+", help="joint angles in degrees (one per arm joint) for forward kinematics")
ap.add_argument("--target", type=float, nargs=3, metavar=("X", "Y", "Z"), help="target position of the tool in metres (base frame) for inverse kinematics")
args = ap.parse_args()

arm = Arm(args.urdf)
info = load_info(ROOT)
home = np.radians(info.get("home_deg", [0.0] * arm.n))
np.set_printoptions(precision=4, suppress=True)
print(f"{arm.n} arm joints: {arm.names}")
print("limits (deg):", [f"{math.degrees(a):.0f}..{math.degrees(b):.0f}" for a, b in zip(arm.lower, arm.upper)])


def show(q, title):
    T = arm.fk(q)
    print(f"\n{title}\n  joint angles (deg): {np.degrees(q).round(1)}")
    print(f"  tool position (m) : {T[:3, 3].round(4)}")
    print(f"  tool z axis (approach direction): {T[:3, 2].round(3)}   x axis (jaw opening): {T[:3, 0].round(3)}")
    return T


if args.angles:
    if len(args.angles) != arm.n:
        sys.exit(f"--angles needs {arm.n} numbers")
    show(np.radians(args.angles), "Forward kinematics")
elif args.target:
    T_home = show(home, "Start: home pose")
    q, ok, e = arm.ik(args.target, q0=home)
    T = show(q, f"Inverse kinematics for target {args.target}")
    print(f"  {'solved' if ok else 'NOT reached'}: position error {e['pos_err'] * 1000:.2f} mm after {e['iterations']} iterations ({e['restarts']} restarts)")
else:
    T_home = show(home, "Forward kinematics: home pose")
    # a reachable goal: the tool pose after moving every joint a little from home
    q_ref = home + np.array([0.25, -0.20, 0.20, 0.15, -0.20, 0.20, 0.10])[:arm.n]
    T_goal = arm.fk(q_ref)
    print(f"\nInverse kinematics: tool to {T_goal[:3, 3].round(4)} (the position reached with the joints at {np.degrees(q_ref).round(1)} deg), orientation free")
    q, ok, e = arm.ik(T_goal[:3, 3], q0=home)
    show(q, "IK result (may differ from the joints above: several joint sets can give the same tool position)")
    print(f"  {'solved' if ok else 'NOT reached'}: position error {e['pos_err'] * 1000:.3f} mm")
    if arm.n >= 6:
        print("\nInverse kinematics with orientation: same goal, position and orientation of the tool")
        q2, ok2, e2 = arm.ik(T_goal[:3, 3], T_goal[:3, :3], q0=home)
        show(q2, "IK result")
        print(f"  {'solved' if ok2 else 'NOT reached'}: position error {e2['pos_err'] * 1000:.3f} mm, orientation error {math.degrees(e2['rot_err']):.3f} deg")
