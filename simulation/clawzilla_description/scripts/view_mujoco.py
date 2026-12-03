#!/usr/bin/env python3
"""
Simulate your Clawzilla (real CAD meshes) in MuJoCo.

    pip install mujoco numpy
    python3 scripts/view_mujoco.py                 # the tool follows a circle (inverse kinematics), the gripper opens and closes
    python3 scripts/view_mujoco.py --demo hold     # just hold the home pose (drag the joints with the viewer's Joint panel after pausing)
    python3 scripts/view_mujoco.py --demo swing    # joint 1 swings left and right
macOS: start it with  mjpython  instead of  python3.   Close the viewer window to stop.

How it works: the URDF is loaded as it is (only the mesh path is pointed at the meshes folder). A URDF has no motors, so every joint
gets a PD controller plus exact gravity compensation, written as joint torques.
"""
import argparse
import pathlib
import re
import sys
import time

import numpy as np
import mujoco
import mujoco.viewer

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from clawzilla_description.kinematics import Arm, load_info, circle_targets  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--demo", choices=["ik", "hold", "swing"], default="ik")
ap.add_argument("--self-collision", action="store_true", help="switch contacts between the parts on (off by default: the parts are meshes that touch at the joints)")
ap.add_argument("--kp", type=float, default=60.0, help="joint stiffness (N*m/rad)")
ap.add_argument("--kd", type=float, default=6.0, help="joint damping (N*m*s/rad)")
args = ap.parse_args()

urdf_path = ROOT / "urdf" / "clawzilla.urdf"
arm = Arm(urdf_path)
info = load_info(ROOT)
home = np.radians(info.get("home_deg", [0.0] * arm.n))

# ------------------------------------------------------------------ load the URDF with its meshes
text = urdf_path.read_text()
text = text.replace("package://clawzilla_description/meshes/", "")                      # MuJoCo looks for the files in meshdir
mj = f'<mujoco><compiler meshdir="{(ROOT / "meshes").as_posix()}" fusestatic="false" discardvisual="false" balanceinertia="true"/></mujoco>'
if "<mujoco>" not in text:
    text = re.sub(r"(<robot[^>]*>)", r"\1\n  " + mj, text, count=1)
text = text.replace('<link name="tool0"/>', '<link name="tool0"><inertial><origin xyz="0 0 0" rpy="0 0 0"/><mass value="0.001"/>'
                    '<inertia ixx="1e-7" ixy="0" ixz="0" iyy="1e-7" iyz="0" izz="1e-7"/></inertial></link>')
model = mujoco.MjModel.from_xml_string(text)
data = mujoco.MjData(model)
model.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
model.dof_armature[:] = 0.01                       # a little rotor inertia keeps the light links calm
if not args.self_collision:
    model.geom_contype[:] = 0
    model.geom_conaffinity[:] = 0

jid = {mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j): j for j in range(model.njnt)}
arm_j = [(jid[n], model.jnt_qposadr[jid[n]], model.jnt_dofadr[jid[n]], model.jnt_range[jid[n]]) for n in arm.names]
grip_j = [(jid[n], model.jnt_qposadr[jid[n]], model.jnt_dofadr[jid[n]], n) for n in arm.gripper(1.0)]
tool_body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "tool0")
print(f"arm joints: {arm.names}   gripper joints: {[g[3] for g in grip_j]}")
print("demo:", args.demo)

centre = arm.fk(home)[:3, 3]
circle = circle_targets(centre, radius=0.03, steps=240)
q_goal = home.copy()
state = {"k": 0, "q": home.copy()}


def desired(t):
    """joint targets and gripper opening (0..1) at time t"""
    s = min(1.0, t / 3.0)
    s = s * s * s * (s * (6 * s - 15) + 10)
    if args.demo == "swing":
        q = home * s
        if t > 3.5:
            q = q.copy(); q[0] += np.radians(35) * np.sin(2 * np.pi * (t - 3.5) / 8.0)
    elif args.demo == "ik" and t > 3.5:
        k = int((t - 3.5) * 30)                                            # 30 IK solutions per second along the circle
        while state["k"] <= k:
            goal = circle[state["k"] % len(circle)]
            state["q"], _, _ = arm.ik(goal, q0=state["q"], restarts=0, max_iter=60)
            state["k"] += 1
        q = state["q"]
    else:
        q = home * s
        state["q"] = q.copy()
    opening = 0.5 + 0.5 * np.sin(2 * np.pi * max(0.0, t - 3.5) / 6.0) if args.demo != "hold" else 1.0
    return q, opening


def control():
    q_des, opening = desired(data.time)
    mujoco.mj_forward(model, data)
    data.qfrc_applied[:] = data.qfrc_bias                                  # gravity compensation: the arm stays where it is told
    for k, (_, qa, da, rng) in enumerate(arm_j):
        data.qfrc_applied[da] += args.kp * (np.clip(q_des[k], rng[0], rng[1]) - data.qpos[qa]) - args.kd * data.qvel[da]
    targets = arm.gripper(opening)
    for _, qa, da, name in grip_j:
        data.qfrc_applied[da] += 20.0 * (targets[name] - data.qpos[qa]) - 1.0 * data.qvel[da]


with mujoco.viewer.launch_passive(model, data) as viewer:
    last = 0.0
    while viewer.is_running():
        t0 = time.time()
        control()
        mujoco.mj_step(model, data)
        if data.time - last >= 1.0 and tool_body >= 0:
            last = data.time
            print(f"t={data.time:5.1f} s   tool position (m): {np.round(data.xpos[tool_body], 3)}")
        viewer.sync()
        time.sleep(max(0.0, model.opt.timestep - (time.time() - t0)))
