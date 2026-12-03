# Clawzilla simulation package (6 joints)

Made with Acuila Designer on 2026-12-03. It contains your robot as a ROS 2 package, ready for RViz and MuJoCo, plus Python code for forward and inverse kinematics.

```
clawzilla_description/
  LICENSE, NOTICE                Apache License 2.0 (see the Licence section at the end)
  urdf/clawzilla.urdf            the robot (links carry the real CAD parts as meshes)
  meshes/*.stl                   the real CAD parts of your robot, binary STL in millimetres
  clawzilla_description/
    kinematics.py                forward kinematics, Jacobian, inverse kinematics (numpy only)
    ik_demo.py                   ROS 2 node: the tool follows a circle, joint angles from IK
    robot_info.json              number of joints, home pose
  launch/display.launch.py       RViz with a slider for every joint
  launch/ik_demo.launch.py       RViz, the tool follows a circle (IK)
  scripts/fk_ik_demo.py          FK / IK on the command line, no ROS needed
  scripts/view_mujoco.py         MuJoCo simulation with the real meshes
```

## 1. Try the kinematics (no ROS, only numpy)

```bash
pip install numpy
python3 scripts/fk_ik_demo.py                          # FK of the home pose, then an IK round trip
python3 scripts/fk_ik_demo.py --angles 20 0 -90 0 0 -90    # FK for your own angles (degrees)
python3 scripts/fk_ik_demo.py --target 0.20 0.05 0.25        # IK for a tool position in metres
```

In your own code:

```python
from clawzilla_description.kinematics import Arm
arm = Arm("urdf/clawzilla.urdf")
T = arm.fk(q)                            # 4x4 pose of the tool frame (tool0) in the base frame, q in radians
q, ok, info = arm.ik([0.20, 0.0, 0.25])  # position only; pass a 3x3 rotation as the second argument for position + orientation
```

The tool frame `tool0` sits at the tip of the fixed jaw: its z axis points along the jaws (approach direction), its x axis is the direction in which the jaws open.
The base frame is `base_link`: x, y, z as in the designer, z up, the origin on the floor under the base plate.

## 2. ROS 2 (Humble, Iron, Jazzy)

```bash
sudo apt install ros-$ROS_DISTRO-joint-state-publisher-gui ros-$ROS_DISTRO-robot-state-publisher ros-$ROS_DISTRO-rviz2
mkdir -p ~/ros2_ws/src && cp -r clawzilla_description ~/ros2_ws/src/
cd ~/ros2_ws && colcon build --packages-select clawzilla_description && source install/setup.bash
ros2 launch clawzilla_description display.launch.py      # sliders move the joints in RViz
ros2 launch clawzilla_description ik_demo.launch.py      # the tool follows a circle, joint angles from inverse kinematics
```

## 3. MuJoCo

```bash
pip install mujoco numpy
python3 scripts/view_mujoco.py                 # on macOS: mjpython scripts/view_mujoco.py
python3 scripts/view_mujoco.py --demo hold     # hold the home pose; pause (Space) and drag joints in the Joint panel
```

A URDF has no motors, so the script adds a PD controller and gravity compensation to every joint. Contacts between the parts are off by default.

## Joints

| joint | axis (designer) | home (deg) |
|---|---|---|
| joint_1 | +Z | 0 |
| joint_2 | -X | 0 |
| joint_3 | -X | -90 |
| joint_4 | +X | 0 |
| joint_5 | -Z | 0 |
| joint_6 | +X | -90 |
| gripper_joint | motor shaft | 0 = CAD pose; − opens, + closes |

## Good to know

- Joint values in the URDF are the angles shown in Acuila Designer (radians in the URDF, degrees in the designer). Zero is the CAD pose, not the Home pose; `robot_info.json` has the home pose.
- Masses and inertias are estimates: each servo 57.2 g, printed parts 0.5 g/cm³ (roughly PLA with 30 % infill), inertia tensors computed from the meshes. Weigh your parts and edit the URDF if the dynamics matter.
- The motors are shown by `meshes/motor_placeholder.stl`: a simplified body with the outline of a Dynamixel XL430, for display only. It is not an official model and has no logo. Dynamixel is a trademark of ROBOTIS; this project is not affiliated with or endorsed by ROBOTIS.
- All joints are limited to ±180 degrees. Parts that touch in the designer stop a joint there; the URDF does not check for collisions.
- Inverse kinematics is numerical (damped least squares with joint limits and random restarts). It finds one solution, the one nearest to the starting guess `q0`. Targets outside the reach, or in a singular pose, are reported as not reached.
- With fewer than 6 joints the arm can reach a position (3 values) but not an arbitrary orientation, so `ik` ignores the orientation then.

## Licence

The URDF, the meshes of the printed parts and the Python code in this package are licensed under the Apache License 2.0 (see `LICENSE`). You may use, modify and share them, including commercially. Keep the licence and the copyright notice (`NOTICE`), and say which files you changed. The names "Clawzilla" and "Acuila" are not covered by the licence. Acuila Designer, the web app that made this package, is a separate product and is not open source.
