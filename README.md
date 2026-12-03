# Clawzilla G1

An open-source, 3D-printable, modular 6-DOF robot arm with a gripper, built around the Dynamixel XL430 mounting pattern.

<p align="center">
  <img src="images/clawzilla_rotation.gif" alt="Clawzilla G1 rotating" width="560">
</p>

> ## ⚠️ Please read first
>
> - **I have not 3D printed these parts yet**, because I don't own a 3D printer. Nothing here has been built in real life.
> - The assembly is **verified only in the CAD assembly in SolidWorks** (holes line up, parts don't collide). Real prints may need tolerance fixes.
> - **The code (kinematics, ROS 2, MuJoCo) was generated with Claude**, so errors may remain. I found many bugs during testing and it looks fine now, but errors can still be hidden. The ROS 2 and MuJoCo scripts have not been run on a real ROS 2 / MuJoCo installation, so please treat them as untested.
> - **The images in this README were rendered from the current CAD**, but some were made during the design process, so small differences from the latest CAD are possible. The STEP files in `cad/step/` are the reference.
> - If you find a bug or a mistake in the parts, the instructions or the code, please tell me: **https://forms.gle/VVvzyNC1t9AgEkVYA**

<details>
<summary>The original build video as a looping GIF</summary>

<img src="images/clawzilla_rotation_video.gif" alt="Clawzilla build video" width="560">

</details>

## Contents

1. [What it is](#1-what-it-is)
2. [Parts list](#2-parts-list)
3. [Assembly](#3-assembly)
4. [Different ways to assemble each part](#4-different-ways-to-assemble-each-part)
5. [Kinematics](#5-kinematics)
6. [ROS 2](#6-ros-2)
7. [MuJoCo](#7-mujoco)
8. [Good to know](#8-good-to-know)
9. [Repository layout](#9-repository-layout)
10. [License](#10-license)

---

## 1. What it is

Clawzilla G1 is a modular arm. Every joint is the same module: **one servo motor + one hinge frame (bracket) that turns around it + the next link**. Because every plate uses the same hole pattern as the servo, parts fit together face to face in many orientations, so you can build a 3-joint, 6-joint or 7-joint arm from the same few printed parts and choose the length of each link.

- 6 joints plus a gripper (7 servo motors)
- Link length adjustable from the same part (the "adjustable link")
- All parts are printable on a normal FDM printer (not tested, see the warning above)
- CAD in STEP format, a ready-to-use ROS 2 / MuJoCo description and Python kinematics

<p align="center">
  <img src="images/poses.png" alt="The arm in the CAD pose and in the home pose" width="900"><br>
  <em>Left: the CAD pose (all joints at 0). Right: the home pose used by the simulation. Orange = hinge frames and the moving jaw, blue = motors, grey = printed parts.</em>
</p>

## 2. Parts list

<p align="center">
  <img src="images/parts_overview.png" alt="All parts" width="900">
</p>

| Part | File in `cad/step/` | Quantity (6 joints + gripper) |
|---|---|---|
| Base | `base_link` | 1 |
| Link 1 (first bracket, also the frame of joint 1) | `link1_v4` | 1 |
| Hinge frame | `hinge_frame_v3` | 4 (joints 2 to 5) |
| Adjustable link | `universal_link_v5` | 4 (one after each hinge frame) |
| Fixed jaw with wrist plate (also the frame of joint 6) | `EF_lower_jaw` | 1 |
| Moving jaw | `EF_upper_jaw` | 1 |
| Servo motor, **buy** | Dynamixel XL430 (or any servo that fits the same hole pattern) | 7 |

Also needed (not included): screws and nuts for the servo holes, servo cables, and a power supply and controller for the servos (for example a U2D2).

The file names above are the part names inside the CAD; adjust them if you name your STEP files differently.

**Screws:** the screw sizes were read from the hole diameters in the CAD (about 2.2 mm and 2.7 mm for most holes, which suggests M2 and M2.5). I have not checked this against real screws or the motor datasheet. Please verify against the datasheet of your servo before ordering.

**Printing (suggestion, untested):** PETG, nylon or PLA+; at least 3 perimeters and 30 to 40 % infill, because the brackets carry the motor torque. Print each part with its largest flat face on the bed and add supports where your slicer shows overhangs. Holes usually print 0.1 to 0.2 mm tighter than designed, so test-fit one part first.

**The adjustable link:** `universal_link_v5` is the longest version. It is shortened by `s` mm (0 to 60 mm) to get the link length you want, by cutting the same part in CAD (the arm in the simulation package uses lengths of 105.5, 65.5, 45.5 and 45.5 mm). The shortened versions are `universal_link_v6` (s = 40) and `universal_link_v7` (s = 60) in the CAD if you want ready-made ones.

## 3. Assembly

<p align="center">
  <img src="images/assembly_steps.png" alt="Assembly steps 1 to 6" width="900"><br>
  <em>Orange = the part added in that step.</em>
</p>

**The rule:** two parts connect face to face. The hole pattern on one face must land on the hole pattern of the other face, and the parts must not collide. Everything below follows from this rule.

1. **Base.** Start with the base plate.
2. **Motor 1.** Put the first servo into the pocket of the base. The shaft points up. Fix the motor to the base through the matching holes of the pocket wall.
3. **Link 1.** Put link 1 on the horn of motor 1 (the ring of 8 holes around the shaft). When joint 1 turns, link 1 turns with it.
4. **Motor 2.** Fix the second servo on the vertical plate of link 1, using the side or back hole pattern of the motor (see section 4 for the options).
5. **Hinge frame.** The hinge frame goes around motor 2: the plate with the ring of holes goes on the motor horn, so the frame turns with the shaft.
6. **Adjustable link.** Fix the adjustable link on the free plate of the hinge frame. Its far end carries the hole pattern for the next motor.
7. **Repeat** motor → hinge frame → adjustable link for joints 3, 4 and 5.
8. **Joint 6 and the gripper.** The wrist plate of the fixed jaw is the frame of joint 6. The seventh motor sits in the wrist housing of the fixed jaw and drives the moving jaw. Fix the moving jaw on the motor horn. The pictures in section 3 show the two possible motor positions.

Between steps, turn each joint by hand and check that nothing collides before you tighten all screws.

<p align="center">
  <img src="images/options_gripper.png" alt="Gripper closed, half open and open" width="900"><br>
  <em>The gripper: closed, half open and fully open (5 cm), and the two ways to place the motor in the wrist housing.</em>
</p>

## 4. Different ways to assemble each part

Because the patterns are the same on many faces, most parts can be assembled in more than one way. Each picture below was generated from the same rules that the CAD assembly uses, so in every picture the holes line up and the parts don't collide. Choose by the direction you want the joint to bend.

### Base and the first motor / link 1

The motor can sit in the pocket with the shaft up or down. Link 1 can be turned by 90° on the shaft.

<p align="center"><img src="images/options_base.png" alt="Base options" width="900"></p>

### Motor on link 1

<p align="center"><img src="images/options_link1.png" alt="Motor placement on link 1" width="900"></p>

### Hinge frame

The hinge frame can be put around the motor in several orientations. The one in the assembly is the first image in the second row.

<p align="center"><img src="images/options_hinge.png" alt="Hinge frame options" width="900"></p>

### Adjustable link on the hinge frame

<p align="center"><img src="images/options_hinge_link.png" alt="Adjustable link on the hinge frame" width="900"></p>

### Adjustable link and the next motor

The next motor can be fixed on the end plate of the adjustable link in different directions.

<p align="center"><img src="images/options_link.png" alt="Adjustable link options" width="900"></p>

## 5. Kinematics

The folder `simulation/clawzilla_description/` contains Python code (numpy only, no ROS needed):

```bash
cd simulation/clawzilla_description
pip install numpy
python3 scripts/fk_ik_demo.py                            # forward kinematics of the home pose, then an inverse-kinematics round trip
python3 scripts/fk_ik_demo.py --angles 20 0 -90 0 0 -90  # forward kinematics for your own angles (degrees)
python3 scripts/fk_ik_demo.py --target 0.20 0.05 0.25    # inverse kinematics for a tool position (metres)
```

In your own code:

```python
from clawzilla_description.kinematics import Arm
arm = Arm("urdf/clawzilla.urdf")
T = arm.fk(q)                            # 4x4 pose of the tool frame tool0 in the base frame, q in radians
q, ok, info = arm.ik([0.20, 0.0, 0.25])  # position only; give a 3x3 rotation as second argument for position + orientation
```

- Base frame: `base_link`, z up.
- Tool frame `tool0`: at the tip of the fixed jaw; z points along the jaws, x is the direction in which the jaws open.
- The inverse kinematics is numerical (damped least squares, joint limits, random restarts). It returns one solution, the one nearest to the starting guess. Targets out of reach or in a singular pose are reported as not reached.
- The joints of the example arm in this repository:

| Joint | Axis | Home pose (deg) |
|---|---|---|
| joint_1 | +Z | 0 |
| joint_2 | -X | 0 |
| joint_3 | -X | -90 |
| joint_4 | +X | 0 |
| joint_5 | -Z | 0 |
| joint_6 | +X | -90 |
| gripper_joint | motor shaft | 0 = CAD pose; negative opens, positive closes |

## 6. ROS 2

Not yet run on a real ROS 2 installation (see the warning at the top). Humble, Iron and Jazzy should work.

```bash
sudo apt install ros-$ROS_DISTRO-joint-state-publisher-gui ros-$ROS_DISTRO-robot-state-publisher ros-$ROS_DISTRO-rviz2
mkdir -p ~/ros2_ws/src && cp -r simulation/clawzilla_description ~/ros2_ws/src/
cd ~/ros2_ws && colcon build --packages-select clawzilla_description && source install/setup.bash
ros2 launch clawzilla_description display.launch.py      # sliders move the joints in RViz
ros2 launch clawzilla_description ik_demo.launch.py      # the tool follows a circle, angles from inverse kinematics
```

## 7. MuJoCo

Not yet run on a real MuJoCo installation either.

```bash
pip install mujoco numpy
cd simulation/clawzilla_description
python3 scripts/view_mujoco.py                 # on macOS: mjpython scripts/view_mujoco.py
python3 scripts/view_mujoco.py --demo hold     # hold the home pose; pause with Space and drag joints in the Joint panel
```

A URDF has no motors, so the script adds a PD controller and gravity compensation to every joint. Contacts between parts are off by default.

## 8. Good to know

- **Nothing has been printed.** See the warning at the top. If you print it, please tell me what needed fixing.
- **The motor in the simulation is a placeholder.** `meshes/motor_placeholder.stl` is a simplified body with the outline of a Dynamixel XL430, for display only. It is not an official model, and this repository contains no CAD of the real motor. Dynamixel is a trademark of ROBOTIS; this project is not affiliated with or endorsed by ROBOTIS. Any servo with the same hole pattern can be used.
- **Joint zero is the CAD pose, not the home pose.** Angles in the URDF are in radians; the home pose is stored in `robot_info.json`.
- **Masses are estimates.** Each servo is set to 57.2 g and printed parts to 0.5 g/cm³ (roughly PLA with 30 % infill). Weigh your parts and edit the URDF if the dynamics matter.
- **Joint limits** are set to ±180° and the URDF does not check collisions. Parts that touch in the CAD stop a joint there.
- **Torque:** the URDF uses 1.5 N·m as the effort limit of every joint, a rough figure; check the datasheet of your servo.
- **With fewer than 6 joints** the arm can reach a position but not any orientation, so `ik` ignores the orientation.
- **The images** were saved during the design progress and re-rendered from the current CAD; the STEP files are the reference.
- **Found a bug?** Please report it here: https://forms.gle/VVvzyNC1t9AgEkVYA

## 9. Repository layout

```
clawzilla/
  README.md
  LICENSE                     Apache License 2.0
  NOTICE
  cad/step/                   STEP files of all parts
  images/                     pictures used in this README
  simulation/
    clawzilla_description/    ROS 2 package: URDF, meshes, kinematics, MuJoCo script
```

## 10. License

Everything in this repository (CAD files, documentation, URDF and Python code) is licensed under the **Apache License 2.0**. See [LICENSE](LICENSE) and [NOTICE](NOTICE). You may use, modify and share it, including commercially. Keep the licence and the copyright notice, and say which files you changed.

The names "Clawzilla" and "Acuila" are not covered by the licence. Dynamixel is a trademark of ROBOTIS; this project is not affiliated with or endorsed by ROBOTIS.
