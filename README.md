# Clawzilla G1

An open-source, 3D-printable, modular 6-DOF robot arm with a gripper.

<p align="center">
  <img src="images/clawzilla_rotation.gif" alt="Clawzilla G1 rotating" width="560">
</p>

> ## ⚠️ Please read first
>
> - **I have not 3D printed these parts yet**, because I don't own a 3D printer. Nothing here has been built in real life.
> - The assembly is **verified only in the CAD assembly in SolidWorks** (holes line up, parts don't collide). Real prints may need tolerance fixes.
> - **The code (kinematics, ROS 2, MuJoCo) was generated with Claude**, so errors may remain. I found many bugs during testing and it looks fine now, but errors can still be hidden.
> - **The images in this README were rendered from the current CAD**, but some were made during the design process, so small differences from the latest CAD are possible. The STEP files in `cad/step/` are the reference.
> - If you find a bug or a mistake in the parts, the instructions or the code, please tell me: **https://forms.gle/VVvzyNC1t9AgEkVYA**

## Contents

1. [What it is](#1-what-it-is)
2. [Parts list and motor](#2-parts-list-and-motor)
3. [Design your own Clawzilla](#3-design-your-own-clawzilla)
4. [Assembly](#4-assembly)
5. [How each part seats](#5-how-each-part-seats)
6. [Kinematics](#6-kinematics)
7. [ROS 2](#7-ros-2)
8. [MuJoCo](#8-mujoco)
9. [Good to know](#9-good-to-know)
10. [Repository layout](#10-repository-layout)
11. [License](#11-license)

---

## 1. What it is

Clawzilla G1 is a modular arm. Every joint is the same module: **one servo motor + one hinge frame (bracket) that turns around it + the next link**. Because every plate uses the same hole pattern as the servo, parts fit together face to face in many orientations, so the same few printed parts can be combined in different ways.

- 6 joints plus a gripper (7 servo motors)
- Fixed link lengths of 105.5, 65.5 and 45.5 mm (see the parts list); other lengths and joint orientations can be designed with [Acuila Designer](https://acuiladesigner.com) (section 3)
- All parts are printable on a normal FDM printer (not tested, see the warning above)
- CAD in STEP format, a ready-to-use ROS 2 / MuJoCo description and Python kinematics


<p align="center">
  <img src="images/poses.png" alt="The arm in the CAD pose and in the home pose" width="900"><br>
  <em>Left: the CAD pose (all joints at 0). Right: the home pose used by the simulation. Orange = hinge frames and the moving jaw, blue = motors, grey = printed parts.</em>
</p>

## 2. Parts list and motor

<p align="center">
  <img src="images/parts_overview.png" alt="All parts" width="900">
</p>

| Part | Name in the CAD | Quantity |
|---|---|---|
| Base | `base_link` | 1 |
| Link 1 (first bracket, also the frame of joint 1) | `link1_v4` | 1 |
| Hinge frame | `hinge_frame_v3` | 4 (joints 2 to 5) |
| Link, 105.5 mm | `universal_link_v5` | 1 (between joints 2 and 3) |
| Link, 65.5 mm | `universal_link_v6` | 1 (between joints 3 and 4) |
| Link, 45.5 mm | `universal_link_v7` | 2 (between joints 4 and 5, and 5 and 6) |
| Fixed jaw with wrist plate (also the frame of joint 6) | `EF_lower_jaw` | 1 |
| Moving jaw | `EF_upper_jaw` | 1 |
| Servo motor, **buy** | see below | 7 (6 joints + gripper) |

The link length is measured from the centre of the link's end plate to the centre of the next motor's hole pattern. The names in the table are the part names inside the CAD; adjust them if your STEP files are named differently.

### Motor to use

The motor mounts are designed around the screw-hole pattern of the **Dynamixel XL430** servo (for example the XL430-W250), and the example arm uses 7 of them. Other servos with the same hole pattern should fit too, but I have not checked any of them. Dynamixel is a trademark of ROBOTIS; this project is not affiliated with or endorsed by ROBOTIS, and the repository contains no CAD of the real motor.

Also needed (not included): screws and nuts for the servo holes, servo cables, and a power supply and controller for the servos (for example a U2D2).

**Screws:** the screw sizes were read from the hole diameters in the CAD (about 2.2 mm and 2.7 mm for most holes, which suggests M2 and M2.5). I have not checked this against real screws or the motor datasheet. Please verify against the datasheet of your servo before ordering.

**Printing (suggestion, untested):** PETG, nylon or PLA+; at least 3 perimeters and 30 to 40 % infill, because the brackets carry the motor torque. Print each part with its largest flat face on the bed and add supports where your slicer shows overhangs. Holes usually print 0.1 to 0.2 mm tighter than designed, so test-fit one part first.

## 3. Design your own Clawzilla

Clawzilla G1 has fixed link lengths and a fixed joint layout. If you want **other link lengths or other joint orientations**, design your own Clawzilla with the cobot designer on **[acuiladesigner.com](https://acuiladesigner.com)**: choose the number of joints (up to 7), the length of every link and the axis of every joint. The designer places the motors, hinge frames and links on the screw holes, shows the kinematics, and exports a print list and a ROS 2 / MuJoCo package for your own design.

<p align="center">
  <img src="images/acuila_designer_demo.gif" alt="Acuila Designer: changing link lengths and joint directions" width="900"><br>
  <em>The cobot designer (acuiladesigner.com): change the link lengths and the joint axes, and the robot updates.</em>
</p>

## 4. Assembly

<p align="center">
  <img src="images/assembly_steps.png" alt="Assembly steps 1 to 6" width="900"><br>
  <em>Orange = the part added in that step.</em>
</p>

**The rule:** two parts connect face to face. The hole pattern on one face must land on the hole pattern of the other face, and the parts must not collide. Everything below follows from this rule.

1. **Base.** Start with the base plate.
2. **Motor 1.** Put the first servo into the pocket of the base. The shaft points up. Fix the motor to the base through the matching holes of the pocket wall.
3. **Link 1.** Put link 1 on the horn of motor 1 (the ring of 8 holes around the shaft). When joint 1 turns, link 1 turns with it.
4. **Motor 2.** Fix the second servo on the top plate of link 1 with its back (bottom) face down, so the shaft points sideways (see section 5 for a second way).
5. **Hinge frame.** The hinge frame goes around motor 2: the plate with the ring of holes goes on the motor horn, so the frame turns with the shaft.
6. **Link.** Fix the link (105.5 mm for the first one) on the free plate of the hinge frame. On the vertical wall of its L-shaped end, the next motor is screwed on with its back (bottom) face.
7. **Repeat** motor → hinge frame → link for joints 3, 4 and 5, with the 65.5 mm, 45.5 mm and 45.5 mm links.
8. **Joint 6 and the gripper.** The wrist plate of the fixed jaw is the frame of joint 6. The seventh motor sits in the wrist housing of the fixed jaw and drives the moving jaw. Fix the moving jaw on the motor horn. The picture below shows the gripper and the motor position.

Between steps, turn each joint by hand and check that nothing collides before you tighten all screws.

<p align="center">
  <img src="images/options_gripper.png" alt="Gripper closed, half open and open" width="900"><br>
  <em>The gripper: closed, half open and fully open (5 cm), and the motor in the wrist housing.</em>
</p>

## 5. How each part seats

Every part of Clawzilla G1 has one fixed seating, shown below, and the pictures were generated from the same hole-matching rules as the CAD assembly (holes line up, no collisions). Other seatings of the motors and links on the screw holes exist, but G1 does not use them. To try other joint orientations, design your own Clawzilla with the [Acuila Designer](https://acuiladesigner.com) (section 3).

### Base, motor 1 and link 1

The first motor sits in the pocket of the base with the shaft up, and link 1 goes on its horn.

<p align="center"><img src="images/options_base.png" alt="Base, motor 1 and link 1" width="900"></p>

### Motor 2 on link 1

As assembled, motor 2 sits with its back (bottom) face on the top plate of link 1, shaft pointing sideways (top right). A second way is to screw the same back face to the vertical wall of link 1, with the shaft also pointing sideways (bottom right).

<p align="center"><img src="images/options_link1.png" alt="Motor 2 on link 1" width="900"></p>

### Hinge frame

The hinge frame goes around the motor (right).

<p align="center"><img src="images/options_hinge.png" alt="Hinge frame" width="900"></p>

### Link on the hinge frame

At joints 2 to 4 of Clawzilla G1 the link stands straight on the top plate of the hinge frame (top left). At joint 5 the link lies sideways on the frame (top right), so that the last motor and the gripper come out as in the home pose. The two pictures in the bottom row also fit on the screw holes, but G1 does not use them.

<p align="center"><img src="images/options_hinge_link.png" alt="Link on the hinge frame" width="900"></p>

### Links and the next motor

The next motor is screwed with its back (bottom) face to the L-shaped wall of the link. The first and third pictures show this on the 105.5 and 45.5 mm links as in the assembled robot. The second and fourth pictures show other ways to fix the motor on the same link: turned by 90°, so the shaft points away from the wall (65.5 mm link) or sideways (45.5 mm link). The same positions are possible on all three links.

<p align="center"><img src="images/options_link.png" alt="Links and the next motor" width="900"></p>

## 6. Kinematics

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

## 7. ROS 2

This was tested with **ROS 2 Jazzy** on Ubuntu 24.04 (running in WSL 2 on Windows). Other ROS 2 versions such as Humble should work too, but I have not tried them.

<p align="center">
  <img src="images/ros2_rviz.png" alt="Clawzilla in RViz with the joint sliders" width="900"><br>
  <em>Clawzilla in RViz. The slider window moves every joint and the gripper.</em>
</p>

### Step 1: Install ROS 2

ROS 2 versions are called distributions. Use the one that matches your Ubuntu version:

| Ubuntu | ROS 2 distribution | Install guide |
|---|---|---|
| 24.04 | Jazzy (tested) | https://docs.ros.org/en/jazzy/Installation.html |
| 22.04 | Humble | https://docs.ros.org/en/humble/Installation.html |

The list of all distributions is here: https://docs.ros.org/en/rolling/Releases.html

For the Ubuntu 24.04 / Jazzy install, follow the official guide at the link above (it sets the locale and adds the ROS package source), then install the desktop version, which includes RViz:

```bash
sudo apt install ros-jazzy-desktop
```

**Windows:** install Ubuntu 24.04 in WSL 2 (https://learn.microsoft.com/windows/wsl/install) and follow the Ubuntu steps inside it. Windows 11 shows the RViz window automatically. Keep the files inside the Linux home folder (`~`), not under `/mnt/c/...`.

Check that it works. This should list your distribution:

```bash
ls /opt/ros
```

### Step 2: Install the extra tools

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install -y git python3-colcon-common-extensions \
  ros-jazzy-joint-state-publisher-gui ros-jazzy-robot-state-publisher ros-jazzy-rviz2 python3-numpy
```

If you use another distribution, replace `jazzy` with its name.

### Step 3: Create a ROS 2 workspace

```bash
mkdir -p ~/ros2_ws/src
```

### Step 4: Get the Clawzilla package from this repository

```bash
cd ~
git clone https://github.com/arjunvallyath234/clawzilla.git
cp -r ~/clawzilla/simulation/clawzilla_description ~/ros2_ws/src/
```

### Step 5: Build the package

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select clawzilla_description
source install/setup.bash
```

The build should end with `Summary: 1 package finished`.

### Step 6: Run the simulation

```bash
ros2 launch clawzilla_description display.launch.py      # RViz and a slider window: move the joints with the sliders
```

Or the inverse-kinematics demo, where the tool follows a circle and the joint angles come from inverse kinematics:

```bash
ros2 launch clawzilla_description ik_demo.launch.py
```

<p align="center">
  <img src="images/ros2_ik_demo.gif" alt="Inverse kinematics demo in RViz" width="640"><br>
  <em>The inverse-kinematics demo in RViz.</em>
</p>

In every new terminal, run these two lines first, otherwise ROS 2 will not find the package:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
```

### If something goes wrong

- **`Package 'clawzilla_description' not found`:** you did not run `source ~/ros2_ws/install/setup.bash` in this terminal.
- **`colcon: command not found`:** install it with `sudo apt install python3-colcon-common-extensions`.
- **RViz does not open in WSL:** run `echo $DISPLAY`. If it prints nothing, update WSL from Windows (`wsl --update`), restart it with `wsl --shutdown`, and try again.
- **The arm looks wrong or the sliders do nothing:** please report it with the form at the top of this page.

## 8. MuJoCo

This was tested on Ubuntu 24.04 (WSL 2 on Windows). MuJoCo does not need ROS 2.

<p align="center">
  <img src="images/mujoco_demo.gif" alt="Clawzilla in MuJoCo" width="580"><br>
  <em>Clawzilla in MuJoCo: the tool follows a circle (inverse kinematics) while the gripper opens and closes.</em>
</p>

### Step 1: Install MuJoCo

Ubuntu 24.04 does not allow a plain `pip install` outside a virtual environment, so create one first:

```bash
sudo apt install -y python3-venv python3-pip git
python3 -m venv ~/mj_env
source ~/mj_env/bin/activate
pip install mujoco numpy
python3 -c "import mujoco; print('MuJoCo', mujoco.__version__)"
```

This should print the MuJoCo version.

### Step 2: Get the files

Skip this if you already cloned the repository for ROS 2.

```bash
cd ~
git clone https://github.com/arjunvallyath234/clawzilla.git
```

### Step 3: Run the simulation

```bash
source ~/mj_env/bin/activate        # in every new terminal
cd ~/clawzilla/simulation/clawzilla_description
python3 scripts/view_mujoco.py                 # the tool follows a circle, the gripper opens and closes
python3 scripts/view_mujoco.py --demo hold     # hold the home pose; pause with Space and drag joints in the Joint panel
python3 scripts/view_mujoco.py --demo swing    # joint 1 swings left and right
```

Close the viewer window to stop. On macOS start it with `mjpython` instead of `python3`.

A URDF has no motors, so the script adds a PD controller and gravity compensation to every joint. Contacts between parts are off by default.

## 9. Good to know

- **Nothing has been printed.** See the warning at the top. If you print it, please tell me what needed fixing.
- **The motor in the simulation is a placeholder.** `meshes/motor_placeholder.stl` is a simplified body with the outline of a Dynamixel XL430, for display only. It is not an official model, and this repository contains no CAD of the real motor. Dynamixel is a trademark of ROBOTIS; this project is not affiliated with or endorsed by ROBOTIS. Any servo with the same hole pattern can be used.
- **Joint zero is the CAD pose, not the home pose.** Angles in the URDF are in radians; the home pose is stored in `robot_info.json`.
- **Masses are estimates.** Each servo is set to 57.2 g and printed parts to 0.5 g/cm³ (roughly PLA with 30 % infill). Weigh your parts and edit the URDF if the dynamics matter.
- **Joint limits** are set to ±180° and the URDF does not check collisions. Parts that touch in the CAD stop a joint there.
- **Torque:** the URDF uses 1.5 N·m as the effort limit of every joint, a rough figure; check the datasheet of your servo.
- **With fewer than 6 joints** the arm can reach a position but not any orientation, so `ik` ignores the orientation.
- **The images** were saved during the design progress and re-rendered from the current CAD; the STEP files are the reference.
- **Found a bug?** Please report it here: https://forms.gle/VVvzyNC1t9AgEkVYA

## 10. Repository layout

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

## 11. License

Everything in this repository (CAD files, documentation, URDF and Python code) is licensed under the **Apache License 2.0**. See [LICENSE](LICENSE) and [NOTICE](NOTICE). You may use, modify and share it, including commercially. Keep the licence and the copyright notice, and say which files you changed.

The names "Clawzilla" and "Acuila Designer" are not covered by the licence. Dynamixel is a trademark of ROBOTIS; this project is not affiliated with or endorsed by ROBOTIS.
