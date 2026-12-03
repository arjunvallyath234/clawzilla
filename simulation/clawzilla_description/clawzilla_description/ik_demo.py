"""
ROS 2 node: the tool of the Clawzilla follows a circle, the joint angles come from inverse kinematics.
It publishes sensor_msgs/JointState on /joint_states, so RViz (with robot_state_publisher) shows the arm moving.

    ros2 launch clawzilla_description ik_demo.launch.py
"""
import math
import pathlib

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import JointState

from clawzilla_description.kinematics import Arm, circle_targets


class IkDemo(Node):
    def __init__(self):
        super().__init__("clawzilla_ik_demo")
        share = pathlib.Path(get_package_share_directory("clawzilla_description"))
        self.arm = Arm(share / "urdf" / "clawzilla.urdf")
        info_file = share / "robot_info.json"
        home = np.zeros(self.arm.n)
        if info_file.exists():
            import json
            home = np.radians(json.loads(info_file.read_text()).get("home_deg", [0.0] * self.arm.n))
        self.q = home
        centre = self.arm.fk(home)[:3, 3]
        self.targets = circle_targets(centre, radius=0.03, steps=120)
        self.k = 0
        self.t0 = self.get_clock().now()
        self.pub = self.create_publisher(JointState, "joint_states", 10)
        self.timer = self.create_timer(1.0 / 30.0, self.step)
        self.get_logger().info(f"IK demo: {self.arm.n} joints, the tool follows a circle of 3 cm around its home position")

    def step(self):
        goal = self.targets[self.k % len(self.targets)]
        self.k += 1
        self.q, ok, _ = self.arm.ik(goal, q0=self.q, restarts=0, max_iter=60)          # warm start from the last solution
        t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
        opening = 0.5 + 0.5 * math.sin(2 * math.pi * t / 6.0)                           # gripper opens and closes
        grip = self.arm.gripper(opening)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.arm.names) + list(grip.keys())
        msg.position = [float(v) for v in self.q] + [float(v) for v in grip.values()]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = IkDemo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
