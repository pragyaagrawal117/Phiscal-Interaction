import rclpy
import numpy as np
from rclpy.node import Node

from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class PickPlace(Node):

    def __init__(self):
        super().__init__('pick_place')

        self.publisher = self.create_publisher(JointTrajectory, 'joint_cmds', 10)

        self.joint_names = [
            "Shoulder_Rotation",
            "Shoulder_Pitch",
            "Elbow",
            "Wrist_Pitch",
            "Wrist_Roll",
            "Gripper"
        ]

        self._HOME = [
            np.deg2rad(0),
            np.deg2rad(105),
            np.deg2rad(-70),
            np.deg2rad(-60),
            np.deg2rad(0),
            1.0
        ]

        self.pick = [0.2, 1.5, -1.1, -1.2, 0, 1.0]
        self.grasp = [0.2, 1.5, -1.1, -1.2, 0, 0.3]
        self.place = [-0.2, 1.5, -1.1, -1.2, 0, 0.3]
        self.release = [-0.2, 1.5, -1.1, -1.2, 0, 1.0]

        self.sequence = [
            self._HOME,
            self.pick,
            self.grasp,
            self.place,
            self.release,
            self._HOME
        ]

        self.step = 0
        self.timer = self.create_timer(0.1, self.next_step)
    
    def next_step(self):

        if self.step >= len(self.sequence):
            return

        msg = JointTrajectory()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.joint_names = self.joint_names

        point = JointTrajectoryPoint()
        point.positions = self.sequence[self.step]
        point.time_from_start.sec = 2
        point.time_from_start.nanosec = 0

        msg.points = [point]

        self.publisher.publish(msg)

        self.get_logger().info(f"Moving to step {self.step}")

        self.step += 1


def main(args=None):

    rclpy.init(args=args)
    node = PickPlace()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()