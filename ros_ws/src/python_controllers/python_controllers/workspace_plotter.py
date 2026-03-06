#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
import numpy as np
import random


def fk(theta):
    """Forward kinematics function for 5R robot."""
    Tbs = np.array([[np.cos(theta[0]), -np.sin(theta[0]), 0, 0],
                    [np.sin(theta[0]),  np.cos(theta[0]), 0, -0.0452],
                    [0,                 0,                1, 0.0165],
                    [0,                 0,                0, 1]])

    Tsu = np.array([[-np.cos(theta[1]),  np.sin(theta[1]), 0, 0],
                    [ np.sin(theta[1]),  np.cos(theta[1]), 0, -0.0306],
                    [0,                  0,               -1, 0.1025],
                    [0,                  0,                0, 1]])

    Tul = np.array([[np.cos(theta[2]), -np.sin(theta[2]), 0, 0],
                    [np.sin(theta[2]),  np.cos(theta[2]), 0, 0.11257],
                    [0,                 0,               -1, -0.028],
                    [0,                 0,                0, 1]])

    Tlw = np.array([[-np.cos(theta[3]),  np.sin(theta[3]), 0, 0.0052],
                    [-np.sin(theta[3]), -np.cos(theta[3]), 0, -0.1349],
                    [0,                  0,                1, 0],
                    [0,                  0,                0, 1]])

    Twg = np.array([[-np.cos(theta[4]),  np.sin(theta[4]), 0, -0.0601],
                    [ np.sin(theta[4]),  np.cos(theta[4]), 0, 0],
                    [0,                  0,                1, 0],
                    [0,                  0,                0, 1]])

    # Final transformation matrix
    T = Tbs @ Tsu @ Tul @ Tlw @ Twg

    # Extract end-effector position
    x = T[0, 3]
    y = T[1, 3]
    z = T[2, 3]

    return x, y, z


class WorkspaceNode(Node):
    """ROS2 Node that publishes random points in the robot workspace."""

    def __init__(self):
        super().__init__('workspace_node')
        self.publisher_ = self.create_publisher(PointStamped, 'workspace', 10)
        # Publish at 100 Hz
        self.timer = self.create_timer(0.01, self.publish_point)

    def publish_point(self):
        theta = [random.uniform(-np.pi, np.pi) for _ in range(5)]
        x, y, z = fk(theta)

        msg = PointStamped()
        msg.header.frame_id = "base"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.point.x = float(x)
        msg.point.y = float(y)
        msg.point.z = float(z)

        self.publisher_.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = WorkspaceNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()