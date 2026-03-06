#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
import numpy as np
import random
from visualization_msgs.msg import Marker 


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
        self.publisher_ = self.create_publisher(Marker,'workspace_marker',10)

        # Publish at 100 Hz
        self.timer = self.create_timer(0.01, self.publish_workspace)

        self.marker = Marker()
        self.marker.header.frame_id = "base"
        self.marker.ns = "workspace"
        self.marker.id = 0
        self.marker.type = Marker.POINTS
        self.marker.action = Marker.ADD

        self.marker.scale.x = 0.005
        self.marker.scale.y = 0.005

        self.marker.color.r = 0.0
        self.marker.color.g = 1.0
        self.marker.color.b = 0.0
        self.marker.color.a = 1.0

    def publish_workspace(self):

        theta = [random.uniform(-np.pi, np.pi) for _ in range(5)]

        x, y, z = fk(theta)

        p = Point()
        p.x = float(x)
        p.y = float(y)
        p.z = float(z)
        self.marker.points.append(p)

        self.marker.header.stamp = self.get_clock().now().to_msg()

        self.publisher.publish(self.marker)


def main(args=None):

    rclpy.init(args=args)

    node = WorkspaceNode()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()