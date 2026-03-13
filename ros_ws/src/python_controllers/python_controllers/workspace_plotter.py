#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
import numpy as np
import random
from visualization_msgs.msg import Marker 
import matplotlib.pyplot as plt
#import pyvista as pv 


def fk(theta):
    """Forward kinematics function for 5R robot."""

    Twb = np.array([[-1, 0, 0, 0],
                    [ 0,-1, 0, 0],
                    [ 0, 0, 1, 0],
                    [ 0, 0, 0, 1]])
    
    Tbs_fixed = np.array([[1, 0, 0,  0     ],
                          [0, 1, 0, -0.0452],
                          [0, 0, 1,  0.0165],
                          [0, 0, 0,  1     ]])
    Tsu_fixed = np.array([[0, 0, -1,  0     ],
                          [0, 1, 0, -0.0306],
                          [1, 0, 0,  0.1025],
                          [0, 0, 0,  1     ]])
    Tul_fixed = np.array([[1, 0, 0,  0      ],
                          [0, 1, 0,  0.11257],
                          [0, 0, 1, -0.028  ],
                          [0, 0, 0,  1      ]])
    Tlw_fixed = np.array([[0, 0, -1,  0.0052],
                          [1, 0,  0, -0.1349],
                          [0, 0,  1,  0     ],
                          [0, 0,  0,  1     ]])
    Twg_fixed = np.array([[0, 0, -1, -0.0601],
                          [0, 1,  0,  0     ],
                          [1, 0,  0,  0     ],
                          [0, 0,  0,  1     ]])
    
    Tbs = Tbs_fixed @ np.array([[np.cos(theta[0]), -np.sin(theta[0]), 0, 0],
                                [np.sin(theta[0]),  np.cos(theta[0]), 0, 0],
                                [0,              0,                   1, 0],
                                [0,              0,                   0, 1]])
    Tsu = Tsu_fixed @ np.array([[np.cos(theta[1]), -np.sin(theta[1]), 0, 0],
                                [np.sin(theta[1]),  np.cos(theta[1]), 0, 0],
                                [0,              0,                   1, 0],
                                [0,              0,                   0, 1]])
    Tul = Tul_fixed @ np.array([[np.cos(theta[2]), -np.sin(theta[2]), 0, 0],
                                [np.sin(theta[2]),  np.cos(theta[2]), 0, 0],
                                [0,              0,                   1, 0],
                                [0,              0,                   0, 1]])
    Tlw = Tlw_fixed @ np.array([[np.cos(theta[3]), -np.sin(theta[3]), 0, 0],
                                [np.sin(theta[3]),  np.cos(theta[3]), 0, 0],
                                [0,              0,                   1, 0],
                                [0,              0,                   0, 1]])
    Twg = Twg_fixed @ np.array([[np.cos(theta[4]), -np.sin(theta[4]), 0, 0],
                                [np.sin(theta[4]),  np.cos(theta[4]), 0, 0],
                                [0,              0,                   1, 0],
                                [0,              0,                   0, 1]])
    
    # Final transformation matrix
    T = Twb@ Tbs @ Tsu @ Tul @ Tlw @ Twg

    # Extract end-effector position
    x = T[0, 3]
    y = T[1, 3]
    z = T[2, 3]

    return x, y, z, T

# number of samples per joint
# steps = 300000

# theta1 = np.linspace(-1.975, 2.172, steps)
# theta2= np.linspace(-2.116, 1.790, steps)
# theta3 = np.linspace(-1.736, 1.649, steps)
# theta4 = np.linspace(-1.685, 1.793, steps)
# theta5 = np.linspace(-np.pi, np.pi, steps)

samples = 500000

x_vals = np.zeros(samples)
y_vals = np.zeros(samples)
z_vals = np.zeros(samples)

for i in range(samples):

    theta = [
        np.random.uniform(-1.975, 2.172),
        np.random.uniform(-2.116, 1.790),
        np.random.uniform(-1.736, 1.649),
        np.random.uniform(-1.685, 1.793),
        np.random.uniform(-np.pi, np.pi)
    ]

    x, y, z, _ = fk(theta)

    x_vals[i] = x
    y_vals[i] = y
    z_vals[i] = z

fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')
ax.scatter(x_vals, y_vals, z_vals, s=0.2, alpha=0.2)
ax.set_xlabel("X")
ax.set_ylabel("Y")
ax.set_zlabel("Z")
ax.set_box_aspect([1,1,1])
ax.set_title("Reachable Workspace of 5R Robot")

plt.show()

# class WorkspaceNode(Node):
#     """ROS2 Node that publishes random points in the robot workspace."""

#     def __init__(self):
#         super().__init__('workspace_node')
#         self.publisher = self.create_publisher(Marker,'workspace_marker',10)

#         # Publish at 100 Hz
#         self.timer = self.create_timer(0.01, self.publish_workspace)

#         self.marker = Marker()
#         self.marker.header.frame_id = "base"
#         self.marker.ns = "workspace"
#         self.marker.id = 0
#         self.marker.type = Marker.POINTS
#         self.marker.action = Marker.ADD

#         self.marker.scale.x = 0.005
#         self.marker.scale.y = 0.005

#         self.marker.color.r = 0.0
#         self.marker.color.g = 1.0
#         self.marker.color.b = 0.0
#         self.marker.color.a = 1.0

#     def publish_workspace(self):

#         theta = [random.uniform(-np.pi, np.pi) for _ in range(5)]

#         x, y, z = fk(theta)

#         p = Point()
#         p.x = float(x)
#         p.y = float(y)
#         p.z = float(z)
#         self.marker.points.append(p)

#         self.marker.header.stamp = self.get_clock().now().to_msg()

#         self.publisher.publish(self.marker)


# def main(args=None):

#     rclpy.init(args=args)

#     node = WorkspaceNode()

#     rclpy.spin(node)

#     node.destroy_node()
#     rclpy.shutdown()


# if __name__ == '__main__':
#     main()