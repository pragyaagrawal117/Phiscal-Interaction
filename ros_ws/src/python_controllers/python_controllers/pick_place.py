import rclpy
import numpy as np
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class PointToPointTraj(Node):
    def __init__(self):
        super().__init__('point_to_point_traj')
        self._publisher = self.create_publisher(JointTrajectory, 'joint_cmds', 10)

        # Home configuration (same as before)
        self._HOME = np.array([
            0.0,                   # Shoulder_Rotation
            1.83259571,            # Shoulder_Pitch 
            -1.22173048,           # Elbow
            -1.04719755,           # Wrist_Pitch
            0.0,                   # Wrist_Roll
            0.1                    # Gripper
        ])

        # Location1: gripper open
        self.THETA1_OPEN = np.array([0.18867963, -0.1150485585, -0.740912716, -0.84062146, -0.0061359, 0.4])
        # Location1: gripper closed
        self.THETA1_GRASP = np.array([0.18867963, -0.1150485585, -0.740912716, -0.84062146, -0.0061359, 0.1])
        # Location2: gripper closed
        self.THETA2_GRASP = np.array([-0.3344078, -0.225495, -0.598252, -0.851359, -0.0030679, 0.1])
        # Location2: gripper open
        self.THETA2_OPEN = np.array([-0.3344078, -0.225495, -0.598252, -0.851359, -0.0030679, 0.4])


        # Sequence: home -> location1 -> home -> location2 -> home -> location2 -> home -> location1 -> home
        self.sequence = [
            self._HOME,
            self.THETA1_OPEN,    #location1  
            self.THETA1_GRASP,   
            self._HOME,
            self.THETA2_GRASP,  #location2
            self.THETA2_OPEN,   
            self._HOME,        
            self.THETA2_OPEN,   #location2
            self.THETA2_GRASP, 
            self._HOME,        
            self.THETA1_GRASP,  #location1
            self.THETA1_OPEN, 
            self._HOME, 
        ]

        self.segment_time = 5.0  # seconds per segment
        self.segment = 0
        self.start_time = self.get_clock().now()
        self.timer = self.create_timer(0.04, self.timer_callback)

        # Joint names (make sure these match the robot URDF exactly)
        self.joint_names = [
            "Shoulder_Rotation",
            "Shoulder_Pitch",
            "Elbow",
            "Wrist_Pitch",
            "Wrist_Roll",
            "Gripper"
        ]

    def timer_callback(self):
        if self.segment >= len(self.sequence) - 1:
            return  # finished all segments

        now = self.get_clock().now()
        t = (now - self.start_time).nanoseconds * 1e-9

        # linear interpolation between start and end of current segment
        alpha = min(t / self.segment_time, 1.0)

        # Smooth interpolation
        s = 0.5 * (1 - np.cos(np.pi * alpha))

        q_start = self.sequence[self.segment]
        q_end = self.sequence[self.segment + 1]
        q = (1 - s) * q_start + s * q_end

        msg = JointTrajectory()
        msg.header.stamp = now.to_msg()
        msg.joint_names = self.joint_names

        point = JointTrajectoryPoint()
        point.positions = q.tolist()
        point.time_from_start.sec = 1
        point.time_from_start.nanosec = 0
        msg.points = [point]

        self._publisher.publish(msg)

        if alpha >= 1.0:
            self.segment += 1
            self.start_time = now
            self.get_logger().info(f"Reached segment {self.segment}")


def main(args=None):
    rclpy.init(args=args)
    node = PointToPointTraj()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

