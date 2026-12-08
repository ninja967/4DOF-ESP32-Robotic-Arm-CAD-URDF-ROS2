#!/usr/bin/env python3
"""
Sine-Wave Joint State Publisher (20 Hz) for 4-DOF ESP32 Robotic Arm.
Publishes smooth multi-joint trajectories to /joint_states strictly within calibrated
hardware servo bounds mapped to URDF joint radians.
"""

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from esp_4dof_arm.kinematics_core import servo_to_urdf_joints


class SineWaveJointPublisher(Node):

    def __init__(self):
        super().__init__('sine_wave_joint_publisher')
        self.publisher_ = self.create_publisher(JointState, '/joint_states', 10)
        self.timer_period = 0.05  # 20 Hz
        self.timer = self.create_timer(self.timer_period, self.timer_callback)

        self.joint_names = [
            'joint1_base_yaw',
            'joint2_shoulder',
            'joint3_elbow',
            'joint4_wrist',
        ]
        self.start_time = self.get_clock().now()
        self.get_logger().info('4-DOF SineWaveJointPublisher started at 20 Hz.')

    def timer_callback(self):
        now = self.get_clock().now()
        t = (now - self.start_time).nanoseconds * 1e-9

        # Smooth hardware servo oscillations (deg), strictly inside SERVO_LIMITS
        s0 = 90.0 + 50.0 * math.sin(0.4 * t)
        s1 = 45.0 + 35.0 * math.sin(0.6 * t)
        s2 = 85.0 + 45.0 * math.cos(0.7 * t)
        s3 = 100.0 + 40.0 * math.sin(0.8 * t)

        t0, t1, t2, t3 = servo_to_urdf_joints(s0, s1, s2, s3)

        # Analytical derivatives (rad/s)
        v0 = math.radians(50.0 * 0.4 * math.cos(0.4 * t))
        v1 = math.radians(35.0 * 0.6 * math.cos(0.6 * t))
        v2 = math.radians(-45.0 * 0.7 * math.sin(0.7 * t))
        v3 = math.radians(40.0 * 0.8 * math.cos(0.8 * t))

        msg = JointState()
        msg.header.stamp = now.to_msg()
        msg.name = self.joint_names
        msg.position = [t0, t1, t2, t3]
        msg.velocity = [v0, v1, v2, v3]
        msg.effort = [0.0, 0.0, 0.0, 0.0]
        self.publisher_.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SineWaveJointPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
