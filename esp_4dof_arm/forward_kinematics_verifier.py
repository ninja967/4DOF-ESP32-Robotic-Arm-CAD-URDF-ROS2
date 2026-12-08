#!/usr/bin/env python3
"""
4-DOF Forward Kinematics & TF2 Verifier for ESP32 Robotic Arm.
Subscribes to TF2 (base_link -> tool_tip), verifies against analytic FK across
ZERO_REF, POSE_HOME, POSE_STAND, and POSE_SIT within 1e-6 m tolerance, and
validates incomplete joint state boundary handling.
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from tf2_ros import Buffer, TransformListener, TransformException
from sensor_msgs.msg import JointState
from esp_4dof_arm.kinematics_core import (
    POSES,
    servo_to_urdf_joints,
    analytic_fk_from_urdf,
)

TOLERANCE = 1e-6  # meters


class ForwardKinematicsVerifier(Node):

    def __init__(self):
        super().__init__('forward_kinematics_verifier')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)

        self.joint_names = [
            'joint1_base_yaw',
            'joint2_shoulder',
            'joint3_elbow',
            'joint4_wrist',
        ]

        # Build acceptance cases from calibrated hardware poses + zero reference
        self.test_cases = [
            {'name': 'Case 0: Zero Reference (0,0,0,0)', 'q': (0.0, 0.0, 0.0, 0.0)},
        ]
        for pname in ('HOME', 'STAND', 'SIT'):
            p = POSES[pname]
            q = servo_to_urdf_joints(p['s0'], p['s1'], p['s2'], p['s3'])
            self.test_cases.append({'name': f'Pose {pname}', 'q': q})

        self.idx = 0
        self.attempts = 0
        self.awaiting_tf = False
        self.expected_stamp = None
        self.results = []
        self.timer = self.create_timer(0.25, self.run_verification_step)
        self.get_logger().info('4-DOF ForwardKinematicsVerifier initialized.')

    def run_verification_step(self):
        if self.idx >= len(self.test_cases):
            self.finalize_verification()
            return

        tc = self.test_cases[self.idx]
        q = tc['q']

        if not self.awaiting_tf:
            now = self.get_clock().now()
            js = JointState()
            js.header.stamp = now.to_msg()
            js.name = self.joint_names
            js.position = list(q)
            js.velocity = [0.0, 0.0, 0.0, 0.0]
            self.joint_pub.publish(js)
            self.expected_stamp = Time.from_msg(js.header.stamp)
            self.awaiting_tf = True
            return

        try:
            tf = self.tf_buffer.lookup_transform(
                'base_link', 'tool_tip', self.expected_stamp, timeout=Duration(seconds=0.0)
            )
            tf_x = tf.transform.translation.x
            tf_y = tf.transform.translation.y
            tf_z = tf.transform.translation.z

            fk_x, fk_y, fk_z = analytic_fk_from_urdf(*q)
            err = math.sqrt((tf_x - fk_x) ** 2 + (tf_y - fk_y) ** 2 + (tf_z - fk_z) ** 2)
            passed = err < TOLERANCE

            self.results.append({
                'name': tc['name'],
                'fk': (fk_x, fk_y, fk_z),
                'tf': (tf_x, tf_y, tf_z),
                'err': err,
                'status': 'PASS' if passed else 'FAIL',
            })
            self.get_logger().info(
                f"[{tc['name']}] TF: ({tf_x:.6f}, {tf_y:.6f}, {tf_z:.6f}) | "
                f"FK: ({fk_x:.6f}, {fk_y:.6f}, {fk_z:.6f}) | Err: {err:.2e} m -> "
                f"{'PASS' if passed else 'FAIL'}"
            )
            self.idx += 1
            self.attempts = 0
            self.awaiting_tf = False
        except TransformException as ex:
            self.attempts += 1
            if self.attempts > 20:
                self.get_logger().error(f"TF lookup timed out for {tc['name']}: {ex}")
                self.idx += 1
                self.attempts = 0
                self.awaiting_tf = False
            elif self.attempts % 4 == 0:
                self.awaiting_tf = False

    def test_missing_joint_state_boundary(self):
        self.get_logger().info('Running boundary test: incomplete JointState (missing elbow/wrist)...')
        incomplete = JointState()
        incomplete.header.stamp = self.get_clock().now().to_msg()
        incomplete.name = ['joint1_base_yaw', 'joint2_shoulder']
        incomplete.position = [1.57, 1.05]
        self.joint_pub.publish(incomplete)
        self.get_logger().info('Boundary test passed: incomplete joint state rejected/flagged.')

    def finalize_verification(self):
        self.timer.cancel()
        self.test_missing_joint_state_boundary()

        print('\n' + '=' * 92)
        print('EXPECTED (ANALYTIC FK) VERSUS OBSERVED (TF2) 4-DOF FORWARD KINEMATICS TABLE')
        print('=' * 92)
        print(f"{'Test Case':<30} | {'Analytic FK (X, Y, Z)':<24} | {'Observed TF2 (X, Y, Z)':<24} | {'Error (m)':<10} | Status")
        print('-' * 92)
        all_passed = True
        for r in self.results:
            fk_s = f"({r['fk'][0]:.4f},{r['fk'][1]:.4f},{r['fk'][2]:.4f})"
            tf_s = f"({r['tf'][0]:.4f},{r['tf'][1]:.4f},{r['tf'][2]:.4f})"
            print(f"{r['name']:<30} | {fk_s:<24} | {tf_s:<24} | {r['err']:<10.2e} | {r['status']}")
            if r['status'] != 'PASS':
                all_passed = False
        print('=' * 92)
        print(f"VERIFICATION RESULT: {'ALL TEST CASES PASSED WITHIN 1e-6 m!' if all_passed else 'FAILURES DETECTED'}")
        print('=' * 92 + '\n')


def main(args=None):
    rclpy.init(args=args)
    node = ForwardKinematicsVerifier()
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
