#!/usr/bin/env python3
"""Publish fake Vicon marker poses for TorsoTiltPBVS

Usage:
    python3 fake_vicon_publisher.py
    python3 fake_vicon_publisher.py --base-topic /vicon/base --ee-topic /vicon/ee
"""
import argparse
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def quat_from_rpy(roll, pitch, yaw):
    """Standard ROS (x, y, z, w) quaternion from roll/pitch/yaw [rad]."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def quat_mul(a, b):
    """Hamilton product of two (x, y, z, w) quaternions, a then b applied on top."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


class FakeViconPublisher(Node):
    def __init__(self, args):
        super().__init__('fake_vicon_publisher')
        self.args = args
        self.pub_base = self.create_publisher(PoseStamped, args.base_topic, 10)
        self.pub_ee = self.create_publisher(PoseStamped, args.ee_topic, 10)
        self.t = 0.0
        self.dt = 1.0 / args.hz
        self.torso_baseline_quat = quat_from_rpy(*args.torso_baseline_rpy)
        self.create_timer(self.dt, self.timer_callback)
        self.get_logger().info(
            f'publishing fake base pose on {args.base_topic}, '
            f'fake ee pose on {args.ee_topic}, at {args.hz:g} Hz')

    def jitter(self):
        return np.random.normal(0.0, self.args.noise_mm / 1000.0, 3)

    def publish_pose(self, publisher, position, quat):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'vicon'
        px, py, pz = position + self.jitter()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = px, py, pz
        qx, qy, qz, qw = quat
        (msg.pose.orientation.x, msg.pose.orientation.y,
         msg.pose.orientation.z, msg.pose.orientation.w) = qx, qy, qz, qw
        publisher.publish(msg)

    def timer_callback(self):
        self.t += self.dt
        omega = 2.0 * math.pi / self.args.tilt_period_s
        amp = math.radians(self.args.tilt_amplitude_deg)
        roll = amp * math.sin(omega * self.t)
        pitch = 0.5 * amp * math.sin(0.5 * omega * self.t + math.pi / 4.0)
        sway = quat_from_rpy(roll, pitch, 0.0)
        base_quat = quat_mul(sway, self.torso_baseline_quat)
        self.publish_pose(self.pub_base, np.array(self.args.base_position), base_quat)
        ee_roll = self.args.ee_disturbance_gain * roll
        ee_pitch = self.args.ee_disturbance_gain * pitch
        ee_quat = quat_from_rpy(ee_roll, ee_pitch, 0.0)
        self.publish_pose(self.pub_ee, np.array(self.args.ee_position), ee_quat)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--base-topic', default='/third_arm_1/vicon/base')
    parser.add_argument('--ee-topic', default='/third_arm_1/vicon/ee')
    parser.add_argument('--hz', type=float, default=100.0)
    parser.add_argument('--tilt-amplitude-deg', type=float, default=15.0,
                        help='Peak torso roll amplitude (pitch follows at half that)')
    parser.add_argument('--tilt-period-s', type=float, default=4.0)
    parser.add_argument('--torso-baseline-rpy', type=float, nargs=3, default=[0.0, math.pi / 2.0, 0.0],
                        metavar=('ROLL', 'PITCH', 'YAW'),
                        help='Standing-forward mount orientation [rad] the sway is applied on top '
                             'of; keep in sync with PBVSRobogamiController.in.yaml\'s torsoInitialRPY')
    parser.add_argument('--noise-mm', type=float, default=2.0,
                        help='Gaussian position jitter std-dev, simulating marker noise')
    parser.add_argument('--ee-disturbance-gain', type=float, default=1.0,
                        help='Fraction of the torso sway (roll/pitch) reported as the cup\'s own '
                             'tilt on the ee topic, simulating an uncompensated mechanism; '
                             '0 reproduces the old always-level ee reading')
    parser.add_argument('--base-position', type=float, nargs=3, default=[0.0, 0.0, 0.0],
                        metavar=('X', 'Y', 'Z'))
    parser.add_argument('--ee-position', type=float, nargs=3, default=[0.0, 0.0, 0.0],
                        metavar=('X', 'Y', 'Z'))
    args = parser.parse_args()

    rclpy.init()
    node = FakeViconPublisher(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
