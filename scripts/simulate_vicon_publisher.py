#!/usr/bin/env python3
"""Simulate Vicon marker poses for TorsoTiltPBVS

"base" is a scripted sinusoidal torso sway (the disturbance driving the test). "ee" is read
back from TF (mc_rtc's ROS plugin already publishes every robot/frame's actual simulated pose,
e.g. control/robogami_3/endEffector) plus marker noise, so it reports the mechanism's real
simulated pose instead of a guessed-at disturbance -- closing the loop the way an actual Vicon
plate on the real cup would.

Usage:
    python3 simulate_vicon_publisher.py
    python3 simulate_vicon_publisher.py --base-topic /vicon/base --ee-topic /vicon/ee
"""
import argparse
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import ConnectivityException, ExtrapolationException, LookupException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener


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


class SimulateViconPublisher(Node):
    def __init__(self, args):
        super().__init__('simulate_vicon_publisher')
        self.args = args
        self.pub_base = self.create_publisher(PoseStamped, args.base_topic, 10)
        self.pub_ee = self.create_publisher(PoseStamped, args.ee_topic, 10)
        self.t = 0.0
        self.dt = 1.0 / args.hz
        self.torso_baseline_quat = quat_from_rpy(*args.torso_baseline_rpy)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(self.dt, self.timer_callback)
        self.get_logger().info(
            f'publishing simulated base pose on {args.base_topic} (scripted sway), '
            f'simulated ee pose on {args.ee_topic} (read back from TF {args.ee_tf_frame}, '
            f'relative to {args.tf_root_frame}), at {args.hz:g} Hz')

    def jitter(self):
        return np.random.normal(0.0, self.args.noise_mm / 1000.0, 3)

    def rot_jitter_quat(self):
        """Small random rotation, simulating orientation noise on a tracked rigid body. Call once
        per published topic per tick, so base and ee get independent noise realizations."""
        noise_rad = math.radians(self.args.rot_noise_deg)
        roll, pitch, yaw = np.random.normal(0.0, noise_rad, 3)
        return quat_from_rpy(roll, pitch, yaw)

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
        base_quat = quat_mul(self.rot_jitter_quat(), base_quat)
        self.publish_pose(self.pub_base, np.array(self.args.base_position), base_quat)

        # Read the simulated end-effector pose via TF. Republish it with marker noise
        try:
            tf = self.tf_buffer.lookup_transform(self.args.tf_root_frame, self.args.ee_tf_frame, Time())
        except (LookupException, ConnectivityException, ExtrapolationException) as e:
            self.get_logger().warn(f'TF lookup for {self.args.ee_tf_frame} failed: {e}',
                                   throttle_duration_sec=2.0)
            return
        t, q = tf.transform.translation, tf.transform.rotation
        ee_quat = quat_mul(self.rot_jitter_quat(), (q.x, q.y, q.z, q.w))
        self.publish_pose(self.pub_ee, np.array([t.x, t.y, t.z]), ee_quat)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--base-topic', default='/third_arm_1/vicon/base')
    parser.add_argument('--ee-topic', default='/third_arm_1/vicon/ee')
    parser.add_argument('--hz', type=float, default=100.0)
    parser.add_argument('--tilt-amplitude-deg', type=float, default=40.0,
                        help='Peak torso roll amplitude (pitch follows at half that)')
    parser.add_argument('--tilt-period-s', type=float, default=4.0)
    parser.add_argument('--torso-baseline-rpy', type=float, nargs=3, default=[0.0, 0.0, 0.0],
                        metavar=('ROLL', 'PITCH', 'YAW'),
                        help='Standing-forward mount orientation [rad] the sway is applied on top '
                             'of; keep in sync with PBVSRobogamiController.in.yaml\'s torsoInitialRPY '
                             '(0 here since person_description\'s "torso" frame is aligned with '
                             'robot_map by construction')
    parser.add_argument('--noise-mm', type=float, default=2.0,
                        help='Gaussian position jitter std-dev, simulating marker noise')
    parser.add_argument('--rot-noise-deg', type=float, default=1.0,
                        help='Gaussian orientation jitter std-dev (deg, per axis), independently '
                             'applied to base and ee, simulating marker-tracking noise on a real '
                             'rigid body; this is the noise that actually reaches eeTask_ (and '
                             'torsoTask_\'s rotation target), since dimWeight zeroes out position')
    parser.add_argument('--base-position', type=float, nargs=3, default=[0.0, 0.0, 0.0],
                        metavar=('X', 'Y', 'Z'))
    parser.add_argument('--ee-tf-frame', default='control/robogami_3/endEffector',
                        help='TF frame to read the cup\'s actual simulated pose from (published by '
                             'mc_rtc\'s ROS plugin); update the robogami_N index to match '
                             'PBVSRobogamiController.in.yaml\'s numModules')
    parser.add_argument('--tf-root-frame', default='robot_map',
                        help='TF root frame --ee-tf-frame is looked up relative to')
    args = parser.parse_args()

    rclpy.init()
    node = SimulateViconPublisher(args)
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
