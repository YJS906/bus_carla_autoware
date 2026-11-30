#!/usr/bin/env python3
"""Isolated ROS integration test for tick-coherent CARLA ground-truth odometry."""
import json
import os
import signal
import subprocess
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '212':
        raise RuntimeError('Requires isolated ROS_DOMAIN_ID=212; never run against the driving graph')
    rclpy.init()
    node = rclpy.create_node('carla_state_sync_regression')
    poses = node.create_publisher(PoseWithCovarianceStamped, '/sync_test/pose', 100)
    twists = node.create_publisher(TwistWithCovarianceStamped, '/sync_test/twist', 100)
    received = []
    subscription = node.create_subscription(Odometry, '/sync_test/odometry', received.append, 100)
    proc = subprocess.Popen([
        '/opt/carla_overlay/lib/autoware_carla_interface/carla_state_publisher',
        '--ros-args', '-p', 'require_matching_timestamps:=true', '-p', 'publish_tf:=false',
        '-r', '~/input/pose_with_covariance:=/sync_test/pose',
        '-r', '~/input/twist_with_covariance:=/sync_test/twist',
        '-r', '~/output/odometry:=/sync_test/odometry'])

    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                raise RuntimeError('State publisher exited')
            rclpy.spin_once(node, timeout_sec=.01)

    def pose(stamp):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp.sec = stamp
        msg.pose.pose.position.x = float(stamp)
        msg.pose.pose.orientation.w = 1.
        poses.publish(msg)
        spin(.02)

    def twist(stamp):
        msg = TwistWithCovarianceStamped()
        msg.header.stamp.sec = stamp
        msg.twist.twist.linear.x = float(stamp + 1000)
        twists.publish(msg)
        spin(.02)

    try:
        deadline = time.monotonic() + 10
        while poses.get_subscription_count() == 0 or twists.get_subscription_count() == 0:
            if time.monotonic() > deadline:
                raise RuntimeError('Discovery timeout')
            spin(.05)
        spin(.2)
        pose(100)
        twist(101)
        pose(101)  # Later tick can complete before a delayed older tick.
        twist(100)  # Must not roll odometry back.
        pose(102)
        twist(102)
        pose(102)  # Repeated callbacks must not publish a different state at same time.
        twist(102)
        twist(103)
        pose(103)  # Reverse subscriber order.
        for stamp in range(200, 255):
            pose(stamp)
        twist(200)  # Evicted unmatched pose must not be paired with another stamp.
        twist(254)
        spin(.3)
        stamps = [msg.header.stamp.sec for msg in received]
        if stamps != [101, 102, 103, 254]:
            raise AssertionError(('Unexpected publications', stamps))
        for msg in received:
            stamp = msg.header.stamp.sec
            if msg.pose.pose.position.x != stamp or msg.twist.twist.linear.x != stamp + 1000:
                raise AssertionError('Pose and twist from different ticks')
        print(json.dumps({'pass': True, 'output_stamps': stamps,
                          'checks': ['matching pairs only', 'one output per tick',
                                     'reverse arrival order', 'late input does not roll back time',
                                     'bounded pending cache rejects evicted input']}))
    finally:
        proc.send_signal(signal.SIGINT)
        proc.wait(timeout=10)
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
