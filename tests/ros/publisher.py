# Copyright 2026 The Robot Bagcheck Authors
# SPDX-License-Identifier: Apache-2.0
"""CI helper: /imu at 50 Hz with a 3 s pause 5 s after start, /tf at 50 Hz, one /tf_static."""

import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import Image, Imu
from tf2_msgs.msg import TFMessage

rclpy.init()
node = rclpy.create_node('ci_publisher')
imu = node.create_publisher(Imu, '/imu', 10)
tf = node.create_publisher(TFMessage, '/tf', 10)
static = node.create_publisher(TFMessage, '/tf_static',
                               QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
camera = node.create_publisher(Image, '/camera', 10) if 'camera' in sys.argv else None
t0 = time.time()
n = 0


def transform(parent, child, stamp):
    t = TransformStamped()
    t.header.stamp = stamp
    t.header.frame_id = parent
    t.child_frame_id = child
    t.transform.rotation.w = 1.0
    return t


static.publish(TFMessage(transforms=[transform('base_link', 'imu_link',
                                               node.get_clock().now().to_msg())]))


def tick():
    global n
    n += 1
    stamp = node.get_clock().now().to_msg()
    tf.publish(TFMessage(transforms=[transform('odom', 'base_link', stamp)]))
    if 5.0 < time.time() - t0 < 8.0:     # the IMU driver "hiccups"
        return
    m = Imu()
    m.header.stamp = stamp
    m.header.frame_id = 'imu_link'
    imu.publish(m)
    if camera and n % 5 == 0:     # 10 Hz, 900 KB per image: MCAP chunks reach the disk
        img = Image(height=480, width=640, encoding='rgb8', step=1920)
        img.header = m.header
        img.data = bytes(480 * 1920)
        camera.publish(img)


node.create_timer(0.02, tick)
try:
    rclpy.spin(node)
except BaseException:
    pass
