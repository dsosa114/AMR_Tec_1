#!/usr/bin/env python3
"""
ZED 2i tilt (roll / pitch) from the IMU's gravity reading.

Run on Jetson A with the ZED running and the car (or mount) still on flat ground:
    python3 zed_tilt.py                # averages 300 samples (~1-2 s)
    python3 zed_tilt.py --samples 600 --topic /zed2i/zed_node/imu/data

Sign convention = URDF / ROS (REP-103): +pitch = camera nose DOWN, +roll = tilted to the right.
The result is the camera tilt relative to gravity; if the mount itself is tilted, subtract that.
"""
import argparse
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class Tilt(Node):
    def __init__(self, topic, n):
        super().__init__('zed_tilt')
        self.n, self.acc = n, []
        self.create_subscription(Imu, topic, self.cb, qos_profile_sensor_data)
        self.get_logger().info(f'Reading {n} samples from {topic} ... keep the camera still')

    def cb(self, m):
        a = m.linear_acceleration
        self.acc.append((a.x, a.y, a.z))
        if len(self.acc) >= self.n:
            ax = sum(s[0] for s in self.acc) / self.n
            ay = sum(s[1] for s in self.acc) / self.n
            az = sum(s[2] for s in self.acc) / self.n
            pitch = math.atan2(-ax, math.hypot(ay, az))
            roll = math.atan2(ay, az)
            g = math.sqrt(ax * ax + ay * ay + az * az)
            print('\n================ ZED 2i tilt ================')
            print(f'  |g| = {g:.3f} m/s^2   (should be ~9.81)')
            print(f'  roll  = {roll:+.4f} rad   ({math.degrees(roll):+.2f} deg)')
            print(f'  pitch = {pitch:+.4f} rad   ({math.degrees(pitch):+.2f} deg)')
            print('  -> put roll / pitch (rad) under zed_in_mount in '
                  'amr_description/config/robot_geometry_1.yaml')
            print('=============================================\n')
            raise SystemExit


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--topic', default='/zed2i/zed_node/imu/data')
    p.add_argument('--samples', type=int, default=300)
    a = p.parse_args()
    rclpy.init()
    node = Tilt(a.topic, a.samples)
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
