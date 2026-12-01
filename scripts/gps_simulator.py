#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, NavSatStatus


class GPSSimulator(Node):

    def __init__(self):
        super().__init__('gps_simulator')

        self.declare_parameter('origin_latitude', -23.5505)
        self.declare_parameter('origin_longitude', -47.4550)
        self.declare_parameter('origin_altitude', 600.0)

        self.origin_lat = self.get_parameter('origin_latitude').value
        self.origin_lon = self.get_parameter('origin_longitude').value
        self.origin_alt = self.get_parameter('origin_altitude').value

        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        self.gps_pub = self.create_publisher(
            NavSatFix,
            '/gps/fix',
            10
        )

        self.get_logger().info('GPS simulator started.')

    def odom_callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        earth_radius = 6378137.0

        latitude = self.origin_lat + math.degrees(
            y / earth_radius
        )

        longitude = self.origin_lon + math.degrees(
            x / (earth_radius * math.cos(math.radians(self.origin_lat)))
        )

        gps_msg = NavSatFix()
        gps_msg.header.stamp = msg.header.stamp
        gps_msg.header.frame_id = 'base_link'

        gps_msg.status.status = NavSatStatus.STATUS_FIX
        gps_msg.status.service = NavSatStatus.SERVICE_GPS

        gps_msg.latitude = latitude
        gps_msg.longitude = longitude
        gps_msg.altitude = self.origin_alt + msg.pose.pose.position.z

        gps_msg.position_covariance_type = (
            NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        )
        gps_msg.position_covariance[0] = 0.0
        gps_msg.position_covariance[4] = 0.0
        gps_msg.position_covariance[8] = 0.0

        self.gps_pub.publish(gps_msg)


def main(args=None):
    rclpy.init(args=args)
    node = GPSSimulator()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
