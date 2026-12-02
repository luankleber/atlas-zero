#!/usr/bin/env python3
"""Posição absoluta do GNSS e heading da base com eixos alinhados ao datum."""
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener


class GpsLocalization(Node):
    def __init__(self):
        super().__init__('gps_localization')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.broadcaster = TransformBroadcaster(self)
        self.publisher = self.create_publisher(Odometry, '/odometry/global', 10)
        self.pending_gps = None
        self.offset = None
        self.latest_odom = None
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Odometry, '/odometry/gps', self.on_gps, 10)

    def on_gps(self, gps):
        self.pending_gps = gps
        self.update_position()

    def update_position(self):
        gps = self.pending_gps
        # O navsat com datum manual entrega coordenadas cartesianas da base.
        # Compare as duas posições no mesmo instante antes de atualizar map -> odom.
        if gps is None or self.latest_odom is None:
            return
        try:
            local = self.buffer.lookup_transform(
                'odom', 'base_link', Time.from_msg(gps.header.stamp)
            ).transform
        except TransformException:
            return
        self.pending_gps = None
        position = gps.pose.pose.position
        if not all(map(math.isfinite, (position.x, position.y))):
            return
        self.offset = (position.x - local.translation.x, position.y - local.translation.y)
        global_odom = Odometry()
        global_odom.header.stamp = gps.header.stamp
        global_odom.header.frame_id = 'map'
        global_odom.child_frame_id = 'base_link'
        global_odom.pose = gps.pose
        global_odom.pose.pose.orientation = local.rotation
        global_odom.pose.covariance[35] = self.latest_odom.pose.covariance[35]
        global_odom.twist = self.latest_odom.twist
        self.publisher.publish(global_odom)

    def on_odom(self, odom):
        self.latest_odom = odom
        self.update_position()
        if self.offset is None:
            return
        transform = TransformStamped()
        transform.header.stamp = odom.header.stamp
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'odom'
        transform.transform.translation.x, transform.transform.translation.y = self.offset
        transform.transform.rotation.w = 1.0
        self.broadcaster.sendTransform(transform)


def main():
    rclpy.init()
    node = GpsLocalization()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
