#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, NavSatFix

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from nav2_msgs.msg import SpeedLimit
from std_msgs.msg import String


class MotionManager(Node):
    # /clock e os sensores chegam por tópicos distintos no Gazebo (10 Hz).
    clock_delivery_tolerance = 0.12


    def __init__(self):
        super().__init__('motion_manager')

        self.mode = 'MANUAL'
        self.auto_source = 'NONE'

        self.manual_cmd = Twist()
        self.docking_cmd = Twist()
        self.nav_cmd = Twist()

        self.manual_time = 0.0
        self.docking_time = 0.0
        self.nav_time = 0.0

        self.cmd_timeout = 0.5
        self.auto_limit = math.inf
        if self.declare_parameter('simulation_speed_control', False).value:
            self.auto_limit = 0.80
            self.limit_pub = self.create_publisher(SpeedLimit, '/simulation/auto_speed_limit', 1)
            self.create_subscription(SpeedLimit, '/simulation/set_auto_speed_limit', self.limit_callback, 1)
            # O controlador pode ativar ou reiniciar após o ajuste do operador.
            self.create_timer(1.0, self.publish_speed_limit)

        # ==========================================
        # SUBSCRIBERS
        # ==========================================

        # Zona conservadora no referencial laser_frame do Xacro (metros).
        # Inclui o contorno da base e uma margem para a parada em AUTO.
        self.stop_zone = self.declare_parameter(
            'laser_stop_zone', [-0.47, 0.57, -0.68, 0.68]
        ).value
        self.scan_time = -math.inf
        self.scan_clear_time = -math.inf
        self.fix_time = -math.inf
        self.position_time = -math.inf
        self.create_subscription(LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)
        self.create_subscription(NavSatFix, '/gps/fix', self.fix_callback, qos_profile_sensor_data)

        self.create_subscription(Odometry, '/odometry/global', self.position_callback, 10)

        self.manual_sub = self.create_subscription(
            Twist,
            '/manual_cmd_vel',
            self.manual_callback,
            10
        )

        self.docking_sub = self.create_subscription(
            Twist,
            '/docking_cmd_vel',
            self.docking_callback,
            10
        )

        # Recebe a velocidade já suavizada pelo Nav2.
        self.nav_sub = self.create_subscription(
            Twist,
            '/nav_smoothed_cmd_vel',
            self.nav_callback,
            10
        )

        self.mode_sub = self.create_subscription(
            String,
            '/control_mode',
            self.mode_callback,
            10
        )

        self.source_sub = self.create_subscription(
            String,
            '/auto_source',
            self.source_callback,
            10
        )

        # ==========================================
        # PUBLISHER
        # ==========================================

        self.cmd_pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        # ==========================================
        # TIMER
        # ==========================================

        self.timer = self.create_timer(
            0.05,
            self.publish_command,
            clock=Clock(clock_type=ClockType.STEADY_TIME)
        )

        self.get_logger().info(
            'Motion Manager iniciado - MANUAL'
        )

    # ==============================================
    # CALLBACKS DE VELOCIDADE
    # ==============================================

    @staticmethod
    def stamp_seconds(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def scan_callback(self, msg):
        self.scan_time = -math.inf
        self.scan_clear_time = -math.inf
        if msg.header.frame_id != 'laser_frame' or not msg.ranges:
            return
        xmin, xmax, ymin, ymax = self.stop_zone
        has_reading = False
        obstacle_in_stop_zone = False
        for index, distance in enumerate(msg.ranges):
            if distance == math.inf:
                has_reading = True
                continue
            if not math.isfinite(distance) or not msg.range_min <= distance <= msg.range_max:
                continue
            has_reading = True
            angle = msg.angle_min + index * msg.angle_increment
            x = distance * math.cos(angle)
            y = distance * math.sin(angle)
            if xmin <= x <= xmax and ymin <= y <= ymax:
                obstacle_in_stop_zone = True
        if has_reading:
            self.scan_time = self.stamp_seconds(msg)
            if not obstacle_in_stop_zone:
                self.scan_clear_time = self.scan_time

    def fix_callback(self, msg):
        valid = msg.status.status >= 0 and all(map(math.isfinite, (msg.latitude, msg.longitude)))
        self.fix_time = self.stamp_seconds(msg) if valid else -math.inf

    def position_callback(self, msg):
        self.position_time = self.stamp_seconds(msg)

    def manual_callback(self, msg):
        self.manual_cmd = msg
        self.manual_time = time.monotonic()

    def docking_callback(self, msg):
        self.docking_cmd = msg
        self.docking_time = time.monotonic()

    def nav_callback(self, msg):
        self.nav_cmd = msg
        self.nav_time = time.monotonic()

    # ==============================================
    # CONTROLE DE MODO
    # ==============================================

    def mode_callback(self, msg):

        mode = msg.data.upper()

        if mode not in ['MANUAL', 'AUTO']:
            self.get_logger().warning(
                f'Modo inválido: {mode}'
            )
            return

        if mode != self.mode:

            self.mode = mode
            self.clear_commands()

            if mode == 'MANUAL':
                self.auto_source = 'NONE'

            self.cmd_pub.publish(Twist())

            self.get_logger().info(
                f'Modo alterado para {self.mode}'
            )

    # ==============================================
    # SELEÇÃO DA FONTE AUTÔNOMA
    # ==============================================

    def source_callback(self, msg):

        source = msg.data.upper()

        if source not in ['NONE', 'DOCKING', 'NAVIGATION']:
            self.get_logger().warning(
                f'Fonte autônoma inválida: {source}'
            )
            return

        if self.mode != 'AUTO':
            self.get_logger().warning(
                'Fonte autônoma ignorada: modo não está em AUTO.'
            )
            return

        if source != self.auto_source:

            self.auto_source = source
            self.clear_commands()

            self.cmd_pub.publish(Twist())

            self.get_logger().info(
                f'Fonte autônoma alterada para {source}'
            )

    # ==============================================
    # LIMPEZA DOS COMANDOS
    # ==============================================

    def clear_commands(self):

        self.manual_cmd = Twist()
        self.docking_cmd = Twist()
        self.nav_cmd = Twist()

        self.manual_time = 0.0
        self.docking_time = 0.0
        self.nav_time = 0.0

    # ==============================================
    # ARBITRAGEM DE VELOCIDADE
    # ==============================================

    def limit_callback(self, msg):
        if not msg.percentage and 0.05 <= msg.speed_limit <= 0.80:
            self.auto_limit = msg.speed_limit
            self.publish_speed_limit()

    def publish_speed_limit(self):
        msg = SpeedLimit()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.speed_limit = self.auto_limit
        self.limit_pub.publish(msg)

    def sensor_fresh(self, now, stamp):
        return -self.clock_delivery_tolerance <= now - stamp <= self.cmd_timeout

    def publish_command(self):

        now = time.monotonic()
        output = Twist()

        if self.mode == 'MANUAL':

            if now - self.manual_time <= self.cmd_timeout:
                output = self.manual_cmd

        elif self.mode == 'AUTO':
            sensor_now = self.get_clock().now().nanoseconds * 1e-9
            if not self.sensor_fresh(sensor_now, self.scan_time):
                self.cmd_pub.publish(output)
                return

            if self.auto_source == 'DOCKING':

                if (
                    self.sensor_fresh(sensor_now, self.scan_clear_time)
                    and now - self.docking_time <= self.cmd_timeout
                ):
                    output = self.docking_cmd

            elif self.auto_source == 'NAVIGATION':

                position_fresh = all(
                    self.sensor_fresh(sensor_now, stamp)
                    for stamp in (self.fix_time, self.position_time)
                )
                if position_fresh and now - self.nav_time <= self.cmd_timeout:
                    output = self.nav_cmd

            if abs(output.linear.x) > self.auto_limit:
                scale = self.auto_limit / abs(output.linear.x)
                limited = Twist()
                limited.linear.x = output.linear.x * scale
                limited.angular.z = output.angular.z * scale
                output = limited

        self.cmd_pub.publish(output)


# ==============================================
# MAIN
# ==============================================

def main(args=None):

    rclpy.init(args=args)

    node = MotionManager()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()