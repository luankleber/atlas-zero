#!/usr/bin/env python3

import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from std_msgs.msg import String


class MotionManager(Node):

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

        # ==========================================
        # SUBSCRIBERS
        # ==========================================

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
            self.publish_command
        )

        self.get_logger().info(
            'Motion Manager iniciado - MANUAL'
        )

    # ==============================================
    # CALLBACKS DE VELOCIDADE
    # ==============================================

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

    def publish_command(self):

        now = time.monotonic()
        output = Twist()

        if self.mode == 'MANUAL':

            if now - self.manual_time <= self.cmd_timeout:
                output = self.manual_cmd

        elif self.mode == 'AUTO':

            if self.auto_source == 'DOCKING':

                if now - self.docking_time <= self.cmd_timeout:
                    output = self.docking_cmd

            elif self.auto_source == 'NAVIGATION':

                if now - self.nav_time <= self.cmd_timeout:
                    output = self.nav_cmd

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