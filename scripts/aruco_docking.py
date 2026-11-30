#!/usr/bin/env python3

import time
import math

import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String, Float32

from cv_bridge import CvBridge


class ArucoDocking(Node):

    def __init__(self):
        super().__init__('aruco_docking')

        # ArUco
        self.marker_id = 42
        self.marker_size = 0.69

        self.dictionary = cv2.aruco.Dictionary_get(
            cv2.aruco.DICT_4X4_50
        )

        self.parameters = cv2.aruco.DetectorParameters_create()

        # Calibração da câmera
        self.camera_matrix = None
        self.dist_coeffs = None

        self.bridge = CvBridge()

        # Controle de docking
        self.target_distance = 1.50

        self.max_linear_speed = 0.20
        self.max_angular_speed = 0.60

        self.angular_tolerance = math.radians(3.0)

        self.angular_kp = 1.5
        self.linear_kp = 0.35

        self.control_rate = 15.0

        # Estado
        self.enabled = False
        self.state = 'IDLE'

        self.marker_position = None
        self.last_detection_time = None

        self.ever_detected = False
        self.lost_latched = False

        # Subscribers
        self.image_sub = self.create_subscription(
            Image,
            '/camera/front/image_raw',
            self.image_callback,
            qos_profile_sensor_data
        )

        self.info_sub = self.create_subscription(
            CameraInfo,
            '/camera/front/camera_info',
            self.camera_info_callback,
            qos_profile_sensor_data
        )

        self.enable_sub = self.create_subscription(
            Bool,
            '/docking/enable',
            self.enable_callback,
            10
        )

        # Publishers
        self.cmd_pub = self.create_publisher(
            Twist,
            '/docking_cmd_vel',
            10
        )

        self.debug_pub = self.create_publisher(
            Image,
            '/aruco/debug_image',
            10
        )

        # Comunicação com dashboard
        self.state_pub = self.create_publisher(
            String,
            '/docking/state',
            10
        )

        self.distance_pub = self.create_publisher(
            Float32,
            '/docking/distance',
            10
        )

        # Timer de controle
        self.control_timer = self.create_timer(
            1.0 / self.control_rate,
            self.control_callback
        )

        self.get_logger().info('ArUco Docking iniciado.')
        self.get_logger().info('Aguardando ativacao em /docking/enable.')

        self.publish_state()

    # --------------------------------------------------
    # DASHBOARD COMMUNICATION
    # --------------------------------------------------

    def publish_state(self):

        msg = String()
        msg.data = self.state

        self.state_pub.publish(msg)

    def set_state(self, new_state):

        if self.state != new_state:

            self.state = new_state

            self.get_logger().info(
                f'Estado: {new_state}'
            )

        # Publica mesmo quando o estado não mudou.
        # Assim, o dashboard consegue recuperar o estado
        # mesmo se for iniciado depois do controlador.
        self.publish_state()

    # --------------------------------------------------
    # CAMERA
    # --------------------------------------------------

    def camera_info_callback(self, msg):

        if self.camera_matrix is not None:
            return

        self.camera_matrix = np.array(
            msg.k,
            dtype=np.float64
        ).reshape(3, 3)

        self.dist_coeffs = np.array(
            msg.d,
            dtype=np.float64
        )

        self.get_logger().info('Calibracao da camera recebida.')

    # --------------------------------------------------
    # ENABLE / DISABLE
    # --------------------------------------------------

    def enable_callback(self, msg):

        if msg.data and not self.enabled:

            self.enabled = True
            self.set_state('SEARCHING')

            self.marker_position = None
            self.last_detection_time = None

            self.ever_detected = False
            self.lost_latched = False

            self.get_logger().info('DOCKING ATIVADO.')

        elif not msg.data:

            self.enabled = False

            self.marker_position = None
            self.last_detection_time = None

            self.ever_detected = False
            self.lost_latched = False

            self.set_state('IDLE')

            self.stop_robot()

            self.get_logger().info('DOCKING DESATIVADO.')

    # --------------------------------------------------
    # IMAGE PROCESSING
    # --------------------------------------------------

    def image_callback(self, msg):

        if self.camera_matrix is None:
            return

        frame = self.bridge.imgmsg_to_cv2(
            msg,
            desired_encoding='bgr8'
        )

        corners, ids, _ = cv2.aruco.detectMarkers(
            frame,
            self.dictionary,
            parameters=self.parameters
        )

        if ids is not None:

            ids = ids.flatten()

            cv2.aruco.drawDetectedMarkers(
                frame,
                corners,
                ids
            )

            for index, detected_id in enumerate(ids):

                if detected_id != self.marker_id:
                    continue

                rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
                    [corners[index]],
                    self.marker_size,
                    self.camera_matrix,
                    self.dist_coeffs
                )

                rvec = rvecs[0][0]
                tvec = tvecs[0][0]

                # Coordenadas da camera optical frame:
                # X = direita
                # Y = baixo
                # Z = frente

                x = float(tvec[0])
                y = float(tvec[1])
                z = float(tvec[2])

                distance = float(np.linalg.norm(tvec))

                # Atualiza posição do marcador
                self.marker_position = (x, y, z)

                self.last_detection_time = time.monotonic()
                self.ever_detected = True

                # Publica distância frontal para dashboard
                distance_msg = Float32()
                distance_msg.data = z

                self.distance_pub.publish(distance_msg)

                cv2.drawFrameAxes(
                    frame,
                    self.camera_matrix,
                    self.dist_coeffs,
                    rvec,
                    tvec,
                    self.marker_size * 0.5
                )

                text = (
                    f'ID: {detected_id} | '
                    f'Z: {z:.2f} m | '
                    f'X: {x:.2f} m'
                )

                cv2.putText(
                    frame,
                    text,
                    (20, 35),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (0, 255, 0),
                    2
                )

                self.get_logger().info(
                    f'ArUco {detected_id} | '
                    f'X: {x:.2f} m | '
                    f'Z: {z:.2f} m | '
                    f'Distancia: {distance:.2f} m',
                    throttle_duration_sec=1.0
                )

                break

        # Publica imagem de debug
        debug_msg = self.bridge.cv2_to_imgmsg(
            frame,
            encoding='bgr8'
        )

        debug_msg.header = msg.header

        self.debug_pub.publish(debug_msg)

    # --------------------------------------------------
    # ROBOT CONTROL
    # --------------------------------------------------

    def stop_robot(self):

        cmd = Twist()
        self.cmd_pub.publish(cmd)

    def control_callback(self):

        if not self.enabled:

            self.set_state('IDLE')
            self.stop_robot()
            return

        if self.lost_latched:

            self.set_state('LOST')
            self.stop_robot()
            return

        # Ainda não encontrou o marcador
        if self.last_detection_time is None:

            self.set_state('SEARCHING')
            self.stop_robot()
            return

        # Verifica se o marcador foi perdido
        elapsed = time.monotonic() - self.last_detection_time

        if elapsed > 0.4:

            self.lost_latched = True

            self.set_state('LOST')
            self.stop_robot()

            self.get_logger().warning(
                'Marcador perdido! Robô parado. '
                'Desative e reative o docking para tentar novamente.'
            )

            return

        if self.marker_position is None:

            self.stop_robot()
            return

        x, y, z = self.marker_position

        # Ângulo horizontal até o marcador
        angle_error = math.atan2(x, z)

        cmd = Twist()

        # ALIGNING
        if abs(angle_error) > self.angular_tolerance:

            self.set_state('ALIGNING')

            angular_speed = -self.angular_kp * angle_error

            angular_speed = max(
                -self.max_angular_speed,
                min(self.max_angular_speed, angular_speed)
            )

            if abs(angular_speed) < 0.08:

                angular_speed = math.copysign(
                    0.08,
                    angular_speed
                )

            cmd.angular.z = angular_speed

        # APPROACHING
        elif z > self.target_distance:

            self.set_state('APPROACHING')

            distance_error = z - self.target_distance

            linear_speed = self.linear_kp * distance_error

            linear_speed = min(
                self.max_linear_speed,
                linear_speed
            )

            if linear_speed < 0.04:
                linear_speed = 0.04

            cmd.linear.x = linear_speed

        # DOCKED
        else:

            self.set_state('DOCKED')

            self.get_logger().info(
                f'Docking concluido! Distancia: {z:.2f} m'
            )

            self.stop_robot()
            return

        self.cmd_pub.publish(cmd)


def main(args=None):

    rclpy.init(args=args)

    node = ArucoDocking()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()