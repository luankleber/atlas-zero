#!/usr/bin/env python3

import sys
import time
import math
from pathlib import Path

import cv2
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory

import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.action import ActionClient

from sensor_msgs.msg import Image, NavSatFix, LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, PoseStamped
from std_msgs.msg import Bool, String, Float32

from cv_bridge import CvBridge

from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from action_msgs.msg import GoalStatus

from PyQt5.QtWidgets import (
    QApplication,
    QMainWindow,
    QWidget,
    QLabel,
    QPushButton,
    QVBoxLayout,
    QHBoxLayout,
    QFrame,
    QGridLayout,
    QSizePolicy,
    QSlider,
    QComboBox,
    QDoubleSpinBox,
    QScrollArea
)

from PyQt5.QtCore import Qt, QTimer, QPointF, QRectF, pyqtSignal
from PyQt5.QtGui import QColor, QImage, QPainter, QPen, QPixmap, QPolygonF


# =========================================================
# ROS 2 NODE
# =========================================================

class DockingROS(Node):

    def __init__(self):
        super().__init__('docking_dashboard')

        self.bridge = CvBridge()

        # Sensor timestamps
        self.last_camera_time = None
        self.last_distance_time = None
        self.last_gps_time = None
        self.last_odom_time = None
        self.last_scan_time = None

        # Robot state
        self.current_state = 'IDLE'
        self.current_mode = 'MANUAL'
        self.current_source = 'NONE'

        # Sensor data
        self.distance = None
        self.latitude = None
        self.longitude = None
        self.gps_status = -1

        self.position_x = None
        self.position_y = None
        self.yaw = None

        self.linear_velocity = 0.0
        self.angular_velocity = 0.0

        self.lidar_min_distance = None

        # Navigation state
        self.nav_status = 'AGUARDANDO'
        self.nav_feedback = ''
        self.nav_active = False

        self.nav_goal_handle = None
        self.nav_goal_future = None
        self.nav_cancel_pending = False

        # Publishers
        self.enable_pub = self.create_publisher(
            Bool,
            '/docking/enable',
            10
        )

        self.mode_pub = self.create_publisher(
            String,
            '/control_mode',
            10
        )

        self.auto_source_pub = self.create_publisher(
            String,
            '/auto_source',
            10
        )

        self.manual_pub = self.create_publisher(
            Twist,
            '/manual_cmd_vel',
            10
        )

        self.speed_tests = self.declare_parameter('simulation_speed_control', False).value
        if self.speed_tests:
            self.auto_limit = 0.80
            self.limit_pub = self.create_publisher(SpeedLimit, '/simulation/set_auto_speed_limit', 1)
            self.create_subscription(SpeedLimit, '/simulation/auto_speed_limit', self.limit_feedback, 1)

        # Subscribers
        self.image_sub = self.create_subscription(
            Image,
            '/aruco/debug_image',
            self.image_callback,
            qos_profile_sensor_data
        )

        self.state_sub = self.create_subscription(
            String,
            '/docking/state',
            self.state_callback,
            10
        )

        self.distance_sub = self.create_subscription(
            Float32,
            '/docking/distance',
            self.distance_callback,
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

        self.gps_sub = self.create_subscription(
            NavSatFix,
            '/gps/fix',
            self.gps_callback,
            qos_profile_sensor_data
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            '/odometry/global',
            self.odom_callback,
            10
        )

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        # Nav2 action client
        self.nav_client = ActionClient(
            self,
            NavigateToPose,
            '/navigate_to_pose'
        )

    # -----------------------------------------------------
    # SENSOR CALLBACKS
    # -----------------------------------------------------

    def image_callback(self, msg):

        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='rgb8'
            )

            height, width, channels = frame.shape

            image = QImage(
                frame.data,
                width,
                height,
                channels * width,
                QImage.Format_RGB888
            ).copy()

            self.last_camera_time = time.monotonic()

            if hasattr(self, 'image_callback_ui'):
                self.image_callback_ui(image)

        except Exception as e:
            self.get_logger().error(
                f'Erro ao processar imagem: {e}'
            )

    def state_callback(self, msg):
        self.current_state = msg.data

    def distance_callback(self, msg):
        self.distance = msg.data
        self.last_distance_time = time.monotonic()

    def mode_callback(self, msg):
        self.current_mode = msg.data

    def source_callback(self, msg):
        self.current_source = msg.data

    def gps_callback(self, msg):

        self.latitude = msg.latitude
        self.longitude = msg.longitude
        self.gps_status = msg.status.status

        self.last_gps_time = time.monotonic()

    def odom_callback(self, msg):

        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation

        self.position_x = position.x
        self.position_y = position.y

        # Quaternion -> yaw
        sin_yaw = 2.0 * (
            orientation.w * orientation.z
            + orientation.x * orientation.y
        )

        cos_yaw = 1.0 - 2.0 * (
            orientation.y ** 2
            + orientation.z ** 2
        )

        self.yaw = math.atan2(sin_yaw, cos_yaw)

        self.linear_velocity = (
            msg.twist.twist.linear.x
        )

        self.angular_velocity = (
            msg.twist.twist.angular.z
        )

        self.last_odom_time = time.monotonic()

    def scan_callback(self, msg):

        valid_ranges = [
            value
            for value in msg.ranges
            if math.isfinite(value)
            and msg.range_min <= value <= msg.range_max
        ]

        if valid_ranges:
            self.lidar_min_distance = min(valid_ranges)
        else:
            self.lidar_min_distance = None

        self.last_scan_time = time.monotonic()

    # -----------------------------------------------------
    # COMMANDS
    # -----------------------------------------------------

    def set_docking(self, enabled):

        msg = Bool()
        msg.data = enabled

        self.enable_pub.publish(msg)

    def set_mode(self, mode):

        msg = String()
        msg.data = mode

        self.mode_pub.publish(msg)
        self.current_mode = mode

    def set_auto_source(self, source):

        msg = String()
        msg.data = source

        self.auto_source_pub.publish(msg)
        self.current_source = source

    def publish_manual(self, linear, angular):

        msg = Twist()

        msg.linear.x = linear
        msg.angular.z = angular

        self.manual_pub.publish(msg)

    def stop_manual(self):
        self.publish_manual(0.0, 0.0)

    # -----------------------------------------------------
    # NAVIGATION
    # -----------------------------------------------------

    def limit_feedback(self, msg):
        self.auto_limit = msg.speed_limit

    def publish_speed_limit(self):
        msg = SpeedLimit()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.speed_limit = self.auto_limit
        self.limit_pub.publish(msg)

    def send_navigation_goal(self, entry):

        if self.current_mode != 'AUTO':
            self.nav_status = 'ERRO: ATIVE AUTO'
            return

        if self.nav_active:
            self.nav_status = 'JÁ EXISTE UMA MISSÃO'
            return

        if not self.nav_client.server_is_ready():
            self.nav_status = 'NAV2 INDISPONÍVEL'
            return

        self.nav_status = 'INDO AO DESTINO'
        self.destination_name = entry['nome']
        self.nav_feedback = ''

        self.nav_active = True
        self.nav_cancel_pending = False

        # Navigation becomes the active command source
        self.set_docking(False)
        self.set_auto_source('NAVIGATION')

        goal = NavigateToPose.Goal()

        goal.pose = PoseStamped()

        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()

        goal.pose.pose.position.x = float(entry['x'])
        goal.pose.pose.position.y = float(entry['y'])
        goal.pose.pose.position.z = 0.0

        # A chegada é posicional; o operador escolhe a orientação de inspeção.
        goal.pose.pose.orientation.w = 1.0

        self.nav_goal_future = (
            self.nav_client.send_goal_async(
                goal,
                feedback_callback=self.navigation_feedback
            )
        )

        self.nav_goal_future.add_done_callback(
            self.navigation_goal_response
        )

    def navigation_feedback(self, feedback_msg):

        feedback = feedback_msg.feedback

        distance = getattr(
            feedback,
            'distance_remaining',
            None
        )

        if distance is not None:

            self.nav_feedback = (
                f'{distance:.2f} m restantes'
            )

    def navigation_goal_response(self, future):

        try:
            goal_handle = future.result()

        except Exception as e:

            self.nav_status = f'ERRO: {e}'
            self.nav_active = False

            self.set_auto_source('NONE')
            return

        if not goal_handle.accepted:

            self.nav_status = 'OBJETIVO REJEITADO'
            self.nav_active = False

            self.set_auto_source('NONE')
            return

        self.nav_goal_handle = goal_handle

        self.nav_status = 'EXECUTANDO'

        # If STOP was pressed while the goal was pending
        if self.nav_cancel_pending:

            self.nav_goal_handle.cancel_goal_async()
            self.nav_status = 'CANCELANDO'

        result_future = goal_handle.get_result_async()

        result_future.add_done_callback(
            self.navigation_result
        )

    def navigation_result(self, future):

        try:
            result = future.result()

        except Exception as e:

            self.nav_status = f'ERRO: {e}'
            self.nav_active = False
            self.nav_goal_handle = None

            self.set_auto_source('NONE')
            return

        status = result.status

        if status == GoalStatus.STATUS_SUCCEEDED:
            if not self.nav_cancel_pending and self.current_source == 'NAVIGATION':
                self.stop_manual()
                self.set_auto_source('NONE')
                self.set_mode('MANUAL')
                self.nav_status = f'{self.destination_name} · INSPEÇÃO MANUAL'
            else:
                self.nav_status = 'NAVEGAÇÃO ENCERRADA'

        elif status == GoalStatus.STATUS_CANCELED:
            self.nav_status = 'MISSÃO CANCELADA'

        elif status == GoalStatus.STATUS_ABORTED:
            self.nav_status = 'MISSÃO ABORTADA'

        else:
            self.nav_status = f'FINALIZADA ({status})'

        self.nav_active = False
        self.nav_goal_handle = None
        self.nav_cancel_pending = False

        if self.current_source == 'NAVIGATION':
            self.set_auto_source('NONE')

    def cancel_navigation(self):

        if not self.nav_active:
            return

        self.nav_cancel_pending = True

        if self.nav_goal_handle is not None:

            self.nav_status = 'CANCELANDO'

            self.nav_goal_handle.cancel_goal_async()

        else:

            self.nav_status = 'AGUARDANDO CANCELAMENTO'

    # -----------------------------------------------------
    # SHUTDOWN
    # -----------------------------------------------------

    def shutdown_commands(self):

        self.cancel_navigation()

        self.set_docking(False)
        self.set_auto_source('NONE')

        self.stop_manual()
        self.set_mode('MANUAL')


# =========================================================
# DASHBOARD
# =========================================================

class FieldMap(QWidget):
    selected = pyqtSignal(float, float)
    rejected = pyqtSignal(str)

    def __init__(self, directory):
        super().__init__()
        meta = yaml.safe_load((directory / 'atlas_keepout_base.yaml').read_text())
        self.mask = cv2.imread(str(directory / meta['image']), cv2.IMREAD_GRAYSCALE)
        static = yaml.safe_load((directory / 'atlas_occupancy.yaml').read_text())
        occupied = cv2.imread(str(directory / static['image']), cv2.IMREAD_GRAYSCALE)
        if (self.mask is None or occupied is None or self.mask.shape != occupied.shape
                or meta['origin'] != static['origin'] or meta['resolution'] != static['resolution']):
            raise ValueError('Mapas de navegação ausentes ou incompatíveis')
        self.x0, self.y0, angle = meta['origin']
        if angle != 0:
            raise ValueError('O mapa do campo requer uma grade alinhada ao frame map')
        self.resolution = meta['resolution']
        self.rows, self.cols = occupied.shape
        rgb = np.empty((*occupied.shape, 3), np.uint8)
        rgb[:] = (20, 37, 49)
        rgb[::20, ::20] = (74, 109, 119)
        rgb[self.mask == 0] = (81, 56, 74)
        rgb[occupied < 100] = (188, 142, 153)
        self.image = QImage(rgb.data, self.cols, self.rows, rgb.strides[0], QImage.Format_RGB888).copy()
        self.pose = self.target = None
        self.entries = []
        self.setMinimumHeight(170)
        self.setCursor(Qt.CrossCursor)

    def extent(self):
        scale = min((self.width()-16)/self.cols, (self.height()-16)/self.rows)
        w, h = self.cols*scale, self.rows*scale
        return QRectF((self.width()-w)/2, (self.height()-h)/2, w, h)

    def point(self, x, y):
        rect = self.extent()
        unit = rect.width() / (self.cols * self.resolution)
        return QPointF(rect.left() + (x-self.x0)*unit, rect.bottom() - (y-self.y0)*unit)

    def mousePressEvent(self, event):
        if event.button() != Qt.LeftButton:
            return
        rect = self.extent()
        pos = event.localPos()
        col = (pos.x()-rect.left()) / rect.width() * self.cols
        row = (pos.y()-rect.top()) / rect.height() * self.rows
        if not (0 <= col < self.cols and 0 <= row < self.rows):
            return
        if self.mask[int(row), int(col)] == 0:
            self.rejected.emit('Área restrita. Selecione um ponto livre.')
            return
        # Usar o centro da célula também evita arredondar o destino para a vizinha.
        self.selected.emit(self.x0+(int(col)+0.5)*self.resolution,
                           self.y0+(self.rows-int(row)-0.5)*self.resolution)

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor('#101b27'))
        painter.drawImage(self.extent(), self.image)
        for index, entry in enumerate(self.entries, 1):
            pt = self.point(entry['x'], entry['y'])
            painter.setPen(QColor('#b1c8db'))
            painter.drawEllipse(pt, 3, 3)
            painter.drawText(pt + QPointF(7, -5), str(index))
        if self.target:
            pt = self.point(*self.target)
            painter.setPen(QPen(QColor('#ffcf70'), 2))
            painter.drawEllipse(pt, 8, 8)
            painter.drawLine(pt-QPointF(12, 0), pt+QPointF(12, 0))
        if self.pose:
            x, y, yaw = self.pose
            painter.translate(self.point(x, y))
            painter.rotate(-math.degrees(yaw))
            painter.setPen(QPen(QColor('#dcfff7'), 1.5))
            painter.setBrush(QColor('#16bba6'))
            painter.drawPolygon(QPolygonF([QPointF(12, 0), QPointF(-8, -7),
                                           QPointF(-4, 0), QPointF(-8, 7)]))


class DockingDashboard(QMainWindow):

    def __init__(self, ros_node):

        super().__init__()

        self.ros_node = ros_node

        self.setWindowTitle(
            'ATLAS ZERO | Solar Inspection'
        )

        self.resize(1500, 950)
        self.setMinimumSize(1150, 750)

        self.linear_speed = 0.20
        self.angular_speed = 0.60

        self.pressed_keys = set()

        self.setFocusPolicy(Qt.StrongFocus)

        self.setStyleSheet("""
            QMainWindow {
                background-color: #101520;
            }

            QWidget {
                color: #E5E7EB;
                font-family: Arial;
            }

            QFrame#panel {
                background-color: #1a2332;
                border: 1px solid #364258;
                border-radius: 10px;
            }

            QLabel#title {
                font-size: 25px;
                font-weight: bold;
                color: #F9FAFB;
            }

            QLabel#subtitle {
                font-size: 12px;
                color: #9CA3AF;
            }

            QLabel#section {
                font-size: 14px;
                font-weight: bold;
                color: #9CA3AF;
            }

            QLabel#state {
                font-size: 23px;
                font-weight: bold;
                color: #FBBF24;
            }

            QLabel#metric {
                font-size: 21px;
                font-weight: bold;
                color: #F9FAFB;
            }

            QLabel#metric_unit {
                font-size: 11px;
                color: #9CA3AF;
            }

            QLabel#camera {
                background-color: #030712;
                border: 1px solid #364258;
                border-radius: 8px;
                color: #6B7280;
                font-size: 16px;
            }

            QPushButton {
                border: none;
                border-radius: 7px;
                padding: 10px;
                font-size: 13px;
                font-weight: bold;
            }

            QPushButton#start {
                background-color: #16A34A;
                color: white;
            }

            QPushButton#manual {
                background-color: #2563EB;
                color: white;
            }

            QPushButton#dock {
                background-color: #0D9488;
                color: white;
            }

            QPushButton#stop {
                background-color: #DC2626;
                color: white;
            }

            QPushButton#direction {
                background-color: #364258;
                color: white;
                font-size: 20px;
                padding: 8px;
            }

            QPushButton#direction:pressed {
                background-color: #2563EB;
            }

            QPushButton#navigate {
                background-color: #7C3AED;
                color: white;
            }

            QPushButton#cancel {
                background-color: #B45309;
                color: white;
            }

            QPushButton:disabled {
                background-color: #364258;
                color: #6B7280;
            }

            QSlider::groove:horizontal {
                background: #364258;
                height: 6px;
                border-radius: 3px;
            }

            QSlider::handle:horizontal {
                background: #60A5FA;
                width: 16px;
                margin: -6px 0;
                border-radius: 8px;
            }

            QComboBox {
                background-color: #101520;
                border: 1px solid #4B5563;
                border-radius: 5px;
                padding: 6px;
                color: white;
                min-width: 75px;
            }

            QLabel#footer {
                color: #9CA3AF;
                font-size: 12px;
            }
        """)

        self.build_ui()

        self.ros_node.image_callback_ui = self.update_camera

        # ROS event loop
        self.ros_timer = QTimer()
        self.ros_timer.timeout.connect(self.spin_ros)
        self.ros_timer.start(10)

        # UI update
        self.ui_timer = QTimer()
        self.ui_timer.timeout.connect(self.update_status)
        self.ui_timer.start(200)

        # Manual control: 20 Hz
        self.manual_timer = QTimer()
        self.manual_timer.timeout.connect(
            self.update_manual_control
        )
        self.manual_timer.start(50)

    # -----------------------------------------------------
    # UI HELPERS
    # -----------------------------------------------------

    def create_metric(self, title, value='--'):

        panel = QFrame()
        panel.setObjectName('panel')

        layout = QVBoxLayout(panel)
        layout.setContentsMargins(12, 9, 12, 9)
        layout.setSpacing(3)

        title_label = QLabel(title)
        title_label.setObjectName('section')

        value_label = QLabel(value)
        value_label.setObjectName('metric')

        layout.addWidget(title_label)
        layout.addWidget(value_label)

        return panel, value_label

    def create_section_title(self, text):

        label = QLabel(text)
        label.setObjectName('section')

        return label

    # -----------------------------------------------------
    # BUILD UI
    # -----------------------------------------------------

    def build_ui(self):

        central = QWidget()
        self.setCentralWidget(central)

        main_layout = QVBoxLayout(central)
        main_layout.setContentsMargins(18, 14, 18, 14)
        main_layout.setSpacing(12)

        # HEADER
        header = QHBoxLayout()

        title_layout = QVBoxLayout()

        title = QLabel('ATLAS ZERO')
        title.setObjectName('title')

        subtitle = QLabel(
            'Centro de operações  /  Inspeção solar'
        )
        subtitle.setObjectName('subtitle')

        title_layout.addWidget(title)
        title_layout.addWidget(subtitle)

        header.addLayout(title_layout)
        header.addStretch()

        self.mode_label = QLabel('MANUAL')
        self.mode_label.setStyleSheet(
            'font-size: 14px; font-weight: bold; color: #60A5FA;'
        )

        self.state_label = QLabel('IDLE')
        self.state_label.setObjectName('state')

        header.addWidget(self.mode_label)
        header.addSpacing(20)
        header.addWidget(self.state_label)

        main_layout.addLayout(header)

        # MAIN CONTENT
        content = QHBoxLayout()
        content.setSpacing(12)

        # LEFT COLUMN
        left_column = QVBoxLayout()
        left_column.setSpacing(12)

        map_panel = QFrame()
        map_panel.setObjectName('panel')
        map_layout = QVBoxLayout(map_panel)
        map_layout.addWidget(self.create_section_title('MAPA DO CAMPO  /  NAVEGAÇÃO'))
        self.field_map = FieldMap(Path(get_package_share_directory('atlas-zero')) / 'maps')
        map_layout.addWidget(self.field_map, 1)
        map_layout.addWidget(QLabel(
            '<span style="color:#58d9bf">▲ Robô (GNSS)</span> &nbsp;&nbsp; '
            '<span style="color:#ffcf70">⊕ Destino</span> &nbsp;&nbsp; '
            '<span style="color:#b1c8db">○ Entradas</span> &nbsp;&nbsp; '
            '<span style="color:#ca99b0">■ Faixa restrita</span>'
        ))
        self.map_hint = QLabel('Clique em uma área livre para marcar o destino.')
        map_layout.addWidget(self.map_hint)
        left_column.addWidget(map_panel, 4)

        # CAMERA
        camera_panel = QFrame()
        camera_panel.setObjectName('panel')

        camera_layout = QVBoxLayout(camera_panel)
        camera_layout.setContentsMargins(12, 12, 12, 12)

        camera_title = QLabel('CÂMERA FRONTAL  /  ARUCO')
        camera_title.setObjectName('section')

        camera_layout.addWidget(camera_title)

        self.camera_label = QLabel(
            'Aguardando imagem da câmera'
        )

        self.camera_label.setObjectName('camera')
        self.camera_label.setAlignment(Qt.AlignCenter)
        self.camera_label.setMinimumSize(250, 130)

        self.camera_label.setSizePolicy(
            QSizePolicy.Expanding,
            QSizePolicy.Expanding
        )

        camera_layout.addWidget(self.camera_label, 1)

        left_column.addWidget(camera_panel, 3)

        # TELEMETRY
        telemetry_panel = QFrame()
        telemetry_panel.setObjectName('panel')

        telemetry_layout = QVBoxLayout(telemetry_panel)
        telemetry_layout.setContentsMargins(12, 12, 12, 12)

        telemetry_layout.addWidget(
            self.create_section_title('TELEMETRIA')
        )

        telemetry_grid = QGridLayout()
        telemetry_grid.setSpacing(8)

        panel, self.position_label = self.create_metric(
            'POSIÇÃO NO MAPA', '-- / --'
        )
        telemetry_grid.addWidget(panel, 0, 0)

        panel, self.orientation_label = self.create_metric(
            'ORIENTAÇÃO', '--'
        )
        telemetry_grid.addWidget(panel, 0, 1)

        panel, self.gps_label = self.create_metric(
            'SINAL GPS', 'WAITING'
        )
        telemetry_grid.addWidget(panel, 0, 2)

        panel, self.lidar_label = self.create_metric(
            'OBSTÁCULO MAIS PRÓXIMO', '--'
        )
        telemetry_grid.addWidget(panel, 1, 0)

        panel, self.velocity_label = self.create_metric(
            'VELOCIDADE', '--'
        )
        telemetry_grid.addWidget(panel, 1, 1)

        panel, self.gps_coordinates_label = self.create_metric(
            'LATITUDE / LONGITUDE', '--'
        )
        telemetry_grid.addWidget(panel, 1, 2)

        telemetry_layout.addLayout(telemetry_grid)

        left_column.addWidget(telemetry_panel, 1)

        content.addLayout(left_column, 3)

        # RIGHT COLUMN SCROLL AREA
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)

        right_widget = QWidget()
        right_layout = QVBoxLayout(right_widget)
        right_layout.setContentsMargins(0, 0, 4, 0)
        right_layout.setSpacing(12)

        # CONTROL PANEL
        control_panel = QFrame()
        control_panel.setObjectName('panel')

        control_layout = QVBoxLayout(control_panel)
        control_layout.setContentsMargins(15, 15, 15, 15)
        control_layout.setSpacing(8)

        control_layout.addWidget(
            self.create_section_title('CONTROLE DO ROBÔ')
        )

        self.auto_button = QPushButton('MODO AUTO')
        self.auto_button.setObjectName('start')
        self.auto_button.clicked.connect(
            self.arm_auto_mode
        )

        self.manual_button = QPushButton('MODO MANUAL')
        self.manual_button.setObjectName('manual')
        self.manual_button.clicked.connect(
            self.manual_mode
        )

        self.dock_button = QPushButton('DOCK')
        self.dock_button.setObjectName('dock')
        self.dock_button.clicked.connect(
            self.start_docking
        )

        header.addWidget(self.auto_button)
        header.addWidget(self.manual_button)
        control_layout.addWidget(self.dock_button)

        self.marker_label = QLabel('ARUCO MARKER: ID 42')
        self.marker_label.setStyleSheet(
            'font-size: 13px; font-weight: bold;'
        )

        control_layout.addWidget(self.marker_label)

        control_layout.addWidget(
            self.create_section_title('DISTÂNCIA À DOCK')
        )

        self.distance_label = QLabel('--.-- m')
        self.distance_label.setObjectName('metric')

        control_layout.addWidget(self.distance_label)

        # SPEED
        control_layout.addWidget(
            self.create_section_title('VELOCIDADE MANUAL')
        )

        linear_header = QHBoxLayout()

        linear_header.addWidget(QLabel('Velocidade linear'))

        self.linear_value_label = QLabel('0.20 m/s')

        linear_header.addStretch()
        linear_header.addWidget(self.linear_value_label)

        control_layout.addLayout(linear_header)

        self.linear_slider = QSlider(Qt.Horizontal)
        self.linear_slider.setRange(5, 50)
        self.linear_slider.setValue(20)
        self.linear_slider.valueChanged.connect(
            self.update_linear_speed
        )

        control_layout.addWidget(self.linear_slider)

        angular_header = QHBoxLayout()

        angular_header.addWidget(QLabel('Velocidade angular'))

        self.angular_value_label = QLabel('0.60 rad/s')

        angular_header.addStretch()
        angular_header.addWidget(self.angular_value_label)

        control_layout.addLayout(angular_header)

        self.angular_slider = QSlider(Qt.Horizontal)
        self.angular_slider.setRange(10, 120)
        self.angular_slider.setValue(60)
        self.angular_slider.valueChanged.connect(
            self.update_angular_speed
        )

        control_layout.addWidget(self.angular_slider)

        # CONDUÇÃO MANUAL
        control_layout.addWidget(
            self.create_section_title('CONDUÇÃO MANUAL')
        )

        control_layout.addWidget(
            QLabel('WASD / ARROWS')
        )

        direction_grid = QGridLayout()
        direction_grid.setSpacing(5)

        self.direction_buttons = {}

        self.create_direction_button(
            '▲', 'forward', direction_grid, 0, 1
        )

        self.create_direction_button(
            '◀', 'left', direction_grid, 1, 0
        )

        self.create_direction_button(
            '■', 'stop', direction_grid, 1, 1
        )

        self.create_direction_button(
            '▶', 'right', direction_grid, 1, 2
        )

        self.create_direction_button(
            '▼', 'backward', direction_grid, 2, 1
        )

        control_layout.addLayout(direction_grid)

        self.stop_button = QPushButton('PARAR')
        self.stop_button.setObjectName('stop')
        self.stop_button.clicked.connect(
            self.stop_robot
        )

        header.addWidget(self.stop_button)

        right_layout.addWidget(control_panel)

        # NAVIGATION PANEL
        navigation_panel = QFrame()
        navigation_panel.setObjectName('panel')

        navigation_layout = QVBoxLayout(navigation_panel)
        navigation_layout.setContentsMargins(15, 15, 15, 15)
        navigation_layout.setSpacing(9)

        navigation_layout.addWidget(
            self.create_section_title('NAVEGAÇÃO')
        )

        navigation_layout.addWidget(QLabel('Destino da navegação'))
        self.row_entry = QComboBox()
        config = Path(get_package_share_directory('atlas-zero')) / 'config' / 'entradas_fileiras.yaml'
        for entry in yaml.safe_load(config.read_text())['entradas']:
            self.row_entry.addItem(entry['nome'], entry)
            self.field_map.entries.append(entry)
        self.row_entry.addItem('Coordenadas manuais (map)', None)
        navigation_layout.addWidget(self.row_entry)

        self.xy_panel = QWidget()
        xy_layout = QHBoxLayout(self.xy_panel)
        xy_layout.setContentsMargins(0, 0, 0, 0)
        self.goal_x, self.goal_y = QDoubleSpinBox(), QDoubleSpinBox()
        for axis, field, initial in [('X', self.goal_x, 15.0), ('Y', self.goal_y, 3.0)]:
            field.setPrefix(f'{axis} ')
            field.setSuffix(' m')
            field.setDecimals(3)
            field.setRange(-1000.0, 1000.0)
            field.setValue(initial)
            xy_layout.addWidget(field)
        navigation_layout.addWidget(self.xy_panel)
        self.xy_panel.hide()
        self.row_entry.currentIndexChanged.connect(
            lambda _: self.xy_panel.setVisible(self.row_entry.currentData() is None)
        )

        self.field_map.selected.connect(self.select_map_target)
        self.field_map.rejected.connect(self.map_hint.setText)
        self.row_entry.currentIndexChanged.connect(self.refresh_map_target)
        self.goal_x.valueChanged.connect(self.refresh_map_target)
        self.goal_y.valueChanged.connect(self.refresh_map_target)
        self.refresh_map_target()

        if self.ros_node.speed_tests:
            self.auto_speed_label = QLabel()
            self.auto_speed_slider = QSlider(Qt.Horizontal)
            self.auto_speed_slider.setRange(5, 80)
            self.auto_speed_slider.setValue(round(self.ros_node.auto_limit * 100))
            self.auto_speed_slider.valueChanged.connect(self.update_auto_limit)
            navigation_layout.addWidget(self.auto_speed_label)
            navigation_layout.addWidget(self.auto_speed_slider)
            self.auto_speed_label.setText(f'Limite linear AUTO (simulação): {self.ros_node.auto_limit:.2f} m/s')

        self.navigate_button = QPushButton('IR ATÉ O DESTINO')

        self.navigate_button.setObjectName('navigate')
        self.navigate_button.clicked.connect(
            self.send_navigation_goal
        )

        navigation_layout.addWidget(self.navigate_button)

        self.cancel_navigation_button = QPushButton(
            'CANCELAR NAVEGAÇÃO'
        )

        self.cancel_navigation_button.setObjectName('cancel')
        self.cancel_navigation_button.clicked.connect(
            self.cancel_navigation
        )

        navigation_layout.addWidget(
            self.cancel_navigation_button
        )

        navigation_layout.addWidget(
            self.create_section_title('MISSÃO')
        )

        self.nav_status_label = QLabel('AGUARDANDO')
        self.nav_status_label.setStyleSheet(
            'font-size: 16px; font-weight: bold; color: #C4B5FD;'
        )

        navigation_layout.addWidget(self.nav_status_label)

        self.nav_feedback_label = QLabel('')
        self.nav_feedback_label.setStyleSheet(
            'font-size: 12px; color: #9CA3AF;'
        )

        self.nav_feedback_label.setWordWrap(True)

        navigation_layout.addWidget(
            self.nav_feedback_label
        )

        self.nav_server_label = QLabel(
            'NAV2: VERIFICANDO'
        )

        navigation_layout.addWidget(
            self.nav_server_label
        )

        right_layout.insertWidget(0, navigation_panel)
        right_layout.addStretch()

        scroll.setWidget(right_widget)

        content.addWidget(scroll, 2)

        main_layout.addLayout(content, 1)

        # FOOTER
        footer_panel = QFrame()
        footer_panel.setObjectName('panel')

        footer_layout = QHBoxLayout(footer_panel)

        self.camera_status = QLabel(
            'CAMERA: DISCONNECTED'
        )

        self.ros_status = QLabel(
            'ROS 2: CONNECTED'
        )

        self.robot_status = QLabel(
            'ROBOT: IDLE'
        )

        self.source_status = QLabel(
            'SOURCE: NONE'
        )

        for label in (
            self.camera_status,
            self.robot_status,
            self.source_status,
            self.ros_status
        ):
            label.setObjectName('footer')

        footer_layout.addWidget(self.camera_status)
        footer_layout.addStretch()
        footer_layout.addWidget(self.robot_status)
        footer_layout.addStretch()
        footer_layout.addWidget(self.source_status)
        footer_layout.addStretch()
        footer_layout.addWidget(self.ros_status)

        main_layout.addWidget(footer_panel)

    # -----------------------------------------------------
    # SPEED
    # -----------------------------------------------------

    def update_linear_speed(self, value):

        self.linear_speed = value / 100.0

        self.linear_value_label.setText(
            f'{self.linear_speed:.2f} m/s'
        )

    def update_angular_speed(self, value):

        self.angular_speed = value / 100.0

        self.angular_value_label.setText(
            f'{self.angular_speed:.2f} rad/s'
        )

    # -----------------------------------------------------
    # DIRECTION BUTTONS
    # -----------------------------------------------------

    def create_direction_button(
        self, text, direction, layout, row, column
    ):

        button = QPushButton(text)
        button.setObjectName('direction')
        button.setMinimumSize(55, 42)

        button.pressed.connect(
            lambda d=direction: self.press_direction(d)
        )

        button.released.connect(
            lambda d=direction: self.release_direction(d)
        )

        if direction == 'stop':
            button.clicked.connect(self.stop_robot)
        else:
            self.direction_buttons[direction] = button

        layout.addWidget(button, row, column)

    def press_direction(self, direction):

        if self.ros_node.current_mode != 'MANUAL':
            return

        self.pressed_keys.add(direction)

    def release_direction(self, direction):

        self.pressed_keys.discard(direction)

    # -----------------------------------------------------
    # CAMERA
    # -----------------------------------------------------

    def update_camera(self, image):

        pixmap = QPixmap.fromImage(image)

        self.camera_label.setPixmap(
            pixmap.scaled(
                self.camera_label.size(),
                Qt.KeepAspectRatio,
                Qt.SmoothTransformation
            )
        )

    # -----------------------------------------------------
    # MODES
    # -----------------------------------------------------

    def arm_auto_mode(self):

        self.pressed_keys.clear()

        self.ros_node.stop_manual()

        self.ros_node.cancel_navigation()

        self.ros_node.set_docking(False)
        self.ros_node.set_mode('AUTO')
        self.ros_node.set_auto_source('NONE')

    def manual_mode(self):

        self.ros_node.cancel_navigation()

        self.ros_node.set_docking(False)
        self.ros_node.set_auto_source('NONE')

        self.pressed_keys.clear()

        self.ros_node.stop_manual()
        self.ros_node.set_mode('MANUAL')

    def start_docking(self):

        if self.ros_node.current_mode != 'AUTO':
            return

        self.ros_node.cancel_navigation()

        self.pressed_keys.clear()

        self.ros_node.stop_manual()

        self.ros_node.set_auto_source('DOCKING')

        self.ros_node.set_docking(False)
        self.ros_node.set_docking(True)

    def stop_robot(self):

        self.pressed_keys.clear()

        self.ros_node.cancel_navigation()

        self.ros_node.set_docking(False)
        self.ros_node.set_auto_source('NONE')

        self.ros_node.stop_manual()
        self.ros_node.set_mode('MANUAL')

    # -----------------------------------------------------
    # NAVIGATION UI
    # -----------------------------------------------------

    def send_navigation_goal(self):

        if self.ros_node.current_mode != 'AUTO':

            self.ros_node.nav_status = (
                'ERRO: ATIVE MODO AUTO PRIMEIRO'
            )

            return

        entry = self.row_entry.currentData()
        if entry is None:
            x, y = self.goal_x.value(), self.goal_y.value()
            entry = {'nome': f'XY ({x:.3f}, {y:.3f})', 'x': x, 'y': y}
        self.ros_node.send_navigation_goal(entry)

    def select_map_target(self, x, y):
        if self.ros_node.nav_active:
            self.map_hint.setText('Cancele ou conclua a navegação para escolher outro destino.')
            return
        self.row_entry.setCurrentIndex(self.row_entry.count()-1)
        self.goal_x.setValue(x)
        self.goal_y.setValue(y)
        self.map_hint.setText(f'Destino marcado em ({x:.2f}, {y:.2f}) m. Envie pelo painel de navegação.')

    def refresh_map_target(self):
        entry = self.row_entry.currentData()
        self.field_map.target = ((entry['x'], entry['y']) if entry
                                 else (self.goal_x.value(), self.goal_y.value()))
        self.field_map.update()
        self.map_hint.setText('Clique em uma área livre para marcar o destino.')

    def update_auto_limit(self, value):
        self.ros_node.auto_limit = value / 100.0
        self.auto_speed_label.setText(f'Limite linear AUTO (simulação): {value / 100:.2f} m/s')
        self.ros_node.publish_speed_limit()

    def cancel_navigation(self):

        self.ros_node.cancel_navigation()

    # -----------------------------------------------------
    # KEYBOARD
    # -----------------------------------------------------

    def keyPressEvent(self, event):

        if event.isAutoRepeat():
            return

        if event.key() == Qt.Key_Space:
            self.stop_robot()
            return

        if self.ros_node.current_mode != 'MANUAL':
            return

        key_map = {
            Qt.Key_W: 'forward',
            Qt.Key_Up: 'forward',

            Qt.Key_S: 'backward',
            Qt.Key_Down: 'backward',

            Qt.Key_A: 'left',
            Qt.Key_Left: 'left',

            Qt.Key_D: 'right',
            Qt.Key_Right: 'right'
        }

        direction = key_map.get(event.key())

        if direction:
            self.pressed_keys.add(direction)

    def keyReleaseEvent(self, event):

        if event.isAutoRepeat():
            return

        key_map = {
            Qt.Key_W: 'forward',
            Qt.Key_Up: 'forward',

            Qt.Key_S: 'backward',
            Qt.Key_Down: 'backward',

            Qt.Key_A: 'left',
            Qt.Key_Left: 'left',

            Qt.Key_D: 'right',
            Qt.Key_Right: 'right'
        }

        direction = key_map.get(event.key())

        if direction:
            self.pressed_keys.discard(direction)

    # -----------------------------------------------------
    # CONDUÇÃO MANUAL
    # -----------------------------------------------------

    def update_manual_control(self):

        if self.ros_node.current_mode != 'MANUAL':
            return

        linear = 0.0
        angular = 0.0

        if 'forward' in self.pressed_keys:
            linear += self.linear_speed

        if 'backward' in self.pressed_keys:
            linear -= self.linear_speed

        if 'left' in self.pressed_keys:
            angular += self.angular_speed

        if 'right' in self.pressed_keys:
            angular -= self.angular_speed

        self.ros_node.publish_manual(
            linear,
            angular
        )

    # -----------------------------------------------------
    # ROS
    # -----------------------------------------------------

    def spin_ros(self):

        if rclpy.ok():

            rclpy.spin_once(
                self.ros_node,
                timeout_sec=0
            )

    # -----------------------------------------------------
    # STATUS
    # -----------------------------------------------------

    def fresh(self, timestamp, timeout=1.5):

        return (
            timestamp is not None
            and time.monotonic() - timestamp < timeout
        )

    def update_status(self):

        node = self.ros_node

        self.field_map.pose = ((node.position_x, node.position_y, node.yaw)
                               if self.fresh(node.last_odom_time) else None)
        self.field_map.update()
        self.row_entry.setEnabled(not node.nav_active)
        self.xy_panel.setEnabled(not node.nav_active)

        state = node.current_state
        mode = node.current_mode
        source = node.current_source

        # Docking state
        state_colors = {
            'IDLE': '#9CA3AF',
            'SEARCHING': '#FBBF24',
            'ALIGNING': '#60A5FA',
            'APPROACHING': '#34D399',
            'DOCKED': '#22C55E',
            'LOST': '#EF4444'
        }

        self.state_label.setText(state)

        self.state_label.setStyleSheet(
            'font-size: 23px; font-weight: bold; color: '
            + state_colors.get(state, '#FFFFFF')
        )

        # Mode
        if mode == 'AUTO':

            self.mode_label.setText('MODO AUTO')
            self.mode_label.setStyleSheet(
                'font-size: 14px; font-weight: bold; color: #34D399;'
            )

        else:

            self.mode_label.setText('MODO MANUAL')
            self.mode_label.setStyleSheet(
                'font-size: 14px; font-weight: bold; color: #60A5FA;'
            )

        # GPS
        if self.fresh(node.last_gps_time):

            if node.gps_status >= 0:
                gps_text = 'FIX'
                gps_color = '#34D399'
            else:
                gps_text = 'NO FIX'
                gps_color = '#EF4444'

            self.gps_label.setText(gps_text)
            self.gps_label.setStyleSheet(
                f'font-size: 21px; font-weight: bold; color: {gps_color};'
            )

            self.gps_coordinates_label.setText(
                f'{node.latitude:.6f}\n{node.longitude:.6f}'
            )

        else:

            self.gps_label.setText('OFFLINE')
            self.gps_coordinates_label.setText('--')

        # Map position
        if self.fresh(node.last_odom_time):

            self.position_label.setText(
                f'X {node.position_x:.2f} / Y {node.position_y:.2f}'
            )

            self.orientation_label.setText(
                f'{math.degrees(node.yaw):.1f}°'
            )

            self.velocity_label.setText(
                f'{node.linear_velocity:.2f} m/s\n'
                f'{node.angular_velocity:.2f} rad/s'
            )

        else:

            self.position_label.setText('-- / --')
            self.orientation_label.setText('--')
            self.velocity_label.setText('--')

        # LiDAR
        if self.fresh(node.last_scan_time):

            if node.lidar_min_distance is not None:

                self.lidar_label.setText(
                    f'{node.lidar_min_distance:.2f} m'
                )

            else:

                self.lidar_label.setText('NO RETURNS')

        else:

            self.lidar_label.setText('OFFLINE')

        # Docking distance
        if (
            node.distance is not None
            and self.fresh(node.last_distance_time, 1.0)
        ):

            self.distance_label.setText(
                f'{node.distance:.2f} m'
            )

        else:

            self.distance_label.setText('--.-- m')

        # Camera
        if self.fresh(node.last_camera_time):

            self.camera_status.setText(
                'CAMERA: CONNECTED'
            )

            self.camera_status.setStyleSheet(
                'color: #34D399; font-size: 12px;'
            )

        else:

            self.camera_status.setText(
                'CAMERA: DISCONNECTED'
            )

            self.camera_status.setStyleSheet(
                'color: #EF4444; font-size: 12px;'
            )

        # Footer
        self.robot_status.setText(
            f'ROBOT: {state}'
        )

        self.source_status.setText(
            f'SOURCE: {source}'
        )

        self.ros_status.setText(
            'ROS 2: CONNECTED'
        )

        # Navigation server
        nav_ready = node.nav_client.server_is_ready()

        if nav_ready:

            self.nav_server_label.setText(
                'NAV2: CONNECTED'
            )

            self.nav_server_label.setStyleSheet(
                'color: #34D399; font-size: 12px;'
            )

        else:

            self.nav_server_label.setText(
                'NAV2: DISCONNECTED'
            )

            self.nav_server_label.setStyleSheet(
                'color: #EF4444; font-size: 12px;'
            )

        if node.speed_tests and not self.auto_speed_slider.isSliderDown():
            value = round(node.auto_limit * 100)
            if self.auto_speed_slider.value() != value:
                self.auto_speed_slider.blockSignals(True)
                self.auto_speed_slider.setValue(value)
                self.auto_speed_slider.blockSignals(False)
                self.auto_speed_label.setText(f'Limite linear AUTO (simulação): {node.auto_limit:.2f} m/s')

        self.nav_status_label.setText(
            node.nav_status
        )

        self.nav_feedback_label.setText(
            node.nav_feedback
        )

        # Buttons
        self.auto_button.setEnabled(
            mode != 'AUTO'
        )

        self.manual_button.setEnabled(
            mode != 'MANUAL'
        )

        docking_active = state in (
            'SEARCHING',
            'ALIGNING',
            'APPROACHING'
        )

        self.dock_button.setEnabled(
            mode == 'AUTO'
            and not docking_active
            and source != 'NAVIGATION'
        )

        if docking_active:
            self.dock_button.setText('DOCKING ACTIVE')
        else:
            self.dock_button.setText('DOCK')

        # Navigation controls
        self.navigate_button.setEnabled(
            mode == 'AUTO'
            and nav_ready
            and not node.nav_active
            and source != 'DOCKING'
        )

        self.cancel_navigation_button.setEnabled(
            node.nav_active
        )

        # Manual controls
        for button in self.direction_buttons.values():

            button.setEnabled(
                mode == 'MANUAL'
            )

        self.linear_slider.setEnabled(
            mode == 'MANUAL'
        )

        self.angular_slider.setEnabled(
            mode == 'MANUAL'
        )

    # -----------------------------------------------------
    # SHUTDOWN
    # -----------------------------------------------------

    def closeEvent(self, event):

        self.pressed_keys.clear()

        self.ros_node.shutdown_commands()

        self.ros_timer.stop()
        self.ui_timer.stop()
        self.manual_timer.stop()

        event.accept()


# =========================================================
# MAIN
# =========================================================

def main():

    rclpy.init()

    ros_node = DockingROS()

    app = QApplication(sys.argv)

    window = DockingDashboard(ros_node)
    window.show()

    try:

        exit_code = app.exec_()

    finally:

        ros_node.shutdown_commands()

        ros_node.destroy_node()
        rclpy.shutdown()

    sys.exit(exit_code)


if __name__ == '__main__':
    main()