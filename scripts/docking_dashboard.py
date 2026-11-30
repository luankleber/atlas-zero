#!/usr/bin/env python3

import sys
import time

import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String, Float32

from cv_bridge import CvBridge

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
    QSlider
)

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QImage, QPixmap


class DockingROS(Node):

    def __init__(self):
        super().__init__('docking_dashboard')

        self.bridge = CvBridge()

        self.last_camera_time = None
        self.last_distance_time = None

        self.current_state = 'IDLE'
        self.distance = None
        self.current_mode = 'MANUAL'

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

        self.manual_pub = self.create_publisher(
            Twist,
            '/manual_cmd_vel',
            10
        )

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

    def set_docking(self, enabled):

        msg = Bool()
        msg.data = enabled

        self.enable_pub.publish(msg)

    def set_mode(self, mode):

        msg = String()
        msg.data = mode

        self.mode_pub.publish(msg)
        self.current_mode = mode

    def publish_manual(self, linear, angular):

        msg = Twist()

        msg.linear.x = linear
        msg.angular.z = angular

        self.manual_pub.publish(msg)

    def stop_manual(self):
        self.publish_manual(0.0, 0.0)


class DockingDashboard(QMainWindow):

    def __init__(self, ros_node):

        super().__init__()

        self.ros_node = ros_node

        self.setWindowTitle('ATLAS ZERO | Solar Inspection')
        self.resize(1250, 850)
        self.setMinimumSize(1000, 700)

        # Movement configuration
        self.linear_speed = 0.20
        self.angular_speed = 0.60

        self.max_linear_speed = 0.50
        self.max_angular_speed = 1.20

        self.pressed_keys = set()

        self.setFocusPolicy(Qt.StrongFocus)

        self.setStyleSheet("""
            QMainWindow {
                background-color: #111827;
            }

            QWidget {
                color: #E5E7EB;
                font-family: 'Arial';
            }

            QFrame#panel {
                background-color: #1F2937;
                border: 1px solid #374151;
                border-radius: 10px;
            }

            QLabel#title {
                font-size: 23px;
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
                font-size: 25px;
                font-weight: bold;
                color: #FBBF24;
            }

            QLabel#metric {
                font-size: 30px;
                font-weight: bold;
                color: #F9FAFB;
            }

            QLabel#metric_unit {
                font-size: 13px;
                color: #9CA3AF;
            }

            QLabel#camera {
                background-color: #030712;
                border: 1px solid #374151;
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

            QPushButton#start:hover {
                background-color: #15803D;
            }

            QPushButton#manual {
                background-color: #2563EB;
                color: white;
            }

            QPushButton#manual:hover {
                background-color: #1D4ED8;
            }

            QPushButton#dock {
                background-color: #0D9488;
                color: white;
            }

            QPushButton#dock:hover {
                background-color: #0F766E;
            }

            QPushButton#stop {
                background-color: #DC2626;
                color: white;
            }

            QPushButton#stop:hover {
                background-color: #B91C1C;
            }

            QPushButton#direction {
                background-color: #374151;
                color: white;
                font-size: 20px;
                padding: 10px;
            }

            QPushButton#direction:pressed {
                background-color: #2563EB;
            }

            QPushButton:disabled {
                background-color: #374151;
                color: #6B7280;
            }

            QSlider::groove:horizontal {
                background: #374151;
                height: 6px;
                border-radius: 3px;
            }

            QSlider::handle:horizontal {
                background: #60A5FA;
                width: 16px;
                margin: -6px 0;
                border-radius: 8px;
            }

            QSlider::sub-page:horizontal {
                background: #2563EB;
                border-radius: 3px;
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

        # Interface update
        self.ui_timer = QTimer()
        self.ui_timer.timeout.connect(self.update_status)
        self.ui_timer.start(200)

        # Manual movement loop (20 Hz)
        self.manual_timer = QTimer()
        self.manual_timer.timeout.connect(
            self.update_manual_control
        )
        self.manual_timer.start(50)

    # --------------------------------------------------
    # UI
    # --------------------------------------------------

    def build_ui(self):

        central = QWidget()
        self.setCentralWidget(central)

        main_layout = QVBoxLayout(central)
        main_layout.setContentsMargins(20, 16, 20, 16)
        main_layout.setSpacing(15)

        # HEADER
        header = QHBoxLayout()

        title_layout = QVBoxLayout()

        title = QLabel('ATLAS ZERO')
        title.setObjectName('title')

        subtitle = QLabel('SOLAR INSPECTION SYSTEM')
        subtitle.setObjectName('subtitle')

        title_layout.addWidget(title)
        title_layout.addWidget(subtitle)

        header.addLayout(title_layout)
        header.addStretch()

        self.mode_label = QLabel('MANUAL MODE')
        self.mode_label.setStyleSheet(
            'font-size: 14px; font-weight: bold; color: #60A5FA;'
        )

        header.addWidget(self.mode_label)

        self.state_label = QLabel('IDLE')
        self.state_label.setObjectName('state')

        header.addWidget(self.state_label)

        main_layout.addLayout(header)

        # MAIN CONTENT
        content = QHBoxLayout()
        content.setSpacing(15)

        # CAMERA PANEL
        camera_panel = QFrame()
        camera_panel.setObjectName('panel')

        camera_layout = QVBoxLayout(camera_panel)
        camera_layout.setContentsMargins(15, 15, 15, 15)

        camera_title = QLabel('FRONT CAMERA')
        camera_title.setObjectName('section')

        camera_layout.addWidget(camera_title)

        self.camera_label = QLabel('WAITING FOR CAMERA...')
        self.camera_label.setObjectName('camera')
        self.camera_label.setAlignment(Qt.AlignCenter)
        self.camera_label.setMinimumSize(500, 350)

        self.camera_label.setSizePolicy(
            QSizePolicy.Expanding,
            QSizePolicy.Expanding
        )

        camera_layout.addWidget(self.camera_label, 1)

        content.addWidget(camera_panel, 3)

        # CONTROL PANEL
        control_panel = QFrame()
        control_panel.setObjectName('panel')

        control_layout = QVBoxLayout(control_panel)
        control_layout.setContentsMargins(20, 20, 20, 20)
        control_layout.setSpacing(10)

        control_title = QLabel('ROBOT CONTROL')
        control_title.setObjectName('section')

        control_layout.addWidget(control_title)

        # MODE BUTTONS
        self.auto_button = QPushButton('AUTO MODE')
        self.auto_button.setObjectName('start')
        self.auto_button.clicked.connect(
            self.arm_auto_mode
        )

        self.manual_button = QPushButton('MANUAL MODE')
        self.manual_button.setObjectName('manual')
        self.manual_button.clicked.connect(
            self.manual_mode
        )

        control_layout.addWidget(self.auto_button)
        control_layout.addWidget(self.manual_button)

        # DOCKING BUTTON
        self.dock_button = QPushButton('DOCK')
        self.dock_button.setObjectName('dock')
        self.dock_button.clicked.connect(
            self.start_docking
        )

        control_layout.addWidget(self.dock_button)

        # MARKER
        self.marker_label = QLabel('MARKER ID: 42')
        self.marker_label.setStyleSheet(
            'font-size: 16px; font-weight: bold;'
        )

        control_layout.addWidget(self.marker_label)

        # DISTANCE
        distance_title = QLabel('FRONT DISTANCE')
        distance_title.setObjectName('section')

        control_layout.addWidget(distance_title)

        self.distance_label = QLabel('--.--')
        self.distance_label.setObjectName('metric')

        control_layout.addWidget(self.distance_label)

        distance_unit = QLabel('meters')
        distance_unit.setObjectName('metric_unit')

        control_layout.addWidget(distance_unit)

        # TARGET
        target_title = QLabel('TARGET DISTANCE')
        target_title.setObjectName('section')

        control_layout.addWidget(target_title)

        target_value = QLabel('1.50 m')
        target_value.setStyleSheet(
            'font-size: 21px; font-weight: bold; color: #60A5FA;'
        )

        control_layout.addWidget(target_value)

        # SPEED CONTROLS
        speed_title = QLabel('MANUAL SPEED')
        speed_title.setObjectName('section')

        control_layout.addWidget(speed_title)

        # LINEAR SPEED
        linear_header = QHBoxLayout()

        linear_label = QLabel('Linear velocity')
        linear_label.setStyleSheet('font-size: 12px;')

        self.linear_value_label = QLabel('0.20 m/s')
        self.linear_value_label.setStyleSheet(
            'font-size: 12px; font-weight: bold; color: #60A5FA;'
        )

        linear_header.addWidget(linear_label)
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

        # ANGULAR SPEED
        angular_header = QHBoxLayout()

        angular_label = QLabel('Angular velocity')
        angular_label.setStyleSheet('font-size: 12px;')

        self.angular_value_label = QLabel('0.60 rad/s')
        self.angular_value_label.setStyleSheet(
            'font-size: 12px; font-weight: bold; color: #60A5FA;'
        )

        angular_header.addWidget(angular_label)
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

        # MANUAL CONTROLS
        manual_title = QLabel('MANUAL MOVEMENT')
        manual_title.setObjectName('section')

        control_layout.addWidget(manual_title)

        self.manual_hint = QLabel('WASD / ARROWS')
        self.manual_hint.setStyleSheet(
            'font-size: 11px; color: #9CA3AF;'
        )

        control_layout.addWidget(self.manual_hint)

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

        control_layout.addStretch()

        # STOP
        self.stop_button = QPushButton('STOP')
        self.stop_button.setObjectName('stop')
        self.stop_button.clicked.connect(
            self.stop_robot
        )

        control_layout.addWidget(self.stop_button)

        content.addWidget(control_panel, 1)

        main_layout.addLayout(content, 1)

        # FOOTER
        footer_panel = QFrame()
        footer_panel.setObjectName('panel')

        footer_layout = QHBoxLayout(footer_panel)

        self.camera_status = QLabel('CAMERA: DISCONNECTED')
        self.camera_status.setObjectName('footer')

        self.ros_status = QLabel('ROS 2: CONNECTED')
        self.ros_status.setObjectName('footer')

        self.robot_status = QLabel('ROBOT: IDLE')
        self.robot_status.setObjectName('footer')

        footer_layout.addWidget(self.camera_status)
        footer_layout.addStretch()
        footer_layout.addWidget(self.ros_status)
        footer_layout.addStretch()
        footer_layout.addWidget(self.robot_status)

        main_layout.addWidget(footer_panel)

    # --------------------------------------------------
    # SPEED CONTROLS
    # --------------------------------------------------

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

    # --------------------------------------------------
    # DIRECTION BUTTONS
    # --------------------------------------------------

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

    # --------------------------------------------------
    # CAMERA
    # --------------------------------------------------

    def update_camera(self, image):

        pixmap = QPixmap.fromImage(image)

        self.camera_label.setPixmap(
            pixmap.scaled(
                self.camera_label.size(),
                Qt.KeepAspectRatio,
                Qt.SmoothTransformation
            )
        )

    # --------------------------------------------------
    # MODE CONTROL
    # --------------------------------------------------

    def arm_auto_mode(self):

        self.pressed_keys.clear()

        self.ros_node.stop_manual()

        # Garante que o docking não comece automaticamente
        self.ros_node.set_docking(False)

        # Apenas arma o modo AUTO
        self.ros_node.set_mode('AUTO')

    def manual_mode(self):

        # Desabilita o docking antes de trocar o modo
        self.ros_node.set_docking(False)

        self.pressed_keys.clear()

        self.ros_node.stop_manual()

        self.ros_node.set_mode('MANUAL')

    def start_docking(self):

        # Só permite iniciar docking em AUTO
        if self.ros_node.current_mode != 'AUTO':
            return

        self.pressed_keys.clear()

        self.ros_node.stop_manual()

        self.ros_node.set_docking(True)

    def stop_robot(self):

        self.pressed_keys.clear()

        self.ros_node.set_docking(False)

        self.ros_node.stop_manual()

        # STOP retorna o robô para MANUAL
        self.ros_node.set_mode('MANUAL')

    # --------------------------------------------------
    # KEYBOARD CONTROL
    # --------------------------------------------------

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

    # --------------------------------------------------
    # MANUAL MOVEMENT
    # --------------------------------------------------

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

    # --------------------------------------------------
    # ROS
    # --------------------------------------------------

    def spin_ros(self):

        if rclpy.ok():
            rclpy.spin_once(
                self.ros_node,
                timeout_sec=0
            )

    # --------------------------------------------------
    # STATUS
    # --------------------------------------------------

    def update_status(self):

        state = self.ros_node.current_state
        mode = self.ros_node.current_mode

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
            f'font-size: 25px; font-weight: bold; '
            f'color: {state_colors.get(state, "#FFFFFF")};'
        )

        # Mode indicator
        if mode == 'AUTO':

            self.mode_label.setText('AUTO MODE ARMED')
            self.mode_label.setStyleSheet(
                'font-size: 14px; font-weight: bold; color: #34D399;'
            )

        else:

            self.mode_label.setText('MANUAL MODE')
            self.mode_label.setStyleSheet(
                'font-size: 14px; font-weight: bold; color: #60A5FA;'
            )

        # Distance
        distance = self.ros_node.distance

        if (
            distance is not None
            and self.ros_node.last_distance_time is not None
            and time.monotonic() - self.ros_node.last_distance_time < 1.0
        ):
            self.distance_label.setText(
                f'{distance:.2f}'
            )
        else:
            self.distance_label.setText('--.--')

        # Camera status
        camera_connected = (
            self.ros_node.last_camera_time is not None
            and time.monotonic() - self.ros_node.last_camera_time < 1.0
        )

        if camera_connected:

            self.camera_status.setText('CAMERA: CONNECTED')
            self.camera_status.setStyleSheet(
                'color: #34D399; font-size: 12px;'
            )

        else:

            self.camera_status.setText('CAMERA: DISCONNECTED')
            self.camera_status.setStyleSheet(
                'color: #EF4444; font-size: 12px;'
            )

        self.robot_status.setText(
            f'ROBOT: {state}'
        )

        # AUTO button: arms automatic mode
        self.auto_button.setEnabled(mode != 'AUTO')

        # MANUAL button
        self.manual_button.setEnabled(mode != 'MANUAL')

        # DOCK button: only available in AUTO
        docking_active = state in (
            'SEARCHING',
            'ALIGNING',
            'APPROACHING'
        )

        self.dock_button.setEnabled(
            mode == 'AUTO'
            and not docking_active
        )

        if docking_active:
            self.dock_button.setText('DOCKING ACTIVE')
        else:
            self.dock_button.setText('DOCK')

        # Manual controls only in MANUAL
        for button in self.direction_buttons.values():
            button.setEnabled(mode == 'MANUAL')

        self.linear_slider.setEnabled(mode == 'MANUAL')
        self.angular_slider.setEnabled(mode == 'MANUAL')

    # --------------------------------------------------
    # SHUTDOWN
    # --------------------------------------------------

    def closeEvent(self, event):

        self.pressed_keys.clear()

        self.ros_node.set_docking(False)
        self.ros_node.stop_manual()
        self.ros_node.set_mode('MANUAL')

        self.ros_timer.stop()
        self.ui_timer.stop()
        self.manual_timer.stop()

        event.accept()


def main():

    rclpy.init()

    ros_node = DockingROS()

    app = QApplication(sys.argv)

    window = DockingDashboard(ros_node)
    window.show()

    try:
        exit_code = app.exec_()

    finally:
        ros_node.set_docking(False)
        ros_node.stop_manual()
        ros_node.set_mode('MANUAL')

        ros_node.destroy_node()
        rclpy.shutdown()

    sys.exit(exit_code)


if __name__ == '__main__':
    main()