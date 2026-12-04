#!/usr/bin/env python3

import sys
import time
import math
from datetime import datetime
from pathlib import Path

from manual_gamepad import ManualGamepad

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
    QScrollArea,
    QProgressBar,
    QTextEdit,
    QGraphicsDropShadowEffect
)

from PyQt5.QtSvg import QSvgRenderer
from PyQt5.QtCore import QByteArray, Qt, QTimer, QPointF, QRectF, QSize, pyqtSignal
from PyQt5.QtGui import QColor, QImage, QPainter, QPen, QPixmap, QPolygonF

_SCRIPT_DIR = str(Path(__file__).resolve().parent)
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from hud_widgets import (
    AmbientCanvas,
    HeadingGauge,
    LiquidGlassPanel,
    make_svg_icon,
    make_svg_pixmap,
)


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
        self.gamepad = ManualGamepad()
        self.dashboard_active = QApplication.applicationState() == Qt.ApplicationActive
        self.resume_device = None
        self.resume_deadline = 0.
        self._last_log_state = {}

        self.setFocusPolicy(Qt.StrongFocus)

        self.load_stylesheet()

        self.build_ui()
        QApplication.instance().applicationStateChanged.connect(self.dashboard_focus_changed)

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

    def load_stylesheet(self):
        """Carrega o arquivo QSS externo do tema Liquid Crystal HUD."""
        candidates = [
            Path(__file__).resolve().parent / 'liquid_hud.qss',
            Path(__file__).parent / 'liquid_hud.qss',
        ]
        try:
            share_dir = Path(get_package_share_directory('atlas-zero'))
            candidates.extend([
                share_dir / 'config' / 'liquid_hud.qss',
                share_dir / 'liquid_hud.qss',
            ])
        except Exception:
            pass

        for qss_path in candidates:
            if qss_path.is_file():
                qss_text = qss_path.read_text(encoding='utf-8').replace(
                    '{{ASSET_DIR}}', qss_path.parent.as_posix()
                )
                self.setStyleSheet(qss_text)
                return

    def apply_glass_shadow(self, widget, blur=28, y_offset=6, alpha=125):
        """Aplica sombra suave para profundidade entre camadas."""
        shadow = QGraphicsDropShadowEffect(widget)
        shadow.setBlurRadius(blur)
        shadow.setOffset(0, y_offset)
        shadow.setColor(QColor(0, 0, 0, alpha))
        widget.setGraphicsEffect(shadow)

    def set_hud_state(self, widget, state, prop='hudState'):
        """Atualiza propriedade dinâmica de estilo apenas quando houver mudança."""
        if widget.property(prop) == state:
            return
        widget.setProperty(prop, state)
        widget.style().unpolish(widget)
        widget.style().polish(widget)

    def create_panel_header(self, icon_name, title_text, icon_color='#7DD3FC', trailing=None):
        """Cria cabeçalho padronizado de painel com ícone vetorial e título."""
        row = QHBoxLayout()
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(8)

        icon_label = QLabel()
        icon_label.setPixmap(make_svg_pixmap(icon_name, color=icon_color, size=15))
        icon_label.setFixedSize(16, 16)

        title_label = QLabel(title_text)
        title_label.setObjectName('panelTitle')

        row.addWidget(icon_label)
        row.addWidget(title_label)
        row.addStretch()

        if trailing is not None:
            row.addWidget(trailing)

        return row

    def create_metric(self, title, value='--', compact=False):
        """Cria card individual de telemetria com hierarquia tipográfica."""
        panel = QFrame()
        panel.setObjectName('metricCard')

        layout = QVBoxLayout(panel)
        layout.setContentsMargins(12, 10, 12, 10)
        layout.setSpacing(4)

        title_label = QLabel(title)
        title_label.setObjectName('metricLabel')

        value_label = QLabel(value)
        value_label.setObjectName('metricCompact' if compact else 'metric')

        layout.addWidget(title_label)
        layout.addWidget(value_label)

        return panel, value_label

    def create_hud_bar(self, maximum=100):
        """Cria barra de progresso minimalista para indicadores de telemetria."""
        bar = QProgressBar()
        bar.setObjectName('hudBar')
        bar.setRange(0, maximum)
        bar.setValue(0)
        bar.setTextVisible(False)
        return bar

    def append_event_log(self, level, message):
        """Registra eventos operacionais reais com diferenciação visual por nível."""
        if not hasattr(self, 'event_log'):
            return
        palette = {
            'INFO': ('#38BDF8', '#CBD5E1'),
            'WARN': ('#FBBF24', '#FDE68A'),
            'ERR': ('#F87171', '#FECACA'),
        }
        tag_color, msg_color = palette.get(level, ('#94A3B8', '#CBD5E1'))
        ts = datetime.now().strftime('%H:%M:%S')
        html = (
            f'<span style="color:#64748B;">{ts}</span> '
            f'<span style="color:{tag_color}; font-weight:700;">[{level}]</span> '
            f'<span style="color:{msg_color};">{message}</span>'
        )
        self.event_log.append(html)
        doc = self.event_log.document()
        if doc.blockCount() > 120:
            cursor = self.event_log.textCursor()
            cursor.movePosition(cursor.Start)
            cursor.select(cursor.BlockUnderCursor)
            cursor.removeSelectedText()
            cursor.deleteChar()

    def _record_transition(self, key, value, level, message):
        """Registra no log apenas quando um estado monitorado muda."""
        if key not in self._last_log_state:
            self._last_log_state[key] = value
            return
        if self._last_log_state[key] != value:
            self._last_log_state[key] = value
            self.append_event_log(level, message)

    def create_section_title(self, text):

        label = QLabel(text)
        label.setObjectName('metricLabel')

        return label

    # -----------------------------------------------------
    # BUILD UI
    # -----------------------------------------------------

    def build_ui(self):

        central = AmbientCanvas()
        self.setCentralWidget(central)

        main_layout = QVBoxLayout(central)
        main_layout.setContentsMargins(16, 14, 16, 12)
        main_layout.setSpacing(12)

        # =================================================
        # HEADER / TOP COMMAND BAR
        # =================================================
        header_panel = LiquidGlassPanel(variant='header', radius=13)
        self.apply_glass_shadow(header_panel, blur=24, y_offset=4, alpha=110)

        header = QHBoxLayout(header_panel)
        header.setContentsMargins(16, 10, 16, 10)
        header.setSpacing(12)

        brand_icon = QLabel()
        brand_icon.setPixmap(make_svg_pixmap('brand', color='#38BDF8', size=28))
        brand_icon.setFixedSize(30, 30)
        header.addWidget(brand_icon)

        title_layout = QVBoxLayout()
        title_layout.setSpacing(1)

        title = QLabel('ATLAS ZERO')
        title.setObjectName('brandTitle')

        subtitle = QLabel('INSPEÇÃO SOLAR AUTÔNOMA  ·  CONSOLE DE OPERAÇÃO')
        subtitle.setObjectName('brandSubtitle')

        title_layout.addWidget(title)
        title_layout.addWidget(subtitle)
        header.addLayout(title_layout)

        header.addSpacing(14)

        # Indicadores compactos de saúde dos subsistemas
        self.header_ros_chip = QLabel('● ROS 2')
        self.header_ros_chip.setObjectName('healthChip')
        self.set_hud_state(self.header_ros_chip, 'ok')

        self.header_cam_chip = QLabel('● CAM')
        self.header_cam_chip.setObjectName('healthChip')
        self.set_hud_state(self.header_cam_chip, 'danger')

        self.header_nav_chip = QLabel('● NAV2')
        self.header_nav_chip.setObjectName('healthChip')
        self.set_hud_state(self.header_nav_chip, 'warn')

        self.header_gnss_chip = QLabel('● GNSS')
        self.header_gnss_chip.setObjectName('healthChip')
        self.set_hud_state(self.header_gnss_chip, 'offline')

        for chip in (
            self.header_ros_chip,
            self.header_cam_chip,
            self.header_nav_chip,
            self.header_gnss_chip,
        ):
            header.addWidget(chip)

        header.addStretch()

        self.mode_label = QLabel('MANUAL')
        self.mode_label.setObjectName('modeBadge')
        self.set_hud_state(self.mode_label, 'manual')

        self.state_label = QLabel('IDLE')
        self.state_label.setObjectName('stateBadge')
        self.set_hud_state(self.state_label, 'IDLE')

        header.addWidget(self.mode_label)
        header.addWidget(self.state_label)

        divider = QFrame()
        divider.setObjectName('headerDivider')
        divider.setFixedHeight(26)
        header.addWidget(divider)

        # Controle segmentado estilo macOS (MANUAL | AUTO)
        mode_switch = QFrame()
        mode_switch.setObjectName('modeSwitchFrame')
        switch_layout = QHBoxLayout(mode_switch)
        switch_layout.setContentsMargins(3, 3, 3, 3)
        switch_layout.setSpacing(3)

        self.manual_button = QPushButton('MANUAL')
        self.manual_button.setObjectName('segManual')
        self.manual_button.setIcon(make_svg_icon('manual', color='#7DD3FC', size=14))
        self.manual_button.setIconSize(QSize(14, 14))
        self.manual_button.clicked.connect(self.manual_mode)
        self.set_hud_state(self.manual_button, 'true', prop='hudActive')

        self.auto_button = QPushButton('AUTO')
        self.auto_button.setObjectName('segAuto')
        self.auto_button.setIcon(make_svg_icon('auto', color='#34D399', size=14))
        self.auto_button.setIconSize(QSize(14, 14))
        self.auto_button.clicked.connect(self.arm_auto_mode)
        self.set_hud_state(self.auto_button, 'false', prop='hudActive')

        switch_layout.addWidget(self.manual_button)
        switch_layout.addWidget(self.auto_button)
        header.addWidget(mode_switch)

        self.stop_button = QPushButton('PARAR')
        self.stop_button.setObjectName('stop')
        self.stop_button.setIcon(make_svg_icon('estop', color='#FECACA', size=15))
        self.stop_button.setIconSize(QSize(15, 15))
        self.stop_button.clicked.connect(self.stop_robot)
        header.addWidget(self.stop_button)

        main_layout.addWidget(header_panel)

        # =================================================
        # MAIN CONTENT
        # =================================================
        content = QHBoxLayout()
        content.setSpacing(12)

        # LEFT / CENTER STAGE (MAPA DOMINANTE + CÂMERA & TELEMETRIA)
        left_column = QVBoxLayout()
        left_column.setSpacing(12)

        # 1) MAPA DE CAMPO
        map_panel = LiquidGlassPanel(variant='hero', radius=14)
        self.apply_glass_shadow(map_panel, blur=28, y_offset=6, alpha=120)

        map_layout = QVBoxLayout(map_panel)
        map_layout.setContentsMargins(14, 12, 14, 12)
        map_layout.setSpacing(8)

        self.map_hint = QLabel('Clique em uma área livre para marcar o destino.')
        self.map_hint.setObjectName('hint')

        map_header = self.create_panel_header(
            'map',
            'MAPA DO CAMPO  ·  NAVEGAÇÃO GNSS',
            icon_color='#38BDF8',
            trailing=self.map_hint,
        )
        map_layout.addLayout(map_header)

        map_viewport = QFrame()
        map_viewport.setObjectName('mapViewportFrame')
        map_vp_layout = QVBoxLayout(map_viewport)
        map_vp_layout.setContentsMargins(2, 2, 2, 2)
        self.field_map = FieldMap(Path(get_package_share_directory('atlas-zero')) / 'maps')
        map_vp_layout.addWidget(self.field_map)
        map_layout.addWidget(map_viewport, 1)

        legend_row = QHBoxLayout()
        legend_row.setSpacing(6)
        for chip_html in (
            '<span style="color:#58d9bf">▲</span> Robô (GNSS)',
            '<span style="color:#ffcf70">⊕</span> Destino',
            '<span style="color:#b1c8db">○</span> Entradas',
            '<span style="color:#ca99b0">■</span> Área restrita',
        ):
            chip = QLabel(chip_html)
            chip.setObjectName('legendChip')
            legend_row.addWidget(chip)
        legend_row.addStretch()
        map_layout.addLayout(legend_row)

        left_column.addWidget(map_panel, 5)

        # 2) BOTTOM STAGE: CÂMERA + TELEMETRIA LADO A LADO
        bottom_stage = QHBoxLayout()
        bottom_stage.setSpacing(12)

        # CÂMERA FRONTAL
        camera_panel = LiquidGlassPanel(variant='hero', radius=14)
        self.apply_glass_shadow(camera_panel, blur=28, y_offset=6, alpha=120)

        camera_layout = QVBoxLayout(camera_panel)
        camera_layout.setContentsMargins(14, 12, 14, 12)
        camera_layout.setSpacing(8)

        self.marker_label = QLabel('ARUCO MARKER: ID 42')
        self.marker_label.setObjectName('panelMeta')

        camera_layout.addLayout(
            self.create_panel_header(
                'camera',
                'CÂMERA FRONTAL  ·  ARUCO',
                icon_color='#38BDF8',
                trailing=self.marker_label,
            )
        )

        self.camera_label = QLabel('Aguardando imagem da câmera')
        self.camera_label.setObjectName('camera')
        self.camera_label.setAlignment(Qt.AlignCenter)
        self.camera_label.setMinimumSize(250, 160)
        self.camera_label.setSizePolicy(
            QSizePolicy.Expanding,
            QSizePolicy.Expanding
        )

        camera_layout.addWidget(self.camera_label, 1)
        bottom_stage.addWidget(camera_panel, 11)

        # TELEMETRIA ESTRUTURADA
        telemetry_panel = LiquidGlassPanel(variant='surface', radius=14)
        self.apply_glass_shadow(telemetry_panel, blur=26, y_offset=6, alpha=115)

        telemetry_layout = QVBoxLayout(telemetry_panel)
        telemetry_layout.setContentsMargins(14, 12, 14, 12)
        telemetry_layout.setSpacing(8)

        telemetry_layout.addLayout(
            self.create_panel_header(
                'telemetry',
                'TELEMETRIA  ·  SENSORES',
                icon_color='#7DD3FC',
            )
        )

        telemetry_grid = QGridLayout()
        telemetry_grid.setSpacing(8)

        # Card (0, 0): Posição + Bússola vetorial de Orientação
        pose_card = QFrame()
        pose_card.setObjectName('metricCard')
        pose_row = QHBoxLayout(pose_card)
        pose_row.setContentsMargins(12, 9, 10, 9)
        pose_row.setSpacing(8)

        pose_text_col = QVBoxLayout()
        pose_text_col.setSpacing(2)
        pos_title = QLabel('POSIÇÃO NO MAPA')
        pos_title.setObjectName('metricLabel')
        self.position_label = QLabel('-- / --')
        self.position_label.setObjectName('metricCompact')
        ori_title = QLabel('ORIENTAÇÃO')
        ori_title.setObjectName('metricLabel')
        self.orientation_label = QLabel('--')
        self.orientation_label.setObjectName('metric')

        pose_text_col.addWidget(pos_title)
        pose_text_col.addWidget(self.position_label)
        pose_text_col.addSpacing(2)
        pose_text_col.addWidget(ori_title)
        pose_text_col.addWidget(self.orientation_label)

        self.heading_gauge = HeadingGauge()
        pose_row.addLayout(pose_text_col, 1)
        pose_row.addWidget(self.heading_gauge, 0, Qt.AlignVCenter)
        telemetry_grid.addWidget(pose_card, 0, 0)

        # Card (0, 1): GNSS / Coordenadas
        gnss_card = QFrame()
        gnss_card.setObjectName('metricCard')
        gnss_col = QVBoxLayout(gnss_card)
        gnss_col.setContentsMargins(12, 9, 12, 9)
        gnss_col.setSpacing(3)
        gps_title = QLabel('SINAL GPS')
        gps_title.setObjectName('metricLabel')
        self.gps_label = QLabel('WAITING')
        self.gps_label.setObjectName('metric')
        coord_title = QLabel('LATITUDE / LONGITUDE')
        coord_title.setObjectName('metricLabel')
        self.gps_coordinates_label = QLabel('--')
        self.gps_coordinates_label.setObjectName('metricCompact')

        gnss_col.addWidget(gps_title)
        gnss_col.addWidget(self.gps_label)
        gnss_col.addSpacing(2)
        gnss_col.addWidget(coord_title)
        gnss_col.addWidget(self.gps_coordinates_label)
        telemetry_grid.addWidget(gnss_card, 0, 1)

        # Card (1, 0): Velocidade + barra visual
        vel_card, self.velocity_label = self.create_metric(
            'VELOCIDADE', '--', compact=True
        )
        vel_sub = QLabel('ESCALA 0.00 – 0.80 m/s')
        vel_sub.setObjectName('hint')
        self.linear_bar = self.create_hud_bar(maximum=80)
        vel_card.layout().addStretch(1)
        vel_card.layout().addWidget(vel_sub)
        vel_card.layout().addWidget(self.linear_bar)
        telemetry_grid.addWidget(vel_card, 1, 0)

        # Card (1, 1): LiDAR + barra de proximidade de segurança
        lidar_card, self.lidar_label = self.create_metric(
            'OBSTÁCULO MAIS PRÓXIMO', '--'
        )
        lidar_sub = QLabel('CLEARANCE 0.0 – 5.0 m')
        lidar_sub.setObjectName('hint')
        self.lidar_bar = self.create_hud_bar(maximum=500)
        self.set_hud_state(self.lidar_bar, 'offline', prop='hudLevel')
        lidar_card.layout().addStretch(1)
        lidar_card.layout().addWidget(lidar_sub)
        lidar_card.layout().addWidget(self.lidar_bar)
        telemetry_grid.addWidget(lidar_card, 1, 1)

        # Card (2, 0..1): Distância à Dock + barra de aproximação
        dock_card = QFrame()
        dock_card.setObjectName('metricCard')
        dock_col = QVBoxLayout(dock_card)
        dock_col.setContentsMargins(12, 9, 12, 9)
        dock_col.setSpacing(5)
        dock_top = QHBoxLayout()
        dock_title = QLabel('DISTÂNCIA À DOCK')
        dock_title.setObjectName('metricLabel')
        self.distance_label = QLabel('--.-- m')
        self.distance_label.setObjectName('metric')
        dock_top.addWidget(dock_title)
        dock_top.addStretch()
        dock_top.addWidget(self.distance_label)
        self.dock_bar = self.create_hud_bar(maximum=500)
        self.set_hud_state(self.dock_bar, 'ok', prop='hudLevel')
        dock_col.addLayout(dock_top)
        dock_col.addWidget(self.dock_bar)
        telemetry_grid.addWidget(dock_card, 2, 0, 1, 2)

        telemetry_grid.setRowStretch(0, 1)
        telemetry_grid.setRowStretch(1, 1)
        telemetry_grid.setRowStretch(2, 0)
        telemetry_layout.addLayout(telemetry_grid, 1)

        bottom_stage.addWidget(telemetry_panel, 9)
        left_column.addLayout(bottom_stage, 5)

        content.addLayout(left_column, 13)

        # =================================================
        # RIGHT RAIL: MISSÃO, CONTROLE E EVENTOS
        # =================================================
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)

        right_widget = QWidget()
        right_layout = QVBoxLayout(right_widget)
        right_layout.setContentsMargins(4, 0, 6, 0)
        right_layout.setSpacing(10)

        # 1) NAVEGAÇÃO AUTÔNOMA
        navigation_panel = LiquidGlassPanel(variant='surface', radius=14)
        self.apply_glass_shadow(navigation_panel, blur=24, y_offset=5, alpha=110)

        navigation_layout = QVBoxLayout(navigation_panel)
        navigation_layout.setContentsMargins(14, 11, 14, 11)
        navigation_layout.setSpacing(7)

        self.nav_server_label = QLabel('NAV2: VERIFICANDO')
        self.nav_server_label.setObjectName('navServer')

        navigation_layout.addLayout(
            self.create_panel_header(
                'navigate',
                'NAVEGAÇÃO AUTÔNOMA',
                icon_color='#38BDF8',
                trailing=self.nav_server_label,
            )
        )

        dest_label = QLabel('Destino da navegação')
        dest_label.setObjectName('fieldLabel')
        navigation_layout.addWidget(dest_label)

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
        xy_layout.setSpacing(8)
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
        self.field_map.rejected.connect(self.on_map_rejected)
        self.row_entry.currentIndexChanged.connect(self.refresh_map_target)
        self.goal_x.valueChanged.connect(self.refresh_map_target)
        self.goal_y.valueChanged.connect(self.refresh_map_target)
        self.refresh_map_target()

        if self.ros_node.speed_tests:
            self.auto_speed_label = QLabel()
            self.auto_speed_label.setObjectName('monoValue')
            self.auto_speed_slider = QSlider(Qt.Horizontal)
            self.auto_speed_slider.setRange(5, 80)
            self.auto_speed_slider.setValue(round(self.ros_node.auto_limit * 100))
            self.auto_speed_slider.valueChanged.connect(self.update_auto_limit)
            navigation_layout.addWidget(self.auto_speed_label)
            navigation_layout.addWidget(self.auto_speed_slider)
            self.auto_speed_label.setText(f'Limite linear AUTO (simulação): {self.ros_node.auto_limit:.2f} m/s')

        nav_actions = QHBoxLayout()
        nav_actions.setSpacing(8)

        self.navigate_button = QPushButton('IR ATÉ O DESTINO')
        self.navigate_button.setObjectName('primaryAction')
        self.navigate_button.setIcon(make_svg_icon('navigate', color='#E0F2FE', size=14))
        self.navigate_button.setIconSize(QSize(14, 14))
        self.navigate_button.clicked.connect(self.send_navigation_goal)

        self.cancel_navigation_button = QPushButton('CANCELAR')
        self.cancel_navigation_button.setObjectName('secondaryAction')
        self.cancel_navigation_button.setIcon(make_svg_icon('cancel', color='#E2E8F0', size=14))
        self.cancel_navigation_button.setIconSize(QSize(14, 14))
        self.cancel_navigation_button.clicked.connect(self.cancel_navigation)

        nav_actions.addWidget(self.navigate_button, 3)
        nav_actions.addWidget(self.cancel_navigation_button, 2)
        navigation_layout.addLayout(nav_actions)

        mission_box = QFrame()
        mission_box.setObjectName('recessedBox')
        mission_layout = QVBoxLayout(mission_box)
        mission_layout.setContentsMargins(11, 9, 11, 9)
        mission_layout.setSpacing(3)
        mission_title = QLabel('ESTADO DA MISSÃO')
        mission_title.setObjectName('metricLabel')
        self.nav_status_label = QLabel('AGUARDANDO')
        self.nav_status_label.setObjectName('navStatus')
        self.nav_feedback_label = QLabel('')
        self.nav_feedback_label.setObjectName('navFeedback')
        self.nav_feedback_label.setWordWrap(True)
        mission_layout.addWidget(mission_title)
        mission_layout.addWidget(self.nav_status_label)
        mission_layout.addWidget(self.nav_feedback_label)
        navigation_layout.addWidget(mission_box)

        right_layout.addWidget(navigation_panel)

        # 2) CONTROLE DE DOCKING E CONDUÇÃO MANUAL
        control_panel = LiquidGlassPanel(variant='surface', radius=14)
        self.apply_glass_shadow(control_panel, blur=24, y_offset=5, alpha=110)

        control_layout = QVBoxLayout(control_panel)
        control_layout.setContentsMargins(14, 10, 14, 10)
        control_layout.setSpacing(7)

        control_layout.addLayout(
            self.create_panel_header(
                'dock',
                'ACOPLAMENTO & CONDUÇÃO',
                icon_color='#2DD4BF',
            )
        )

        self.dock_button = QPushButton('DOCK')
        self.dock_button.setObjectName('dockAction')
        self.dock_button.setIcon(make_svg_icon('dock', color='#CCFBF1', size=15))
        self.dock_button.setIconSize(QSize(15, 15))
        self.dock_button.clicked.connect(self.start_docking)
        control_layout.addWidget(self.dock_button)

        speed_box = QFrame()
        speed_box.setObjectName('recessedBox')
        speed_layout = QVBoxLayout(speed_box)
        speed_layout.setContentsMargins(10, 7, 10, 8)
        speed_layout.setSpacing(5)

        linear_header = QHBoxLayout()
        linear_title = QLabel('Velocidade linear')
        linear_title.setObjectName('fieldLabel')
        self.linear_value_label = QLabel('0.20 m/s')
        self.linear_value_label.setObjectName('monoValue')
        linear_header.addWidget(linear_title)
        linear_header.addStretch()
        linear_header.addWidget(self.linear_value_label)
        speed_layout.addLayout(linear_header)

        self.linear_slider = QSlider(Qt.Horizontal)
        self.linear_slider.setRange(5, 50)
        self.linear_slider.setValue(20)
        self.linear_slider.valueChanged.connect(self.update_linear_speed)
        speed_layout.addWidget(self.linear_slider)

        angular_header = QHBoxLayout()
        angular_title = QLabel('Velocidade angular')
        angular_title.setObjectName('fieldLabel')
        self.angular_value_label = QLabel('0.60 rad/s')
        self.angular_value_label.setObjectName('monoValue')
        angular_header.addWidget(angular_title)
        angular_header.addStretch()
        angular_header.addWidget(self.angular_value_label)
        speed_layout.addLayout(angular_header)

        self.angular_slider = QSlider(Qt.Horizontal)
        self.angular_slider.setRange(10, 120)
        self.angular_slider.setValue(60)
        self.angular_slider.valueChanged.connect(self.update_angular_speed)
        speed_layout.addWidget(self.angular_slider)

        control_layout.addWidget(speed_box)

        pad_box = QFrame()
        pad_box.setObjectName('recessedBox')
        pad_layout = QVBoxLayout(pad_box)
        pad_layout.setContentsMargins(10, 7, 10, 9)
        pad_layout.setSpacing(6)

        pad_header = QHBoxLayout()
        pad_title = QLabel('CONDUÇÃO MANUAL')
        pad_title.setObjectName('metricLabel')
        manual_hint = QLabel('WASD / SETAS / ANALÓGICO · ESPAÇO = PARAR')
        manual_hint.setObjectName('hint')
        pad_header.addWidget(pad_title)
        pad_header.addStretch()
        pad_header.addWidget(manual_hint)
        pad_layout.addLayout(pad_header)

        gamepad_card = QFrame()
        gamepad_card.setStyleSheet('QFrame { background: #202831; border-radius: 5px; }')
        gamepad_card.setFixedWidth(150)
        card_layout = QVBoxLayout(gamepad_card)
        card_layout.setContentsMargins(8, 5, 8, 5)
        card_layout.setSpacing(1)
        self.gamepad_status = QLabel()
        self.gamepad_status.setStyleSheet('font-size: 10px; font-weight: bold; color: white;')
        self.gamepad_inputs = QLabel()
        self.gamepad_inputs.setStyleSheet('font-size: 10px; color: #40dc88; background: #192128;')
        self.gamepad_icon = QLabel()
        self.gamepad_icon.setAlignment(Qt.AlignCenter)
        card_layout.addWidget(self.gamepad_status)
        card_layout.addWidget(self.gamepad_inputs)
        card_layout.addWidget(self.gamepad_icon)
        switch_row = QHBoxLayout()
        self.gamepad_switch = QSlider(Qt.Horizontal)
        self.gamepad_switch.setRange(0, 1)
        self.gamepad_switch.setFixedWidth(38)
        self.gamepad_switch.setAccessibleName('Ativar controle no robô')
        self.gamepad_switch.setFocusPolicy(Qt.NoFocus)
        self.gamepad_permission = QLabel('Off')
        switch_row.addWidget(self.gamepad_switch)
        switch_row.addStretch()
        switch_row.addWidget(self.gamepad_permission)
        card_layout.addLayout(switch_row)
        self.gamepad_state = None
        self.refresh_gamepad_status()
        self.gamepad_switch.valueChanged.connect(self.toggle_gamepad)

        direction_grid = QGridLayout()
        direction_grid.setSpacing(6)
        self.direction_buttons = {}

        self.create_direction_button('▲', 'forward', direction_grid, 0, 1)
        self.create_direction_button('◀', 'left', direction_grid, 1, 0)
        self.create_direction_button('■', 'stop', direction_grid, 1, 1)
        self.create_direction_button('▶', 'right', direction_grid, 1, 2)
        self.create_direction_button('▼', 'backward', direction_grid, 2, 1)

        pad_center = QHBoxLayout()
        pad_center.addStretch()
        pad_center.addWidget(gamepad_card)
        pad_center.addSpacing(12)
        pad_center.addLayout(direction_grid)
        pad_center.addStretch()
        pad_layout.addLayout(pad_center)

        control_layout.addWidget(pad_box)
        right_layout.addWidget(control_panel)

        # 3) LOGS E EVENTOS
        log_panel = LiquidGlassPanel(variant='surface', radius=14)
        self.apply_glass_shadow(log_panel, blur=24, y_offset=5, alpha=110)

        log_layout = QVBoxLayout(log_panel)
        log_layout.setContentsMargins(14, 11, 14, 11)
        log_layout.setSpacing(7)

        log_layout.addLayout(
            self.create_panel_header(
                'terminal',
                'LOGS & EVENTOS DO SISTEMA',
                icon_color='#94A3B8',
            )
        )

        self.event_log = QTextEdit()
        self.event_log.setObjectName('eventLog')
        self.event_log.setReadOnly(True)
        self.event_log.setMinimumHeight(68)
        log_layout.addWidget(self.event_log, 1)

        right_layout.addWidget(log_panel, 1)

        scroll.setWidget(right_widget)
        content.addWidget(scroll, 6)

        main_layout.addLayout(content, 1)

        # =================================================
        # FOOTER / STATUS BAR
        # =================================================
        footer_panel = LiquidGlassPanel(variant='footer', radius=10)
        self.apply_glass_shadow(footer_panel, blur=16, y_offset=2, alpha=80)

        footer_layout = QHBoxLayout(footer_panel)
        footer_layout.setContentsMargins(16, 7, 16, 7)

        self.camera_status = QLabel('CAMERA: DISCONNECTED')
        self.ros_status = QLabel('ROS 2: CONNECTED')
        self.robot_status = QLabel('ROBOT: IDLE')
        self.source_status = QLabel('SOURCE: NONE')

        for label in (
            self.camera_status,
            self.robot_status,
            self.source_status,
            self.ros_status
        ):
            label.setObjectName('footer')

        self.set_hud_state(self.camera_status, 'disconnected')
        self.set_hud_state(self.ros_status, 'connected')

        footer_layout.addWidget(self.camera_status)
        footer_layout.addStretch()
        footer_layout.addWidget(self.robot_status)
        footer_layout.addStretch()
        footer_layout.addWidget(self.source_status)
        footer_layout.addStretch()
        footer_layout.addWidget(self.ros_status)

        main_layout.addWidget(footer_panel)

        self.append_event_log('INFO', 'Console ATLAS ZERO inicializado (modo MANUAL).')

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

        icon_map = {
            'forward': ('arrow_up', '#E2E8F0'),
            'backward': ('arrow_down', '#E2E8F0'),
            'left': ('arrow_left', '#E2E8F0'),
            'right': ('arrow_right', '#E2E8F0'),
            'stop': ('stop_square', '#FCA5A5'),
        }

        button = QPushButton('')
        button.setObjectName('directionStop' if direction == 'stop' else 'direction')
        button.setFixedSize(58, 38)
        icon_name, icon_color = icon_map[direction]
        button.setIcon(make_svg_icon(icon_name, color=icon_color, size=18))
        button.setIconSize(QSize(18, 18))
        button.setToolTip(direction.upper())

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
        self.gamepad.armed = False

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
        self.gamepad.armed = False

        self.ros_node.stop_manual()
        self.ros_node.set_mode('MANUAL')

    def start_docking(self):

        if self.ros_node.current_mode != 'AUTO':
            return

        self.ros_node.cancel_navigation()

        self.pressed_keys.clear()
        self.gamepad.armed = False

        self.ros_node.stop_manual()

        self.ros_node.set_auto_source('DOCKING')

        self.ros_node.set_docking(False)
        self.ros_node.set_docking(True)

    def stop_robot(self):

        self.pressed_keys.clear()
        self.gamepad.armed = False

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
            self.append_event_log('WARN', 'Seleção de mapa ignorada: navegação ativa.')
            return
        self.row_entry.setCurrentIndex(self.row_entry.count()-1)
        self.goal_x.setValue(x)
        self.goal_y.setValue(y)
        self.map_hint.setText(f'Destino marcado em ({x:.2f}, {y:.2f}) m. Envie pelo painel de navegação.')
        self.append_event_log('INFO', f'Destino definido no mapa: ({x:.2f}, {y:.2f}) m.')

    def on_map_rejected(self, reason):
        self.map_hint.setText(reason)
        self.append_event_log('WARN', reason)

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

    def gamepad_connection(self):
        device = self.gamepad.selected
        return (device, getattr(device, 'generation', 0)) if device else None

    def dashboard_focus_changed(self, state):
        active = state == Qt.ApplicationActive
        if active == self.dashboard_active:
            return
        self.dashboard_active = active
        if not active:
            self.pressed_keys.clear()
            if self.gamepad_switch.value():
                self.resume_device = self.gamepad_connection()
                self.resume_deadline = time.monotonic() + 30
            self.gamepad_switch.setValue(0)
        self.update_manual_control()
        if active and self.resume_device is not None:
            self.resume_device = None
            self.gamepad_switch.setValue(1)

    def refresh_gamepad_status(self):
        device = self.gamepad.selected
        if device is None:
            self.gamepad_switch.blockSignals(True)
            self.gamepad_switch.setValue(0)
            self.gamepad_switch.blockSignals(False)
        enabled = bool(self.gamepad_switch.value())
        buttons = set(device.buttons) if device and enabled else set()
        axes = device.axes if device and enabled else {}
        for slot, negative, positive in ((6, 'LEFT', 'RIGHT'), (7, 'UP', 'DOWN')):
            value = axes.get(slot, 0)
            if value:
                buttons.add(positive if value > 0 else negative)
        for slot, label in ((4, 'LT'), (5, 'RT')):
            if axes.get(slot, 0):
                buttons.add(label)
        sticks = tuple(round(axes.get(i, 0) * 5) for i in range(4))
        state = (device, enabled, frozenset(buttons), sticks, self.dashboard_active)
        if self.gamepad_state == state:
            return
        self.gamepad_state = state
        self.gamepad_switch.setEnabled(bool(device) and self.dashboard_active)
        name = device.name.upper() if device else 'NO GAMEPAD'
        self.gamepad_status.setTextFormat(Qt.PlainText)
        self.gamepad_status.setText(self.gamepad_status.fontMetrics().elidedText(name, Qt.ElideRight, 133))
        self.gamepad_status.setToolTip(name if device else 'Conecte o controle e mova um analógico ou pressione um botão.')
        self.gamepad_permission.setText('On' if enabled else 'Off')
        self.gamepad_permission.setStyleSheet('color: #40dc88' if enabled else 'color: #9ca5ae')
        labels = buttons.copy()
        if any(sticks[:2]):
            labels.add('LS')
        if any(sticks[2:]):
            labels.add('RS')
        self.gamepad_inputs.setText('  '.join(sorted(labels)) or ' ')
        body = '#ededed' if device else '#737a81'
        def ink(label):
            return '#27c76c' if label in buttons else '#4e5864'
        shapes = [f'<path fill="{body}" d="M23 10 Q31 6 40 12 L60 12 Q70 6 79 10 Q88 12 94 43 Q99 65 88 66 Q84 66 72 52 L28 52 Q16 66 12 66 Q1 65 6 43 Q12 12 23 10Z"/>']
        for label, x, y, radius in [('A',75,32,3), ('B',82,25,3), ('X',68,25,3), ('Y',75,18,3),
                                     ('BACK',46,30,2), ('START',54,30,2), ('HOME',50,18,2)]:
            shapes.append(f'<circle cx="{x}" cy="{y}" r="{radius}" fill="{ink(label)}"/>')
        for label, x, y, dx, dy in [('LS',26,25,*sticks[:2]), ('RS',62,41,*sticks[2:])]:
            color = '#27c76c' if dx or dy else ink(label)
            shapes.append(f'<circle cx="{x+dx}" cy="{y+dy}" r="6" fill="{color}"/>')
        for label, x, y in [('UP',37,36), ('DOWN',37,42), ('LEFT',34,39), ('RIGHT',40,39)]:
            shapes.append(f'<rect x="{x}" y="{y}" width="4" height="4" fill="{ink(label)}"/>')
        for label, x, y in [('LB',21,9), ('RB',68,9), ('LT',23,6), ('RT',66,6)]:
            shapes.append(f'<rect x="{x}" y="{y}" width="12" height="3" rx="1" fill="{ink(label)}"/>')
        svg = '<svg viewBox="0 0 100 70">' + ''.join(shapes) + '</svg>'
        pixmap = QPixmap(108, 76)
        pixmap.fill(Qt.transparent)
        painter = QPainter(pixmap)
        QSvgRenderer(QByteArray(svg.encode())).render(painter)
        painter.end()
        self.gamepad_icon.setPixmap(pixmap)

    def toggle_gamepad(self, enabled):
        self.gamepad.armed = False
        self.update_manual_control()

    def update_manual_control(self):

        manual = self.ros_node.current_mode == 'MANUAL'
        drive, turn = self.gamepad.sample(self.dashboard_active and manual and self.gamepad_switch.value()
                                       and not self.pressed_keys)
        if self.resume_device is not None and (time.monotonic() >= self.resume_deadline
                                               or self.gamepad_connection() != self.resume_device):
            self.resume_device = None
        self.refresh_gamepad_status()

        if not manual:
            return

        linear = drive * self.linear_speed
        angular = turn * self.angular_speed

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
        self.state_label.setText(state)
        self.set_hud_state(self.state_label, state)

        # Mode
        if mode == 'AUTO':
            self.mode_label.setText('MODO AUTO')
            self.set_hud_state(self.mode_label, 'auto')
            self.set_hud_state(self.auto_button, 'true', prop='hudActive')
            self.set_hud_state(self.manual_button, 'false', prop='hudActive')
        else:
            self.mode_label.setText('MODO MANUAL')
            self.set_hud_state(self.mode_label, 'manual')
            self.set_hud_state(self.auto_button, 'false', prop='hudActive')
            self.set_hud_state(self.manual_button, 'true', prop='hudActive')

        # GPS
        if self.fresh(node.last_gps_time):

            if node.gps_status >= 0:
                gps_text = 'FIX'
                gps_state = 'ok'
                self.header_gnss_chip.setText('● GNSS FIX')
                self.set_hud_state(self.header_gnss_chip, 'ok')
            else:
                gps_text = 'NO FIX'
                gps_state = 'danger'
                self.header_gnss_chip.setText('● GNSS NO FIX')
                self.set_hud_state(self.header_gnss_chip, 'danger')

            self.gps_label.setText(gps_text)
            self.set_hud_state(self.gps_label, gps_state)

            self.gps_coordinates_label.setText(
                f'{node.latitude:.6f}\n{node.longitude:.6f}'
            )

        else:

            self.gps_label.setText('OFFLINE')
            self.set_hud_state(self.gps_label, 'offline')
            self.gps_coordinates_label.setText('--')
            self.header_gnss_chip.setText('● GNSS')
            self.set_hud_state(self.header_gnss_chip, 'offline')

        # Map position
        if self.fresh(node.last_odom_time):

            yaw_deg = math.degrees(node.yaw)

            self.position_label.setText(
                f'X {node.position_x:.2f} / Y {node.position_y:.2f}'
            )

            self.orientation_label.setText(
                f'{yaw_deg:.1f}°'
            )
            self.heading_gauge.set_yaw_degrees(yaw_deg)

            self.velocity_label.setText(
                f'{node.linear_velocity:.2f} m/s\n'
                f'{node.angular_velocity:.2f} rad/s'
            )
            self.linear_bar.setValue(
                min(80, max(0, round(abs(node.linear_velocity) * 100)))
            )

        else:

            self.position_label.setText('-- / --')
            self.orientation_label.setText('--')
            self.heading_gauge.set_yaw_degrees(None)
            self.velocity_label.setText('--')
            self.linear_bar.setValue(0)

        # LiDAR
        if self.fresh(node.last_scan_time):

            if node.lidar_min_distance is not None:

                dist_m = node.lidar_min_distance
                self.lidar_label.setText(
                    f'{dist_m:.2f} m'
                )
                self.lidar_bar.setValue(
                    min(500, max(0, round(dist_m * 100)))
                )
                if dist_m < 0.70:
                    lidar_level = 'danger'
                elif dist_m < 1.50:
                    lidar_level = 'warn'
                else:
                    lidar_level = 'ok'
                self.set_hud_state(self.lidar_label, lidar_level)
                self.set_hud_state(self.lidar_bar, lidar_level, prop='hudLevel')

            else:

                self.lidar_label.setText('NO RETURNS')
                self.lidar_bar.setValue(500)
                self.set_hud_state(self.lidar_label, 'ok')
                self.set_hud_state(self.lidar_bar, 'ok', prop='hudLevel')

        else:

            self.lidar_label.setText('OFFLINE')
            self.lidar_bar.setValue(0)
            self.set_hud_state(self.lidar_label, 'offline')
            self.set_hud_state(self.lidar_bar, 'offline', prop='hudLevel')

        # Docking distance
        if (
            node.distance is not None
            and self.fresh(node.last_distance_time, 1.0)
        ):

            self.distance_label.setText(
                f'{node.distance:.2f} m'
            )
            closeness = max(0.0, min(5.0, 5.0 - node.distance))
            self.dock_bar.setValue(round(closeness * 100))

        else:

            self.distance_label.setText('--.-- m')
            self.dock_bar.setValue(0)

        # Camera
        cam_fresh = self.fresh(node.last_camera_time)
        if cam_fresh:

            self.camera_status.setText(
                'CAMERA: CONNECTED'
            )
            self.set_hud_state(self.camera_status, 'connected')
            self.header_cam_chip.setText('● CAM OK')
            self.set_hud_state(self.header_cam_chip, 'ok')

        else:

            self.camera_status.setText(
                'CAMERA: DISCONNECTED'
            )
            self.set_hud_state(self.camera_status, 'disconnected')
            self.header_cam_chip.setText('● CAM OFF')
            self.set_hud_state(self.header_cam_chip, 'danger')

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
            self.set_hud_state(self.nav_server_label, 'connected')
            self.header_nav_chip.setText('● NAV2 OK')
            self.set_hud_state(self.header_nav_chip, 'ok')

        else:

            self.nav_server_label.setText(
                'NAV2: DISCONNECTED'
            )
            self.set_hud_state(self.nav_server_label, 'disconnected')
            self.header_nav_chip.setText('● NAV2 WAIT')
            self.set_hud_state(self.header_nav_chip, 'warn')

        # Registro de transições reais no log
        self._record_transition('mode', mode, 'INFO', f'Modo de controle: {mode}.')
        self._record_transition(
            'state',
            state,
            'ERR' if state == 'LOST' else 'INFO',
            f'Estado de docking: {state}.',
        )
        nav_status = node.nav_status
        nav_level = (
            'ERR' if nav_status.startswith('ERRO') or 'REJEITADO' in nav_status or 'ABORTADA' in nav_status
            else 'WARN' if 'CANCEL' in nav_status or 'INDISPON' in nav_status
            else 'INFO'
        )
        self._record_transition('nav_status', nav_status, nav_level, f'Missão: {nav_status}.')
        self._record_transition(
            'cam_fresh',
            cam_fresh,
            'INFO' if cam_fresh else 'WARN',
            'Feed de câmera conectado.' if cam_fresh else 'Sinal de câmera indisponível.',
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
        self.set_hud_state(self.dock_button, 'true' if docking_active else 'false', prop='hudActive')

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
        self.gamepad.close()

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