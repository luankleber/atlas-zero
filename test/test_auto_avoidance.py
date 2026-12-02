import math
from pathlib import Path
import sys
import time
from unittest.mock import Mock

from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from motion_manager import MotionManager


def test_auto_stop_preserves_manual_override():
    manager = MotionManager.__new__(MotionManager)
    manager.mode = 'AUTO'
    manager.auto_source = 'NAVIGATION'
    manager.cmd_timeout = 0.5
    manager.auto_limit = 0.80
    manager.stop_zone = [-0.47, 0.57, -0.68, 0.68]
    manager.cmd_pub = Mock()
    now = time.monotonic()
    manager.nav_time = manager.manual_time = manager.docking_time = now
    manager.get_clock = Mock()
    manager.get_clock.return_value.now.return_value.nanoseconds = 100_000_000_000
    manager.fix_time = manager.position_time = 100.0
    command = Twist()
    command.linear.x = 0.2
    manager.manual_cmd = manager.nav_cmd = manager.docking_cmd = command
    scan = LaserScan()
    scan.header.stamp.sec = 100
    scan.header.frame_id = 'laser_frame'
    scan.range_min, scan.range_max = 0.4, 2.0
    scan.ranges = [math.inf] * 360

    def output_speed():
        manager.publish_command()
        return manager.cmd_pub.publish.call_args.args[0].linear.x

    manager.scan_callback(scan)
    assert output_speed() == 0.2
    manager.auto_limit = 0.1
    assert output_speed() == 0.1
    assert manager.nav_cmd.linear.x == 0.2
    manager.mode = 'MANUAL'
    assert output_speed() == 0.2
    manager.mode = 'AUTO'
    manager.auto_limit = 0.8
    manager.scan_clear_time = manager.fix_time = manager.position_time = 100.01
    assert output_speed() == 0.2
    manager.scan_clear_time = 101.0
    assert output_speed() == 0.0
    manager.scan_clear_time = 100.0
    manager.position_time = -math.inf
    assert output_speed() == 0.0
    manager.position_time = 100.0
    manager.fix_time = -math.inf
    assert output_speed() == 0.0
    manager.fix_time = 100.0
    manager.scan_clear_time = -math.inf
    assert output_speed() == 0.0
    scan.ranges[0] = 0.45
    manager.scan_callback(scan)
    assert output_speed() == 0.0
    manager.auto_source = 'DOCKING'
    assert output_speed() == 0.0
    manager.mode = 'MANUAL'
    assert output_speed() == 0.2
