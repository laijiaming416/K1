#!/usr/bin/env python3
"""C30D 底盘 ROS 2 节点：USART3 -> /odom /imu/data_raw /battery_state。

链路（460800 8N1，板上 CH9102F，主机侧通常是 /dev/ttyACM0）：
    收  ODOM   50 Hz  -> /odom + TF odom->base_link
    收  IMU   100 Hz  -> /imu/data_raw
    收  STATUS  2 Hz  -> /battery_state
    发  CMD_VEL 50 Hz <- /cmd_vel_final
    发  CMD_BUZZ      <- /buzz (std_msgs/UInt8，START 1 声 / STOP 2 声)

单位全部是 ROS 原生：m、m/s、rad、rad/s、m/s2。

IMU 姿态：
    下位机只积分 yaw（base_link 约定，逆时针为正），IMU 实体绕 Z 相对
    base_link 转了 -90 度，所以 imu_link 的姿态是 Rz(yaw - pi/2)。
    roll/pitch 名义值为 0，协方差给大数，避免下游当真。
"""

import glob
import math
import os
import termios
import time

import rclpy
from geometry_msgs.msg import Quaternion, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, Imu
from std_msgs.msg import Float32, UInt8
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from . import protocol

BAUD_TABLE = {460800: termios.B460800, 115200: termios.B115200}


class SerialPort:
    """最小串口封装：raw 8N1、非阻塞，零第三方依赖。"""

    def __init__(self, path, baud):
        if baud not in BAUD_TABLE:
            raise ValueError('unsupported baud %s' % baud)
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = termios.CLOCAL | termios.CREAD | termios.CS8
        attrs[3] = 0
        attrs[4] = BAUD_TABLE[baud]
        attrs[5] = BAUD_TABLE[baud]
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    def read(self, size=1024):
        try:
            return os.read(self.fd, size)
        except BlockingIOError:
            return b''
        except OSError:
            return b''

    def write(self, data):
        try:
            os.write(self.fd, data)
            return True
        except OSError:
            return False

    def close(self):
        try:
            os.close(self.fd)
        except OSError:
            pass


C30D_USB_IDS = ('1a86', '55d4')      # CH9102F on the C30D USART3 port


def usb_ids(path):
    """从 sysfs 读出该 tty 对应的 USB VID/PID，读不到返回 None。"""
    try:
        dev = os.path.realpath('/sys/class/tty/%s/device' % os.path.basename(path))
        parent = os.path.dirname(dev)
        with open(os.path.join(parent, 'idVendor')) as f:
            vid = f.read().strip().lower()
        with open(os.path.join(parent, 'idProduct')) as f:
            pid = f.read().strip().lower()
        return vid, pid
    except OSError:
        return None


def probe_port(path, baud, duration=0.25):
    """打开候选串口读一小段，确认里面有合法帧。"""
    try:
        port = SerialPort(path, baud)
    except OSError:
        return False
    parser = protocol.Parser()
    deadline = time.monotonic() + duration
    try:
        while time.monotonic() < deadline:
            data = port.read()
            if data:
                for frame_type, _ in parser.feed(data):
                    if frame_type in protocol.DECODERS:
                        return True
            time.sleep(0.005)
    finally:
        port.close()
    return False


def yaw_quaternion(yaw):
    return Quaternion(x=0.0, y=0.0,
                      z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


class C30DBase(Node):

    def __init__(self):
        super().__init__('c30d_base')

        self.declare_parameter('port', 'auto')
        self.declare_parameter('baud', 460800)
        self.declare_parameter('max_linear', 0.40)
        self.declare_parameter('max_angular', 0.80)
        self.declare_parameter('cmd_rate_hz', 50.0)
        self.declare_parameter('watchdog_ms', 250.0)
        self.declare_parameter('link_timeout_ms', 200.0)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('imu_frame', 'imu_link')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('imu_x', -0.08)
        self.declare_parameter('imu_y', -0.025)
        self.declare_parameter('imu_z', 0.10)
        self.declare_parameter('imu_roll', 0.0)
        self.declare_parameter('imu_pitch', 0.0)
        self.declare_parameter('imu_yaw', -1.5708)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel_final')
        self.declare_parameter('buzz_topic', '/buzz')

        self.port_name = str(self.get_parameter('port').value)
        self.baud = int(self.get_parameter('baud').value)
        self.max_linear = float(self.get_parameter('max_linear').value)
        self.max_angular = float(self.get_parameter('max_angular').value)
        cmd_rate = max(1.0, float(self.get_parameter('cmd_rate_hz').value))
        self.cmd_period = 1.0 / cmd_rate
        self.watchdog_s = max(0.05, float(self.get_parameter('watchdog_ms').value) / 1000.0)
        self.link_timeout = max(0.05, float(self.get_parameter('link_timeout_ms').value) / 1000.0)
        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.imu_frame = str(self.get_parameter('imu_frame').value)
        self.publish_tf = bool(self.get_parameter('publish_tf').value)

        self.port = None
        self.parser = protocol.Parser()
        self.last_open_try = 0.0
        self.last_rx = 0.0
        self.last_cmd_tx = 0.0
        self.last_diag = 0.0
        self.offline_logged = False

        self.cmd_vx = 0.0
        self.cmd_vy = 0.0
        self.cmd_wz = 0.0
        self.cmd_stamp = 0.0
        self.cmd_source_seen = False

        self.frames = {protocol.ODOM: 0, protocol.IMU: 0, protocol.STATUS: 0}
        self.imu_wanted = False
        self.odom_skip = False
        self.prof_ticks = 0
        self.prof_parse = 0.0
        self.prof_total = 0.0
        self.bad_before = 0
        self.offset_samples = []

        self.pub_odom = self.create_publisher(Odometry, 'odom', 20)
        self.pub_imu = self.create_publisher(Imu, 'imu/data_raw', 20)
        self.pub_batt = self.create_publisher(BatteryState, 'battery_state', 5)
        # 兼容旧网页面板（mecanum_nav/map_web_view 订阅 Float32 /battery_voltage）
        self.pub_batt_v = self.create_publisher(Float32, 'battery_voltage', 5)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None
        self.static_tf = StaticTransformBroadcaster(self)
        self.publish_static_imu_tf()

        self.create_subscription(Twist, str(self.get_parameter('cmd_vel_topic').value),
                                 self.on_cmd_vel, 10)
        self.create_subscription(UInt8, str(self.get_parameter('buzz_topic').value),
                                 self.on_buzz, 10)

        self.create_timer(0.02, self.on_timer)  # 50Hz：CMD_VEL 需要 50Hz，执行器开销减半
        self.get_logger().info('C30D 底盘节点启动：port=%s baud=%d' % (self.port_name, self.baud))

    # ---------- TF ----------

    def publish_static_imu_tf(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.base_frame
        t.child_frame_id = self.imu_frame
        t.transform.translation.x = float(self.get_parameter('imu_x').value)
        t.transform.translation.y = float(self.get_parameter('imu_y').value)
        t.transform.translation.z = float(self.get_parameter('imu_z').value)
        roll = float(self.get_parameter('imu_roll').value)
        pitch = float(self.get_parameter('imu_pitch').value)
        yaw = float(self.get_parameter('imu_yaw').value)
        cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
        cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
        cr, sr = math.cos(roll / 2), math.sin(roll / 2)
        t.transform.rotation.w = cr * cp * cy + sr * sp * sy
        t.transform.rotation.x = sr * cp * cy - cr * sp * sy
        t.transform.rotation.y = cr * sp * cy + sr * cp * sy
        t.transform.rotation.z = cr * cp * sy - sr * sp * cy
        self.static_tf.sendTransform(t)

    # ---------- 订阅 ----------

    def on_cmd_vel(self, msg):
        self.cmd_vx = max(-self.max_linear, min(self.max_linear, msg.linear.x))
        self.cmd_vy = max(-self.max_linear, min(self.max_linear, msg.linear.y))
        self.cmd_wz = max(-self.max_angular, min(self.max_angular, msg.angular.z))
        self.cmd_stamp = time.monotonic()
        self.cmd_source_seen = True

    def on_buzz(self, msg):
        times = int(msg.data)
        if 1 <= times <= 5 and self.port is not None:
            self.port.write(protocol.build_buzz(times))

    # ---------- 串口 ----------

    def try_open(self):
        now = time.monotonic()
        if now - self.last_open_try < 2.0:
            return
        self.last_open_try = now

        candidates = []
        if self.port_name != 'auto':
            candidates.append(self.port_name)
        else:
            # 先按 USB VID:PID 精确命中，避免去读别的串口（IMU、雷达）
            for path in sorted(glob.glob('/dev/ttyACM*')) + sorted(glob.glob('/dev/ttyUSB*')):
                if usb_ids(path) == C30D_USB_IDS:
                    candidates.append(path)
            if not candidates:
                candidates = sorted(glob.glob('/dev/ttyACM*'))

        for path in candidates:
            if probe_port(path, self.baud):
                try:
                    self.port = SerialPort(path, self.baud)
                except OSError as exc:
                    self.get_logger().warn('打开 %s 失败: %s' % (path, exc))
                    continue
                self.parser = protocol.Parser()
                self.last_rx = time.monotonic()
                self.offline_logged = False
                self.get_logger().info('已连接 %s @ %d' % (path, self.baud))
                return

        if not self.offline_logged:
            self.get_logger().warn('等待 C30D：没找到可用串口（会每秒重试）')
            self.offline_logged = True

    # ---------- 上行处理 ----------

    def handle_frame(self, frame_type, payload):
        now = self.get_clock().now().to_msg()
        now_s = time.monotonic()

        if frame_type == protocol.ODOM:
            d = protocol.decode_odom(payload)
            self.publish_odom(d, now)          # odom + TF 均为 50 Hz
            self.note_offset(d['tick'], now_s)
        elif frame_type == protocol.IMU:
            # 无人订阅时不发布：Python 侧每条消息约 2ms，100Hz 就吃掉 20% CPU
            if self.imu_wanted:
                d = protocol.decode_imu(payload)
                self.publish_imu(d, now)
        elif frame_type == protocol.STATUS:
            d = protocol.decode_status(payload)
            self.publish_battery(d, now)
        self.frames[frame_type] = self.frames.get(frame_type, 0) + 1

    def note_offset(self, tick_ms, host_s):
        self.offset_samples.append(host_s - tick_ms / 1000.0)
        if len(self.offset_samples) > 50:
            self.offset_samples.pop(0)

    def publish_odom(self, d, stamp):
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = d['x']
        msg.pose.pose.position.y = d['y']
        msg.pose.pose.orientation = yaw_quaternion(d['yaw'])
        msg.twist.twist.linear.x = d['vx']
        msg.twist.twist.linear.y = d['vy']
        msg.twist.twist.angular.z = d['wz']
        msg.pose.covariance[0] = 0.01
        msg.pose.covariance[7] = 0.01
        msg.pose.covariance[35] = 0.02
        msg.twist.covariance[0] = 0.01
        msg.twist.covariance[7] = 0.01
        msg.twist.covariance[35] = 0.02
        self.pub_odom.publish(msg)

        if self.tf_broadcaster is not None:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = d['x']
            t.transform.translation.y = d['y']
            t.transform.translation.z = 0.0
            t.transform.rotation = yaw_quaternion(d['yaw'])
            self.tf_broadcaster.sendTransform(t)

    def publish_imu(self, d, stamp):
        msg = Imu()
        msg.header.stamp = stamp
        msg.header.frame_id = self.imu_frame
        # IMU 绕 Z 相对 base_link 转 -90 度，姿态 = Rz(yaw - pi/2)
        msg.orientation = yaw_quaternion(d['yaw'] - math.pi / 2.0)
        msg.orientation_covariance[0] = 1e3
        msg.orientation_covariance[4] = 1e3
        msg.orientation_covariance[8] = 1e-3
        msg.angular_velocity.x = d['gx']
        msg.angular_velocity.y = d['gy']
        msg.angular_velocity.z = d['gz']
        msg.angular_velocity_covariance[0] = 1e-4
        msg.angular_velocity_covariance[4] = 1e-4
        msg.angular_velocity_covariance[8] = 1e-4
        msg.linear_acceleration.x = d['ax']
        msg.linear_acceleration.y = d['ay']
        msg.linear_acceleration.z = d['az']
        msg.linear_acceleration_covariance[0] = 1e-2
        msg.linear_acceleration_covariance[4] = 1e-2
        msg.linear_acceleration_covariance[8] = 1e-2
        self.pub_imu.publish(msg)

    def publish_battery(self, d, stamp):
        msg = BatteryState()
        msg.header.stamp = stamp
        msg.voltage = d['vbat']
        msg.present = True
        msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        self.pub_batt.publish(msg)
        self.pub_batt_v.publish(Float32(data=float(d['vbat'])))

    # ---------- 主循环 ----------

    def on_timer(self):
        _t0 = time.monotonic()
        self.prof_ticks += 1
        now = _t0

        if self.port is None:
            self.try_open()
        else:
            data = self.port.read()
            if data:
                self.last_rx = now
                bad_before = self.parser.bad
                _tp = time.monotonic()
                for frame_type, payload in self.parser.feed(data):
                    self.handle_frame(frame_type, payload)
                self.prof_parse += time.monotonic() - _tp
                if self.parser.bad != bad_before:
                    self.bad_before = self.parser.bad

        if now - self.last_cmd_tx >= self.cmd_period:
            self.last_cmd_tx = now
            self.send_command(now)

        self.prof_total += time.monotonic() - _t0

        if now - self.last_diag >= 1.0:
            self.last_diag = now
            self.log_diagnostics(now)

    def send_command(self, now):
        if self.port is None:
            return
        if self.cmd_source_seen and (now - self.cmd_stamp) <= self.watchdog_s:
            frame = protocol.build_cmd_vel(self.cmd_vx, self.cmd_vy, self.cmd_wz)
        else:
            frame = protocol.build_zero()
        if not self.port.write(frame):
            self.get_logger().warn('串口写失败，重连')
            self.port.close()
            self.port = None

    def log_diagnostics(self, now):
        if self.port is not None and (now - self.last_rx) > self.link_timeout:
            self.get_logger().warn('链路超时：%.0f ms 没收到帧' % ((now - self.last_rx) * 1000))
        if self.port is None:
            return
        offset = ''
        if self.offset_samples:
            s = sorted(self.offset_samples)
            offset = ' offset=%.3fs' % s[len(s) // 2]
        self.get_logger().info(
            'odom=%d imu=%d status=%d bad=%d%s | ticks=%d/s parse=%.0fms total=%.0fms'
            % (self.frames.get(protocol.ODOM, 0), self.frames.get(protocol.IMU, 0),
               self.frames.get(protocol.STATUS, 0), self.parser.bad, offset,
               self.prof_ticks, self.prof_parse * 1000.0, self.prof_total * 1000.0))
        self.imu_wanted = self.pub_imu.get_subscription_count() > 0
        self.prof_ticks = 0
        self.prof_parse = 0.0
        self.prof_total = 0.0

    def shutdown(self):
        if self.port is not None:
            self.port.write(protocol.build_zero())
            self.port.close()
            self.port = None


def main():
    rclpy.init()
    node = C30DBase()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()