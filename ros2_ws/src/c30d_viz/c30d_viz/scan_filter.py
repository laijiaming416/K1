"""车体自过滤：以车心为圆心的圆柱盲区。

雷达装在车心前方 lidar_x_m 处，扫描点先平移回 base_link 原点，
再按半径判断：落在 mask_radius_m 以内的点视为车体自身回波，置为 inf。

订阅 /scan，发布 /scan_filtered，其余字段原样保留。
"""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class ScanFilter(Node):

    def __init__(self):
        super().__init__('scan_filter')

        self.declare_parameter('input_topic', 'scan')
        self.declare_parameter('output_topic', 'scan_filtered')
        self.declare_parameter('mask_radius_m', 0.20)
        self.declare_parameter('lidar_x_m', 0.025)
        self.declare_parameter('lidar_y_m', 0.0)
        self.declare_parameter('lidar_yaw_rad', 0.0)

        self.radius = float(self.get_parameter('mask_radius_m').value)
        self.lx = float(self.get_parameter('lidar_x_m').value)
        self.ly = float(self.get_parameter('lidar_y_m').value)
        yaw = float(self.get_parameter('lidar_yaw_rad').value)
        self.cos_r = math.cos(yaw)
        self.sin_r = math.sin(yaw)

        in_topic = str(self.get_parameter('input_topic').value)
        out_topic = str(self.get_parameter('output_topic').value)

        self.pub = self.create_publisher(LaserScan, out_topic, 10)
        self.create_subscription(LaserScan, in_topic, self.on_scan, 10)

        self.dropped = 0
        self.total = 0
        self.last_log = 0.0
        self.get_logger().info(
            '车体过滤：半径 %.2f m，雷达偏移 (%.3f, %.3f) → %s'
            % (self.radius, self.lx, self.ly, out_topic))

    def on_scan(self, msg):
        r2 = self.radius * self.radius
        dropped = 0

        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r):
                continue
            a = msg.angle_min + i * msg.angle_increment
            xl = r * math.cos(a)
            yl = r * math.sin(a)
            # 旋转 + 平移到 base_link 原点
            xb = xl * self.cos_r - yl * self.sin_r + self.lx
            yb = xl * self.sin_r + yl * self.cos_r + self.ly
            if xb * xb + yb * yb < r2:
                msg.ranges[i] = float('inf')
                dropped += 1

        self.pub.publish(msg)

        self.dropped += dropped
        self.total += 1
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_log >= 5.0:
            self.last_log = now
            avg = self.dropped / self.total if self.total else 0.0
            self.get_logger().info('每帧滤掉 %.1f 点（累计 %d 帧）'
                                   % (avg, self.total))
            self.dropped = 0
            self.total = 0


def main():
    rclpy.init()
    node = ScanFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()