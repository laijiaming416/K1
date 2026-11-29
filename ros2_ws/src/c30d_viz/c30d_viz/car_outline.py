"""发布车体线稿轮廓（Marker LINE_STRIP），供 RViz 显示。

轮廓从 config/car_outline.json 读取：1 条闭合折线，单位米，已按新车宽 25cm 缩放。
坐标系 base_link，高度 2cm，橙色，线宽 4mm。
"""

import json
import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
from rclpy.node import Node
from visualization_msgs.msg import Marker


class CarOutline(Node):

    def __init__(self):
        super().__init__('car_outline')
        path = os.path.join(get_package_share_directory('c30d_viz'),
                            'config', 'car_outline.json')
        with open(path, encoding='utf-8') as f:
            self.contours = json.load(f)

        self.declare_parameter('line_width', 0.004)
        self.declare_parameter('z', 0.02)
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('topic', 'car_outline')

        self.line_width = float(self.get_parameter('line_width').value)
        self.z = float(self.get_parameter('z').value)
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.pub = self.create_publisher(
            Marker, str(self.get_parameter('topic').value), 10)
        self.create_timer(1.0, self.publish)
        self.get_logger().info('车体线稿已加载：%d 条轮廓，frame=%s'
                               % (len(self.contours), self.frame_id))

    def publish(self):
        stamp = self.get_clock().now().to_msg()
        for i, contour in enumerate(self.contours):
            msg = Marker()
            msg.header.frame_id = self.frame_id
            msg.header.stamp = stamp
            msg.ns = 'car_outline'
            msg.id = i
            msg.type = Marker.LINE_STRIP
            msg.action = Marker.ADD
            msg.scale.x = self.line_width
            msg.color.r = 1.0
            msg.color.g = 0.55
            msg.color.b = 0.0
            msg.color.a = 1.0
            msg.pose.position.z = self.z
            msg.points = [Point(x=p[0], y=p[1], z=0.0)
                          for p in list(contour) + [contour[0]]]
            self.pub.publish(msg)


def main():
    rclpy.init()
    node = CarOutline()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
