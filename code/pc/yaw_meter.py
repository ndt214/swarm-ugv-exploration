# Do tong goc quay cua /odom (de hieu chinh wheel_base). Chay: python3 /maps/yaw_meter.py
import math, rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

class YawMeter(Node):
    def __init__(self):
        super().__init__('yaw_meter')
        self.prev, self.total = None, 0.0
        self.create_subscription(Odometry, '/odom', self.cb, 10)

    def cb(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        if self.prev is not None:
            self.total += (yaw - self.prev + math.pi) % (2*math.pi) - math.pi
        self.prev = yaw
        print('\rGoc odom tich luy: %8.1f do' % math.degrees(self.total), end='', flush=True)

rclpy.init()
rclpy.spin(YawMeter())
