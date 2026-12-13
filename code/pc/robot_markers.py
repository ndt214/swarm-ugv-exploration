#!/usr/bin/env python3
"""
robot_markers.py — ve HINH DANG THAT cua tung robot len RViz (MarkerArray /robot_markers):
  khung xe (hop), 2 banh xe (tru) dung duong kinh / khoang cach banh da hieu chinh, lidar (tru), mui ten huong.
Marker gan vao frame <robot>/base_link (tam truc banh) -> di chuyen theo robot.

Chay (PC, trong container; swarm_pc.launch.py tu goi):
  python3 /maps/robot_markers.py --ros-args -p robots:="['robot1','robot2']"
Kich thuoc (m) doi bang tham so neu do lai: chassis_l, chassis_w, chassis_h, chassis_x (tam khung so voi truc banh, + = phia truoc)
"""
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from builtin_interfaces.msg import Time

# thong so da hieu chinh (giong bringup_multi.launch.py)
WHEEL = {'robot1': dict(R=0.0425, L=0.242), 'robot2': dict(R=0.0418, L=0.2369)}
COLOR = {'robot1': (1.0, 0.25, 0.25), 'robot2': (0.25, 0.85, 0.25)}
LIDAR = dict(x=-0.0468, z=0.184, r=0.035, h=0.04)


class RobotMarkers(Node):
    def __init__(self):
        super().__init__('robot_markers')
        self.declare_parameter('robots', ['robot1', 'robot2'])
        self.declare_parameter('chassis_l', 0.227)
        self.declare_parameter('chassis_w', 0.180)
        self.declare_parameter('chassis_h', 0.10)
        self.declare_parameter('chassis_x', 0.0)
        self.declare_parameter('wheel_w', 0.026)
        self.robots = list(self.get_parameter('robots').value)
        g = lambda n: float(self.get_parameter(n).value)
        self.cl, self.cw, self.ch, self.cx, self.ww = (g('chassis_l'), g('chassis_w'), g('chassis_h'),
                                                       g('chassis_x'), g('wheel_w'))
        self.pub = self.create_publisher(MarkerArray, '/robot_markers', 10)
        self.create_timer(0.2, self.publish)
        self.get_logger().info(f'Ve robot {self.robots} -> /robot_markers')

    def mk(self, r, mid, mtype, xyz, scale, rgba, q=(0.0, 0.0, 0.0, 1.0)):
        m = Marker()
        m.header.frame_id = f'{r}/base_link'
        m.header.stamp = Time()                # 0 = dung TF moi nhat
        m.ns, m.id, m.type, m.action = r, mid, mtype, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = xyz
        m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = q
        m.scale.x, m.scale.y, m.scale.z = scale
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        m.frame_locked = True
        return m

    def publish(self):
        arr = MarkerArray()
        s = 0.70710678
        for r in self.robots:
            w = WHEEL.get(r, WHEEL['robot2'])
            cr, cg, cb = COLOR.get(r, (0.3, 0.6, 1.0))
            zc = w['R'] + 0.01 + self.ch / 2 - 0.03
            arr.markers += [
                # khung xe
                self.mk(r, 0, Marker.CUBE, (self.cx, 0.0, zc), (self.cl, self.cw, self.ch), (cr, cg, cb, 0.55)),
                # 2 banh: tru nam ngang (truc theo y) -> xoay 90 do quanh x
                self.mk(r, 1, Marker.CYLINDER, (0.0, w['L'] / 2, w['R']), (2 * w['R'], 2 * w['R'], self.ww),
                        (0.1, 0.1, 0.1, 0.95), (s, 0.0, 0.0, s)),
                self.mk(r, 2, Marker.CYLINDER, (0.0, -w['L'] / 2, w['R']), (2 * w['R'], 2 * w['R'], self.ww),
                        (0.1, 0.1, 0.1, 0.95), (s, 0.0, 0.0, s)),
                # lidar
                self.mk(r, 3, Marker.CYLINDER, (LIDAR['x'], 0.0, LIDAR['z']), (2 * LIDAR['r'], 2 * LIDAR['r'], LIDAR['h']),
                        (0.15, 0.15, 0.6, 0.9)),
                # mui ten huong di (truc x cua base_link)
                self.mk(r, 4, Marker.ARROW, (0.0, 0.0, zc + self.ch / 2 + 0.01), (0.2, 0.025, 0.025), (1.0, 1.0, 0.2, 1.0)),
            ]
            t = self.mk(r, 5, Marker.TEXT_VIEW_FACING, (0.0, 0.0, 0.32), (0.0, 0.0, 0.08), (1.0, 1.0, 1.0, 1.0))
            t.text = r
            arr.markers.append(t)
        self.pub.publish(arr)


def main():
    rclpy.init()
    rclpy.spin(RobotMarkers())


if __name__ == '__main__':
    main()
