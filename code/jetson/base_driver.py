"""
base_driver.py — node ROS2 tren Jetson noi chuyen voi Arduino Uno (/dev/arduino)
  /cmd_vel  -> RPM moi banh -> "V,<rpmL>,<rpmR>\n" gui xuong Uno (20 Hz, giu lenh, tu dung khi het cmd_timeout)
  Uno gui "E,<tickL>,<tickR>,..." 20 Hz -> tinh odometry -> /odom + TF odom->base_link
Ban tong hop cac sua doi da chay that (nhan >= 3 truong, loc nhay encoder, dt thuc,
swap_lr / invert, gui RPM, 2024 xung/vong).
"""
import math, serial, time, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


class BaseDriver(Node):
    def __init__(self):
        super().__init__('base_driver')
        self.port = self.declare_parameter('port', '/dev/arduino').value
        self.R = self.declare_parameter('wheel_radius', 0.0325).value      # ghi de trong launch: 0.0425
        self.L = self.declare_parameter('wheel_base', 0.18).value          # ghi de trong launch: 0.242
        self.TPR = self.declare_parameter('ticks_per_rev', 2024.0).value
        self.swap = self.declare_parameter('swap_lr', False).value         # kenh L cua Uno = banh phai
        self.inv = self.declare_parameter('invert', False).value
        prefix = self.declare_parameter('frame_prefix', '').value          # swarm: 'robot1/'
        self.odom_frame, self.base_frame = prefix + 'odom', prefix + 'base_link'

        self.ser = serial.Serial(self.port, 115200, timeout=0.01)
        time.sleep(2.0)                                                    # Uno tu reset khi mo cong
        self.x = self.y = self.th = 0.0
        self.lastL = self.lastR = None
        self.rx = b''

        self.create_subscription(Twist, 'cmd_vel', self.cmd_cb, 10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.tf = TransformBroadcaster(self)
        self.create_timer(0.01, self.read_serial)
        self.cmd, self.cmd_t = (0.0, 0.0), 0.0
        self.cmd_timeout = self.declare_parameter('cmd_timeout', 0.25).value  # launch: 0.5
        self.create_timer(0.05, self.send_cmd)
        self.get_logger().info('base_driver started on ' + self.port)

    # ---------- lenh xuong Uno ----------
    def cmd_cb(self, msg):
        v, w = msg.linear.x, msg.angular.z
        k = 60.0 / (2 * math.pi * self.R)   # m/s -> RPM
        l = (v - w * self.L / 2) * k
        r = (v + w * self.L / 2) * k
        if self.swap: l, r = r, l
        if self.inv: l, r = -l, -r
        self.cmd = (l, r)
        self.cmd_t = time.time()

    def send_cmd(self):
        if time.time() - self.cmd_t < self.cmd_timeout:
            l, r = self.cmd
        else:
            l, r = 0.0, 0.0
        self.ser.write('V,{:.1f},{:.1f}\n'.format(l, r).encode())

    # ---------- doc encoder tu Uno ----------
    def read_serial(self):
        self.rx += self.ser.read(self.ser.in_waiting or 1)
        while b'\n' in self.rx:
            line, self.rx = self.rx.split(b'\n', 1)
            p = line.decode(errors='ignore').strip().split(',')
            if len(p) >= 3 and p[0] == 'E':
                try:
                    a, b = int(p[1]), int(p[2])
                    if self.swap: a, b = b, a
                    if self.inv: a, b = -a, -b
                    self.update_odom(a, b)
                except ValueError:
                    pass

    def update_odom(self, tl, tr):
        if self.lastL is None:
            self.lastL, self.lastR = tl, tr
            return
        # loc dong loi truyen (nhay qua lon trong 1 chu ky 50 ms)
        if abs(tl - self.lastL) > 400 or abs(tr - self.lastR) > 400:
            self.bad = getattr(self, 'bad', 0) + 1
            if self.bad > 5:
                self.lastL, self.lastR, self.bad = tl, tr, 0
            return
        self.bad = 0
        m = 2 * math.pi * self.R / self.TPR
        dl, dr = (tl - self.lastL) * m, (tr - self.lastR) * m
        self.lastL, self.lastR = tl, tr
        ds, dth = (dl + dr) / 2, (dr - dl) / self.L
        self.x += ds * math.cos(self.th + dth / 2)
        self.y += ds * math.sin(self.th + dth / 2)
        self.th += dth
        now = self.get_clock().now().to_msg()
        qz, qw = math.sin(self.th / 2), math.cos(self.th / 2)

        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id, t.child_frame_id = self.odom_frame, self.base_frame
        t.transform.translation.x, t.transform.translation.y = self.x, self.y
        t.transform.rotation.z, t.transform.rotation.w = qz, qw
        self.tf.sendTransform(t)

        o = Odometry()
        o.header = t.header
        o.child_frame_id = self.base_frame
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = qz, qw
        tnow = time.time(); dt = max(tnow - getattr(self, 'tprev', tnow - 0.05), 1e-3); self.tprev = tnow
        o.twist.twist.linear.x, o.twist.twist.angular.z = ds / dt, dth / dt
        self.odom_pub.publish(o)


def main():
    rclpy.init()
    rclpy.spin(BaseDriver())


if __name__ == '__main__':
    main()
