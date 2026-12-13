#!/usr/bin/env python3
"""
Test đi thẳng & tinh chỉnh PID cho firmware robot_ros_base (bản có bù vị trí).

Chạy TRONG container Jetson, khi KHÔNG chạy start_robot.sh (để cổng /dev/arduino trống):
    python3 /ros2_ws/test_straight.py                    # dùng thông số đang có trên Uno
    python3 /ros2_ws/test_straight.py --kpos 0           # tắt bù vị trí (giống bản cũ)
    python3 /ros2_ws/test_straight.py --kpos 0.8 --rpm 50
    python3 /ros2_ws/test_straight.py --kp 2 --ki 12 --kpos 0.4

Thông số đổi bằng lệnh này chỉ có hiệu lực tới khi Uno khởi động lại.
Chọn được bộ số tốt thì ghi vào firmware (Kp, Ki, Kpos) rồi nạp lại.
"""
import argparse
import math
import statistics as st
import time

import serial

ap = argparse.ArgumentParser()
ap.add_argument('--rpm', type=float, default=30.0, help='RPM mục tiêu cho cả 2 bánh')
ap.add_argument('--time', type=float, default=6.0, help='thời gian chạy (s)')
ap.add_argument('--kp', type=float)
ap.add_argument('--ki', type=float)
ap.add_argument('--kd', type=float, default=0.0)
ap.add_argument('--kpos', type=float)
ap.add_argument('--port', default='/dev/arduino')
ap.add_argument('--wheel_radius', type=float, default=0.0425)
ap.add_argument('--wheel_base', type=float, default=0.227)
ap.add_argument('--cpr', type=float, default=2024.0)
a = ap.parse_args()

s = serial.Serial(a.port, 115200, timeout=0.02)
time.sleep(2.0)
s.reset_input_buffer()
buf = ''


def send(cmd):
    s.write((cmd + '\n').encode())


def read_lines():
    global buf
    buf += s.read(s.in_waiting or 1).decode(errors='ignore')
    *lines, buf = buf.split('\n')
    return [ln.strip() for ln in lines if ln.strip()]


def parse_e(ln):
    f = ln.split(',')
    if len(f) < 7 or f[0] != 'E':
        return None
    try:
        return [float(x) for x in f[1:]]
    except ValueError:
        return None


def drain(sec):
    """Đọc trong `sec` giây, in thông báo '#', trả về dòng E cuối cùng."""
    last = None
    t = time.time()
    while time.time() - t < sec:
        for ln in read_lines():
            if ln.startswith('#'):
                print('   Uno:', ln)
            elif ln.startswith('E,'):
                last = parse_e(ln) or last
    return last


# ---- Gửi thông số (nếu có) và reset encoder ----
if a.kp is not None or a.ki is not None:
    if a.kp is None or a.ki is None:
        ap.error('cần đủ cả --kp và --ki')
    send('P,{},{},{}'.format(a.kp, a.ki, a.kd))
if a.kpos is not None:
    send('K,{}'.format(a.kpos))
send('R')
drain(0.5)

# ---- Chạy thẳng ----
print('Chay thang {} RPM trong {} s ...'.format(a.rpm, a.time))
rows = []
t0 = time.time()
last_cmd = 0.0
while time.time() - t0 < a.time:
    if time.time() - last_cmd > 0.1:
        send('V,{0},{0}'.format(a.rpm))
        last_cmd = time.time()
    for ln in read_lines():
        if ln.startswith('#'):
            print('   Uno:', ln)
        elif ln.startswith('E,'):
            e = parse_e(ln)
            if e:
                rows.append([time.time() - t0] + e)

# ---- Dừng, chờ xe đứng hẳn rồi lấy số xung cuối ----
send('S')
final = drain(1.2)
s.close()

if not rows or final is None:
    print('Khong nhan duoc du lieu E tu Uno. Kiem tra start_robot.sh da tat chua.')
    raise SystemExit(1)

# Kênh L của Uno = bánh PHẢI thực tế, kênh R = bánh TRÁI thực tế
cL, cR = final[0], final[1]
m = 2 * math.pi * a.wheel_radius / a.cpr
right, left = cL * m, cR * m
dist = (left + right) / 2
heading = math.degrees((right - left) / a.wheel_base)
lateral = dist * math.sin(math.radians(heading) / 2)

steady = [r for r in rows if r[0] > 1.5]
if len(steady) < 5:
    steady = rows


def col(i):
    return [r[i] for r in steady]


rpm_right, rpm_left = col(3), col(4)
pwm_right, pwm_left = col(5), col(6)
has_pos = len(steady[0]) >= 9

print()
print('================ KET QUA ================')
print('Quang duong (encoder) : {:.3f} m   (trai {:.3f} | phai {:.3f})'.format(dist, left, right))
print('Goc lech              : {:+.2f} do  (duong = re TRAI, am = re PHAI)'.format(heading))
print('Lech ngang uoc tinh   : {:+.1f} cm (duong = sang TRAI)'.format(lateral * 100))
print()
print('Giai doan on dinh (sau 1.5 s):')
print('  RPM  trai {:6.2f} +- {:4.2f} | phai {:6.2f} +- {:4.2f}  (muc tieu {})'.format(
    st.mean(rpm_left), st.pstdev(rpm_left), st.mean(rpm_right), st.pstdev(rpm_right), a.rpm))
print('  PWM  trai {:6.1f} (max {:3.0f})  | phai {:6.1f} (max {:3.0f})'.format(
    st.mean(pwm_left), max(abs(x) for x in pwm_left),
    st.mean(pwm_right), max(abs(x) for x in pwm_right)))
if has_pos:
    pe_right, pe_left = col(7), col(8)
    print('  posErr trai max {:4.0f} | phai max {:4.0f} xung'.format(
        max(abs(x) for x in pe_left), max(abs(x) for x in pe_right)))
print()
if max(max(abs(x) for x in pwm_left), max(abs(x) for x in pwm_right)) >= 250:
    print('CANH BAO: PWM cham 255 -> motor het suc, giam --rpm hoac kiem tra pin.')
if abs(heading) < 1.0:
    print('=> Di thang tot (lech < 1 do).')
elif abs(heading) < 3.0:
    print('=> Tam on (lech 1-3 do). Thu tang --kpos.')
else:
    print('=> Lech nhieu (> 3 do). Thu tang --kpos, hoac kiem tra co khi / banh tu lua.')
