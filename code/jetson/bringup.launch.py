from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    baud = LaunchConfiguration('lidar_baud')
    return LaunchDescription([
        DeclareLaunchArgument('lidar_baud', default_value='115200'),

        # Driver Arduino -> /odom + TF odom->base_link
        ExecuteProcess(
            cmd=['python3', '/ros2_ws/base_driver.py', '--ros-args',
                 '-p', 'port:=/dev/arduino',
                 '-p', 'swap_lr:=true',
                 '-p', 'cmd_timeout:=0.5',
                 '-p', 'wheel_radius:=0.0425',
                 '-p', 'wheel_base:=0.242'],      # hieu chinh bang yaw_meter (722 / -724 do cho 720)
            output='screen'),

        # RPLIDAR A1 -> /scan
        Node(package='sllidar_ros2', executable='sllidar_node', output='screen',
             parameters=[{'serial_port': '/dev/lidar',
                          'serial_baudrate': baud,
                          'frame_id': 'laser',
                          'angle_compensate': True}]),

        # TF base_link -> laser (lidar sau tam banh 46.8 mm, cao 184 mm)
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--x', '-0.0468', '--y', '0', '--z', '0.184', '--yaw', '0',
                        '--frame-id', 'base_link', '--child-frame-id', 'laser']),
    ])
