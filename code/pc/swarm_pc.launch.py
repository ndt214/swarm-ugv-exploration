# swarm_pc.launch.py — TOAN BO phan PC cho swarm tu kham pha (chay trong container PC)
#
#   2 robot:  ros2 launch /maps/swarm_pc.launch.py r2_x:=0.0 r2_y:=1.20 r2_yaw:=0.0
#   1 robot:  ros2 launch /maps/swarm_pc.launch.py robots:=robot1          (doi chung, cung cau hinh)
#             ros2 launch /maps/swarm_pc.launch.py robots:=robot2 r2_x:=.. r2_y:=.. r2_yaw:=..
#
# Khoi dong (cho moi robot trong 'robots'):
#   - slam_toolbox (namespace /robotN) -> /robotN/map, TF robotN/map -> robotN/odom
#   - merge_maps.py -> /map chung (frame map) + TF map -> robotN/map
#     (robot1 = goc (0,0,0), robot2 = (r2_x, r2_y, r2_yaw); ICP tu chinh khi co >= 2 robot)
#   - Nav2 (namespace /robotN, KHONG remap /tf), global costmap dung /map chung
#   - robot_scan_filter.py: /robotN/scan -> /robotN/scan_filtered (xoa than robot khac) — CHI cho SLAM
#     (1 robot: khong co gi de xoa, scan di thang qua -> giu nguyen duong xu ly giong luc 2 robot)
#   - robot_markers.py, RViz voi /maps/swarm.rviz (rviz:=false de tat)
# Sau do chay rieng: python3 /maps/frontier_allocator.py --ros-args -p robots:="['robot1']"   (hoac 2 robot)
#
# Thong so lay tu /maps/slam_params.yaml, /maps/nav2_params.yaml (ghi ra /tmp/nav2_robotN.yaml de kiem tra).
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, LogInfo, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ALL_ROBOTS = ['robot1', 'robot2']
SLAM_FILE = '/maps/slam_params.yaml'
NAV2_FILE = '/maps/nav2_params.yaml'
NAV2_NODES = ['controller_server', 'smoother_server', 'planner_server', 'behavior_server',
              'bt_navigator', 'waypoint_follower', 'velocity_smoother']


def slam_params(r):
    p = dict(yaml.safe_load(open(SLAM_FILE))['slam_toolbox']['ros__parameters'])
    p.update(use_sim_time=False, odom_frame=f'{r}/odom', base_frame=f'{r}/base_link',
             map_frame=f'{r}/map', scan_topic=f'/{r}/scan_filtered', map_name=f'/{r}/map')
    return p


def rewrite(v, key, r):
    """Doi frame/topic trong nav2_params.yaml sang cua robot r."""
    if isinstance(v, dict):
        return {k: rewrite(x, k, r) for k, x in v.items()}
    if key == 'robot_base_frame' and v == 'base_link':
        return f'{r}/base_link'
    if key == 'global_frame' and v == 'odom':
        return f'{r}/odom'
    if key == 'odom_topic' and v in ('/odom', 'odom'):
        return f'/{r}/odom'
    if key == 'filter_info_topic' and isinstance(v, str) and not v.startswith('/'):
        return f'/{r}/{v}'           # costmap filter (dat cho duong di): /robotN/reserve_filter_info
    if key == 'topic' and v in ('/scan', 'scan'):
        # Nav2 dung scan GOC: phai THAY robot kia de tranh va cham.
        return f'/{r}/scan'
    return v


def nav2_file(r):
    src = yaml.safe_load(open(NAV2_FILE))
    out = {}

    def walk(d, path):
        if 'ros__parameters' in d:
            out[f'/{r}/' + '/'.join(path)] = {'ros__parameters': rewrite(d['ros__parameters'], '', r)}
            return
        for k, v in d.items():
            if isinstance(v, dict):
                walk(v, path + [k])
    walk(src, [])
    gc = out[f'/{r}/global_costmap/global_costmap']['ros__parameters']
    gc['global_frame'] = 'map'
    gc.setdefault('static_layer', {})['map_topic'] = '/map'        # ban do CHUNG da ghep
    out[f'/{r}/bt_navigator']['ros__parameters']['global_frame'] = 'map'
    path = f'/tmp/nav2_{r}.yaml'
    yaml.safe_dump(out, open(path, 'w'), sort_keys=False)
    return path


def nav2_nodes(r):
    f = nav2_file(r)
    common = dict(namespace=r, output='screen', parameters=[f])
    return [
        Node(package='nav2_controller', executable='controller_server',
             remappings=[('cmd_vel', 'cmd_vel_nav')], **common),
        Node(package='nav2_smoother', executable='smoother_server', **common),
        Node(package='nav2_planner', executable='planner_server', **common),
        Node(package='nav2_behaviors', executable='behavior_server', **common),
        Node(package='nav2_bt_navigator', executable='bt_navigator', **common),
        Node(package='nav2_waypoint_follower', executable='waypoint_follower', **common),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')], **common),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', namespace=r, output='screen',
             parameters=[{'use_sim_time': False, 'autostart': True, 'node_names': NAV2_NODES}]),
    ]


def setup(context):
    robots = [s.strip() for s in LaunchConfiguration('robots').perform(context).replace(';', ',').split(',') if s.strip()]
    bad = [r for r in robots if r not in ALL_ROBOTS]
    if not robots or bad:
        raise RuntimeError(f'robots:= phai la robot1, robot2 hoac robot1,robot2 (dang: {robots})')
    x = float(LaunchConfiguration('r2_x').perform(context))
    y = float(LaunchConfiguration('r2_y').perform(context))
    yaw = float(LaunchConfiguration('r2_yaw').perform(context))
    start = {'robot1': [0.0, 0.0, 0.0], 'robot2': [x, y, yaw]}
    poses = sum((start[r] for r in robots), [])
    acts = [LogInfo(msg=f'SWARM PC: robots = {robots} | vi tri xuat phat (x, y, yaw rad): '
                        + ', '.join(f'{r} {start[r]}' for r in robots))]
    for r in robots:
        acts.append(Node(package='slam_toolbox', executable='async_slam_toolbox_node',
                         name='slam_toolbox', namespace=r, output='screen',
                         parameters=[slam_params(r)],
                         remappings=[('/map', f'/{r}/map'), ('/map_metadata', f'/{r}/map_metadata')]))
    acts.append(ExecuteProcess(
        cmd=['python3', '/maps/robot_scan_filter.py', '--ros-args', '-p', f'robots:={robots}',
             '-p', f'radius:={LaunchConfiguration("robot_radius").perform(context)}'],
        output='screen'))
    acts.append(ExecuteProcess(
        cmd=['python3', '/maps/merge_maps.py', '--ros-args', '-p', f'robots:={robots}',
             '-p', f'poses:={poses}',
             '-p', f'refine:={LaunchConfiguration("refine").perform(context)}'],
        output='screen'))
    acts.append(ExecuteProcess(
        cmd=['python3', '/maps/robot_markers.py', '--ros-args', '-p', f'robots:={robots}'],
        output='screen'))
    if LaunchConfiguration('rviz').perform(context).lower() in ('1', 'true', 'yes'):
        acts.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
                         arguments=['-d', '/maps/swarm.rviz']))
    if LaunchConfiguration('nav2').perform(context).lower() in ('1', 'true', 'yes'):
        for r in robots:
            acts += nav2_nodes(r)
    return acts


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='robot1,robot2',
                              description='robot1 | robot2 | robot1,robot2'),
        DeclareLaunchArgument('r2_x', default_value='0.0'),
        DeclareLaunchArgument('r2_y', default_value='1.0'),
        DeclareLaunchArgument('r2_yaw', default_value='0.0', description='rad'),
        DeclareLaunchArgument('nav2', default_value='true'),
        DeclareLaunchArgument('robot_radius', default_value='0.40', description='ban kinh xoa than robot khac khoi scan (m)'),
        DeclareLaunchArgument('rviz', default_value='true', description='mo RViz voi /maps/swarm.rviz'),
        DeclareLaunchArgument('refine', default_value='true', description='tu can chinh map robot2 vao robot1 bang ICP'),
        OpaqueFunction(function=setup),
    ])
