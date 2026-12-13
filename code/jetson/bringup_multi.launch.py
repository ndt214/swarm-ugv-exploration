# bringup_multi.launch.py — DUNG CHUNG cho moi robot trong swarm (chep giong het len robot 1 va robot 2)
#
#   ros2 launch /ros2_ws/launch/bringup_multi.launch.py robot_name:=robot2              # nhu cu (Nav2 tren PC)
#   ros2 launch /ros2_ws/launch/bringup_multi.launch.py robot_name:=robot2 nav2:=true   # Nav2 CHAY TREN ROBOT
#   ... bag:=single_e1   -> ghi them ros2 bag (scan, scan_raw, odom, cmd_vel, plan, speed_limit, tf) vao /ros2_ws/bags/robot2_single_e1
#
# robot_name = robot1 / robot2  -> moi topic vao namespace /<robot_name>/ (scan, scan_raw, odom, cmd_vel)
#                                  moi frame co tien to <robot_name>/ (odom, base_link, laser)
# nav2:=true (02/12/2026): chay Nav2 (DWB, NavFn, costmap, behavior, bt_navigator, velocity_smoother) NGAY TREN
#   JETSON -> vong dieu khien scan -> costmap -> DWB -> cmd_vel -> base_driver nam tron tren robot, khong qua WiFi.
#   PC van chay SLAM, ghep ban do (/map + TF map -> robotN/map), frontier; PC chay swarm_pc.launch.py nav2:=false.
#   Thong so: /ros2_ws/nav2_params.yaml (chep tu PC ~/maps/nav2_params.yaml, cau hinh D), tu doi frame/topic
#   sang robotN/... giong het swarm_pc.launch.py, ghi ra /tmp/nav2_<robot>.yaml de kiem tra.
#   Nav2 bien dich tu ma nguon vao ~/nav2_ws (build_nav2.sh); start_swarm.sh tu source /nav2_ws/install.
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

ROBOTS = {
    # robot 1 (hostname nano, user jetson): yaw_meter 722/-724 do; lidar sai ti le -> mo hinh tam giac
    'robot1': dict(wheel_radius=0.0425, wheel_base=0.242, swap_lr=True, c=0.02272, k=0.0),
    # robot 2 (hostname robot2, user jetson1): 24-25/11/2026; lidar lech co dinh ~-1.6 cm -> c = 0
    'robot2': dict(wheel_radius=0.0418, wheel_base=0.2369, swap_lr=True, c=0.0, k=0.0),
}
LIDAR_TF = ['--x', '-0.0468', '--y', '0', '--z', '0.184', '--yaw', '0']   # giong nhau tren 2 robot
# waypoint_follower KHONG chay tren robot (khong can cho frontier; khong build tren Jetson)
NAV2_NODES = ['controller_server', 'smoother_server', 'planner_server', 'behavior_server',
              'bt_navigator', 'velocity_smoother']


def rewrite(v, key, r):
    """Doi frame/topic trong nav2_params.yaml sang cua robot r (giong swarm_pc.launch.py)."""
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
        return f'/{r}/scan'          # scan GOC (da hieu chinh c) -> thay ca robot kia de tranh va cham
    return v


def nav2_file(r, src_path):
    src = yaml.safe_load(open(src_path))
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
    gc.setdefault('static_layer', {})['map_topic'] = '/map'        # ban do CHUNG do PC ghep
    out[f'/{r}/bt_navigator']['ros__parameters']['global_frame'] = 'map'
    path = f'/tmp/nav2_{r}.yaml'
    yaml.safe_dump(out, open(path, "w"), default_flow_style=False)  # PyYAML cu (18.04) khong co sort_keys
    return path


def nav2_nodes(r, src_path):
    f = nav2_file(r, src_path)
    common = dict(namespace=r, output='screen', parameters=[f])
    return [
        LogInfo(msg=f'[{r}] Nav2 chay TREN ROBOT, tham so {src_path} -> {f}'),
        Node(package='nav2_controller', executable='controller_server',
             remappings=[('cmd_vel', 'cmd_vel_nav')], **common),
        Node(package='nav2_smoother', executable='smoother_server', **common),
        Node(package='nav2_planner', executable='planner_server', **common),
        Node(package='nav2_behaviors', executable='behavior_server', **common),
        Node(package='nav2_bt_navigator', executable='bt_navigator', **common),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')], **common),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', namespace=r, output='screen',
             parameters=[{'use_sim_time': False, 'autostart': True, 'node_names': NAV2_NODES}]),
    ]


def setup(context):
    name = LaunchConfiguration('robot_name').perform(context).strip('/')
    baud = LaunchConfiguration('lidar_baud').perform(context)
    use_nav2 = LaunchConfiguration('nav2').perform(context).lower() in ('1', 'true', 'yes')
    nav2_params = LaunchConfiguration('nav2_params').perform(context)
    bag = LaunchConfiguration('bag').perform(context).strip()
    if name not in ROBOTS:
        raise RuntimeError(f'Can robot_name:= mot trong {list(ROBOTS)} (dang la "{name}")')
    p = ROBOTS[name]
    ns, pre = f'/{name}', f'{name}/'
    ns_args = ['-r', f'__ns:={ns}']

    acts = [
        LogInfo(msg=f'robot_name={name} namespace={ns} prefix={pre} nav2_tren_robot={use_nav2} params={p}'),

        # Driver Arduino -> <ns>/odom + TF <pre>odom -> <pre>base_link ; nhan <ns>/cmd_vel
        ExecuteProcess(
            cmd=['python3', '/ros2_ws/base_driver.py', '--ros-args', *ns_args,
                 '-p', 'port:=/dev/arduino',
                 '-p', f'swap_lr:={str(p["swap_lr"]).lower()}',
                 '-p', 'cmd_timeout:=0.5',
                 '-p', f'wheel_radius:={p["wheel_radius"]}',
                 '-p', f'wheel_base:={p["wheel_base"]}',
                 '-p', f'frame_prefix:={pre}'],
            output='screen'),

        # RPLIDAR A1 -> <ns>/scan_raw (frame <pre>laser)
        Node(package='sllidar_ros2', executable='sllidar_node', output='screen',
             namespace=name,
             remappings=[('scan', 'scan_raw')],
             parameters=[{'serial_port': '/dev/lidar',
                          'serial_baudrate': int(baud),
                          'frame_id': f'{pre}laser',
                          'angle_compensate': True}]),

        # Hieu chinh khoang cach lidar: <ns>/scan_raw -> <ns>/scan
        ExecuteProcess(
            cmd=['python3', '/ros2_ws/scan_correct.py', '--ros-args', *ns_args,
                 '-p', f'c:={p["c"]}', '-p', f'k:={p["k"]}'],
            output='screen'),

        # TF <pre>base_link -> <pre>laser
        Node(package='tf2_ros', executable='static_transform_publisher',
             namespace=name,
             arguments=[*LIDAR_TF, '--frame-id', f'{pre}base_link', '--child-frame-id', f'{pre}laser']),
    ]
    if use_nav2:
        acts += nav2_nodes(name, nav2_params)
    if bag:
        # Ghi du lieu tho cua robot (07/12/2026): dung cung luc voi launch (Ctrl+C) -> bag tu dong duoc dong
        out = f'/ros2_ws/bags/{name}_{bag}'
        topics = [f'/{name}/scan', f'/{name}/scan_raw', f'/{name}/odom', f'/{name}/cmd_vel',
                  f'/{name}/plan', f'/{name}/speed_limit', '/tf', '/tf_static']
        acts += [LogInfo(msg=f'[{name}] GHI BAG -> {out} : {topics}'),
                 ExecuteProcess(cmd=['ros2', 'bag', 'record', '-o', out, *topics], output='screen',
                                sigterm_timeout='10', sigkill_timeout='15')]
    return acts


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_name', description='robot1 / robot2'),
        DeclareLaunchArgument('lidar_baud', default_value='115200'),
        DeclareLaunchArgument('nav2', default_value='false', description='true = chay Nav2 tren robot'),
        DeclareLaunchArgument('nav2_params', default_value='/ros2_ws/nav2_params.yaml'),
        DeclareLaunchArgument('bag', default_value='', description='tag -> ghi /ros2_ws/bags/<robot>_<tag>'),
        OpaqueFunction(function=setup),
    ])
