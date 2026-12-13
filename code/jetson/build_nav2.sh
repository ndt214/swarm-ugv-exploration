#!/bin/bash
# build_nav2.sh — BIEN DICH Nav2 (Humble) toi thieu cho Jetson Nano (L4T R32.7 = Ubuntu 18.04, khong co apt Humble)
# Chay TREN HOST robot (ngoai container):   bash ~/build_nav2.sh
#   Buoc A (host): tao swap 4 GB, tai ma nguon vao ~/nav2_ws/src
#   Buoc B (container robot:humble): colcon build -> ~/nav2_ws/install  (mat ~2-4 gio tren Nano)
# Chi build cac goi can cho DWB + NavFn + costmap + behavior + bt_navigator + velocity_smoother + smoother.
set -e
WS=~/nav2_ws
mkdir -p $WS/src && cd $WS/src

# ---- swap (tranh het RAM khi bien dich C++) ----
if ! swapon --show | grep -q /swapfile_nav2; then
  sudo fallocate -l 4G /swapfile_nav2 && sudo chmod 600 /swapfile_nav2
  sudo mkswap /swapfile_nav2 && sudo swapon /swapfile_nav2
fi
free -h

# ---- ma nguon ----
# clone <url> <thu muc> <nhanh 1> [nhanh 2 ...]  (thu lan luot cac nhanh)
clone() { local u=$1 d=$2; shift 2; [ -d "$d" ] && return 0
  for b in "$@"; do git clone --depth 1 -b "$b" "$u" "$d" && return 0; done
  echo "!! Khong clone duoc $u"; exit 1; }
clone https://github.com/ros-planning/navigation2.git      navigation2      humble
clone https://github.com/BehaviorTree/BehaviorTree.CPP.git  BehaviorTree.CPP v3.8 3.8.6
clone https://github.com/ros/angles.git                     angles           humble-devel ros2
clone https://github.com/ros/bond_core.git                  bond_core        humble ros2
clone https://github.com/ros-perception/laser_geometry.git  laser_geometry   humble
clone https://github.com/ros-planning/navigation_msgs.git   navigation_msgs  humble
clone https://github.com/ros/diagnostics.git                diagnostics      ros2-humble humble ros2

# khong build cac goi khong can (amcl, map_server, mppi, smac, rviz, bringup, waypoint_follower, ...)
for d in nav2_amcl nav2_map_server nav2_mppi_controller nav2_smac_planner nav2_theta_star_planner \
         nav2_rviz_plugins nav2_bringup nav2_simple_commander nav2_waypoint_follower nav2_system_tests \
         nav2_dwb_controller/costmap_queue/test nav2_regulated_pure_pursuit_controller \
         nav2_rotation_shim_controller nav2_constrained_smoother nav2_collision_monitor \
         nav2_graceful_controller nav2_docking nav2_route navigation2; do
  [ -d navigation2/$d ] && touch navigation2/$d/COLCON_IGNORE || true
done
for d in diagnostics/diagnostic_aggregator diagnostics/diagnostic_common_diagnostics diagnostics/self_test \
         diagnostics/diagnostics bond_core/test_bond; do
  [ -d $d ] && touch $d/COLCON_IGNORE || true
done
echo "Ma nguon xong. Bat dau bien dich trong container..."

# ---- bien dich trong container robot:humble ----
docker run --rm --runtime nvidia --network host -v $WS:/nav2_ws robot:humble bash -c '
  source /opt/ros/humble/install/setup.bash
  apt-get update -qq && apt-get install -y -qq uuid-dev pkg-config libboost-program-options-dev g++-8   # bondcpp: uuid; nav2_util: boost program_options; g++-8: GCC 7 (18.04) khong dich duoc rclcpp humble
  cd /nav2_ws
  export MAKEFLAGS=-j2 CC=gcc-8 CXX=g++-8
  # rclcpp humble (client.hpp: get_and_erase_pending_request) return value -> GCC 7/8 khong tu chuyen
  # variant (chi move duoc) sang optional-variant -> sua tam header TRONG container build (khong anh huong luc chay)
  sed -i "s/^\( *\)return value;\$/\1return std::move(value);/" /opt/ros/humble/install/include/rclcpp/rclcpp/client.hpp
  grep -n "return std::move.value.;" /opt/ros/humble/install/include/rclcpp/rclcpp/client.hpp
  colcon build --merge-install --parallel-workers 1 \
    --packages-up-to nav2_controller nav2_planner nav2_navfn_planner nav2_bt_navigator nav2_behaviors \
                     nav2_smoother nav2_velocity_smoother nav2_lifecycle_manager \
                     dwb_core dwb_critics dwb_plugins \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DBUILD_TOOLS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_UNIT_TESTS=OFF 2>&1 | tee /nav2_ws/build.log
  # thu vien chay can kem (container chay robot --rm khong co): chep vao install/lib
  cp -a /usr/lib/aarch64-linux-gnu/libboost_program_options.so.1.65* /nav2_ws/install/lib/ 2>/dev/null || true
  echo; echo "=== KET QUA ==="; tail -5 /nav2_ws/build.log
'
