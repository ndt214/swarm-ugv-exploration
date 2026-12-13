#!/bin/bash
# start_swarm.sh — chay robot trong che do SWARM (namespace + tien to frame)
#   ~/start_swarm.sh robot1                       (Nav2 tren PC, nhu cu)
#   ~/start_swarm.sh robot1 nav2                  (Nav2 CHAY TREN ROBOT; PC chay swarm_pc.launch.py nav2:=false)
#   ~/start_swarm.sh robot1 nav2 bag=single_e1    (+ ghi ros2 bag vao ~/ros2_ws/bags/robot1_single_e1)
#   ~/start_swarm.sh robot1 bag=d_ref             (Nav2 tren PC + ghi bag)
# Ctrl+C -> dung robot VA dong bag. Nav2 tren robot lay tu ~/nav2_ws/install (build_nav2.sh).
NAME=${1:?Cach dung: start_swarm.sh robot1|robot2 [nav2] [bag=TAG]}
shift
NAV2=false; BAG=""
for a in "$@"; do
  case "$a" in
    nav2) NAV2=true ;;
    bag=*) BAG="${a#bag=}" ;;
    *) echo "Tham so la: $a (dung: nav2, bag=TAG)"; exit 1 ;;
  esac
done
mkdir -p ~/nav2_ws ~/ros2_ws/bags
if [ -n "$BAG" ] && [ -e ~/ros2_ws/bags/${NAME}_${BAG} ]; then
  echo "Da co ~/ros2_ws/bags/${NAME}_${BAG} -> doi tag khac (hoac xoa thu muc cu)"; exit 1
fi
BAGARG=""; [ -n "$BAG" ] && BAGARG="bag:=$BAG"
echo "robot=$NAME nav2=$NAV2 bag=${BAG:-khong}"
docker run -it --rm --name ros2 \
  --runtime nvidia --network host --ipc host --privileged \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -e CYCLONEDDS_URI=file:///cyclonedds.xml \
  -v ~/cyclonedds.xml:/cyclonedds.xml \
  -v /dev:/dev -v ~/ros2_ws:/ros2_ws -v ~/nav2_ws:/nav2_ws \
  robot:humble bash -ic "[ -f /nav2_ws/install/setup.bash ] && source /nav2_ws/install/setup.bash; \
    ros2 launch /ros2_ws/launch/bringup_multi.launch.py robot_name:=$NAME nav2:=$NAV2 $BAGARG"
[ -n "$BAG" ] && echo "Bag: ~/ros2_ws/bags/${NAME}_${BAG}  (ls -la de kiem tra; neu thieu metadata.yaml -> ros2 bag reindex)"
