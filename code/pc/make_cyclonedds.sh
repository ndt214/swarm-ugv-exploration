#!/bin/bash
# make_cyclonedds.sh — tao cyclonedds.xml cho PC + NHIEU robot, gui sang tung robot.
# Chay lai khi doi mang / IP.
#
# Cach dung:  make_cyclonedds.sh [user@IP_robot ...]
#   vd:       make_cyclonedds.sh jetson@10.11.162.94 jetson1@10.11.162.252
#   khong co tham so -> dung danh sach ROBOTS mac dinh ben duoi.
#
# - Peer list = PC + tat ca robot (moi may thay nhau, khong can multicast).
# - File cua PC chon card mang theo IP cua PC; file cua robot chon card theo ten "wlan0"
#   -> moi robot dung chung 1 file.
# - Robot dang tat / khong SSH duoc thi bo qua va bao lai, robot khac van duoc gui.

ROBOTS=("jetson@10.11.162.94" "jetson1@10.11.162.252")   # robot 1, robot 2
[ $# -gt 0 ] && ROBOTS=("$@")
ROBOT_IF="wlan0"

IPS=()
for r in "${ROBOTS[@]}"; do IPS+=("${r#*@}"); done
IP_PC=$(ip route get "${IPS[0]}" | grep -oP 'src \K\S+')
echo "PC: $IP_PC   Robot: ${ROBOTS[*]}"

make_xml() {   # $1 = the <NetworkInterface .../> attribute
  echo '<?xml version="1.0" encoding="UTF-8" ?>'
  echo '<CycloneDDS xmlns="https://cdds.io/config">'
  echo '  <Domain Id="any">'
  echo '    <General>'
  echo "      <Interfaces><NetworkInterface $1/></Interfaces>"
  echo '      <AllowMulticast>false</AllowMulticast>'
  echo '    </General>'
  echo '    <Discovery>'
  echo '      <ParticipantIndex>auto</ParticipantIndex>'
  echo '      <MaxAutoParticipantIndex>60</MaxAutoParticipantIndex>'
  echo '      <Peers>'
  echo "        <Peer address=\"$IP_PC\"/>"
  for ip in "${IPS[@]}"; do echo "        <Peer address=\"$ip\"/>"; done
  echo '      </Peers>'
  echo '    </Discovery>'
  echo '  </Domain>'
  echo '</CycloneDDS>'
}

make_xml "address=\"$IP_PC\""   > ~/cyclonedds.xml
make_xml "name=\"$ROBOT_IF\""   > /tmp/cyclonedds_robot.xml
echo "Da ghi ~/cyclonedds.xml (PC)"

for r in "${ROBOTS[@]}"; do
  if scp -o ConnectTimeout=5 /tmp/cyclonedds_robot.xml "$r":~/cyclonedds.xml; then
    echo "  OK   $r"
  else
    echo "  LOI  $r (robot tat / sai user / chua co SSH key) -> bo qua"
  fi
done
