#!/bin/bash
# PC: tao cyclonedds.xml cho ca 2 may va gui sang Jetson. Chay lai khi doi mang / IP.
IP_JETSON=${1:-10.12.36.100}
IP_PC=$(ip route get $IP_JETSON | grep -oP 'src \K\S+')
echo "PC: $IP_PC   Jetson: $IP_JETSON"
make_xml() {   # $1 = IP cua chinh may do
cat <<XML
<?xml version="1.0" encoding="UTF-8" ?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain Id="any">
    <General>
      <Interfaces><NetworkInterface address="$1"/></Interfaces>
      <AllowMulticast>false</AllowMulticast>
    </General>
    <Discovery>
      <ParticipantIndex>auto</ParticipantIndex>
      <MaxAutoParticipantIndex>60</MaxAutoParticipantIndex>
      <Peers>
        <Peer address="$IP_PC"/>
        <Peer address="$IP_JETSON"/>
      </Peers>
    </Discovery>
  </Domain>
</CycloneDDS>
XML
}
make_xml $IP_PC     > ~/cyclonedds.xml
make_xml $IP_JETSON > /tmp/cyclonedds_jetson.xml
scp /tmp/cyclonedds_jetson.xml jetson@$IP_JETSON:~/cyclonedds.xml
