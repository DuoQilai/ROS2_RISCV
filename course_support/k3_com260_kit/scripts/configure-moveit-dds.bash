#!/usr/bin/env bash
set -eu
if [[ $# != 2 || ! $1 =~ ^[0-9.]+$ || ! $2 =~ ^[0-9.]+$ || $1 == "$2" ]]; then
  echo 'Usage: configure-moveit-dds.bash LOCAL_IPV4 PEER_IPV4' >&2
  exit 1
fi
directory="$HOME/.config/ros2-course-com260-ch26-ch27"
mkdir -p "$directory"
cat > "$directory/dds.bash" <<ENV
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOCALHOST_ONLY=0 ROS_DOMAIN_ID=226
export CYCLONEDDS_URI='<CycloneDDS><Domain>
<General><Interfaces><NetworkInterface address="$1"/></Interfaces><AllowMulticast>false</AllowMulticast></General>
<Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>100</MaxAutoParticipantIndex>
<Peers><Peer Address="127.0.0.1"/><Peer Address="$2"/></Peers></Discovery></Domain></CycloneDDS>'
ENV
printf 'Load with: source %s/dds.bash\n' "$directory"
