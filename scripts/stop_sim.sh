#!/usr/bin/env bash
# Stops everything a simulation run leaves behind and frees the ports.
#
#   ~/fob3_ws/src/ros2-perimeter-interception/scripts/stop_sim.sh
#
# Run it between two runs. Stopping the launch with Ctrl+C does not always
# take Gazebo, the Gazebo/ROS bridges and the discovery server with it; a new
# run then either waits for ever on "Waiting messages on topic
# [/lup2/robot_description]" or fails at once because UDP port 11811 is taken.
# run_sim.sh calls this script itself, so it is only needed before a launch
# started by hand.

set -u

PATTERNS=(
    "gz sim"                 # Gazebo server and client
    "ign gazebo"
    "parameter_bridge"       # ros_gz_bridge, one per robot
    "ros_gz_bridge"
    "ros_gz_image"
    "fast-discovery"         # Fast DDS discovery server (port 11811)
    "fastdds discovery"
    "robot_state_publisher"
    "rviz2"
    "_ros2_daemon"
)

killed=0
for p in "${PATTERNS[@]}"; do
    if pgrep -f "$p" >/dev/null 2>&1; then
        n=$(pgrep -cf "$p")
        pkill -9 -f "$p" 2>/dev/null
        echo "stopped: $p ($n)"
        killed=$((killed + n))
    fi
done

sleep 1
# Stale Fast DDS shared memory keeps new processes from talking to each other.
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* /dev/shm/fastdds_* /dev/shm/sem.fastdds_* 2>/dev/null

if [ "$killed" -eq 0 ]; then
    echo "nothing left over"
else
    echo "$killed process(es) stopped"
fi

if ss -lun 2>/dev/null | grep -q ":11811 "; then
    echo "WARNING: UDP port 11811 is still taken; see which process holds it with:" >&2
    echo "         ss -lunp | grep 11811" >&2
    exit 1
fi
