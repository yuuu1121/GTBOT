#!/bin/bash
# Replays a case through the real step_block node in its own DDS domain and prints what the tracker logged.
#   node_replay.sh <bag dir> [param=value ...]     (the params are set on the node before the bag plays)
BAG=$1; shift
SP=$(mktemp -d)
source /opt/ros/jazzy/setup.bash
source /home/hero/hero_ws/install/setup.bash
export ROS_DOMAIN_ID=77
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/hero/hero_ws/install/gtbot_web/share/gtbot_web/config/fastdds_shm.xml
LOG=$SP/node_replay.log
setsid ros2 launch ouster_cluster step_block.launch.py agent_imu:=false agent_imu_topic:=/agent1/imu/data_filtered > $LOG 2>&1 &
PID=$!
sleep 6
for p in "$@"; do
    ros2 param set /step_block_node "${p%%=*}" "${p#*=}" --no-daemon 2>&1 | tail -1
done
ros2 bag play "$BAG" --topics /ouster/points /ouster/imu /ouster/metadata /agent1/imu/data_filtered /agent2/imu/data_filtered /tf /tf_static > $SP/node_replay_play.log 2>&1
sleep 1
kill -TERM -$PID 2>/dev/null
for i in 1 2 3 4 5 6; do kill -0 $PID 2>/dev/null || break; sleep 1; done
kill -KILL -$PID 2>/dev/null
echo "tracker log:"
grep -E "agent [0-9] (acquired|lost|and agent|renumbered|taken)" $LOG | sed -E 's/^.*\]: //' | sed 's/^/  /'
echo "acquired: $(grep -c -E 'agent [0-9] acquired' $LOG), agent 2 acquired: $(grep -c 'agent 2 acquired' $LOG), node log lines: $(wc -l < $LOG)"
