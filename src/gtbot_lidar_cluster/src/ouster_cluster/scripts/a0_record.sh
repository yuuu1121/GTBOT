#!/bin/bash
# Rolling point cloud memory for a0_watch.py: keeps the last ~30 s (3.6 GB of RAM) and writes them
# to <dir> only when /rosbag2_recorder/snapshot is called.   a0_record.sh <dir>
exec ros2 bag record --snapshot-mode --max-cache-size 3600000000 -o "$1" \
  /ouster/points /ouster/imu /ouster/metadata /agent1/imu/data_filtered
