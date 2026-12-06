#!/bin/bash
# Starts rko_lio. Needs the Ouster driver and the external IMU running (the IMU driver publishes
# /imu/slam itself: slam_accel_z_bias and slam_lidar_axes in hwt9053_params.yaml).
source /opt/ros/jazzy/setup.bash; source /home/hero/hero_ws/install/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/hero/hero_ws/install/gtbot_web/share/gtbot_web/config/fastdds_shm.xml
D=$(dirname "$(readlink -f "$0")")
exec ros2 launch rko_lio odometry.launch.py config_file:=$D/rko_lio.yaml mode:=online
