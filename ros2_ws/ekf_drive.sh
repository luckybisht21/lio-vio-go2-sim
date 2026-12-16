#!/bin/bash
source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash
cd /ros2_ws
NAME=${1:-vio_a}
ros2 bag record /odometry /Odometry /odometry/filtered /odom/ground_truth /tf /tf_static -o $NAME &
BAG=$!
sleep 3
for i in 1 2 3 4; do
  timeout 3 ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}, angular: {z: 0.3}}" --rate 10
  timeout 2 ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}, angular: {z: -0.3}}" --rate 10
done
timeout 2 ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{}" --rate 10
kill -INT $BAG
wait $BAG
