#!/bin/bash
# RoboTech - full demo with camera recognition (Rana, Vision part)
# world + vision -> arm -> camera window -> accuracy test -> pick & place from the camera
trap 'pkill -f gzserver; pkill -f gzclient; pkill -f vision_node; pkill -f arm_spawn; pkill -f rqt_image_view' EXIT
pkill -f gzserver; pkill -f gzclient; pkill -f vision_node; pkill -f rqt_image_view
source /opt/ros/humble/setup.bash
source ~/robot_ws/install/setup.bash
echo "=== 1/5 starting the warehouse world + vision node ==="
ros2 launch ~/robot_ws/src/arm_sim_env/launch/sim.launch.py > /tmp/sim.log 2>&1 &
sleep 25
echo "=== 2/5 spawning the arm ==="
ros2 launch arm_description arm_spawn.launch.py > /tmp/arm.log 2>&1 &
sleep 12
echo "=== 3/5 opening the camera window ==="
ros2 run rqt_image_view rqt_image_view /vision/debug_image > /dev/null 2>&1 &
sleep 5
echo "=== 4/5 accuracy test (camera vs true positions) ==="
python3 ~/robot_ws/tests/live_test.py
echo
read -p "Press Enter to start pick & place (Ctrl+C to stop everything) ..."
echo "=== 5/5 pick & place using the camera positions ==="
cd ~/robot_ws/src/arm_kinematics && python3 ik_demo_world_vision.py
read -p "Demo finished. Press Enter to close everything ..."
