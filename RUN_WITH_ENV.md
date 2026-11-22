# Run the arm inside the environment (Gazebo Classic 11, ROS 2 Humble)

1. Terminal 1 - world (starts Gazebo + vision):
   export LIBGL_ALWAYS_SOFTWARE=1
   ros2 launch ~/robot_ws/src/arm_sim_env/launch/sim.launch.py
2. Terminal 2 - spawn the arm on the table (0, 0, 0.40):
   ros2 launch arm_description arm_spawn.launch.py
3. Terminal 3 - pick-and-place demo (cube + cylinder -> green zone):
   cd <folder of ik_demo_world.py> && python3 ik_demo_world.py

Notes: motion is kinematic (joints are set directly, no grasp physics yet).
Targets are relative to the base: object - (0, 0, 0.40).
