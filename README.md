# RoboTech – Simulated Sorting Arm

<img width="1280" height="800" alt="520b3bf7-image" src="https://github.com/user-attachments/assets/4f2b7a0d-518d-488a-8125-4f27c55906f9" />
Arm picking items on the table in Gazebo

<img width="1280" height="800" alt="e6a2d454-image" src="https://github.com/user-attachments/assets/807a8546-d28a-4c3e-a958-1368961a8661" />
Camera detects the items, and the arm picks and drops each one (VG = virtual gripper, which attaches the item through a Gazebo service)



https://github.com/user-attachments/assets/3e3307c2-4691-4143-9f7f-076b08728cf5




RoboTech is a simulated robotic arm that sorts books and toys in a warehouse. The arm is modelled in URDF, controlled with forward and inverse kinematics written in Python, and runs pick-and-place in ROS 2 Humble and Gazebo 11. A camera-based vision module detects the items and their positions.

## Features
- URDF model of a 4-joint arm with a 2-finger gripper
- Forward and inverse kinematics (`arm_kinematics/`)
- Pick-and-place demo in Gazebo (`pick_place/`)
- Camera recognition of books and toys with about 4 mm position error

## Requirements
- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Classic 11
- Python 3

## How to run

### 1. Set up the workspace (once)
Follow the setup steps in `README_vision.md`, then build the arm package:
```bash
cd ~/robot_ws && colcon build --packages-select arm_description
```

### 2. Run the full demo (one command)
```bash
bash ~/robot_ws/run_vision_demo.sh
```
This starts the warehouse world, spawns the arm, opens the camera window, runs the accuracy test, and then waits for Enter before the pick-and-place starts.

### 3. Run step by step (three terminals)
```bash
# Terminal 1: world
export LIBGL_ALWAYS_SOFTWARE=1
ros2 launch ~/robot_ws/src/arm_sim_env/launch/sim.launch.py

# Terminal 2: arm
ros2 launch arm_description arm_spawn.launch.py

# Terminal 3: pick-and-place
export PYTHONPATH=~/Robotech-sorting-arm-:$PYTHONPATH
cd ~/Robotech-sorting-arm-/pick_place
python3 ik_demo_world.py
```

## Example output (accuracy test)
