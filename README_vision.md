# Vision / Recognition – RoboTech (Rana Taha)

The overhead camera finds every item on the table, says if it is a **book** or a **toy**,
and gives its position and rotation in the arm frame (`base_link`, meters).
Pick & Place uses these camera positions instead of reading them from Gazebo.

**Tested in Gazebo (13 Dec):** 7 / 7 items found, 7 / 7 book/toy correct,
position error mean 4.0 mm, max 5.7 mm (compared with the true positions from Gazebo).
The arm then picked all 7 items from the camera positions and put them in the bins.

## Setup (once)

From the folder that has this README:

```bash
W=~/robot_ws
mv $W/vision_node.py $W/vision_node_starter.py            # keep the old starter node
cp detector.py vision_node.py calibrate_colors.py vision_client.py run_vision_demo.sh README_vision.md $W/
cp -r tests $W/
cp vision_client.py integration/ik_demo_world_vision.py $W/src/arm_kinematics/
cp world/storybook_toy_warehouse.world $W/src/arm_sim_env/worlds/
cd $W && colcon build --packages-select arm_description
```

The world file is the original one with **one added line** (the `gazebo_ros_state` plugin).
It turns on the `/get_entity_state` and `/set_entity_state` services, which the
Pick & Place gripper code needs to attach items. Nothing else in the world changed.

The arm files must be the newest ones from the repo (`arm_description`, `arm_kinematics`,
`pick_place/ik_demo_world.py`).

## Run the full demo (one command)

```bash
bash ~/robot_ws/run_vision_demo.sh
```

World + vision → arm → camera window → accuracy test → press Enter → pick & place from the camera.
It stops by itself after `ALL ITEMS SORTED - demo finished`.

## How it recognises books and toys

1. Only the table area of the image is used (floor and scenery ignored).
2. One color mask per color family (red, blue, green, purple, yellow, brown). The orange arm is removed.
3. Every blob is measured in meters (the camera height is known): length, width, how rectangular or round it is,
   and what is inside it.
4. **Book** = flat rectangle about 7 × 5 cm with a light title label on the cover.
   **Toy** = cube, cylinder, teddy bear or toy car (decided by shape and size).
   The yellow book and the yellow toy car have almost the same color; the label and the width separate them.
5. Pixel → meters with the pinhole camera model
   (`x = (cy − v)·d/fy`, `y = (cx − u)·d/fx`, `d` = camera height above the item top),
   plus a small correction because the camera also sees the sides of tall items.
6. Median of the last 5 positions removes jitter; when the arm covers an item its last good position is kept.

This is classical computer vision (color segmentation + shape/size rules), not a trained model.

## Files

| File | What it does |
|---|---|
| `detector.py` | the recognition (OpenCV only, no ROS) |
| `vision_node.py` | ROS 2 node, started by `sim.launch.py` |
| `vision_client.py` | gives the camera positions to Pick & Place (`get_object_xyz`, `get_items`) |
| `integration/ik_demo_world_vision.py` | copy of `pick_place/ik_demo_world.py` that reads positions from the camera; stops after one round |
| `calibrate_colors.py` | re-tunes the color ranges from one camera image (only if lighting/colors change) |
| `run_vision_demo.sh` | runs the whole demo with one command |
| `world/storybook_toy_warehouse.world` | the world with the `gazebo_ros_state` plugin added |
| `tests/live_test.py` | accuracy test in Gazebo (camera vs true positions) |
| `tests/offline_test.py`, `tests/render_scene.py` | accuracy test without Gazebo (62 generated images) |

## Topics

| Topic | Type | Content |
|---|---|---|
| `/vision/detections` | `std_msgs/String` (JSON) | all items: `name, category (book/toy), kind, x, y, z, yaw, location, visible, score` |
| `/vision/<item>` e.g. `/vision/book_green` | `geometry_msgs/PointStamped` | position, frame `base_link` |
| `/vision/debug_image` | `sensor_msgs/Image` | camera image with boxes and labels (`rqt_image_view`) |
