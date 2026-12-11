# RoboPostman
 
A simulated delivery robot that builds its own map, drives itself around a neighborhood, dodges (or runs over) things it sees through its camera, and delivers parcels for points. It runs on ROS 2 Jazzy and Gazebo Harmonic.
![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)
![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113)
![Nav2](https://img.shields.io/badge/Nav2-Navigation-blue)
![SLAM Toolbox](https://img.shields.io/badge/SLAM-Toolbox-green)
![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&logoColor=white)
![License](https://img.shields.io/badge/license-MIT-blue)


[![RoboPostman Demo](https://img.youtube.com/vi/GMCqlpvLNew/maxresdefault.jpg)](https://www.youtube.com/watch?v=GMCqlpvLNew)

---

## What is this?
 
RoboPostman started as a way for me to put the main pieces of a mobile robot stack into one project: SLAM, Nav2, a simulated camera and LiDAR, and some custom logic on top. Instead of just driving a robot around an empty map, I wanted it to have a job, so it works as a postman.
 
The robot picks up a parcel from a depot in the middle of the neighborhood and delivers it to one of four colored houses. While it drives, obstacles keep showing up around it. Some are bad (dogs and potholes), and some are worth chasing (coins and fuel). A camera node spots them by color, and a scoring node keeps a running total.
 
You can drive it yourself with the keyboard, hand control over to Nav2, and switch back whenever you like. Nothing needs to restart when you do.

---

## System architecture

```
                    ┌──────────────────────────────┐
                    │        Gazebo Harmonic       │
                    │ neighborhood world + robot   │
                    │ LiDAR · camera · diff drive  │
                    └──────┬───────────────▲───────┘
                  /scan    │               │  /cmd_vel
              /camera/     │               │
              image_raw    ▼               │
        ┌───────────────────────────┐      │
        │  SLAM Toolbox  (map)      │      │
        │  Camera Detector (HSV)    │      │
        └──────┬────────────┬───────┘      │
               │ /map       │ /detection_event
               ▼            ▼              │
        ┌─────────────┐  ┌──────────────┐  │
        │    Nav2     │  │ Scoring node │  │
        │ NavFn +     │  │ + robot trail│  │
        │ RPP ctrl    │  └──────▲───────┘  │
        └──────▲──────┘         │          │
               │ NavigateToPose │ /score_detail
               │                │ /coverage_percent
        ┌──────┴───────────┐    │
        │ Mission manager  │────┘
        │ (state machine,  │  /mission_status
        │  mode switching) │  /deliveries_completed
        └──────────────────┘
        ┌──────────────────┐
        │ Obstacle spawner │──► spawns dogs, potholes, coins, fuel in Gazebo
        └──────────────────┘
```

> Simplified view. Exact topic wiring may differ slightly from the diagram; see [ROS 2 interfaces](#ros-2-interfaces).

## How it works
 
Gazebo runs the world and the robot. A `ros_gz_bridge` node passes the laser scan, odometry, TF, clock, and camera image over to ROS 2, and passes velocity commands back. SLAM Toolbox uses the scan and odometry to build the map, and Nav2 uses that map to plan and drive.
 
On top of that sit four custom nodes:
 
- **mission_manager** runs the delivery. It goes to the depot, waits three seconds to "pick up" the parcel, drives to a house, and drops it off. It also handles switching between manual and autonomous mode. House locations come from `config/waypoints.yaml`.
- **obstacle_spawner** drops a new obstacle somewhere within 5 meters of the robot every 8 seconds.
- **camera_detector** looks at the 320x240 camera feed and classifies what it sees by color (HSV filtering).
- **scoring_trail** works out the score and map coverage, and publishes the path the robot has taken.
 
Nav2 uses the NavFn planner and the Regulated Pure Pursuit controller. I picked Regulated Pure Pursuit because it slows down on its own for tight turns, which helps a lot in a neighborhood full of corners.
 
### Startup order
 
The main launch file starts things in stages so that each piece has what it needs by the time it comes up:
 
| After | What starts |
|-------|-------------|
| 0 s | Gazebo and robot_state_publisher |
| 3 s | The robot is spawned at the origin |
| 4 s | The Gazebo bridge |
| 5 s | SLAM Toolbox |
| 8 s | RViz |
| 10 s | Scoring node and camera detector |
| 12 s | Obstacle spawner |
| 15 s | Mission manager |
 
So give it about 15 seconds before expecting everything to be alive. Nav2 is not part of this launch file. You start it in its own terminal.
 
## Getting started
 
### What you need
 
- Ubuntu 24.04
- [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html)
- [Gazebo Harmonic](https://gazebosim.org/docs/harmonic/install)
- These ROS packages: `nav2_bringup`, `slam_toolbox`, `ros_gz_sim`, `ros_gz_bridge`, `rviz2`, `teleop_twist_keyboard`, `rqt_image_view`
 
### Build it
 
```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/YOUR_USERNAME/robopostman.git
 
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```
 
If rosdep misses something, you can grab the main packages by hand:
 
```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox ros-jazzy-ros-gz \
  ros-jazzy-teleop-twist-keyboard ros-jazzy-rqt-image-view
```
 
## Running it
 
I use a separate terminal for each step. In every one of them, source ROS and the workspace first:
 
```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
```
 
### 1. Launch the system
 
```bash
ros2 launch robopostman robopostman.launch.py
```
 
Gazebo opens with the neighborhood: four colored houses in the corners, roads, trees, and the depot in the middle. The robot appears at the origin, and RViz opens with an empty map.
 
### 2. Start Nav2
 
```bash
ros2 launch nav2_bringup navigation_launch.py \
  use_sim_time:=true \
  params_file:=$HOME/ros2_ws/src/robopostman/config/nav2_params.yaml
```
 
Wait until the terminal says Nav2 is active before you send any goals.
 
### 3. Drive around and build the map
 
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args --remap cmd_vel:=/cmd_vel
```
 
As you drive, the map fills in on RViz. The red dots are live laser hits, and you can see the trail of where the robot has been. There's also a keyboard node of my own if you prefer it:
 
```bash
ros2 run robopostman keyboard_teleop
```
 
### 4. Switch modes
 
```bash
# take control yourself (this cancels any Nav2 goal)
ros2 topic pub --once /mode_switch std_msgs/msg/String "{data: 'manual'}"
 
# hand it back to Nav2
ros2 topic pub --once /mode_switch std_msgs/msg/String "{data: 'auto'}"
 
# see which mode you're in
ros2 topic echo /robot_mode
```
 
If you'd rather click than type, there's a small GUI for the same thing:
 
```bash
ros2 run robopostman mode_switch_gui
```
 
### 5. Send the robot somewhere
 
```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 5.0, y: 3.0, z: 0.0}, orientation: {w: 1.0}}}}"
```
 
You'll see the green global plan in RViz, and the robot will follow it and replan if something gets in the way.
 
### 6. Watch a delivery
 
The mission manager takes care of this one on its own. It heads to the depot, picks up the parcel (the parcel disappears from the depot in Gazebo while the robot is carrying it), and drives to a house. When it arrives, the parcel box shows up next to the house.
 
```bash
ros2 topic echo /mission_status
ros2 topic echo /deliveries_completed
```
 
The status goes through `GOING_TO_PICKUP`, then `PICKING UP parcel at depot`, then `GOING_TO_DELIVERY`, then `DELIVERING to red_house` (or whichever house is next).
 
### 7. Keep an eye on things
 
```bash
ros2 topic hz /robot_trail               # should be around 2 Hz
ros2 topic echo /score_detail            # the score breakdown
ros2 topic echo /coverage_percent        # how much of the map is explored
ros2 topic echo /detection_event         # what the camera just spotted
ros2 run rqt_image_view rqt_image_view   # pick /camera/image_raw
ros2 node list                           # everything that's running
```
 
### Just want to map?
 
If you only care about exploring and building a map, there's a lighter launch file. It starts Gazebo, the bridge, SLAM Toolbox, and RViz, and leaves out the mission, scoring, detection, and obstacle nodes. It also doesn't bridge the camera.
 
```bash
ros2 launch robopostman slam_only.launch.py
```
 
## Delivery houses
 
The four houses live in `config/waypoints.yaml`, in map-frame meters. To move one or add another, edit that file and rebuild.
 
| House | x | y |
|-------|------|------|
| red_house | 10.0 | 5.5 |
| blue_house | -10.0 | 5.5 |
| green_house | 10.0 | -5.5 |
| yellow_house | -10.0 | -5.5 |
 
## Obstacles and scoring
 
Each obstacle has its own shape and color, and that color is what the camera detector keys on.
 
| What | Looks like | Effect |
|------|------------|--------|
| Dog | Orange box | Penalty if you hit it |
| Pothole | Yellow flat disc | Penalty if you hit it |
| Coin | Green disc | +20, and it disappears when you touch it |
| Fuel | Blue cylinder | +30 |
 
Finishing a delivery is worth 100 points, and every 1% of the map you explore adds 2 more. Put together:
 
```
score = deliveries × 100 + coins × 20 + fuel × 30 + 2 × (% map coverage)
```
 
Dog and pothole contacts subtract from that total.
 
## Topics and actions
 
Coming from Gazebo through the bridge:
 
| Topic | Type |
|-------|------|
| `/scan` | `sensor_msgs/msg/LaserScan` |
| `/odom` | `nav_msgs/msg/Odometry` |
| `/tf` | `tf2_msgs/msg/TFMessage` |
| `/clock` | `rosgraph_msgs/msg/Clock` |
| `/camera/image_raw` | `sensor_msgs/msg/Image` |
 
Going to Gazebo: `/cmd_vel` (`geometry_msgs/msg/Twist`).
 
Published by the custom nodes:
 
| Topic | What it carries |
|-------|-----------------|
| `/detection_event` | The type of obstacle the camera just saw, as a string (e.g. `coin`) |
| `/mode_switch` | Command in: `manual` or `auto` |
| `/robot_mode` | Current mode: `MANUAL` or `AUTONOMOUS` |
| `/mission_status` | Where the robot is in the delivery cycle |
| `/deliveries_completed` | How many deliveries are done |
| `/coverage_percent` | Share of the map explored so far |
| `/score_detail` | The score broken down by category |
| `/robot_trail` | The path the robot has followed, published at about 2 Hz |
 
Navigation goals go through the `/navigate_to_pose` action (`nav2_msgs/action/NavigateToPose`). The `map` to `odom` transform comes from SLAM Toolbox, and there's a snapshot of the full TF tree in the repo as `frames_2026-05-18_19.54.07.pdf`.
 
## Project layout
 
```
robopostman/
├── src/robopostman/
│   ├── config/
│   │   ├── nav2_params.yaml
│   │   ├── slam_toolbox_params.yaml
│   │   └── waypoints.yaml
│   ├── launch/
│   │   ├── robopostman.launch.py     # everything
│   │   └── slam_only.launch.py       # mapping only
│   ├── robopostman/                  # the Python nodes
│   │   ├── camera_detector.py
│   │   ├── keyboard_teleop.py
│   │   ├── mission_manager.py
│   │   ├── mode_switch_gui.py
│   │   ├── obstacle_spawner.py
│   │   └── scoring_trail.py
│   ├── rviz/robopostman.rviz
│   ├── urdf/robopostman.urdf
│   ├── worlds/neighborhood.sdf
│   ├── test/
│   ├── package.xml
│   ├── setup.cfg
│   └── setup.py
├── frames_2026-05-18_19.54.07.gv     # TF tree (Graphviz)
└── frames_2026-05-18_19.54.07.pdf    # TF tree (PDF)
```
 
## If something goes wrong
 
**Nav2 never becomes active.** Make sure you passed `use_sim_time:=true`, and that the main launch has had its full 15 seconds so the clock, TF, and map are available.
 
**The robot ignores the keyboard.** Check the `cmd_vel` remap, and make sure you're in manual mode with `ros2 topic echo /robot_mode`.
 
**It ignores Nav2 goals.** You're probably still in manual mode. Send `auto` to `/mode_switch`.
 
**The map is blank.** Drive a little. SLAM Toolbox only updates once the robot is moving and scanning.
 
**No image in rqt.** Pick `/camera/image_raw` from the dropdown. If you launched with `slam_only.launch.py`, the camera isn't bridged at all.
 
**The mission manager just sits there.** It starts 15 seconds after launch, and it needs Nav2 running before it can send the robot anywhere.
 
**Gazebo can't find the world.** `setup.py` installs everything in `worlds/*.sdf`, so check that `neighborhood.sdf` is there and run `colcon build` again.
 
## What's next
 
I plan to keep working on this. Things I'd like to try:
 
- Cleaning up the detection and navigation behavior
- More than one parcel and destination at a time
- Localizing on a saved map instead of mapping from scratch every run
- Smarter handling of moving or surprise obstacles
 
## Contributing
 
Issues and pull requests are welcome. If you're planning something bigger, open an issue first so we can talk it through.
 
## License
 
MIT License 2.0. See [LICENSE](MIT).
 
## About me
 
I'm Aarti Dashore. I built RoboPostman to learn how the ROS 2 navigation stack fits together end to end.
 
If the project helped you, a star on the repo is always appreciated.
