# eas_5022231236: Autonomous Patrol Robot (TurtleBot3 Burger, ROS 1 Noetic)

Final project (EAS) for building an autonomous patrol system for a TurtleBot3 Burger in the Gazebo world
`turtlebot3_house`. The robot builds a map (SLAM), localises itself (AMCL), visits a list of patrol points in
different rooms while avoiding obstacles, and returns to its start point, all without teleoperation during the mission.

- **Author:** Keindra Dante Hidayat (NRP 5022231236)
- **Demo video:** https://youtu.be/ohyk1mDmlGg
- **Platform:** Ubuntu 20.04, ROS 1 Noetic, Gazebo 11, `TURTLEBOT3_MODEL=burger`

## 1. What is in this repository

```
eas_5022231236/
├── CMakeLists.txt, package.xml
├── msg/ObstacleStatus.msg         custom message: nearest obstacle (distance, angle, level)
├── srv/StartPatrol.srv            custom service: start a patrol with a list of points
├── scripts/
│   ├── mission_manager.py         patrol sequence, goals to move_base via actionlib, result table
│   ├── safety_monitor.py          /scan -> /obstacle_status
│   ├── path_metrics.py            RViz path + patrol markers, mission metrics
│   ├── frontier_explorer.py       autonomous mapping (frontier exploration), used with gmapping
│   ├── analyze_pose.py            quaternion -> yaw, /odom vs /amcl_pose comparison and plot
│   └── check_points.py            offline check of the patrol points against the saved map
├── launch/
│   ├── patrol.launch              ONE command: localisation + navigation + mission nodes (+ RViz, + rosbag)
│   ├── auto_mapping.launch        gmapping + move_base + frontier_explorer (+ rosbag)
│   └── move_base_eas.launch       move_base with selectable local planner and smoother tuning
├── config/
│   ├── patrol_points.yaml         patrol points, start pose, home (edit here, no code change)
│   ├── move_base_tuning.yaml      planner and costmap tuning
│   └── trajectory_planner_params.yaml
├── maps/                          map.pgm, map.yaml (from gmapping)
├── bags/                          mapping.bag, mission.bag
└── docs/                          block diagram, rqt_graph, TF tree (frames.pdf)
```

## 2. System overview (Sense – Think – Act)

![block diagram](docs/block_diagram.png)

| Block | Runs on |
|---|---|
| Sensor / acquisition | LDS-01 LiDAR, wheel encoders, IMU (Gazebo plugins) → `/scan`, `/odom`, `/imu`, `/tf` |
| Perception | `safety_monitor` (→ `/obstacle_status`), `move_base` costmaps |
| Localisation | `map_server` + `amcl` (→ `/amcl_pose`, TF `map → odom`) |
| Planning | `move_base`: navfn global planner + local planner |
| Decision | `mission_manager` |
| Control / actuators | `move_base` → `/cmd_vel` → Gazebo differential drive |

### Nodes written for this project

| Node | Subscribes | Publishes | Service / action |
|---|---|---|---|
| `mission_manager` | `/obstacle_status`, `/amcl_pose` | `/mission_status`, `/initialpose` | serves `/start_patrol`; action client of `/move_base` |
| `safety_monitor` | `/scan` | `/obstacle_status` | – |
| `path_metrics` | `/amcl_pose`, `/odom`, `/obstacle_status` | `/robot_path`, `/patrol_markers` | – |
| `frontier_explorer` (mapping only) | `/map`, TF | `/frontier_markers` | action client of `/move_base` |

Why these communication types: topics for continuous sensor and state streams, a service for the one-shot
`/start_patrol` request, an action for navigation (long running, needs feedback, cancel and a result), and YAML
parameters for the patrol points so they can change without editing code.

Robot motion only goes through `/cmd_vel` produced by `move_base`. Teleop is not used during the patrol mission.

## 3. Installation

Requirements: Ubuntu 20.04 with ROS Noetic (desktop-full) and a catkin workspace.

```bash
# ROS packages
sudo apt update
sudo apt install -y ros-noetic-turtlebot3 ros-noetic-turtlebot3-simulations ros-noetic-turtlebot3-msgs \
  ros-noetic-turtlebot3-navigation ros-noetic-turtlebot3-slam ros-noetic-turtlebot3-bringup \
  ros-noetic-gmapping ros-noetic-amcl ros-noetic-move-base ros-noetic-map-server \
  ros-noetic-navfn ros-noetic-base-local-planner ros-noetic-dwa-local-planner \
  ros-noetic-teleop-twist-keyboard ros-noetic-rqt-graph \
  python3-pil python3-matplotlib python3-yaml python3-numpy

echo 'export TURTLEBOT3_MODEL=burger' >> ~/.bashrc
source ~/.bashrc

# Get the package (the folder name must stay eas_5022231236)
mkdir -p ~/catkin_ws/src && cd ~/catkin_ws/src
git clone https://github.com/dante011111/eas_5022231236.git
chmod +x eas_5022231236/scripts/*.py

# Build
cd ~/catkin_ws && catkin_make
echo 'source ~/catkin_ws/devel/setup.bash' >> ~/.bashrc
source ~/catkin_ws/devel/setup.bash
rospack find eas_5022231236        # must print the package path
```

## 4. How to run

Always **restart Gazebo before each run** so the robot starts at its spawn point with odometry at zero.
Use a separate terminal for each numbered block.

### 4.1 Mapping (SLAM with gmapping)

Option 1, autonomous (frontier exploration, no teleop):

```bash
# Terminal 1
roslaunch turtlebot3_gazebo turtlebot3_house.launch
# Terminal 2: gmapping + move_base + explorer + rosbag (bags/mapping.bag)
roslaunch eas_5022231236 auto_mapping.launch
# wait for "AUTONOMOUS MAPPING DONE", then Ctrl+C. The map is saved to maps/map.pgm and maps/map.yaml.
```

Useful arguments: `open_rviz:=false`, `max_time:=1500`, `max_speed:=0.25`, `particles:=30`, `record:=false`.

Option 2, teleop:

```bash
roslaunch turtlebot3_gazebo turtlebot3_house.launch                         # terminal 1
roslaunch turtlebot3_slam turtlebot3_slam.launch slam_methods:=gmapping     # terminal 2
cd ~/catkin_ws/src/eas_5022231236/bags && rosbag record -O mapping.bag /scan /odom /tf /tf_static   # terminal 3
roslaunch turtlebot3_teleop turtlebot3_teleop_key.launch                    # terminal 4
rosrun map_server map_saver -f ~/catkin_ws/src/eas_5022231236/maps/map      # terminal 5, when the map is complete
```

### 4.2 Patrol points

Edit `config/patrol_points.yaml`. All poses are in the `map` frame, yaw in radians.

```yaml
initial_pose: {x: 0.0, y: 0.0, yaw: 0.0}     # pose given to AMCL at start
home:         {x: 0.0, y: 0.0, yaw: 0.0}     # final destination (return to start)
goal_timeout: 150.0
intermediate_radius: 0.3                     # drive on once within 0.3 m of a point (0.0 = stop on every point)
patrol_points:
  - {name: P1, room: Living room, x: -4.05, y: 0.97, yaw: auto}   # auto = face the next point
```

To get coordinates, run step 4.3 with `autostart:=false`, use **Publish Point** in RViz on the middle of a room, and read
`rostopic echo -n 1 /clicked_point`. Check the points against the map without ROS:

```bash
python3 scripts/check_points.py --map maps/map.yaml --points config/patrol_points.yaml --out ~/points_check.png
```

If the robot appears in the wrong place in RViz, find its true start pose once (robot stays still) and copy it into
`initial_pose` and `home`:

```bash
rosservice call /global_localization
for i in $(seq 1 25); do rosservice call /request_nomotion_update; sleep 0.5; done
```

### 4.3 Autonomous patrol mission (one launch command)

```bash
# Terminal 1
roslaunch turtlebot3_gazebo turtlebot3_house.launch
# Terminal 2: localisation + navigation + RViz + all mission nodes + rosbag (bags/mission.bag)
roslaunch eas_5022231236 patrol.launch record:=true
```

The robot sends its initial pose to AMCL, visits the patrol points in order, and returns to the start point.
When `MISSION COMPLETE` is printed, press Ctrl+C once. In RViz, add `/robot_path` (Path) and `/patrol_markers`
(MarkerArray) to see the route and the points.

| Argument | Default | Meaning |
|---|---|---|
| `autostart` | `true` | start the mission automatically (`false` = wait for the service) |
| `record` | `false` | record `bags/mission.bag` (`/odom /amcl_pose /scan /cmd_vel /tf /tf_static`) |
| `open_rviz` | `true` | open RViz |
| `local_planner` | `trajectory` | `trajectory` or `dwa` |
| `map_file`, `points_file`, `bag_file` | package defaults | alternative map, points or bag path |

Start a patrol manually, with the YAML points or with your own list:

```bash
roslaunch eas_5022231236 patrol.launch autostart:=false record:=true
rosservice call /start_patrol "points: []"
rosservice call /start_patrol "points: [{x: -4.0, y: 1.0, theta: 0.0}, {x: -6.1, y: 3.7, theta: 1.57}]"
```

Outputs: `bags/mission.bag`, a result table `logs/mission_result_*.csv` (point, room, x, y, status, reached YES/NO,
time, closest obstacle) and `logs/metrics.txt` (duration, path length, closest obstacle).

### 4.4 Pose analysis (quaternion → yaw, trajectory plot)

```bash
rosrun eas_5022231236 analyze_pose.py \
  --bag ~/catkin_ws/src/eas_5022231236/bags/mission.bag \
  --map ~/catkin_ws/src/eas_5022231236/maps/map.yaml --out ~/eas_q5 --samples 5
```

It writes `yaw_table.csv` (manual formula vs `tf.transformations.euler_from_quaternion` vs `/amcl_pose`),
`trajectory_odom_vs_amcl.png` (`/odom` and `/amcl_pose` over the map) and `drift_stats.txt`.
Add `--align` if the odometry did not start at the map origin.

The yaw formula used: `θ = atan2( 2(wz + xy), 1 − 2(y² + z²) )`, which is `2·atan2(z, w)` for a planar robot.

### 4.5 Architecture figures

```bash
rosrun rqt_graph rqt_graph          # while the mission runs
cd docs && rosrun tf view_frames    # writes frames.pdf
```

## 5. Results

| Item | Result |
|---|---|
| Map | `maps/map.pgm`, `maps/map.yaml` |
| Patrol points reached | <e.g. 5 / 5 including return to start> |
| Mission duration | <from logs/metrics.txt> |
| Demo video | <YouTube link> |

## 6. Troubleshooting

| Problem | Fix |
|---|---|
| `No module named eas_5022231236.msg` | `source ~/catkin_ws/devel/setup.bash` after `catkin_make`; the folder must be named `eas_5022231236` |
| `Permission denied` on a script | `chmod +x ~/catkin_ws/src/eas_5022231236/scripts/*.py` |
| `TURTLEBOT3_MODEL` error | `export TURTLEBOT3_MODEL=burger` |
| `Failed to create ... DWAPlannerROS` | install `ros-noetic-dwa-local-planner`, or keep the default `local_planner:=trajectory` |
| RViz shows only the map, warnings about `base_footprint` to `map` | AMCL has no pose or the robot TF is missing: check that `mission_manager` printed `AMCL localised.` |
| Robot in RViz is not where it is in Gazebo | run the global localization commands in 4.2 and update `initial_pose` and `home` |
| Goals abort | the point is too close to a wall: run `check_points.py` and move it to the room centre |
| Everything is slow | `pkill gzclient`, use `open_rviz:=false`, close other applications |

## 7. Rules followed

- All mission nodes are written by the author; standard packages (`turtlebot3_*`, `gmapping`, `amcl`, `move_base`, `map_server`) are used as allowed.
- The whole navigation and mission system starts with one `roslaunch` command (Gazebo and RViz may run separately).
- Robot motion goes only through `/cmd_vel` from the system; teleop is allowed only in the mapping stage and is optional here.
