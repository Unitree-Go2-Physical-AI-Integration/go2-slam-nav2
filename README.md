# go2-slam-nav2

Mapping and navigation on a Unitree Go2 EDU with ROS 2 Foxy. A Hesai XT-16 provides the point cloud for SLAM Toolbox. AMCL localizes the robot on the saved map, and Nav2 plans and follows goals. The rosbridge relay connects RViz on a laptop to the robot.

![ROS 2 Foxy](https://img.shields.io/badge/ROS%202-Foxy-22314E?logo=ros)
![Python 3.8](https://img.shields.io/badge/Python-3.8-3776AB?logo=python&logoColor=white)
![Unitree Go2 EDU](https://img.shields.io/badge/Robot-Unitree%20Go2%20EDU-black)
![Hesai XT-16](https://img.shields.io/badge/LiDAR-Hesai%20XT--16-orange)

<p align="center">
  <img src="docs/media/slam_full_floor_map.png" alt="Full 15th-floor occupancy grid built by the Go2" width="54%">
  <img src="docs/media/go2_with_xt16.jpg" alt="Unitree Go2 EDU with a Hesai XT-16 LiDAR" width="40%">
</p>

[SLAM mapping on the real Go2](https://youtu.be/yUxL5dk9HRk) · [Voice navigation on the real Go2](https://youtu.be/5J1wU6w2iPk)

## Highlights

- **Sensor upgrade you can see in the map.** The first real maps used the Go2's built-in L1 LiDAR: corners were soft and long walls drifted. Switching to the Hesai XT-16 (`hesai_ros_driver`, `/lidar_points`, frame `hesai_lidar`) gave straighter walls, sharper corners and repeated passes that line up (comparison below).
- **Tuned 3D→2D scan conversion.** `pointcloud_to_laserscan` takes a ±5 cm slice around the sensor plane in the `hesai_lidar` frame, with 0.5° bins over 360° and a 0.25–12 m range. A tight 0.05 s TF tolerance stops the scan from smearing while the robot walks.
- **SLAM Toolbox settings for a legged robot.** `async_slam_toolbox_node` uses the Ceres solver at 5 cm resolution. Small travel thresholds (0.08 m / 0.10 rad) keep the scan matcher updated. Loop closure is stricter than in the earlier `slam_params_go2.yaml` (chain size 15 vs 10, coarse/fine response 0.45/0.55 vs 0.35/0.45, search distance 2 m vs 3 m), which reduces map snapping.
- **TF fixes that unblocked the pipeline.** `odom_to_tf` re-publishes `/utlidar/robot_odom` as `odom → base_link` at 20 Hz. It stamps each transform with the host clock to match sensor timestamps and avoid TF timeouts. A LowState → `/joint_states` bridge feeds `robot_state_publisher`, so RViz shows the full leg TF tree.
- **Conservative Nav2 for a quadruped.** DWB is capped at 0.25 m/s and 0.7 rad/s. The goal checker accepts 0.45 m / 0.60 rad to stop twitching at the goal. A lenient progress checker (0.25 m within 15 s) avoids false recoveries while the robot turns on the spot.
- **Restricted remote access.** `rosbridge_safe.yaml` whitelists the maps, costmaps, plans, `/goal_pose`, `/initialpose` and the voice topics. `/cmd_vel` is not on the list. On the laptop, `go2_rosbridge_rviz_relay.py` republishes these topics with RViz-compatible QoS (transient-local `/map` and `/tf_static`). It restores the `inf` ranges that JSON drops and can also serve a local `navigate_to_pose` action.

| Built-in L1 LiDAR (first real run) | Hesai XT-16 (live SLAM in RViz) |
|---|---|
| ![First map with the built-in L1 LiDAR](docs/media/slam_l1_first_run.png) | ![Live SLAM with the Hesai XT-16](docs/media/slam_realtime_rviz.png) |

## Architecture

```mermaid
flowchart LR
  subgraph Robot["Go2 EDU dock · ROS 2 Foxy · CycloneDDS"]
    HES["hesai_ros_driver"] -->|"/lidar_points"| P2L["pointcloud_to_laserscan"]
    ODOM["Go2 onboard odometry<br>/utlidar/robot_odom"] --> O2TF["odom_to_tf"]
    LOW["/lowstate"] --> JS["lowstate_to_joint_states"] -->|"/joint_states"| RSP["robot_state_publisher"]
    P2L -->|"/scan_raw (mapping)"| SLAM["slam_toolbox"]
    P2L -->|"/scan (navigation)"| AMCL["amcl"]
    SLAM -->|"save_map"| MAPS[("maps/*.pgm + .yaml")]
    MAPS --> MS["map_server"] --> AMCL
    AMCL -->|"map → odom"| NAV["Nav2: NavFn planner<br>DWB controller, BT navigator"]
    O2TF -->|"odom → base_link"| NAV
    NAV -->|"/cmd_vel"| BR["cmd_vel_unitree_bridge"] -->|"/api/sport/request"| GO2(("Go2 locomotion"))
    RB["rosbridge_websocket :9090"]
  end
  subgraph Laptop
    RELAY["go2_rosbridge_rviz_relay.py"] <-->|"WebSocket"| RB
    RELAY --> RVIZ["RViz2"]
    RVIZ -->|"/goal_pose, /initialpose"| RELAY
  end
```

- **Mapping mode** (`start_slam.sh`) starts the driver, scan conversion, TF publishers and SLAM Toolbox as separate processes. A single Foxy launch file caused DDS problems on the robot, so the script starts each node itself.
- **Navigation mode** (`start_navigation.sh`) loads a saved map and starts `map_server` and AMCL. It then includes `nav2_bringup/navigation_launch.py` with `config/go2_nav2_params.yaml`. It refuses to start while `slam_toolbox` is running, so two `map → odom` publishers never compete.
- Both scripts bind CycloneDDS to one network interface (`eth0` if present). This made topic flow between the Go2 and the dock predictable.
- `cmd_vel_unitree_bridge` converts `/cmd_vel` into Unitree sport `Move` requests. Its source is in [go2-scratch-bridge](https://github.com/Unitree-Go2-Physical-AI-Integration/go2-scratch-bridge).

<p align="center"><img src="docs/media/slam_dataflow_diagram.png" alt="SLAM data flow on the Go2" width="70%"></p>

## Navigation in practice

| AMCL localized on the saved map | Global and local costmaps | Planned path to a goal |
|---|---|---|
| ![Localized with AMCL](docs/media/nav_localized_amcl.jpg) | ![Costmaps in RViz](docs/media/nav_costmap_rviz.jpg) | ![Nav2 planned path](docs/media/nav_planned_path.jpg) |

## Hardware & software

| | |
|---|---|
| Robot | Unitree Go2 EDU with its NVIDIA Jetson expansion dock |
| LiDAR | Hesai XT-16 for mapping and navigation; built-in Unitree L1 for the first trials |
| Odometry | Go2 onboard estimate on `/utlidar/robot_odom` |
| OS / ROS | Ubuntu 20.04, ROS 2 Foxy, `rmw_cyclonedds_cpp` |
| Key packages | `slam_toolbox`, `nav2_bringup`, `pointcloud_to_laserscan`, `robot_state_publisher`, `rosbridge_server`, [HesaiLidar_ROS_2.0](https://github.com/HesaiTechnology/HesaiLidar_ROS_2.0), [unitree_ros2](https://github.com/unitreerobotics/unitree_ros2) (`unitree_go` messages) |
| Laptop | ROS 2 Foxy with RViz2, Python `websockets` |

## Quick start

The launch files expect the repository at `~/SLAM` on the robot.

**1. Build (on the robot)**

```bash
git clone --recurse-submodules https://github.com/Unitree-Go2-Physical-AI-Integration/go2-slam-nav2.git ~/SLAM
cd ~/SLAM
source /opt/ros/foxy/setup.bash
(cd xt16_ws && colcon build --symlink-install)     # Hesai driver; set the LiDAR address in its config
colcon build --symlink-install --base-paths src    # go2_mapping
```

The robot also needs `unitree_ros2` (CycloneDDS workspace at `~/unitree_ros2/cyclonedds_ws`) and the `cmd_vel_unitree_bridge` package.

**2. Map a floor**

```bash
./stop_all.sh
./start_slam.sh                    # driver + scan conversion + TF + SLAM Toolbox
./start_rosbridge.sh               # optional, second terminal, for the laptop view
# walk the robot through the space, then:
./save_current_map.sh floor15      # writes maps/floor15.pgm and maps/floor15.yaml
```

**3. Navigate on the saved map**

```bash
./stop_all.sh
./start_navigation.sh ~/SLAM/maps/floor15.yaml
./start_rosbridge.sh               # second terminal
```

**4. View and send goals from a laptop**

```bash
source /opt/ros/foxy/setup.bash && pip3 install websockets
export ROSBRIDGE_URL=ws://<ROBOT_IP>:9090
python3 go2_rosbridge_rviz_relay.py --prefix '' --nav-minimal --enable-nav2-action-proxy
rviz2 -d rviz/go2_navigation_visualization.rviz   # "2D Pose Estimate" first, then "2D Goal Pose"
```

For the SLAM view, relay `/tf,/tf_static,/map,/scan_raw,/utlidar/robot_odom` with `--topics` and `--topic-types`, then open `rviz/go2_slam_visualization.rviz`. To record named locations, `ros2 run go2_mapping rviz_click_logger` prints the x, y and yaw of every point or goal clicked in RViz.

## Configuration

| Parameter | Value | File |
|---|---|---|
| Scan slice height | `min_height -0.05`, `max_height 0.05` (m, `hesai_lidar` frame) | `config/pointcloud_to_laserscan.yaml` |
| Scan bins / range | `angle_increment 0.00872665` (0.5°), `range_min 0.25`, `range_max 12.0` | same |
| SLAM map | `resolution 0.05`, `map_update_interval 1.0`, `transform_publish_period 0.02` | `config/slam_params.yaml` |
| SLAM motion thresholds | `minimum_travel_distance 0.08`, `minimum_travel_heading 0.10` | same |
| Loop closure | `loop_search_maximum_distance 2.0`, `loop_match_minimum_chain_size 15`, response 0.45 / 0.55 | same |
| AMCL | 300–2500 particles, `likelihood_field`, `max_beams 60`, update every 0.10 m / 0.10 rad | `config/go2_nav2_params.yaml` |
| Planner | `nav2_navfn_planner/NavfnPlanner` (Dijkstra), `allow_unknown true`, tolerance 0.5 m | same |
| Controller | `dwb_core::DWBLocalPlanner` at 20 Hz, `max_vel_x 0.25`, `max_vel_theta 0.7`, `max_vel_y 0.0` | same |
| Goal tolerance | `xy_goal_tolerance 0.45`, `yaw_goal_tolerance 0.60` | same |
| Costmaps | global: static + obstacle + inflation 0.50 m; local: 4 × 4 m rolling window, inflation 0.45 m; 5 cm cells | same |
| Recoveries / BT | spin, backup, wait; `navigate_w_replanning_and_recovery.xml` | same |
| LiDAR mount | `base_link → hesai_lidar` = (0.15, 0, 0.12) m, or `velodyne → hesai_lidar` identity when `go2_description/robot_VLP.xacro` is installed | `start_slam.sh`, `go2_navigation.launch.py` |
| `ROSBRIDGE_URL` | `ws://192.168.123.18:9090` | `go2_rosbridge_rviz_relay.py` |

## Repository layout

```
├── start_slam.sh, start_navigation.sh      # bring-up for mapping and navigation modes
├── start_rosbridge.sh, rosbridge_safe.yaml  # rosbridge with a topic whitelist
├── save_current_map.sh, stop_all.sh, check_recoveries_costmap_topic.sh
├── go2_rosbridge_rviz_relay.py             # laptop-side rosbridge → local ROS 2 relay for RViz
├── src/go2_mapping/                        # ROS 2 package
│   ├── config/                             # slam_params, go2_nav2_params, pointcloud_to_laserscan
│   ├── launch/                             # go2_navigation, go2_mapping, go2_bridge
│   ├── go2_mapping/                        # odom_to_tf, goal_pose_relay, rviz_click_logger
│   └── scripts/save_map.py                 # calls /slam_toolbox/save_map
├── noneed/lowstate_to_joint_states*.py     # /lowstate → /joint_states (used by the start scripts)
├── maps/                                   # saved occupancy grids (floor15_2 = full 15th floor)
├── rviz/                                   # RViz configs for SLAM and navigation
├── GO2_URDF/                               # Unitree go2_description (fallback robot model)
└── xt16_ws/src/HesaiLidar_ROS_2.0          # Hesai driver (upstream)
```

## Limitations & next steps

- No robot footprint is set, so the costmaps use Nav2's default radius and clearance comes only from the 0.45–0.50 m inflation. A real Go2 footprint polygon is the next fix.
- The controller treats the Go2 as forward-only (`min_vel_x 0`, `max_vel_y 0`). It does not use the robot's sideways walking.
- `odom_to_tf` re-stamps odometry with the host clock. This hides clock offsets but adds a small timing error at speed.
- AMCL random-particle recovery is off (`recovery_alpha_* 0.0`), and the initial pose is set by hand in RViz.
- Glass partitions in the office return unreliable LiDAR hits, so some structures behind glass appear in the map.
- The relay's `navigate_to_pose` proxy reports success as soon as the goal is forwarded, and cancels are not passed to the robot.
- The launch files assume the repo lives at `~/SLAM`. The cmd_vel bridge, `unitree_ros2` and the optional `go2_description` workspace are external. ROS 2 Foxy is end-of-life, so porting to Humble is the natural next step.

## Related projects

- [go2-gazebo-slam](https://github.com/Unitree-Go2-Physical-AI-Integration/go2-gazebo-slam): phase 1, the SLAM pipeline in Gazebo with CHAMP ([video](https://youtu.be/83wQdtlGvSc))
- [go2-voice-nav](https://github.com/Unitree-Go2-Physical-AI-Integration/go2-voice-nav): voice commands → Nav2 goals over this repo's rosbridge
- [go2-visitor-assistant](https://github.com/Unitree-Go2-Physical-AI-Integration/go2-visitor-assistant): reception agent that escorts visitors with this navigation stack
- [go2-react-controller](https://github.com/Unitree-Go2-Physical-AI-Integration/go2-react-controller) · [go2-scratch-bridge](https://github.com/Unitree-Go2-Physical-AI-Integration/go2-scratch-bridge)
- Articles: [From Simulation to Reality: SLAM-Based Mapping with the Unitree Go2 EDU](https://medium.com/@sahaseashangalle/from-simulation-to-reality-slam-based-mapping-with-the-unitree-go2-edu-3d77af8b30df) · [From Mapping to Movement: Nav2 Navigation and AI-Agent Control on the Unitree Go2 EDU](https://medium.com/@sahaseashangalle/from-mapping-to-movement-nav2-navigation-and-ai-agent-control-on-the-unitree-go2-edu-e37041259d08)

<p align="center"><img src="docs/media/floor15_environment.jpg" alt="The 15th-floor office where the maps were built" width="60%"></p>

## Credits

Built by Sahas Eashan and Jeewantha Sadaruwan during their Robotics Engineering internship at WSO2 (now Choreo Labs), 2025–26.

## License

Apache-2.0, see [LICENSE](LICENSE). Third-party code keeps its own license: the Hesai driver in `xt16_ws/src/HesaiLidar_ROS_2.0` (BSD-3-Clause, Hesai Technology) and the robot model in `GO2_URDF/` (Unitree `go2_description` from [unitree_ros](https://github.com/unitreerobotics/unitree_ros), BSD-3-Clause).
