# Swarm UGV: multi-robot exploration and mapping

My graduation thesis at VNU-IS. Two small differential-drive robots explore an unknown indoor room by themselves, build one shared map and split the frontiers between them. Everything runs on ROS2 Humble: SLAM Toolbox for mapping, Nav2 for navigation, and nodes I wrote for frontier allocation, map merging, filtering the other robot out of the scans and traffic management.

## System

```
Robot 1 (Jetson Nano)                  PC (laptop, Docker)                          Robot 2 (Jetson Nano)
RPLIDAR A1 -> scan_correct ─/robot1/scan─▶ robot_scan_filter ◀─/robot2/scan─ scan_correct <- RPLIDAR A1
Arduino <-> base_driver ─/robot1/odom, TF─▶ slam_toolbox ×2 -> /robot1/map, /robot2/map ◀─ base_driver <-> Arduino
                                         merge_maps (start poses + ICP) -> /map
                                         frontier_allocator (Hungarian) -> goals
Nav2 (configuration E) ◀───── goals ───── Nav2 ×2 (configuration D) ───── goals ─────▶ Nav2 (configuration E)
```

All machines run ROS2 in Docker with `--network host` and talk over Wi-Fi with CycloneDDS (unicast peer list, `code/pc/make_cyclonedds.sh`). Each robot has its own namespace (`/robot1`, `/robot2`) and frame prefix (`robot1/odom`, `robot1/base_link`, ...).

I measured two setups. In configuration D, Nav2 runs on the laptop for both robots. In configuration E, Nav2 runs on each Jetson (`start_swarm.sh robotN nav2`), so the control loop no longer goes over Wi-Fi twice, and `traffic_manager.py` on the laptop makes one robot slow down or back up when the two would meet. Both use the same Nav2 parameters. Getting those right took a few rounds: with the default `BaseObstacle` critic DWB only checks the centre of the robot, so the wheels kept clipping boxes. I switched to `ObstacleFootprint`, raised the global `robot_radius` to 0.20 m and inflation to 0.40 m, allowed slow reversing (`min_vel_x` −0.08) and raised `acc_lim_theta` to 3.5, because with 1.5 DWB never sampled a turn rate above the motors' dead band (about 0.3 rad/s) and the robot sat still instead of rotating. The configuration D runs used the straight-line cost in the allocator (`path_cost:=false cross_penalty:=0.0` in the current code).

## Results

Real robots, one room of about 23 m² (tape-measured floor plan in `eval/plan5.json`), configuration D, 3 runs per setup, mean ± standard deviation:

| | 1 robot | 2 robots |
| --- | --- | --- |
| Time to 20 / 21 / 22 m² mapped | 74 / 80 / 134 s | 30 / 35 / 39 s |
| Total exploration time | 237 ± 59 s | 147 ± 22 s |
| Distance driven (all robots) | 15.9 ± 1.3 m | 23.9 ± 3.9 m |
| Map RMSE vs floor plan † | 5.73 ± 0.27 cm | 6.18 ± 0.34 cm |
| Map completeness (walls within 5 cm) † | 79.4 ± 1.0 % | 84.3 ± 2.4 % |
| Collisions | 0 | 0 |

Two robots reached 21 m² 2.26 times faster (Welch's t-test, p = 0.02; p = 0.006 at 20 m² and 0.013 at 22 m²).

† Computed with `eval/map_vs_plan.py` against a version of `plan5.json` that contained a partition wall which does not exist (removed on 13/12/2026). These two rows are being recomputed with the corrected plan.

The merged map is slightly less accurate than a single robot's map because two LiDARs with different errors draw the same walls. Two robots drive 50 % more in total because they overlap a lot in a small room.

Configuration E (Nav2 on the robots + traffic_manager), 2 robots, one valid run so far (`swarm_et4`): 20 / 21 / 22 m² reached at 52 / 54 / 62 s, distance 24.05 m. traffic_manager logs (`example/results/real/traffic_swarm_et*.txt`): minimum distance between the robots 0.40 m in et2 (2 yields, 3.8 s + 1.0 s), no deadlock and no back-up manoeuvre in any run.

The RPLIDAR A1 overestimates distance more and more with range (+31 cm at 3.5 m on robot 1). Correcting each beam with a triangulation model, `r = r_L / (1 + c·r_L)`, fitted on 7 tape-measured points (`scan_correct.py`, c = 0.02272 m⁻¹ on robot 1; robot 2's LiDAR only has a constant offset of about −1.6 cm, so c = 0), brought the single-robot map RMSE from 12.72 cm down to 5.29 cm.

Example maps:

| One robot (`map_r2`) | Two robots, merged (`map_swarm_et4`, configuration E) |
| --- | --- |
| ![1 robot](example/maps/map_r2.png) | ![2 robots](example/maps/map_swarm_et4.png) |

### Simulation with 1, 2 and 3 robots

I also ran the system in Gazebo on a larger map (~280 m²) to see how it scales. One run per setup; logs in `example/results/` (`explore_*.csv`: mapped area, frontiers, active robots; `eval_*.csv`: ground-truth vs estimated pose). The simulation launch files and world are not in this repository yet, and `swarm_pc.launch.py` as published only accepts `robot1` and `robot2`.

| Robots | Time to 90 % of the map | Exploration finished (`done`) | End of log | Pose error, mean (max) |
| --- | --- | --- | --- | --- |
| 1 | 174 s | 534 s | 684 s | 3.2 cm (13 cm) |
| 2 | 74 s | 262 s | 400 s | 4.6 cm (17 cm) |
| 3 | 66 s | 184 s | 308 s | 4.5 cm (39 cm) |

Times are counted from the first log line (t = 22 s in the logs). Going from 2 to 3 robots helps much less than going from 1 to 2. My guess is that the robots start close together and cover the same areas early on.

| Explored area over time | Pose error over time |
| --- | --- |
| ![coverage](example/results/coverage.png) | ![error](example/results/error.png) |

## Hardware

Each robot: Jetson Nano, Arduino Uno, RPLIDAR A1, 2× JGB37-520 motors with encoders (2024 counts/rev), L298N driver, 3S 18650 pack. Frame 227 × 180 mm, max speed about 0.2 m/s.

The Arduino runs a 20 Hz wheel PID with feed-forward and an extra term on accumulated encoder error, which keeps the robot driving straight (rotation error < 0.6 % over 720°). It stops the motors if no command arrives for 0.5 s. The Jetson computes odometry and publishes `/robotN/odom` and the scan.

The two robots are built the same way but did not behave the same. Robot 1 uses wheel radius 0.0425 m and wheel base 0.242 m (calibrated by spinning it 720° and reading the odometry), and its LiDAR needs the correction above. Robot 2 uses 0.0418 m and 0.2369 m, and its LiDAR only has a constant offset of about −1.6 cm, so c = 0 there. Its left motor runs reversed and it needed different feed-forward values, so it has its own firmware (`code/arduino/robot2_base.ino`).

## Code

```
code/
  arduino/   robot1_base.ino, robot2_base.ino: wheel PID, serial protocol with the Jetson
  jetson/    base_driver.py (cmd_vel <-> wheel rpm, odometry), scan_correct.py (LiDAR range correction)
             bringup_multi.launch.py + start_swarm.sh (swarm, namespaced), bringup.launch.py + start_robot.sh
             (one robot without namespace, for calibration), build_nav2.sh (Nav2 for configuration E),
             cmd_vel_timing.py, test_straight.py, Dockerfile, 99-robot.rules
  pc/        swarm_pc.launch.py, merge_maps.py, frontier_allocator.py, robot_scan_filter.py,
             traffic_manager.py, path_reservation.py, robot_markers.py, swarm.rviz,
             slam_params.yaml, nav2_params.yaml, make_cyclonedds.sh, pc_ros.sh, Dockerfile
eval/        explore_metrics_multi.py (logs mapped area over time), map_vs_plan.py + plan5.json (map vs
             tape-measured floor plan), plot_results.py (all result figures and tables), make_flowcharts.py
tools/       sync_from_lab.sh: copies the files used in the experiments from the PC and robots into the repo
example/     maps/ example maps, results/ simulation logs and plots, results/real/ logs of the real runs
```

- `frontier_allocator.py`: finds frontier clusters on the shared map, splits long ones with k-means, keeps only points at least 0.20 m from obstacles, and assigns them to robots with the Hungarian algorithm (cost = path length from Nav2's planner minus a bonus for cluster size, plus a penalty if two paths cross). Stops when the mapped area grows by less than 0.2 m² in 60 s, then sends every robot back to its start.
- `merge_maps.py`: puts each robot's map into a common frame from the tape-measured start poses, then refines robot 2's offset with ICP (Kabsch/SVD) every 5 s, at most 5 cm / 1.5° per step and only when at least 60 % of the wall cells match.
- `robot_scan_filter.py`: removes the beams that hit the other robot (radius 0.40 m) before they reach SLAM, otherwise each robot draws the other one into the map. Nav2 still uses the raw scan so it can avoid the other robot.
- `traffic_manager.py` (configuration E): predicts both robots 2.5 s ahead along their Nav2 paths; if they would come closer than 0.60 m the robot with more path left slows to 3 % for up to 8 s; if both are stuck closer than 0.9 m for 4 s, the lower-priority robot backs up 0.3 m.

## Running it

### 1. Install the files

Robots (Jetson, user `jetson` / `jetson1`):

```bash
mkdir -p ~/ros2_ws/launch
cp code/jetson/base_driver.py code/jetson/scan_correct.py ~/ros2_ws/
cp code/jetson/bringup_multi.launch.py ~/ros2_ws/launch/
cp code/jetson/start_swarm.sh ~/ && chmod +x ~/start_swarm.sh
cp code/pc/nav2_params.yaml ~/ros2_ws/                  # only for configuration E
sudo cp code/jetson/99-robot.rules /etc/udev/rules.d/  # edit the Arduino serial for each robot first
cd code/jetson && docker build -t robot:humble .
bash build_nav2.sh                                      # only for configuration E: builds Nav2 into ~/nav2_ws (2-4 h)
```

Flash `code/arduino/robot1_base.ino` or `robot2_base.ino` to each robot's Arduino.

PC:

```bash
mkdir -p ~/maps && cp code/pc/* eval/*.py eval/plan5.json ~/maps/
cd code/pc && docker build -t pc:humble .
bash ~/maps/make_cyclonedds.sh jetson@<IP robot 1> jetson1@<IP robot 2>   # again after every network change
```

### 2. Start the robots

On each robot (inside `tmux`, so the robot keeps running if SSH drops):

```bash
~/start_swarm.sh robot1          # configuration D (Nav2 on the PC)
~/start_swarm.sh robot1 nav2     # configuration E (Nav2 on the robot)
```

Same with `robot2` on the second robot.

### 3. Start the PC side

```bash
bash ~/maps/pc_ros.sh                                       # opens the ROS2 container
ros2 launch /maps/swarm_pc.launch.py r2_x:=0.0 r2_y:=1.20 r2_yaw:=0.0            # configuration D
ros2 launch /maps/swarm_pc.launch.py r2_x:=0.0 r2_y:=1.20 r2_yaw:=0.0 nav2:=false # configuration E
python3 /maps/explore_metrics_multi.py --ros-args -p robots:="['robot1','robot2']" -p tag:=swarm_d1
python3 /maps/traffic_manager.py --ros-args -p robots:="['robot1','robot2']" -p tag:=swarm_e1   # configuration E
python3 /maps/frontier_allocator.py --ros-args -p robots:="['robot1','robot2']"
```

`r2_x`, `r2_y`, `r2_yaw` are robot 2's start pose relative to robot 1, measured with a tape. For a single robot use `robots:=robot1` and `-p robots:="['robot1']"`.

### 4. Evaluate

```bash
ros2 run nav2_map_server map_saver_cli -f ~/maps/map_swarm_d1        # save the merged map at the end
python3 eval/map_vs_plan.py eval/plan5.json ~/maps/map_swarm_d1.yaml --png
python3 eval/plot_results.py --data ~/maps --out figures --plan eval/plan5.json --maps "$HOME/maps/map_swarm_*.yaml"
```

Nguyen Duc Thinh
