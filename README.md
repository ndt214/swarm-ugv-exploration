# Swarm UGV: multi-robot exploration and mapping

My graduation thesis at VNU-IS. Two small differential-drive robots explore an unknown indoor room by themselves, build one shared map and split the frontiers between them. Everything runs on ROS2 Humble: SLAM Toolbox for mapping, Nav2 for navigation, and nodes I wrote for frontier allocation, map merging, filtering the other robot out of the scans and traffic management.

## System

```
Robot 1 (Jetson Nano)                        PC (laptop, Docker)                        Robot 2 (Jetson Nano)
RPLIDAR A1 -> scan_correct ─/robot1/scan──▶ robot_scan_filter ◀──/robot2/scan─ scan_correct <- RPLIDAR A1
Arduino <-> base_driver ─/robot1/odom, TF─▶ slam_toolbox ×2 -> /robot1/map, /robot2/map ◀─ base_driver <-> Arduino
                                            merge_maps (start poses + ICP) -> /map
Nav2 (NavFn + DWB) ◀───── goals ───────── frontier_allocator (Hungarian) ───── goals ─────▶ Nav2 (NavFn + DWB)
                   ◀── speed limit / back up ── traffic_manager ── speed limit / back up ──▶
```

Each robot runs its own Nav2 on the Jetson (`start_swarm.sh robotN nav2`), so the loop scan → costmap → DWB → cmd_vel → motors stays on the robot and does not go over Wi-Fi. The laptop runs one SLAM Toolbox per robot, merges the two maps, assigns frontiers and runs `traffic_manager.py`, which makes one robot slow down or back up when the two would meet.

All machines run ROS2 in Docker with `--network host` and talk over Wi-Fi with CycloneDDS (unicast peer list, `code/pc/make_cyclonedds.sh`). Each robot has its own namespace (`/robot1`, `/robot2`) and frame prefix (`robot1/odom`, `robot1/base_link`, ...). Clocks are synced with chrony (both robots within ±1.2 ms of the laptop).

Getting Nav2 right on these small robots took a few rounds. With the default `BaseObstacle` critic DWB only checks the centre of the robot, so the wheels kept clipping boxes. I switched to `ObstacleFootprint`, raised the global `robot_radius` to 0.20 m and inflation to 0.40 m, allowed slow reversing (`min_vel_x` −0.08) and raised `acc_lim_theta` to 3.5, because with 1.5 DWB never sampled a turn rate above the motors' dead band (about 0.3 rad/s) and the robot sat still instead of rotating.

## Results

Two robots, one room of about 23 m² (tape-measured floor plan in `eval/plan5.json`), run `swarm_et4`:

| | |
| --- | --- |
| Mapped area at the end | 23.1 m² |
| 20 / 21 / 22 m² mapped after | 52 / 54 / 62 s |
| 90 / 95 / 99 % of the final area after | 52 / 60 / 130 s |
| Distance driven (both robots) | 24.05 m |
| Map RMSE vs floor plan | 6.21 cm |
| Map completeness (walls within 5 cm) | 87.7 % |
| Wall points more than 15 cm off | 4.1 % |
| Room width on the map | 4.115 m (tape: 4.098 m, +0.4 %) |

![Merged map on the floor plan](example/maps/map_et4_on_plan.png)

Drawn with `eval/maps_on_plan.py`; the numbers come from `eval/map_vs_plan.py`.

traffic_manager over three runs (`example/results/real/traffic_swarm_et*.txt`): in et2 the robots came within 0.40 m once and one of them yielded twice (3.8 s and 1.0 s). In et3 and et4 they never got closer than the 1.20 m they started apart, so it had nothing to do. No deadlock and no back-up manoeuvre in any run.

Only et4 counts for the map and timing numbers: et2 still ran with older Nav2 parameters, and in et3 robot 2's SLAM jumped and broke the merged map. One run is not enough for a mean, and I have not run a single robot with this setup yet, so this README does not claim a speed-up of two robots over one.

The RPLIDAR A1 overestimates distance more and more with range (+31 cm at 3.5 m on robot 1). Correcting each beam with a triangulation model, `r = r_L / (1 + c·r_L)`, fitted on 7 tape-measured points (`scan_correct.py`, c = 0.02272 m⁻¹ on robot 1), brought the single-robot map RMSE from 12.72 cm down to 5.29 cm.

## Hardware

Each robot: Jetson Nano, Arduino Uno, RPLIDAR A1, 2× JGB37-520 motors with encoders (2024 counts/rev), L298N driver, 3S 18650 pack. Frame 227 × 180 mm, max speed about 0.2 m/s.

The Arduino runs a 20 Hz wheel PID with feed-forward and an extra term on accumulated encoder error, which keeps the robot driving straight (rotation error < 0.6 % over 720°). It stops the motors if no command arrives for 0.5 s. The Jetson computes odometry and publishes `/robotN/odom` and the scan.

The two robots are built the same way but did not behave the same. Robot 1 uses wheel radius 0.0425 m and wheel base 0.242 m (calibrated by spinning it 720° and reading the odometry), and its LiDAR needs the correction above. Robot 2 uses 0.0418 m and 0.2369 m, and its LiDAR only has a constant offset of about −1.6 cm, so c = 0 there. Its left motor runs reversed and it needed different feed-forward values, so it has its own firmware (`code/arduino/robot2_base.ino`). Its Arduino and LiDAR adapter also use different USB chips, hence the two blocks in `99-robot.rules`.

## Code

```
code/
  arduino/   robot1_base.ino, robot2_base.ino: wheel PID, serial protocol with the Jetson
  jetson/    base_driver.py (cmd_vel <-> wheel rpm, odometry), scan_correct.py (LiDAR range correction)
             bringup_multi.launch.py + start_swarm.sh (sensors, driver and Nav2 on the robot),
             build_nav2.sh (builds Nav2 on the Jetson), bringup.launch.py + start_robot.sh
             (one robot without namespace, for calibration), cmd_vel_timing.py, test_straight.py,
             Dockerfile, 99-robot.rules
  pc/        swarm_pc.launch.py, merge_maps.py, frontier_allocator.py, robot_scan_filter.py,
             traffic_manager.py, path_reservation.py, robot_markers.py, swarm.rviz,
             slam_params.yaml, nav2_params.yaml, make_cyclonedds.sh, pc_ros.sh, Dockerfile
eval/        explore_metrics_multi.py (logs mapped area over time), map_vs_plan.py + plan5.json (map vs
             tape-measured floor plan), maps_on_plan.py, plot_results.py, make_flowcharts.py
tools/       sync_from_lab.sh: copies the files used in the experiments from the PC and robots into the repo
example/     maps/ merged map and the figure above, results/real/ logs of the runs
```

- `frontier_allocator.py`: finds frontier clusters on the shared map, splits long ones with k-means, keeps only points at least 0.20 m from obstacles, and assigns them to robots with the Hungarian algorithm (cost = path length from Nav2's planner minus a bonus for cluster size, plus a penalty if two paths cross). Stops when the mapped area grows by less than 0.2 m² in 60 s, then sends every robot back to its start.
- `merge_maps.py`: puts each robot's map into a common frame from the tape-measured start poses, then refines robot 2's offset with ICP (Kabsch/SVD) every 5 s, at most 5 cm / 1.5° per step and only when at least 60 % of the wall cells match.
- `robot_scan_filter.py`: removes the beams that hit the other robot (radius 0.40 m) before they reach SLAM, otherwise each robot draws the other one into the map. Nav2 still uses the raw scan so it can avoid the other robot.
- `traffic_manager.py`: predicts both robots 2.5 s ahead along their Nav2 paths; if they would come closer than 0.60 m the robot with more path left slows to 3 % for up to 8 s; if both are stuck closer than 0.9 m for 4 s, the lower-priority robot backs up 0.3 m.

## Running it

### 1. Install the files

Robots (Jetson, user `jetson` / `jetson1`):

```bash
mkdir -p ~/ros2_ws/launch
cp code/jetson/base_driver.py code/jetson/scan_correct.py code/pc/nav2_params.yaml ~/ros2_ws/
cp code/jetson/bringup_multi.launch.py ~/ros2_ws/launch/
cp code/jetson/start_swarm.sh ~/ && chmod +x ~/start_swarm.sh
sudo cp code/jetson/99-robot.rules /etc/udev/rules.d/  # keep only this robot's block
cd code/jetson && docker build -t robot:humble .
bash build_nav2.sh                                      # builds Nav2 into ~/nav2_ws (1-2 h on a Nano)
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
~/start_swarm.sh robot1 nav2
```

Same with `robot2` on the second robot.

### 3. Start the PC side

```bash
bash ~/maps/pc_ros.sh                                       # opens the ROS2 container
ros2 launch /maps/swarm_pc.launch.py r2_x:=0.0 r2_y:=1.20 r2_yaw:=0.0 nav2:=false
python3 /maps/explore_metrics_multi.py --ros-args -p robots:="['robot1','robot2']" -p tag:=swarm_e1
python3 /maps/traffic_manager.py --ros-args -p robots:="['robot1','robot2']" -p tag:=swarm_e1
python3 /maps/frontier_allocator.py --ros-args -p robots:="['robot1','robot2']"
```

`r2_x`, `r2_y`, `r2_yaw` are robot 2's start pose relative to robot 1, measured with a tape.

### 4. Evaluate

```bash
ros2 run nav2_map_server map_saver_cli -f ~/maps/map_swarm_e1        # save the merged map at the end
python3 eval/map_vs_plan.py eval/plan5.json ~/maps/map_swarm_e1.yaml --png
python3 eval/maps_on_plan.py eval/plan5.json ~/maps/map_swarm_e1.yaml "Merged map, run e1" --out map_e1_on_plan.png
python3 eval/plot_results.py --data ~/maps --out figures --plan eval/plan5.json --maps "$HOME/maps/map_swarm_*.yaml"
```

Nguyen Duc Thinh
