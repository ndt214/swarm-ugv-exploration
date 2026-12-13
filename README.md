# Swarm UGV: multi-robot exploration and mapping

My graduation thesis at VNU-IS. Two small differential-drive robots explore an unknown indoor room by themselves, build one shared map and split the frontiers between them. Everything runs on ROS2 Humble: SLAM Toolbox for mapping, Nav2 for navigation, and a few nodes I wrote for frontier allocation and map merging.

## Results

Real robots, one room of about 22 m², 3 runs per setup:

| | 1 robot | 2 robots |
| --- | --- | --- |
| Time to reach 21 m² mapped | 80 s | 35 s |
| Map RMSE vs tape-measured floor plan | 5.73 cm | 6.18 cm |
| Map completeness | 79.4 % | 84.3 % |
| Collisions | 0 | 0 |

Two robots were 2.26× faster (Welch's t-test, p = 0.02). The merged map is slightly less accurate because two LiDARs with different errors draw the same walls.

The RPLIDAR A1 overestimates distance more and more with range (+31 cm at 3.5 m on robot 1). Correcting each beam with a triangulation model, `r = r_L / (1 + c·r_L)`, fitted on 7 tape-measured points, brought the single-robot map RMSE from 12.72 cm down to 5.29 cm.

Example maps:

| 1 robot | 2 robots, merged |
| --- | --- |
| ![1 robot](example/maps/map_r2.png) | ![2 robots](example/maps/map_swarm_et4.png) |

### Simulation with 1, 2 and 3 robots

I also ran the same stack in Gazebo on a larger map (~280 m²) to see how it scales:

| Robots | Time to 90 % of the map | Total time | Mean pose error |
| --- | --- | --- | --- |
| 1 | 174 s | 684 s | 3.2 cm |
| 2 | 74 s | 400 s | 4.6 cm |
| 3 | 66 s | 308 s | 4.5 cm |

Going from 2 to 3 robots helps much less than going from 1 to 2. My guess is that the robots start close together and end up covering the same areas early on.

| Explored area over time | Pose error over time |
| --- | --- |
| ![coverage](example/results/coverage.png) | ![error](example/results/error.png) |

Raw logs are in `example/results/`: `explore_*.csv` (mapped area, frontiers, active robots over time) and `eval_*.csv` (ground-truth vs estimated pose).

## Hardware

Each robot: Jetson Nano, Arduino Uno, RPLIDAR A1, 2× JGB37-520 motors with encoders, L298N driver, 3S 18650 pack. Frame 227 × 180 mm, max speed about 0.2 m/s.

The Arduino runs a 20 Hz wheel PID with feed-forward and an extra term on accumulated encoder error, which keeps the robot driving straight (rotation error < 0.6 % over 720°). The Jetson computes odometry and publishes `/odom` and the scan. SLAM, Nav2 and the allocator run on a laptop over Wi-Fi (CycloneDDS).

## Code

```
code/
  arduino/   robot_ros_base.ino: wheel PID, serial protocol with the Jetson
  jetson/    base_driver.py (cmd_vel <-> wheel rpm, odometry), bringup launch, Dockerfile
  pc/        swarm_pc.launch.py, merge_maps.py, frontier_allocator.py,
             robot_scan_filter.py, map_quality.py, SLAM and Nav2 parameters
example/
  maps/      two example maps (.pgm + .yaml)
  results/   simulation logs and plots
```

- `frontier_allocator.py`: finds frontier clusters on the shared map and assigns them to robots with the Hungarian algorithm (cost = distance minus a bonus for cluster size).
- `merge_maps.py`: puts each robot's map into a common frame from the measured start poses, then refines the offset with ICP every 5 s.
- `robot_scan_filter.py`: removes the beams that hit the other robot before they reach SLAM, otherwise each robot draws the other one into the map.

## Running it

On each robot (Jetson):

```bash
bash code/jetson/start_robot.sh
```

On the laptop:

```bash
bash code/pc/pc_ros.sh                       # opens the ROS2 container
ros2 launch /maps/swarm_pc.launch.py r2_x:=0.0 r2_y:=1.20 r2_yaw:=0.0
python3 /maps/frontier_allocator.py --ros-args -p robots:="['robot1','robot2']"
```

`r2_x`, `r2_y`, `r2_yaw` are robot 2's start pose relative to robot 1, measured with a tape. For a single robot use `robots:=robot1`.

Nguyen Duc Thinh
