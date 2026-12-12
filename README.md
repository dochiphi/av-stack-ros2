# AV Stack (ROS 2 + Gazebo)

A small autonomous-driving stack built from scratch in C++ with ROS 2 Jazzy and Gazebo Harmonic. Each feature is tested in simulation and measured against geometry, not just eyeballed.

## Features

| Feature | Node | Result (single run) |
|---|---|---|
| Drive a 2 m square from odometry | `drive_node` | 0.025 m position error, 1.2° heading error |
| Lidar obstacle stop (1.0 m target) | `obstacle_stop_node` | 0.006 m stop error, 0.79 m bumper gap |

All results are from one run each in an idealized simulation (no wheel slip or sensor noise). Repeated-run statistics are planned.

## Debugging log (what went wrong and how it was fixed)

**Square driving**

| Change | Final position error | Final heading error |
|---|---|---|
| Baseline, odometry at 1 Hz (demo world default) | 2.175 m | 91.8° |
| Raised odometry to 50 Hz in a custom world | 0.464 m | 14.0° |
| Added proportional slowdown near each target | 0.025 m | 1.2° |

Corner logging showed every turn was about 110° instead of 90°. The cause was odometry arriving only once per second, so the node reacted late at every stop.

**Obstacle stop**

| Change | Stop error vs target |
|---|---|
| Constant 0.5 m/s, stop when obstacle < 1.0 m | 0.18 m (coasted past) |
| Speed proportional to remaining distance | 0.006 m |

The node also stops if no lidar scan arrives for 0.5 s, so it never drives on stale data. This triggered once during testing on a delayed scan and recovered automatically.

## Sensors

- 2D lidar on the vehicle: 360 rays, 1 layer, 10 m range, ~9.3 Hz measured
- Ranges verified against geometry: predicted 2.85 m to a test box, measured 2.87 to 2.89 m across the 20 rays that hit it (20 predicted)

## How to run

```bash
# Terminal 1: simulation (headless) + ROS 2 bridge
cd src/av_control/worlds
gz sim -s -r diff_drive_50hz.sdf &
ros2 run ros_gz_bridge parameter_bridge \
  /model/vehicle_blue/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist \
  /model/vehicle_blue/odometry@nav_msgs/msg/Odometry@gz.msgs.Odometry \
  /model/vehicle_blue/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan

# Terminal 2: build and run a node
colcon build --packages-select av_control
source install/setup.bash
ros2 run av_control obstacle_stop_node   # or drive_node
```

## Setup notes

- Tested on a Snapdragon X Elite laptop (ARM64), WSL2, Ubuntu 24.04
- Gazebo GUI uses software rendering. Forcing the GPU (D3D12) made Ogre2 render blank and crashed Ogre1, so it is left off.
- Run the simulation headless (`gz sim -s -r`) for full speed: ~98% real-time factor headless vs ~30% with the GUI.

## Roadmap

- Launch file (one command for sim + bridge + node)
- Repeated-run statistics
- Car-like (Ackermann) steering
- Obstacle avoidance
