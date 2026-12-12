# AV Stack (ROS 2 + Gazebo)

Autonomous driving stack built with ROS 2 Jazzy and Gazebo Harmonic.

## Setup notes
- Tested on Snapdragon X Elite (ARM64), WSL2 Ubuntu 24.04
- Gazebo GUI uses software rendering (D3D12 GPU path breaks Gazebo renderers)
- Run simulation headless for full speed: `gz sim -s -r <world>.sdf`
