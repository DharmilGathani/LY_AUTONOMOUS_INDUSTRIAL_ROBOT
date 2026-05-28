# Autonomous Mobile Robot (AMR)

Final Year Project — Industrial Autonomous Mobile Robot

## Hardware
- Raspberry Pi 4 (8GB)
- YDLidar X2
- Cytron MDD10A Motor Driver
- USB Camera (Aruco Detection)

## Software Stack
- ROS2 Humble
- SLAM Toolbox
- rf2o Laser Odometry
- Nav2
- Aruco Marker Navigation

## Features
- [x] YDLidar X2 Setup
- [x] 2D SLAM Mapping
- [ ] Nav2 Autonomous Navigation
- [ ] Aruco Marker Goal Navigation
- [ ] MPU6050 IMU Integration

## How to Build
```bash
cd ~/ros2_ws
colcon build --packages-select my_amr_robot rf2o_laser_odometry
source install/setup.bash
```

## How to Run SLAM
```bash
ros2 launch my_amr_robot slam_mapping.launch.py
```
