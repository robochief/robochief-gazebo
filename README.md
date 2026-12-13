# robochief_gazebo

Simulation of RoboChief, a holonomic robot with three omni wheels, in Gazebo Classic 11 (ROS 2 Humble). The
robot is driven by the same `OmniDriveController` as the real one and carries a 2D lidar and a rear depth camera.

![RoboChief in the small warehouse](docs/warehouse.jpg)

| RoboChief from behind, with lidar and rear camera | View of the rear camera, with the docking tag (turned upright) |
|---|---|
| ![Robot](docs/robot.jpg) | ![Rear camera](docs/rear_camera.jpg) |

## Install

```bash
sudo apt install ros-humble-desktop ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control
mkdir -p ~/robochief_ws/src && cd ~/robochief_ws/src
git clone https://github.com/robochief/robochief-ros2-control.git
git clone https://github.com/robochief/robochief-description.git
git clone https://github.com/robochief/robochief-gazebo.git
git clone -b ros2-devel https://github.com/FLW-TUDO/small-warehouse-world.git
cd ~/robochief_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## Run

```bash
ros2 launch robochief_gazebo robochief_warehouse.launch.py     # robot in the warehouse, drive it on /cmd_vel
ros2 launch robochief_gazebo robochief_nav2_sim.launch.py      # the same with stock Nav2, goals from RViz
```

For the RoboChief navigation stack with docking, waypoints and walking people in this warehouse, use
[robochief-nav2](https://github.com/robochief/robochief-nav2).

| Launch argument | Values | Meaning |
|---|---|---|
| `rear_camera` (`robochief_warehouse`) | `d455`, `d435`, `d405`, `none` | RealSense model at the back of the robot |
| `x`, `y`, `yaw` | `0.0` | Spawn pose |
| `localization` (`robochief_nav2_sim`) | `amcl`, `slam`, `odom` | Where `map → odom` comes from |

## Contents

- `urdf/robochief.gazebo.xacro`: the simulated robot, with the meshes and wheel geometry of robochief_description.
  The omni wheels are modelled by anisotropic friction, without rollers. `hardware:=gazebo|mock`; `namespace:=`
  gives each robot of a group its own namespaced controllers and ground truth odometry.
- `maps/warehouse.yaml`: occupancy map of the warehouse.
- `src/payload_mount.cpp`: model plugin that attaches a payload to several robots through vertical revolute joints.

## RoboChief repositories

| Repository | Contents |
|---|---|
| [robochief-ros2-control](https://github.com/robochief/robochief-ros2-control) | Hardware interface, drive controller and robot bringup |
| [robochief-description](https://github.com/robochief/robochief-description) | URDF and meshes |
| [robochief-gazebo](https://github.com/robochief/robochief-gazebo) | Gazebo Classic simulation |
| [robochief-nav2](https://github.com/robochief/robochief-nav2) | Nav2 bringup, docking, RViz panel |
| [robochief-nav2-plugins](https://github.com/robochief/robochief-nav2-plugins) | Nav2 controller, planner and costmap plugins |

Project page: [robochief.github.io](https://robochief.github.io)

## License

Copyright 2026 TU Dortmund University. Licensed under the [Apache License 2.0](LICENSE). The
warehouse world is a separate repository under the MIT-0 license.
