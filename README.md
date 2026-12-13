# robochief_gazebo

Robochief in Gazebo Classic 11 (ROS 2 Humble).

![The robot in the small warehouse](docs/warehouse.jpg)

| The robot from behind: 2D lidar and rear RealSense | Its rear camera, with the docking tag on the wall (turned upright: it is mounted upside down) |
|---|---|
| ![Robot](docs/robot.jpg) | ![Rear camera](docs/rear_camera.jpg) |

- `urdf/robochief.gazebo.xacro`: the sim robot, with robochief_description
  meshes and CAD wheel geometry (r = 0.05 m at 0.195 m). The omni wheels are
  modelled with anisotropic friction (no rollers).
  - `hardware:=gazebo|mock`
  - `namespace:=` makes it a formation member: a `base_footprint` root,
    namespaced gazebo_ros2_control, and `<ns>/odom_gt` ground truth instead of a lidar.
- `robochief_warehouse.launch.py`: one robot with a 2D lidar in the
  no-roof small warehouse world (`small_warehouse_world`, from sim_ws).
  - `rear_camera:=d455|d435|d405|none`: rear RealSense for docking, mounted as on rc08
- `robochief_nav2_sim.launch.py`: the warehouse with Nav2.
  - `localization:=amcl|slam|odom`
  - Map: `maps/warehouse.yaml`
- `src/payload_mount.cpp`: model plugin that pins a payload to robots with
  vertical revolute joints. Used by robochief_formation in `sim:=gazebo`.

**Requires**
- robochief-ros2-control, branch `rc08-nav` (54b92d7 or later): the `use_gazebo`
  GazeboSystem hardware branch in `description/robochief.ros2_control.xacro`.
- robochief_description (meshes): gitlab.tu-dortmund.de/flw/robochief/robochief-description, `main`.
- small_warehouse_world (github.com/FLW-TUDO/small-warehouse-world, `ros2-devel`), built in
  a sibling workspace and sourced before this one.
- Humble: gazebo_ros_pkgs, gazebo_ros2_control, nav2, slam_toolbox.

The robochief-nav2 stack runs on this robot in the same warehouse, with the docking tag and
optionally walking humans (`humans:=true`):
`ros2 launch robochief_nav2_bringup warehouse.launch.py` ([robochief-nav2](https://gitlab.tu-dortmund.de/flw/robochief/robochief-nav2), with docking and waypoint GIFs).
