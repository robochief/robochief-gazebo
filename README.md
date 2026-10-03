# robochief_gazebo

Robochief in Gazebo Classic 11 (ROS 2 Humble).

- `urdf/robochief.gazebo.xacro`: the sim robot, with robochief_description
  meshes and CAD wheel geometry (r = 0.05 m at 0.195 m). The omni wheels are
  modelled with anisotropic friction (no rollers).
  - `hardware:=gazebo|mock`
  - `namespace:=` makes it a formation member: a `base_footprint` root,
    namespaced gazebo_ros2_control, and `<ns>/odom_gt` ground truth instead of a lidar.
- `robochief_warehouse.launch.py`: one robot with a 2D lidar in the
  no-roof small warehouse world (`small_warehouse_world`, from sim_ws).
- `robochief_nav2_sim.launch.py`: the warehouse with Nav2.
  - `localization:=amcl|slam|odom`
  - Map: `maps/warehouse.yaml`
- `src/payload_mount.cpp`: model plugin that pins a payload to robots with
  vertical revolute joints. Used by robochief_formation in `sim:=gazebo`.

**Requires** robochief_ros2_control with the `use_gazebo` argument in
`description/robochief.ros2_control.xacro` (a GazeboSystem hardware branch).
