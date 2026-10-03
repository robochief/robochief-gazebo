"""Robochief in the no-roof small warehouse + Nav2, goals from RViz.

    source ~/Works/sim_ws/install/setup.bash
    source ~/Works/robochief_ws/install/setup.bash
    ros2 launch robochief_gazebo robochief_nav2_sim.launch.py [localization:=amcl|slam|odom]

localization (who publishes map->odom):
  amcl  AMCL on /scan against maps/warehouse.yaml (default). Starts at the
        spawn pose; correct it with RViz's "2D Pose Estimate" if needed.
  slam  slam_toolbox builds a new map. Save it with
          ros2 run nav2_map_server map_saver_cli -f <src>/robochief_gazebo/maps/warehouse
  odom  Static TF at the spawn pose: the wheel odometry is the absolute pose.

map == Gazebo world frame in all three modes (spawn pose = initial map pose).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _localization(context):
    mode = LaunchConfiguration('localization').perform(context)
    x, y, yaw = (float(LaunchConfiguration(k).perform(context)) for k in ('x', 'y', 'yaw'))
    nav2_params = LaunchConfiguration('nav2_params').perform(context)
    sim_time = {'use_sim_time': True}

    if mode == 'slam':
        return [Node(
            package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
            parameters=[
                os.path.join(get_package_share_directory('slam_toolbox'),
                             'config', 'mapper_params_online_async.yaml'),
                os.path.join(get_package_share_directory('robochief_gazebo'),
                             'config', 'slam_toolbox_sim.yaml'),
                sim_time],
            output='screen',
        )]

    actions = [Node(
        package='nav2_map_server', executable='map_server', name='map_server',
        parameters=[{'yaml_filename': LaunchConfiguration('map').perform(context)}, sim_time],
        output='screen',
    )]
    managed = ['map_server']
    if mode == 'amcl':
        actions.append(Node(
            package='nav2_amcl', executable='amcl', name='amcl',
            parameters=[nav2_params, sim_time,
                        {'initial_pose.x': x, 'initial_pose.y': y, 'initial_pose.yaw': yaw}],
            output='screen',
        ))
        managed.append('amcl')
    elif mode == 'odom':
        # Odometry starts at zero where the robot spawns, so map->odom = spawn pose.
        actions.append(Node(
            package='tf2_ros', executable='static_transform_publisher',
            arguments=['--x', str(x), '--y', str(y), '--yaw', str(yaw),
                       '--frame-id', 'map', '--child-frame-id', 'odom'],
            parameters=[sim_time],
        ))
    else:
        raise RuntimeError(f"localization:={mode}: expected amcl, slam or odom")

    actions.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        parameters=[{'autostart': True, 'node_names': managed}, sim_time],
        output='screen',
    ))
    return actions


def generate_launch_description():
    gazebo_pkg = get_package_share_directory('robochief_gazebo')
    nav2_pkg = get_package_share_directory('nav2_bringup')
    x, y, yaw = LaunchConfiguration('x'), LaunchConfiguration('y'), LaunchConfiguration('yaw')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_pkg, 'launch', 'robochief_warehouse.launch.py')),
        launch_arguments={'x': x, 'y': y, 'yaw': yaw}.items(),
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_pkg, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'autostart': 'true',
            'params_file': LaunchConfiguration('nav2_params'),
        }.items(),
    )

    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', os.path.join(nav2_pkg, 'rviz', 'nav2_default_view.rviz')],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('localization', default_value='amcl',
                              description='amcl | slam | odom'),
        DeclareLaunchArgument(
            'map', default_value=os.path.join(gazebo_pkg, 'maps', 'warehouse.yaml')),
        DeclareLaunchArgument(
            'nav2_params',
            default_value=os.path.join(gazebo_pkg, 'config', 'nav2_params_sim.yaml')),
        sim,
        rviz,
        # Give gzserver time to load the warehouse and the controllers to come up.
        TimerAction(period=8.0, actions=[OpaqueFunction(function=_localization), nav2]),
    ])
