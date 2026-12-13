# Copyright 2026 TU Dortmund University
# SPDX-License-Identifier: Apache-2.0
import os
import re

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # small_warehouse_world: github.com/FLW-TUDO/small-warehouse-world, branch ros2-devel
    warehouse_pkg = get_package_share_directory('small_warehouse_world')
    gazebo_pkg = get_package_share_directory('robochief_gazebo')

    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    yaw = LaunchConfiguration('yaw')
    world = LaunchConfiguration('world')

    world_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(warehouse_pkg, 'launch', 'small_warehouse.launch.py')),
        launch_arguments={'world': world}.items(),
    )

    # robochief.gazebo.xacro selects the gazebo_ros2_control/GazeboSystem
    # hardware plugin and makes gzserver host the controller_manager itself —
    # commands and states flow through Gazebo physics.
    #
    # Processed with the xacro Python API (not the Command() substitution)
    # so the output can be sanitized before publishing: gazebo_ros2_control
    # re-publishes robot_description internally as a raw
    # `--param robot_description:=<xml>` override when it fetches it from
    # robot_state_publisher, and rcl's override-rule lexer treats any
    # unquoted ": " (colon + space) in the value as a YAML mapping
    # separator, corrupting the parse. Our own doc comments (e.g.
    # "<!-- ToDo: further sensors...") are the only source of that pattern —
    # comments have no runtime effect, so strip them rather than rewording.
    xacro_path = os.path.join(gazebo_pkg, 'urdf', 'robochief.gazebo.xacro')
    def robot_state_publisher(context):
        urdf = xacro.process_file(
            xacro_path, mappings={'rear_camera': LaunchConfiguration('rear_camera').perform(context)}).toxml()
        urdf = re.sub(r'<!--.*?-->', '', urdf, flags=re.S)
        return [Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': ' '.join(urdf.split())}],
            output='screen',
        )]

    spawn_entity_cmd = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'robochief',
            '-x', x, '-y', y, '-z', '0.15', '-Y', yaw,
        ],
        output='screen',
    )

    # No standalone ros2_control_node here — gzserver's gazebo_ros2_control
    # plugin (loaded from the URDF) hosts the /controller_manager itself once
    # the entity is spawned, so spawners just need to wait for that service.
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    omni_drive_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['omni_drive_controller', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('rear_camera', default_value='d455', description='d455 | d435 | d405 | none'),
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(
                warehouse_pkg, 'worlds', 'no_roof_small_warehouse',
                'no_roof_small_warehouse.world'),
            description='Full path to the world file to load'),
        world_cmd,
        OpaqueFunction(function=robot_state_publisher),
        spawn_entity_cmd,
        joint_state_broadcaster_spawner,
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=joint_state_broadcaster_spawner,
                on_exit=[omni_drive_controller_spawner],
            )
        ),
    ])
