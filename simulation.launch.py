# simulation.launch.py
# ====================
# Master launch file — starts Gazebo Fortress + drone model +
# all ROS 2 nodes (controller, mission planner, bridge).
#
# Usage:
#   ros2 launch drone_bringup simulation.launch.py
#   ros2 launch drone_bringup simulation.launch.py world:=outdoor_field.sdf
#
# Author : Karan Kumar

import os
from ament_index_python.packages import get_package_share_directory
from launch                       import LaunchDescription
from launch.actions               import (DeclareLaunchArgument,
                                          IncludeLaunchDescription,
                                          ExecuteProcess, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions          import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions            import Node
from launch_ros.substitutions      import FindPackageShare


def generate_launch_description():

    pkg_bringup    = get_package_share_directory('drone_bringup')
    pid_config     = os.path.join(pkg_bringup, 'config', 'pid_params.yaml')
    mission_config = os.path.join(pkg_bringup, 'config', 'mission_waypoints.yaml')
    world_file     = os.path.join(pkg_bringup, 'worlds', 'outdoor_field.sdf')

    # ── Launch arguments ──────────────────────────────────────────
    world_arg = DeclareLaunchArgument(
        'world', default_value=world_file,
        description='Path to Gazebo world SDF file')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Use Gazebo simulation clock')

    # ── Gazebo Fortress ───────────────────────────────────────────
    gazebo = ExecuteProcess(
        cmd=['ign', 'gazebo', '-r', LaunchConfiguration('world')],
        output='screen')

    # ── Spawn drone model ─────────────────────────────────────────
    spawn_drone = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'quadrotor',
            '-file', os.path.join(pkg_bringup, 'models', 'quadrotor.sdf'),
            '-x', '0', '-y', '0', '-z', '0.2'
        ],
        output='screen')

    # ── ROS–Gazebo bridge ─────────────────────────────────────────
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            '/imu/data@sensor_msgs/msg/Imu[ignition.msgs.IMU',
            '/motor_commands@geometry_msgs/msg/Vector3]ignition.msgs.Vector3d',
        ],
        output='screen')

    # ── Controller node ───────────────────────────────────────────
    controller_node = Node(
        package='drone_controller',
        executable='drone_controller_node',
        name='drone_controller',
        parameters=[
            pid_config,
            {'use_sim_time': LaunchConfiguration('use_sim_time')}
        ],
        output='screen',
        emulate_tty=True)

    # ── Mission planner node ──────────────────────────────────────
    mission_node = Node(
        package='drone_navigation',
        executable='mission_planner_node',
        name='mission_planner',
        parameters=[
            mission_config,
            {'use_sim_time': LaunchConfiguration('use_sim_time')}
        ],
        output='screen',
        emulate_tty=True)

    # ── Delay nodes until Gazebo is ready ─────────────────────────
    delayed_nodes = TimerAction(
        period=3.0,
        actions=[spawn_drone, bridge, controller_node, mission_node])

    return LaunchDescription([
        world_arg,
        use_sim_time_arg,
        gazebo,
        delayed_nodes,
    ])
