"""Headless version of multi_axle_vehicle_model/launch/car.launch.py (gzserver only, no gzclient/RViz)."""
import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetLaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch', 'gzserver.launch.py')),
        launch_arguments={
            'world': os.path.join(get_package_share_directory('multi_axle_vehicle_model'),
                                  'worlds', 'city.world'),
            'pause': 'false', 'verbose': 'true'}.items())
    robot_description = Command([FindExecutable(name='xacro'), ' ', PathJoinSubstitution(
        [FindPackageShare('multi_axle_vehicle_model'), 'xacro', 'car_combine.xacro'])])
    p = {'use_sim_time': True}
    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description, 'use_sim_time': True}]),
        Node(package='gazebo_ros', executable='spawn_entity.py', output='screen', parameters=[p],
             arguments=['-topic', 'robot_description', '-entity', 'robot_gazebo', '-x', '45',
                        '-y', '14.0', '-z', '1.678', '-R', '0.0', '-P', '0.0', '-Y', '-1.5707963']),
    ]
    for c in ('joint_state_controller', 'string_position_controller', 'wheel_velocity_controller'):
        nodes.append(Node(package='controller_manager', executable='spawner', output='screen',
                          parameters=[p], arguments=[c, '--controller-manager', '/controller_manager',
                                                     '--controller-manager-timeout', '300']))
    return LaunchDescription([SetLaunchConfiguration('use_sim_time', 'True'), gzserver] + nodes)
