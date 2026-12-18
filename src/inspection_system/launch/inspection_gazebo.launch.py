import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('inspection_system')
    gazebo_ros_share = get_package_share_directory('gazebo_ros')

    urdf = os.path.join(pkg_share, 'urdf', 'inspection_robot.urdf.xacro').replace('\\', '/')
    world = os.path.join(pkg_share, 'worlds', 'inspection_room.world').replace('\\', '/')
    rviz_config = os.path.join(pkg_share, 'config', 'rviz2.rviz').replace('\\', '/')

    use_rviz = LaunchConfiguration('use_rviz')
    declare_use_rviz = DeclareLaunchArgument('use_rviz', default_value='true')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': world}.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'use_sim_time': True,
            'robot_description': ParameterValue(Command(['xacro "', urdf, '"']), value_type=str),
        }],
    )

    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'inspection_robot'],
        output='screen',
    )

    task_scheduler = Node(
        package='inspection_system',
        executable='task_scheduler',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'waypoints': [0.0, 0.0, 1.0, 0.0, 1.0, 1.0, 0.0, 1.0],
            'speed': 0.3,
            'waypoint_dwell': 2.0,
            'tolerance': 0.08,
            'inspection_loop': False,
            'auto_start': True,
        }],
    )

    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        declare_use_rviz,
        gazebo,
        robot_state_publisher,
        spawn_entity,
        task_scheduler,
        rviz2,
    ])
