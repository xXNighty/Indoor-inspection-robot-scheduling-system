import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('inspection_system')
    urdf = os.path.join(pkg_share, 'urdf', 'inspection_robot.urdf.xacro').replace('\\', '/')
    rviz_config = os.path.join(pkg_share, 'config', 'rviz2.rviz').replace('\\', '/')

    use_rviz = LaunchConfiguration('use_rviz')
    declare_use_rviz = DeclareLaunchArgument('use_rviz', default_value='true')

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': ParameterValue(Command(['xacro "', urdf, '"']), value_type=str)}],
    )

    task_scheduler = Node(
        package='inspection_system',
        executable='task_scheduler',
        output='screen',
        parameters=[{
            'waypoints': [0.0, 0.0, 1.0, 0.0, 1.0, 1.0, 0.0, 1.0],
            'speed': 0.3,
            'waypoint_dwell': 2.0,
            'tolerance': 0.08,
            'inspection_loop': False,
            'auto_start': True,
        }],
    )

    robot_motion_sim = Node(
        package='inspection_system',
        executable='robot_motion_sim',
        output='screen',
        parameters=[{'initial_x': 0.0, 'initial_y': 0.0, 'initial_theta': 0.0, 'rate': 20.0}],
    )

    sensor_publisher = Node(
        package='inspection_system',
        executable='sensor_publisher',
        output='screen',
        parameters=[{'rate': 10.0, 'range_min': 0.15, 'range_max': 8.0, 'samples': 360}],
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
        robot_state_publisher,
        task_scheduler,
        robot_motion_sim,
        sensor_publisher,
        rviz2,
    ])
