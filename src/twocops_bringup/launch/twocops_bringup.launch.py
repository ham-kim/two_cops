from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    robot_id = LaunchConfiguration('robot_id')

    declare_robot_id = DeclareLaunchArgument(
        'robot_id',
        default_value='1',
        description='TurtleBot robot index (1 → /robot1)'
    )

    dock_state_manager_node = Node(
        package='twocops_bringup',
        executable='dock_state_manager',
        name='dock_state_manager',
        output='screen',
        parameters=[
            {'robot_id': robot_id},
        ],
    )

    return LaunchDescription([
        declare_robot_id,
        dock_state_manager_node,
    ])
