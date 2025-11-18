from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([

        # YOLO + Depth Fusion Node
        Node(
            package='turtlebot4_tracking',
            executable='detection',
            name='detection',
            output='screen',
            parameters=[]
        ),

        # MoveRobot Node
        Node(
            package='turtlebot4_tracking',
            executable='tracking',
            name='tracking',
            output='screen',
            parameters=[]
        )
    ])
