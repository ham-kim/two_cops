from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    RegisterEventHandler,
    ExecuteProcess,
    IncludeLaunchDescription,
)
from launch.substitutions import LaunchConfiguration
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    # ----- Launch arguments -----
    declare_robot_id = DeclareLaunchArgument(
        'robot_id',
        default_value='1',
        description='TurtleBot robot index (1 → /robot1)'
    )

    declare_map = DeclareLaunchArgument(
        'map',
        default_value=os.path.expanduser('~/turtlebot4_ws/maps/key_map.yaml'),
        description='Full path to map yaml file',
    )

    declare_params = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.expanduser('~/turtlebot4_ws/maps/local2.yaml'),
        description='Full path to localization params file',
    )

    declare_nav2_params = DeclareLaunchArgument(
        'nav2_params_file',
        default_value=os.path.expanduser('~/turtlebot4_ws/maps/nav2_net2.yaml'),
        description='Full path to Nav2 params yaml',
    )

    declare_initial_pose_file = DeclareLaunchArgument(
        'initial_pose_file',
        default_value=os.path.expanduser('~/turtlebot4_ws/config/robot1_initial_pose.txt'),
        description='Text file containing "x y yaw" for initial pose',
    )

    # 실제 액션 구성은 OpaqueFunction 안에서 context를 써서 구성
    def launch_setup(context, *args, **kwargs):
        robot_id = LaunchConfiguration('robot_id').perform(context)
        map_yaml = LaunchConfiguration('map').perform(context)
        params_file = LaunchConfiguration('params_file').perform(context)
        nav2_params_file = LaunchConfiguration('nav2_params_file').perform(context)
        initial_pose_file = LaunchConfiguration('initial_pose_file').perform(context)

        # namespace: /robot1 형태
        ns = f'/robot{robot_id}'

        # ---- 1) initial pose 파일에서 x, y, yaw 읽기 ----
        try:
            with open(initial_pose_file, 'r') as f:
                content = f.read().strip()
            parts = content.split()
            if len(parts) != 3:
                raise ValueError(f"initial_pose_file must contain exactly 3 values, got: {content}")
            initial_x, initial_y, initial_yaw = parts
        except Exception as e:
            # 파일 관련 문제 있으면 바로 에러 찍고 종료되도록
            print(f"[twocops_bringup] Failed to read initial pose file: {initial_pose_file}")
            print(f"[twocops_bringup] Error: {e}")
            # 그냥 기본값 0,0,0 으로라도 진행하고 싶다면 아래처럼:
            initial_x, initial_y, initial_yaw = '0.0', '0.0', '0.0'

        # ---- 2) Step1: DOCK 상태 체크 & 필요 시 UNDOCK ----
        dock_state_manager = Node(
            package='twocops_bringup',
            executable='dock_state_manager',
            name='dock_state_manager',
            output='screen',
            parameters=[{'robot_id': int(robot_id)}],
        )

        # ---- 3) Step2: prep_checker.sh 실행 (DockStateManager 종료 후) ----
        # prep_checker.sh 경로 (필요하면 환경 맞게 수정)
        prep_checker_script = os.path.expanduser('~/turtlebot4_ws/prep_checker.sh')

        prep_checker = ExecuteProcess(
            cmd=[prep_checker_script, '--n', str(robot_id)],
            output='screen',
        )

        # ---- 4) Step3: nav2pose.launch.py 실행 (prep_checker 종료 후) ----
        nav2pose_pkg_share = get_package_share_directory('turtlebot4_nav2pose')
        nav2pose_launch_path = os.path.join(
            nav2pose_pkg_share, 'launch', 'nav2pose.launch.py'
        )

        nav2pose_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2pose_launch_path),
            launch_arguments={
                'namespace': ns,
                'map': map_yaml,
                'params_file': params_file,
                'nav2_params_file': nav2_params_file,
                'initial_x': initial_x,
                'initial_y': initial_y,
                'initial_yaw': initial_yaw,
            }.items(),
        )

        # ---- 이벤트 체인 구성 ----
        # 1) DockStateManager 종료 → prep_checker 실행
        event_after_dock = RegisterEventHandler(
            OnProcessExit(
                target_action=dock_state_manager,
                on_exit=[prep_checker],
            )
        )

        # 2) prep_checker 종료 → nav2pose.launch 실행
        event_after_prep = RegisterEventHandler(
            OnProcessExit(
                target_action=prep_checker,
                on_exit=[nav2pose_launch],
            )
        )

        # 최종적으로 실행될 액션들
        return [
            dock_state_manager,
            event_after_dock,
            event_after_prep,
        ]

    opaque_setup = OpaqueFunction(function=launch_setup)

    return LaunchDescription([
        declare_robot_id,
        declare_map,
        declare_params,
        declare_nav2_params,
        declare_initial_pose_file,
        opaque_setup,
    ])
