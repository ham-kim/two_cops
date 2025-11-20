from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    RegisterEventHandler,
    ExecuteProcess,
    IncludeLaunchDescription,
    TimerAction,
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
    description='Robot ID (1 or 3)',
)

    declare_partner_robot_id = DeclareLaunchArgument(
        'partner_robot_id',
        default_value='3',
        description='Partner Robot ID (opposite of robot_id)',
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

    # tracking에서 쓸 YOLO 모델 경로 (원하면 launch에서 override 가능)
    declare_tracking_model_path = DeclareLaunchArgument(
        'tracking_model_path',
        default_value=os.path.expanduser('~/turtlebot4_ws/model/best.pt'),
        description='YOLO model path for turtlebot4_tracking',
    )

    # ================== 실제 액션 구성 ==================
    def launch_setup(context, *args, **kwargs):
        robot_id = LaunchConfiguration('robot_id').perform(context)
        partner_robot_id = LaunchConfiguration('partner_robot_id').perform(context)
        map_yaml = LaunchConfiguration('map').perform(context)
        params_file = LaunchConfiguration('params_file').perform(context)
        nav2_params_file = LaunchConfiguration('nav2_params_file').perform(context)
        initial_pose_file = LaunchConfiguration('initial_pose_file').perform(context)
        tracking_model_path = LaunchConfiguration('tracking_model_path').perform(context)

        # namespace: /robot1 (Nav2 쪽), robot1 (tracking launch 인자)
        ns_full = f'/robot{robot_id}'      # 예: /robot1
        ns_plain = f'robot{robot_id}'      # 예: robot1

        # ---- 1) initial pose 파일에서 x, y, yaw 읽기 ----
        try:
            with open(initial_pose_file, 'r') as f:
                content = f.read().strip()
            parts = content.split()
            if len(parts) != 3:
                raise ValueError(f"initial_pose_file must contain exactly 3 values, got: {content}")
            initial_x, initial_y, initial_yaw = parts
        except Exception as e:
            print(f"[twocops_bringup] Failed to read initial pose file: {initial_pose_file}")
            print(f"[twocops_bringup] Error: {e}")
            # 문제 있으면 일단 0,0,0으로라도 진행 (원하면 여기서 종료시키도록 바꿀 수 있음)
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
                'namespace': ns_full,
                'map': map_yaml,
                'params_file': params_file,
                'nav2_params_file': nav2_params_file,
                'initial_x': initial_x,
                'initial_y': initial_y,
                'initial_yaw': initial_yaw,
            }.items(),
        )

        # ---- 5) Step4: tracking(yolo_move_robot.launch.py) 실행 ----
        tracking_pkg_share = get_package_share_directory('turtlebot4_tracking')
        tracking_launch_path = os.path.join(
            tracking_pkg_share, 'launch', 'yolo_move_robot.launch.py'
        )

        tracking_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(tracking_launch_path),
            launch_arguments={
                # yolo_move_robot.launch.py에서 namespace는 "robot1" 이런 형식으로 받도록 했으니,
                # 기존에 쓰던 것처럼 그대로 사용
                'namespace': ns_plain,
                'model_path': tracking_model_path,
                'rgb_topic': f'{ns_full}/oakd/rgb/image_raw/compressed',
                'depth_topic': f'{ns_full}/oakd/stereo/image_raw',
                'cam_info_topic': f'{ns_full}/oakd/rgb/camera_info',
            }.items(),
        )

        # Nav2가 뜨는 시간(AMCL + Nav2 bringup + lifecycle 활성화)을 충분히 주기 위해
        # prep_checker 종료 후 25~30초 정도 딜레이 후 tracking 시작
        tracking_timer = TimerAction(
            period=30.0,   # 필요하면 20.0, 25.0 등으로 조절
            actions=[tracking_launch],
        )

        # ---- 6) Step5: TransitionManager 실행 ----
        transition_manager_node = Node(
            package='twocops_bringup',
            executable='transition_manager',
            name=f'transition_manager_robot{robot_id}',
            output='screen',
            parameters=[
                {'robot_id': robot_id},
                {'partner_robot_id': partner_robot_id},
            ],
        )

        # TransitionManager도 prep_checker가 끝난 뒤에 올리는 게 자연스러우니
        # nav2pose + tracking_timer와 함께 on_exit 에 묶어준다.
        transition_timer = TimerAction(
            period=30.0,  # tracking과 비슷한 타이밍에 시작
            actions=[transition_manager_node],
        )

        # ---- 이벤트 체인 구성 ----
        # 1) DockStateManager 종료 → prep_checker 실행
        event_after_dock = RegisterEventHandler(
            OnProcessExit(
                target_action=dock_state_manager,
                on_exit=[prep_checker],
            )
        )

        # 2) prep_checker 종료 → nav2pose.launch + (30초 뒤) tracking 실행
        event_after_prep = RegisterEventHandler(
            OnProcessExit(
                target_action=prep_checker,
                on_exit=[nav2pose_launch, tracking_timer, transition_timer],
            )
        )

        return [
            dock_state_manager,
            event_after_dock,
            event_after_prep,
        ]

    opaque_setup = OpaqueFunction(function=launch_setup)

    return LaunchDescription([
        declare_robot_id,
        declare_partner_robot_id,
        declare_map,
        declare_params,
        declare_nav2_params,
        declare_initial_pose_file,
        declare_tracking_model_path,
        opaque_setup,
    ])
