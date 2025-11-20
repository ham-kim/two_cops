#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from std_msgs.msg import Bool
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose


class TransitionManager(Node):
    """
    robot_id 기준으로:
      - /robot<robot_id>/object_detected
      - /robot<partner_robot_id>/object_detected
      - /robot<partner_robot_id>/amcl_pose
      - /robot<robot_id>/redcar_global_pose
    를 보고 nav_to_pose 목표를 전환/취소하는 상태머신.
    """

    def __init__(self):
        super().__init__('transition_manager')

        # ---- 파라미터 선언 ----
        self.declare_parameter('robot_id')
        self.declare_parameter('partner_robot_id')

        # ---- 필수 파라미터 가져오기 ----
        robot_id = self.get_parameter('robot_id').get_parameter_value().integer_value
        partner_robot_id = self.get_parameter('partner_robot_id').get_parameter_value().integer_value

        # ---- Validation ----
        if robot_id not in [1, 3]:
            raise ValueError(f"robot_id must be 1 or 3, received: {robot_id}")

        if partner_robot_id not in [1, 3] or partner_robot_id == robot_id:
            raise ValueError(
                f"partner_robot_id must be the other robot (1 or 3), received: {partner_robot_id}"
            )

        self.robot_id = robot_id
        self.partner_robot_id = partner_robot_id

        self.ns = f"/robot{robot_id}"
        self.partner_ns = f"/robot{partner_robot_id}"

        self.get_logger().info(
            f"🤖 TransitionManager started for {self.ns}, partner={self.partner_ns}"
        )

        # 상태 변수
        self.robot_detected = False         # /robot1/object_detected
        self.partner_detected = False       # /robot3/object_detected
        self.last_redcar_pose = None        # PoseStamped (robot1/redcar_global_pose)
        self.last_partner_pose = None       # PoseStamped (robot3/amcl_pose → pose만 추출)

        self.nav_client = ActionClient(
            self,
            NavigateToPose,
            f'{self.robot_ns}/navigate_to_pose'
        )

        self.current_goal_handle = None
        self.nav_state = 'IDLE'  # 'IDLE', 'NAV_TO_PARTNER', 'NAV_TO_REDCAR'
        self.cancelling = False

        # ---- 구독자 ----
        # robot1 detection
        self.create_subscription(
            Bool,
            f'{self.robot_ns}/object_detected',
            self.robot_detected_cb,
            10
        )
        # robot3 detection
        self.create_subscription(
            Bool,
            f'{self.partner_ns}/object_detected',
            self.partner_detected_cb,
            10
        )
        # robot3 amcl_pose
        self.create_subscription(
            PoseWithCovarianceStamped,
            f'{self.partner_ns}/amcl_pose',
            self.partner_amcl_cb,
            10
        )
        # target_state
        self.create_subscription(
            PoseStamped,
            '/two_cops/target_state',
            self.target_state,
            10
        )

        # 0.5초마다 상태머신 실행
        self.timer = self.create_timer(0.5, self.timer_cb)

        self.get_logger().info(
            f"✅ TransitionManager initialized (robot_ns={self.robot_ns}, "
            f"partner_ns={self.partner_ns})"
        )

    # ================= 콜백들 =================

    def robot_detected_cb(self, msg: Bool):
        # robot1 detection 상태
        self.robot_detected = msg.data

    def partner_detected_cb(self, msg: Bool):
        # robot3 detection 상태
        self.partner_detected = msg.data

    def partner_amcl_cb(self, msg: PoseWithCovarianceStamped):
        # /robot3/amcl_pose → PoseStamped 로 변환해서 저장
        ps = PoseStamped()
        ps.header = msg.header
        ps.pose = msg.pose.pose
        self.last_partner_pose = ps

    def target_state(self, msg: PoseStamped):
        # /two_cops/target_state
        self.last_redcar_pose = msg

    # ================= Nav2 goal 관리 =================

    def cancel_current_goal(self):
        if self.current_goal_handle is None or self.cancelling:
            return
        self.get_logger().info("🛑 Cancelling current NavigateToPose goal (switching to tracking).")
        self.cancelling = True
        cancel_future = self.current_goal_handle.cancel_goal_async()
        cancel_future.add_done_callback(self._cancel_done_cb)

    def _cancel_done_cb(self, future):
        try:
            result = future.result()
            if not result or len(result.goals_canceling) == 0:
                self.get_logger().warn("⚠️ Cancel request finished but no goals were actually cancelled.")
            else:
                self.get_logger().info("✅ Nav goal cancelled successfully.")
        except Exception as e:
            self.get_logger().error(f"❌ Exception while cancelling goal: {e}")
        finally:
            self.current_goal_handle = None
            self.nav_state = 'IDLE'
            self.cancelling = False

    def send_nav_goal(self, pose_stamped: PoseStamped, mode: str):
        """
        mode: 'NAV_TO_PARTNER' or 'NAV_TO_REDCAR'
        """
        if self.current_goal_handle is not None or self.cancelling:
            return

        if not self.nav_client.wait_for_server(timeout_sec=0.0):
            self.get_logger().warn("⏳ NavigateToPose action server not available yet.")
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = pose_stamped

        self.get_logger().info(
            f"📤 Sending NavigateToPose goal (mode={mode}) "
            f"to x={pose_stamped.pose.position.x:.2f}, "
            f"y={pose_stamped.pose.position.y:.2f}"
        )

        send_future = self.nav_client.send_goal_async(
            goal_msg,
            feedback_callback=self._nav_feedback_cb
        )
        send_future.add_done_callback(self._goal_response_cb)
        self.nav_state = mode

    def _goal_response_cb(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn("❌ NavigateToPose goal rejected.")
            self.current_goal_handle = None
            self.nav_state = 'IDLE'
            return

        self.get_logger().info("✅ NavigateToPose goal accepted.")
        self.current_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._nav_result_cb)

    def _nav_result_cb(self, future):
        try:
            result = future.result()
            status = result.status
            self.get_logger().info(f"🎯 NavigateToPose result received. status={status}")
        except Exception as e:
            self.get_logger().error(f"❌ Exception in nav result callback: {e}")
        finally:
            self.current_goal_handle = None
            self.nav_state = 'IDLE'

    def _nav_feedback_cb(self, feedback_msg):
        # 필요하면 여기서 거리를 보고 로그 찍을 수 있음
        pass

    # ================= 상태머신 =================

    def timer_cb(self):
        # 1) robot1이 현재 디텍션 중이면 → tracking 모드, nav goal 취소
        if self.robot_detected:
            if self.current_goal_handle is not None:
                self.cancel_current_goal()
            # tracking 노드가 cmd_vel을 담당하므로 여기서는 아무것도 안 함
            return

        # 2) robot1이 디텍션 중이 아님.
        #    nav goal이 진행 중이거나 캔슬 중이면 그대로 놔둔다.
        if self.current_goal_handle is not None or self.cancelling:
            return

        # 여기까지 오면: robot1은 디텍션 안 하는 중 + nav goal 없음(IDLE)

        # 2-1) partner(robot3)가 디텍션도 안 하고 있고, nav도 idle:
        #      → partner AMCL 위치로 이동
        if (not self.partner_detected) and (self.last_partner_pose is not None):
            # frame_id는 이미 /robot3/amcl_pose의 header.frame_id (보통 "map")
            self.send_nav_goal(self.last_partner_pose, mode='NAV_TO_PARTNER')
            return

        # 2-2) 그 외에는 항상 redcar_global_pose로 이동
        if self.last_redcar_pose is not None:
            # redcar_global_pose도 frame_id=map 이라고 가정
            self.send_nav_goal(self.last_redcar_pose, mode='NAV_TO_REDCAR')


def main(args=None):
    rclpy.init(args=args)
    node = TransitionManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info("🔚 TransitionManager shutting down...")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
