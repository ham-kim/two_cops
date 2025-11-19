#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node

from std_msgs.msg import Float32, Bool
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped


class RedcarGlobalPoseNode(Node):
    def __init__(self):
        super().__init__('redcar_global_pose_node')

        # ===== 내부 상태 변수 =====
        self.robot_x = None
        self.robot_y = None
        self.robot_yaw = None  # rad

        self.last_distance = None   # m
        self.last_angle_deg = None  # deg
        self.object_detected = False

        # ===== 구독자 =====
        self.create_subscription(
            PoseWithCovarianceStamped,
            '/robot3/amcl_pose',
            self.amcl_callback,
            10
        )

        self.create_subscription(
            Float32,
            '/robot3/detected_distance',
            self.distance_callback,
            10
        )

        self.create_subscription(
            Float32,
            '/robot3/detected_angle',
            self.angle_callback,
            10
        )

        self.create_subscription(
            Bool,
            '/robot3/object_detected',
            self.detected_callback,
            10
        )

        # ===== 퍼블리셔 =====
        self.redcar_pose_pub = self.create_publisher(
            PoseStamped,
            '/robot3/redcar_global_pose',
            10
        )

        # ===== 타이머 (30Hz) =====
        self.create_timer(0.03, self.timer_callback)

        self.get_logger().info("✅ RedcarGlobalPoseNode initialized")

    # ===========================
    # 콜백들
    # ===========================
    def amcl_callback(self, msg: PoseWithCovarianceStamped):
        """로봇의 map 좌표계 위치/자세 저장"""
        pose = msg.pose.pose
        self.robot_x = pose.position.x
        self.robot_y = pose.position.y

        q = pose.orientation
        self.robot_yaw = self.quat_to_yaw(q)

    def distance_callback(self, msg: Float32):
        self.last_distance = msg.data

    def angle_callback(self, msg: Float32):
        self.last_angle_deg = msg.data

    def detected_callback(self, msg: Bool):
        self.object_detected = msg.data

    # ===========================
    # 🔥 타이머 = 항상 최신 global pose publish
    # ===========================
    def timer_callback(self):
        # 로봇 pose 없으면 아무것도 못함
        if self.robot_x is None or self.robot_y is None or self.robot_yaw is None:
            return

        pose_msg = PoseStamped()
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.header.frame_id = "map"

        # 🔵 빨간차 보임 → 빨간차 전역 좌표 퍼블리시
        if self.object_detected and \
            self.last_distance is not None and \
            self.last_angle_deg is not None:

            target_x, target_y = self.compute_global_target(
                self.robot_x,
                self.robot_y,
                self.robot_yaw,
                self.last_distance,
                self.last_angle_deg
            )

            pose_msg.pose.position.x = target_x
            pose_msg.pose.position.y = target_y

            self.get_logger().info(
                f"[RED CAR] global pose -> x={target_x:.3f}, y={target_y:.3f}"
            )

        # 🔴 빨간차 안 보임 → 로봇 자신의 pose 퍼블리시
        else:
            pose_msg.pose.position.x = self.robot_x
            pose_msg.pose.position.y = self.robot_y

            self.get_logger().warn(
                f"[LOST] using ROBOT pose -> x={self.robot_x:.3f}, y={self.robot_y:.3f}"
            )

        # Orientation은 로봇 yaw 사용
        pose_msg.pose.orientation.z = math.sin(self.robot_yaw / 2.0)
        pose_msg.pose.orientation.w = math.cos(self.robot_yaw / 2.0)

        self.redcar_pose_pub.publish(pose_msg)

    # ===========================
    # 유틸 함수들
    # ===========================
    @staticmethod
    def quat_to_yaw(q) -> float:
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def compute_global_target(robot_x, robot_y, robot_yaw, distance, angle_deg):
        angle_rad = math.radians(angle_deg)
        target_angle = robot_yaw + angle_rad

        target_x = robot_x + distance * math.cos(target_angle)
        target_y = robot_y + distance * math.sin(target_angle)

        return target_x, target_y


def main(args=None):
    rclpy.init(args=args)
    node = RedcarGlobalPoseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
