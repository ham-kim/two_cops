#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Bool
from geometry_msgs.msg import Twist

class MoveRobot(Node):
    def __init__(self):
        super().__init__('move_robot_override')

        self.pub = self.create_publisher(Twist, '/robot3/cmd_vel', 10)
        self.finished_pub = self.create_publisher(Bool, '/robot3/mission_finished', 10)
        self.backup_pub = self.create_publisher(Bool, '/robot3/backup_request', 10)

        self.angle = None
        self.distance = None

        self.has_seen = False
        self.last_detect_time = None
        self.no_detect_limit = 1.5

        self.create_subscription(Float32, '/robot3/detected_angle', self.angle_cb, 10)
        self.create_subscription(Float32, '/robot3/detected_distance', self.dist_cb, 10)
        self.create_subscription(Bool, '/robot3/object_detected', self.detect_cb, 10)

        self.target_dist = 0.6

        self.timer = self.create_timer(1.0 / 60.0, self.timer_callback)

        self.get_logger().info("🔥 MoveRobot Override 60Hz 시작 — Nav2 완전 제압 모드")

    # ---------- 콜백 ----------
    def detect_cb(self, msg):
        if msg.data:
            if not self.has_seen:
                self.get_logger().info("✔ 첫 감지 — 추종 시작")
            self.has_seen = True
            self.last_detect_time = time.time()

    def angle_cb(self, msg):
        self.angle = msg.data

    def dist_cb(self, msg):
        self.distance = msg.data

    # ---------- 메인 제어 ----------
    def timer_callback(self):
        twist = Twist()

        # 0) 첫 감지 전 = 아무것도 발행하지 않음
        if not self.has_seen:
            return

        # 1) 감지 정보가 미완성(angle/distance 없음)
        if self.angle is None or self.distance is None:
            return

        angle = self.angle
        dist = self.distance

        # 2) 목표거리 도달 → 반드시 정지 패킷 발행
        if dist <= self.target_dist:
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.pub.publish(twist)
            self.get_logger().info("🏁 목표 거리 도달 — 정지 유지")
            return

        # 3) 회전 제어
        deadzone = 2.0
        if abs(angle) > deadzone:
            twist.angular.z = -angle * 0.01
        else:
            twist.angular.z = 0.0

        # 4) 전진 제어
        err = dist - self.target_dist
        twist.linear.x = min(0.9, err * 0.4)

        # 5) 최종 publish
        self.pub.publish(twist)

        self.get_logger().info(
            f"[OVERRIDE] angle={angle:.1f}°, dist={dist:.2f}m → v={twist.linear.x:.2f}, w={twist.angular.z:.2f}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = MoveRobot()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.pub.publish(Twist())
    node.get_logger().info("노드 종료 — 정지 명령 송신")
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
