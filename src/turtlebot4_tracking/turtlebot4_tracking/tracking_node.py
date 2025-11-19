#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Bool
from geometry_msgs.msg import Twist

class MoveRobot(Node):
    def __init__(self):
        super().__init__('move_robot_realtime')
        self.publisher_ = self.create_publisher(Twist, '/robot3/cmd_vel_track', 10)
        self.finished_pub = self.create_publisher(Bool, '/robot3/mission_finished', 10)
        self.backup_request = self.create_publisher(Bool, '/robot3/backup_request', 10)
        self.angle = None
        self.distance = None
        # :오른쪽을_가리키는_손_모양: 첫 감지 전에는 타임아웃 미적용
        self.has_seen_detect = False
        self.last_detect_time = None
        self.no_detect_seconds = 1.5
        self.create_subscription(Float32, '/robot3/detected_angle', self.angle_callback, 10)
        self.create_subscription(Float32, '/robot3/detected_distance', self.distance_callback, 10)
        self.create_subscription(Bool,   '/robot3/object_detected',  self.detected_callback, 10)
        self.target_distance = 0.1
        self.get_logger().info(":로켓: MoveRobot 시작! (첫 감지 전 정지 대기 → 첫 감지 후 추종)")
        
    def detected_callback(self, msg: Bool):
        if msg.data:
            if not self.has_seen_detect:
                self.get_logger().info(":흰색_확인_표시: 첫 감지! 추종 시작")
                self.has_seen_detect = True
            self.last_detect_time = time.time()

    def angle_callback(self, msg: Float32):
        self.angle = msg.data
    
    def distance_callback(self, msg: Float32):
        self.distance = msg.data
    
    def control_loop(self):
        twist = Twist()
        # 0) 첫 감지 전에는 항상 정지 (뒤에 있다가 앞으로 나와도 OK)
        if not self.has_seen_detect:
            self.publisher_.publish(Twist())
            return True
        # 1) 첫 감지 이후부터 감지 소실 타임아웃 적용
        if self.last_detect_time is None or (time.time() - self.last_detect_time) > self.no_detect_seconds:
            self.publisher_.publish(Twist())
            self.get_logger().warn(":출입금지: 감지 소실 → 로봇 정지!")
            # 필요시 백업 요청/미션 종료 알림
            finish_msg = Bool(data=True)
            self.finished_pub.publish(finish_msg)
            self.backup_request.publish(finish_msg)
            self.get_logger().info(":경광등: Mission Finished (Object Lost)")
            return False  # 소실 시 종료 유지(원하면 True로 바꿔 정지 유지)
        


































































































        # 2) 각도·거리 값 없으면 대기
        if self.angle is None or self.distance is None:
            return True
        angle = self.angle
        distance = self.distance
        # 3) 회전 제어
        angle_deadzone = 2.0
        twist.angular.z = -angle * 0.01 if abs(angle) > angle_deadzone else 0.0
        # 4) 전진 제어
        if distance > self.target_distance:
            error = distance - self.target_distance
            twist.linear.x = min(1.0, error * 0.4)
        else:
            # 목표 거리 도달 → 정지 및 종료(원하면 계속 정지 유지로 변경 가능)
            self.publisher_.publish(Twist())
            self.get_logger().info(":체크무늬_깃발: 목표 거리 도달 → 정지 완료")
            self.finished_pub.publish(Bool(data=True))
            return False
        # 5) 정상 이동
        self.publisher_.publish(twist)
        self.get_logger().info(
            f"[CTRL] angle={angle:.2f}°, dist={distance:.2f}m → v={twist.linear.x:.2f}, w={twist.angular.z:.2f}"
        )
        return True
    
def main(args=None):
    rclpy.init(args=args)
    node = MoveRobot()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            if not node.control_loop():
                break
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    node.publisher_.publish(Twist())  # 안전 정지
    node.get_logger().info("Node shutting down. Sending final stop command.")
    node.destroy_node()
    rclpy.shutdown()
if __name__ == "__main__":
    main()