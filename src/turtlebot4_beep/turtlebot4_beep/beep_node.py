#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import rclpy
from rclpy.node import Node
from irobot_create_msgs.msg import AudioNoteVector, AudioNote
from builtin_interfaces.msg import Duration   # Duration 메시지 추가
class BeepNode(Node):
    def __init__(self):
        super().__init__('beep_node')
        self.get_logger().info(":turtle: 터틀봇4 뽀삐뽀 소리내기 노드 시작!")
        # /cmd_audio 토픽 퍼블리셔 생성
        self.audio_pub = self.create_publisher(AudioNoteVector, '/robot1/cmd_audio', 10)
        # 2초마다 콜백 실행
        self.timer = self.create_timer(2.0, self.timer_callback)
        self.toggle = True
    def timer_callback(self):
        msg = AudioNoteVector()
        note = AudioNote()
        # Duration 타입으로 소리 길이 지정 (0.5초)
        note.max_runtime = Duration(sec=0, nanosec=500_000_000)
        # 번갈아 주파수 변경 (뽀 / 삐)
        if self.toggle:
            note.frequency = 440  # A4 음 - 뽀~
            self.get_logger().info("뽀~ :loud_sound:")
        else:
            note.frequency = 880  # A5 음 - 삐~
            self.get_logger().info("삐~ :loud_sound:")
        msg.notes.append(note)
        self.audio_pub.publish(msg)
        self.toggle = not self.toggle
def main(args=None):
    rclpy.init(args=args)
    node = BeepNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
if __name__ == '__main__':
    main()
