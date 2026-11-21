"""02장 실습: /cmd_vel 을 publish 해서 회전 없이 옆걸음으로 정사각형을 그리는 노드 (옴니 휠).

실행 전: 로봇 bringup + 바퀴 토크 켜기 (ros2 service call /lekiwi/motor/power std_srvs/srv/SetBool "{data: true}")
"""
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

SPEED = 0.10  # [m/s] 로봇 상한은 0.23. 좁은 맵이라 느리게
SIDE = 0.20  # [m] 한 변 길이
RATE = 20  # [Hz] 로봇은 cmd_vel이 0.3초 끊기면 멈추므로 그보다 자주 보낸다

# (앞뒤 x, 옆 y) 방향. +x 앞, +y 왼쪽
SIDES = [
	('앞으로', 1.0, 0.0),
	('왼쪽으로', 0.0, 1.0),
	('뒤로', -1.0, 0.0),
	('오른쪽으로', 0.0, -1.0),
]


class SquareDrive(Node):
	def __init__(self):
		super().__init__('square_drive')
		self.pub = self.create_publisher(Twist, 'cmd_vel', 10)

	def send_for(self, vx, vy, seconds):
		"""seconds 동안 같은 속도 명령을 RATE Hz로 계속 보낸다."""
		msg = Twist()
		msg.linear.x = vx
		msg.linear.y = vy
		end = time.monotonic() + seconds
		while time.monotonic() < end:
			self.pub.publish(msg)
			time.sleep(1.0 / RATE)

	def run(self):
		# 받는 쪽(베이스 컨트롤러)과 연결될 때까지 기다린다. 연결 전에 보낸 메시지는 버려진다
		while self.pub.get_subscription_count() == 0:
			self.get_logger().info('/cmd_vel 을 받는 노드를 기다리는 중...')
			time.sleep(0.5)

		for name, dx, dy in SIDES:
			self.get_logger().info(f'{name} {SIDE} m')
			self.send_for(dx * SPEED, dy * SPEED, SIDE / SPEED)
			self.send_for(0.0, 0.0, 0.5)  # 변 사이에 잠깐 멈춤

		self.get_logger().info('끝. 정지 명령을 보냈다')


def main():
	rclpy.init()
	node = SquareDrive()
	try:
		node.run()
	except KeyboardInterrupt:
		pass  # Ctrl+C로 끊어도 로봇은 cmd_vel이 0.3초 끊기면 스스로 멈춘다
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
