"""01장 실습: 로봇이 내는 /odom 을 subscribe 해서 위치 x, y와 방향을 출력하는 노드."""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def yaw_from_quaternion(q):
	"""쿼터니언(x, y, z, w) → 바닥 평면에서 바라보는 방향 [rad]."""
	return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class OdomListener(Node):
	def __init__(self):
		super().__init__('odom_listener')
		self.create_subscription(Odometry, 'odom', self.on_odom, 10)
		self.count = 0

	def on_odom(self, msg):
		self.count += 1
		if self.count % 25:  # odom은 1초에 50번 온다. 25번에 한 번(0.5초마다)만 출력
			return
		p = msg.pose.pose.position
		yaw = yaw_from_quaternion(msg.pose.pose.orientation)
		self.get_logger().info(f'x={p.x:+.3f} m  y={p.y:+.3f} m  방향={math.degrees(yaw):+.1f}°')


def main():
	rclpy.init()
	node = OdomListener()
	try:
		rclpy.spin(node)
	except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C · 종료 신호로 끌 때
		pass
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
