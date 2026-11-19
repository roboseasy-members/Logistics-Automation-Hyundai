"""04장 실습: TF로 로봇 위치 · 라이다 위치를 읽고, 라이다 앞 1 m 점을 odom 좌표로 바꾸는 노드."""
import math

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener


def yaw_from_quaternion(q):
	"""쿼터니언(x, y, z, w) → 바닥 평면에서 바라보는 방향 [rad]. 01장 odom_listener.py와 같다."""
	return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class TfListener(Node):
	def __init__(self):
		super().__init__('tf_listener')
		self.buffer = Buffer()  # 받은 TF를 10초 동안 쌓아 두는 곳
		self.listener = TransformListener(self.buffer, self)  # /tf, /tf_static 을 받아 buffer에 넣는다
		self.lidar_printed = False
		self.create_timer(0.5, self.tick)  # 0.5초마다 tick() 호출

	def tick(self):
		try:
			# lookup_transform(기준, 대상, 시각) = "대상이 기준에서 어디에 있나"
			# Time() = "가장 최근 값". now()로 물으면 아직 안 온 미래라서 실패한다
			robot = self.buffer.lookup_transform('odom', 'base_footprint', Time())
			lidar = self.buffer.lookup_transform('base_footprint', 'lidar_link', Time())
			# 라이다 → base_footprint → odom 두 단계를 tf2가 이어 준다
			odom_from_lidar = self.buffer.lookup_transform('odom', 'lidar_link', Time())
		except TransformException as error:
			self.get_logger().info(f'TF를 아직 못 받음: {error}')
			return

		if not self.lidar_printed:  # 정적 TF라 값이 안 바뀐다. 한 번만 출력
			t = lidar.transform.translation
			self.get_logger().info(f'라이다는 로봇 중심에서 x={t.x:+.3f} y={t.y:+.3f} z={t.z:+.3f} m')
			self.lidar_printed = True

		p = robot.transform.translation
		yaw = math.degrees(yaw_from_quaternion(robot.transform.rotation))

		# 라이다가 "내 앞 1 m"라고 본 점이 odom 기준으로는 어디인지
		point = PointStamped()
		point.header.frame_id = 'lidar_link'
		point.point.x = 1.0
		in_odom = do_transform_point(point, odom_from_lidar)
		self.get_logger().info(
			f'로봇 x={p.x:+.3f} y={p.y:+.3f} 방향={yaw:+.1f}° | '
			f'라이다 앞 1 m 점 = odom ({in_odom.point.x:+.3f}, {in_odom.point.y:+.3f})')


def main():
	rclpy.init()
	node = TfListener()
	try:
		rclpy.spin(node)  # 타이머와 TF 받기(/tf, /tf_static 콜백)를 함께 돌린다
	except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C · 종료 신호로 끌 때
		pass
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
