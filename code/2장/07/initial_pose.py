"""07장 실습: /initialpose 로 AMCL에 초기 위치를 보내고, /amcl_pose 를 받아 위치와 σ(퍼짐)를 출력하는 노드.

RViz의 2D Pose Estimate가 하는 일을 코드로 한다.
사용: python3 initial_pose.py [x y 방향]   (단위 m, m, °. 인자가 없으면 HOME 0 0 -90)
"""
import argparse
import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

HOME = (0.0, 0.0, -90.0)  # [m, m, °] 05장 출발 테이프 = 지도 (0, 0). 로봇은 지도 −y 쪽을 본다
XY_STD = 0.5  # [m] 초기 위치의 퍼짐 σ. RViz 2D Pose Estimate와 같은 값
YAW_STD = 15.0  # [°] 방향의 퍼짐 σ. RViz와 같은 값


def yaw_from_quaternion(q):
	"""쿼터니언(x, y, z, w) → 바닥 평면에서 바라보는 방향 [rad]. 01장 odom_listener.py와 같다."""
	return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class InitialPose(Node):
	def __init__(self, x, y, yaw_deg):
		super().__init__('initial_pose')
		self.target = (x, y, yaw_deg)
		self.sent = False
		self.pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
		# AMCL은 /amcl_pose 를 Reliable + Transient Local(마지막 1개 보관)로 낸다.
		# 같은 QoS로 받아야 켜자마자 AMCL이 보관해 둔 마지막 위치도 받는다
		latched = QoSProfile(
			depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
		self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self.on_pose, latched)
		self.create_timer(0.5, self.send_once)

	def send_once(self):
		if self.sent:
			return
		# AMCL과 연결되기 전에 보내면 버려진다 (02장 square_drive.py와 같은 이유).
		# 구독자 수가 아니라 이름(amcl)을 본다: ros2 topic echo 같은 다른 구독자만 있을 때 보내 버리지 않게
		if not any(s.node_name == 'amcl' for s in self.get_subscriptions_info_by_topic('initialpose')):
			self.get_logger().info('/initialpose 를 받는 노드(amcl)를 기다리는 중...')
			return
		x, y, yaw_deg = self.target
		yaw = math.radians(yaw_deg)
		msg = PoseWithCovarianceStamped()
		msg.header.frame_id = 'map'  # AMCL은 map 기준이 아닌 초기 위치를 무시한다
		msg.header.stamp = self.get_clock().now().to_msg()
		msg.pose.pose.position.x = x
		msg.pose.pose.position.y = y
		msg.pose.pose.orientation.z = math.sin(yaw / 2.0)  # 방향 → 쿼터니언 (바닥 평면 회전만)
		msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
		# covariance = 6×6 표를 한 줄로 편 36칸. [0] x, [7] y, [35] 방향의 분산(σ²). 0이면 입자가 한 점에 모인다
		msg.pose.covariance[0] = XY_STD ** 2
		msg.pose.covariance[7] = XY_STD ** 2
		msg.pose.covariance[35] = math.radians(YAW_STD) ** 2
		self.pub.publish(msg)
		self.sent = True
		self.get_logger().info(f'초기 위치 보냄: x={x:+.2f} m  y={y:+.2f} m  방향={yaw_deg:+.0f}°')

	def on_pose(self, msg):
		p = msg.pose.pose.position
		yaw = math.degrees(yaw_from_quaternion(msg.pose.pose.orientation))
		c = msg.pose.covariance
		self.get_logger().info(
			f'amcl_pose: x={p.x:+.3f} m  y={p.y:+.3f} m  방향={yaw:+.1f}°  '
			f'(σx={math.sqrt(c[0]):.3f} m  σy={math.sqrt(c[7]):.3f} m  σ방향={math.degrees(math.sqrt(c[35])):.1f}°)')


def main():
	parser = argparse.ArgumentParser(description='AMCL에 초기 위치를 보내고 /amcl_pose 를 출력한다')
	parser.add_argument('x', type=float, nargs='?', default=HOME[0], help='지도 x [m] (기본: HOME)')
	parser.add_argument('y', type=float, nargs='?', default=HOME[1], help='지도 y [m]')
	parser.add_argument('yaw_deg', type=float, nargs='?', default=HOME[2], help='방향 [°]')
	args = parser.parse_args()

	rclpy.init()
	node = InitialPose(args.x, args.y, args.yaw_deg)
	try:
		rclpy.spin(node)
	except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C · 종료 신호로 끌 때
		pass
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
