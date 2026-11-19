"""09장 실습 도구: 가짜 Nav2 — 로봇 없이 mission.py를 시험한다 (속을 읽지 않고 써도 된다).

navigate_to_pose 액션 서버를 흉내 낸다: 목표까지 직선으로 SPEED m/s로 '가는 척'하며 피드백을 보낸다.
/odom · /amcl_pose · /lekiwi/motor/ready 도 흉내 낸다. 출발 위치는 HOME (0, 0, -90°).
  python3 fake_nav2.py                 모든 목표 성공
  python3 fake_nav2.py --fail A        A로 가는 목표는 늘 실패 (ABORTED, error_code 105)
  python3 fake_nav2.py --fail B:1      B는 한 번 실패한 뒤 성공 (--fail 은 여러 번 써도 된다)
  python3 fake_nav2.py --ready-off 18  첫 목표를 받고 18초 뒤 모터 토크가 꺼진 척 (/lekiwi/motor/ready = false)
⚠️ 로봇과 다른 ROS_DOMAIN_ID + ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST 인 터미널에서만 켠다.
"""
import argparse
import math
import os
import sys
import time
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool

STATIONS_FILE = Path(__file__).with_name('stations.yaml')
SPEED = 0.08  # [m/s] 진짜 LeKiwi Nav2 상한과 같다. 빨리 시험하려면 0.3으로
FAILED_TO_MAKE_PROGRESS = 105  # nav2_msgs/action/FollowPath 의 오류 코드 (30초 동안 진척 없음)
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class FakeNav2(Node):
	def __init__(self, fail, ready_off):
		super().__init__('fake_nav2')
		self.fail = fail  # (x, y) → 남은 실패 횟수, -1 = 늘 실패
		self.ready_off_after = ready_off
		self.ready_timer = None
		self.stopping = False  # Ctrl+C로 끌 때 가던 목표를 정리하려고
		self.x, self.y, self.yaw = 0.0, 0.0, math.radians(-90)  # HOME = 출발 테이프
		self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
		self.amcl_pub = self.create_publisher(PoseWithCovarianceStamped, 'amcl_pose', LATCHED)
		self.ready_pub = self.create_publisher(Bool, 'lekiwi/motor/ready', LATCHED)
		self.ready_pub.publish(Bool(data=True))
		self.publish_amcl()
		self.create_timer(0.02, self.publish_odom)  # 진짜 베이스처럼 50 Hz
		self.server = ActionServer(
			self, NavigateToPose, 'navigate_to_pose', self.execute,
			cancel_callback=lambda _handle: CancelResponse.ACCEPT,
			callback_group=ReentrantCallbackGroup())  # 가는 중에도 취소 요청을 받으려면
		self.get_logger().info('가짜 Nav2 준비. 출발 위치 HOME (0.00, 0.00, -90°)')

	def ready_off(self):
		self.ready_timer.cancel()
		self.ready_pub.publish(Bool(data=False))
		self.get_logger().warn('모터 토크가 꺼진 척 (/lekiwi/motor/ready = false)')

	def publish_odom(self):
		msg = Odometry()
		msg.header.stamp = self.get_clock().now().to_msg()
		msg.header.frame_id = 'odom'
		msg.pose.pose.position.x, msg.pose.pose.position.y = self.x, self.y
		self.odom_pub.publish(msg)

	def publish_amcl(self):
		msg = PoseWithCovarianceStamped()
		msg.header.stamp = self.get_clock().now().to_msg()
		msg.header.frame_id = 'map'
		msg.pose.pose.position.x, msg.pose.pose.position.y = self.x, self.y
		msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
		self.amcl_pub.publish(msg)

	def should_fail(self, gx, gy):
		for (x, y), left in self.fail.items():
			if math.hypot(gx - x, gy - y) < 0.05 and left != 0:
				self.fail[(x, y)] = left - 1 if left > 0 else -1
				return True
		return False

	def execute(self, handle):
		goal = handle.request.pose
		gx, gy = goal.pose.position.x, goal.pose.position.y
		x0, y0 = self.x, self.y
		duration = math.hypot(gx - x0, gy - y0) / SPEED + 0.5  # +0.5 s: 돌고 서는 시간 흉내
		fail = self.should_fail(gx, gy)
		if self.ready_off_after and self.ready_timer is None:  # 첫 목표부터 시간을 잰다
			self.ready_timer = self.create_timer(self.ready_off_after, self.ready_off)
		self.get_logger().info(f'목표 ({gx:+.2f}, {gy:+.2f}) frame={goal.header.frame_id} 받음'
							   + (' → 이번에는 실패시킨다' if fail else ''))
		start = time.monotonic()
		while not self.stopping:
			elapsed = time.monotonic() - start
			if handle.is_cancel_requested:
				handle.canceled()
				self.get_logger().info('취소 요청 → 멈춤 (CANCELED)')
				return NavigateToPose.Result()
			if fail and elapsed > duration / 2:
				handle.abort()
				self.get_logger().info(f'실패 (ABORTED, error_code {FAILED_TO_MAKE_PROGRESS})')
				return NavigateToPose.Result(error_code=FAILED_TO_MAKE_PROGRESS)
			k = min(elapsed / duration, 1.0)
			self.x, self.y = x0 + (gx - x0) * k, y0 + (gy - y0) * k
			feedback = NavigateToPose.Feedback()
			feedback.current_pose.header.frame_id = 'map'
			feedback.current_pose.pose.position.x, feedback.current_pose.pose.position.y = self.x, self.y
			feedback.distance_remaining = math.hypot(gx - self.x, gy - self.y)
			feedback.navigation_time.sec = int(elapsed)
			handle.publish_feedback(feedback)
			if k >= 1.0:
				q = goal.pose.orientation  # 쿼터니언 → 방향: 01장 yaw_from_quaternion과 같은 식
				self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
				self.publish_amcl()
				handle.succeed()
				self.get_logger().info('도착 (SUCCEEDED)')
				return NavigateToPose.Result()
			time.sleep(0.05)  # 피드백 20 Hz (진짜 Nav2는 더 자주 보낸다)
		handle.abort()
		self.get_logger().info('가짜 Nav2를 끈다 → 가던 목표 중단 (ABORTED)')
		return NavigateToPose.Result()


def main():
	parser = argparse.ArgumentParser(description='가짜 Nav2: 로봇 없이 mission.py를 시험한다')
	parser.add_argument('--fail', action='append', default=[], metavar='이름[:횟수]',
						help='이 스테이션으로 가는 목표를 실패시킨다. 횟수를 빼면 늘 실패')
	parser.add_argument('--ready-off', type=float, default=0.0, metavar='초', help='첫 목표를 받고 몇 초 뒤 모터 토크가 꺼진 척')
	args = parser.parse_args()
	if os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':  # 가짜 /odom · ready 가 진짜 로봇에 섞이면 위험
		sys.exit('fake_nav2 는 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST 이고 로봇과 다른 ROS_DOMAIN_ID 인 터미널에서만 켠다')
	stations = yaml.safe_load(STATIONS_FILE.read_text())
	fail = {}
	for item in args.fail:
		name, _, count = item.partition(':')
		if name not in stations:
			sys.exit(f'--fail {item}: stations.yaml 에 {name} 이(가) 없다')
		fail[(stations[name]['x'], stations[name]['y'])] = int(count) if count else -1
	rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl+C를 KeyboardInterrupt로 받아 깨끗이 끈다
	node = FakeNav2(fail, args.ready_off)
	try:
		rclpy.spin(node, executor=MultiThreadedExecutor())  # 스레드 여러 개: 가는 중에도 취소 요청을 받는다
	except (KeyboardInterrupt, ExternalShutdownException):
		pass
	node.stopping = True  # 가던 목표를 정리할 시간을 준 뒤 끈다
	time.sleep(0.2)
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
