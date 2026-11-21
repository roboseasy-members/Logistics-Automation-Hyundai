"""08장 실습: 프런티어를 골라 Nav2로 보내며 지도를 스스로 넓히는 탐색 노드 (PC에서 실행).

/map(Cartographer)에서 프런티어를 찾아 navigate_to_pose 목표로 보내고, 갈 곳이 없으면 출발 자리로 돌아온다.
실행 전: 로봇에서 Cartographer와 Nav2(탐색 모드)가 켜져 있고 PC RViz가 열려 있어야 한다 (08장 5절).
Ctrl+C (또는 터미널 창 닫기) = 가고 있던 목표를 취소하고 끝낸다 (07장 goto_client.py와 같은 방법).
한 번 더 Ctrl+C = 기다리지 않고 바로 끝낸다 (이때는 로봇이 계속 갈 수 있다).
"""
import math
import os
import signal
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import ColorRGBA
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

import frontier_core as fc

GOAL_TIMEOUT = 90.0  # [s] 목표 하나에 주는 시간. 넘으면 취소하고 다음 프런티어로
MAX_GOALS = 15  # 안전장치: 목표를 이만큼 보냈으면 그만 고르고 출발 자리로 돌아온다
MAP_WAIT = 2.0  # [s] 고르기 전에 기다린다. Cartographer는 /map을 1초마다 새로 낸다
STATUS = {
	GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
	GoalStatus.STATUS_CANCELED: 'CANCELED',
	GoalStatus.STATUS_ABORTED: 'ABORTED',
}
GREEN, GRAY, ORANGE = ColorRGBA(g=1.0, a=1.0), ColorRGBA(r=0.5, g=0.5, b=0.5, a=1.0), ColorRGBA(r=1.0, g=0.5, a=1.0)


def yaw_from_quaternion(q):
	"""쿼터니언 → 바닥 평면에서 바라보는 방향 [rad] (01장 odom_listener.py와 같은 식)."""
	return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Explorer(Node):
	def __init__(self):
		super().__init__('frontier_explorer')
		# /map은 Cartographer가 RELIABLE + TRANSIENT_LOCAL로 낸다 (늦게 켜도 마지막 지도를 받는다)
		map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
		self.create_subscription(OccupancyGrid, 'map', self.on_map, map_qos)
		self.tf_buffer = Buffer()
		self.tf_listener = TransformListener(self.tf_buffer, self)
		self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
		self.marker_pub = self.create_publisher(Marker, 'explore/frontiers', 10)
		self.create_timer(1.0, self.publish_markers)  # RViz에서 표시를 늦게 추가해도 보이게 1초마다 다시 보낸다
		self.map = None
		self.markers = []
		self.stop_requested = False  # Ctrl+C · 창 닫기 · 종료 신호를 받으면 True
		for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
			signal.signal(sig, self.on_stop_signal)

	def on_stop_signal(self, signum, frame):
		"""신호를 받으면 그 자리에서 끊지 않고 '그만' 표시만 한다. 취소는 기다리는 반복문이 안전한 때에 한다."""
		if self.stop_requested and signum == signal.SIGINT:  # 두 번째 Ctrl+C: 취소 답을 기다리지 않고 바로 끝낸다
			try:
				os.write(2, '\n강제 종료. 로봇이 계속 가면 비상 취소 명령을 쓴다\n'.encode())
			except OSError:
				pass  # 터미널 창이 이미 닫혔다
			os._exit(1)
		self.stop_requested = True  # 창을 닫으면 SIGHUP이 두 번 온다. 두 번째도 표시만 하고 취소는 끝까지 한다

	def spin_until(self, future, timeout_sec=None, stop_early=True):
		"""future가 끝날 때까지 (timeout_sec가 있으면 그때까지) 콜백을 돌린다. 끝났으면 True.
		stop_early면 '그만' 표시가 생기는 대로 기다리기를 그만둔다."""
		end = None if timeout_sec is None else time.monotonic() + timeout_sec
		while not future.done() and (end is None or time.monotonic() < end):
			if stop_early and self.stop_requested:
				break
			rclpy.spin_once(self, timeout_sec=0.1)  # 0.1초마다 깨어나 '그만' 표시를 본다
		return future.done()

	def on_map(self, msg):
		self.map = msg

	def wait(self, seconds):
		"""seconds 동안 콜백(지도 · TF 받기)을 돌리며 기다린다. '그만' 표시가 생기면 바로 그만둔다."""
		end = time.monotonic() + seconds
		while time.monotonic() < end and not self.stop_requested:
			rclpy.spin_once(self, timeout_sec=0.1)

	def robot_pose(self):
		"""map 기준 로봇 위치 (x, y, yaw). TF가 아직 없으면 None."""
		try:
			t = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
		except TransformException:
			return None
		return t.transform.translation.x, t.transform.translation.y, yaw_from_quaternion(t.transform.rotation)

	def go_to(self, x, y, yaw):
		"""Nav2에 목표 하나를 보내고 끝날 때까지 기다린다. Ctrl+C · 시간 초과면 취소하고 '취소됨' 답까지 기다린다.

		돌려주는 값: 'SUCCEEDED'(도착) · 'ABORTED'(Nav2가 포기) · 'ABORTED 0'(오류 번호 없이 포기) · 'CANCELED'(누가 취소)
		· 'REJECTED'(거절) · 'NO_ANSWER'(Nav2가 5초 안에 답하지 않음) · 'TIMEOUT'(내가 취소) · 'STOPPED'(Ctrl+C)
		"""
		if self.stop_requested:  # Ctrl+C 뒤에는 새 목표를 보내지 않는다
			return 'STOPPED'
		goal = NavigateToPose.Goal()
		goal.pose.header.frame_id = 'map'
		goal.pose.header.stamp = self.get_clock().now().to_msg()
		goal.pose.pose.position.x = x
		goal.pose.pose.position.y = y
		goal.pose.pose.orientation.z = math.sin(yaw / 2.0)  # yaw → 쿼터니언 (07장과 같다)
		goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
		send_future = self.nav.send_goal_async(goal)
		# '받았다 / 거절' 답은 Ctrl+C를 눌렀어도 받는다. 받아야 취소할 수 있다
		if not self.spin_until(send_future, timeout_sec=5.0, stop_early=False):
			self.get_logger().error('Nav2가 5초 안에 답하지 않았다 (터미널 ③ 로그 · Wi-Fi 확인). 로봇이 움직이면 RViz를 닫고 비상 취소 명령')
			return 'NO_ANSWER'
		handle = send_future.result()
		if not handle.accepted:
			self.get_logger().error('Nav2가 목표를 거절했다 (Nav2가 다 켜졌는지 확인한다)')
			return 'REJECTED'
		result_future = handle.get_result_async()
		finished = self.spin_until(result_future, timeout_sec=GOAL_TIMEOUT)  # Ctrl+C면 바로 그만 기다린다
		if not finished:  # Ctrl+C 또는 시간 초과 → 내가 취소하고, Nav2가 '취소됨'이라고 답할 때까지 기다린다
			if self.stop_requested:
				self.get_logger().warn('Ctrl+C → 가고 있던 목표를 취소한다')
			else:
				self.get_logger().warn(f'{GOAL_TIMEOUT:.0f}초 안에 못 갔다 → 이 목표를 취소한다')
			self.spin_until(handle.cancel_goal_async(), timeout_sec=5.0, stop_early=False)
			if not self.spin_until(result_future, timeout_sec=5.0, stop_early=False):
				self.get_logger().error('취소 답을 못 받았다. 로봇이 섰는지 보고, 안 섰으면 비상 취소 명령')
				return 'NO_ANSWER'
		response = result_future.result()
		status = STATUS.get(response.status, str(response.status))
		self.get_logger().info(f'결과 {status} error_code={response.result.error_code}')
		if not finished:
			return 'STOPPED' if self.stop_requested else 'TIMEOUT'
		if status == 'ABORTED' and response.result.error_code == 0:
			return 'ABORTED 0'  # 다른 목표가 끼어들었거나 Nav2가 멈췄다 (07장 5-3절)
		return status

	def show(self, report, goal, res, ox, oy):
		"""프런티어 칸(초록 = 후보, 회색 = 버린 묶음)과 다음 목표(주황 화살표)를 RViz용 Marker로 만든다."""
		cells = Marker(type=Marker.CUBE_LIST, ns='frontier', id=0, color=GREEN)
		cells.header.frame_id = 'map'
		cells.pose.orientation.w = 1.0
		cells.scale.x = cells.scale.y = cells.scale.z = res
		for r in report:
			for cell in r['cells']:
				x, y = fc.to_xy(cell, res, ox, oy)
				cells.points.append(Point(x=x, y=y))
				cells.colors.append(GREEN if r['why'] in ('후보', '선택') else GRAY)
		cells.action = Marker.ADD if cells.points else Marker.DELETE
		arrow = Marker(type=Marker.ARROW, ns='frontier', id=1, color=ORANGE, action=Marker.DELETE)
		arrow.header.frame_id = 'map'
		if goal is not None:
			arrow.action = Marker.ADD
			arrow.pose.position.x, arrow.pose.position.y = fc.to_xy(goal, res, ox, oy)
			arrow.pose.orientation.z, arrow.pose.orientation.w = math.sin(goal[2] / 2.0), math.cos(goal[2] / 2.0)
			arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.25, 0.05, 0.05
		self.markers = [cells, arrow]
		self.publish_markers()

	def publish_markers(self):
		for m in self.markers:
			self.marker_pub.publish(m)

	def run(self):
		"""탐색 반복. Ctrl+C('그만' 표시)가 생기면 새 목표를 보내지 않고 돌아간다."""
		while not self.stop_requested:
			has_map, has_tf, has_nav = self.map is not None, self.robot_pose() is not None, self.nav.server_is_ready()
			if has_map and has_tf and has_nav:
				break
			self.get_logger().info(f'기다리는 중: /map {"OK" if has_map else "아직"}, TF map → base_footprint '
				f'{"OK" if has_tf else "아직"}, Nav2 {"OK" if has_nav else "아직"}', throttle_duration_sec=5.0)
			rclpy.spin_once(self, timeout_sec=0.1)
		if self.stop_requested:
			return
		home = self.robot_pose()
		self.get_logger().info(f'출발 자리 ({home[0]:+.2f}, {home[1]:+.2f}) 방향 {math.degrees(home[2]):+.0f}°를 기억했다')
		visited = []  # 보냈던 목표의 map 좌표 [m]. 지도가 커지면 원점이 바뀌어 칸 번호가 달라지므로 미터로 기억한다
		for n in range(1, MAX_GOALS + 1):
			self.wait(MAP_WAIT)
			if self.stop_requested:
				return
			info = self.map.info
			res, ox, oy = info.resolution, info.origin.position.x, info.origin.position.y
			grid = np.array(self.map.data, dtype=np.int8).reshape(info.height, info.width)
			x, y, _ = self.robot_pose()
			goal, report = fc.choose_goal(grid, res, fc.to_cell(x, y, res, ox, oy),
				[fc.to_cell(vx, vy, res, ox, oy) for vx, vy in visited])
			self.show(report, goal, res, ox, oy)
			self.get_logger().info(f'[{n}] 프런티어 묶음 {len(report)}개: {fc.describe(report)}')
			if goal is None:
				self.get_logger().info('갈 프런티어가 없다 → 탐색 끝')
				break
			gx, gy = fc.to_xy(goal, res, ox, oy)
			visited.append((gx, gy))
			self.get_logger().info(f'[{n}] 목표 ({gx:+.2f}, {gy:+.2f}) 방향 {math.degrees(goal[2]):+.0f}°')
			result = self.go_to(gx, gy, goal[2])
			if self.stop_requested:
				return  # Ctrl+C: 가고 있던 목표는 go_to()가 이미 취소했다
			if result in ('REJECTED', 'NO_ANSWER', 'CANCELED', 'ABORTED 0'):  # 다음 목표를 보내면 안 되는 결과
				self.get_logger().warn(f'{result} → 탐색을 멈춘다')
				return
		else:
			self.get_logger().warn(f'목표를 {MAX_GOALS}개 보냈다 → 탐색을 멈춘다')
		self.get_logger().info('출발 자리로 돌아간다')
		self.go_to(*home)
		self.get_logger().info('끝. 로봇에서 지도를 저장한다: ros2 run lekiwi_cartographer save_map.sh')


def main():
	# Ctrl+C는 rclpy가 아니라 이 노드(on_stop_signal)가 받는다 (07장 goto_client.py와 같다).
	# 받는 즉시 프로그램을 끊으면 Nav2는 목표로 계속 간다 → 표시만 해 두고 취소부터 한다
	rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
	node = Explorer()
	node.run()
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
