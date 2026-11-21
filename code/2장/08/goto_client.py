"""08장 실습: Nav2에 목표 하나를 액션으로 보내고, 피드백(남은 거리)과 결과를 출력한다.

사용: python3 goto_client.py X Y YAW_DEG [--cancel-after 초]
  X, Y     목표 위치 [m] (map 기준)
  YAW_DEG  도착해서 바라볼 방향 [도] (map 기준. 0 = 지도 +x 쪽, 90 = 지도 +y 쪽)
  예) python3 goto_client.py 0.0 -0.80 -90     (예시 지도의 배송지 A — 적재장(HOME) 반대편)
Ctrl+C (또는 터미널 창 닫기) = 목표 취소. 로봇이 멈췄다는 답을 받고 끝난다.
한 번 더 Ctrl+C = 기다리지 않고 바로 끝낸다 (이때는 로봇이 계속 갈 수 있다).
끝 코드: 도착(SUCCEEDED)이면 0, 그 밖(실패 · 거절 · 취소 · Nav2 없음)은 1 — 10장 aruco_align.py 와 같다.
"""
import argparse
import math
import os
import signal
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

STATUS = {
	GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED (도착)',
	GoalStatus.STATUS_CANCELED: 'CANCELED (취소됨)',
	GoalStatus.STATUS_ABORTED: 'ABORTED (실패)',
}
# 자주 보는 error_code. 100번대 = 경로 따라가기(controller), 200번대 = 경로 짜기(planner)
ERROR_HINT = {
	102: 'TF를 못 찾았다 (로봇 · PC 시계가 다르거나 bringup · AMCL이 멈췄다)',
	104: '0.3초 넘게 안전한 움직임을 못 찾았다 (벽 · 장애물에 너무 붙었다)',
	105: '30초 동안 0.15 m도 못 갔다 (막혔거나 토크가 꺼졌다)',
	204: '목표가 지도 밖이다',
	208: '목표까지 갈 길이 없다 (벽 속 · 벽 너머)',
}


class GoToClient(Node):
	def __init__(self):
		super().__init__('goto_client')
		self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
		self.send_future = None  # 목표를 보낸 뒤 "받았다 / 거절" 답이 여기 온다
		self.goal_handle = None  # 수락된 목표. 취소할 때 쓴다
		self.result_future = None  # 목표가 끝나면 결과가 여기 온다
		self.last_print = 0.0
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

	def on_feedback(self, msg):
		now = time.monotonic()
		if now - self.last_print < 1.0:  # Nav2는 피드백을 1초에 수십 번 보낸다. 1초에 한 줄만
			return
		self.last_print = now
		fb = msg.feedback
		self.get_logger().info(f'남은 거리 {fb.distance_remaining:.2f} m, 복구 {fb.number_of_recoveries}회')

	def send(self, x, y, yaw_deg):
		"""목표를 보낸다. 수락되면 True."""
		goal = NavigateToPose.Goal()
		goal.pose.header.frame_id = 'map'  # 좌표의 기준. 비워 두면 Nav2가 목표를 버린다
		# stamp 은 0 (= '가장 최근 TF로') 으로 둔다. PC 시계로 찍으면, AP 모드라 시계가 안 맞는 로봇에서
		# Nav2가 그 시각의 TF를 못 찾아 곧바로 ABORTED, error_code=102 (TF_ERROR) 가 난다
		goal.pose.pose.position.x = x
		goal.pose.pose.position.y = y
		yaw = math.radians(yaw_deg)
		goal.pose.pose.orientation.z = math.sin(yaw / 2.0)  # 바닥에서 도는 각도(yaw) → 쿼터니언
		goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

		end = time.monotonic() + 5.0  # 액션 서버(Nav2)가 보일 때까지 최대 5초
		while not self.client.server_is_ready():
			if self.stop_requested:
				return False  # 아직 아무것도 안 보냈으니 그냥 끝낸다
			if time.monotonic() > end:
				self.get_logger().error('navigate_to_pose 액션 서버가 없다. 로봇에서 Nav2를 켰는지, ROS_DOMAIN_ID가 같은지 확인')
				return False
			rclpy.spin_once(self, timeout_sec=0.1)
		self.get_logger().info(f'목표 보냄: x={x:+.2f} m, y={y:+.2f} m, 방향 {yaw_deg:+.0f}°')
		self.last_print = time.monotonic()  # 첫 줄은 1초 뒤에. 경로를 짜기 전에는 남은 거리가 0으로 온다
		self.send_future = self.client.send_goal_async(goal, feedback_callback=self.on_feedback)
		return self.wait_accepted()

	def wait_accepted(self):
		"""보낸 목표의 답을 최대 5초 기다린다. Ctrl+C를 눌렀어도 답은 받는다 (그래야 취소할 수 있다)."""
		if not self.spin_until(self.send_future, timeout_sec=5.0, stop_early=False):
			self.get_logger().error('Nav2가 5초 안에 답하지 않았다. 로봇이 움직이면 비상 취소 명령을 쓴다 (Wi-Fi · 로봇 CPU 확인)')
			return False
		handle = self.send_future.result()
		if not handle.accepted:
			self.get_logger().error('목표가 거절됐다. 2D Pose Estimate로 초기 위치를 찍었는지 확인')
			return False
		self.goal_handle = handle
		self.result_future = handle.get_result_async()
		self.get_logger().info('목표 수락됨')
		return True

	def cancel(self):
		"""진행 중인 목표를 취소하고, Nav2가 '취소됨' 결과를 보낼 때까지 기다린다."""
		if self.result_future is None or self.result_future.done():
			return
		self.get_logger().warn('목표 취소 요청')
		self.spin_until(self.goal_handle.cancel_goal_async(), timeout_sec=5.0, stop_early=False)
		self.spin_until(self.result_future, timeout_sec=5.0, stop_early=False)

	def report(self):
		"""결과를 출력한다. 도착(SUCCEEDED)이면 True."""
		if self.result_future is None:
			return False  # 수락된 목표가 없다
		if not self.result_future.done():
			self.get_logger().error('결과를 못 받았다. 로봇이 섰는지 보고, 안 섰으면 비상 취소 명령을 쓴다')
			return False
		response = self.result_future.result()
		code = response.result.error_code
		self.get_logger().info(f'결과: {STATUS.get(response.status, response.status)}, '
			f'error_code={code} {ERROR_HINT.get(code, "")}')
		return response.status == GoalStatus.STATUS_SUCCEEDED


def finite(text):
	"""인자 검사: nan · inf를 목표로 보내면 Nav2가 어떻게 움직일지 모른다."""
	value = float(text)
	if not math.isfinite(value):
		raise argparse.ArgumentTypeError(f'{text}: 보통 숫자를 넣는다 (nan · inf는 안 된다)')
	return value


def main():
	parser = argparse.ArgumentParser(description='Nav2에 목표 하나 보내기 (Ctrl+C = 목표 취소)')
	parser.add_argument('x', type=finite, help='목표 x [m] (map 기준)')
	parser.add_argument('y', type=finite, help='목표 y [m] (map 기준)')
	parser.add_argument('yaw_deg', type=finite, help='도착해서 바라볼 방향 [도] (map 기준)')
	parser.add_argument('--cancel-after', type=float, metavar='초', help='이 시간 안에 안 끝나면 취소한다')
	args = parser.parse_args()

	# Ctrl+C는 rclpy가 아니라 이 노드(on_stop_signal)가 받는다.
	# 받는 즉시 프로그램을 끊으면 Nav2는 목표로 계속 간다 → 표시만 해 두고 취소부터 한다
	rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
	node = GoToClient()
	if node.send(args.x, args.y, args.yaw_deg) and not node.spin_until(node.result_future, args.cancel_after):
		node.get_logger().warn('Ctrl+C' if node.stop_requested else f'{args.cancel_after:g}초가 지났다')
		node.cancel()
	is_arrived = node.report()
	node.destroy_node()
	rclpy.try_shutdown()
	sys.exit(0 if is_arrived else 1)  # 끝 코드로 도착 여부를 알린다 (셸 && · Physical Labs 코드 블록)


if __name__ == '__main__':
	main()
