"""09장 실습: 적재장 → 배송지 순회 미션 (Nav2 navigate_to_pose 액션을 스테이션마다 하나씩 보낸다).

주문마다 DOCK(적재장)에서 싣고 배송지에서 내린다. 주문을 다 처리하면 HOME으로 돌아가 배송 보고서를 낸다.
실행 전: 07장 전체 주행 상태 (로봇 bringup + Nav2, PC RViz 열기, 2D Pose Estimate).
  python3 mission.py           싣기 · 내리기를 몇 초 기다리기로 흉내 낸다
  python3 mission.py --enter   스테이션마다 사람이 일을 끝내고 Enter를 누르면 다음으로 간다
멈추기: Ctrl+C 한 번 (또는 터미널 창 닫기) → 진행 중인 목표를 취소하고 보고서를 낸 뒤 끝난다.
한 번 더 Ctrl+C = 기다리지 않고 바로 끝낸다 (이때는 로봇이 계속 갈 수 있다).
"""
import csv
import math
import os
import select
import signal
import sys
import termios
import time
from datetime import datetime
from pathlib import Path

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool

STATIONS_FILE = Path(__file__).with_name('stations.yaml')
ORDERS = [  # (물건, 싣는 곳, 내리는 곳)
	('상자1', 'DOCK', 'A'),
	('상자2', 'DOCK', 'B'),
]
TASK_SECONDS = {'load': 5.0, 'unload': 3.0, 'none': 0.0}  # 싣기 · 내리기 흉내 시간 [s]
LEG_TIMEOUT = 120.0  # [s] 한 구간 최대 시간. Nav2는 실패를 알리기까지 몇 분 걸리기도 한다
RETRIES = 1  # 이동이 실패하면 몇 번 더 해 볼지
WAIT_FOR_ENTER = '--enter' in sys.argv

# /amcl_pose · /lekiwi/motor/ready 는 마지막 값을 붙잡아 두는 토픽이다. 같은 QoS로 받아야 늦게 켜도 바로 온다
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
STATUS = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_CANCELED: 'CANCELED', GoalStatus.STATUS_ABORTED: 'ABORTED'}
HINT = {  # Nav2 결과 error_code → 흔한 원인
	104: '움직일 길을 못 찾음: 벽 · 장애물에 갇힘',
	105: '진척 없음: 30초 동안 0.15 m도 못 감',
	107: 'costmap이 제때 갱신되지 않음: 라이다 · 로봇 CPU 확인',
	204: '목표가 지도 밖: stations.yaml 좌표 확인',
	205: '출발점이 벽에 너무 가까움',
	206: '목표가 벽에 너무 가까움',
	208: '갈 수 있는 경로가 없음',
}


class MissionAbort(Exception):
	"""더 진행하면 안 되는 상황 (Ctrl+C, 모터 꺼짐, Nav2 없음, 위치 모름 등)."""


def yaw_from_quaternion(q):
	"""01장과 같은 함수. 쿼터니언 → 바닥 평면에서 바라보는 방향 [rad]."""
	return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class DeliveryMission(Node):
	def __init__(self):
		super().__init__('delivery_mission')
		self.stations = yaml.safe_load(STATIONS_FILE.read_text())
		self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
		self.sending = None  # 마지막으로 보낸 목표. 중단할 때 이것을 취소한다
		self.motor_ready = None
		self.amcl_pose = None
		self.last_xy = None
		self.distance = 0.0  # /odom 으로 잰 누적 주행 거리 [m]
		self.last_print = 0.0
		self.report = []
		self.create_subscription(Bool, 'lekiwi/motor/ready', self.on_ready, LATCHED)
		self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self.on_amcl, LATCHED)
		self.create_subscription(Odometry, 'odom', self.on_odom, 10)
		self.stop_requested = False  # Ctrl+C · 창 닫기 · 종료 신호를 받으면 True
		for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
			signal.signal(sig, self.on_stop_signal)

	def on_stop_signal(self, signum, frame):
		"""07장과 같다: 그 자리에서 끊지 않고 '그만' 표시만 한다. 멈추기는 check()가 안전한 때에 한다."""
		if self.stop_requested and signum == signal.SIGINT:  # 두 번째 Ctrl+C: 취소 답을 기다리지 않고 바로 끝낸다
			try:
				os.write(2, '\n강제 종료. 로봇이 계속 가면 비상 취소 명령을 쓴다\n'.encode())
			except OSError:
				pass  # 터미널 창이 이미 닫혔다
			os._exit(1)
		self.stop_requested = True  # 창을 닫으면 SIGHUP이 두 번 온다. 두 번째도 표시만 하고 취소는 끝까지 한다

	def spin_until(self, future, timeout_sec=None, stop_early=True):
		"""07장과 같다: future가 끝날 때까지 (timeout_sec가 있으면 그때까지) 콜백을 돌린다. 끝났으면 True.
		stop_early면 '그만' 표시가 생기는 대로 기다리기를 그만둔다."""
		end = None if timeout_sec is None else time.monotonic() + timeout_sec
		while not future.done() and (end is None or time.monotonic() < end):
			if stop_early and self.stop_requested:
				break
			rclpy.spin_once(self, timeout_sec=0.1)  # 0.1초마다 깨어나 '그만' 표시를 본다
		return future.done()

	def on_ready(self, msg):
		self.motor_ready = msg.data

	def on_amcl(self, msg):
		self.amcl_pose = msg.pose.pose

	def on_odom(self, msg):
		p = msg.pose.pose.position
		if self.last_xy is not None:
			self.distance += math.hypot(p.x - self.last_xy[0], p.y - self.last_xy[1])
		self.last_xy = (p.x, p.y)

	def on_feedback(self, msg):
		if time.monotonic() - self.last_print < 1.0:  # 피드백은 1초에 수십 번 온다. 1초에 한 줄만
			return
		self.last_print = time.monotonic()
		fb = msg.feedback
		self.get_logger().info(
			f'  남은 거리 {fb.distance_remaining:.2f} m · {fb.navigation_time.sec} s 경과 · 복구 {fb.number_of_recoveries}회')

	def check(self):
		"""멈춰야 하면 MissionAbort를 던진다. 기다리는 동안 0.1초마다, 그리고 목표를 보내기 직전에 부른다."""
		if self.stop_requested:
			raise MissionAbort('Ctrl+C')
		if self.motor_ready is False:
			raise MissionAbort('모터 토크가 꺼져 있다. PC RViz가 열려 있는지, '
							   'Nav2 터미널에 "Nav2 motor guard active"가 나왔는지 확인')

	def wait(self, seconds):
		"""seconds 동안 콜백을 돌리며 기다린다. 0.1초마다 check()로 멈춰야 하는지 본다."""
		end = time.monotonic() + seconds
		self.check()
		while time.monotonic() < end:
			rclpy.spin_once(self, timeout_sec=0.1)
			self.check()

	def preflight(self):
		"""출발 전 확인: 스테이션 파일 · Nav2 · 위치 · 모터."""
		needed = {'HOME'} | {stop for _, pick, drop in ORDERS for stop in (pick, drop)}
		for name in sorted(needed):  # 손으로 고치는 파일이라 먼저 검사한다
			s = self.stations.get(name)
			if not isinstance(s, dict) or s.get('task') not in TASK_SECONDS or not {'x', 'y', 'yaw_deg'} <= s.keys():
				raise MissionAbort(f'stations.yaml 의 {name} 이(가) 없거나 잘못됐다: {s}')
		end = time.monotonic() + 5.0  # Nav2 액션 서버가 보일 때까지 최대 5초
		while not self.nav.server_is_ready():
			if time.monotonic() > end:
				raise MissionAbort('navigate_to_pose 액션 서버가 없다. 로봇에서 Nav2를 켰는지, ROS_DOMAIN_ID가 같은지 확인')
			self.wait(0.1)
		self.wait(2.0)  # 붙잡아 둔 토픽 값 · 다른 노드 정보가 도착할 시간
		if self.count_publishers('navigate_to_pose/_action/status') > 1:  # 상태 토픽을 내는 것 = 액션 서버
			raise MissionAbort('navigate_to_pose 서버가 둘 이상 보인다. 같은 ROS_DOMAIN_ID의 다른 로봇 · 가짜 Nav2를 끈다')
		if self.amcl_pose is None:
			raise MissionAbort('/amcl_pose 가 없다. RViz 2D Pose Estimate로 초기 위치를 먼저 지정')
		if self.motor_ready is None:
			raise MissionAbort('/lekiwi/motor/ready 가 안 온다. 로봇 bringup이 켜져 있는지 확인')
		p = self.amcl_pose
		yaw = math.degrees(yaw_from_quaternion(p.orientation))
		self.get_logger().info(f'출발 위치 x={p.position.x:+.2f} y={p.position.y:+.2f} 방향={yaw:+.0f}°')

	# ── 이동: 목표 하나를 보내고 결과까지 기다린다 ──
	def go_to(self, name):
		"""스테이션 name 으로 간다. (성공 여부, 설명)을 돌려준다."""
		s = self.stations[name]
		goal = NavigateToPose.Goal()
		goal.pose.header.frame_id = 'map'  # 스테이션 좌표는 지도 기준
		goal.pose.pose.position.x = float(s['x'])
		goal.pose.pose.position.y = float(s['y'])
		yaw = math.radians(s['yaw_deg'])
		goal.pose.pose.orientation.z = math.sin(yaw / 2)  # 바닥 위 방향 → 쿼터니언
		goal.pose.pose.orientation.w = math.cos(yaw / 2)
		self.check()  # Ctrl+C · 토크 꺼짐이면 새 목표를 보내지 않는다
		self.get_logger().info(f'→ {name} ({s["x"]:+.2f}, {s["y"]:+.2f}, {s["yaw_deg"]}°)')
		self.last_print = time.monotonic()  # 경로를 짜기 전 첫 피드백은 남은 거리가 0이다. 1초 뒤부터 찍는다
		self.sending = self.nav.send_goal_async(goal, feedback_callback=self.on_feedback)
		if not self.spin_until(self.sending, timeout_sec=5.0, stop_early=False):  # Ctrl+C를 눌렀어도 답은 받는다 (그래야 취소할 수 있다)
			raise MissionAbort('Nav2가 5초 안에 목표에 답하지 않았다 (Wi-Fi · 로봇 CPU 확인)')  # 다시 보내면 목표가 둘이 될 수 있다
		if not self.sending.result().accepted:
			self.sending = None
			return False, '목표 거절 (Nav2 주행 쪽이 아직 active가 아니다)'
		result = self.sending.result().get_result_async()
		end = time.monotonic() + LEG_TIMEOUT
		while not result.done():
			self.wait(0.1)  # Ctrl+C · 토크 꺼짐이면 여기서 MissionAbort → main()의 finally가 목표를 취소한다
			if not self.nav.server_is_ready():  # Nav2가 꺼졌거나 Wi-Fi가 끊겼다
				raise MissionAbort('navigate_to_pose 서버가 사라졌다. 로봇의 Nav2 터미널 · Wi-Fi를 확인')
			if time.monotonic() > end:
				self.cancel()
				return False, f'{LEG_TIMEOUT:.0f}초 안에 도착 못 함'
		self.sending = None
		status, code = result.result().status, result.result().result.error_code
		if status == GoalStatus.STATUS_SUCCEEDED:
			return True, '도착'
		if status == GoalStatus.STATUS_CANCELED or code == 0:  # 누가 멈췄거나 다른 목표가 끼어들었다. 다시 보내면 싸운다
			raise MissionAbort(f'{name} 목표가 {STATUS.get(status, status)} (error_code {code}). 다른 곳에서 취소했거나, '
							   '다른 목표(RViz Nav2 Goal 등)가 끼어들었거나, Nav2가 꺼졌다')
		return False, f'{STATUS.get(status, status)} error_code={code} ({HINT.get(code, "?")})'

	def cancel(self):
		"""보낸 목표가 아직 살아 있으면 취소하고, Nav2가 멈췄다고 답할 때까지 (최대 5초) 기다린다.
		Ctrl+C 뒤에 부르므로 '그만' 표시가 있어도 답을 끝까지 기다린다 (stop_early=False)."""
		sending, self.sending = self.sending, None
		if sending is None:
			return
		if not self.spin_until(sending, timeout_sec=5.0, stop_early=False):  # 접수 답을 아직 못 받았을 수 있다
			self.get_logger().error('Nav2가 목표에 답하지 않는다. 로봇이 움직이면 비상 취소 명령을 쓴다')
			return
		if not sending.result().accepted:
			return
		self.get_logger().warn('진행 중인 목표 취소 요청')
		result = sending.result().get_result_async()
		self.spin_until(sending.result().cancel_goal_async(), timeout_sec=5.0, stop_early=False)
		if self.spin_until(result, timeout_sec=5.0, stop_early=False):  # Nav2가 멈췄다고 답할 때까지
			self.get_logger().warn(f'목표 끝남: {STATUS.get(result.result().status, result.result().status)}')
		else:
			self.get_logger().error('Nav2가 취소에 답하지 않는다. 로봇이 아직 움직이면 비상 취소 명령 → PC RViz 닫기 → 들어 올리기')

	def drive(self, name):
		"""name 으로 간다. 실패하면 RETRIES 번 더 해 본다. (성공 여부, 시도 횟수)를 돌려준다."""
		for attempt in range(1, RETRIES + 2):
			if attempt > 1:
				self.get_logger().warn(f'{name} 다시 시도 ({attempt - 1}/{RETRIES}) — 3초 뒤')
				self.wait(3.0)
			ok, why = self.go_to(name)
			if ok:
				self.get_logger().info(f'{name}: {why}')
				return True, attempt
			self.get_logger().error(f'{name}: {why}')  # rclpy 로거는 한 줄에서 info · error를 바꿔 쓰면 오류가 난다
		return False, attempt

	# ── 스테이션 작업: 섹션 2에서 SO-101 팔의 집기 · 놓기(ACT · VLA)로 바꿀 자리 ──
	def do_station_task(self, name):
		"""스테이션 name 에서 할 일을 한다. 지금은 기다리기 · Enter로 흉내 낸다. 실패하면 False."""
		task = self.stations[name]['task']
		if task == 'none':
			return True
		if WAIT_FOR_ENTER:
			if sys.stdin.isatty():
				termios.tcflush(sys.stdin, termios.TCIFLUSH)  # 가는 동안 미리 눌러 둔 Enter는 버린다
			print(f'[{name}] {task}: 사람이 일을 끝내고 손을 뗀 뒤 Enter ', end='', flush=True)
			while not select.select([sys.stdin], [], [], 0)[0]:  # Enter를 기다리는 동안에도 Ctrl+C · 토크를 본다
				self.wait(0.1)
			if not sys.stdin.readline():  # 입력이 닫혔다 (Ctrl+D 등) → 사람 확인 없이 출발하지 않는다
				raise MissionAbort('Enter를 받을 수 없다. --enter는 터미널에서 직접 실행한다')
		else:
			self.get_logger().info(f'[{name}] {task} — {TASK_SECONDS[task]:.0f}초 기다림 (흉내)')
			self.wait(TASK_SECONDS[task])
		return True

	# ── 미션: 주문을 차례로 처리하고 HOME으로 돌아간다 ──
	def run(self):
		self.preflight()
		self.start_time = time.monotonic()
		for number, (item, pick, drop) in enumerate(ORDERS, start=1):
			self.get_logger().info(f'=== 주문 {number}: {item} {pick} → {drop} ===')
			row = {'order': number, 'item': item, 'route': f'{pick}→{drop}', 'result': '중단',
				   'seconds': 0.0, 'meters': 0.0, 'retries': 0}
			self.report.append(row)  # 먼저 넣어 두면 Ctrl+C로 끊겨도 '중단' 줄이 남는다
			start, start_m = time.monotonic(), self.distance
			try:
				row['result'] = self.deliver(pick, drop, row)
			finally:  # 어떻게 끝나든 시간 · 거리는 적는다
				row['seconds'] = round(time.monotonic() - start, 1)
				row['meters'] = round(self.distance - start_m, 2)
		ok, _ = self.drive('HOME')
		if not ok:
			raise MissionAbort('HOME으로 돌아오지 못했다')

	def deliver(self, pick, drop, row):
		"""주문 하나: pick 에서 싣고 drop 에서 내린다. 결과 글자를 돌려준다."""
		for station in (pick, drop):
			ok, tries = self.drive(station)
			row['retries'] += tries - 1
			if not ok:
				return f'실패: {station} 도착 못 함'  # 이 주문은 건너뛰고 다음 주문으로
			if not self.do_station_task(station):
				return f'실패: {station} 작업'
		return '완료'

	def print_report(self):
		if not self.report:
			return
		done = [r for r in self.report if r['result'] == '완료']
		average = f'{sum(r["seconds"] for r in done) / len(done):.1f} s' if done else '-'
		lines = ['주문  물건   경로    시간[s]  거리[m]  재시도  결과']
		for r in self.report:
			lines.append(f'{r["order"]:>4}  {r["item"]}  {r["route"]:<7}{r["seconds"]:>8.1f}{r["meters"]:>9.2f}'
						 f'{r["retries"]:>8}  {r["result"]}')
		lines.append(f'성공률 {len(done)}/{len(ORDERS)} ({100 * len(done) / len(ORDERS):.0f}%) · 평균 배송 시간 {average} · '
					 f'총 주행 {self.distance:.2f} m · 미션 시간 {time.monotonic() - self.start_time:.0f} s')
		self.get_logger().info('배송 보고서\n' + '\n'.join(lines))
		path = Path(f'report_{datetime.now():%Y%m%d_%H%M%S}.csv')
		with path.open('w', newline='', encoding='utf-8') as f:
			writer = csv.DictWriter(f, fieldnames=list(self.report[0]))
			writer.writeheader()
			writer.writerows(self.report)
		self.get_logger().info(f'저장: {path.resolve()}')


def main():
	# Ctrl+C · 창 닫기 · kill은 rclpy가 아니라 이 노드(on_stop_signal)가 받는다 — 07장 goto_client.py와 같다.
	# 받는 즉시 끊으면 Nav2는 목표로 계속 간다 → 표시만 해 두고, check()가 MissionAbort로 멈춘 뒤 finally에서 취소한다
	rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
	node = DeliveryMission()
	try:
		node.run()
		node.get_logger().info('미션 끝')
	except MissionAbort as error:
		node.get_logger().error(f'미션 중단: {error}')
	finally:
		node.cancel()  # 어떻게 끝나든 로봇에 목표를 남기지 않는다
		node.print_report()
		node.destroy_node()
		rclpy.try_shutdown()


if __name__ == '__main__':
	main()
