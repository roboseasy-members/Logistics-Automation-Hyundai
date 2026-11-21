"""07장 실습 G: 초기 위치를 주지 않고, 로봇이 제자리에서 돌며 지도 위 자기 위치를 스스로 찾는다 (PC에서 실행).

웹 조작 화면의 '자동 위치 찾기'와 같은 방법이다:
AMCL 전역 초기화 (후보를 지도 전체에 뿌린다) → 제자리 회전 (최대 두 바퀴) → 후보가 한곳에 모이면 멈춘다.
이 장은 Nav2를 위치 추정만 켜서 (2-4절) Nav2의 Spin 대신 이 노드가 /cmd_vel로 직접 돈다 (제자리 회전만).
08장처럼 Nav2를 다 켰으면 --nav2: 웹 화면처럼 Nav2의 Spin 동작으로 돈다. 모터 감독 도구가 /cmd_vel 발행자를
Nav2 하나만 허락하므로 (08장 1절) 이때는 /cmd_vel 퍼블리셔를 아예 만들지 않는다.
맵이 180° 돌려도 같은 모양이면 (1-3절) 후보가 두 무리로 갈린다 → /particle_cloud를 둘로 나눠 두 자리를 다 알려 준다.

python3 auto_localize.py              키보드 조작은 Esc로 끄고, 토크를 켠 뒤 (9절)
python3 auto_localize.py --nav2       08장: Nav2 launch 뒤 (2-3절). 토크는 감독 도구가 이미 켰다
python3 auto_localize.py --self-test  로봇 없이 '두 무리' 판단 계산 시험
Ctrl+C (또는 터미널 창 닫기) = 0을 보내 세우고 끝낸다 (--nav2면 Spin을 취소한다).
노드가 죽어도 로봇은 /cmd_vel이 0.3초 끊기면 선다 (02장)
"""
import math
import signal
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.msg import Particle, ParticleCloud
from nav2_msgs.action import Spin
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import Empty

from particle_counter import spread, yaw_from_quaternion  # 5-2절의 퍼짐 계산 그대로

TURN_SPEED = 0.23  # [rad/s] 02장 키보드 1단 회전. 빨리 돌면 스캔이 휘어 AMCL 점수가 흐려진다
MAX_TURN = 4 * math.pi  # [rad] 두 바퀴까지 돈다 (웹과 같다, 1단이면 약 55초)
XY_STD = 0.2  # [m] 위치 퍼짐 σ가 이보다 작고
YAW_STD = 17.0  # [°] 방향 퍼짐 σ가 이보다 작은 갱신이 (웹의 0.3 rad)
STABLE = 3  # 연달아 이만큼 오면 찾았다
MIN_UPDATES = 12  # 돌기 시작한 뒤 /amcl_pose가 이만큼 오기 전에는 찾았다고 하지 않는다 (8.6°마다 갱신 → 약 100°)
GROUP_STD = 0.2  # [m] 두 무리 판단: 무리마다 위치 퍼짐이 이보다 작고
GROUP_GAP = 0.4  # [m] 두 무리 가운데가 이보다 멀고
GROUP_SHARE = 0.2  # 작은 무리도 입자의 20 % 넘게 가지면 두 무리다
NO_TURN_TIMEOUT = 10.0  # [s] 돌라고 했는데 이만큼 지나도 거의 안 돌면 (토크 꺼짐) 멈춘다
REPORT_EVERY = math.radians(45)  # 45° 돌 때마다 진행 한 줄
SPIN_TIME = 120  # [s] --nav2: Spin 제한 시간 (Nav2는 0.25 rad/s → 두 바퀴 약 50초, 웹과 같다)
SPIN_WAIT = 30.0  # [s] --nav2: 전역 초기화 뒤 Spin 서버(주행 노드)가 켜지기를 이만큼 기다린다


def wrap(angle):
	"""각도를 -π ~ π로."""
	return (angle + math.pi) % (2.0 * math.pi) - math.pi


def mean_pose(particles):
	"""입자들의 가운데 (x [m], y [m], 방향 [°]). 방향은 화살표(단위 벡터)로 평균한다 (5-2절 spread와 같은 이유)."""
	yaws = [yaw_from_quaternion(p.pose.orientation) for p in particles]
	yaw = math.atan2(sum(map(math.sin, yaws)), sum(map(math.cos, yaws)))
	return (sum(p.pose.position.x for p in particles) / len(particles),
		sum(p.pose.position.y for p in particles) / len(particles), math.degrees(yaw))


def two_groups(xy):
	"""입자 위치 (N, 2)를 가까운 것끼리 두 무리로 나눈다 (k-means, k = 2). 돌려주는 값: 첫 무리면 True (N,)."""
	a = xy[np.argmax(np.hypot(*(xy - xy[0]).T))]  # 서로 먼 두 점에서 시작한다
	b = xy[np.argmax(np.hypot(*(xy - a).T))]
	for _ in range(10):
		in_a = np.hypot(*(xy - a).T) <= np.hypot(*(xy - b).T)
		if in_a.all():
			break
		a, b = xy[in_a].mean(axis=0), xy[~in_a].mean(axis=0)
	return in_a


def two_places(particles):
	"""입자가 '멀리 떨어진 두 무리'로 모였으면 [(x, y, 방향°, 몫), (...)], 아니면 None."""
	if len(particles) < 10:
		return None
	in_a = two_groups(np.array([[p.pose.position.x, p.pose.position.y] for p in particles]))
	groups = [[p for p, k in zip(particles, in_a) if k], [p for p, k in zip(particles, in_a) if not k]]
	if min(len(g) for g in groups) < GROUP_SHARE * len(particles):
		return None
	places = []
	for g in groups:
		sx, sy, _ = spread(g)
		if max(sx, sy) >= GROUP_STD:
			return None
		places.append(mean_pose(g) + (len(g) / len(particles),))
	if math.dist(places[0][:2], places[1][:2]) < GROUP_GAP:
		return None
	return sorted(places, key=lambda place: -place[3])


def describe(place):
	return f'({place[0]:+.2f}, {place[1]:+.2f}) 방향 {place[2]:+.0f}° · 입자 {place[3] * 100:.0f} %'


class AutoLocalize(Node):
	def __init__(self, nav2=False):
		super().__init__('auto_localize')
		self.nav2 = nav2
		# --nav2: 퍼블리셔가 있기만 해도 감독 도구가 '발행자 둘'로 보고 토크를 끈다 → 만들지 않는다
		self.cmd_pub = None if nav2 else self.create_publisher(Twist, 'cmd_vel', 10)
		self.spin = ActionClient(self, Spin, 'spin') if nav2 else None
		self.spin_goal = None  # --nav2: 보낸 Spin (수락 답이 오면 goal handle)
		self.reinit = self.create_client(Empty, 'reinitialize_global_localization')
		self.create_subscription(Odometry, 'odom', self.on_odom, 10)
		self.create_subscription(ParticleCloud, 'particle_cloud', self.on_cloud, qos_profile_sensor_data)
		# Volatile로 받는다: AMCL이 보관해 둔 '돌기 전' 마지막 자세는 받지 않게 (Reliable이면 AMCL 쪽과 맞는다)
		self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self.on_pose,
			QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
		self.phase = 'start'  # start 전역 초기화 → spin 돌며 보기 → done
		self.future = None
		self.turned, self.last_yaw, self.reported = 0.0, None, 0.0
		self.spin_at = None
		self.updates = self.stable = 0
		self.cloud_spread = None  # (σx, σy, σ방향) 마지막 /particle_cloud 전체
		self.seen_two = None  # 도는 동안 마지막으로 본 두 무리
		self.result = None  # 끝난 이유 (여러 줄)
		self.create_timer(0.1, self.tick)

	def tick(self):
		if self.phase == 'start':
			if not self.reinit.service_is_ready():
				self.get_logger().info('AMCL을 기다리는 중... (2-4절 위치 추정이 켜져 있나)', throttle_duration_sec=2.0)
				return
			if self.future is None:
				self.get_logger().info('전역 초기화: 후보를 지도 전체에 뿌린다')
				self.future = self.reinit.call_async(Empty.Request())
			elif self.future.done():
				self.phase, self.spin_at = 'spin', time.monotonic()
				speed = 'Nav2 Spin 0.25' if self.nav2 else TURN_SPEED
				self.get_logger().info(f'제자리에서 돈다 (최대 두 바퀴, {speed} rad/s). 후보가 모이면 멈춘다')
			return
		if self.phase != 'spin':
			return
		if self.turned >= MAX_TURN:
			return self.finish_unsettled()
		if self.nav2:
			return self.tick_nav2()
		if self.turned < math.radians(10) and time.monotonic() - self.spin_at > NO_TURN_TIMEOUT:
			return self.finish(['돌지 않는다 → 토크가 켜져 있는지, 키보드 조작을 Esc로 껐는지 본다 (9-3절)'])
		cmd = Twist()
		cmd.angular.z = TURN_SPEED
		self.cmd_pub.publish(cmd)

	def tick_nav2(self):
		"""--nav2: Spin을 한 번 보내고, 안 돌면 이유를 알려 준다. 끝은 on_pose · on_spin_result가 정한다."""
		if self.spin_goal is None:
			if not self.spin.server_is_ready():
				if time.monotonic() - self.spin_at > SPIN_WAIT:
					return self.finish([f'{SPIN_WAIT:.0f}초 안에 Nav2 Spin이 준비되지 않았다 → 터미널 ② 로그를 보고, 2D Pose Estimate로 준다'])
				self.get_logger().info('Nav2 Spin을 기다리는 중... (전역 초기화 뒤 주행 노드가 켜지는 중)', throttle_duration_sec=2.0)
				return
			goal = Spin.Goal(target_yaw=MAX_TURN, time_allowance=Duration(seconds=SPIN_TIME).to_msg())
			self.spin_goal = self.spin.send_goal_async(goal)
			self.spin_goal.add_done_callback(self.on_spin_accepted)
			self.spin_at = time.monotonic()
		elif self.turned < math.radians(10) and time.monotonic() - self.spin_at > NO_TURN_TIMEOUT + 5.0:
			self.finish(['Spin을 보냈는데 돌지 않는다 → 터미널 ②의 behavior_server · motor guard 줄을 본다'])

	def on_spin_accepted(self, future):
		handle = future.result()
		if self.phase != 'spin':
			if handle.accepted:
				handle.cancel_goal_async()  # 그사이 끝났다 (Ctrl+C 등)
			return
		if not handle.accepted:
			return self.finish(['Nav2가 Spin을 거절했다 → 터미널 ② 로그를 보고, 2D Pose Estimate로 준다'])
		self.spin_goal = handle
		handle.get_result_async().add_done_callback(self.on_spin_result)

	def on_spin_result(self, future):
		if self.phase != 'spin':
			return
		r = future.result().result
		if r.error_code == Spin.Result.COLLISION_AHEAD:
			return self.finish([f'Nav2가 Spin을 멈췄다: 돌면 부딪힌다고 본다 ({r.error_code}). '
				'로봇이 벽에 너무 가깝거나, 전역 초기화 직후 고른 자리가 벽 속이었다 → 2D Pose Estimate로 준다'])
		if r.error_code:
			return self.finish([f'Nav2 Spin이 끝났다: error_code {r.error_code} {r.error_msg} → 2D Pose Estimate로 준다'])
		self.finish_unsettled()  # 두 바퀴를 다 돌았다

	def stop_spin(self):
		"""--nav2: 받은 Spin이 있으면 취소한다. 취소 답의 future를 돌려준다 (없으면 None)."""
		handle, self.spin_goal = self.spin_goal, None
		if handle is not None and hasattr(handle, 'cancel_goal_async'):
			return handle.cancel_goal_async()
		return None

	def on_odom(self, msg):
		yaw = yaw_from_quaternion(msg.pose.pose.orientation)
		if self.phase == 'spin' and self.last_yaw is not None:
			self.turned += abs(wrap(yaw - self.last_yaw))  # 바퀴로 잰 돈 각 (대략이면 된다)
			if self.turned - self.reported >= REPORT_EVERY:
				self.reported = self.turned
				self.report()
		self.last_yaw = yaw

	def on_cloud(self, msg):
		if self.phase != 'spin' or not msg.particles:
			return
		self.cloud_spread = spread(msg.particles)
		two = two_places(msg.particles)
		if two is not None:
			self.seen_two = two

	def on_pose(self, msg):
		if self.phase != 'spin':
			return  # 전역 초기화 직후 (아직 돌기 전) 의 자세는 보지 않는다
		c = msg.pose.covariance
		xy_std, yaw_std = math.sqrt(max(c[0], c[7], 0.0)), math.degrees(math.sqrt(max(c[35], 0.0)))
		self.updates += 1
		# /amcl_pose의 자리는 가장 무거운 무리의 가운데지만, 퍼짐(covariance)은 후보 전체의 퍼짐이다 (7절).
		# 그래서 두 무리로 갈려 있으면 퍼짐이 커서 여기를 지나지 못한다
		self.stable = self.stable + 1 if xy_std < XY_STD and yaw_std < YAW_STD else 0
		if self.updates >= MIN_UPDATES and self.stable >= STABLE:
			p = msg.pose.pose
			yaw = math.degrees(yaw_from_quaternion(p.orientation))
			lines = [f'찾았다: x={p.position.x:+.2f} m  y={p.position.y:+.2f} m  방향={yaw:+.0f}°  '
				f'(σ 위치 {xy_std:.2f} m · 방향 {yaw_std:.0f}°, 돈 각 {math.degrees(self.turned):.0f}°)']
			if self.seen_two is not None:
				lines += [f'주의: 도는 동안 후보가 두 무리였다 → A {describe(self.seen_two[0])} / B {describe(self.seen_two[1])}',
					'맵이 180° 돌려도 같은 모양이면 (1-3절) AMCL이 고른 쪽이 틀릴 수 있다. '
					'RViz의 로봇 방향이 실제 로봇이 보는 쪽과 같은지 본다']
			self.finish(lines)

	def report(self):
		s = self.cloud_spread
		text = '' if s is None else f'  퍼짐 σx={s[0]:.2f} m  σy={s[1]:.2f} m  σ방향={s[2]:.0f}°'
		two = '  (두 무리)' if self.seen_two is not None and s is not None and max(s[:2]) >= XY_STD else ''
		self.get_logger().info(f'돈 각 {math.degrees(self.turned):.0f}°{text}{two}')

	def finish_unsettled(self):
		s = self.cloud_spread
		if s is not None and max(s[:2]) >= XY_STD and self.seen_two is not None:
			return self.finish([
				'두 바퀴를 돌았지만 두 자리 중 하나로 정하지 못했다:',
				f'  A {describe(self.seen_two[0])}',
				f'  B {describe(self.seen_two[1])}',
				'맵이 180° 돌려도 같은 모양이라 (1-3절) 라이다만으로는 못 가린다 → 사람이 초기 위치를 준다 (4-3절 · 7절)'])
		text = '' if s is None else f' (퍼짐 σx={s[0]:.2f} m  σy={s[1]:.2f} m  σ방향={s[2]:.0f}°)'
		return self.finish([f'두 바퀴를 돌았지만 후보가 한곳에 모이지 않았다{text} → 사람이 초기 위치를 준다 (4-3절 · 7절)'])

	def finish(self, lines):
		self.phase, self.result = 'done', lines
		if self.nav2:
			self.cancel = self.stop_spin()
		else:
			self.cmd_pub.publish(Twist())


def self_test():
	"""로봇 없이 two_places() 판단을 확인한다 (07-ref-mirror-pose.png의 두 자리로)."""
	rng = np.random.default_rng(0)

	def cloud(*places, n=1000):
		out = []
		for (x, y, yaw_deg, share) in places:
			for _ in range(int(n * share)):
				p = Particle()
				p.pose.position.x, p.pose.position.y = x + rng.normal(0, 0.05), y + rng.normal(0, 0.05)
				yaw = math.radians(yaw_deg + rng.normal(0, 5))
				p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
				out.append(p)
		return out

	assert two_places(cloud((0.0, 0.0, -90, 1.0))) is None  # 한 무리
	two = two_places(cloud((0.0, 0.0, -90, 0.55), (0.04, -0.82, 90, 0.45)))  # HOME과 180° 돌린 자리
	assert two is not None and abs(two[0][0]) < 0.02 and abs(two[0][1]) < 0.02 and abs(two[0][2] + 90) < 3, two
	assert abs(two[1][1] + 0.82) < 0.02 and abs(two[1][2] - 90) < 3 and abs(two[1][3] - 0.45) < 0.01, two
	assert two_places(cloud((0.0, 0.0, -90, 0.9), (0.04, -0.82, 90, 0.1))) is None  # 작은 무리 10 % → 한 무리로 친다
	assert two_places(cloud((0.0, 0.0, -90, 0.5), (0.0, -0.25, 90, 0.5))) is None  # 25 cm 떨어짐 → 한 무리
	wide = []  # 맵 전체에 퍼진 후보 (전역 초기화 직후)
	for _ in range(1000):
		p = Particle()
		p.pose.position.x, p.pose.position.y = rng.uniform(-0.5, 0.5), rng.uniform(-1.2, 0.4)
		p.pose.orientation.w = 1.0
		wide.append(p)
	assert two_places(wide) is None
	print('self-test OK')


def main():
	if '--self-test' in sys.argv:
		self_test()
		return
	# Ctrl+C · 창 닫기를 rclpy 대신 받아 '그만' 표시만 한다 → 반복문을 나와 0을 보내고 끝낸다 (06장 auto_mapper.py와 같다)
	rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
	node = AutoLocalize(nav2='--nav2' in sys.argv)
	node.cancel = None
	stop = []
	for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
		signal.signal(sig, lambda *_: stop.append(True))
	while rclpy.ok() and not stop and node.phase != 'done':
		rclpy.spin_once(node, timeout_sec=0.1)
	if node.nav2:
		end = time.monotonic() + 3.0  # Spin을 막 보냈으면 수락 답을 먼저 기다린다 (그래야 취소할 수 있다)
		while node.spin_goal is not None and not hasattr(node.spin_goal, 'cancel_goal_async') \
				and not node.spin_goal.done() and time.monotonic() < end:
			rclpy.spin_once(node, timeout_sec=0.1)
		cancel = node.cancel if node.phase == 'done' else node.stop_spin()  # Ctrl+C면 여기서 취소
		end = time.monotonic() + 3.0  # 취소 답을 잠깐 기다린다 (보통 1초 안)
		while cancel is not None and not cancel.done() and time.monotonic() < end:
			rclpy.spin_once(node, timeout_sec=0.1)
	else:
		for _ in range(3):
			node.cmd_pub.publish(Twist())  # 0을 보내 확실히 세운다
			time.sleep(0.05)
	for line in node.result or ['멈췄다 (Ctrl+C · 창 닫기). 토크는 켜진 채다']:
		node.get_logger().info(line)
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
