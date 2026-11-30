"""06장 실습 C: 로봇이 스스로 몰며 지도를 넓히는 노드 (Nav2 없이, PC에서 실행).

웹 조작 화면의 '자동 주행 맵 생성'을 교육용으로 줄인 것이다. 0.1초마다:
둘러보기 → 프런티어 고르기 (frontier_core.py) → BFS 길 → 길 따라가기 → 부딪힘 예측 → (반복)
→ 갈 프런티어가 없으면 구석구석 돌기 (0.2 m 간격 점을 가까운 것부터 밟기) → 밟을 점도 없으면 끝.

python3 auto_mapper.py                       로봇에서 bringup · Cartographer를 켜고, 토크를 켠 뒤 (06장 6절)
python3 auto_mapper.py --speed 0.08 --turn 0.3   더 빠르게 (기본 0.04 m/s · 0.23 rad/s = 05장 키보드 1단)
python3 auto_mapper.py --no-cover            프런티어만 (구석구석 돌기 없이)
python3 auto_mapper.py --sim [상자 수] [지도.yaml]   로봇 없이 예시 지도 위 가상 로봇으로 (자체 시험 겸, 기본 상자 1개)
Ctrl+C (또는 터미널 창 닫기) = 0을 보내 세우고 끝낸다. 노드가 죽어도 로봇은 /cmd_vel이 0.3초 끊기면 선다 (02장)
"""
import argparse
import math
import os
import signal
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

import frontier_core as fc  # 프런티어 찾기 · 목표 고르기 (실습 A에서 본 그 코드)

HERE = os.path.dirname(os.path.abspath(__file__))

SPEED = 0.04  # [m/s] 앞으로 가는 빠르기. 기본은 05장 키보드 조작 1단 (--speed로 바꾼다)
TURN_SPEED = 0.23  # [rad/s] 회전 최대 빠르기. 기본은 05장 키보드 1단 회전, 약 13°/s (--turn으로 바꾼다)
MAX_SPEED = 0.15  # [m/s] --speed 상한. 맵 안쪽 폭이 1 m 남짓이라 더 빠르면 위험하다
MAX_TURN = 0.4  # [rad/s] --turn 상한. 빨리 돌수록 스캔이 휘어 지도가 번진다 (05장 5-3절)
TURN_GAIN = 1.2  # 회전 명령 = 1.2 x 방향 오차 (가까워질수록 천천히 돈다)
TURN_START = math.radians(20)  # 가야 할 쪽과 이보다 틀어지면 서서 돈다 (가면서 크게 돌면 길에서 벗어난다)
TURN_STOP = math.radians(10)  # 서서 돌다가 이보다 작아지면 다시 간다 (둘을 다르게 해 떨지 않게)
LOOK_ANGLE = math.radians(45)  # 시작할 때 제자리에서 이만큼 돈다: 바퀴 그림자 하나(35~40°)보다 크게
LOOK_TIMEOUT = 15.0  # [s] 45° 둘러보기는 약 3.4초. 이만큼 지나도 못 돌면 토크가 꺼진 것이다
ARRIVE = 0.10  # [m] 목표에 이만큼 다가가면 닿았다 (두 칸)
BODY = 0.22  # [m] 이 반지름 안으로 들어올 점이 있으면 앞으로 가지 않는다. 몸통 반지름 0.18, 접은 팔 끝까지 0.22 (08장 Nav2 robot_radius는 0.20)
GUARD_AHEAD = 0.06  # [m] 지금 명령으로 6 cm 갈 동안 지나갈 자리를 미리 본다 (빠르기와 상관없이 같은 거리)
GUARD_RANGE = 1.0  # [m] 부딪힘 예측에 넣는 점 거리
WALL_MIN = 65  # 지도 값 65 이상 = 벽 (05장 1-4절). 바퀴 그림자에 든 벽도 지도에는 남아 있다
BLOCKED_TIMEOUT = 3.0  # [s] 앞이 막혀 이만큼 넘게 서 있으면 그 목표를 버린다
GOAL_TIMEOUT = 60.0  # [s] 목표 하나에 주는 시간
MAX_GOALS = 15  # 안전장치: 목표를 이만큼 골랐으면 멈춘다
MAX_FAILURES = 3  # 목표가 연달아 이만큼 실패하면 멈춘다
MAP_WAIT = 2  # [장] 둘러본 뒤 · 도착한 뒤 새 지도를 이만큼 기다렸다가 고른다 (Cartographer는 1초마다 한 장)
COVER_STEP = 0.20  # [m] 구석구석 돌기: map (0, 0)(출발 테이프)부터 0.2 m 간격으로 찍은 점을 밟는다
COVER_RADIUS = 0.15  # [m] 로봇 가운데가 이만큼 다가간 점은 밟은 것으로 친다 (지나가다 밟아도 된다)


def wrap(angle):
	"""각도를 -π ~ π로."""
	return (angle + math.pi) % (2.0 * math.pi) - math.pi


def clamp_turn(wz):
	return max(-TURN_SPEED, min(TURN_SPEED, wz))


def reach(grid, res, ox, oy, pose):
	"""(안전한 칸, 로봇에서 BFS 걸음 수). 걸음 수는 못 가는 칸이 -1, 로봇이 어디에도 못 가면 None.

	안전한 칸 = 벽에서 0.27 m 넘게 떨어진 빈 칸 (choose_goal과 같은 기준). 길은 이 칸만 밟는다.
	로봇이 안전한 칸 밖에 서 있으면 0.3 m 안의 가장 가까운 안전한 칸에서 센다 (먼저 그리로 비켜난다).
	"""
	start = fc.to_cell(pose[0], pose[1], res, ox, oy)
	free, _, blocked = fc.classify(grid)
	safe = free & ~fc.inflate(blocked, (fc.ROBOT_RADIUS + fc.MARGIN) / res)
	if not safe[start]:
		cells = np.argwhere(safe)
		gaps = np.hypot(cells[:, 0] - start[0], cells[:, 1] - start[1]) * res
		if not len(cells) or gaps.min() > fc.NEAR_ROBOT:
			return safe, None
		start = tuple(int(v) for v in cells[gaps.argmin()])
	return safe, fc.bfs_steps(safe, start)


def route(grid, res, ox, oy, pose, goal):
	"""로봇에서 goal (x, y)까지의 길 [(x, y), ...]과 '안전한 칸'. 길이 없으면 (None, 안전한 칸).

	BFS 걸음 수(reach)를 목표에서부터 한 걸음씩 거슬러 내려가면 가장 짧은 길이 된다.
	"""
	safe, steps = reach(grid, res, ox, oy, pose)
	cell = fc.to_cell(goal[0], goal[1], res, ox, oy)
	h, w = grid.shape
	if steps is None or not (0 <= cell[0] < h and 0 <= cell[1] < w) or steps[cell] < 0:
		return None, safe
	path = [cell]
	while steps[cell] > 0:  # 걸음 수가 하나 적은 이웃은 늘 있다 (BFS가 그 이웃에서 왔다)
		cell = next(c for c in ((cell[0] + dy, cell[1] + dx) for dy, dx in fc.NEIGHBORS8)
			if 0 <= c[0] < h and 0 <= c[1] < w and steps[c] == steps[cell] - 1)
		path.append(cell)
	return [fc.to_xy(c, res, ox, oy) for c in reversed(path)], safe


def aim_point(path, pose, safe, res, ox, oy):
	"""길 위에서 로봇이 곧게 갈 수 있는(사이가 모두 안전한 칸인) 가장 먼 점. BFS의 계단 모양 길을 곧게 편다.

	로봇이 안전한 칸 밖(벽에 0.27 m보다 가까이)에 있으면 직선을 따지지 않고 길에서 15 cm 앞의 점을 본다 → 안전한 칸으로 돌아간다.
	"""
	near = min(range(len(path)), key=lambda i: math.dist(path[i], pose[:2]))
	robot = fc.to_cell(pose[0], pose[1], res, ox, oy)
	if not safe[robot]:
		return next((p for p in path[near:] if math.dist(p, pose[:2]) >= 0.15), path[-1])
	best = path[min(near + 1, len(path) - 1)]
	for p in path[near + 1:]:
		if not fc.line_is_clear(~safe, robot, fc.to_cell(p[0], p[1], res, ox, oy)):
			break
		best = p
	return best


def is_unsafe(points, vx, wz):
	"""(vx, wz)로 GUARD_AHEAD(6 cm)만큼 가는 동안 몸(반지름 BODY) 안으로 들어오는 점이 있는가. points = 로봇 기준 (N, 2) [m].

	이미 몸 가까이 있는 점은 더 가까워지는 명령만 막는다 (밀려서 붙었을 때 빠져나올 수 있게).
	제자리 회전은 막지 않는다: 둥근 몸은 돌아도 새로 쓸고 가는 곳이 없다.
	"""
	if vx == 0.0 or not len(points):
		return False
	t = np.linspace(0.1, 1.0, 10) * GUARD_AHEAD / vx  # 6 cm 가는 동안의 자리 10곳 (0.04 m/s면 1.5초, 0.15 m/s면 0.4초)
	if abs(wz) < 1e-6:
		px, py = vx * t, np.zeros_like(t)  # 곧게
	else:
		px, py = vx / wz * np.sin(wz * t), vx / wz * (1.0 - np.cos(wz * t))  # 원호 (반지름 vx / wz)
	gap = np.hypot(points[:, 0] - px[:, None], points[:, 1] - py[:, None]).min(axis=0)  # 점마다 1초 동안 가장 가까운 거리
	now = np.hypot(points[:, 0], points[:, 1])
	return bool(((gap < BODY) & (gap < now)).any())


def wall_points(grid, res, ox, oy, pose):
	"""지도의 벽 칸(65 이상) 중 로봇 GUARD_RANGE 안의 것 → 로봇 기준 점 (N, 2). 라이다가 바퀴에 가려 못 보는 벽용."""
	iy, ix = np.nonzero(grid >= WALL_MIN)
	dx, dy = ox + (ix + 0.5) * res - pose[0], oy + (iy + 0.5) * res - pose[1]
	c, s = math.cos(pose[2]), math.sin(pose[2])
	local = np.column_stack((c * dx + s * dy, -s * dx + c * dy))  # map → 로봇 기준 (04장의 좌표 바꾸기)
	return local[np.hypot(local[:, 0], local[:, 1]) <= GUARD_RANGE]


class Mapper:
	"""자동 주행 한 번. step()을 0.1초마다 불러 (vx, wz)를 받는다. ROS 노드와 --sim이 같은 것을 쓴다.

	단계 (phase): look 둘러보기 → wait 새 지도 기다리기 → go 길 따라가기 → face 프런티어 쪽 보기 → wait → ...
	→ (갈 프런티어가 없으면) go 구석구석 점 밟기 → go → ... → done
	"""

	def __init__(self, cover=True):
		self.cover = cover  # False면 프런티어만 (--no-cover)
		self.covered = set()  # 밟은 구석구석 점 (n, m) = map (n x 0.2, m x 0.2)
		self.covers = 0  # 구석구석 돌기로 고른 점 수
		self.cover_point = None  # 지금 가는 구석구석 점 (n, m)
		self.phase = 'look'
		self.message = f'시작: 제자리에서 {math.degrees(LOOK_ANGLE):.0f}° 돌며 둘러본다 (바퀴 그림자 채우기)'
		self.since = None  # 지금 단계를 시작한 시각 (look · go)
		self.turned, self.last_yaw = 0.0, None
		self.wait_until = 0  # 이 번호의 지도가 올 때까지 기다린다
		self.goal = self.path = self.safe = self.route_seq = None
		self.visited = []  # 다녀왔거나 버린 목표 (map x, y). 지도가 커지면 원점이 바뀌어 칸 번호가 달라지므로 미터로 기억한다
		self.goals = self.failures = 0
		self.is_empty_once = False
		self.rotating = False
		self.blocked_since = None

	def step(self, now, m, pose, points):
		"""now = 시각 [s], m = (grid, 칸 크기, 원점 x, 원점 y, 지도 번호), pose = map 기준 로봇 (x, y, yaw),
		points = 로봇 기준 스캔 점 (N, 2). 돌려주는 값: 이번에 보낼 (vx, wz). 끝나면 phase == 'done'."""
		grid, res, ox, oy, seq = m
		self.mark_covered(pose)
		if self.phase == 'look':
			if self.since is None:
				self.since = now
			if self.last_yaw is not None:
				self.turned += abs(wrap(pose[2] - self.last_yaw))  # 실제로 돈 각을 지도 위 방향으로 잰다
			self.last_yaw = pose[2]
			if self.turned < LOOK_ANGLE:
				if now - self.since > LOOK_TIMEOUT:
					return self.finish('둘러보기에서 돌지 않는다 → 토크가 켜져 있는지 본다 (6-2절)')
				return 0.0, TURN_SPEED
			self.wait(seq, f'둘러봤다. 새 지도 {MAP_WAIT}장을 기다린다')
		if self.phase == 'wait':
			if seq < self.wait_until:
				return 0.0, 0.0
			self.plan(now, m, pose)
			return 0.0, 0.0
		if self.phase == 'go':
			return self.go(now, m, pose, np.concatenate((points, wall_points(grid, res, ox, oy, pose))))
		if self.phase == 'face':
			error = wrap(self.goal[2] - pose[2])
			if abs(error) >= TURN_STOP:
				return 0.0, clamp_turn(TURN_GAIN * error)
			self.visited.append(self.goal[:2])
			self.failures = 0
			return self.wait(seq, f'도착. 프런티어 쪽을 보고 새 지도 {MAP_WAIT}장을 기다린다')
		return 0.0, 0.0

	def plan(self, now, m, pose):
		"""frontier_core.choose_goal로 다음 목표를 고른다. 갈 곳이 없으면 새 지도로 한 번 더 보고, 그래도 없으면 끝."""
		grid, res, ox, oy, seq = m
		if self.goals >= MAX_GOALS:
			return self.finish(f'목표를 {MAX_GOALS}개 골랐다 → 멈춘다')
		goal, report = fc.choose_goal(grid, res, fc.to_cell(pose[0], pose[1], res, ox, oy),
			[fc.to_cell(x, y, res, ox, oy) for x, y in self.visited])
		if goal is None:
			point, left = self.next_cover(m, pose) if self.cover else (None, 0)
			if point is not None:  # 모르는 곳은 없다 → 아직 안 밟은 점으로 (구석구석 돌기)
				self.is_empty_once = False
				self.covers += 1
				self.goal = (point[0] * COVER_STEP, point[1] * COVER_STEP, None)  # 방향 None = 도착해도 돌지 않는다
				self.cover_point = point
				self.phase, self.since, self.route_seq, self.blocked_since, self.rotating = 'go', now, None, None, False
				self.message = f'(구석구석 {self.covers}) 남은 점 {left}개 → 점 ({self.goal[0]:+.2f}, {self.goal[1]:+.2f})'
				return 0.0, 0.0
			if self.is_empty_once:  # 서로 다른 지도 두 장에서 연달아 없어야 끝낸다 (지도가 덜 고쳐졌을 수 있다)
				return self.finish(f'갈 곳이 없다 → 지도를 다 만들었다 (프런티어 목표 {self.goals}개 · 구석구석 점 {self.covers}개, '
					f'프런티어 묶음: {fc.describe(report)})')
			self.is_empty_once = True
			return self.wait(seq, '갈 곳이 없다. 새 지도로 한 번 더 본다')
		self.is_empty_once = False
		x, y = fc.to_xy(goal, res, ox, oy)
		self.goal, self.goals = (x, y, goal[2]), self.goals + 1
		self.phase, self.since, self.route_seq, self.blocked_since, self.rotating = 'go', now, None, None, False
		self.message = (f'[{self.goals}] 프런티어 묶음 {len(report)}개: {fc.describe(report)} '
			f'→ 목표 ({x:+.2f}, {y:+.2f}) 방향 {math.degrees(goal[2]):+.0f}°')
		return 0.0, 0.0

	def go(self, now, m, pose, points):
		"""길을 따라간다. 새 지도가 오면 같은 목표로 길을 다시 찾는다 (새로 보인 벽 · 원점이 바뀐 지도)."""
		grid, res, ox, oy, seq = m
		if seq != self.route_seq:
			self.route_seq = seq
			self.path, self.safe = route(grid, res, ox, oy, pose, self.goal)
			if self.path is None:
				return self.fail(seq, '목표로 가는 길이 없어졌다')
		if math.dist(pose[:2], self.goal[:2]) <= ARRIVE:
			if self.goal[2] is None:  # 구석구석 점: 서지 않고 바로 다음 목표
				self.covered.add(self.cover_point)
				self.failures = 0
				return self.plan(now, m, pose)
			self.phase = 'face'
			return 0.0, 0.0
		if now - self.since > GOAL_TIMEOUT:
			return self.fail(seq, f'{GOAL_TIMEOUT:.0f}초 안에 못 갔다')
		aim = aim_point(self.path, pose, self.safe, res, ox, oy)
		error = wrap(math.atan2(aim[1] - pose[1], aim[0] - pose[0]) - pose[2])  # 가야 할 쪽 - 지금 보는 쪽
		if abs(error) > TURN_START:
			self.rotating = True
		elif abs(error) < TURN_STOP:
			self.rotating = False
		vx = 0.0 if self.rotating else SPEED * math.cos(error)  # 틀어진 만큼 천천히 간다
		wz = clamp_turn(TURN_GAIN * error)
		if is_unsafe(points, vx, wz):
			if self.blocked_since is None:
				self.blocked_since = now
			if now - self.blocked_since > BLOCKED_TIMEOUT:
				return self.fail(seq, f'앞이 막혀 {BLOCKED_TIMEOUT:.0f}초 넘게 못 갔다')
			return 0.0, wz  # 부딪힐 것 같으면 앞으로 가지 않는다 (제자리 회전은 안전하다)
		self.blocked_since = None
		return vx, wz

	def wait(self, seq, message):
		self.phase, self.wait_until, self.message = 'wait', seq + MAP_WAIT, message
		return 0.0, 0.0

	def fail(self, seq, why):
		"""이 목표는 다시 고르지 않는다. 연달아 MAX_FAILURES번이면 끝낸다."""
		if self.goal[2] is None:
			self.covered.add(self.cover_point)
		else:
			self.visited.append(self.goal[:2])
		self.failures += 1
		if self.failures >= MAX_FAILURES:
			return self.finish(f'{why} → 목표가 {MAX_FAILURES}번 연달아 실패해 멈춘다')
		return self.wait(seq, f'{why} → 이 목표는 버리고 다음 목표를 고른다')

	def mark_covered(self, pose):
		"""로봇 가운데에서 COVER_RADIUS 안의 구석구석 점을 밟은 것으로 친다 (가는 길에 지나간 점도)."""
		n0, m0 = round(pose[0] / COVER_STEP), round(pose[1] / COVER_STEP)
		for n in (n0 - 1, n0, n0 + 1):
			for k in (m0 - 1, m0, m0 + 1):
				if math.hypot(n * COVER_STEP - pose[0], k * COVER_STEP - pose[1]) <= COVER_RADIUS:
					self.covered.add((n, k))

	def next_cover(self, m, pose):
		"""아직 안 밟은 점 중 갈 수 있는(안전한 칸에 있고 BFS가 닿는) 가장 가까운 점과 남은 점 수. 없으면 (None, 0)."""
		grid, res, ox, oy, _ = m
		safe, steps = reach(grid, res, ox, oy, pose)
		if steps is None:
			return None, 0
		h, w = grid.shape
		best, best_steps, left = None, None, 0
		for n in range(math.ceil(ox / COVER_STEP), math.floor((ox + w * res) / COVER_STEP) + 1):
			for k in range(math.ceil(oy / COVER_STEP), math.floor((oy + h * res) / COVER_STEP) + 1):
				cell = fc.to_cell(n * COVER_STEP, k * COVER_STEP, res, ox, oy)
				if (n, k) in self.covered or not (0 <= cell[0] < h and 0 <= cell[1] < w):
					continue
				if not safe[cell] or steps[cell] < 0:
					continue
				left += 1
				if best is None or steps[cell] < best_steps:
					best, best_steps = (n, k), steps[cell]
		return best, left

	def finish(self, message):
		self.phase, self.message = 'done', message
		return 0.0, 0.0


class AutoMapper(Node):
	def __init__(self, cover=True):
		super().__init__('auto_mapper')
		map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
		self.create_subscription(OccupancyGrid, 'map', self.on_map, map_qos)  # 05장 6-1절과 같은 지도용 QoS
		self.create_subscription(LaserScan, '/lekiwi/sensor/scan_filtered', self.on_scan, qos_profile_sensor_data)
		self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
		self.tf_buffer = Buffer()
		self.tf_listener = TransformListener(self.tf_buffer, self)
		self.mapper = Mapper(cover)
		self.map, self.map_seq, self.map_at = None, 0, 0.0
		self.scan, self.scan_at = None, 0.0
		self.tf_stamp, self.tf_at = None, 0.0
		self.message = None
		self.get_logger().info(f'앞으로 {SPEED} m/s · 회전 최대 {TURN_SPEED} rad/s, 구석구석 돌기 {"켬" if cover else "끔"}')
		self.create_timer(0.1, self.tick)  # 0.1초마다 명령을 보낸다 (로봇은 0.3초 끊기면 선다)

	def on_map(self, msg):
		self.map_seq += 1
		self.map, self.map_at = msg, time.monotonic()

	def on_scan(self, msg):
		self.scan, self.scan_at = msg, time.monotonic()

	def scan_points(self):
		"""스캔 → 로봇 기준 점 (N, 2). 라이다가 거꾸로 달려 각도 부호가 반대다 (03장 scan_front.py와 같다)."""
		s = self.scan
		r = np.array(s.ranges, dtype=float)
		a = -(s.angle_min + np.arange(len(r)) * s.angle_increment)
		ok = np.isfinite(r) & (r >= s.range_min) & (r <= min(s.range_max, GUARD_RANGE))
		return np.column_stack((r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])))

	def robot_pose(self):
		"""map 기준 로봇 (x, y, yaw). TF가 없거나 0.5초 넘게 새로 오지 않았으면(Cartographer가 꺼짐) None."""
		try:
			t = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
		except TransformException:
			return None
		stamp = (t.header.stamp.sec, t.header.stamp.nanosec)
		if stamp != self.tf_stamp:  # 로봇과 PC의 시계가 달라도 되게, 값이 바뀐 때를 PC 시계로 잰다
			self.tf_stamp, self.tf_at = stamp, time.monotonic()
		if time.monotonic() - self.tf_at > 0.5:
			return None
		q = t.transform.rotation
		yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
		return t.transform.translation.x, t.transform.translation.y, yaw

	def tick(self):
		now = time.monotonic()
		pose = self.robot_pose()
		missing = [name for name, ok in (('/map', self.map is not None and now - self.map_at < 5.0),
			('스캔', self.scan is not None and now - self.scan_at < 0.5),
			('TF map → base_footprint', pose is not None)) if not ok]
		if missing:
			self.cmd_pub.publish(Twist())
			self.get_logger().info(f'기다리는 중 (서 있다): {", ".join(missing)}', throttle_duration_sec=2.0)
			return
		info = self.map.info
		grid = np.array(self.map.data, dtype=np.int8).reshape(info.height, info.width)
		m = (grid, info.resolution, info.origin.position.x, info.origin.position.y, self.map_seq)
		vx, wz = self.mapper.step(now, m, pose, self.scan_points())
		cmd = Twist()
		cmd.linear.x, cmd.angular.z = vx, wz
		self.cmd_pub.publish(cmd)
		if self.mapper.message != self.message:
			self.message = self.mapper.message
			self.get_logger().info(self.message)


def simulate(n_boxes, yaml_path, cover=True):
	"""로봇 없이: 저장한 지도를 '진짜 맵'으로 보고, 가상 라이다(frontier_core.fake_scan)와 가상 바퀴로 Mapper를 돌린다.

	shortcut: 지도는 1초마다 그 자리에서 쏜 가상 스캔으로만 칠하고 바퀴 미끄러짐 · 스캔 잡음은 없다. 실물 대신이 아니다.
	돌려주는 값: 다 만들었고, 벽에 닿지 않았고, 빈 곳을 90 % 넘게 알아냈으면 True.
	"""
	truth, res, ox, oy = fc.load_map(yaml_path)
	walls = truth == 100
	for x0, x1, y0, y1 in fc.BOXES[:n_boxes]:
		(iy0, ix0), (iy1, ix1) = fc.to_cell(x0, y0, res, ox, oy), fc.to_cell(x1, y1, res, ox, oy)
		walls[iy0:iy1, ix0:ix1] = True
	iy, ix = np.nonzero(walls)
	wall_xy = np.column_stack((ox + (ix + 0.5) * res, oy + (iy + 0.5) * res))
	known = np.full(truth.shape, fc.UNKNOWN, dtype=np.int8)
	mapper, (x, y, yaw), seq, t, closest = Mapper(cover), (0.0, 0.0, -math.pi / 2), 0, 0.0, math.inf  # 출발 = 테이프 (0, 0, -90°)
	driven = 0.0
	print(f'지도 {os.path.basename(yaml_path)}, 상자 {n_boxes}개, 앞으로 {SPEED} m/s · 회전 {TURN_SPEED} rad/s. '
		'가상 로봇이 (0, 0) -90°에서 출발한다')
	message = None
	while mapper.phase != 'done' and t < 900.0:
		if t >= seq:  # 1초마다 새 지도 (Cartographer처럼)
			fc.fake_scan(known, walls, fc.to_cell(x, y, res, ox, oy), yaw)
			seq += 1
		dx, dy = wall_xy[:, 0] - x, wall_xy[:, 1] - y
		c, s = math.cos(yaw), math.sin(yaw)
		local = np.column_stack((c * dx + s * dy, -s * dx + c * dy))
		angle = np.degrees(np.arctan2(local[:, 1], local[:, 0]))
		shadow = np.zeros(len(local), bool)
		for w in fc.WHEELS_DEG:
			shadow |= np.abs((angle - w + 180.0) % 360.0 - 180.0) < 18.0  # 바퀴에 가린 방향은 라이다가 못 본다
		points = local[~shadow & (np.hypot(dx, dy) <= GUARD_RANGE)]
		vx, wz = mapper.step(t, (known, res, ox, oy, seq), (x, y, yaw), points)
		if mapper.message != message:
			message = mapper.message
			print(f'{t:6.1f} s  ({x:+.2f}, {y:+.2f}) {math.degrees(yaw):+4.0f}°  {message}')
		x, y, yaw = x + vx * math.cos(yaw) * 0.1, y + vx * math.sin(yaw) * 0.1, wrap(yaw + wz * 0.1)
		driven += vx * 0.1
		closest = min(closest, float(np.hypot(dx, dy).min()))
		t += 0.1
	inside = (truth == 0) & ~walls  # 상자 밑은 빼고 센다
	found = ((known >= 0) & (known <= fc.FREE_MAX) & inside).sum() / inside.sum()
	print(f'끝: {t:.0f} s, 달린 거리 {driven:.1f} m, 알아낸 빈 곳 {found * 100:.0f} %, 벽 칸 가운데까지 가장 가까이 {closest:.2f} m')
	ok = '지도를 다 만들었다' in mapper.message and closest > BODY - 0.01 and found > 0.9
	print('시뮬레이션 통과' if ok else '시뮬레이션 실패')
	return ok


def main():
	global SPEED, TURN_SPEED
	parser = argparse.ArgumentParser(description='06장: 프런티어 탐색 + 구석구석 돌기로 지도를 스스로 넓힌다 (Nav2 없이)')
	parser.add_argument('--speed', type=float, default=SPEED, help=f'앞으로 [m/s], 기본 {SPEED}, 최대 {MAX_SPEED}')
	parser.add_argument('--turn', type=float, default=TURN_SPEED, help=f'회전 최대 [rad/s], 기본 {TURN_SPEED}, 최대 {MAX_TURN}')
	parser.add_argument('--no-cover', action='store_true', help='프런티어만 (구석구석 돌기 없이)')
	parser.add_argument('--sim', nargs='*', metavar='ARG', help='로봇 없이: --sim [상자 수] [지도.yaml]')
	args = parser.parse_args()
	if not 0.0 < args.speed <= MAX_SPEED:
		parser.error(f'--speed는 0보다 크고 {MAX_SPEED} 이하로 준다')
	if not 0.0 < args.turn <= MAX_TURN:
		parser.error(f'--turn은 0보다 크고 {MAX_TURN} 이하로 준다')
	SPEED, TURN_SPEED = args.speed, args.turn
	if args.sim is not None:
		n_boxes = int(args.sim[0]) if args.sim else 1
		yaml_path = args.sim[1] if len(args.sim) > 1 else os.path.join(HERE, '..', 'maps', 'arena_map.yaml')
		sys.exit(0 if simulate(n_boxes, yaml_path, not args.no_cover) else 1)
	# Ctrl+C · 창 닫기를 rclpy 대신 받아 '그만' 표시만 한다 → 반복문을 나와 0을 보내고 끝낸다
	rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
	node = AutoMapper(not args.no_cover)
	stop = []
	for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
		signal.signal(sig, lambda *_: stop.append(True))
	while rclpy.ok() and not stop and node.mapper.phase != 'done':
		rclpy.spin_once(node, timeout_sec=0.1)
	for _ in range(3):
		node.cmd_pub.publish(Twist())  # 0을 보내 확실히 세운다
		time.sleep(0.05)
	if node.mapper.phase == 'done':
		node.get_logger().info('끝. 토크는 켜진 채다 → 터미널 ④에서 끈다 (6-5절)')
	else:
		node.get_logger().info('멈췄다 (Ctrl+C · 창 닫기). 이어 하려면 다시 실행한다')
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
