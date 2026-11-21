"""10장 실습: ArUco 정렬의 계산 부분 (ROS 없이 OpenCV · numpy만). 노드는 aruco_align.py.

영상 → 마커 ID · 꼭짓점 → 카메라 기준 마커 중심 (solvePnP) → 스테이션 자세 (가운데 · 방향)
→ 가르친 자세까지 남은 오차 → 속도 명령 (P 제어).

카메라 좌표 (OpenCV): x 오른쪽, y 아래, z 앞.  로봇 좌표 (/cmd_vel): x 앞, y 왼쪽, z 반시계.

로봇 없이 해 보기 (가상 로봇이 비켜 선 자리에서 정렬):
	python3 aruco_core.py                  # 10 cm 뒤 · 2 cm 왼쪽 · 5° 반시계에서 출발
	python3 aruco_core.py -0.05 -0.03 -8   # 앞 [m] · 왼쪽 [m] · 반시계 [도]
"""
from collections import deque
import math
import sys

import cv2
import numpy as np
import yaml

DICTIONARY = cv2.aruco.DICT_4X4_50  # 수업용 마커 (make_aruco_a4_20mm.py)
MARKER_SIZE = 0.020  # [m] 검은 테두리 바깥 한 변 (흰 여백 제외)

# P 제어: 속도 = 이득 x 오차. 상한 · 하한 · 허용치는 실물에서 조정한다
K_FORWARD = 1.0  # [1/s] 앞뒤 오차 1 cm → 0.01 m/s
K_LEFT = 1.0  # [1/s] 옆 오차 1 cm → 0.01 m/s
K_TURN = 1.0  # [1/s] 방향 오차 10° (0.17 rad) → 0.17 rad/s
MAX_SPEED = 0.05  # [m/s] 스테이션 바로 앞이라 느리게 (로봇 상한은 0.23)
MAX_TURN = 0.30  # [rad/s]
MIN_SPEED = 0.01  # [m/s] 이보다 작은 명령은 바퀴가 마찰을 못 넘을 수 있다
MIN_TURN = 0.05  # [rad/s]
TOL_FORWARD = 0.010  # [m] 이 안이면 그 축은 멈춘다 (= 맞음)
TOL_LEFT = 0.005  # [m]
TOL_TURN = math.radians(1.0)  # [rad]
AVERAGE_FRAMES = 5  # 최근 몇 장의 평균으로 흔들림을 줄인다
ALIGNED_FRAMES = 10  # 세 축이 모두 허용치 안에 이만큼 연속이면 도착
SEARCH_TURN = 0.20  # [rad/s] 한 장만 보일 때 안 보이는 쪽으로 도는 빠르기 (약 11°/s)
SEARCH_BACK = 0.02  # [m/s] 한 장만 보이는데 가르친 자리보다 가까우면 이 빠르기로 조금 물러난다

# solvePnP(IPPE_SQUARE)가 원하는 마커 네 꼭짓점 순서: 왼위 · 오른위 · 오른아래 · 왼아래 (검출 순서와 같다)
_HALF = MARKER_SIZE / 2
MARKER_CORNERS = np.array(
	[[-_HALF, _HALF, 0], [_HALF, _HALF, 0], [_HALF, -_HALF, 0], [-_HALF, -_HALF, 0]], np.float32)


def make_detector():
	"""회색 영상 → (corners, ids) 검출 함수. Ubuntu 24.04 apt 의 OpenCV 4.6 (옛 함수)과 4.7+ (새 클래스)를 다 받는다."""
	dictionary = cv2.aruco.getPredefinedDictionary(DICTIONARY)
	is_new_api = hasattr(cv2.aruco, 'ArucoDetector')
	parameters = cv2.aruco.DetectorParameters() if is_new_api else cv2.aruco.DetectorParameters_create()
	parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX  # 꼭짓점을 픽셀보다 잘게 → 거리가 덜 흔들린다
	# 다듬는 창을 작게: OpenCV 4.6(Ubuntu apt) 기본(반 변 5 px)은 마커가 한 변 30 px 아래로 작아지면(칸 하나 5 px 안팎,
	# 전방 카메라로 45 cm 넘게) 안쪽 칸 모서리로 끌려가 거리가 수 cm 틀어진다. 2 px 이면 25~60 cm 에서 1 cm 안으로 맞는다.
	# OpenCV 4.8+ 는 창을 마커 크기에 맞춰 스스로 줄여서 2 든 5 든 같다 (test_aruco_core 의 가상 영상으로 비교)
	parameters.cornerRefinementWinSize = 2
	if is_new_api:
		detector = cv2.aruco.ArucoDetector(dictionary, parameters)
		return lambda gray: detector.detectMarkers(gray)[:2]
	return lambda gray: cv2.aruco.detectMarkers(gray, dictionary, parameters=parameters)[:2]


def load_camera_info(path):
	"""캘리브레이션 YAML (camera_info 꼴) → (K 3x3, 왜곡 계수, (가로, 세로))."""
	with open(path) as file:
		info = yaml.safe_load(file)
	k = np.array(info['camera_matrix']['data'], float).reshape(3, 3)
	dist = np.array(info['distortion_coefficients']['data'], float)
	return k, dist, (int(info['image_width']), int(info['image_height']))


def marker_centers(gray, detect, k, dist):
	"""회색 영상 → {마커 ID: 카메라 기준 마커 중심 [x, y, z] (m)}. 쓸 수 없는 ID 는 값이 None.

	마커의 '위치'(tvec)만 쓴다. 20 mm 마커 한 장의 '기울기'(rvec)는 작은 흔들림에도 뒤집히곤 해서 방향은 두 마커로 잰다.
	같은 ID 가 두 장 넘게 보이면 (예비 마커 · 다른 조 스테이션) 어느 것인지 모르므로 None 으로 둔다."""
	corners, ids = detect(gray)
	return centers_from_corners(corners, ids, k, dist)


def centers_from_corners(corners, ids, k, dist):
	"""검출 결과 (corners, ids) → {마커 ID: 마커 중심 [x, y, z]} (marker_centers 의 뒷부분. 화면에 그릴 때 검출을 한 번만 하려고 나눴다)."""
	centers = {}
	if ids is None or len(ids) == 0:  # OpenCV 4.6 은 못 찾으면 None, 새 버전은 빈 배열
		return centers
	for marker_corners, marker_id in zip(corners, ids.ravel()):
		marker_id = int(marker_id)
		if marker_id in centers:
			centers[marker_id] = None
			continue
		ok, _, tvec = cv2.solvePnP(
			MARKER_CORNERS, marker_corners.reshape(4, 2).astype(np.float32), k, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
		centers[marker_id] = tvec.ravel() if ok else None
	return centers


def station_pose(left, right):
	"""왼쪽 · 오른쪽 마커 중심 → 스테이션 자세 (x 가운데가 오른쪽으로 [m], z 가운데까지 앞으로 [m], yaw [rad]).

	yaw = 두 마커를 잇는 선이 돈 각도. 오른쪽 마커가 더 멀면 +, 정면으로 마주 보면 0."""
	x = (left[0] + right[0]) / 2
	z = (left[2] + right[2]) / 2
	yaw = math.atan2(right[2] - left[2], right[0] - left[0])
	return x, z, yaw


def mean_pose(poses):
	"""스테이션 자세 몇 개의 평균. yaw 는 ±90° 안이라 그냥 평균해도 된다."""
	return tuple(float(value) for value in np.mean(list(poses), axis=0))


def remaining_motion(pose, target):
	"""지금 자세 → 가르친 자세(target)까지 남은 오차 (앞 [m], 왼쪽 [m], 반시계 [rad]) — /cmd_vel 과 같은 축.

	스테이션이 목표보다 멀면 앞으로(+), 오른쪽에 보이면 오른쪽으로(−), 오른쪽 끝이 더 멀면 반시계로(+) 가야 한다."""
	x, z, yaw = pose
	target_x, target_z, target_yaw = target
	return z - target_z, -(x - target_x), yaw - target_yaw


def p_term(error, gain, tolerance, low, high):
	"""P 제어 한 축: 허용치 안이면 0. 밖이면 gain x error 를 크기 [low, high] 로 자른다 (방향은 error 와 같다)."""
	if abs(error) <= tolerance:
		return 0.0
	return math.copysign(min(max(abs(gain * error), low), high), error)


def velocity_command(motion):
	"""남은 오차 (앞, 왼쪽, 반시계) → 속도 (vx [m/s], vy [m/s], wz [rad/s]). 세 축을 한꺼번에 줄인다 (옴니 휠)."""
	forward, left, turn = motion
	vx = p_term(forward, K_FORWARD, TOL_FORWARD, MIN_SPEED, MAX_SPEED)
	vy = p_term(left, K_LEFT, TOL_LEFT, MIN_SPEED, MAX_SPEED)
	speed = math.hypot(vx, vy)
	if speed > MAX_SPEED:  # 앞 · 옆이 둘 다 상한이면 대각선으로 0.07 m/s 가 된다 → 합친 빠르기를 상한에 맞춘다
		vx, vy = vx * MAX_SPEED / speed, vy * MAX_SPEED / speed
	return vx, vy, p_term(turn, K_TURN, TOL_TURN, MIN_TURN, MAX_TURN)


def search_command(left, right, target_z=None):
	"""두 마커 중 한 장만 보일 때의 속도: 안 보이는 쪽으로 돈다. 둘 다 보이거나 둘 다 안 보이면 None.

	left · right = 카메라 기준 마커 중심 [x, y, z] 또는 None (안 보임). 왼쪽 마커가 안 보이면 반시계로 돈다 —
	로봇이 반시계로 돌면 화면이 왼쪽을 비춰, 화면 왼쪽 밖에 있던 마커가 들어온다. 보이는 마커가 가르친 자리(target_z)보다
	가까우면 두 장이 한 화면에 안 들어갈 수 있어 조금 물러나며 돈다."""
	if (left is None) == (right is None):
		return None
	seen = right if left is None else left
	wz = SEARCH_TURN if left is None else -SEARCH_TURN
	vx = -SEARCH_BACK if target_z is not None and seen[2] < target_z else 0.0
	return vx, 0.0, wz


def is_aligned(motion):
	"""세 축이 모두 허용치 안인가 (= velocity_command 가 0, 0, 0)."""
	forward, left, turn = motion
	return abs(forward) <= TOL_FORWARD and abs(left) <= TOL_LEFT and abs(turn) <= TOL_TURN


# ── 로봇 없이 해 보기: 가상 로봇 · 가상 스테이션 ──────────────────────────
# 카메라 자리는 로봇 모델(lekiwi_description, 아직 실측 보정 전) 값: 로봇 중심에서 앞으로 10.7 cm, 바닥에서 6.9 cm,
# 정면을 본다. 화각은 lekiwi12 전방 카메라 캘리브레이션(fx 636 px)으로 가로 약 53° (모델의 70° 보다 좁다).
# 마커 중심은 바닥에서 3.5 cm 로 둔다 (실측 전)
SIM_FPS = 30  # 영상이 오는 빠르기 [장/s]
SIM_CAMERA_FORWARD = 0.107  # [m]
SIM_DROP = 0.034  # [m] 마커 중심이 카메라보다 아래 (카메라 y 는 아래가 +)
SIM_WIDTH = 0.14  # [m] 두 마커 중심 사이 — 팔레트 단상 (사진으로 어림: 단상 약 14 cm, 렉 약 19 cm)
SIM_DISTANCE = 0.25  # [m] 가르친 자리: 카메라 → 스테이션 가운데
SIM_HALF_FOV = math.atan(320 / 636)  # 가로 화각의 반 (약 26.7°) — 마커가 이 밖이면 안 보인다
SIM_MAX_TIME = 30.0  # [s] aruco_align.py 의 GO_TIMEOUT 과 같다


def camera_view(robot, camera_yaw=0.0):
	"""가상 세상에서 로봇 자세 (X, Y, 방향 [rad]) → 카메라에서 본 (왼쪽, 오른쪽) 마커 중심 [x, y, z].

	스테이션 가운데 = 원점, 마커 두 장은 (0, ±폭/2) 에서 −X 쪽을 본다. camera_yaw = 카메라가 몸체보다 돌아 붙은 각도 (조립 오차)."""
	x_robot, y_robot, heading = robot
	camera_x = x_robot + SIM_CAMERA_FORWARD * math.cos(heading)
	camera_y = y_robot + SIM_CAMERA_FORWARD * math.sin(heading)
	look = heading + camera_yaw
	views = []
	for marker_y in (SIM_WIDTH / 2, -SIM_WIDTH / 2):  # 왼쪽(+Y) 먼저
		dx, dy = -camera_x, marker_y - camera_y
		ahead = math.cos(look) * dx + math.sin(look) * dy
		to_left = -math.sin(look) * dx + math.cos(look) * dy
		views.append(np.array([-to_left, SIM_DROP, ahead]))
	return views


def in_view(views):
	"""마커가 흰 여백까지 모두 가로 화각 안에 있나 (가상 카메라). 중심만 들어와도 가장자리가 잘리면 못 찾는다."""
	edge = MARKER_SIZE / 2 + 0.005  # [m] 마커 반 변 + 흰 여백 조금
	return all(math.atan2(abs(center[0]) + edge, center[2]) < SIM_HALF_FOV for center in views)


def simulate(start, latency=6, noise=0.001, camera_yaw_deg=3.0, seed=1, report=None):
	"""가상 로봇을 가르친 자리에서 start = (앞 [m], 왼쪽 [m], 반시계 [도]) 만큼 비켜 놓고 정렬시킨다.

	latency = 명령이 늦게 닿는 영상 수 (6장 = 0.2 s, 와이파이 · 계산), noise = 마커 깊이 흔들림 [m] (옆은 그 0.3배).
	한 장만 보이면 노드처럼 search_command 로 안 보이는 쪽으로 돈다.
	돌려주는 값: (걸린 시간 [s], 끝난 자리 - 가르친 자리 (앞 m, 왼쪽 m, 반시계 도)). 두 장 다 놓치거나 시간이 넘으면 시간이 None."""
	rng = np.random.default_rng(seed)
	camera_yaw = math.radians(camera_yaw_deg)
	home = (-(SIM_DISTANCE + SIM_CAMERA_FORWARD), 0.0, 0.0)  # 가르친 자리 (정중앙, 정면)
	target = station_pose(*camera_view(home, camera_yaw))
	x, y, heading = home[0] + start[0], home[1] + start[1], math.radians(start[2])
	recent = deque(maxlen=AVERAGE_FRAMES)
	pending = deque([(0.0, 0.0, 0.0)] * latency)  # 아직 로봇에 닿지 않은 명령
	aligned = 0
	dt = 1.0 / SIM_FPS

	def result(seconds):
		return seconds, (x - home[0], y - home[1], math.degrees(heading))

	for frame in range(int(SIM_MAX_TIME * SIM_FPS)):
		left, right = (center + rng.normal(0.0, noise, 3) * (0.3, 0.0, 1.0) for center in camera_view((x, y, heading), camera_yaw))
		left, right = (center if in_view([center]) else None for center in (left, right))
		if left is None and right is None:
			return result(None)  # 두 장 다 화면 밖 → 노드라면 멈추고 기다린다 (영영 못 끝냄)
		if left is None or right is None:  # 한 장만 → 안 보이는 쪽으로 찾아 돈다
			recent.clear()
			command, motion = search_command(left, right, target[1]), None
			aligned = 0
		else:
			recent.append(station_pose(left, right))
			motion = remaining_motion(mean_pose(recent), target)
			command = velocity_command(motion)
			aligned = aligned + 1 if is_aligned(motion) else 0
		if report and frame % (SIM_FPS // 2) == 0 and motion is not None:
			report(frame * dt, motion, command)
		if aligned >= ALIGNED_FRAMES:
			return result(frame * dt)
		pending.append(command)
		vx, vy, wz = pending.popleft()
		x += (vx * math.cos(heading) - vy * math.sin(heading)) * dt
		y += (vx * math.sin(heading) + vy * math.cos(heading)) * dt
		heading += wz * dt
	return result(None)


def format_pose(pose):
	x, z, yaw = pose
	return f'가운데 x {x * 100:+.1f} cm · z {z * 100:.1f} cm · 방향 {math.degrees(yaw):+.1f}°'


def format_motion(motion):
	forward, left, turn = motion
	return f'앞 {forward * 100:+5.1f} cm · 왼쪽 {left * 100:+5.1f} cm · 반시계 {math.degrees(turn):+5.1f}°'


def demo(start):
	latency = 6  # 명령이 늦게 닿는 영상 수 (6장 = 0.2 s)
	print(f'가상 로봇: 목표 자리에서 앞 {start[0] * 100:+.0f} cm · 왼쪽 {start[1] * 100:+.0f} cm · '
		  f'반시계 {start[2]:+.0f}° 비켜 출발 (명령 {latency / SIM_FPS:.1f} s 늦음, 카메라 3° 비뚤게 붙음)')
	home_x = -(SIM_DISTANCE + SIM_CAMERA_FORWARD)
	if not any(in_view([c]) for c in camera_view((home_x + start[0], start[1], math.radians(start[2])), math.radians(3.0))):
		print('출발 자리에서 마커가 두 장 다 화면(가로 약 53°) 밖이다 — 덜 돌리거나, 덜 비키거나, 더 뒤에서 출발한다')
		return

	def report(t, motion, command):
		print(f't={t:4.1f}s  오차 {format_motion(motion)}  → vx {command[0]:+.3f} vy {command[1]:+.3f} wz {command[2]:+.3f}')

	seconds, error = simulate(start, latency=latency, report=report)
	if seconds is None:
		print('정렬 실패: 마커가 화면 밖으로 나갔거나 시간이 넘었다')
		return
	print(f'정렬 끝 ({seconds:.1f} s). 가르친 자리와의 차이: '
		  f'앞 {error[0] * 100:+.1f} cm · 왼쪽 {error[1] * 100:+.1f} cm · 반시계 {error[2]:+.1f}°')


if __name__ == '__main__':
	demo([float(value) for value in sys.argv[1:4]] if len(sys.argv) >= 4 else [-0.10, 0.02, 5.0])
