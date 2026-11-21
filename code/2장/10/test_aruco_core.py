"""10장 실습: aruco_core.py 자체 시험 (카메라 · 로봇 없이). python3 test_aruco_core.py → 마지막 줄 '모든 시험 통과'.

가상 카메라 영상에 마커 두 장을 알려진 자리에 그려 넣고 되찾는지, 오차의 부호 · 속도 명령이 맞는지,
가상 로봇이 여러 출발 자리에서 가르친 자리로 돌아오는지 본다.
"""
import math

import cv2
import numpy as np

import aruco_core as ac

# lekiwi12 전방 카메라 캘리브레이션과 비슷한 640x480 카메라 (가로 화각 약 53°). 렌즈 왜곡은 없다고 둔다
K = np.array([[636.0, 0.0, 325.0], [0.0, 637.0, 269.0], [0.0, 0.0, 1.0]])
DIST = np.zeros(5)
SIZE = (640, 480)


def render(markers, scale=4):
	"""markers = [(ID, 회전 3x3, 중심 [x, y, z]), ...] → 그 자세로 마커(흰 여백 포함)를 그린 회색 영상 (배경 128).

	scale 배로 크게 그린 뒤 줄인다 — 진짜 렌즈처럼 경계가 부드러워진다 (그냥 그리면 계단이 져 거리가 틀어진다)."""
	dictionary = cv2.aruco.getPredefinedDictionary(ac.DICTIONARY)
	generate = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker  # 4.7+ · 4.6
	big_size = (SIZE[0] * scale, SIZE[1] * scale)
	big_k = K.copy()
	big_k[:2, :2] *= scale
	big_k[:2, 2] = (K[:2, 2] + 0.5) * scale - 0.5  # 픽셀 중심 기준을 맞춘다
	frame = np.full(big_size[::-1], 128, np.uint8)
	for marker_id, rotation, center in markers:
		marker_px, quiet_px = 60, 12
		image = cv2.copyMakeBorder(
			generate(dictionary, marker_id, marker_px), quiet_px, quiet_px, quiet_px, quiet_px, cv2.BORDER_CONSTANT, value=255)
		side = image.shape[0]
		half = ac.MARKER_SIZE / 2 * side / marker_px  # 흰 여백까지 포함한 반 변 [m]
		board = np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]])
		rvec, _ = cv2.Rodrigues(rotation)
		projected, _ = cv2.projectPoints(board, rvec, np.array(center, float), big_k, DIST)
		edges = np.float32([[-0.5, -0.5], [side - 0.5, -0.5], [side - 0.5, side - 0.5], [-0.5, side - 0.5]])
		homography = cv2.getPerspectiveTransform(edges, projected.reshape(4, 2).astype(np.float32))
		warped = cv2.warpPerspective(image, homography, big_size, flags=cv2.INTER_NEAREST)
		inside = cv2.warpPerspective(np.full_like(image, 255), homography, big_size, flags=cv2.INTER_NEAREST) > 127
		frame[inside] = warped[inside]
	return cv2.resize(frame, SIZE, interpolation=cv2.INTER_AREA)


def station_markers(ids, center, yaw, width=ac.SIM_WIDTH):
	"""스테이션 가운데 center 에서 yaw 만큼 돌아선 마커 두 장 (왼쪽, 오른쪽). 둘 다 카메라 쪽을 본다."""
	along = np.array([math.cos(yaw), 0.0, math.sin(yaw)])  # 왼쪽 → 오른쪽 마커 방향
	facing, _ = cv2.Rodrigues(np.array([math.pi, 0.0, 0.0]))  # 마커 앞면이 카메라를 본다 (OpenCV ArUco 관례)
	turned, _ = cv2.Rodrigues(np.array([0.0, -yaw, 0.0]))  # 마커 x 축이 along 으로 오게
	rotation = turned @ facing
	center = np.array(center, float)
	return [(ids[0], rotation, center - along * width / 2), (ids[1], rotation, center + along * width / 2)]


def test_finds_two_markers_and_station_pose():
	detect = ac.make_detector()
	cases = (((0.0, 0.034, 0.25), 0.0), ((0.03, 0.034, 0.30), 12.0), ((-0.02, 0.03, 0.22), -10.0), ((0.0, 0.034, 0.45), 5.0))
	for center, yaw_deg in cases:
		markers = station_markers((0, 1), center, math.radians(yaw_deg))
		centers = ac.marker_centers(render(markers), detect, K, DIST)
		assert sorted(centers) == [0, 1], centers
		limit = 0.025 * center[2]  # 거리의 2.5 % (25 cm → 6 mm, 45 cm → 11 mm). OpenCV 5.0 은 45 cm 에서 9.6 mm
		for marker_id, _, truth in markers:  # OpenCV 4.6 에서 창 크기가 기본값(5)이면 45 cm 에서 15 mm 넘게 틀어져 여기서 걸린다
			error = centers[marker_id] - truth
			assert abs(error[0]) < limit and abs(error[2]) < limit, (center, yaw_deg, marker_id, error)
		x, z, yaw = ac.station_pose(centers[0], centers[1])
		assert abs(x - center[0]) < limit and abs(z - center[2]) < limit, (center, x, z)
		assert abs(math.degrees(yaw) - yaw_deg) < 3.0, (yaw_deg, math.degrees(yaw))


def test_other_ids_and_empty_image():
	detect = ac.make_detector()
	centers = ac.marker_centers(render(station_markers((2, 3), (0.0, 0.03, 0.25), 0.0)), detect, K, DIST)
	assert sorted(centers) == [2, 3], centers  # 렉 마커는 2 · 3 으로 잡힌다
	assert ac.marker_centers(np.full(SIZE[::-1], 128, np.uint8), detect, K, DIST) == {}


def test_duplicate_id_is_not_used():
	"""같은 ID 가 두 장 보이면 (예비 마커 · 다른 스테이션) 어느 것인지 모르므로 쓰지 않는다."""
	markers = station_markers((0, 1), (0.0, 0.034, 0.25), 0.0)
	_, rotation, center = markers[0]
	markers.append((0, rotation, center + np.array([0.04, -0.05, 0.0])))  # ID 0 을 한 장 더 (조금 위 · 오른쪽)
	centers = ac.marker_centers(render(markers), ac.make_detector(), K, DIST)
	assert sorted(centers) == [0, 1] and centers[0] is None and centers[1] is not None, centers


def test_signs():
	"""한 축만 비켜 있을 때 남은 오차 · 명령의 부호. 가상 세상에서 로봇을 놓아 본다."""
	home = (-(ac.SIM_DISTANCE + ac.SIM_CAMERA_FORWARD), 0.0, 0.0)
	target = ac.station_pose(*ac.camera_view(home))

	def command_at(forward, left, ccw_deg):
		pose = ac.station_pose(*ac.camera_view((home[0] + forward, home[1] + left, math.radians(ccw_deg))))
		return ac.velocity_command(ac.remaining_motion(pose, target))

	assert command_at(0.0, 0.0, 0.0) == (0.0, 0.0, 0.0)  # 가르친 자리 → 안 움직인다
	vx, vy, wz = command_at(-0.05, 0.0, 0.0)  # 5 cm 뒤에 있다 → 앞으로
	assert vx > 0 and vy == 0 and wz == 0, (vx, vy, wz)
	vx, vy, wz = command_at(0.05, 0.0, 0.0)  # 5 cm 너무 다가왔다 → 뒤로
	assert vx < 0 and vy == 0 and wz == 0, (vx, vy, wz)
	vx, vy, wz = command_at(0.0, 0.03, 0.0)  # 3 cm 왼쪽에 있다 → 오른쪽(−y)으로
	assert vy < 0 and wz == 0, (vx, vy, wz)
	vx, vy, wz = command_at(0.0, 0.0, 5.0)  # 반시계로 5° 돌아 있다 → 시계(−z)로
	assert wz < 0, (vx, vy, wz)
	vx, vy, wz = command_at(0.0, 0.0, -5.0)
	assert wz > 0, (vx, vy, wz)


def test_p_term_limits():
	assert ac.p_term(0.004, 1.0, 0.005, 0.01, 0.05) == 0.0  # 허용치 안
	assert ac.p_term(0.006, 1.0, 0.005, 0.01, 0.05) == 0.01  # 작은 명령은 하한으로 올린다
	assert ac.p_term(-0.03, 1.0, 0.005, 0.01, 0.05) == -0.03  # 그 사이는 이득 x 오차
	assert ac.p_term(0.20, 1.0, 0.005, 0.01, 0.05) == 0.05  # 큰 명령은 상한으로 자른다
	assert ac.is_aligned((0.009, -0.004, math.radians(0.9)))
	assert not ac.is_aligned((0.0, 0.006, 0.0))


def test_speed_cap():
	"""앞 · 옆이 둘 다 크면 합친 빠르기(대각선)가 상한을 넘지 않고, 방향은 그대로다."""
	vx, vy, wz = ac.velocity_command((0.20, -0.20, math.radians(30)))
	assert math.hypot(vx, vy) <= ac.MAX_SPEED + 1e-9, (vx, vy)
	assert vx > 0 and vy < 0 and abs(vx + vy) < 1e-9 and wz == ac.MAX_TURN, (vx, vy, wz)
	assert ac.velocity_command((0.03, 0.0, 0.0)) == (0.03, 0.0, 0.0)  # 한 축만이면 P 제어 그대로


def test_simulated_alignment():
	"""가상 로봇 (명령 0.2 s 늦음, 카메라 3° 비뚤게 붙음, 흔들림 1 mm)이 여러 출발 자리에서 가르친 자리로 돌아온다."""
	starts = [(-0.15, 0.0, 0.0), (-0.10, 0.02, 5.0), (-0.05, -0.02, -5.0), (0.03, 0.0, 0.0), (0.0, -0.02, 0.0)]
	for start in starts:
		for seed in (1, 2, 3):
			seconds, error = ac.simulate(start, seed=seed)
			assert seconds is not None and seconds < 10.0, (start, seed, seconds)
			assert abs(error[0]) < 0.015 and abs(error[1]) < 0.01 and abs(error[2]) < 1.0, (start, seed, error)


def test_search_command():
	"""한 장만 보이면 안 보이는 쪽으로 돈다 (왼쪽이 안 보이면 반시계 +). 가르친 자리보다 가까우면 조금 물러난다."""
	far, near = np.array([0.0, 0.03, 0.30]), np.array([0.0, 0.03, 0.15])
	assert ac.search_command(None, far, 0.25) == (0.0, 0.0, ac.SEARCH_TURN)  # 오른쪽(ID 1)만 → 반시계
	assert ac.search_command(far, None, 0.25) == (0.0, 0.0, -ac.SEARCH_TURN)  # 왼쪽(ID 0)만 → 시계
	assert ac.search_command(None, near, 0.25) == (-ac.SEARCH_BACK, 0.0, ac.SEARCH_TURN)
	assert ac.search_command(far, far, 0.25) is None and ac.search_command(None, None, 0.25) is None


def test_simulated_alignment_one_marker():
	"""출발할 때 한 장만 보여도 (돌아 있어서) 안 보이는 쪽으로 돌아 두 장을 찾고 정렬을 끝낸다."""
	for start in [(0.0, 0.0, 25.0), (0.0, 0.0, -25.0), (-0.05, 0.03, 20.0)]:
		home_x = -(ac.SIM_DISTANCE + ac.SIM_CAMERA_FORWARD)
		views = ac.camera_view((home_x + start[0], start[1], math.radians(start[2])), math.radians(3.0))
		assert sum(ac.in_view([c]) for c in views) == 1, (start, '출발 때 한 장만 보여야 하는 시험')
		seconds, error = ac.simulate(start)
		assert seconds is not None and seconds < 15.0, (start, seconds)
		assert abs(error[0]) < 0.015 and abs(error[1]) < 0.01 and abs(error[2]) < 1.0, (start, error)


def test_simulated_alignment_lost_markers():
	"""출발할 때 두 장 다 화면 밖이면 정렬을 끝내지 못한다 (노드라면 멈춰서 기다린다)."""
	seconds, _ = ac.simulate((0.0, 0.0, 60.0))
	assert seconds is None


if __name__ == '__main__':
	tests = [f for name, f in sorted(globals().items()) if name.startswith('test_')]
	for test in tests:
		test()
		print('통과:', test.__name__)
	print(f'모든 시험 통과 ({len(tests)}개)')
