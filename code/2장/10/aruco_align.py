"""10장 실습: 전방 카메라로 ArUco 마커 두 장을 보고, 가르친 자리에 로봇을 다시 세운다 (계산은 aruco_core.py).

사용 (PC, 로봇 bringup 에 use_camera:=true):
	python3 aruco_align.py HOME            # 보기만 (움직이지 않는다): 보이는 ID · 스테이션 자세 · 목표까지 남은 오차
	python3 aruco_align.py HOME --teach    # 창을 보며 로봇을 손으로 정중앙에 놓고(토크는 끈 채) 창에서 SPACE → 그 자리를 목표로 저장
	python3 aruco_align.py HOME --go       # 가르친 자리로 정렬 — 토크를 먼저 켠다 (02장 4-3절)

스테이션 이름 · 마커 ID · 목표는 stations_aruco.yaml, 카메라 캘리브레이션은 front_camera.yaml (둘 다 이 폴더).
Nav2 와 같이 쓰지 않는다: Nav2 의 motor guard 는 Nav2 가 아닌 /cmd_vel 발행자를 보면 토크를 끈다.

카메라 창: 잡은 마커(초록 테두리 · ID), 지금 스테이션 가운데(노란 점 · 선), 가르친 목표 자리(분홍 +)를 그린다.
창에서 q 또는 ESC = Ctrl+C 와 같다. 창 없이: --no-show (ssh 로 접속한 터미널처럼 화면이 없을 때)
"""
import argparse
from collections import deque
import math
import os
from pathlib import Path
import sys
import time

import cv2
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool

import aruco_core as ac

STATIONS_FILE = Path(__file__).with_name('stations_aruco.yaml')
CALIB_FILE = Path(__file__).with_name('front_camera.yaml')
HEADER = ('# 10장 정렬 목표: ids = [왼쪽, 오른쪽] 마커 ID. '
		  'x · z [m] · yaw_deg [도] = --teach 로 잰 목표 (카메라에서 본 두 마커 가운데 · 방향)\n')
CAMERA_TOPIC = '/lekiwi/sensor/front_camera/image_raw/compressed'
TEACH_FRAMES = 30  # --teach 에서 평균할 영상 수 (1초쯤)
LOST_TIMEOUT = 0.3  # [s] 두 마커를 이만큼 함께 못 보면 0 을 보내 멈춘다
GO_TIMEOUT = 30.0  # [s] 정렬 최대 시간
SEARCH_TIMEOUT = 6.0  # [s] 한 장만 보여 찾아 도는 최대 시간 (0.2 rad/s 로 약 70°)
SEARCH_HOLD = 1.0  # [s] 찾아 도는 중에 두 장 다 잠깐 놓쳐도 (돌 때 영상이 번져 못 잡음) 이만큼은 같은 쪽으로 계속 돈다
RATE = 20  # [Hz] 명령을 보내는 빠르기. 로봇은 /cmd_vel 이 0.3초 끊기면 멈춘다
# 베이스 컨트롤러와 같은 QoS: 늦게 켜도 마지막 값(토크 상태)을 받는다 (8절 aruco_mission.py 와 같다)
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
# 영상은 최신 한 장만 받는다: 밀린 영상을 처리하면 지난 자세를 보고 움직인다
IMAGE_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
# 카메라 창 색 (BGR)
YELLOW, MAGENTA, WHITE, BLACK = (0, 255, 255), (255, 0, 255), (255, 255, 255), (0, 0, 0)


class AlignError(Exception):
	"""정렬할 수 없거나 그만둬야 할 때. 메시지를 찍고 0 을 보낸 뒤 끝난다."""


def target_of(station):
	"""stations_aruco.yaml 한 줄 → 목표 자세 (x, z, yaw [rad]). 아직 --teach 를 안 했으면 None."""
	if not all(key in station for key in ('x', 'z', 'yaw_deg')):
		return None
	return station['x'], station['z'], math.radians(station['yaw_deg'])


class ArucoAlign(Node):
	def __init__(self, name, station, calib, show=True, node_name='aruco_align', cmd_topic='cmd_vel'):
		super().__init__(node_name)  # 8절 미션(aruco_mission.py)은 이 클래스를 이어 받아 다른 이름으로 쓴다
		self.cmd_topic = cmd_topic  # 8절 미션은 Nav2 가 켜져 있어 cmd_vel_nav 로 보낸다 (→ smoother → 충돌 감시 → /cmd_vel)
		self.name = name
		self.left_id, self.right_id = station['ids']
		self.target = target_of(station)
		self.k, self.dist, self.calib_size = ac.load_camera_info(calib)
		self.detect = ac.make_detector()
		self.recent = deque(maxlen=ac.AVERAGE_FRAMES)
		self.raw = None  # 마지막 영상의 스테이션 자세 (평균 전)
		self.pose = None  # 최근 몇 장의 평균
		self.pose_time = 0.0  # 두 마커를 마지막으로 함께 본 때 (time.monotonic)
		self.frames = 0  # 두 마커를 함께 본 영상 수 — 새 영상이 왔는지 보는 데 쓴다
		self.seen = []  # 마지막 영상에서 보인 ID
		self.pair = (None, None)  # 마지막 영상의 (왼쪽, 오른쪽) 마커 중심 — 한 장만 보일 때 찾아 도는 데 쓴다
		self.doubled = []  # 마지막 영상에서 두 장 넘게 보인 ID (어느 것인지 몰라 안 쓴다)
		self.image_time = None  # 마지막 영상이 온 때
		self.motor_ready = None
		self.cmd_pub = None  # --go 에서만 만든다 (보기 · 가르치기는 로봇을 움직일 수 없다)
		self.command = None  # --go 에서 마지막으로 보낸 속도 (창에 쓴다)
		self.view = None  # 창에 그릴 마지막 영상 (컬러, corners, ids, centers)
		self.window = None
		self.hint = None  # 창 맨 아래에 쓸 안내 (--teach)
		if show and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
			self.get_logger().warning('화면이 없어 카메라 창 없이 한다 (ssh 터미널이면 PC 터미널에서 켠다)')
		elif show:
			self.window = f'aruco_align {name} (q = quit)'
			cv2.namedWindow(self.window, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
			cv2.resizeWindow(self.window, 960, 720)  # 640x480 의 1.5배. 드래그로 바꿀 수 있다
		self.create_subscription(CompressedImage, CAMERA_TOPIC, self.on_image, IMAGE_QOS)
		self.create_subscription(Bool, '/lekiwi/motor/ready', self.on_ready, LATCHED)

	def on_ready(self, msg):
		self.motor_ready = msg.data

	def on_image(self, msg):
		"""영상 한 장 → 보인 ID, 두 마커가 다 보이면 스테이션 자세 (최근 몇 장 평균)."""
		image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR if self.window else cv2.IMREAD_GRAYSCALE)
		if image is None:
			self.get_logger().warning('영상을 풀지 못했다 (JPEG 가 아니다)', throttle_duration_sec=5.0)
			return
		if (image.shape[1], image.shape[0]) != self.calib_size:
			raise AlignError(f'영상 {image.shape[1]}x{image.shape[0]} 와 캘리브레이션 {self.calib_size[0]}x{self.calib_size[1]} '
							 '크기가 다르다 — 이 로봇 전방 카메라의 front_camera.yaml 인지 확인')
		self.image_time = time.monotonic()
		gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if self.window else image
		corners, ids = self.detect(gray)
		centers = ac.centers_from_corners(corners, ids, self.k, self.dist)
		if self.window:
			self.view = (image, corners, ids, centers)
		self.seen = sorted(centers)
		self.doubled = [marker_id for marker_id in self.seen if centers[marker_id] is None]
		left, right = centers.get(self.left_id), centers.get(self.right_id)
		self.pair = (left, right)
		if left is None or right is None:
			self.recent.clear()  # 놓쳤다 → 다시 보이면 평균을 새로 시작한다
			return
		if right[0] <= left[0]:
			raise AlignError(f'ID {self.right_id}(오른쪽)이 ID {self.left_id}(왼쪽)보다 왼쪽에 보인다 — 마커를 바꿔 붙였거나, '
							 'stations_aruco.yaml 의 ids 순서가 반대거나, 영상이 뒤집혀 있다')
		self.raw = ac.station_pose(left, right)
		self.recent.append(self.raw)
		self.pose = ac.mean_pose(self.recent)
		self.pose_time = self.image_time
		self.frames += 1

	def has_pose(self):
		"""두 마커를 방금(LOST_TIMEOUT 안에) 함께 봤나."""
		return self.pose is not None and time.monotonic() - self.pose_time <= LOST_TIMEOUT

	def search(self):
		"""방금 영상에서 두 마커 중 한 장만 보였으면 찾아 도는 속도 (aruco_core.search_command), 아니면 None."""
		if self.image_time is None or time.monotonic() - self.image_time > LOST_TIMEOUT:
			return None
		return ac.search_command(*self.pair, None if self.target is None else self.target[1])

	def status(self):
		"""지금 보이는 것을 한 줄로."""
		if self.image_time is None:
			return '영상이 안 온다 — 로봇 bringup 에 use_camera:=true 를 줬는지, ROS_DOMAIN_ID 가 같은지'
		age = time.monotonic() - self.image_time
		if age > LOST_TIMEOUT:
			return f'영상이 {age:.1f}초째 안 온다 — 와이파이 · 카메라 (마커가 가려진 게 아니다)'
		if not self.has_pose():
			text = f'보이는 ID {self.seen} — ID {self.left_id} · {self.right_id} 두 장이 함께 보여야 한다'
			if self.doubled:
				text += f' (ID {self.doubled} 가 두 장 넘게 보인다 — 예비 마커 · 다른 스테이션을 화면에서 치운다)'
			return text
		text = f'보이는 ID {self.seen} · {ac.format_pose(self.pose)}'
		if self.target is None:
			return text + ' · 목표 없음 (--teach 전)'
		return text + f' · 남은 오차 {ac.format_motion(ac.remaining_motion(self.pose, self.target))}'

	def spin(self, seconds):
		"""콜백(영상 · 토크 상태)을 한 번 돌리고, 창이 있으면 새 영상을 그린다. 창에서 누른 키를 돌려준다 (없으면 None).

		창에서 q · ESC 면 Ctrl+C 와 같다."""
		rclpy.spin_once(self, timeout_sec=seconds)
		if not self.window:
			return None
		if self.view is not None:
			cv2.imshow(self.window, self.draw(*self.view))
			self.view = None
		key = cv2.waitKey(1) & 0xFF
		if key in (27, ord('q'), ord('Q')):  # 27 = ESC
			raise KeyboardInterrupt
		return key

	def project(self, point):
		"""카메라 기준 3D 점 [m] → 영상의 픽셀 (u, v)."""
		pixels, _ = cv2.projectPoints(np.array([point], float), np.zeros(3), np.zeros(3), self.k, self.dist)
		return tuple(int(round(value)) for value in pixels.ravel())

	def draw(self, image, corners, ids, centers):
		"""카메라 영상 위에 잡은 마커 · 지금 가운데 · 목표 자리 · 숫자를 그린다 (글자는 영어: OpenCV 는 한글을 못 쓴다)."""
		if ids is not None and len(ids):
			cv2.aruco.drawDetectedMarkers(image, corners)  # 초록 테두리
			for marker_corners, marker_id in zip(corners, ids.ravel()):  # ID 는 크게, 마커 위에
				x, y = marker_corners.reshape(4, 2).min(axis=0)
				origin = (int(x), max(int(y) - 8, 15))
				cv2.putText(image, f'ID {marker_id}', origin, cv2.FONT_HERSHEY_SIMPLEX, 0.7, BLACK, 4, cv2.LINE_AA)
				cv2.putText(image, f'ID {marker_id}', origin, cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2, cv2.LINE_AA)
		left, right = centers.get(self.left_id), centers.get(self.right_id)
		if left is not None and right is not None:
			if self.target is not None:  # 가르친 자리에 서면 노란 점이 이 + 에 온다
				target_x, target_z, _ = self.target
				cv2.drawMarker(image, self.project((target_x, (left[1] + right[1]) / 2, target_z)), MAGENTA,
							   cv2.MARKER_CROSS, 28, 2)
			left_px, right_px = self.project(left), self.project(right)
			cv2.line(image, left_px, right_px, YELLOW, 2)
			cv2.circle(image, self.project((left + right) / 2), 6, YELLOW, -1)
		lines = [f'{self.name}  IDs {self.seen}']
		if self.has_pose():
			x, z, yaw = self.pose
			lines.append(f'center x {x * 100:+.1f} cm  z {z * 100:.1f} cm  yaw {math.degrees(yaw):+.1f} deg')
			if self.target is None:
				lines.append('no target yet (--teach)')
			else:
				forward, left_m, turn = ac.remaining_motion(self.pose, self.target)
				lines.append(f'to go: fwd {forward * 100:+.1f} cm  left {left_m * 100:+.1f} cm  ccw {math.degrees(turn):+.1f} deg')
		else:
			lines.append(f'need ID {self.left_id} and {self.right_id} together')
		if self.command is not None:
			lines.append('cmd vx {:+.3f} vy {:+.3f} wz {:+.3f}'.format(*self.command))
		for row, text in enumerate(lines):
			origin = (10, 25 + 24 * row)
			cv2.putText(image, text, origin, cv2.FONT_HERSHEY_SIMPLEX, 0.6, BLACK, 4, cv2.LINE_AA)  # 테두리
			cv2.putText(image, text, origin, cv2.FONT_HERSHEY_SIMPLEX, 0.6, WHITE, 1, cv2.LINE_AA)
		if self.hint:  # 맨 아래에 크게 (가르치기 안내)
			origin = (10, image.shape[0] - 15)
			cv2.putText(image, self.hint, origin, cv2.FONT_HERSHEY_SIMPLEX, 0.7, BLACK, 5, cv2.LINE_AA)
			cv2.putText(image, self.hint, origin, cv2.FONT_HERSHEY_SIMPLEX, 0.7, YELLOW, 2, cv2.LINE_AA)
		return image

	def wait_until(self, condition, seconds):
		"""condition() 이 참이 될 때까지 최대 seconds 동안 콜백을 돌린다. 마지막 condition() 값을 돌려준다."""
		end = time.monotonic() + seconds
		while not condition() and time.monotonic() < end:
			self.spin(0.1)
		return condition()

	# ── 보기 ─────────────────────────────────────────────
	def watch(self):
		"""0.5초마다 보이는 것을 찍는다. 움직이지 않는다. Ctrl+C 까지."""
		self.get_logger().info(f'{self.name}: ID {self.left_id}(왼쪽) · {self.right_id}(오른쪽)을 찾는다. '
							   '보기만 한다 (움직이지 않음). Ctrl+C=끝')
		next_print = time.monotonic() + 1.0  # 첫 영상을 받을 틈
		while True:
			self.spin(0.1)
			if time.monotonic() >= next_print:
				self.get_logger().info(self.status())
				next_print = time.monotonic() + 0.5

	# ── 가르치기 ─────────────────────────────────────────
	def wait_for_space(self):
		"""창을 보며 로봇을 손으로 놓게 하고, 창에서 SPACE 를 누를 때까지 기다린다 (두 마커가 함께 보일 때만 받는다)."""
		self.get_logger().info(f'{self.name}: 창을 보며 로봇을 목표 자리에 손으로 놓는다. 다 놓았으면 손을 떼고, '
							   '창을 한 번 누른 뒤 SPACE = 이 자리를 목표로 잰다 (q = 저장 없이 끝)')
		self.hint = 'SPACE = teach here    q = quit'
		next_print = time.monotonic() + 1.0
		while True:
			if self.spin(0.1) == ord(' '):
				if self.has_pose():
					return
				self.get_logger().warning(f'지금은 잴 수 없다 — {self.status()}')
			if time.monotonic() >= next_print:
				self.get_logger().info(self.status())
				next_print = time.monotonic() + 1.0

	def teach(self, stations):
		"""(창이 있으면 SPACE 를 기다렸다가) 지금 자리에서 본 스테이션 자세를 TEACH_FRAMES 장 평균해 목표로 저장한다."""
		if self.window:
			self.wait_for_space()
			self.hint = 'measuring... keep still'
		self.get_logger().info(f'{self.name}: 지금 자리를 목표로 잰다 ({TEACH_FRAMES}장). 로봇 · 마커를 건드리지 않는다')
		poses = []
		last = self.frames
		end = time.monotonic() + 10.0
		while len(poses) < TEACH_FRAMES:
			self.spin(0.1)
			if self.frames != last:  # 두 마커를 함께 본 새 영상
				last = self.frames
				poses.append(self.raw)
			if time.monotonic() > end:
				raise AlignError(f'10초 동안 두 마커를 함께 {len(poses)}번만 봤다 — {self.status()}')
		x, z, yaw = ac.mean_pose(poses)
		spread = np.std(poses, axis=0)
		stations[self.name].update(x=round(x, 4), z=round(z, 4), yaw_deg=round(math.degrees(yaw), 2))
		STATIONS_FILE.write_text(
			HEADER + yaml.safe_dump(stations, allow_unicode=True, sort_keys=False, default_flow_style=None))
		self.get_logger().info(
			f'{self.name} 목표 저장: {ac.format_pose((x, z, yaw))} ({TEACH_FRAMES}장 평균, 흔들림 x {spread[0] * 1000:.1f} mm · '
			f'z {spread[1] * 1000:.1f} mm · 방향 {math.degrees(spread[2]):.2f}°)')
		if spread[1] > 0.003 or math.degrees(spread[2]) > 1.0:
			self.get_logger().warning('흔들림이 크다 — 마커가 멀거나 비스듬하거나 어둡다. 자리를 다시 잡고 한 번 더 --teach')
		if self.window:  # 저장한 목표(분홍 +)를 바로 보여 준다. 노란 점이 + 위에 있으면 잘 잰 것이다
			self.target = (x, z, yaw)
			self.hint = 'saved. q = quit'
			self.get_logger().info('창에 분홍 + (저장한 목표)가 생겼다. 확인했으면 창에서 q')
			try:
				while True:
					self.spin(0.1)
			except KeyboardInterrupt:
				return

	# ── 정렬 ─────────────────────────────────────────────
	def send(self, command):
		msg = Twist()
		msg.linear.x, msg.linear.y, msg.angular.z = command
		self.cmd_pub.publish(msg)

	def check_other_publishers(self):
		"""나 말고 /cmd_vel 을 보내는 노드가 있으면 멈춘다. 둘이 같이 보내면 명령이 섞인다. Nav2 라면 motor guard 가 토크를 끈다.

		이름이 아니라 개수로 센다: 다른 사람이 같은 aruco_align 을 켜도 잡는다.
		cmd_vel_nav 로 보낼 때(8절)는 Nav2 노드들도 늘 발행자라 세지 않는다 — /cmd_vel 은 Nav2 모터 감독 도구가 본다."""
		if self.cmd_topic != 'cmd_vel':
			return
		publishers = self.get_publishers_info_by_topic('/cmd_vel')
		if len(publishers) > (1 if self.cmd_pub is not None else 0):
			names = sorted({info.node_name for info in publishers})
			raise AlignError(f'/cmd_vel 을 보내는 다른 노드가 있다 (발행자 {names}) — 키보드 조작 · Nav2 를 끄고 다시 '
							 '(누구인지는 ros2 topic info -v /cmd_vel)')

	def stop(self):
		"""0 을 보낸다 (--go 일 때만). 로봇은 /cmd_vel 이 0.3초 끊겨도 서지만, 바로 서게 한다."""
		if self.cmd_pub is not None:
			for _ in range(3):
				self.send((0.0, 0.0, 0.0))
				time.sleep(0.02)

	def go(self):
		"""출발 전 확인 → 영상이 올 때마다 남은 오차로 속도를 정해 보낸다 → 허용치 안에 머물면 끝."""
		if self.target is None:
			raise AlignError(f'{self.name} 목표가 없다 — 먼저 python3 aruco_align.py {self.name} --teach')
		if not self.wait_until(lambda: self.motor_ready is not None, 3.0):
			raise AlignError('/lekiwi/motor/ready 가 안 온다 — 로봇 bringup 이 켜져 있는지, ROS_DOMAIN_ID 가 같은지')
		if not self.motor_ready:
			raise AlignError('바퀴 토크가 꺼져 있다 — ros2 service call /lekiwi/motor/power std_srvs/srv/SetBool '
							 '"{data: true}" (02장 4-3절)')
		self.check_other_publishers()
		if self.cmd_pub is None:  # 8절 미션처럼 go() 를 여러 번 불러도 발행자는 하나만
			self.cmd_pub = self.create_publisher(Twist, self.cmd_topic, 10)
		if not self.wait_until(lambda: self.cmd_pub.get_subscription_count() > 0, 5.0):
			raise AlignError(f'{self.cmd_topic} 을 받는 노드가 없다 — 로봇 bringup(cmd_vel_nav 면 Nav2) 확인')
		if not self.wait_until(lambda: self.has_pose() or self.search() is not None, 3.0):
			raise AlignError(f'출발할 수 없다: {self.status()}')  # 두 장 다 안 보인다

		self.get_logger().info(f'{self.name} 정렬 시작 (최대 {GO_TIMEOUT:.0f}초). 멈추기: Ctrl+C')
		start = time.monotonic()
		next_log = next_check = start
		last = self.frames
		aligned = 0  # 허용치 안에 연속으로 든 영상 수
		is_lost = False
		search_start = None  # 한 장만 보여 찾아 돌기 시작한 때
		last_search = (None, 0.0)  # 마지막으로 보낸 찾기 명령과 그때
		while True:
			self.spin(1.0 / RATE)  # 영상이 오면 바로, 안 와도 1/RATE 초마다 돈다
			now = time.monotonic()
			if self.motor_ready is False:
				raise AlignError('토크가 꺼졌다 — 모터 안전장치가 껐거나 누가 껐다')
			if now - start > GO_TIMEOUT:
				raise AlignError(f'{GO_TIMEOUT:.0f}초 안에 맞추지 못했다 — {self.status()}')
			if now >= next_check:  # 정렬 중에 켜진 키보드 조작 · Nav2 도 잡는다 (Nav2 motor guard 와 같은 0.5초마다)
				self.check_other_publishers()
				next_check = now + 0.5
			if not self.has_pose():
				aligned = 0
				command = self.search()
				if command is None and search_start is not None and now - last_search[1] < SEARCH_HOLD:
					command = last_search[0]  # 돌다가 잠깐 둘 다 놓쳤다 → 멈추지 말고 같은 쪽으로 조금 더 돈다
				elif command is not None:
					last_search = (command, now)
				if command is not None:  # 한 장만 보인다 → 안 보이는 쪽으로 돌며 찾는다
					if search_start is None:
						search_start = now
						side = '반시계' if command[2] > 0 else '시계'
						self.get_logger().warning(f'한 장만 보인다 — {side} 방향으로 돌며 다른 한 장을 찾는다 ({self.status()})')
					if now - search_start > SEARCH_TIMEOUT:
						raise AlignError(f'{SEARCH_TIMEOUT:.0f}초 돌아도 두 장이 함께 안 보인다 — 로봇을 스테이션 앞에 다시 놓는다 ({self.status()})')
					self.send(command)
					self.command = command
					continue
				search_start = None
				self.send((0.0, 0.0, 0.0))  # 두 장 다 놓쳤다 → 그 자리에 서서 기다린다
				if not is_lost:
					self.get_logger().warning(f'마커를 놓쳤다 — 멈추고 다시 보일 때까지 기다린다 ({self.status()})')
					is_lost = True
				continue
			is_lost = False
			search_start = None
			motion = ac.remaining_motion(self.pose, self.target)
			command = ac.velocity_command(motion)
			self.send(command)
			self.command = command
			if self.frames != last:  # 허용치 안인지는 새 영상마다 한 번 센다
				last = self.frames
				aligned = aligned + 1 if ac.is_aligned(motion) else 0
				if aligned >= ac.ALIGNED_FRAMES:
					self.send((0.0, 0.0, 0.0))
					self.get_logger().info(f'정렬 끝 ({now - start:.1f} s). 남은 오차 {ac.format_motion(motion)}')
					return
			if now >= next_log:
				self.get_logger().info(f'오차 {ac.format_motion(motion)} → vx {command[0]:+.3f} vy {command[1]:+.3f} '
									   f'wz {command[2]:+.3f}')
				next_log = now + 0.5


def main():
	parser = argparse.ArgumentParser(description='10장: ArUco 마커 두 장을 보고 가르친 자리에 다시 서기')
	parser.add_argument('station', help='stations_aruco.yaml 의 이름 (HOME, RACK)')
	mode = parser.add_mutually_exclusive_group()
	mode.add_argument('--teach', action='store_true', help='지금 자리를 목표로 저장한다')
	mode.add_argument('--go', action='store_true', help='목표 자리로 정렬한다 (로봇이 움직인다)')
	parser.add_argument('--calib', default=str(CALIB_FILE), help=f'카메라 캘리브레이션 파일 (기본: {CALIB_FILE.name})')
	parser.add_argument('--no-show', action='store_true', help='카메라 창을 띄우지 않는다')
	args = parser.parse_args()

	stations = yaml.safe_load(STATIONS_FILE.read_text())
	station = stations.get(args.station)
	if not isinstance(station, dict) or len(station.get('ids', [])) != 2:
		sys.exit(f'stations_aruco.yaml 에 {args.station} 이(가) 없거나 ids: [왼쪽, 오른쪽] 이 없다. 있는 이름: {", ".join(stations)}')
	if not Path(args.calib).is_file():
		sys.exit(f'캘리브레이션 파일이 없다: {args.calib} — 10장 2-2절: 이 폴더에 front_camera.yaml 이 있어야 한다 (강사에게 받는다)')

	# Ctrl+C 를 rclpy 가 아니라 파이썬이 받게 한다 (KeyboardInterrupt) → finally 에서 0 을 보낼 수 있다.
	# rclpy 가 받으면 연결부터 끊겨 0 을 못 보낸다 (그래도 로봇은 /cmd_vel 이 0.3초 끊기면 선다)
	rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
	node = ArucoAlign(args.station, station, args.calib, show=not args.no_show)
	is_ok = False
	try:
		if args.teach:
			node.teach(stations)
		elif args.go:
			node.go()
		else:
			node.watch()
		is_ok = True
	except KeyboardInterrupt:
		node.get_logger().info('Ctrl+C (또는 창에서 q) — 멈추고 끝낸다')
		is_ok = not (args.teach or args.go)  # 보기는 Ctrl+C 로 끝내는 게 정상
	except AlignError as error:
		node.get_logger().error(str(error))
	finally:
		node.stop()
		cv2.destroyAllWindows()
		node.destroy_node()
		rclpy.try_shutdown()
	sys.exit(0 if is_ok else 1)


if __name__ == '__main__':
	main()
