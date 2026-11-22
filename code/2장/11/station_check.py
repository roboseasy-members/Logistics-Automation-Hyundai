"""전방 카메라로 ArUco 마커를 보고 지금 로봇이 어느 스테이션 앞인지 알려 준다.

	HOME (적재장 · 단상, 마커 ID 0 · 1) 앞이면 1, RACK (배송지 · 렉, 마커 ID 2 · 3) 앞이면 0 을 마지막 줄에 출력한다.

사용 (PC, 로봇 bringup 에 use_camera:=true):
	python3 station_check.py              # 카메라 창을 띄우고 판정: 1 또는 0 출력 (판정 뒤 1초 결과를 보여 준다, 창에서 q = 그만)
	python3 station_check.py --no-show    # 창 없이 판정만 (ssh 처럼 화면이 없을 때)
	python3 station_check.py --timeout 10 # 최대 10초 본다 (기본 5초)

끝 코드: 판정했으면 0, 마커를 못 찾았거나 HOME · RACK 마커가 섞여 보이면 1 (Physical Labs 코드 블록은 0 = 성공).
로봇을 움직이지 않는다 (영상만 받는다). 바퀴 토크 · 자율주행 상태와 상관없다.
"""
import argparse
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage

CAMERA_TOPIC = '/lekiwi/sensor/front_camera/image_raw/compressed'
DICTIONARY = cv2.aruco.DICT_4X4_50  # 수업용 마커 (2장 10장과 같다)
STATION_IDS = {'HOME': {0, 1}, 'RACK': {2, 3}}  # 2장 10장 stations_aruco.yaml 의 ids
OUTPUT = {'HOME': 1, 'RACK': 0}
STREAK = 5  # 같은 스테이션을 이만큼 연달아 봐야 정한다 (한 장면의 잘못 본 것에 흔들리지 않게)
HOLD = 1.0  # [s] 창을 띄울 때 판정 뒤 결과를 보여 주는 시간 (바로 닫으면 창이 깜빡이고 만다)
# 영상은 최신 한 장만 받는다 (2장 aruco_align.py 와 같다)
IMAGE_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


def make_detector():
	"""회색 영상 → 마커 꼭짓점 · ID. OpenCV 4.7+ (ArucoDetector) 와 그 전 판을 둘 다 받는다."""
	dictionary = cv2.aruco.getPredefinedDictionary(DICTIONARY)
	if hasattr(cv2.aruco, 'ArucoDetector'):
		detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
		return lambda gray: detector.detectMarkers(gray)[:2]
	parameters = cv2.aruco.DetectorParameters_create()
	return lambda gray: cv2.aruco.detectMarkers(gray, dictionary, parameters=parameters)[:2]


def station_of(ids):
	"""보이는 마커 ID 들 → 'HOME' · 'RACK' · None (아무것도 안 보이거나 두 스테이션 마커가 섞여 보임)."""
	seen = set(ids)
	found = [name for name, station_ids in STATION_IDS.items() if seen & station_ids]
	return found[0] if len(found) == 1 else None


class StationCheck(Node):
	def __init__(self, show):
		super().__init__('station_check')
		self.show = show
		self.detect = make_detector()
		self.last, self.streak, self.result = None, 0, None
		self.frames = 0
		self.create_subscription(CompressedImage, CAMERA_TOPIC, self.on_image, IMAGE_QOS)

	def on_image(self, msg):
		image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
		if image is None:
			return
		self.frames += 1
		corners, ids = self.detect(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))
		ids = [] if ids is None else [int(i) for i in ids.flatten()]
		station = station_of(ids)
		self.streak = self.streak + 1 if station is not None and station == self.last else (1 if station else 0)
		self.last = station
		if self.streak >= STREAK and self.result is None:
			self.result = station
			self.get_logger().info(f'{station} 앞이다 (보이는 ID {sorted(ids)})')
		if self.show:
			if ids:
				cv2.aruco.drawDetectedMarkers(image, corners, np.array(ids).reshape(-1, 1))
			cv2.putText(image, f'{station or "-"}  ids={sorted(ids)}', (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
			if self.result is not None:
				cv2.putText(image, f'result: {self.result} -> {OUTPUT[self.result]}', (10, 65), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
							(0, 255, 0), 2)
			cv2.imshow('station_check', image)
			if cv2.waitKey(1) & 0xFF in (ord('q'), 27):
				raise KeyboardInterrupt


def main():
	parser = argparse.ArgumentParser(description='HOME 앞이면 1, RACK 앞이면 0 을 출력한다')
	parser.add_argument('--timeout', type=float, default=5.0, help='최대 볼 시간 [s] (기본 5)')
	parser.add_argument('--no-show', action='store_true', help='카메라 창을 띄우지 않는다')
	parser.add_argument('--show', action='store_true', help='(예전 옵션 — 지금은 늘 띄운다)')
	args = parser.parse_args()
	# 화면이 없는 곳(ssh)에서 창을 열면 OpenCV 가 죽는다 — 그때는 저절로 창 없이
	show = not args.no_show and bool(os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY'))

	rclpy.init()
	node = StationCheck(show)
	deadline = time.monotonic() + args.timeout
	try:
		while rclpy.ok() and node.result is None and time.monotonic() < deadline:
			rclpy.spin_once(node, timeout_sec=0.1)
		hold_end = time.monotonic() + HOLD
		while show and node.result is not None and rclpy.ok() and time.monotonic() < hold_end:
			rclpy.spin_once(node, timeout_sec=0.05)
	except KeyboardInterrupt:
		pass
	result, frames = node.result, node.frames
	node.destroy_node()
	rclpy.try_shutdown()
	if show:
		cv2.destroyAllWindows()

	if result is None:
		why = (f'{CAMERA_TOPIC} 영상이 안 온다 — bringup 에 use_camera:=true 인지, ROS_DOMAIN_ID 가 맞는지 본다'
			   if frames == 0 else f'{args.timeout:g}초 동안 HOME(ID 0 · 1) · RACK(ID 2 · 3) 마커를 정하지 못했다')
		print(f'[ERROR] {why}', file=sys.stderr, flush=True)
		sys.exit(1)
	print(OUTPUT[result], flush=True)


if __name__ == '__main__':
	main()
