"""05장 실습: 지도(OccupancyGrid)의 크기와 빈 칸 · 벽 · 모르는 칸 수를 출력한다.

python3 map_info.py                    살아 있는 /map 을 받을 때마다 출력 (Cartographer는 1초마다, Nav2 map_server는 켤 때 한 번)
python3 map_info.py --file 지도.yaml   로봇 없이 저장한 지도 파일(YAML + PGM)을 읽어 한 번 출력
python3 map_info.py --self-test        계산 · 파일 읽기 자체 시험
"""
import argparse
import os
import sys
import tempfile

import rclpy
import yaml
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

# /map 은 "늦게 들어온 구독자에게도 마지막 지도를 주는" QoS로 나온다. 받는 쪽도 같게 맞춘다.
# (Nav2 map_server는 지도를 한 번만 보내서, 이렇게 받지 않으면 07장에서 아무것도 못 받는다)
MAP_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)

FREE_MAX = 25  # 0~25: 빈 칸 (지도를 저장할 때 흰색이 되는 기준과 같다)
OCCUPIED_MIN = 65  # 65~100: 벽 · 장애물 (저장할 때 검은색이 되는 기준). 26~64: 애매한 칸, -1: 모르는 칸


def count_cells(data, width, resolution, origin_x, origin_y):
	"""칸 값 목록을 빈 칸 · 벽 · 모르는 칸 · 애매한 칸으로 세고, 빈 칸의 좌표 목록을 만든다."""
	free = occupied = unknown = 0
	xs, ys = [], []  # 빈 칸 가운데의 map 좌표 [m]
	for i, v in enumerate(data):  # data는 왼쪽 아래(원점) 칸부터 오른쪽으로, 한 줄(width칸)씩 위로
		if v < 0:
			unknown += 1
		elif v >= OCCUPIED_MIN:
			occupied += 1
		elif v <= FREE_MAX:
			free += 1
			xs.append(origin_x + (i % width + 0.5) * resolution)  # 칸 번호 → 몇 번째 열 → x [m]
			ys.append(origin_y + (i // width + 0.5) * resolution)  # 칸 번호 → 몇 번째 줄 → y [m]
	ambiguous = len(data) - free - occupied - unknown
	return free, occupied, unknown, ambiguous, xs, ys


def describe(data, width, height, resolution, origin_x, origin_y):
	"""지도 정보를 사람이 읽을 글(최대 세 줄)로 만든다."""
	free, occupied, unknown, ambiguous, xs, ys = count_cells(data, width, resolution, origin_x, origin_y)
	lines = [
		f'지도 {width} x {height} 칸 = {width * resolution:.2f} m x {height * resolution:.2f} m '
		f'(칸 {resolution:.3f} m), 원점 ({origin_x:.3f}, {origin_y:.3f})',
		f'  빈 칸 {free} ({free * resolution * resolution:.2f} m²) / 벽 {occupied} / '
		f'모르는 칸 {unknown} / 애매한 칸 {ambiguous}',
	]
	if xs:
		lines.append(
			f'  빈 칸 범위: x {min(xs):.2f} ~ {max(xs):.2f} m, y {min(ys):.2f} ~ {max(ys):.2f} m '
			f'(폭 {max(xs) - min(xs) + resolution:.2f} m x {max(ys) - min(ys) + resolution:.2f} m)')
	return lines


def load_map_file(yaml_path):
	"""저장한 지도(YAML + PGM)를 /map 과 같은 칸 값(-1, 0, 100) 목록으로 읽는다. 규칙은 Nav2 map_server와 같다."""
	with open(yaml_path) as f:
		meta = yaml.safe_load(f)
	if meta.get('mode', 'trinary') != 'trinary':
		sys.exit('mode: trinary 지도만 읽는다 (save_map.sh가 저장하는 형식)')
	pgm_path = os.path.join(os.path.dirname(yaml_path), meta['image'])  # image는 YAML과 같은 폴더 기준
	with open(pgm_path, 'rb') as f:
		magic = f.readline().strip()  # 머리 세 줄: P5 / 가로 세로 / 255 (head -n 3 으로 보는 그 세 줄)
		width, height = map(int, f.readline().split())
		max_value = int(f.readline())
		pixels = f.read()  # 나머지: 한 칸에 1바이트(0~255), 그림의 맨 윗줄부터
	if magic != b'P5' or max_value != 255 or len(pixels) < width * height:
		sys.exit(f'{pgm_path}: map_saver가 저장한 8비트 PGM(P5)이 아니거나 파일이 잘렸다')

	data = []
	for row in reversed(range(height)):  # 그림 첫 줄 = 지도 맨 위. /map 은 맨 아래(원점) 줄부터라 뒤집는다
		for p in pixels[row * width:(row + 1) * width]:
			occ = p / 255 if meta['negate'] else (255 - p) / 255  # 검을수록 1에 가깝다 = 벽일 가능성
			if occ >= meta['occupied_thresh']:
				data.append(100)
			elif occ <= meta['free_thresh']:
				data.append(0)
			else:
				data.append(-1)
	return data, width, height, meta['resolution'], meta['origin'][0], meta['origin'][1]


class MapInfo(Node):
	def __init__(self):
		super().__init__('map_info')
		self.create_subscription(OccupancyGrid, 'map', self.on_map, MAP_QOS)  # 01장의 10 자리에 QoS 묶음
		self.waiting = self.create_timer(3.0, self.on_waiting)

	def on_waiting(self):
		self.get_logger().info('/map 을 기다리는 중... (Cartographer가 켜져 있나? ROS_DOMAIN_ID가 같은가?)')

	def on_map(self, msg):
		self.waiting.cancel()  # 지도를 받았으니 기다림 안내는 그만
		info = msg.info
		lines = describe(msg.data, info.width, info.height, info.resolution,
						 info.origin.position.x, info.origin.position.y)
		for line in lines:
			self.get_logger().info(line)


def self_test():
	"""작은 지도로 세기 · 좌표 · 파일 읽기(위아래 뒤집기 포함)를 확인한다."""
	# 4 x 3 칸, 아래 줄(원점 쪽)부터: 빈 칸 3 (0, 10, 25) · 애매 2 (26, 64) · 벽 2 (65, 100) · 모름 5
	data = [0, 10, 25, -1,
			26, 64, 65, 100,
			-1, -1, -1, -1]
	free, occupied, unknown, ambiguous, xs, ys = count_cells(data, 4, 0.05, -0.1, -0.05)
	assert (free, occupied, unknown, ambiguous) == (3, 2, 5, 2)
	assert abs(min(xs) + 0.075) < 1e-9 and abs(max(xs) - 0.025) < 1e-9  # 0번 ~ 2번 열의 가운데
	assert all(abs(y + 0.025) < 1e-9 for y in ys)  # 모두 0번 줄의 가운데

	# 3 x 2 칸 PGM: 윗줄 [흰 254, 검 0, 회 205], 아랫줄 [회 205, 흰 254, 흰 254]
	with tempfile.TemporaryDirectory() as folder:
		with open(os.path.join(folder, 't.pgm'), 'wb') as f:
			f.write(b'P5\n3 2\n255\n' + bytes([254, 0, 205, 205, 254, 254]))
		with open(os.path.join(folder, 't.yaml'), 'w') as f:
			f.write('image: t.pgm\nmode: trinary\nresolution: 0.050\norigin: [-1.0, -2.0, 0]\n'
					'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
		data, width, height, res, ox, oy = load_map_file(os.path.join(folder, 't.yaml'))
	assert data == [-1, 0, 0, 0, 100, -1], data  # 아랫줄이 먼저 온다. 205는 모름(-1)
	assert (width, height, res, ox, oy) == (3, 2, 0.05, -1.0, -2.0)
	print('자체 시험 통과')


def main():
	parser = argparse.ArgumentParser(description='지도의 크기와 빈 칸 · 벽 · 모르는 칸 수를 출력한다.')
	parser.add_argument('--file', help='저장한 지도의 YAML 파일. 주면 로봇 없이 이 파일을 읽는다')
	parser.add_argument('--self-test', action='store_true', help='계산 · 파일 읽기 자체 시험')
	args = parser.parse_args()

	if args.self_test:
		self_test()
		return
	if args.file:
		data, width, height, res, ox, oy = load_map_file(os.path.expanduser(args.file))
		for line in describe(data, width, height, res, ox, oy):
			print(line)
		return

	rclpy.init()
	node = MapInfo()
	try:
		rclpy.spin(node)
	except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C · 종료 신호로 끌 때
		pass
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
