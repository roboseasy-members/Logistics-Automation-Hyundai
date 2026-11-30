"""08장 실습 B: 로봇이 지금 서 있는 자리를 이름을 붙여 저장한다 (PC에서 실행).

사용: python3 save_station.py 이름      예) python3 save_station.py HOME
  지도(map) 기준 지금 자리 = TF map → base_footprint (tf2_echo map base_footprint와 같은 값)
  같은 폴더의 stations.yaml에 '이름: {x, y, yaw_deg}'로 적는다. 같은 이름이 있으면 새 값으로 바꾼다.
  odom이 아니라 map 기준으로 저장한다: odom은 바퀴로 잰 값이라 움직일수록 틀어지고 (04장),
  Nav2 목표도 map 기준이다.
"""
import math
import re
import sys
import time
from pathlib import Path

import rclpy
import yaml
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

STATIONS = Path(__file__).with_name('stations.yaml')


def yaw_deg(q):
	"""쿼터니언 → 바닥에서 도는 각도 [도]."""
	return math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))


def load_stations(path=STATIONS):
	"""stations.yaml을 읽는다. 없으면 빈 dict."""
	if not path.exists():
		return {}
	return yaml.safe_load(path.read_text(encoding='utf-8')) or {}


def save_station(name, x, y, yaw, path=STATIONS):
	"""이름 하나를 저장(덮어쓰기)한다. 다른 이름은 그대로 둔다. 바꾸기 전 값을 돌려준다 (없으면 None)."""
	stations = load_stations(path)
	old = stations.get(name)
	stations[name] = {'x': round(x, 3), 'y': round(y, 3), 'yaw_deg': round(yaw, 1)}
	path.write_text(yaml.safe_dump(stations, sort_keys=False, allow_unicode=True), encoding='utf-8')
	return old


def current_pose(node, timeout_sec=20.0):
	"""TF map → base_footprint를 읽어 (x, y, yaw_deg). 못 읽으면 None."""
	buffer = Buffer()
	TransformListener(buffer, node)
	end = time.monotonic() + timeout_sec
	while time.monotonic() < end:
		rclpy.spin_once(node, timeout_sec=0.1)
		if buffer.can_transform('map', 'base_footprint', Time()):
			t = buffer.lookup_transform('map', 'base_footprint', Time()).transform
			return t.translation.x, t.translation.y, yaw_deg(t.rotation)
	return None


def main():
	if len(sys.argv) != 2 or not re.fullmatch(r'[A-Za-z0-9_]+', sys.argv[1]):
		sys.exit('사용: python3 save_station.py 이름   (이름은 영문 · 숫자 · _ , 예: HOME, A)')
	name = sys.argv[1]
	rclpy.init()
	node = Node('save_station')
	pose = current_pose(node)
	node.destroy_node()
	rclpy.try_shutdown()
	if pose is None:
		sys.exit('20초 안에 map → base_footprint를 못 읽었다. 2D Pose Estimate를 했는지, 터미널 네 줄을 했는지 본다')
	x, y, yaw = pose
	old = save_station(name, x, y, yaw)
	print(f'{name} 저장: x={x:+.3f} m  y={y:+.3f} m  방향={yaw:+.1f}°  → {STATIONS}')
	if old is not None:
		print(f'  (전에 저장한 {name}: x={old["x"]:+.3f}  y={old["y"]:+.3f}  방향={old["yaw_deg"]:+.1f}° 를 바꿨다)')


if __name__ == '__main__':
	main()
