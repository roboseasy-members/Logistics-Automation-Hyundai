"""09장 실습: RViz 'Publish Point'로 찍은 점(/clicked_point)을 stations.yaml 에 스테이션 좌표로 적는다.

사용: python3 station_recorder.py DOCK A B     ← 찍을 순서대로 스테이션 이름
이미 있는 이름은 x, y만 바꾸고 yaw_deg · task 는 그대로 둔다. 새 이름은 yaw_deg 0, task none 으로 넣는다.
"""
import sys
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

STATIONS_FILE = Path(__file__).with_name('stations.yaml')
HEADER = '# 09장 스테이션: map 좌표 x, y [m] · 도착 방향 yaw_deg [도] · 할 일 task (load 싣기 · unload 내리기 · none 없음)\n'


class StationRecorder(Node):
	def __init__(self, names):
		super().__init__('station_recorder')
		self.names = names  # 아직 안 찍은 이름들
		self.stations = yaml.safe_load(STATIONS_FILE.read_text())
		self.create_subscription(PointStamped, 'clicked_point', self.on_point, 10)
		self.get_logger().info(f'RViz Publish Point로 "{names[0]}" 자리를 찍는다')

	def on_point(self, msg):
		if msg.header.frame_id != 'map':  # 점은 RViz Fixed Frame 기준으로 온다
			self.get_logger().error(f'좌표계가 {msg.header.frame_id} 다. RViz Fixed Frame을 map으로 바꾸고 다시 찍는다')
			return
		name = self.names.pop(0)
		station = self.stations.setdefault(name, {'x': 0.0, 'y': 0.0, 'yaw_deg': 0, 'task': 'none'})
		station['x'], station['y'] = round(msg.point.x, 2), round(msg.point.y, 2)
		STATIONS_FILE.write_text(
			HEADER + yaml.safe_dump(self.stations, allow_unicode=True, sort_keys=False, default_flow_style=None))
		self.get_logger().info(f'{name}: x={station["x"]:+.2f} y={station["y"]:+.2f} 저장 '
							   f'(yaw_deg {station["yaw_deg"]} · task {station["task"]})')
		if self.names:
			self.get_logger().info(f'다음: "{self.names[0]}" — Publish Point를 다시 누르고 찍는다')


def main():
	names = sys.argv[1:]
	if not names:
		sys.exit('사용: python3 station_recorder.py DOCK A B')
	rclpy.init()
	node = StationRecorder(names)
	try:
		while node.names:  # 이름을 다 찍으면 끝난다
			rclpy.spin_once(node)
	except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C · 종료 신호로 끌 때
		pass
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
