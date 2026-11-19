"""03장 실습: /lekiwi/sensor/scan_filtered 를 받아 로봇 앞 · 왼쪽 · 오른쪽 벽까지 거리를 출력하는 노드.

python3 scan_front.py              # 맞는 QoS (qos_profile_sensor_data)
python3 scan_front.py --wrong-qos  # 일부러 틀린 QoS (10) — 아무것도 오지 않는 것을 본다
"""
import math
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

HALF_WIDTH = 10.0  # [°] 방향마다 ±10° 부채꼴 안의 점을 본다 (한 칸이 약 0.84°라 24칸)
# (이름, 로봇 기준 방향 [°]): 0 = 앞, +90 = 왼쪽, -90 = 오른쪽. 02장 Twist와 같게 반시계가 +
DIRECTIONS = [('앞', 0.0), ('왼쪽', 90.0), ('오른쪽', -90.0)]


def robot_angle(msg, i):
	"""ranges[i] 가 로봇 기준으로 어느 방향인지 [°]."""
	scan_angle = math.degrees(msg.angle_min + i * msg.angle_increment)  # 01장 7-3절의 식
	return -scan_angle  # 라이다가 거꾸로 달려 있어 각도 부호(좌우)가 반대다. 앞(0°)은 그대로


def nearest(msg, center):
	"""로봇 기준 center° ±HALF_WIDTH 안에서 가장 가까운 거리 [m]. 쓸 수 있는 점이 없으면 None."""
	found = []
	for i, r in enumerate(msg.ranges):
		if not (math.isfinite(r) and msg.range_min <= r <= msg.range_max):
			continue  # 지운 점(NaN) · 측정 없음(0.0)은 뺀다
		diff = (robot_angle(msg, i) - center + 180.0) % 360.0 - 180.0  # -180~180°로 맞춘 각도 차이
		if abs(diff) <= HALF_WIDTH:
			found.append(r)
	return min(found) if found else None


class ScanFront(Node):
	def __init__(self):
		super().__init__('scan_front')
		# 라이다는 Best Effort 로 보낸다. 받는 쪽도 맞춰야 받는다 (숫자 10 은 Reliable 이라 하나도 안 온다)
		qos = 10 if '--wrong-qos' in sys.argv else qos_profile_sensor_data
		self.create_subscription(LaserScan, '/lekiwi/sensor/scan_filtered', self.on_scan, qos)
		self.count = 0

	def on_scan(self, msg):
		self.count += 1
		if self.count % 5:  # 스캔은 1초에 10번 온다. 5번에 한 번(0.5초마다)만 출력
			return
		parts = []
		for name, center in DIRECTIONS:
			d = nearest(msg, center)
			parts.append(f'{name} {d:.2f} m' if d is not None else f'{name} 없음')
		valid = sum(1 for r in msg.ranges if math.isfinite(r))  # NaN 이 아닌 칸 수
		self.get_logger().info('   '.join(parts) + f'   (쓸 수 있는 점 {valid}/{len(msg.ranges)})')


def main():
	rclpy.init()
	node = ScanFront()
	try:
		rclpy.spin(node)
	except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C · 종료 신호로 끌 때
		pass
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
