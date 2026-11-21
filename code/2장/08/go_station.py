"""08장 실습 C: save_station.py로 저장한 자리로 로봇을 보낸다. 여러 곳을 주면 차례로, --loop면 그만큼 되풀이.

사용:
  python3 go_station.py HOME                          어디에 있든 HOME으로 부르기
  python3 go_station.py RACK                          저장한 RACK으로 보내기
  python3 go_station.py RACK --speed 50               Nav2 최고 속도의 50 %로 (앞뒤 약 0.05 m/s)
  python3 go_station.py RACK HOME --loop 3 --wait 5   RACK → HOME 을 3번 되풀이, 도착할 때마다 5초 선다
Ctrl+C (또는 터미널 창 닫기) 한 번 = 가던 목표를 취소하고 끝낸다 (goto_client.py와 같은 방법).
--speed는 Nav2의 speed_limit 토픽(웹 조작 화면과 같은 방법)으로 MPPI 상한을 줄인다. 끝날 때 100 %로 되돌린다.
도착하지 못한 곳이 있으면 (실패 · 취소) 다음 곳으로 가지 않고 끝낸다.
끝 코드: 모두 도착하면 0, 아니면 1.
"""
import argparse
import sys
import time

import rclpy
from nav2_msgs.msg import SpeedLimit
from rclpy.signals import SignalHandlerOptions

from goto_client import GoToClient  # 목표 보내기 · Ctrl+C 취소는 goto_client.py 그대로 쓴다
from save_station import STATIONS, load_stations


def plan(names, loop):
	"""가는 차례 [(바퀴 번호, 이름), ...]. 예) plan(['RACK', 'HOME'], 2) → [(1,'RACK'), (1,'HOME'), (2,'RACK'), (2,'HOME')]."""
	return [(n, name) for n in range(1, loop + 1) for name in names]


def wait(node, seconds):
	"""seconds 동안 선다. Ctrl+C가 오면 바로 그만둔다. 끝까지 기다렸으면 True."""
	end = time.monotonic() + seconds
	while time.monotonic() < end and not node.stop_requested:
		rclpy.spin_once(node, timeout_sec=0.1)
	return not node.stop_requested


class SpeedLimiter:
	"""Nav2 controller_server에 '최고 속도의 percent %'를 알린다. 100이면 아무것도 보내지 않는다 (다른 쪽이 낮춘 값을 덮지 않게)."""

	def __init__(self, node, percent):
		self.node, self.percent = node, percent
		if percent >= 100:
			return
		self.pub = node.create_publisher(SpeedLimit, 'speed_limit', 1)
		node.create_timer(1.0, self.publish)  # 1초마다 다시: volatile이라 Nav2를 다시 켜면 지난 값을 못 받는다
		end = time.monotonic() + 2.0  # controller_server와 연결될 때까지 (첫 값이 버려지지 않게)
		while self.pub.get_subscription_count() == 0 and time.monotonic() < end:
			rclpy.spin_once(node, timeout_sec=0.1)
		self.publish()

	def publish(self, percent=None):
		msg = SpeedLimit(percentage=True, speed_limit=float(percent or self.percent))
		msg.header.stamp = self.node.get_clock().now().to_msg()
		self.pub.publish(msg)

	def restore(self):
		"""끝날 때 100 %로 되돌린다. 안 그러면 RViz Nav2 Goal도 계속 느리게 간다."""
		if self.percent >= 100:
			return
		self.publish(100)
		end = time.monotonic() + 0.3  # 메시지가 나갈 틈
		while time.monotonic() < end:
			rclpy.spin_once(self.node, timeout_sec=0.05)
		self.node.get_logger().info('속도 제한을 100 %로 되돌렸다')


def main():
	parser = argparse.ArgumentParser(description='저장한 자리로 보내기 · 순회 (Ctrl+C = 목표 취소)')
	parser.add_argument('names', nargs='+', metavar='이름', help='stations.yaml에 저장한 이름 (여러 개면 차례로)')
	parser.add_argument('--loop', type=int, default=1, metavar='N', help='이름들을 N번 되풀이 (기본 1)')
	parser.add_argument('--wait', type=float, default=3.0, metavar='초', help='도착할 때마다 서 있는 시간 (기본 3초)')
	parser.add_argument('--speed', type=int, default=100, metavar='%',
		help='Nav2 최고 속도의 몇 %%로 갈지 (10~100, 기본 100). 50이면 앞뒤 약 0.05 m/s')
	args = parser.parse_args()
	if args.loop < 1 or args.wait < 0 or not 10 <= args.speed <= 100:
		parser.error('--loop는 1 이상, --wait는 0 이상, --speed는 10~100')
	stations = load_stations()
	missing = [name for name in args.names if name not in stations]
	if missing:
		sys.exit(f'저장한 적 없는 이름: {", ".join(missing)}. 저장된 이름: {", ".join(stations) or "없음"} ({STATIONS})')

	rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl+C는 GoToClient가 받는다 (5-3절)
	node = GoToClient()
	speed = SpeedLimiter(node, args.speed)
	if args.speed < 100:
		node.get_logger().info(f'속도: Nav2 최고 속도의 {args.speed} %')
	steps = plan(args.names, args.loop)
	is_ok = True
	for i, (n, name) in enumerate(steps):
		s = stations[name]
		node.get_logger().info(f'[{n}/{args.loop}바퀴] {name}(으)로 간다')
		node.goal_handle = node.result_future = None  # 앞 목표의 결과를 이번 것으로 읽지 않게
		if node.send(s['x'], s['y'], s['yaw_deg']) and not node.spin_until(node.result_future):
			node.get_logger().warn('Ctrl+C')
			node.cancel()
		if not node.report():
			is_ok = False
			break  # 도착 못 했다 → 다음 곳으로 가지 않는다
		if i < len(steps) - 1:
			node.get_logger().info(f'{name} 도착. {args.wait:g}초 선다')
			if not wait(node, args.wait):
				node.get_logger().warn('Ctrl+C — 서 있는 중이라 취소할 목표는 없다')
				is_ok = False
				break
	if is_ok:
		node.get_logger().info(f'끝: 모두 도착 ({len(steps)}곳)')
	speed.restore()
	node.destroy_node()
	rclpy.try_shutdown()
	sys.exit(0 if is_ok else 1)


if __name__ == '__main__':
	main()
