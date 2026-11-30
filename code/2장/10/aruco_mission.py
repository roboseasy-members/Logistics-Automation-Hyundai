"""10장 8절 미니 프로젝트: 적재장(HOME, 팔레트 단상) ↔ 배송지(RACK) — Nav2로 가고, ArUco 마커로 정밀 정렬한다 (PC에서 실행).

자리 이름을 차례로 준다. 첫 이름 = 로봇이 지금 서 있는 출발 자리 (2D Pose Estimate 를 준 곳).
한 바퀴 = 출발 자리에서 나머지 자리를 차례로 돌고 출발 자리로 돌아온다. 자리마다 Nav2로 근처까지 → 그 자리 마커로 정렬.
Nav2 자리는 08장 save_station.py의 ~/Logistics-Automation-Hyundai/code/2장/08/stations.yaml (HOME · RACK),
정렬 목표는 이 폴더의 stations_aruco.yaml (HOME · RACK, 5절 · 6-2절 --teach).

정렬 명령은 /cmd_vel 이 아니라 Nav2 의 cmd_vel_nav 로 보낸다 → velocity_smoother → collision_monitor → /cmd_vel.
그래서 Nav2 모터 감독 도구(/cmd_vel 발행자가 collision_monitor 하나인지 본다)가 토크를 끄지 않고, 정렬도 충돌 감시를 거친다.

실행 전: 08장 2절 상태 (bringup 에 use_camera:=true, RViz → Nav2 → 2D Pose Estimate), 로봇은 첫 이름의 자리에.
	python3 aruco_mission.py HOME RACK --loop 2 --wait 5   # HOME 에서 출발: HOME → RACK → HOME 을 2번
	python3 aruco_mission.py RACK HOME --loop 2 --wait 5   # RACK 에서 출발: RACK → HOME → RACK 을 2번
	python3 aruco_mission.py HOME RACK --viz true          # 카메라 창을 열어 마커를 보며
멈추기: Ctrl+C 한 번 (또는 카메라 창에서 q) — Nav2로 가는 중이면 목표를 취소하고, 정렬 중이면 0 을 보내고 끝낸다.
"""
import argparse
import csv
from datetime import datetime
from pathlib import Path
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
import yaml

import aruco_align as aa  # 같은 폴더의 정렬 노드를 그대로 쓴다
import aruco_core as ac

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / '08'))  # 08장 코드를 그대로 쓴다
from goto_client import GoToClient  # noqa: E402  Nav2 목표 보내기 · Ctrl+C 취소
from go_station import SpeedLimiter  # noqa: E402  --speed
from save_station import STATIONS, load_stations  # noqa: E402  Nav2로 갈 자리

NAV_TIMEOUT = 120.0  # [s] Nav2로 한 곳 가는 최대 시간
NAV_CMD_TOPIC = 'cmd_vel_nav'  # Nav2 컨트롤러가 내는 토픽 — 정렬도 여기로 보낸다


class MissionError(Exception):
	"""미션을 멈출 이유 (보고서에 남긴다)."""


class NavAlign(aa.ArucoAlign):
	"""정렬 노드(6절)를 Nav2 와 같이 쓰게: 명령은 cmd_vel_nav 로, 08장 GoToClient 가 받은 Ctrl+C 도 본다."""

	def __init__(self, stations, calib, nav, first, show=True):
		super().__init__(first, stations[first], calib, show=show, node_name='aruco_mission', cmd_topic=NAV_CMD_TOPIC)
		self.stations = stations
		self.nav = nav

	def spin(self, seconds):
		key = super().spin(seconds)
		if self.nav.stop_requested:  # Ctrl+C 는 GoToClient 의 신호 처리기가 받아 표시만 한다
			raise KeyboardInterrupt
		return key

	def use_station(self, name):
		"""정렬할 스테이션을 바꾼다 (마커 ID · 가르친 목표). 이전 스테이션에서 본 자세는 버린다."""
		self.name = name
		self.left_id, self.right_id = self.stations[name]['ids']
		self.target = aa.target_of(self.stations[name])
		self.recent.clear()
		self.pose = None
		self.pair = (None, None)
		if self.window:
			aa.cv2.setWindowTitle(self.window, f'aruco_mission {name} (q = quit)')

	def align(self, name):
		"""스테이션 name 에 정렬한다 (6절 --go). (걸린 시간 [s], 남은 오차 중 큰 쪽 [cm])."""
		self.use_station(name)
		start = time.monotonic()
		self.go()
		forward, left, _ = ac.remaining_motion(self.pose, self.target)
		return round(time.monotonic() - start, 1), round(max(abs(forward), abs(left)) * 100, 1)

	def stand(self, seconds):
		"""seconds 동안 선다 (창은 계속 그린다). Ctrl+C · q 를 본다."""
		end = time.monotonic() + seconds
		while time.monotonic() < end:
			self.spin(0.1)


def nav_go(nav, places, name):
	"""08장 go_station.py 처럼 저장한 자리 name 으로 Nav2 목표를 보내고 도착을 기다린다. 걸린 시간 [s]."""
	s = places[name]
	nav.goal_handle = nav.result_future = None  # 앞 목표의 결과를 이번 것으로 읽지 않게
	start = time.monotonic()
	if not nav.send(s['x'], s['y'], s['yaw_deg']):
		raise MissionError('Ctrl+C' if nav.stop_requested else f'Nav2 {name} 목표를 보내지 못했다 (위 줄)')
	if not nav.spin_until(nav.result_future, NAV_TIMEOUT):
		why = 'Ctrl+C' if nav.stop_requested else f'{NAV_TIMEOUT:.0f}초 안에 Nav2로 {name}에 가지 못했다'
		nav.cancel()
		nav.report()
		raise MissionError(why)
	if not nav.report():
		raise MissionError(f'Nav2로 {name}에 가지 못했다 (위 결과 줄)')
	return round(time.monotonic() - start, 1)


def print_report(node, rows, total, start_time):
	if not rows:
		return
	done = [r for r in rows if r['result'] == '정렬 끝']
	errors = [r['error_cm'] for r in done]
	lines = ['바퀴  가는 곳  Nav2[s]  정렬[s]  정렬 오차[cm]  결과']
	for r in rows:
		nav = '-' if r['nav_s'] is None else f'{r["nav_s"]:.1f}'
		align = '-' if r['align_s'] is None else f'{r["align_s"]:.1f}'
		error = '-' if r['error_cm'] is None else f'{r["error_cm"]:.1f}'
		lines.append(f'{r["lap"]:>4}  {r["to"]:<7}{nav:>8}{align:>9}{error:>15}  {r["result"]}')
	worst = f'{max(errors):.1f} cm' if errors else '-'
	lines.append(f'성공 {len(done)}/{total} · 가장 큰 정렬 오차 {worst} · 미션 시간 {time.monotonic() - start_time:.0f} s')
	node.get_logger().info('순회 보고서\n' + '\n'.join(lines))
	path = Path(__file__).with_name(f'report_{datetime.now():%Y%m%d_%H%M%S}.csv')
	with path.open('w', newline='', encoding='utf-8') as file:
		writer = csv.DictWriter(file, fieldnames=list(rows[0]))
		writer.writeheader()
		writer.writerows(rows)
	node.get_logger().info(f'저장: {path}')


def main():
	parser = argparse.ArgumentParser(description='10장 8절: HOME ↔ RACK, Nav2로 가고 ArUco로 정렬')
	parser.add_argument('names', nargs='+', metavar='이름',
		help='자리 이름을 차례로. 첫 이름 = 지금 서 있는 출발 자리 (예: HOME RACK). 같은 이름이 08장 stations.yaml 과 stations_aruco.yaml 에 다 있어야 한다')
	parser.add_argument('--loop', type=int, default=1, metavar='N', help='출발 자리 → … → 출발 자리 를 N바퀴 (기본 1)')
	parser.add_argument('--wait', type=float, default=3.0, metavar='초', help='정렬이 끝날 때마다 서 있는 시간 (기본 3초)')
	parser.add_argument('--speed', type=int, default=100, metavar='%', help='Nav2 최고 속도의 몇 %%로 갈지 (10~100). 정렬 속도는 그대로')
	parser.add_argument('--calib', default=str(aa.CALIB_FILE), help=f'카메라 캘리브레이션 (기본: 이 폴더의 {aa.CALIB_FILE.name})')
	parser.add_argument('--viz', choices=['true', 'false'], default='false',
		help='true 면 카메라 창 하나를 열어 잡은 마커 · 목표(분홍 +)를 보여 준다 (기본 false)')
	args = parser.parse_args()
	if args.loop < 1 or args.wait < 0 or not 10 <= args.speed <= 100:
		parser.error('--loop는 1 이상, --wait는 0 이상, --speed는 10~100')
	if len(args.names) < 2 or len(set(args.names)) != len(args.names):
		parser.error('자리 이름을 서로 다르게 두 개 이상 준다 (첫 이름 = 출발 자리). 예: HOME RACK')
	route = args.names[1:] + args.names[:1]  # HOME RACK → RACK 에 갔다가 HOME 으로 = 한 바퀴

	places = load_stations()
	stations = yaml.safe_load(aa.STATIONS_FILE.read_text())
	missing = [name for name in route if name not in places]
	if missing:
		sys.exit(f'Nav2 자리를 저장하지 않았다: {", ".join(missing)} — 08장 save_station.py ({STATIONS})')
	untaught = [name for name in route if aa.target_of(stations.get(name, {})) is None]
	if untaught:
		sys.exit(f'정렬 목표가 없다: {", ".join(untaught)} — 5절 · 6-2절: python3 aruco_align.py 이름 --teach')
	if not Path(args.calib).is_file():
		sys.exit(f'캘리브레이션 파일이 없다: {args.calib} — 10장 2-2절')

	# Ctrl+C 는 GoToClient 가 받아 '그만' 표시만 한다 → Nav2 목표는 취소, 정렬은 NavAlign.spin 이 보고 멈춘다
	rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
	nav = GoToClient()
	align = NavAlign(stations, args.calib, nav, route[0], show=args.viz == 'true')
	nav.get_logger().info(f'출발: {args.names[0]} (로봇이 여기 있어야 한다). 한 바퀴: {" → ".join(args.names + args.names[:1])}')
	speed = SpeedLimiter(nav, args.speed)
	rows, total = [], args.loop * len(route)
	start_time = time.monotonic()
	is_ok = False
	try:
		for lap in range(1, args.loop + 1):
			for name in route:
				nav.get_logger().info(f'=== {lap}/{args.loop}바퀴: Nav2로 {name} 근처 → {name} 마커로 정렬 ===')
				row = {'lap': lap, 'to': name, 'nav_s': None, 'align_s': None, 'error_cm': None, 'result': '중단'}
				rows.append(row)  # 먼저 넣어 두면 Ctrl+C로 끊겨도 '중단' 줄이 남는다
				row['nav_s'] = nav_go(nav, places, name)
				row['align_s'], row['error_cm'] = align.align(name)
				row['result'] = '정렬 끝'
				if not (lap == args.loop and name == route[-1]):
					nav.get_logger().info(f'{name} 앞에서 {args.wait:g}초 선다')
					align.stand(args.wait)
		nav.get_logger().info(f'미션 끝 — 출발 자리 {args.names[0]}에 정렬해 섰다 ({args.loop}바퀴)')
		is_ok = True
	except KeyboardInterrupt:
		nav.get_logger().error('미션 중단: Ctrl+C (또는 창에서 q)')
	except (MissionError, aa.AlignError) as error:
		nav.get_logger().error(f'미션 중단: {error}')
	finally:
		align.stop()  # 정렬 중이었으면 0 을 보낸다
		nav.cancel()  # Nav2 로 가는 중이었으면 취소한다 (끝난 목표면 아무것도 안 한다)
		speed.restore()
		print_report(nav, rows, total, start_time)
		aa.cv2.destroyAllWindows()
		align.destroy_node()
		nav.destroy_node()
		rclpy.try_shutdown()
	sys.exit(0 if is_ok else 1)


if __name__ == '__main__':
	main()
