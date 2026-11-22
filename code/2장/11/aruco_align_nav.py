"""자율주행(Nav2)이 켜진 채로 ArUco 정렬 — 2장 10장 `aruco_align.py <이름> --go` 와 같은데, 명령을 Nav2 입력(cmd_vel_nav)으로 보낸다.

	cmd_vel_nav → velocity_smoother → collision_monitor → /cmd_vel
	그래서 Nav2 모터 감독 도구(/cmd_vel 발행자가 collision_monitor 하나인지 본다)가 토크를 끄지 않는다. 10장 8절 aruco_mission.py 와 같은 방식이다.

사용 (PC, 로봇 bringup 에 use_camera:=true, 자율주행이 켜져 있을 때 — Physical Labs 흐름이면 '자율주행 켜기' 뒤):
	python3 aruco_align_nav.py HOME            # HOME 마커로 정렬 (로봇이 움직인다)
	python3 aruco_align_nav.py RACK --no-show  # 카메라 창 없이

정렬 계산 · 가르친 목표(stations_aruco.yaml) · 카메라 캘리브레이션(front_camera.yaml)은 2장 10장 폴더의 것을 그대로 쓴다
(기본: 옆 폴더 code/2장/10, 다르면 --align-dir). 목표를 다시 가르치려면 그 폴더에서 python3 aruco_align.py HOME --teach.

끝 코드: 정렬 끝 0, 못 맞춤 · 자율주행 꺼짐(cmd_vel_nav 를 받는 노드 없음) · 토크 꺼짐 · Ctrl+C 는 1 (Physical Labs 코드 블록은 0 = 성공).
멈추기: Ctrl+C 한 번 (또는 카메라 창에서 q) — 0 을 보내고 끝낸다.
⚠️ Nav2 가 목표로 가는 중에는 쓰지 않는다 (이동 코드가 끝난 뒤에) — 둘 다 cmd_vel_nav 로 보내 명령이 섞인다.
"""
import argparse
from pathlib import Path
import sys

ALIGN_DIR = Path(__file__).resolve().parent.parent / '10'  # 옆 폴더 2장/10 (study 폴더가 어디 있든)
NAV_CMD_TOPIC = 'cmd_vel_nav'  # Nav2 컨트롤러가 내는 토픽 — 정렬도 여기로 보낸다 (aruco_mission.py 와 같다)


def main():
	parser = argparse.ArgumentParser(description='자율주행이 켜진 채로 ArUco 마커 두 장을 보고 가르친 자리에 다시 서기')
	parser.add_argument('station', help='stations_aruco.yaml 의 이름 (HOME, RACK)')
	parser.add_argument('--go', action='store_true', help='붙여도 안 붙여도 같다 (늘 정렬한다) — 2장 aruco_align.py 와 같은 옵션으로 써도 되게')
	parser.add_argument('--no-show', action='store_true', help='카메라 창을 띄우지 않는다')
	parser.add_argument('--align-dir', default=str(ALIGN_DIR), help=f'2장 10장 정렬 코드 폴더 (기본: {ALIGN_DIR})')
	args = parser.parse_args()

	align_dir = Path(args.align_dir).expanduser()
	if not (align_dir / 'aruco_align.py').is_file():
		sys.exit(f'2장 10장 정렬 코드가 없다: {align_dir / "aruco_align.py"} — --align-dir 로 폴더를 알려 준다')
	sys.path.insert(0, str(align_dir))
	import aruco_align as aa  # noqa: E402  2장 10장 정렬 노드를 그대로 쓴다 (aruco_core 도 그 폴더에서)
	import cv2  # noqa: E402
	import rclpy  # noqa: E402
	from rclpy.signals import SignalHandlerOptions  # noqa: E402
	import yaml  # noqa: E402

	stations = yaml.safe_load(aa.STATIONS_FILE.read_text())
	station = stations.get(args.station)
	if not isinstance(station, dict) or len(station.get('ids', [])) != 2:
		sys.exit(f'{aa.STATIONS_FILE} 에 {args.station} 이(가) 없거나 ids: [왼쪽, 오른쪽] 이 없다. 있는 이름: {", ".join(stations)}')
	if not aa.CALIB_FILE.is_file():
		sys.exit(f'캘리브레이션 파일이 없다: {aa.CALIB_FILE} — 10장 2-2절 (강사에게 받는다)')

	# Ctrl+C 를 파이썬이 받게 한다 (KeyboardInterrupt) → finally 에서 0 을 보낸다 (2장 aruco_align.py 와 같다)
	rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
	node = aa.ArucoAlign(args.station, station, str(aa.CALIB_FILE), show=not args.no_show,
						 node_name='aruco_align_nav', cmd_topic=NAV_CMD_TOPIC)
	is_ok = False
	try:
		node.go()  # cmd_vel_nav 를 받는 노드(Nav2)가 5초 안에 안 보이면 AlignError 로 끝난다 — 자율주행 꺼짐을 여기서 잡는다
		is_ok = True
	except KeyboardInterrupt:
		node.get_logger().info('Ctrl+C (또는 창에서 q) — 멈추고 끝낸다')
	except aa.AlignError as error:
		node.get_logger().error(str(error))
	finally:
		node.stop()
		cv2.destroyAllWindows()
		node.destroy_node()
		rclpy.try_shutdown()
	sys.exit(0 if is_ok else 1)


if __name__ == '__main__':
	main()
