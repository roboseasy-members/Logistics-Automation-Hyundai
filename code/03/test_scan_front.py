"""03장 실습: scan_front.py 자체 시험 — 방향 계산(거꾸로 장착 · NaN · 0.0)을 로봇 없이 확인. python3 test_scan_front.py → 'OK: ...'."""
from sensor_msgs.msg import LaserScan

from scan_front import nearest


def make_scan(values):
	"""LeKiwi 스캔과 같은 모양(430칸, -180°~+180°)에 {칸 번호: 거리}만 채우고 나머지는 NaN 인 가짜 스캔."""
	msg = LaserScan()
	msg.angle_min = -3.1415927410125732
	msg.angle_max = 3.1415927410125732
	msg.angle_increment = 0.014646119438111782
	msg.range_min = 0.05
	msg.range_max = 12.0
	ranges = [float('nan')] * 430
	for i, r in values.items():
		ranges[i] = r
	msg.ranges = ranges
	return msg


def close(a, b):
	return a is not None and abs(a - b) < 1e-6


def main():
	# 거꾸로 장착이라 215번 칸 = 앞, 107번 = 왼쪽, 322번(스캔 각도 +90°) = 오른쪽, 0 · 429번 = 뒤
	msg = make_scan({215: 0.84, 107: 0.56, 322: 0.61, 0: 0.70, 429: 0.65})
	assert close(nearest(msg, 0.0), 0.84), nearest(msg, 0.0)
	assert close(nearest(msg, 90.0), 0.56), '왼쪽이 107번 칸이 아니다 (좌우가 뒤집혔다)'
	assert close(nearest(msg, -90.0), 0.61), '오른쪽이 322번 칸이 아니다 (좌우가 뒤집혔다)'
	assert close(nearest(msg, 180.0), 0.65), '뒤는 0번과 429번 칸 양쪽을 모두 봐야 한다'
	assert nearest(msg, 45.0) is None  # 그 방향에 쓸 수 있는 점이 없으면 None

	# 원본 스캔의 '측정 없음' 0.0 은 range_min 보다 작아 빠진다. 202번 칸(약 +10.5°)은 앞 ±10° 밖
	msg = make_scan({215: 0.84, 214: 0.0, 202: 0.30, 203: 0.80})
	assert close(nearest(msg, 0.0), 0.80), nearest(msg, 0.0)
	print('OK: 앞 215번 · 왼쪽 107번 · 오른쪽 322번 칸, NaN · 0.0 빼기가 맞다')


if __name__ == '__main__':
	main()
