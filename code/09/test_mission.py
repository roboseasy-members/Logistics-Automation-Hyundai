"""09장 실습: mission.py 자체 시험 — 가짜 Nav2로 끝까지 돌려 재시도 · 건너뛰기 · 보고서 · Ctrl+C 취소를 확인한다.

사용: python3 test_mission.py → 마지막 줄 '모든 시험 통과' (로봇 없이 된다. 도메인 89 + LOCALHOST로만 돌린다. 30초쯤)
⑦에 가짜 Nav2가 켜져 있으면 먼저 끈다 (가짜가 둘이면 미션이 출발하지 않는다).
"""
import os
import signal
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ENV = dict(os.environ, ROS_DOMAIN_ID='89', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',  # 로봇에 닿지 않게
		   PYTHONPATH=HERE + os.pathsep + os.environ.get('PYTHONPATH', ''), PYTHONUNBUFFERED='1',
		   PYTHONDONTWRITEBYTECODE='1')  # 시험 때문에 __pycache__가 생기지 않게
FAKE = 'import fake_nav2; fake_nav2.SPEED = 0.4; fake_nav2.main()'  # 시험이라 5배 빨리 간다
MISSION = 'import mission; mission.TASK_SECONDS.update(load=0.5, unload=0.5); mission.main()'


def start(code, args, cwd):
	return subprocess.Popen([sys.executable, '-c', code, *args], cwd=cwd, env=ENV, text=True,
							stdout=subprocess.PIPE, stderr=subprocess.STDOUT)


def run(fake_args=(), stop_at=None):
	"""가짜 Nav2와 미션을 함께 돌린다. stop_at 글자가 나오고 1초 뒤 미션에 Ctrl+C. (미션 출력, 가짜 출력)을 돌려준다."""
	with tempfile.TemporaryDirectory() as tmp:  # 보고서 CSV는 여기에 생겼다가 지워진다
		fake, mission, out = start(FAKE, fake_args, tmp), None, ''
		try:
			time.sleep(2.0)  # 가짜 Nav2가 뜰 시간
			mission = start(MISSION, [], tmp)
			for line in mission.stdout if stop_at else []:
				out += line
				if stop_at in line:
					time.sleep(1.0)
					mission.send_signal(signal.SIGINT)
					break
			out += mission.communicate(timeout=120)[0]
			fake.terminate()
			fake_out = fake.communicate(timeout=10)[0]
		finally:  # 시험이 실패해도 가짜 Nav2를 남기지 않는다
			for p in (mission, fake):
				if p is not None and p.poll() is None:
					p.kill()
	assert mission.returncode == 0 and 'Traceback' not in out, out
	return out, fake_out


def main():
	print('시험 1: A는 늘 실패, B는 한 번 실패 → 재시도 · 건너뛰기 · 보고서', flush=True)
	out, _ = run(['--fail', 'A', '--fail', 'B:1'])
	assert 'A 다시 시도 (1/1)' in out and 'B 다시 시도 (1/1)' in out, out
	assert '1  실패: A 도착 못 함' in out and '1  완료' in out, out  # 두 주문 다 재시도 1번
	assert '성공률 1/2 (50%)' in out and 'HOME: 도착' in out and '미션 끝' in out, out

	print('시험 2: 가는 도중 Ctrl+C → 목표를 취소하고 보고서', flush=True)
	out, fake_out = run(stop_at='→ DOCK')
	assert '미션 중단: Ctrl+C' in out and '목표 끝남: CANCELED' in out and '배송 보고서' in out, out
	assert '취소 요청 → 멈춤 (CANCELED)' in fake_out and '도착 (SUCCEEDED)' not in fake_out, fake_out
	print('모든 시험 통과 (2개)')


if __name__ == '__main__':
	main()
