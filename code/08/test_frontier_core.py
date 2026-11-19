"""08장 실습: frontier_core.py 자체 시험. python3 test_frontier_core.py → 마지막 줄 '모든 시험 통과'."""
import contextlib
import io
import math
import os

import numpy as np

import frontier_core as fc

RES = 0.05
ARENA = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'maps', 'arena_map.yaml')


def room(h=20, w=30):
	"""벽(80)으로 둘러싼 빈 방. 빈 칸 값 45 = 막 켠 Cartographer 지도의 약한 빈 칸."""
	g = np.full((h, w), 45, dtype=np.int8)
	g[0, :] = g[-1, :] = g[:, 0] = g[:, w - 1] = 80
	return g


def test_classify():
	free, unknown, blocked = fc.classify(np.array([-1, 0, 25, 49, 50, 64, 65, 100], dtype=np.int8))
	assert free.tolist() == [False, True, True, True, False, False, False, False]
	assert unknown.tolist() == [True] + [False] * 7
	assert blocked.tolist() == [False] * 4 + [True] * 4  # 애매한 50~64도 막힌 칸


def test_inflate_and_bfs():
	one = np.zeros((7, 7), dtype=bool)
	one[3, 3] = True
	assert fc.inflate(one, 1.0).sum() == 5  # 반경 1칸 = 십자 모양
	corridor = np.ones((3, 10), dtype=bool)
	corridor[:, 5] = False  # 가운데를 막으면
	steps = fc.bfs_steps(corridor, (1, 0))
	assert steps[1, 4] == 4 and steps[1, 6] == -1  # 막힌 너머로는 못 간다


def test_frontier_groups():
	g = room()
	g[5:15, 20:29] = fc.UNKNOWN  # 방 오른쪽 일부를 아직 못 봤다
	g[3, 3] = fc.UNKNOWN  # 1칸짜리 구멍 (잡음)
	free, unknown, _ = fc.classify(g)
	sizes = sorted(len(c) for c in fc.group_cells(fc.frontier_mask(free, unknown)))
	assert sizes == [4, 28], sizes


def test_choose_goal():
	g = room()
	g[5:15, 20:29] = fc.UNKNOWN
	g[3, 3] = fc.UNKNOWN
	goal, report = fc.choose_goal(g, RES, (10, 5), [])
	assert sorted(r['why'] for r in report) == ['선택', '작음']
	gy, gx, yaw = goal
	_, _, blocked = fc.classify(g)
	wall = np.argwhere(blocked)
	assert np.hypot(*(wall - (gy, gx)).T).min() * RES >= fc.ROBOT_RADIUS + fc.MARGIN  # 벽에서 0.27 m 이상
	assert math.cos(yaw) > 0.9  # 프런티어(+x 쪽)를 바라본다
	again, _ = fc.choose_goal(g, RES, (10, 5), [(gy, gx)])
	assert math.hypot(again[0] - gy, again[1] - gx) * RES > fc.VISITED_RADIUS  # 간 곳 근처는 다시 안 고른다


def test_frontier_behind_wall():
	g = np.full((20, 40), fc.UNKNOWN, dtype=np.int8)
	g[:, :30] = room()
	g[1:19, 30:35] = 45  # 벽 아래 틈으로 바깥이 조금 보였다
	goal, report = fc.choose_goal(g, RES, (10, 5), [])
	assert goal is None and [r['why'] for r in report] == ['벽 너머'], report


def test_free_threshold_trap():
	g = room()
	g[5:15, 20:29] = fc.UNKNOWN
	old, fc.FREE_MAX = fc.FREE_MAX, 25
	try:
		goal, report = fc.choose_goal(g, RES, (10, 5), [])
	finally:
		fc.FREE_MAX = old
	assert goal is None and report == []  # 빈 칸을 0~25로 잡으면 값 45인 칸이 하나도 빈 칸이 아니다 → 시작하자마자 '탐색 끝'


def test_arena_map():
	grid, res, ox, oy = fc.load_map(ARENA)
	assert grid.shape == (85, 62) and res == 0.05 and (ox, oy) == (-2.057, -1.662)
	assert ((grid == 0).sum(), (grid == 100).sum(), (grid == -1).sum()) == (631, 292, 4347)  # 05장 map_info와 같은 수
	assert fc.to_cell(0.0, 0.0, res, ox, oy) == (33, 41)
	x, y = fc.to_xy((33, 41), res, ox, oy)
	assert abs(x) < res and abs(y) < res


def test_demo_goal_counts():
	for boxes, expected in ((0, 1), (1, 2), (2, 2)):
		out = io.StringIO()
		with contextlib.redirect_stdout(out):
			fc.demo(boxes, ARENA)
		goals = [line for line in out.getvalue().splitlines() if line.startswith('→ 목표')]
		assert len(goals) == expected, (boxes, goals)
		assert '탐색 끝' in out.getvalue()


if __name__ == '__main__':
	tests = [f for name, f in sorted(globals().items()) if name.startswith('test_')]
	for test in tests:
		test()
		print('통과:', test.__name__)
	print(f'모든 시험 통과 ({len(tests)}개)')
