"""06장 실습: 프런티어 탐색의 핵심 계산 (ROS 없이 numpy만).

지도 값은 nav_msgs/OccupancyGrid와 같다: -1 = 모름, 0~100 = 막혀 있을 확률(%).
grid[iy, ix]의 iy = 0 줄이 지도 원점(origin) 쪽이다 (OccupancyGrid의 data를 그대로 줄 맞춤).

로봇 없이 해 보기 (예시 지도 + 가상 상자):
	python3 frontier_core.py                  # 상자 없이
	python3 frontier_core.py 1                # 30 x 30 cm 상자 1개
	python3 frontier_core.py 2 내지도.yaml     # 상자 2개, 내 지도로
"""
from collections import deque
import math
import os
import sys

import numpy as np
import yaml

UNKNOWN = -1
FREE_MAX = 49  # 0~49 = 빈 칸. 살아 있는 지도에서 처음 본 빈 칸은 48~49 → 25로 두면 새로 본 곳을 놓친다
ROBOT_RADIUS = 0.22  # [m] 접은 팔 끝까지 (08장 Nav2 robot_radius는 0.20)
MARGIN = 0.05  # [m] 목표는 벽에서 반경 + 여유 = 0.27 m 이상 떨어진 칸에만 둔다
MIN_FRONTIER = 5  # [칸] 이보다 작은 묶음은 벽 틈 · 잡음으로 보고 버린다
POTENTIAL_SCALE = 3.0  # 비용 = 3 x 경로[m] - 1 x 크기[m] → 가까운 것 먼저, 거리가 비슷하면 큰 것
GAIN_SCALE = 1.0
NEAR_ROBOT = 0.30  # [m] 로봇 바로 옆 칸은 여유가 모자라도 밟고 나갈 수 있게 한다
VISITED_RADIUS = 0.20  # [m] 이미 보냈던 목표 근처는 다시 고르지 않는다
NEIGHBORS8 = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


def classify(grid):
	"""지도 → (빈 칸, 모르는 칸, 막힌 칸). 애매한 값(50~100)은 안전하게 막힌 칸으로 본다."""
	free = (grid >= 0) & (grid <= FREE_MAX)
	return free, grid == UNKNOWN, grid > FREE_MAX


def inflate(blocked, radius_cells):
	"""막힌 칸을 radius_cells 칸만큼 둥글게 부풀린다 (Nav2 inflation과 같은 생각)."""
	h, w = blocked.shape
	r = int(math.ceil(radius_cells))
	padded = np.pad(blocked, r)
	out = np.zeros_like(blocked)
	for dy in range(-r, r + 1):
		for dx in range(-r, r + 1):
			if dy * dy + dx * dx <= radius_cells * radius_cells:
				out |= padded[r + dy:r + dy + h, r + dx:r + dx + w]
	return out


def bfs_steps(passable, start):
	"""start 칸에서 passable 칸만 밟아 8방향으로 몇 걸음에 가는지. 못 가는 칸은 -1."""
	h, w = passable.shape
	steps = np.full((h, w), -1, dtype=np.int32)
	steps[start] = 0
	queue = deque([start])
	while queue:
		y, x = queue.popleft()
		for dy, dx in NEIGHBORS8:
			ny, nx = y + dy, x + dx
			if 0 <= ny < h and 0 <= nx < w and passable[ny, nx] and steps[ny, nx] < 0:
				steps[ny, nx] = steps[y, x] + 1
				queue.append((ny, nx))
	return steps


def frontier_mask(free, unknown):
	"""프런티어 칸 = 빈 칸인데 상하좌우 중 하나가 모르는 칸."""
	near = np.zeros_like(unknown)
	near[1:, :] |= unknown[:-1, :]
	near[:-1, :] |= unknown[1:, :]
	near[:, 1:] |= unknown[:, :-1]
	near[:, :-1] |= unknown[:, 1:]
	return free & near


def group_cells(mask):
	"""붙어 있는(8방향) 칸끼리 묶는다 → [[(iy, ix), ...], ...]."""
	groups, left = [], mask.copy()
	while left.any():
		group = bfs_steps(left, tuple(np.argwhere(left)[0])) >= 0
		groups.append([tuple(c) for c in np.argwhere(group)])
		left &= ~group
	return groups


def line_is_clear(blocked, a, b):
	"""a 칸에서 b 칸까지 곧게 이은 선에 막힌 칸이 없으면 True (목표에서 프런티어가 보이는가)."""
	n = 2 * max(abs(b[0] - a[0]), abs(b[1] - a[1])) + 1
	for t in np.linspace(0.0, 1.0, n + 1):
		if blocked[int(round(a[0] + (b[0] - a[0]) * t)), int(round(a[1] + (b[1] - a[1]) * t))]:
			return False
	return True


def choose_goal(grid, resolution, robot_cell, visited_cells):
	"""다음 목표 (iy, ix, yaw)와 묶음별 판단 기록을 돌려준다. 갈 곳이 없으면 목표는 None."""
	free, unknown, blocked = classify(grid)
	# 1) 로봇 중심이 설 수 있는 칸 = 막힌 칸에서 반경 + 여유 이상 떨어진 빈 칸
	safe = free & ~inflate(blocked, (ROBOT_RADIUS + MARGIN) / resolution)
	yy, xx = np.indices(grid.shape)
	near_robot = (yy - robot_cell[0]) ** 2 + (xx - robot_cell[1]) ** 2 <= (NEAR_ROBOT / resolution) ** 2
	# 2) 로봇에서 실제로 갈 수 있는 칸과 걸음 수 (걸음 수 x 칸 크기 = 대략의 경로 길이)
	steps = bfs_steps(safe | (near_robot & free), robot_cell)
	can_goal = (steps >= 0) & safe
	for vy, vx in visited_cells:
		can_goal &= (yy - vy) ** 2 + (xx - vx) ** 2 > (VISITED_RADIUS / resolution) ** 2
	# 3) 프런티어를 찾아 묶고 4) 묶음마다 목표 후보를 만들어 5) 비용이 가장 작은 것을 고른다
	report, best = [], None
	for cells in group_cells(frontier_mask(free, unknown)):
		cy, cx = np.mean(cells, axis=0)
		item = {'size': len(cells), 'cells': cells, 'why': '후보'}
		report.append(item)
		if len(cells) < MIN_FRONTIER:
			item['why'] = '작음'
			continue
		d2 = np.where(can_goal, (yy - cy) ** 2 + (xx - cx) ** 2, np.inf)
		gy, gx = np.unravel_index(np.argmin(d2), d2.shape)  # 묶음 가운데에서 가장 가까운 '갈 수 있는' 칸
		if not np.isfinite(d2[gy, gx]):
			item['why'] = '못 감'
			continue
		if not line_is_clear(blocked, (gy, gx), (int(round(cy)), int(round(cx)))):
			item['why'] = '벽 너머'  # 거기 가도 벽에 가려 안 보인다
			continue
		item['cost'] = POTENTIAL_SCALE * steps[gy, gx] * resolution - GAIN_SCALE * len(cells) * resolution
		item['goal'] = (int(gy), int(gx), math.atan2(cy - gy, cx - gx))  # 도착하면 프런티어를 바라본다
		if best is None or item['cost'] < best['cost']:
			best = item
	if best is None:
		return None, report
	best['why'] = '선택'
	return best['goal'], report


def describe(report):
	"""판단 기록 → '18칸 선택(-0.26), 3칸 작음' 같은 한 줄 (괄호 안은 비용)."""
	return ', '.join(f"{r['size']}칸 {r['why']}" + (f"({r['cost']:+.2f})" if 'cost' in r else '') for r in report) or '없음'


def to_cell(x, y, res, ox, oy):
	"""map 좌표 [m] → 칸 (iy, ix). ox, oy = 지도 원점 (YAML의 origin, OccupancyGrid의 info.origin)."""
	return int(math.floor((y - oy) / res)), int(math.floor((x - ox) / res))


def to_xy(cell, res, ox, oy):
	"""칸 (iy, ix) → 그 칸 가운데의 map 좌표 [m]."""
	return ox + (cell[1] + 0.5) * res, oy + (cell[0] + 0.5) * res


# ---------- 여기부터는 로봇 없이 해 보는 연습 (실습 A) ----------
FREE_VALUE, WALL_VALUE = 45, 80  # 막 켠 Cartographer 지도 흉내: 덜 본 빈 칸(48~49에서 내려가는 중), 벽 55~95
WHEELS_DEG = (60, -60, 180)  # 바퀴가 라이다를 가리는 방향 (로봇 앞 = 0°, 반시계 +). 실물은 하나에 약 35~40°, 흉내는 36°(±18°)
BOXES = [(-0.50, -0.20, -0.70, -0.40), (0.25, 0.55, -1.05, -0.75)]  # 벽에 붙인 30 x 30 cm 상자 (x0, x1, y0, y1) [m]


def load_map(yaml_path):
	"""저장한 지도(YAML + PGM) → (grid, 칸 크기, 원점 x, 원점 y). map_server와 같은 기준으로 읽는다."""
	with open(yaml_path) as f:
		meta = yaml.safe_load(f)
	with open(os.path.join(os.path.dirname(yaml_path), meta['image']), 'rb') as f:
		_, size, _, data = f.read().split(b'\n', 3)  # map_saver가 쓰는 PGM: P5 / 가로 세로 / 255 / 칸 값들
	w, h = map(int, size.split())
	p = 1.0 - np.frombuffer(data, np.uint8, w * h).reshape(h, w) / 255.0  # 검을수록 막혀 있을 확률이 크다
	grid = np.where(p > meta['occupied_thresh'], 100, np.where(p < meta['free_thresh'], 0, UNKNOWN))
	return np.flipud(grid).astype(np.int8), meta['resolution'], meta['origin'][0], meta['origin'][1]  # 그림 맨 윗줄이 +y 끝


def fake_scan(known, walls, robot_cell, heading):
	"""로봇 자리에서 라이다처럼 빔 430개를 쏴서 본 칸을 known에 칠한다 (바퀴 쪽 빔은 버린다)."""
	h, w = walls.shape
	for k in range(430):
		a = math.degrees(-math.pi + k * 2.0 * math.pi / 430)  # 로봇 기준 빔 각도 [도]
		if min(abs((a - c + 180) % 360 - 180) for c in WHEELS_DEG) < 18:
			continue
		dy, dx = math.sin(heading + math.radians(a)) / 4, math.cos(heading + math.radians(a)) / 4  # 1/4칸씩 나아간다
		y, x = robot_cell
		while True:
			y, x = y + dy, x + dx
			c = (int(round(y)), int(round(x)))
			if not (0 <= c[0] < h and 0 <= c[1] < w):
				break
			if walls[c]:
				known[c] = WALL_VALUE
				break
			known[c] = FREE_VALUE


def draw(known, box, robot, goal, report, view):
	"""지도를 글자로 그린다. 한 칸 = 두 글자, 위쪽 = map +y, 오른쪽 = map +x."""
	free, unknown, blocked = classify(known)
	front = {c for r in report for c in r['cells']}
	lines = []
	for iy in range(view[1], view[0] - 1, -1):
		row = ''
		for ix in range(view[2], view[3] + 1):
			c = (iy, ix)
			row += ('R ' if c == robot else 'G ' if goal and c == goal[:2] else '[]' if box[c] and blocked[c]
				else '##' if blocked[c] else '+ ' if c in front else '. ' if free[c] else '  ')
		lines.append(row.rstrip())
	return '\n'.join(lines)


def demo(n_boxes, yaml_path):
	truth, res, ox, oy = load_map(yaml_path)
	walls = truth == 100
	box = np.zeros_like(walls)
	for x0, x1, y0, y1 in BOXES[:n_boxes]:
		(iy0, ix0), (iy1, ix1) = to_cell(x0, y0, res, ox, oy), to_cell(x1, y1, res, ox, oy)
		box[iy0:iy1, ix0:ix1] = True
	walls |= box
	ys, xs = np.nonzero(truth == 0)
	view = (ys.min() - 2, ys.max() + 2, xs.min() - 2, xs.max() + 2)  # 아레나 안쪽 + 둘레 2칸만 그린다
	print(f'지도 {os.path.basename(yaml_path)}: {truth.shape[1]} x {truth.shape[0]}칸, 칸 {res:.2f} m, 상자 {n_boxes}개')
	known = np.full(truth.shape, UNKNOWN, dtype=np.int8)
	x, y, heading = 0.0, 0.0, -math.pi / 2  # 출발 자리 = map (0, 0), -90°를 보고 출발 (05장)
	fake_scan(known, walls, to_cell(x, y, res, ox, oy), heading)
	visited = []
	for n in range(1, 16):
		robot = to_cell(x, y, res, ox, oy)
		goal, report = choose_goal(known, res, robot, visited)
		print(f'\n[{n}] 로봇 ({x:+.2f}, {y:+.2f}) 방향 {math.degrees(heading):+.0f}°. 프런티어 묶음 {len(report)}개: {describe(report)}')
		print(draw(known, box, robot, goal, report, view))
		if goal is None:
			print('갈 프런티어가 없다 → 탐색 끝')
			break
		x, y = to_xy(goal, res, ox, oy)
		print(f'→ 목표 ({x:+.2f}, {y:+.2f}) 방향 {math.degrees(goal[2]):+.0f}°')
		visited.append(goal[:2])
		# shortcut: 목표로 순간 이동한 뒤 목표 방향으로 30°씩 돌며 본다. 실제 로봇은 가는 길에도 계속 본다
		turn = (goal[2] - heading + math.pi) % (2 * math.pi) - math.pi
		for k in range(int(abs(turn) // math.radians(30)) + 1):
			fake_scan(known, walls, goal[:2], heading + math.copysign(math.radians(30) * k, turn))
		heading = goal[2]
		fake_scan(known, walls, goal[:2], heading)
	print('\n## 벽  [] 상자  . 빈 칸  (빈칸) 모름  + 프런티어  R 로봇  G 목표   (위 = map +y, 오른쪽 = map +x)')


if __name__ == '__main__':
	here = os.path.dirname(os.path.abspath(__file__))
	demo(int(sys.argv[1]) if len(sys.argv) > 1 else 0,
		sys.argv[2] if len(sys.argv) > 2 else os.path.join(here, '..', 'maps', 'arena_map.yaml'))
