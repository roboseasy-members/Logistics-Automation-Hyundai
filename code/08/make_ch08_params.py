"""08장 실습: 탐색 모드용 Nav2 파라미터 파일 만들기 (로봇에서 한 번 실행).

로봇에 설치된 lekiwi_navigation2의 nav2_params.yaml을 읽어 두 costmap의 lethal_cost_threshold만 65로 바꿔
~/ch08_nav2_params.yaml로 저장한다. 살아 있는 Cartographer 지도의 벽 값은 100이 아니라 55~95라서,
기본 기준 100이면 Nav2가 지도 속 벽을 빈 곳으로 보기 때문이다.

사용: python3 make_ch08_params.py [원본.yaml] [결과.yaml]   (인자가 없으면 설치된 원본 → ~/ch08_nav2_params.yaml)
"""
import os
import sys

import yaml

LETHAL = 65  # 지도 저장(map_saver)의 벽 기준 occupied_thresh 0.65와 같은 기준


def main():
	if len(sys.argv) > 1:
		src = sys.argv[1]
	else:
		from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
		try:
			src = os.path.join(get_package_share_directory('lekiwi_navigation2'), 'config', 'nav2_params.yaml')
		except PackageNotFoundError:
			sys.exit('lekiwi_navigation2 패키지를 못 찾았다. 로봇 터미널에서 실행했는지 확인한다.')
	dst = sys.argv[2] if len(sys.argv) > 2 else os.path.expanduser('~/ch08_nav2_params.yaml')
	with open(src) as f:
		params = yaml.safe_load(f)
	for name in ('global_costmap', 'local_costmap'):
		costmap = params[name][name]['ros__parameters']
		print(f'{name}: lethal_cost_threshold {costmap.get("lethal_cost_threshold", "100 (기본값)")} → {LETHAL}')
		costmap['lethal_cost_threshold'] = LETHAL
	with open(dst, 'w') as f:
		yaml.safe_dump(params, f, sort_keys=False, allow_unicode=True)  # 원본의 주석은 옮겨지지 않는다
	print(f'원본: {src}')
	print(f'저장: {dst}')


if __name__ == '__main__':
	main()
