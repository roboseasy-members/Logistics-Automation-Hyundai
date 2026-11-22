"""station_check.py 판정 시험 — 마커를 그린 가짜 영상으로 (로봇 · ROS 필요 없음). 실행: python3 test_station_check.py"""
import cv2
import numpy as np

from station_check import DICTIONARY, make_detector, station_of


def scene(ids):
	"""흰 바탕에 마커를 나란히 그린 회색 영상."""
	dictionary = cv2.aruco.getPredefinedDictionary(DICTIONARY)
	draw = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
	image = np.full((480, 640), 255, np.uint8)
	for k, marker_id in enumerate(ids):
		x = 60 + k * 200
		image[140:300, x:x + 160] = draw(dictionary, marker_id, 160)
	return image


def main():
	detect = make_detector()
	for ids, expected in (([0, 1], 'HOME'), ([2, 3], 'RACK'), ([3], 'RACK'), ([0], 'HOME'),
						  ([], None), ([1, 2], None), ([7], None)):
		_, found = detect(scene(ids))
		found = [] if found is None else [int(i) for i in found.flatten()]
		assert sorted(found) == sorted(ids), f'그린 ID {ids} 인데 {found} 를 찾았다'
		assert station_of(found) == expected, f'ID {ids} → {station_of(found)} (기대 {expected})'
	print('OK')


if __name__ == '__main__':
	main()
