"""06장 실습: AMCL이 내는 /particle_cloud 를 받아 입자 수와 퍼진 정도(σ)를 출력하는 노드.

AMCL은 /particle_cloud 를 Best Effort로 낸다 (03장 센서 토픽과 같다) → qos_profile_sensor_data 로 받는다.
AMCL은 로봇이 10 cm 또는 약 8.6° 움직여야 다시 계산하므로, 로봇이 가만히 있으면 아무것도 안 나온다.
로봇 없이 계산만 확인: python3 particle_counter.py --self-test
"""
import math
import statistics
import sys

import rclpy
from nav2_msgs.msg import Particle, ParticleCloud
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


def yaw_from_quaternion(q):
	"""쿼터니언(x, y, z, w) → 바닥 평면에서 바라보는 방향 [rad]. 01장 odom_listener.py와 같다."""
	return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def spread(particles):
	"""입자들이 퍼진 정도 → (σx [m], σy [m], σ방향 [°])."""
	sx = statistics.pstdev(p.pose.position.x for p in particles)
	sy = statistics.pstdev(p.pose.position.y for p in particles)
	yaws = [yaw_from_quaternion(p.pose.orientation) for p in particles]
	# 각도는 그냥 평균 내면 안 된다 (+170°와 −170°의 평균은 0°가 아니라 180°). 화살표(단위 벡터)로 평균한다
	c = sum(math.cos(a) for a in yaws) / len(yaws)
	s = sum(math.sin(a) for a in yaws) / len(yaws)
	length = math.hypot(c, s)  # 화살표가 한 방향으로 모일수록 1에 가깝다
	# AMCL이 방향 퍼짐을 계산하는 식과 같다. max(0.0, ...)는 반올림 오차로 length가 1을 살짝 넘을 때를 막는다
	s_yaw = math.sqrt(max(0.0, -2.0 * math.log(max(length, 1e-12))))
	return sx, sy, math.degrees(s_yaw)


class ParticleCounter(Node):
	def __init__(self):
		super().__init__('particle_counter')
		self.create_subscription(ParticleCloud, 'particle_cloud', self.on_cloud, qos_profile_sensor_data)

	def on_cloud(self, msg):
		sx, sy, s_yaw = spread(msg.particles)
		self.get_logger().info(
			f'입자 {len(msg.particles)}개  퍼짐 σx={sx:.3f} m  σy={sy:.3f} m  σ방향={s_yaw:.1f}°')


def self_test():
	"""로봇 없이 spread() 계산을 확인한다."""
	def particle(x, y, yaw_deg):
		p = Particle()
		p.pose.position.x = x
		p.pose.position.y = y
		p.pose.orientation.z = math.sin(math.radians(yaw_deg) / 2.0)
		p.pose.orientation.w = math.cos(math.radians(yaw_deg) / 2.0)
		return p

	sx, sy, s_yaw = spread([particle(-1.0, 0.5, 170.0), particle(1.0, 0.5, -170.0)])
	assert abs(sx - 1.0) < 1e-9 and sy == 0.0, (sx, sy)  # x는 −1, +1 → σ 1 m. y는 같다 → 0
	assert abs(s_yaw - 10.0) < 0.1, s_yaw  # 180° 양쪽 10° → 약 10°. 각도 숫자로 계산하면 170°가 나온다
	for deg in range(-180, 181, 7):  # 한 점에 모이면 퍼짐은 모두 0 (어느 방향이든 오류 없이)
		sx, sy, s_yaw = spread([particle(0.2, -0.4, float(deg))] * 5)
		assert sx == 0.0 and sy == 0.0 and f'{s_yaw:.1f}' == '0.0', (deg, sx, sy, s_yaw)
	print('self-test OK')


def main():
	if '--self-test' in sys.argv:
		self_test()
		return
	rclpy.init()
	node = ParticleCounter()
	try:
		rclpy.spin(node)
	except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C · 종료 신호로 끌 때
		pass
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
