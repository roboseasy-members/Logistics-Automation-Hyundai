"""03장 실습: /lekiwi/sensor/offset_imu 의 회전 속도(angular_velocity.z)를 더해 켠 뒤로 돈 각도를 구하는 노드."""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class ImuYaw(Node):
	def __init__(self):
		super().__init__('imu_yaw')
		# IMU 도 라이다처럼 Best Effort 로 보낸다
		self.create_subscription(Imu, '/lekiwi/sensor/offset_imu', self.on_imu, qos_profile_sensor_data)
		self.yaw = 0.0  # 켠 뒤로 돈 각도 [rad]
		self.last_time = None  # 지난 메시지를 잰 시각 [s]
		self.count = 0

	def on_imu(self, msg):
		t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9  # 로봇이 이 값을 잰 시각 [s]
		if self.last_time is not None:
			dt = t - self.last_time  # 보통 0.01초. 메시지가 몇 개 빠지면 그만큼 길어진다
			if 0.0 < dt < 0.5:  # 오래 끊겼던 구간(로봇 재시작 등)은 더하지 않는다
				self.yaw += msg.angular_velocity.z * dt  # 회전 속도 × 시간 = 돈 각도
		self.last_time = t
		self.count += 1
		if self.count % 50 == 0:  # IMU 는 1초에 100번 온다. 50번에 한 번(0.5초마다)만 출력
			self.get_logger().info(
				f'회전 속도 {math.degrees(msg.angular_velocity.z):+6.1f} °/s   돈 각도 {math.degrees(self.yaw):+6.1f}°')


def main():
	rclpy.init()
	node = ImuYaw()
	try:
		rclpy.spin(node)
	except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C · 종료 신호로 끌 때
		pass
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
