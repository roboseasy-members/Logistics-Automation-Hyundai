"""01장 실습: /hello 토픽에 1초마다 문장을 publish 하는 노드."""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class HelloPublisher(Node):
	def __init__(self):
		super().__init__('hello_publisher')  # 노드 이름 (ros2 node list에 보이는 이름)
		self.pub = self.create_publisher(String, 'hello', 10)  # (메시지 형식, 토픽 이름, 큐 크기)
		self.count = 0
		self.create_timer(1.0, self.tick)  # 1초마다 tick() 호출

	def tick(self):
		msg = String()
		msg.data = f'안녕 LeKiwi {self.count}'
		self.pub.publish(msg)
		self.get_logger().info(f'보냄: {msg.data}')
		self.count += 1


def main():
	rclpy.init()
	node = HelloPublisher()
	try:
		rclpy.spin(node)  # Ctrl+C 까지 타이머 · 콜백을 계속 돌린다
	except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C · 종료 신호로 끌 때
		pass
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
