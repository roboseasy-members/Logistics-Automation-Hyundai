"""01장 실습: /hello 토픽을 subscribe 해서 받은 문장을 출력하는 노드."""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class HelloSubscriber(Node):
	def __init__(self):
		super().__init__('hello_subscriber')
		# 메시지가 올 때마다 on_message()가 불린다
		self.create_subscription(String, 'hello', self.on_message, 10)

	def on_message(self, msg):
		self.get_logger().info(f'받음: {msg.data}')


def main():
	rclpy.init()
	node = HelloSubscriber()
	try:
		rclpy.spin(node)
	except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C · 종료 신호로 끌 때
		pass
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
