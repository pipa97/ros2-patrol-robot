import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class WheelJointStatePublisher(Node):
    """Lightweight /joint_states publisher for X3 PLUS 4 mecanum wheel joints."""

    def __init__(self):
        super().__init__('wheel_joint_state_pub')
        self.declare_parameter('rate', 10.0)
        rate = float(self.get_parameter('rate').value)
        period = 1.0 / max(rate, 1.0)
        self._pub = self.create_publisher(JointState, 'joint_states', 10)
        self._timer = self.create_timer(period, self._publish_cb)

    def _publish_cb(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [
            'front_left_joint',
            'front_right_joint',
            'back_left_joint',
            'back_right_joint',
        ]
        msg.position = [0.0, 0.0, 0.0, 0.0]
        self._pub.publish(msg)


def main():
    rclpy.init()
    node = WheelJointStatePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
