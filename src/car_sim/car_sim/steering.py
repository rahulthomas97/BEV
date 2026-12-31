"""Make Gazebo Teleop's left and right controls refer to the front wheels."""

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException


def main():
    rclpy.init()
    node = rclpy.create_node('car_steering')
    drive = node.create_publisher(Twist, '/model/car/cmd_vel', 10)

    def steer(command):
        # Gazebo uses turning radius = speed / yaw rate. Keep the same
        # signed radius when reversing with the same steering key held.
        if command.linear.x < 0:
            command.angular.z = -command.angular.z
        drive.publish(command)

    node.create_subscription(Twist, '/car/teleop', steer, 10)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
