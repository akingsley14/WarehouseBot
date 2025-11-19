#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from ackermann_msgs.msg import AckermannDriveStamped

class CmdVelToDrive(Node):
    def __init__(self):
        super().__init__('cmdvel_to_drive')
        self.sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, 10)
        self.pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.get_logger().info('cmd_vel → drive converter running')

    def cmd_callback(self, msg):
        drive = AckermannDriveStamped()
        drive.drive.speed = msg.linear.x
        drive.drive.steering_angle = msg.angular.z
        self.pub.publish(drive)

def main(args=None):
    rclpy.init(args=args)
    node = CmdVelToDrive()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

