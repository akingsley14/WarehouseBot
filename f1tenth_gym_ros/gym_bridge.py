# MIT License
# Copyright (c) 2020 Hongrui Zheng
# Modified for stability, localization compatibility, and real-robot integration.

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import (
    PoseWithCovarianceStamped,
    Twist,
    TransformStamped
)
from ackermann_msgs.msg import AckermannDriveStamped
from tf2_ros import TransformBroadcaster
import gym
import numpy as np
from transforms3d import euler


class GymBridge(Node):
    def __init__(self):
        super().__init__('gym_bridge')

        # --- Parameters ---
        self.declare_parameter('ego_namespace')
        self.declare_parameter('ego_odom_topic')
        self.declare_parameter('ego_scan_topic')
        self.declare_parameter('ego_drive_topic')
        self.declare_parameter('scan_distance_to_base_link')
        self.declare_parameter('scan_fov')
        self.declare_parameter('scan_beams')
        self.declare_parameter('map_path')
        self.declare_parameter('map_img_ext')
        self.declare_parameter('num_agent')
        self.declare_parameter('sx')
        self.declare_parameter('sy')
        self.declare_parameter('stheta')
        self.declare_parameter('kb_teleop')

        # --- Initialize flags ---
        self.has_opp = False

        # --- Retrieve parameters ---
        self.ego_namespace = self.get_parameter('ego_namespace').value
        ego_odom_topic = self.ego_namespace + '/' + self.get_parameter('ego_odom_topic').value
        ego_scan_topic = self.get_parameter('ego_scan_topic').value
        ego_drive_topic = self.get_parameter('ego_drive_topic').value

        scan_fov = float(self.get_parameter('scan_fov').value)
        self.scan_beams = int(self.get_parameter('scan_beams').value)
        self.angle_min = -scan_fov / 2.0
        self.angle_max = scan_fov / 2.0
        self.angle_inc = scan_fov / max(self.scan_beams - 1, 1)
        self.scan_distance_to_base_link = float(self.get_parameter('scan_distance_to_base_link').value)

        num_agents = int(self.get_parameter('num_agent').value)
        sx = float(self.get_parameter('sx').value)
        sy = float(self.get_parameter('sy').value)
        stheta = float(self.get_parameter('stheta').value)

        self.ego_pose = [sx, sy, stheta]
        self.ego_speed = [0.0, 0.0, 0.0]
        self.ego_requested_speed = 0.0
        self.ego_steer = 0.0

        # --- Initialize environment ---
        self.env = gym.make(
            'f110_gym:f110-v0',
            map=self.get_parameter('map_path').value,
            map_ext=self.get_parameter('map_img_ext').value,
            num_agents=1,
            lidar_dist=self.scan_distance_to_base_link
        )

        self.obs, _, self.done, _ = self.env.reset(np.array([[sx, sy, stheta]]))
        self.ego_scan = list(self.obs['scans'][0])

        # --- Publishers ---
        self.ego_scan_pub = self.create_publisher(LaserScan, ego_scan_topic, 10)
        self.ego_odom_pub = self.create_publisher(Odometry, ego_odom_topic, 10)

        # --- Subscribers ---
        self.ego_drive_sub = self.create_subscription(
            AckermannDriveStamped,
            ego_drive_topic,
            self.drive_callback,
            10
        )
        self.ego_reset_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/initialpose',
            self.ego_reset_callback,
            10
        )

        if self.get_parameter('kb_teleop').value:
            self.teleop_sub = self.create_subscription(
                Twist,
                '/cmd_vel',
                self.teleop_callback,
                10
            )

        # --- Timers ---
        self.drive_timer = self.create_timer(0.01, self.drive_timer_callback)
        self.timer = self.create_timer(0.004, self.timer_callback)

        # --- TF Broadcaster ---
        self.br = TransformBroadcaster(self)
        self.get_logger().info("Gym Bridge initialized and running...")

    # ---------------- Callbacks ----------------

    def drive_callback(self, drive_msg):
        self.ego_requested_speed = drive_msg.drive.speed
        self.ego_steer = drive_msg.drive.steering_angle

    def ego_reset_callback(self, pose_msg):
        rx = pose_msg.pose.pose.position.x
        ry = pose_msg.pose.pose.position.y
        rqx = pose_msg.pose.pose.orientation.x
        rqy = pose_msg.pose.pose.orientation.y
        rqz = pose_msg.pose.pose.orientation.z
        rqw = pose_msg.pose.pose.orientation.w
        _, _, rtheta = euler.quat2euler([rqw, rqx, rqy, rqz], axes='sxyz')
        self.obs, _, self.done, _ = self.env.reset(np.array([[rx, ry, rtheta]]))
        self._update_sim_state()

    def teleop_callback(self, twist_msg):
        self.ego_requested_speed = twist_msg.linear.x
        if twist_msg.angular.z > 0.0:
            self.ego_steer = 0.3
        elif twist_msg.angular.z < 0.0:
            self.ego_steer = -0.3
        else:
            self.ego_steer = 0.0

    def drive_timer_callback(self):
        self.obs, _, self.done, _ = self.env.step(np.array([[self.ego_steer, self.ego_requested_speed]]))
        self._update_sim_state()

    def timer_callback(self):
        ts = self.get_clock().now().to_msg()

        # Publish LaserScan
        scan = LaserScan()
        scan.header.stamp = ts
        scan.header.frame_id = self.ego_namespace + '/laser'
        scan.angle_min = self.angle_min
        scan.angle_max = self.angle_max
        scan.angle_increment = (self.angle_max - self.angle_min) / max(len(self.ego_scan) - 1, 1)
        scan.range_min = 0.05
        scan.range_max = 30.0
        scan.ranges = self.ego_scan
        self.ego_scan_pub.publish(scan)

        # Publish Odometry and TFs
        self._publish_odom(ts)
        self._publish_transforms(ts)
        self._publish_laser_transforms(ts)
        self._publish_wheel_transforms(ts)

    # ---------------- Helper Methods ----------------

    def _update_sim_state(self):
        self.ego_scan = list(self.obs['scans'][0])
        self.ego_pose[0] = self.obs['poses_x'][0]
        self.ego_pose[1] = self.obs['poses_y'][0]
        self.ego_pose[2] = self.obs['poses_theta'][0]
        self.ego_speed[0] = self.obs['linear_vels_x'][0]
        self.ego_speed[1] = self.obs['linear_vels_y'][0]
        self.ego_speed[2] = self.obs['ang_vels_z'][0]

    def _publish_odom(self, ts):
        ego_odom = Odometry()
        ego_odom.header.stamp = ts
        ego_odom.header.frame_id = 'odom'
        ego_odom.child_frame_id = 'base_link'
        ego_odom.pose.pose.position.x = self.ego_pose[0]
        ego_odom.pose.pose.position.y = self.ego_pose[1]

        ego_quat = euler.euler2quat(0., 0., self.ego_pose[2], axes='sxyz')
        ego_odom.pose.pose.orientation.x = ego_quat[1]
        ego_odom.pose.pose.orientation.y = ego_quat[2]
        ego_odom.pose.pose.orientation.z = ego_quat[3]
        ego_odom.pose.pose.orientation.w = ego_quat[0]

        ego_odom.twist.twist.linear.x = self.ego_speed[0]
        ego_odom.twist.twist.linear.y = self.ego_speed[1]
        ego_odom.twist.twist.angular.z = self.ego_speed[2]

        self.ego_odom_pub.publish(ego_odom)

    def _publish_transforms(self, ts):
        ego_ts = TransformStamped()
        ego_ts.header.stamp = ts
        ego_ts.header.frame_id = 'odom'  # parent
        ego_ts.child_frame_id = 'base_link'
        ego_ts.transform.translation.x = self.ego_pose[0]
        ego_ts.transform.translation.y = self.ego_pose[1]
        ego_ts.transform.translation.z = 0.0

        ego_quat = euler.euler2quat(0., 0., self.ego_pose[2], axes='sxyz')
        ego_ts.transform.rotation.x = ego_quat[1]
        ego_ts.transform.rotation.y = ego_quat[2]
        ego_ts.transform.rotation.z = ego_quat[3]
        ego_ts.transform.rotation.w = ego_quat[0]

        self.br.sendTransform(ego_ts)

    def _publish_laser_transforms(self, ts):
        ego_scan_ts = TransformStamped()
        ego_scan_ts.header.stamp = ts
        ego_scan_ts.header.frame_id = 'base_link'
        ego_scan_ts.child_frame_id = self.ego_namespace + '/laser'
        ego_scan_ts.transform.translation.x = self.scan_distance_to_base_link
        ego_scan_ts.transform.translation.y = 0.0
        ego_scan_ts.transform.translation.z = 0.0
        ego_scan_ts.transform.rotation.w = 1.0
        self.br.sendTransform(ego_scan_ts)

    def _publish_wheel_transforms(self, ts):
        # Front Left Wheel
        fl_ts = TransformStamped()
        fl_ts.header.stamp = ts
        fl_ts.header.frame_id = self.ego_namespace + '/front_left_hinge'
        fl_ts.child_frame_id = self.ego_namespace + '/front_left_wheel'
        fl_quat = euler.euler2quat(0., 0., self.ego_steer, axes='sxyz')
        fl_ts.transform.rotation.x = fl_quat[1]
        fl_ts.transform.rotation.y = fl_quat[2]
        fl_ts.transform.rotation.z = fl_quat[3]
        fl_ts.transform.rotation.w = fl_quat[0]
        self.br.sendTransform(fl_ts)

        # Front Right Wheel
        fr_ts = TransformStamped()
        fr_ts.header.stamp = ts
        fr_ts.header.frame_id = self.ego_namespace + '/front_right_hinge'
        fr_ts.child_frame_id = self.ego_namespace + '/front_right_wheel'
        fr_quat = euler.euler2quat(0., 0., self.ego_steer, axes='sxyz')
        fr_ts.transform.rotation.x = fr_quat[1]
        fr_ts.transform.rotation.y = fr_quat[2]
        fr_ts.transform.rotation.z = fr_quat[3]
        fr_ts.transform.rotation.w = fr_quat[0]
        self.br.sendTransform(fr_ts)


def main(args=None):
    rclpy.init(args=args)
    gym_bridge = GymBridge()
    rclpy.spin(gym_bridge)


if __name__ == '__main__':
    main()

