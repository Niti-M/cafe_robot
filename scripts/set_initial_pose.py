#!/usr/bin/env python3
"""
Keeps publishing the initial pose until AMCL acknowledges it
(confirmed by map->odom transform appearing in TF).
Home: x=0.0, y=-4.0, facing +Y (yaw = 1.5708
"""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from tf2_ros import Buffer, TransformListener


class InitialPosePublisher(Node):

    def __init__(self):
        super().__init__('set_initial_pose')
        self.pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)

        self.tf_buffer   = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Publish every 2 s until map->odom appears
        self.timer = self.create_timer(2.0, self.try_publish)
        self.get_logger().info('Waiting to set initial pose...')

    def try_publish(self):
        # Check if AMCL has already established map->odom
        try:
            self.tf_buffer.lookup_transform('map', 'odom', rclpy.time.Time())
            self.get_logger().info('map->odom transform found — AMCL is localised!')
            self.timer.cancel()
            raise SystemExit
        except SystemExit:
            raise
        except Exception:
            pass  # TF not ready yet — publish pose again

        msg = PoseWithCovarianceStamped()
        msg.header.stamp    = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'

        msg.pose.pose.position.x = 0.0
        msg.pose.pose.position.y = -4.0
        msg.pose.pose.position.z = 0.0

        yaw = 1.5708
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)

        # Tight covariance so AMCL doesn't drift far from the published pose
        msg.pose.covariance[0]  = 0.05   # x variance  (σ ≈ 0.22 m)
        msg.pose.covariance[7]  = 0.05   # y variance  (σ ≈ 0.22 m)
        msg.pose.covariance[35] = 0.01   # yaw variance (σ ≈ 5.7°)

        self.pub.publish(msg)
        self.get_logger().info('Published initial pose: x=0.0, y=-4.0, yaw=90deg')


def main():
    rclpy.init()
    node = InitialPosePublisher()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()