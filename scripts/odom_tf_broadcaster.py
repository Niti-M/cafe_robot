#!/usr/bin/env python3
"""
Publishes odom -> base_footprint TF from the /odom topic.
This avoids the stale-timestamp problem when using ros_gz_bridge
to forward GZ's internal TF, which carries sim-time from previous runs.
"""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class OdomTFBroadcaster(Node):

    def __init__(self):
        super().__init__('odom_tf_broadcaster')
        self.br = TransformBroadcaster(self)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.get_logger().info('odom_tf_broadcaster started — publishing odom->base_footprint')

    def odom_cb(self, msg: Odometry):
        t = TransformStamped()
        # Use the timestamp from the odometry message (sim time)
        t.header.stamp    = msg.header.stamp
        t.header.frame_id = msg.header.frame_id          # 'odom'
        t.child_frame_id  = msg.child_frame_id           # 'base_footprint'
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation      = msg.pose.pose.orientation
        self.br.sendTransform(t)


def main():
    rclpy.init()
    node = OdomTFBroadcaster()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()