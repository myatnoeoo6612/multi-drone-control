#!/usr/bin/env python3
import rclpy
import numpy as np
from rclpy.node import Node
from rclpy.clock import Clock
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy

from px4_msgs.msg import VehicleOdometry
from geometry_msgs.msg import PoseStamped


class Mocap2Px4(Node):

    def __init__(self):
        super().__init__('mocap_to_px4')

        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10
        )

        # ---------------------------------------------
        # Create publishers for 5 drones
        # ---------------------------------------------
        self.pub_px4 = {}

        for i in range(1, 6):
            topic = f"/px4_{i}/fmu/in/vehicle_visual_odometry"
            self.pub_px4[i] = self.create_publisher(VehicleOdometry, topic, qos_profile)

        # ---------------------------------------------
        # Subscribe mocap topics for 5 drones
        # ---------------------------------------------
        for i in range(1, 6):
            topic = f"/fake_mocap/drone_{i}/pose"
            self.create_subscription(
                PoseStamped,
                topic,
                lambda msg, drone_id=i: self.mocap_callback(msg, drone_id),
                qos_profile
            )

        self.get_logger().info("Subscribed to /fake_mocap/drone_{1..5}/pose")


    # ---------------------------------------------------
    # ENU → NED CONVERSION
    # ---------------------------------------------------
    def convert_pose_to_px4(self, msg: PoseStamped):
        position = np.zeros(3)
        position[0] = msg.pose.position.x        # X_enu -> X_ned
        position[1] = -msg.pose.position.y       # Y_enu -> -Y_ned
        position[2] = -msg.pose.position.z       # Z_enu -> -Z_ned

        q = np.zeros(4)
        q[0] = msg.pose.orientation.w
        q[1] = msg.pose.orientation.x
        q[2] = -msg.pose.orientation.y
        q[3] = -msg.pose.orientation.z

        return position, q


    # ---------------------------------------------------
    # PX4 VehicleOdometry builder
    # ---------------------------------------------------
    def make_px4_odometry(self, position, q):
        msg = VehicleOdometry()
        msg.timestamp = int(Clock().now().nanoseconds / 1000)

        msg.pose_frame = VehicleOdometry.POSE_FRAME_FRD
        msg.position = position.tolist()
        msg.q = q.tolist()

        msg.position_variance = [0.001, 0.001, 0.001]
        msg.orientation_variance = [0.004, 0.004, 0.004]

        msg.velocity = [np.nan, np.nan, np.nan]
        msg.angular_velocity = [np.nan, np.nan, np.nan]

        msg.quality = 100
        msg.reset_counter = 1

        return msg


    # ---------------------------------------------------
    # Unified callback for all drones
    # ---------------------------------------------------
    def mocap_callback(self, msg: PoseStamped, drone_id: int):
        position, q = self.convert_pose_to_px4(msg)
        odom_msg = self.make_px4_odometry(position, q)
        self.pub_px4[drone_id].publish(odom_msg)


def main(args=None):
    rclpy.init(args=args)
    node = Mocap2Px4()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
