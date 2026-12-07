#!/usr/bin/env python3
# Copyright 2026 Autoware Foundation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Publish Autoware localization outputs from the CARLA ground truth odometry."""

from autoware_adapi_v1_msgs.msg import LocalizationInitializationState
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import PoseWithCovarianceStamped
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from tf2_ros import TransformBroadcaster
from tier4_localization_msgs.srv import InitializeLocalization


def quaternion_to_matrix(q) -> np.ndarray:
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


class CarlaGroundTruthLocalizer(Node):
    def __init__(self):
        super().__init__("carla_ground_truth_localizer")
        self.map_frame = self.declare_parameter("map_frame", "map").value
        self.base_link_frame = self.declare_parameter("base_link_frame", "base_link").value
        self.offset = np.array(
            [
                self.declare_parameter("base_link_offset_x", -1.51).value,
                self.declare_parameter("base_link_offset_y", 0.0).value,
                self.declare_parameter("base_link_offset_z", 0.0).value,
            ]
        )
        self.twist_in_map_frame = self.declare_parameter("twist_in_map_frame", False).value
        self.publish_tf = self.declare_parameter("publish_tf", True).value
        cov_xy = self.declare_parameter("pose_covariance_xy", 0.0001).value
        cov_yaw = self.declare_parameter("pose_covariance_yaw", 0.0001).value
        self.pose_covariance = [0.0] * 36
        self.pose_covariance[0] = cov_xy
        self.pose_covariance[7] = cov_xy
        self.pose_covariance[14] = cov_xy
        self.pose_covariance[21] = cov_yaw
        self.pose_covariance[28] = cov_yaw
        self.pose_covariance[35] = cov_yaw

        self.pub_kinematic_state = self.create_publisher(Odometry, "/localization/kinematic_state", 1)
        self.pub_pose = self.create_publisher(
            PoseStamped, "/localization/pose_twist_fusion_filter/pose", 1
        )
        self.pub_pose_cov = self.create_publisher(
            PoseWithCovarianceStamped, "/localization/pose_with_covariance", 1
        )
        state_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub_initialization_state = self.create_publisher(
            LocalizationInitializationState, "/localization/initialization_state", state_qos
        )
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(Odometry, "~/input/carla_odometry", self.on_odometry, 1)
        self.create_service(InitializeLocalization, "/localization/initialize", self.on_initialize)

        self.initialized = False

    def on_initialize(self, request, response):
        # The pose always comes from the simulator, so a manual initial pose is accepted and ignored.
        response.status.success = True
        return response

    def on_odometry(self, msg: Odometry):
        rotation = quaternion_to_matrix(msg.pose.pose.orientation)
        p = msg.pose.pose.position
        position = np.array([p.x, p.y, p.z]) + rotation @ self.offset

        linear = np.array(
            [msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z]
        )
        angular = np.array(
            [msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z]
        )
        if self.twist_in_map_frame:
            linear = rotation.T @ linear
            angular = rotation.T @ angular
        linear = linear + np.cross(angular, self.offset)

        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = self.map_frame
        odom.child_frame_id = self.base_link_frame
        odom.pose.pose.position.x = float(position[0])
        odom.pose.pose.position.y = float(position[1])
        odom.pose.pose.position.z = float(position[2])
        odom.pose.pose.orientation = msg.pose.pose.orientation
        odom.pose.covariance = self.pose_covariance
        odom.twist.twist.linear.x = float(linear[0])
        odom.twist.twist.linear.y = float(linear[1])
        odom.twist.twist.linear.z = float(linear[2])
        odom.twist.twist.angular.x = float(angular[0])
        odom.twist.twist.angular.y = float(angular[1])
        odom.twist.twist.angular.z = float(angular[2])
        odom.twist.covariance = msg.twist.covariance
        self.pub_kinematic_state.publish(odom)

        pose = PoseStamped()
        pose.header = odom.header
        pose.pose = odom.pose.pose
        self.pub_pose.publish(pose)

        pose_cov = PoseWithCovarianceStamped()
        pose_cov.header = odom.header
        pose_cov.pose = odom.pose
        self.pub_pose_cov.publish(pose_cov)

        if self.publish_tf:
            tf = TransformStamped()
            tf.header = odom.header
            tf.child_frame_id = self.base_link_frame
            tf.transform.translation.x = odom.pose.pose.position.x
            tf.transform.translation.y = odom.pose.pose.position.y
            tf.transform.translation.z = odom.pose.pose.position.z
            tf.transform.rotation = odom.pose.pose.orientation
            self.tf_broadcaster.sendTransform(tf)

        if not self.initialized:
            state = LocalizationInitializationState()
            state.stamp = msg.header.stamp
            state.state = LocalizationInitializationState.INITIALIZED
            self.pub_initialization_state.publish(state)
            self.initialized = True


def main(args=None):
    rclpy.init(args=args)
    node = CarlaGroundTruthLocalizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
