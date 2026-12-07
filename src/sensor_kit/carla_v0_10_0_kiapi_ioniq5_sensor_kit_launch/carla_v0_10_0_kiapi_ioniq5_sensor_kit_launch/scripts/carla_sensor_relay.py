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

"""Relay carla_simple_bridge IMU / GNSS / camera messages with the sensor kit frame_id."""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from sensor_msgs.msg import Image
from sensor_msgs.msg import Imu
from sensor_msgs.msg import NavSatFix


class CarlaSensorRelay(Node):
    def __init__(self):
        super().__init__("carla_sensor_relay")
        imu_frame_id = self.declare_parameter("imu_frame_id", "imu_link").value
        gnss_frame_id = self.declare_parameter("gnss_frame_id", "gnss_link").value
        camera_frame_id = self.declare_parameter("camera_frame_id", "rgb_front_optical_link").value

        self.add_relay(Imu, "imu", imu_frame_id)
        self.add_relay(NavSatFix, "gnss", gnss_frame_id)
        self.add_relay(Image, "image", camera_frame_id)
        self.add_relay(CameraInfo, "camera_info", camera_frame_id)

    def add_relay(self, msg_type, name: str, frame_id: str):
        pub = self.create_publisher(msg_type, f"~/output/{name}", 10)

        def callback(msg):
            msg.header.frame_id = frame_id
            pub.publish(msg)

        self.create_subscription(msg_type, f"~/input/{name}", callback, qos_profile_sensor_data)


def main(args=None):
    rclpy.init(args=args)
    node = CarlaSensorRelay()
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
