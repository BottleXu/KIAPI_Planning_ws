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
from rcl_interfaces.msg import ParameterDescriptor
from rcl_interfaces.msg import ParameterType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from sensor_msgs.msg import CompressedImage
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
        # Bridge publishes /image/compressed (raw /image only for rgb_front on some setups).
        # Autoware traffic_light decompressor expects .../image_raw/compressed.
        self.add_relay(CompressedImage, "image", camera_frame_id)
        self.add_relay(CameraInfo, "camera_info", camera_frame_id)

        # Extra cameras: <camera_input_prefix>/<name>/image/compressed + camera_info
        #   -> <camera_output_prefix>/<name>/image_raw/compressed + camera_info
        #   frame_id <name>_link_optical
        input_prefix = self.declare_parameter("camera_input_prefix", "/carla/ego_vehicle").value
        output_prefix = self.declare_parameter("camera_output_prefix", "/sensing/camera").value
        camera_names = self.declare_parameter(
            "camera_names",
            [],
            ParameterDescriptor(type=ParameterType.PARAMETER_STRING_ARRAY),
        ).value
        for name in camera_names:
            self.add_camera_relay(name, input_prefix, output_prefix, f"{name}_link_optical")

    def add_relay(self, msg_type, name: str, frame_id: str):
        pub = self.create_publisher(msg_type, f"~/output/{name}", 10)

        def callback(msg):
            msg.header.frame_id = frame_id
            pub.publish(msg)

        self.create_subscription(msg_type, f"~/input/{name}", callback, qos_profile_sensor_data)

    def add_camera_relay(self, name: str, input_prefix: str, output_prefix: str, frame_id: str):
        image_pub = self.create_publisher(
            CompressedImage, f"{output_prefix}/{name}/image_raw/compressed", 10
        )
        info_pub = self.create_publisher(CameraInfo, f"{output_prefix}/{name}/camera_info", 10)

        def image_callback(msg):
            msg.header.frame_id = frame_id
            image_pub.publish(msg)

        def info_callback(msg):
            msg.header.frame_id = frame_id
            info_pub.publish(msg)

        self.create_subscription(
            CompressedImage,
            f"{input_prefix}/{name}/image/compressed",
            image_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            CameraInfo, f"{input_prefix}/{name}/camera_info", info_callback, qos_profile_sensor_data
        )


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
