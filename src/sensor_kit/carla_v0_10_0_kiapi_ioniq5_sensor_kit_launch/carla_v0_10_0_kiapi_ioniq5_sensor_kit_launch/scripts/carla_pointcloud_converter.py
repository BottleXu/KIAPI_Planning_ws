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

"""Convert CARLA ray_cast lidar clouds (XYZ + float intensity) to Autoware PointXYZIRC."""

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs.msg import PointField

_NUMPY_TYPES = {
    PointField.INT8: np.int8,
    PointField.UINT8: np.uint8,
    PointField.INT16: np.int16,
    PointField.UINT16: np.uint16,
    PointField.INT32: np.int32,
    PointField.UINT32: np.uint32,
    PointField.FLOAT32: np.float32,
    PointField.FLOAT64: np.float64,
}

_OUTPUT_DTYPE = np.dtype(
    {
        "names": ["x", "y", "z", "intensity", "return_type", "channel"],
        "formats": [np.float32, np.float32, np.float32, np.uint8, np.uint8, np.uint16],
        "offsets": [0, 4, 8, 12, 13, 14],
        "itemsize": 16,
    }
)

_OUTPUT_FIELDS = [
    PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    PointField(name="intensity", offset=12, datatype=PointField.UINT8, count=1),
    PointField(name="return_type", offset=13, datatype=PointField.UINT8, count=1),
    PointField(name="channel", offset=14, datatype=PointField.UINT16, count=1),
]


class CarlaPointcloudConverter(Node):
    def __init__(self):
        super().__init__("carla_pointcloud_converter")
        self.channels = self.declare_parameter("channels", 16).value
        self.upper_fov = self.declare_parameter("upper_fov", 2.0).value
        self.lower_fov = self.declare_parameter("lower_fov", -26.8).value
        self.intensity_scale = self.declare_parameter("intensity_scale", 255.0).value
        self.frame_id = self.declare_parameter("frame_id", "lidar_top_link").value
        # Points closer than this to the sensor are dropped, like the min_range of the real lidar drivers.
        self.min_range = self.declare_parameter("min_range", 0.0).value

        self.pub = self.create_publisher(PointCloud2, "~/output/pointcloud", qos_profile_sensor_data)
        self.sub = self.create_subscription(
            PointCloud2, "~/input/pointcloud", self.callback, qos_profile_sensor_data
        )

    def callback(self, msg: PointCloud2):
        fields = {f.name: f for f in msg.fields}
        if not all(name in fields for name in ("x", "y", "z")):
            self.get_logger().error("input cloud has no x/y/z fields", throttle_duration_sec=5.0)
            return

        names = [n for n in ("x", "y", "z", "intensity") if n in fields]
        in_dtype = np.dtype(
            {
                "names": names,
                "formats": [_NUMPY_TYPES[fields[n].datatype] for n in names],
                "offsets": [fields[n].offset for n in names],
                "itemsize": msg.point_step,
            }
        )
        src = np.frombuffer(bytes(msg.data), dtype=in_dtype, count=msg.width * msg.height)
        if self.min_range > 0.0:
            squared = (
                src["x"].astype(np.float64) ** 2
                + src["y"].astype(np.float64) ** 2
                + src["z"].astype(np.float64) ** 2
            )
            src = src[squared >= self.min_range**2]
        num_points = len(src)

        out = np.zeros(num_points, dtype=_OUTPUT_DTYPE)
        out["x"] = src["x"]
        out["y"] = src["y"]
        out["z"] = src["z"]
        if "intensity" in fields:
            out["intensity"] = np.clip(
                src["intensity"].astype(np.float32) * self.intensity_scale, 0.0, 255.0
            ).astype(np.uint8)

        x = src["x"].astype(np.float64)
        y = src["y"].astype(np.float64)
        z = src["z"].astype(np.float64)
        elevation = np.degrees(np.arctan2(z, np.hypot(x, y)))
        fov = self.upper_fov - self.lower_fov
        ring = np.rint((self.upper_fov - elevation) / fov * (self.channels - 1))
        out["channel"] = np.clip(ring, 0, self.channels - 1).astype(np.uint16)

        out_msg = PointCloud2()
        out_msg.header.stamp = msg.header.stamp
        out_msg.header.frame_id = self.frame_id
        out_msg.height = 1
        out_msg.width = num_points
        out_msg.fields = _OUTPUT_FIELDS
        out_msg.is_bigendian = False
        out_msg.point_step = _OUTPUT_DTYPE.itemsize
        out_msg.row_step = out_msg.point_step * num_points
        out_msg.is_dense = msg.is_dense
        out_msg.data = out.tobytes()
        self.pub.publish(out_msg)


def main(args=None):
    rclpy.init(args=args)
    node = CarlaPointcloudConverter()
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
