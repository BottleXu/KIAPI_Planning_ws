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

"""Bridge Autoware vehicle interface topics and carla_simple_bridge (carla_msgs) topics."""

import math
import time

from autoware_vehicle_msgs.msg import ControlModeReport
from autoware_vehicle_msgs.msg import GearCommand
from autoware_vehicle_msgs.msg import GearReport
from autoware_vehicle_msgs.msg import HazardLightsCommand
from autoware_vehicle_msgs.msg import HazardLightsReport
from autoware_vehicle_msgs.msg import SteeringReport
from autoware_vehicle_msgs.msg import TurnIndicatorsCommand
from autoware_vehicle_msgs.msg import TurnIndicatorsReport
from autoware_vehicle_msgs.msg import VelocityReport
from autoware_vehicle_msgs.srv import ControlModeCommand
from carla_msgs.msg import CarlaEgoVehicleControl
from carla_msgs.msg import CarlaEgoVehicleStatus
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tier4_vehicle_msgs.msg import ActuationCommandStamped


class CarlaVehicleInterface(Node):
    def __init__(self):
        super().__init__("carla_vehicle_interface")
        self.max_wheel_angle = math.radians(self.declare_parameter("max_wheel_angle_deg", 56.0).value)
        self.steer_exponent = self.declare_parameter("steer_exponent", 2.0).value
        self.steer_sign = self.declare_parameter("steer_sign", -1.0).value
        self.curve_speed = np.array(
            self.declare_parameter("steering_curve_speed_kmh", [0.0]).value
        ) / 3.6
        self.curve_ratio = np.array(
            self.declare_parameter("steering_curve_ratio", [1.0]).value
        )
        self.steer_lpf_tau_sec = float(self.declare_parameter("steer_lpf_tau_sec", 0.20).value)
        initial_mode = self.declare_parameter("initial_control_mode", "autonomous").value
        self.control_mode = (
            ControlModeReport.MANUAL if initial_mode == "manual" else ControlModeReport.AUTONOMOUS
        )

        self.speed = 0.0
        self.heading_rate = 0.0
        self.gear_command = GearCommand.DRIVE
        self.turn_indicators = TurnIndicatorsReport.DISABLE
        self.hazard_lights = HazardLightsReport.DISABLE
        self._steer_filtered = 0.0
        self._last_actuation_time = None

        self.pub_carla_control = self.create_publisher(CarlaEgoVehicleControl, "~/output/carla_control", 1)
        self.pub_velocity = self.create_publisher(VelocityReport, "/vehicle/status/velocity_status", 1)
        self.pub_steering = self.create_publisher(SteeringReport, "/vehicle/status/steering_status", 1)
        self.pub_gear = self.create_publisher(GearReport, "/vehicle/status/gear_status", 1)
        self.pub_control_mode = self.create_publisher(ControlModeReport, "/vehicle/status/control_mode", 1)
        self.pub_turn_indicators = self.create_publisher(
            TurnIndicatorsReport, "/vehicle/status/turn_indicators_status", 1
        )
        self.pub_hazard_lights = self.create_publisher(
            HazardLightsReport, "/vehicle/status/hazard_lights_status", 1
        )

        self.create_subscription(
            ActuationCommandStamped, "/control/command/actuation_cmd", self.on_actuation, 1
        )
        self.create_subscription(GearCommand, "/control/command/gear_cmd", self.on_gear, 1)
        self.create_subscription(
            TurnIndicatorsCommand, "/control/command/turn_indicators_cmd", self.on_turn_indicators, 1
        )
        self.create_subscription(
            HazardLightsCommand, "/control/command/hazard_lights_cmd", self.on_hazard_lights, 1
        )
        self.create_subscription(CarlaEgoVehicleStatus, "~/input/carla_status", self.on_status, 1)
        self.create_subscription(Odometry, "~/input/carla_odometry", self.on_odometry, 1)

        self.create_service(ControlModeCommand, "/control/control_mode_request", self.on_control_mode_request)

    def steering_ratio(self) -> float:
        return float(np.interp(abs(self.speed), self.curve_speed, self.curve_ratio))

    def tire_angle_to_steer(self, tire_angle: float) -> float:
        max_a = self.max_wheel_angle * self.steering_ratio()
        if max_a <= 1e-9:
            return 0.0
        n = min(abs(tire_angle) / max_a, 1.0)
        mag = n ** (1.0 / self.steer_exponent)
        return self.steer_sign * math.copysign(mag, tire_angle)

    def steer_to_tire_angle(self, steer: float) -> float:
        magnitude = self.max_wheel_angle * self.steering_ratio() * abs(steer) ** self.steer_exponent
        return self.steer_sign * math.copysign(magnitude, steer)

    def on_actuation(self, msg: ActuationCommandStamped):
        if self.control_mode != ControlModeReport.AUTONOMOUS:
            return

        out = CarlaEgoVehicleControl()
        out.header.stamp = self.get_clock().now().to_msg()
        out.throttle = float(np.clip(msg.actuation.accel_cmd, 0.0, 1.0))
        out.brake = float(np.clip(msg.actuation.brake_cmd, 0.0, 1.0))
        raw_steer = float(np.clip(self.tire_angle_to_steer(msg.actuation.steer_cmd), -1.0, 1.0))
        now = time.time()
        if self._last_actuation_time is None:
            self._steer_filtered = raw_steer
        else:
            dt = max(now - self._last_actuation_time, 1e-3)
            alpha = dt / (self.steer_lpf_tau_sec + dt)
            self._steer_filtered += alpha * (raw_steer - self._steer_filtered)
        self._last_actuation_time = now
        out.steer = float(np.clip(self._steer_filtered, -1.0, 1.0))
        out.reverse = self.gear_command in (GearCommand.REVERSE, GearCommand.REVERSE_2)
        if self.gear_command == GearCommand.PARK:
            out.throttle = 0.0
            out.brake = 1.0
            out.hand_brake = True
        self.pub_carla_control.publish(out)

    def on_gear(self, msg: GearCommand):
        if msg.command != GearCommand.NONE:
            self.gear_command = msg.command

    def on_turn_indicators(self, msg: TurnIndicatorsCommand):
        if msg.command != TurnIndicatorsCommand.NO_COMMAND:
            self.turn_indicators = msg.command

    def on_hazard_lights(self, msg: HazardLightsCommand):
        if msg.command != HazardLightsCommand.NO_COMMAND:
            self.hazard_lights = msg.command

    def on_odometry(self, msg: Odometry):
        self.heading_rate = msg.twist.twist.angular.z

    def on_control_mode_request(self, request, response):
        if request.mode in (ControlModeCommand.Request.AUTONOMOUS, ControlModeCommand.Request.MANUAL):
            self.control_mode = request.mode
            response.success = True
        else:
            response.success = False
        return response

    def on_status(self, msg: CarlaEgoVehicleStatus):
        stamp = self.get_clock().now().to_msg()
        reverse = msg.control.reverse
        self.speed = -msg.velocity if reverse else msg.velocity

        velocity = VelocityReport()
        velocity.header.stamp = stamp
        velocity.header.frame_id = "base_link"
        velocity.longitudinal_velocity = float(self.speed)
        velocity.heading_rate = float(self.heading_rate)
        self.pub_velocity.publish(velocity)

        steering = SteeringReport()
        steering.stamp = stamp
        steering.steering_tire_angle = float(self.steer_to_tire_angle(msg.control.steer))
        self.pub_steering.publish(steering)

        gear = GearReport()
        gear.stamp = stamp
        if reverse:
            gear.report = GearReport.REVERSE
        elif self.gear_command == GearCommand.PARK:
            gear.report = GearReport.PARK
        else:
            gear.report = GearReport.DRIVE
        self.pub_gear.publish(gear)

        control_mode = ControlModeReport()
        control_mode.stamp = stamp
        control_mode.mode = self.control_mode
        self.pub_control_mode.publish(control_mode)

        turn_indicators = TurnIndicatorsReport()
        turn_indicators.stamp = stamp
        turn_indicators.report = self.turn_indicators
        self.pub_turn_indicators.publish(turn_indicators)

        hazard_lights = HazardLightsReport()
        hazard_lights.stamp = stamp
        hazard_lights.report = self.hazard_lights
        self.pub_hazard_lights.publish(hazard_lights)


def main(args=None):
    rclpy.init(args=args)
    node = CarlaVehicleInterface()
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
