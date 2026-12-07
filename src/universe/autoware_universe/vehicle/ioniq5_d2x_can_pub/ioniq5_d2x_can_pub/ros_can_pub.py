import rclpy
from rclpy.node import Node
from std_msgs.msg import Header  
import can
import cantools
import threading
import queue
import asyncio
import math
import os
from ament_index_python.packages import get_package_share_directory

# Autoware & Tier4 메시지
from autoware_vehicle_msgs.msg import *
from tier4_vehicle_msgs.msg import ActuationStatusStamped, ActuationStatus

# D2X 커스텀 메시지
from vehicle_msgs.msg import DeviceD2XVehicleInfoTransmit 

from rclpy.clock import Clock
from rclpy.executors import MultiThreadedExecutor

# 기어 변환 딕셔너리 (P:0, R:7, N:6, D:5)
Gear_DISP_dict = { 
    0 : 22,
    7 : 20,
    6 : 1,
    5 : 2,
}

# D2X용 기어 변환 딕셔너리
D2X_Gear_DISP_dict = { 
    0 : 2, # P
    7 : 3, # R
    6 : 4, # N
    5 : 5, # D
}

class CanReceiver(Node):
    def __init__(self):
        super().__init__('can_receiver_node')

        # 1. Autoware ROS 2 퍼블리셔
        self.pub_GearReport = self.create_publisher(GearReport, '/vehicle/status/gear_status', 10)
        self.pub_SteeringReport = self.create_publisher(SteeringReport, '/vehicle/status/steering_status', 10)
        self.pub_HazardLightsReport = self.create_publisher(HazardLightsReport, '/vehicle/status/hazard_lights_status', 10)
        self.pub_TurnIndicatorsReport = self.create_publisher(TurnIndicatorsReport, '/vehicle/status/turn_indicators_status', 10)
        self.pub_ActuationStatus = self.create_publisher(ActuationStatusStamped, '/vehicle/status/actuation_status', 10)

        # 2. D2X ROS 2 퍼블리셔
        self.pub_vehicle_status = self.create_publisher(DeviceD2XVehicleInfoTransmit, '/vehicle_info/vehicle_status/can', 10)

        # 공통 상태값
        self.current_accel_status = 0.0
        self.current_brake_status = 0.0
        self.current_steer_status = 0.0

        # D2X 전용 상태 및 Latch 로직용 변수
        self.d2x_msg = DeviceD2XVehicleInfoTransmit()
        self.last_hazard_time = self.get_clock().now()
        self.last_left_time = self.get_clock().now()
        self.last_right_time = self.get_clock().now()
        self.signal_latch_duration = 1.0

        # CAN 인터페이스 설정
        self.bus = can.ThreadSafeBus(interface='socketcan', channel='can0')

        # DBC 파일 로드 (완전 분리)
        pkg_share = get_package_share_directory('ioniq5_d2x_can_pub')
        self.db_std = cantools.database.load_file(os.path.join(pkg_share, 'KIAPI.dbc'))
        self.db_d2x = cantools.database.load_file(os.path.join(pkg_share, 'KIAPI_d2x.dbc'))

        self.std_messages = {msg.frame_id: msg for msg in self.db_std.messages}
        self.d2x_messages = {msg.frame_id: msg for msg in self.db_d2x.messages}

        # 수신 큐 및 스레드
        self.msg_queue = queue.Queue(maxsize=1000)
        self.can_thread = threading.Thread(target=self.can_receive_thread, daemon=True)
        self.can_thread.start()

        # 타이머 설정
        self.create_timer(0.002, self.timer_callback)
        self.create_timer(0.1, self.d2x_publish_callback) # D2X 10Hz

    def deg_to_rad(self, degree):
        return degree * (math.pi / 180)

    def can_receive_thread(self):
        while rclpy.ok():
            try:
                message = self.bus.recv(timeout=0.0001)
                if message:
                    if not self.msg_queue.full():
                        self.msg_queue.put_nowait(message)
            except queue.Full:
                pass

    def timer_callback(self):
        while not self.msg_queue.empty():
            try:
                message = self.msg_queue.get_nowait()
            except queue.Empty:
                return

            arb_id = message.arbitration_id
            header = Header()
            header.frame_id = 'base_link'
            header.stamp = Clock().now().to_msg()

            # --- 1. Autoware 표준 처리 (KIAPI.dbc 사용) ---
            decoded_std = self.decode_std(message)
            if decoded_std:
                self.handle_autoware_logic(arb_id, decoded_std, header)

            # --- 2. D2X 전용 처리 (KIAPI_d2x.dbc 사용) ---
            decoded_d2x = self.decode_d2x(message)
            if decoded_d2x:
                self.handle_d2x_logic(arb_id, decoded_d2x)

    def handle_autoware_logic(self, arb_id, signals, header):
        """원본 코드(ioniq5_can_pub)와 100% 동일한 로직"""
        if arb_id == 0x710:
            steering_angle_raw = signals.get('Steering_angle', 0)
            msg = SteeringReport()
            msg.steering_tire_angle = self.deg_to_rad(steering_angle_raw)
            msg.steering_tire_angle = -msg.steering_tire_angle / 13.5
            msg.stamp = header.stamp
            self.pub_SteeringReport.publish(msg)
            
            self.current_steer_status = steering_angle_raw
            self.publish_actuation_status(header.stamp)

        elif arb_id == 0x711:
            gear_disp = signals.get('Gear_Disp', 0)
            gear_value = getattr(gear_disp, "value", gear_disp)
            msg = GearReport()
            msg.report = Gear_DISP_dict.get(gear_value, 0)
            msg.stamp = header.stamp
            self.pub_GearReport.publish(msg)

        elif arb_id == 0x714:
            # 방향지시등/비상등 (Latch 없음, 원본 그대로)
            turn_sig_raw = signals.get('Turn_sig2', 0)
            turn_sig_val = getattr(turn_sig_raw, "value", turn_sig_raw)
            
            hazard_report = 1
            turn_report = 1
            if turn_sig_val == 1: turn_report = 2
            elif turn_sig_val == 4: turn_report = 3
            elif turn_sig_val == 5: hazard_report = 2

            h_msg = HazardLightsReport()
            t_msg = TurnIndicatorsReport()
            h_msg.report = hazard_report
            t_msg.report = turn_report
            h_msg.stamp = header.stamp
            t_msg.stamp = header.stamp
            self.pub_HazardLightsReport.publish(h_msg)
            self.pub_TurnIndicatorsReport.publish(t_msg)

            # 페달 처리
            accel_raw = signals.get('Acc_pedal_percent', 0)
            brake_raw = signals.get('Brk_pedal_percent', 0)
            self.current_accel_status = float(getattr(accel_raw, "value", accel_raw)) / 100.0
            self.current_brake_status = float(getattr(brake_raw, "value", brake_raw)) / 100.0
            self.publish_actuation_status(header.stamp)

    def handle_d2x_logic(self, arb_id, signals):
        """D2X 전용 로직 (KIAPI_d2x.dbc 사용, Latch 적용)"""
        motion = self.d2x_msg.vehicle_info.vehicle_status.motion
        inner = self.d2x_msg.vehicle_info.vehicle_status.inner_parts
        current_time = self.get_clock().now()

        if arb_id == 0x710:
            steering_angle_raw = signals.get('Steering_angle', 0)
            inner.steer.angle = int(steering_angle_raw * 10)

        elif arb_id == 0x711:
            speed_kph = signals.get('Vehicle_speed', 0)
            gear_disp = signals.get('Gear_Disp', 0)
            gear_value = getattr(gear_disp, "value", gear_disp)
            
            motion.velocity.kph = int(speed_kph)
            motion.velocity.mps = int(speed_kph * (1000.0 / 3600.0))
            inner.transmission_gear = D2X_Gear_DISP_dict.get(gear_value, 0)

        elif arb_id == 0x715:
            # 방향지시등/비상등 (Latch 적용)
            turn_sig_raw = signals.get('Turn_sig', 0)
            turn_sig_val = getattr(turn_sig_raw, "value", turn_sig_raw)

            if turn_sig_val == 1 or turn_sig_val == 'left_turn': self.last_left_time = current_time
            elif turn_sig_val == 4 or turn_sig_val == 'right_turn': self.last_right_time = current_time
            elif turn_sig_val == 5 or turn_sig_val == 'hazard': self.last_hazard_time = current_time

            is_hazard = (current_time - self.last_hazard_time).nanoseconds / 1e9 < self.signal_latch_duration
            is_left = (current_time - self.last_left_time).nanoseconds / 1e9 < self.signal_latch_duration
            is_right = (current_time - self.last_right_time).nanoseconds / 1e9 < self.signal_latch_duration

            if is_hazard: inner.signal_light = 4
            elif is_left: inner.signal_light = 2
            elif is_right: inner.signal_light = 3
            else: inner.signal_light = 0

            # 페달 처리
            accel_raw = signals.get('Acc_pedal_percent', 0)
            brake_raw = signals.get('Brk_pedal_percent', 0)
            inner.pedal.accel = int(getattr(accel_raw, "value", accel_raw))
            inner.pedal.brake = int(getattr(brake_raw, "value", brake_raw))

    def publish_actuation_status(self, stamp):
        msg = ActuationStatusStamped()
        msg.header.frame_id = 'base_link'
        msg.header.stamp = stamp
        msg.status.accel_status = float(self.current_accel_status)
        msg.status.brake_status = float(self.current_brake_status)
        msg.status.steer_status = float(self.current_steer_status)
        self.pub_ActuationStatus.publish(msg)

    def d2x_publish_callback(self):
        self.pub_vehicle_status.publish(self.d2x_msg)

    def decode_std(self, message):
        msg = self.std_messages.get(message.arbitration_id)
        return msg.decode(message.data) if msg else None

    def decode_d2x(self, message):
        msg = self.d2x_messages.get(message.arbitration_id)
        return msg.decode(message.data) if msg else None

def main(args=None):
    rclpy.init(args=args)
    executor = MultiThreadedExecutor()
    node = CanReceiver()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()