#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
import math

# Autoware Control 메시지
from autoware_control_msgs.msg import Control
# KIAPI 메시지
from my_custom_msgs.msg import ControlMessage2
from std_msgs.msg import Header
# 속도 메시지
from autoware_vehicle_msgs.msg import VelocityReport

# INSPVA 메시지
from novatel_oem7_msgs.msg import INSPVA
# VelocityLimit 메시지 (UI 최고 속도)
from autoware_internal_planning_msgs.msg import VelocityLimit

class ControlCmdConverter(Node):
    def __init__(self):
        super().__init__('control_cmd_converter')

        # Autoware control_cmd 구독
        self.subscription = self.create_subscription(
            Control,
            '/control/trajectory_follower/control_cmd',
            self.listener_callback,
            10
        )

        # KIAPI ControlMessage2 퍼블리셔
        self.publisher = self.create_publisher(ControlMessage2, 'KIAPI/Control2/cmd_conv', 10)

        # 현재 차량 속도 추적용 변수
        self.current_velocity = 0.0
        self.is_stopped = False  # 정지 상태를 기억하는 상태 변수

        self.vel_sub = self.create_subscription(
            VelocityReport,
            '/vehicle/status/velocity_status',
            self.velocity_callback,
            10
        )

        # INSPVA 구독 (pitch 활용용)
        self.pitch = 0.0
        self.inspva_sub = self.create_subscription(
            INSPVA,
            '/novatel/oem7/inspva',
            self.inspva_callback,
            10
        )

        # UI 설정 속도 구독 (v0.52 RViz AutowareStatePanel 및 external_velocity_limit_selector 연동)
        self.ui_max_velocity = 10.0
        transient_local_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.ui_vel_sub = self.create_subscription(
            VelocityLimit,
            '/planning/scenario_planning/max_velocity',
            self.selector_vel_callback,
            10
        )
        self.ui_vel_candidates_sub = self.create_subscription(
            VelocityLimit,
            '/planning/scenario_planning/max_velocity_candidates',
            self.rviz_vel_callback,
            transient_local_qos
        )
        self.ui_vel_default_sub = self.create_subscription(
            VelocityLimit,
            '/planning/scenario_planning/max_velocity_default',
            self.ui_vel_callback,
            10
        )

        self.get_logger().info("ControlCmdConverter node started.")

    def ui_vel_callback(self, msg: VelocityLimit):
        self.ui_max_velocity = msg.max_velocity

    def rviz_vel_callback(self, msg: VelocityLimit):
        if 'autoware_state_panel' in msg.sender:
            self.ui_max_velocity = msg.max_velocity

    def selector_vel_callback(self, msg: VelocityLimit):
        if not msg.sender or msg.sender == 'api' or 'autoware_state_panel' in msg.sender:
            self.ui_max_velocity = msg.max_velocity

    def velocity_callback(self, msg: VelocityReport):
        self.current_velocity = msg.longitudinal_velocity

    def inspva_callback(self, msg: INSPVA):
        self.pitch = msg.pitch

    def listener_callback(self, msg: Control):
        # --- Lateral 제어 처리 ---
        tire_angle_rad = msg.lateral.steering_tire_angle
        tire_angle_deg = tire_angle_rad * 180.0 / math.pi
        steering_wheel_deg = tire_angle_deg * 13.5  # 조향 기어비 적용

        # --- Longitudinal 제어 처리 ---
        acc_cmd = msg.longitudinal.acceleration
        acc_cmd = max(min(acc_cmd, 2.0), -3.0)  # 가속도 상하한치 가이드
        v_current = abs(self.current_velocity)
        target_velocity = msg.longitudinal.velocity

        # [상태 변수 초기화]
        if not hasattr(self, 'is_departing'):
            self.is_departing = False

        # 단위 변환: UI 지정 속도 30 km/h -> m/s 변환 (약 8.33 m/s)
        UI_SPEED_LIMIT_30KMH = 30.0 / 3.6 

        # -------------------------------------------------------------------------
        # [공통 상태 관리] 평지 / 경사로 구분 없이 출발 상태 전이 판단 (평지 락 해결)
        # -------------------------------------------------------------------------
        # 완전히 멈춰있거나 극저속인데, 유효한 목표 속도가 입력되면 출발 상태(is_departing)로 전환
        if (self.is_stopped or v_current <= 0.05) and abs(target_velocity) > 0.1 and self.ui_max_velocity > 0.01:
            self.is_stopped = False
            self.is_departing = True
            
        if self.is_departing:
            # 안전하게 초기 출발 궤도(약 1.8 km/h = 0.5 m/s)에 오르면 출발 모드 해제 및 주행 모드 이행
            if abs(target_velocity) <= 0.1 or v_current >= 0.5:
                self.is_departing = False

        # -------------------------------------------------------------------------
        # 1. 최우선순위 예외처리: UI 설정 속도가 완전히 0일 때 강제 정지 명령
        # -------------------------------------------------------------------------
        if self.ui_max_velocity <= 0.01:
            target_velocity = 0.0
            self.is_departing = False
            if self.pitch > 5.0:
                acc_cmd = min(acc_cmd, -2.0)  # 오르막 밀림 방지 브레이크 강하게
            else:
                acc_cmd = min(acc_cmd, -1.0)

        # -------------------------------------------------------------------------
        # [조건 정의] 저속(30km/h 이하) 및 경사로(pitch > 5.0 또는 pitch < -2.0) 여부 판정
        # -------------------------------------------------------------------------
        is_low_speed_slope = (self.ui_max_velocity <= UI_SPEED_LIMIT_30KMH) and (self.pitch > 5.0 or self.pitch < -2.0)

        # -------------------------------------------------------------------------
        # 2. 제어 명령 산출 분기 (상태 머신 구조 적용)
        # -------------------------------------------------------------------------
        
        # [A 분기] 타겟팅 구간: "저속(30km/h 이하) + 경사로(pitch > 5.0 또는 pitch < -2.0)"
        if is_low_speed_slope:                
            if self.is_departing:
                # [경사로 출발] 오르막/내리막 무관하게 초기 구동력 최소(0.2)를 보장하되 원본 가속도가 크면 따름
                acc_cmd = max(acc_cmd, 0.2)
            
            elif abs(target_velocity) > 0.1 and not self.is_stopped:
                # [경사로 주행] Autoware 목표 속도가 있고 주행 중일 때
                if self.pitch < -2.0:
                    if v_current < self.ui_max_velocity:
                        # UI 설정 속도에 도달하는 것이 목표이므로, 설정 속도 도달 전 Autoware의 불필요한 조기 제동(음수값)을 필터링하여 가속을 보장함 (최소 0.2)
                        acc_cmd = max(acc_cmd, 0.2)
                    else:
                        # 설정 속도 초과 시 Autoware가 브레이크를 강하게 밟는 현상(불쾌감) 방지
                        # 승차감을 위해 최대 -0.2 m/s² 수준의 부드러운 제동만 허용
                        acc_cmd = max(acc_cmd, -0.2)
            
            else:
                # [경사로 감속 및 정지] Autoware 목표 속도가 없거나 정지 판정을 받은 경우
                if self.is_stopped:
                    acc_cmd = -0.2
                else:
                    # 오르막길 밀림 방지 정지 로직 (pitch > 5.0)
                    if self.pitch > 5.0:
                        v_blend_end = 0.05
                        if self.current_velocity <= v_blend_end:
                            self.is_stopped = True
                            acc_cmd = -0.2
                        else:
                            acc_cmd = -2.0  # 밀리지 않게 끝까지 꽉 잡음
                    
                    # 내리막길 정지 블렌딩 로직 (pitch < -2.0)
                    else:
                        v_blend_start = 0.166
                        v_blend_end = 0.005
                        break_strong = -1.0
                        break_weak = -0.2
                        
                        if v_current <= v_blend_end:
                            self.is_stopped = True
                            acc_cmd = break_weak       
                        elif v_current <= v_blend_start:
                            ratio = (v_current - v_blend_start) / (v_blend_end - v_blend_start)
                            acc_cmd = break_strong + ratio * (break_weak - break_strong)
                        else:
                            acc_cmd = break_strong

        # [B 분기] 안전망 구간: "고속 주행(30km/h 초과) 또는 일반 평지 주행" -> Autoware 순수 통과
        else:
            if self.is_departing:
                # [평지 출발 추가] 평지 첫 발을 뗄 때 Autoware 가속도가 일시적 음수/소극적이어도 
                # 최소 0.1 수준의 약한 가속 명령을 보장하여 락에 걸리는 현상 방지
                if acc_cmd <= 0.0:
                    acc_cmd = 0.1
            
            elif abs(target_velocity) <= 0.1:
                # [평지 감속 및 정지] Autoware가 정지를 명령했을 때
                if self.is_stopped or v_current <= 0.01:
                    # 완벽히 정지했거나 이미 정지 상태일 때 상태 잠금
                    self.is_stopped = True
                    acc_cmd = -0.2
                else:
                    # 평지 스무스 정지(블렌딩) 로직 복구
                    v_blend_start = 0.6  # 약 2.1km/h 부터 부드럽게 감속
                    v_blend_end = 0.01
                    if v_current < v_blend_start:
                        weight = (v_current - v_blend_end) / (v_blend_start - v_blend_end)
                        acc_cmd = (weight * acc_cmd) + ((1.0 - weight) * -0.2)
            else:
                # 주행 중일 때는 정지 플래그 해제 및 원본 가속도 순수 통과
                self.is_stopped = False

        # -------------------------------------------------------------------------
        # 어떤 경우에서든지 정지 상태(is_stopped)가 확정되면 최종 브레이크 값을 -0.2로 강제 고정
        # -------------------------------------------------------------------------
        if self.is_stopped:
            acc_cmd = -1.0

        # -------------------------------------------------------------------------
        # 3. KIAPI 차량 제어 메시지 생성 및 단일 퍼블리시
        # -------------------------------------------------------------------------
        kiapi_msg = ControlMessage2()
        kiapi_msg.header = Header()
        kiapi_msg.header.stamp = self.get_clock().now().to_msg()

        kiapi_msg.kiapi_eps_cmd = int(steering_wheel_deg)
        kiapi_msg.kiapi_acc_cmd = int(1023 + (round(acc_cmd, 2)) * 100)

        # 토픽 퍼블리시
        self.publisher.publish(kiapi_msg)

        # 디버깅 및 분석용 단일 로그 출력
        self.get_logger().info(
            f"Mode: {'LowSpeedSlope' if is_low_speed_slope else 'Normal'} | "
            f"Pitch: {self.pitch:.1f}° | v_curr: {v_current:.2f} m/s | "
            f"acc_out: {acc_cmd:.2f} m/s² | is_stopped: {self.is_stopped} | is_departing: {self.is_departing}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = ControlCmdConverter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()