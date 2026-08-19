#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

# FSM 모듈 임포트
from platoon.platoon_fsm import PlatoonFSM, EgoState

# ROS 2 메시지 임포트
from platoon_interfaces.msg import FsmCmd, LaneInfo, Telemetry


class SoloDriveTestNode(Node):
    def __init__(self):
        super().__init__('solo_drive_test_node')

        # 1. 파라미터 선언 (튜닝용)
        self.declare_parameter('default_speed_cms', 25)      # 안전한 테스트를 위해 초기 속도 25 cm/s 권장
        self.declare_parameter('offset_gain', 45.0)          # 라인 오프셋(-1.0 ~ 1.0) -> 조향각(-70 ~ 70 deg)
        self.declare_parameter('max_steer_deg', 70.0)

        self.default_speed_cms = self.get_parameter('default_speed_cms').value
        self.offset_gain = self.get_parameter('offset_gain').value
        self.max_steer_deg = self.get_parameter('max_steer_deg').value

        # 2. FSM 인스턴스 생성
        self.fsm = PlatoonFSM(vehicle_id=1, is_designated_leader=False)
        
        # 3. 자차 상태 초기화 (★ 플래툰 참여 비활성화 설정)
        self.ego = EgoState()
        self.ego.platoon_allow = False  # 군집 결합 요청 및 탐색 원천 차단
        self.nearby_vehicles = []       # 솔로 주행이므로 빈 리스트 유지

        # 4. 토픽 구독
        self.create_subscription(LaneInfo, '/lane_info', self.on_lane, 10)
        self.create_subscription(Telemetry, '/telemetry', self.on_telemetry, 10)

        # 5. 토픽 발행
        self.cmd_pub = self.create_publisher(FsmCmd, '/fsm_cmd', 10)

        # 6. 메인 제어 루프 (50Hz = 0.02초)
        self.create_timer(0.02, self.fsm_loop)
        self.get_logger().info("=== 솔로 주행 테스트 노드가 시작되었습니다 ===")

    # ---- 센서 데이터 수신 ----
    def on_lane(self, msg: LaneInfo):
        self.ego.lane_detected = bool(msg.lane_detected)
        self.ego.lane_offset = float(msg.offset)

    def on_telemetry(self, msg: Telemetry):
        # 초음파 거리 센서 (cm -> m 변환)
        self.ego.front_distance = float(msg.dist_cm) / 100.0

    # ---- FSM 제어 루프 ----
    def fsm_loop(self):
        # 1. FSM 업데이트 (장애물 감지 및 비상정지 로직 평가)
        cmd_out = self.fsm.update(self.ego, self.nearby_vehicles)

        ros_cmd = FsmCmd()

        # 2. 비상 정지(장애물 감지) 여부 확인
        if cmd_out.emergency:
            ros_cmd.speed_mode = 0
            ros_cmd.steering_deg = 0
            self.get_logger().warn(f"비상 정지 발동! 사유: {self.fsm.emergency_reason}", throttle_duration_sec=1.0)
        else:
            # 2-1. 종방향 속도 결정
            target_cms = self.default_speed_cms
            
            # FSM 내부에서 전방 장애물 감속(SLOW) 구간에 진입한 경우 속도 감속 반영
            if cmd_out.target_speed is not None:
                target_cms = int(cmd_out.target_speed * 100.0)

            ros_cmd.speed_mode = target_cms
            self.ego.speed = float(target_cms) / 100.0  # 자차 속도 갱신 (m/s)

            # 2-2. 횡방향 조향각 제어 (P-제어)
            target_steer = 0.0
            if self.ego.lane_detected:
                target_steer = self.ego.lane_offset * self.offset_gain
            else:
                # 차선 유실 시 비상 감속하거나 직진 유지
                target_steer = 0.0

            # 서보 모터 물리 한계값 제한 (Clamping)
            clamped_steer = max(-self.max_steer_deg, min(self.max_steer_deg, target_steer))
            ros_cmd.steering_deg = int(round(clamped_steer))

        # 3. STM32 하위 제어기로 명령 전송
        self.cmd_pub.publish(ros_cmd)


def main(args=None):
    rclpy.init(args=args)
    node = SoloDriveTestNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()