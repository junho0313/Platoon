"""
속도/조향각 판단 노드 (Decision Node)
- 카메라 인식 결과(/lane_info)를 분석하여 차량의 목표 조향각 및 속도 모드를 결정합니다.
- 결정된 명령을 하위 제어기 전송용 토픽(/vehicle_cmd)으로 발행합니다.
- 실제 PID 모터 제어 및 서보 제어는 하위 제어기(Control Node / STM32)에서 수행합니다.
"""

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult

from platoon_interfaces.msg import LaneInfo, VehicleCmd


# STM32 서보모터 물리적 한계값 (최대 좌/우 조향각)
STEER_MAX = 70
STEER_MIN = -70


class DecisionNode(Node):
    """
    차선 인식 데이터를 바탕으로 주행 판단을 수행하는 ROS 2 노드
    """
    def __init__(self):
        super().__init__('decision')

        # 1. ROS 2 파라미터 선언 (기본값 설정)
        self.declare_parameter('cruise_speed', 2)            # 평상시 크루즈 주행 속도 단계
        self.declare_parameter('branch_speed', 1)            # 분기점/차선 복귀시 감속 속도 단계
        self.declare_parameter('lost_stop', True)            # 차선 완전 유실 시 정지 여부
        self.declare_parameter('offset_gain', 0.15)          # 카메라 offset -> 목표 조향각 변환 게인
        self.declare_parameter('target_recovery_deg', 25.0)  # 한쪽 차선 유실 시 복귀 조향 각도(deg)

        # 2. 파라미터 값 클래스 변수로 로드
        self.update_parameters()

        # 3. 실시간 파라미터 변경 콜백 함수 등록
        self.add_on_set_parameters_callback(self.on_param_change)

        # 4. ROS 2 토픽 구독(Subscription) 및 발행(Publisher) 설정
        # 4-1. 카메라/비전 노드로부터 차선 정보 수신
        self.sub = self.create_subscription(LaneInfo, '/lane_info', self.on_lane_info, 10)
        
        # 4-2. 하위 제어 노드(Control Node)로 차량 제어 명령 발행
        self.pub = self.create_publisher( VehicleCmd, '/vehicle_cmd', 10)

        self.get_logger().info(
            f'판단 노드 시작 완료. (OffsetGain={self.offset_gain}, RecoveryDeg={self.target_recovery_deg})'
        )

    def update_parameters(self):
        """
        1. 선언된 ROS 2 파라미터를 읽어와 내부 변수에 할당하는 메서드
        """
        self.cruise_speed = int(self.get_parameter('cruise_speed').value)
        self.branch_speed = int(self.get_parameter('branch_speed').value)
        self.lost_stop = bool(self.get_parameter('lost_stop').value)
        self.offset_gain = float(self.get_parameter('offset_gain').value)
        self.target_recovery_deg = float(self.get_parameter('target_recovery_deg').value)

    def on_param_change(self, params):
        """
        노드 실행 중 파라미터가 동적으로 변경될 때 자동으로 호출되는 콜백 함수
        """
        # 1. 변경 요청이 들어온 파라미터별로 값 업데이트
        for param in params:
            if param.name == 'cruise_speed':
                self.cruise_speed = int(param.value)
            elif param.name == 'branch_speed':
                self.branch_speed = int(param.value)
            elif param.name == 'lost_stop':
                self.lost_stop = bool(param.value)
            elif param.name == 'offset_gain':
                self.offset_gain = float(param.value)
            elif param.name == 'target_recovery_deg':
                self.target_recovery_deg = float(param.value)

        self.get_logger().info(f'파라미터 업데이트됨: TargetRecoveryDeg={self.target_recovery_deg}')
        
        # 2. 파라미터 변경 성공 결과 반환
        return SetParametersResult(successful=True)

    def on_lane_info(self, msg: LaneInfo):
        """
        /lane_info 토픽 수신 시 호출되는 핵심 주행 판단 콜백 함수
        """
        cmd = VehicleCmd()

        # 1. 수신된 차선 메시지 데이터 추출
        lane_detected = msg.lane_detected
        offset = float(msg.offset)
        is_branch = msg.is_branch

        left_style = msg.left_style
        right_style = msg.right_style

        # 2. 예외 처리: 차선이 전혀 감지되지 않은 경우 (차선 완전 유실)
        if not lane_detected:
            if self.lost_stop:
                cmd.speed_mode = 0        # 정지 모드 (0)
                cmd.steering_deg = 0      # 직진 정렬 (0도)
                self.pub.publish(cmd)
                return

        # 3. 조향각(Steering Angle) 판단 로직
        is_recovering = False
        target_steer = 0.0

        left_exist = (left_style != LaneInfo.UNKNOWN)
        right_exist = (right_style != LaneInfo.UNKNOWN)

        # 3-1. 오른쪽 차선만 유실된 경우 -> 우측으로 복귀 조향
        if left_exist and not right_exist:
            target_steer = -self.target_recovery_deg
            is_recovering = True
            # self.get_logger().warn('오른쪽 차선 유실! 우측 복귀 목표 조향각 설정', throttle_duration_sec=1.0)

        # 3-2. 왼쪽 차선만 유실된 경우 -> 좌측으로 복귀 조향
        elif right_exist and not left_exist:
            target_steer = self.target_recovery_deg
            is_recovering = True
            # self.get_logger().warn('왼쪽 차선 유실! 좌측 복귀 목표 조향각 설정', throttle_duration_sec=1.0)

        # 3-3. 양쪽 차선 모두 정상 인지된 경우 -> 비전 offset 기반 비례 제어 조향각 산출
        else:
            target_steer = offset * self.offset_gain

        # 4. 서보모터 하드웨어 보호를 위한 조향각 범위 제한 (Clamping: -70 ~ +70)
        target_steer = max(STEER_MIN, min(STEER_MAX, target_steer))
        cmd.steering_deg = int(target_steer)

        # 5. 주행 상황에 따른 속도 모드 결정
        if is_branch or is_recovering:
            cmd.speed_mode = self.branch_speed   # 분기점 진입 또는 차선 복귀 동작 시 감속 주행
        else:
            cmd.speed_mode = self.cruise_speed   # 정상 차선 주행 시 정속(크루즈) 주행

        # 6. 최종 결정된 제어 명령 메시지 발행
        self.pub.publish(cmd)


def main(args=None):
    # 1. ROS 2 클라이언트 라이브러리 초기화
    rclpy.init(args=args)
    
    # 2. DecisionNode 인스턴스 생성
    node = DecisionNode()
    
    # 3. 노드 실행 및 콜백 대기 (Spin)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # 4. 노드 파괴 및 ROS 2 셧다운
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()