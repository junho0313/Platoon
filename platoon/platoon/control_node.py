#!/usr/bin/env python3
"""
ROS 2 제어 노드 (Control Node)
- STM32와 115200 bps UART 통신 브릿지
- 50Hz 텔레메트리 기반 소프트웨어 PID 속도 제어기 내장
- STM32 수정 없이 상위(라즈베리파이)에서 속도/조향/PID 튜닝 총괄

프로토콜 규격:
  Jetson/라파 -> STM32 (4바이트):  [0xAA][Duty(0~100)][Steer + 70(0~140)][0x55]
  STM32 -> Jetson/라파 (10바이트): [0xBB][Duty][Steer + 70][L_delta(2B Big-Endian)][R_delta(2B Big-Endian)][Dist(2B Big-Endian)][0x55]
"""

import math
import struct
import threading
import time
from platoon_interfaces.msg import Telemetry, VehicleCmd # FSM사용시 FsmCmd
import rclpy
from rclpy.node import Node
import serial
from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import Int32MultiArray  # 송신 데이터 모니터링용 메시지 타입 추가


# ---- 프로토콜 상수 ----
RX_HEADER = 0xAA  # Jetson -> STM32 송신 헤더
RX_FOOTER = 0x55  # Jetson -> STM32 송신 푸터
TX_HEADER = 0xBB  # STM32 -> Jetson 수신 헤더
TX_FOOTER = 0x55  # STM32 -> Jetson 수신 푸터
CMD_FRAME_LEN = 4
TELE_FRAME_LEN = 9
STEER_OFFSET = 70  # -70도 ~ +70도를 0 ~ 140으로 변환


class SpeedPIDController:
    """라즈베리파이 측 속도 PID 제어기 클래스"""

    def __init__(self, kp=0.5, ki=0.4, kd=0.008, max_duty=100.0, min_duty=0.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_duty = max_duty
        self.min_duty = min_duty

        self.target_speed = 0.0  # 목표 속도 (cm/s)
        self.integral_err = 0.0
        self.prev_err = 0.0
        self.last_time = time.time()

    def reset(self):
        self.integral_err = 0.0
        self.prev_err = 0.0
        self.last_time = time.time()

    def set_target(self, target_speed_cms: float):
        if self.target_speed == 0.0 and target_speed_cms > 0.0:
            self.reset()
        self.target_speed = max(0.0, float(target_speed_cms))

    def compute(self, current_speed_cms: float) -> int:
        """현재 속도 피드백을 받아 0~100% PWM Duty 산출"""
        if self.target_speed <= 0.0:
            self.reset()
            return 0

        now = time.time()
        dt = now - self.last_time
        if dt <= 0.0 or dt > 0.5:  # 패킷 누락/지연 시 안전 처리
            dt = 0.02
        self.last_time = now

        error = self.target_speed - current_speed_cms

        # P항
        p_term = self.kp * error

        # I항 (Anti-Windup 적용)
        self.integral_err += error * dt
        self.integral_err = max(-30.0, min(30.0, self.integral_err))
        i_term = self.ki * self.integral_err

        # D항
        d_term = self.kd * (error - self.prev_err) / dt
        self.prev_err = error

        # PID 보정값
        duty_out = p_term + i_term + d_term

        # 0 ~ 100% 범위 클램핑
        duty_clipped = int(max(self.min_duty, min(self.max_duty, duty_out)))
        return duty_clipped


class ControlNode(Node):

    def __init__(self):
        super().__init__('control_node')

        # 1. 파라미터 선언 (포트, 보레이트, PID 게인, 하드웨어 규격)
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('kp', 1.2)
        self.declare_parameter('ki', 0.8)
        self.declare_parameter('kd', 0.02)
        self.declare_parameter('enc_cpr', 1560.0)      # 1회전당 엔코더 펄스 수
        self.declare_parameter('wheel_dia_mm', 65.0)   # 바퀴 지름 (mm)

        self.port = self.get_parameter('port').value
        self.baud = self.get_parameter('baud').value
        init_kp = self.get_parameter('kp').value
        init_ki = self.get_parameter('ki').value
        init_kd = self.get_parameter('kd').value
        self.cpr = self.get_parameter('enc_cpr').value
        self.wheel_dia_mm = self.get_parameter('wheel_dia_mm').value
        self.wheel_circ_cm = (math.pi * self.wheel_dia_mm) / 10.0

        # 2. PID 제어기 초기화
        self.pid = SpeedPIDController(
            kp=init_kp,
            ki=init_ki,
            kd=init_kd,
        )

        # 3. 파라미터 실시간 동적 튜닝 콜백 등록
        self.add_on_set_parameters_callback(self.on_param_change)

        # 4. 상태 변수
        self.target_steer_deg = 0
        self.current_duty = 0
        self.last_tele_time = time.time()

        # 5. 시리얼 연결 초기화
        self.serial_lock = threading.Lock()
        self.ser = None
        self.open_serial()

        # 6. 토픽 구독 및 발행
        self.sub = self.create_subscription(
            VehicleCmd, '/vehicle_cmd', self.on_cmd, 10
        )
        self.tele_pub = self.create_publisher(Telemetry, '/telemetry', 10)
        
        # STM32로 실제 전송되는 [Duty, Steer] 모니터링용 퍼블리셔 추가
        self.cmd_pub = self.create_publisher(Int32MultiArray, '/sent_command', 10)

        # 7. 백그라운드 수신 스레드 시작
        self.rx_running = True
        self.rx_thread = threading.Thread(target=self.rx_loop, daemon=True)
        self.rx_thread.start()

        # 8. 초기 시작 파라미터 일괄 로깅 출력
        self.get_logger().info('=============================================')
        self.get_logger().info(' 제어 노드(Control Node) 초기화 완료')
        self.get_logger().info(f' - Serial Port : {self.port} @ {self.baud} bps')
        self.get_logger().info(f' - PID Gains   : Kp={self.pid.kp:.3f}, Ki={self.pid.ki:.3f}, Kd={self.pid.kd:.3f}')
        self.get_logger().info(f' - Hardware    : CPR={self.cpr}, Wheel={self.wheel_dia_mm}mm (둘레: {self.wheel_circ_cm:.2f}cm)')
        self.get_logger().info('=============================================')

    def on_param_change(self, params):
        """CLI나 rqt에서 파라미터 변경 시 실시간 반영 콜백"""
        for param in params:
            if param.name == 'kp':
                self.pid.kp = float(param.value)
                self.get_logger().info(f'[PID 갱신] Kp -> {self.pid.kp:.3f}')
            elif param.name == 'ki':
                self.pid.ki = float(param.value)
                self.get_logger().info(f'[PID 갱신] Ki -> {self.pid.ki:.3f}')
            elif param.name == 'kd':
                self.pid.kd = float(param.value)
                self.get_logger().info(f'[PID 갱신] Kd -> {self.pid.kd:.3f}')
        return SetParametersResult(successful=True)

    def open_serial(self):
        """시리얼 포트 안전 오픈"""
        with self.serial_lock:
            try:
                if self.ser and self.ser.is_open:
                    self.ser.close()

                self.ser = serial.Serial(self.port, self.baud, timeout=0.1)
                self.get_logger().info(
                    f'STM32 시리얼 연결 성공: {self.port} @ {self.baud}'
                )
                return True
            except serial.SerialException as e:
                self.get_logger().warn(f'시리얼 연결 실패 ({self.port}): {e}')
                self.ser = None
                return False

    # ---- 상위 노드(/vehicle_cmd) 명령 수신 ----
    def on_cmd(self, msg: VehicleCmd):
        """상위 노드로부터 목표 속도 및 목표 조향각(deg) 수신"""
        self.target_steer_deg = int(max(-70, min(70, msg.steering_deg)))

        if msg.speed_mode == 1:
            target_cms = 20.0
        elif msg.speed_mode == 2:
            target_cms = 40.0
        elif msg.speed_mode == 3:
            target_cms = 60.0
        else:
            target_cms = 0.0

        self.pid.set_target(target_cms)

    # ---- STM32로 4바이트 명령 패킷 송신 ----
    def send_command(self, duty: int, steer_deg: int):
        """STM32로 제어 패킷 전송: [0xAA, Duty(0~100), Steer+70, 0x55]"""
        clamped_duty = max(0, min(100, int(duty)))
        clamped_steer = max(-70, min(70, int(steer_deg)))
        
        duty_byte = clamped_duty & 0xFF
        steer_byte = (clamped_steer + STEER_OFFSET) & 0xFF

        frame = bytes([RX_HEADER, duty_byte, steer_byte, RX_FOOTER])

        # 1. STM32로 UART 송신
        with self.serial_lock:
            if self.ser and self.ser.is_open:
                try:
                    self.ser.write(frame)
                except serial.SerialException as e:
                    self.get_logger().error(f'UART 송신 실패: {e}')
                    self.ser.close()
                    self.ser = None

        # 2. /sent_command 토픽 발행
        if rclpy.ok():
            try:
                cmd_msg = Int32MultiArray()
                cmd_msg.data = [clamped_duty, clamped_steer]
                self.cmd_pub.publish(cmd_msg)
            except Exception:
                pass

    # ---- STM32 수신 및 PID 연산 루프 (별도 스레드) ----
    def rx_loop(self):
        buf = bytearray()
        while self.rx_running:
            if self.ser is None or not self.ser.is_open:
                time.sleep(1.0)
                self.open_serial()
                continue

            try:
                with self.serial_lock:
                    in_wait = self.ser.in_waiting if self.ser else 0
                    data = self.ser.read(in_wait) if in_wait > 0 else None

                if data:
                    buf.extend(data)
                else:
                    time.sleep(0.002)
                    continue
            except serial.SerialException as e:
                self.get_logger().error(f'시리얼 수신 오류: {e}')
                with self.serial_lock:
                    if self.ser:
                        self.ser.close()
                    self.ser = None
                continue

            # 텔레메트리 프레임 파싱 동기화
            while len(buf) >= TELE_FRAME_LEN:
                if buf[0] != TX_HEADER:
                    buf.pop(0)
                    continue

                if buf[TELE_FRAME_LEN - 1] != TX_FOOTER:
                    buf.pop(0)
                    continue

                frame = buf[:TELE_FRAME_LEN]
                self.process_telemetry(frame)
                del buf[:TELE_FRAME_LEN]

    def process_telemetry(self, frame: bytearray):
        """STM32 텔레메트리 파싱 -> PID 연산 -> 피드백 토픽 발행"""
        now = time.time()
        dt = now - self.last_tele_time
        self.last_tele_time = now
        if dt <= 0.0 or dt > 0.5:
            dt = 0.02

        # 1. 텔레메트리 데이터 언팩
        steer_deg = int(frame[1] - STEER_OFFSET)
        left_delta = int(struct.unpack('>h', frame[2:4])[0])
        right_delta = int(struct.unpack('>h', frame[4:6])[0])
        dist_cm = int(struct.unpack('>H', frame[6:8])[0])

        # 2. 현재 실시간 속도(cm/s) 계산
        measured_delta = right_delta
        current_speed_cms = ((measured_delta / self.cpr) * self.wheel_circ_cm) / dt

        # 3. PID 제어기로 PWM Duty 연산
        next_duty = self.pid.compute(current_speed_cms)

        # 4. STM32로 다음 제어 패킷 즉각 송신 (여기서 /sent_command 토픽도 발행됩니다)
        self.send_command(next_duty, self.target_steer_deg)

        # 5. /telemetry 토픽 발행
        msg = Telemetry()
        msg.steer_deg = steer_deg
        msg.left_delta = left_delta
        msg.right_delta = right_delta
        msg.dist_cm = dist_cm
        self.tele_pub.publish(msg)

    def destroy_node(self):
        self.rx_running = False
        if hasattr(self, 'rx_thread') and self.rx_thread.is_alive():
            self.rx_thread.join(timeout=1.0)

        # 비상 정지 송신
        self.send_command(0, 0)
        with self.serial_lock:
            if self.ser and self.ser.is_open:
                try:
                    self.ser.close()
                except Exception:
                    pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()