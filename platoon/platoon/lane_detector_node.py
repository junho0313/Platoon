import warnings
import os
import sys
import threading
import time
import numpy as np
import cv2

# numpy.polyfit 계산 시 발생하는 RankWarning 경고 메시지 출력 안 함
warnings.simplefilter('ignore', np.RankWarning)

# libcamera 로그 차단
os.environ["LIBCAMERA_LOG_LEVELS"] = "3"

import rclpy
from rclpy.node import Node
from picamera2 import Picamera2
from flask import Flask, Response

# 커스텀 메세지 
from platoon_interfaces.msg import LaneInfo

# Flask 앱 생성 및 로그 최소화
app = Flask(__name__)
import logging
log = logging.getLogger('werkzeug')
log.setLevel(logging.ERROR)


class LaneDetectorNode(Node):
    def __init__(self):
        super().__init__('lane_detector_node')

        # 프로그램 실행 상태 플래그 (스레드 종료용)
        self.is_running = True

        # -------------------------------------------------------------
        # ROS 2 퍼블리셔 설정
        # -------------------------------------------------------------
        self.lane_info_pub = self.create_publisher(LaneInfo, 'lane_info', 10)

        # 웹 스트리밍용 인코딩 데이터 공유 변수 및 스레드 락
        self.latest_jpg_bytes = None
        self.frame_lock = threading.Lock()

        # -------------------------------------------------------------
        # 0. 캘리브레이션 데이터 로드 및 고속 remap 사전 연산
        # -------------------------------------------------------------
        PARAM_FILE = "camera_params.npz"

        if not os.path.exists(PARAM_FILE):
            self.get_logger().error(f"'{PARAM_FILE}' 파일을 찾을 수 없습니다.")
            sys.exit(1)

        try:
            calib_data = np.load(PARAM_FILE)
            mtx = calib_data["mtx"]
            dist = calib_data["dist"]

            self.map_x, self.map_y = cv2.initUndistortRectifyMap(
                mtx, dist, None, mtx, (640, 480), cv2.CV_16SC2
            )
            self.get_logger().info("왜곡 보정 고속 매핑 테이블 빌드 완료!")
        except Exception as e:
            self.get_logger().error(f"설정 실패: {e}")
            sys.exit(1)

        # -------------------------------------------------------------
        # 1. Picamera2 설정
        # -------------------------------------------------------------
        self.picam2 = Picamera2()
        config = self.picam2.create_preview_configuration(
            main={"size": (640, 480), "format": "RGB888"},
            sensor={"output_size": (1640, 1232)}
        )
        self.picam2.configure(config)
        self.picam2.start()
        time.sleep(1)

        self.picam2.set_controls({"AwbMode": 0})

        # -------------------------------------------------------------
        # 2. Flask 웹 서버 데몬 스레드 구동
        # -------------------------------------------------------------
        self.setup_web_routes()
        self.web_thread = threading.Thread(target=self.run_web_server, daemon=True)
        self.web_thread.start()
        self.get_logger().info("웹 모니터링 서버가 5000번 포트에서 시작되었습니다.")

        # 타이머 설정 (약 30 FPS 타겟)
        self.timer = self.create_timer(0.033, self.timer_callback)
        self.get_logger().info("차선 정보 전송 ROS 2 노드가 시작되었습니다.")

    # -------------------------------------------------------------
    # 웹 서버 관련 메서드
    # -------------------------------------------------------------
    def setup_web_routes(self):
        @app.route('/')
        def index():
            return """
            <!DOCTYPE html>
            <html lang="ko">
            <head>
                <meta charset="UTF-8">
                <title>IMX219 Canny Edge Stream</title>
                <style>
                body { margin: 0; background: #222; display: flex; justify-content: center; align-items: center; height: 100vh; }
                img { width: 640px; height: 480px; object-fit: contain; border-radius: 8px; }
                </style>
            </head>
            <body><img src="/video_feed"></body>
            </html>
            """

        @app.route('/video_feed')
        def video_feed():
            return Response(self.generate_web_frames(), mimetype='multipart/x-mixed-replace; boundary=frame')

    def generate_web_frames(self):
        while self.is_running:
            with self.frame_lock:
                jpg_bytes = self.latest_jpg_bytes

            if jpg_bytes is None:
                time.sleep(0.01)
                continue

            yield (b'--frame\r\n'
                   b'Content-Type: image/jpeg\r\n\r\n' + jpg_bytes + b'\r\n')
            
            time.sleep(0.03)

    def run_web_server(self):
        app.run(host='0.0.0.0', port=5000, debug=False, use_reloader=False, threaded=True)

    # -------------------------------------------------------------
    # 차선 인식 영상처리 (lane_detected, is_branch 추가)
    # -------------------------------------------------------------
    def process_frame(self, img):
        H, W, _ = img.shape
        roi_top = H // 2

        # ROI(하단 절반) 영역만 자른 뒤 가우시안 블러 및 Canny 연산 수행
        roi_img = img[roi_top:, :]
        gray_roi = cv2.cvtColor(roi_img, cv2.COLOR_RGB2GRAY)
        blurred_roi = cv2.GaussianBlur(gray_roi, (5, 5), 0)
        edges_all = cv2.Canny(blurred_roi, 50, 150)

        display_img = cv2.cvtColor(edges_all, cv2.COLOR_GRAY2BGR)

        roi_edges = edges_all
        roi_H = roi_edges.shape[0]

        scan_height = 40
        leftx_base = W // 4
        rightx_base = (W // 4) * 3

        while scan_height <= roi_H:
            sample_zone = roi_edges[roi_H - scan_height:, :]
            histogram = np.sum(sample_zone, axis=0)
            midpoint = int(histogram.shape[0] / 2)

            if np.max(histogram[:midpoint]) > 100 and np.max(histogram[midpoint:]) > 100:
                left_hist = histogram[:midpoint]
                right_hist = histogram[midpoint:]

                left_candidates = np.where(left_hist > 100)[0]
                if len(left_candidates):
                    leftx_base = left_candidates[np.argmax(left_candidates)]

                right_candidates = np.where(right_hist > 100)[0]
                if len(right_candidates):
                    right_candidates += midpoint
                    rightx_base = right_candidates[np.argmin(abs(right_candidates - midpoint))]

                break
            scan_height += 30

        nwindows = 9
        window_height = int(roi_edges.shape[0] / nwindows)

        nonzero = roi_edges.nonzero()
        nonzeroy = np.array(nonzero[0])
        nonzerox = np.array(nonzero[1])

        leftx_current, rightx_current = leftx_base, rightx_base
        margin, minpix = 30, 20

        left_lane_inds, right_lane_inds = [], []
        left_centers, right_centers = [leftx_base], [rightx_base]

        for window in range(nwindows):
            win_y_low = roi_edges.shape[0] - (window + 1) * window_height
            win_y_high = roi_edges.shape[0] - window * window_height

            if window >= 2:
                left_slope_trend = left_centers[-1] - left_centers[-2]
                right_slope_trend = right_centers[-1] - right_centers[-2]
                leftx_current = int(left_centers[-1] + left_slope_trend * 0.8)
                rightx_current = int(right_centers[-1] + right_slope_trend * 0.8)

            win_xleft_low, win_xleft_high = leftx_current - margin, leftx_current + margin
            win_xright_low, win_xright_high = rightx_current - margin, rightx_current + margin

            cv2.rectangle(display_img, (win_xleft_low, win_y_low), (win_xleft_high, win_y_high), (0, 255, 0), 2)
            cv2.rectangle(display_img, (win_xright_low, win_y_low), (win_xright_high, win_y_high), (0, 255, 0), 2)

            good_left_inds = ((nonzeroy >= win_y_low) & (nonzeroy < win_y_high) &
                              (nonzerox >= win_xleft_low) & (nonzerox < win_xleft_high)).nonzero()[0]
            good_right_inds = ((nonzeroy >= win_y_low) & (nonzeroy < win_y_high) &
                               (nonzerox >= win_xright_low) & (nonzerox < win_xright_high)).nonzero()[0]

            left_lane_inds.append(good_left_inds)
            right_lane_inds.append(good_right_inds)

            if len(good_left_inds) > minpix:
                leftx_current = int(np.mean(nonzerox[good_left_inds]))
            left_centers.append(leftx_current)

            if len(good_right_inds) > minpix:
                rightx_current = int(np.mean(nonzerox[good_right_inds]))
            right_centers.append(rightx_current)

        try:
            left_lane_inds = np.concatenate(left_lane_inds)
            right_lane_inds = np.concatenate(right_lane_inds)
        except ValueError:
            pass

        leftx, lefty = nonzerox[left_lane_inds], nonzeroy[left_lane_inds]
        rightx, righty = nonzerox[right_lane_inds], nonzeroy[right_lane_inds]

        left_slope, right_slope = 0.0, 0.0
        left_style, right_style = LaneInfo.UNKNOWN, LaneInfo.UNKNOWN
        ploty = np.linspace(0, roi_edges.shape[0] - 1, roi_edges.shape[0])

        # -------------------------------------------------------------
        # 1) 차선 검출 여부 판단 (lane_detected)
        # -------------------------------------------------------------
        left_detected = len(leftx) > 50
        right_detected = len(rightx) > 50
        lane_detected = left_detected or right_detected
        
        if left_detected:
            left_fit = np.polyfit(lefty, leftx, 2)
            left_fitx = left_fit[0] * ploty**2 + left_fit[1] * ploty + left_fit[2]
            
            dy = float(lefty[-1] - lefty[0])
            dx = float(leftx[-1] - leftx[0])
            left_slope = (dx / dy) if dy != 0 else 0.0

            pts_left = np.vstack((left_fitx, ploty)).astype(np.int32).T
            cv2.polylines(display_img, [pts_left], False, (255, 0, 0), 3)

            y_span = np.max(lefty) - np.min(lefty)
            sorted_lefty = np.sort(lefty)
            y_gaps = sorted_lefty[1:] - sorted_lefty[:-1]
            max_gap = np.max(y_gaps) if len(y_gaps) > 0 else 0

            if y_span > (window_height * 6) and max_gap < (window_height * 0.8):
                left_style = LaneInfo.SOLID
            elif y_span > (window_height * 2):
                left_style = LaneInfo.DASHED

        if right_detected:
            right_fit = np.polyfit(righty, rightx, 2)
            right_fitx = right_fit[0] * ploty**2 + right_fit[1] * ploty + right_fit[2]
            
            dy = float(righty[-1] - righty[0])
            dx = float(rightx[-1] - rightx[0])
            right_slope = (dx / dy) if dy != 0 else 0.0

            pts_right = np.vstack((right_fitx, ploty)).astype(np.int32).T
            cv2.polylines(display_img, [pts_right], False, (0, 0, 255), 3)

            y_span = np.max(righty) - np.min(righty)
            sorted_righty = np.sort(righty)
            y_gaps = sorted_righty[1:] - sorted_righty[:-1]
            max_gap = np.max(y_gaps) if len(y_gaps) > 0 else 0

            if y_span > (window_height * 6) and max_gap < (window_height * 0.8):
                right_style = LaneInfo.SOLID
            elif y_span > (window_height * 2):
                right_style = LaneInfo.DASHED

        # -------------------------------------------------------------
        # 2) 분기점(Branch) 검출 로직 (is_branch)
        # -------------------------------------------------------------
        lane_width = rightx_base - leftx_base
        is_branch = False

        if left_detected and right_detected:
            if lane_width > (W * 0.65) or (abs(left_slope) > 2.0 and abs(right_slope) > 2.0):
                is_branch = True

        cv2.putText(display_img, f"Left Slope: {left_slope:.2f} ({left_style})", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        cv2.putText(display_img, f"Right Slope: {right_slope:.2f} ({right_style})", (10, 55), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

        if left_detected and right_detected:
            lane_center = int((leftx_base + rightx_base) / 2)
        elif left_detected:
            lane_center = int(leftx_base + (W // 4))
        elif right_detected:
            lane_center = int(rightx_base - (W // 4))
        else:
            lane_center = W // 2

        offset = (W // 2) - lane_center if lane_detected else 0

        cv2.line(display_img, (W // 2, 0), (W // 2, 20), (0, 0, 255), 3)
        cv2.line(display_img, (lane_center, 0), (lane_center, 20), (255, 0, 0), 3)

        cv2.putText(display_img, f"Lane Center: {lane_center}", (10, 85), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        cv2.putText(display_img, f"Offset: {offset}", (10, 115), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        
        branch_str = "BRANCH!" if is_branch else "Normal"
        cv2.putText(display_img, f"Status: {branch_str}", (10, 145), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255) if is_branch else (0, 255, 0), 2)

        # -------------------------------------------------------------
        # LaneInfo 메세지 생성
        # -------------------------------------------------------------
        lane_info = LaneInfo()

        lane_info.offset = int(offset)
        lane_info.lane_detected = bool(lane_detected)
        lane_info.is_branch = bool(is_branch)

        lane_info.left_style = int(left_style)
        lane_info.right_style = int(right_style)

        lane_info.left_slope = float(left_slope)
        lane_info.right_slope = float(right_slope)

        return display_img, lane_info

    # -------------------------------------------------------------
    # ROS 2 타이머 콜백
    # -------------------------------------------------------------
    def timer_callback(self):
        if not self.is_running:
            return

        raw_frame = self.picam2.capture_array("main")
        
        undistorted_frame = cv2.remap(raw_frame, self.map_x, self.map_y, interpolation=cv2.INTER_LINEAR)

        # 1. 영상 처리 및 메시지 생성
        processed_img, lane_info = self.process_frame(undistorted_frame)

        # 2. 웹 디스플레이용 이미지 미리 인코딩 및 메모리 공유
        ret, buffer = cv2.imencode('.jpg', processed_img, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        if ret:
            with self.frame_lock:
                self.latest_jpg_bytes = buffer.tobytes()

        # 3. ROS 2 메시지 발행
        self.lane_info_pub.publish(lane_info)

    # -------------------------------------------------------------
    # 노드 종료 시 자원 해제 루틴
    # -------------------------------------------------------------
    def destroy_node(self):
        self.get_logger().info("안전하게 종료 절차를 시작합니다...")
        self.is_running = False

        # 타이머 해제
        if hasattr(self, 'timer') and self.timer is not None:
            self.timer.destroy()

        # Picamera2 정리
        if hasattr(self, 'picam2') and self.picam2 is not None:
            try:
                self.picam2.stop()
                self.picam2.close()
                self.get_logger().info("Picamera2 자원이 정상 해제되었습니다.")
            except Exception as e:
                self.get_logger().error(f"Picamera2 해제 중 오류: {e}")

        # OpenCV 창 정리 (필요시)
        cv2.destroyAllWindows()

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LaneDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("사용자에 의해 중단 요청(Ctrl+C)이 들어왔습니다.")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()