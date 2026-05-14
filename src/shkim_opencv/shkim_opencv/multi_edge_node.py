import os
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np


PANEL_W = 480
PANEL_H = 360

LABELS = ['Raw', 'Sobel', 'Canny', 'Laplacian(LoG)', 'Scharr', 'Prewitt']
GRID_W = PANEL_W * 3
GRID_H = PANEL_H * 2


def _find_video_device(preferred_index):
    if os.path.exists(f'/dev/video{preferred_index}'):
        return preferred_index
    for i in range(8):
        if os.path.exists(f'/dev/video{i}'):
            return i
    return None


class MultiEdgeNode(Node):
    def __init__(self):
        super().__init__('multi_edge_node')

        self.declare_parameter('device_index',     0)
        self.declare_parameter('frame_rate',       30.0)
        self.declare_parameter('width',            640)
        self.declare_parameter('height',           480)
        self.declare_parameter('sobel_ksize',      3)
        self.declare_parameter('canny_threshold1', 50.0)
        self.declare_parameter('canny_threshold2', 150.0)
        self.declare_parameter('laplacian_ksize',  3)

        self.preferred_index = self.get_parameter('device_index').value
        self.frame_rate      = self.get_parameter('frame_rate').value
        self.width           = self.get_parameter('width').value
        self.height          = self.get_parameter('height').value
        self.sobel_ksize     = self.get_parameter('sobel_ksize').value
        self.canny_t1        = float(self.get_parameter('canny_threshold1').value)
        self.canny_t2        = float(self.get_parameter('canny_threshold2').value)
        self.lap_ksize       = self.get_parameter('laplacian_ksize').value

        image_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self.pubs = {
            'sobel':     self.create_publisher(Image, 'edge/sobel',     image_qos),
            'canny':     self.create_publisher(Image, 'edge/canny',     image_qos),
            'laplacian': self.create_publisher(Image, 'edge/laplacian', image_qos),
            'scharr':    self.create_publisher(Image, 'edge/scharr',    image_qos),
            'prewitt':   self.create_publisher(Image, 'edge/prewitt',   image_qos),
        }

        self.bridge  = CvBridge()
        self.cap     = None
        self._quit   = False
        self.fps_buf = {label: deque(maxlen=30) for label in LABELS}

        self.add_on_set_parameters_callback(self._param_cb)
        self.create_timer(2.0,                   self._reconnect_cb)
        self.create_timer(1.0 / self.frame_rate, self._frame_cb)

        cv2.namedWindow('Edge Detection Comparison', cv2.WINDOW_NORMAL)
        cv2.resizeWindow('Edge Detection Comparison', GRID_W // 2, GRID_H // 2)

        self._open_camera()

    def _param_cb(self, params):
        for p in params:
            if p.name == 'sobel_ksize':
                self.sobel_ksize = int(p.value)
            elif p.name == 'canny_threshold1':
                self.canny_t1 = float(p.value)
            elif p.name == 'canny_threshold2':
                self.canny_t2 = float(p.value)
            elif p.name == 'laplacian_ksize':
                self.lap_ksize = int(p.value)
        return SetParametersResult(successful=True)

    def _open_camera(self):
        idx = _find_video_device(self.preferred_index)
        if idx is None:
            self.get_logger().warn('카메라 없음 — usbipd attach 확인')
            return
        cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH,  self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS,          self.frame_rate)
        if not cap.isOpened():
            cap.release()
            self.get_logger().warn(f'/dev/video{idx} 열기 실패')
            return
        self.get_logger().info(
            f'/dev/video{idx} 연결 — '
            f'{int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x'
            f'{int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))} @ '
            f'{cap.get(cv2.CAP_PROP_FPS):.0f}fps'
        )
        self.cap = cap

    def _reconnect_cb(self):
        if self.cap is None:
            self._open_camera()

    def _fps(self, label):
        buf = self.fps_buf[label]
        if len(buf) < 2:
            return 0.0
        return (len(buf) - 1) / (buf[-1] - buf[0])

    def _make_panel(self, img_bgr, label):
        panel = cv2.resize(img_bgr, (PANEL_W, PANEL_H))
        text = f'{label}  {self._fps(label):.1f} fps'
        (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.65, 2)
        cv2.rectangle(panel, (0, 0), (tw + 12, th + 12), (0, 0, 0), -1)
        cv2.putText(panel, text, (6, th + 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)
        return panel

    def _frame_cb(self):
        if self.cap is None:
            return

        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warn('프레임 실패 — 재연결 대기')
            self.cap.release()
            self.cap = None
            return

        now   = time.monotonic()
        stamp = self.get_clock().now().to_msg()
        gray  = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # Sobel: 1차 미분 x/y 합산
        sx    = cv2.Sobel(gray, cv2.CV_64F, 1, 0, ksize=self.sobel_ksize)
        sy    = cv2.Sobel(gray, cv2.CV_64F, 0, 1, ksize=self.sobel_ksize)
        sobel = np.uint8(np.clip(cv2.magnitude(sx, sy), 0, 255))

        # Canny: 다단계 처리, 얇고 명확한 edge
        canny = cv2.Canny(gray, self.canny_t1, self.canny_t2)

        # Laplacian of Gaussian: 2차 미분, Gaussian blur 선처리
        blurred   = cv2.GaussianBlur(gray, (5, 5), 0)
        lap_raw   = cv2.Laplacian(blurred, cv2.CV_64F, ksize=self.lap_ksize)
        laplacian = np.uint8(np.clip(np.abs(lap_raw), 0, 255))

        # Scharr: Sobel보다 회전 대칭성 높음
        schx   = cv2.Scharr(gray, cv2.CV_64F, 1, 0)
        schy   = cv2.Scharr(gray, cv2.CV_64F, 0, 1)
        scharr = np.uint8(np.clip(cv2.magnitude(schx, schy), 0, 255))

        # Prewitt: OpenCV 내장 없음 — 균등 가중치 3x3 커널 직접 정의
        kx      = np.array([[-1, 0, 1], [-1, 0, 1], [-1, 0, 1]], dtype=np.float32)
        ky      = np.array([[-1,-1,-1], [ 0, 0, 0], [ 1, 1, 1]], dtype=np.float32)
        px      = cv2.filter2D(gray, cv2.CV_32F, kx)
        py      = cv2.filter2D(gray, cv2.CV_32F, ky)
        prewitt = np.uint8(np.clip(cv2.magnitude(px, py), 0, 255))

        # ROS 토픽 publish (edge 5종만)
        def _pub(key, mono):
            msg = self.bridge.cv2_to_imgmsg(mono, encoding='mono8')
            msg.header.stamp = stamp
            self.pubs[key].publish(msg)

        _pub('sobel',     sobel)
        _pub('canny',     canny)
        _pub('laplacian', laplacian)
        _pub('scharr',    scharr)
        _pub('prewitt',   prewitt)

        # 로컬 FPS 갱신
        images = [frame,
                  cv2.cvtColor(sobel,     cv2.COLOR_GRAY2BGR),
                  cv2.cvtColor(canny,     cv2.COLOR_GRAY2BGR),
                  cv2.cvtColor(laplacian, cv2.COLOR_GRAY2BGR),
                  cv2.cvtColor(scharr,    cv2.COLOR_GRAY2BGR),
                  cv2.cvtColor(prewitt,   cv2.COLOR_GRAY2BGR)]

        for label in LABELS:
            self.fps_buf[label].append(now)

        # 2x3 그리드 합성 후 표시
        panels = [self._make_panel(img, lbl) for img, lbl in zip(images, LABELS)]
        grid   = np.vstack([np.hstack(panels[:3]), np.hstack(panels[3:])])

        cv2.imshow('Edge Detection Comparison', grid)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            self._quit = True

    def destroy_node(self):
        if self.cap is not None:
            self.cap.release()
        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MultiEdgeNode()
    try:
        while rclpy.ok() and not node._quit:
            rclpy.spin_once(node, timeout_sec=0.033)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
