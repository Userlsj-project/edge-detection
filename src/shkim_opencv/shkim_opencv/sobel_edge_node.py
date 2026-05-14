import os
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np


def _find_video_device(preferred_index):
    """preferred_index 먼저 시도, 없으면 /dev/video* 중 첫 번째 반환."""
    if os.path.exists(f'/dev/video{preferred_index}'):
        return preferred_index
    for i in range(8):
        if os.path.exists(f'/dev/video{i}'):
            return i
    return None


class SobelEdgeNode(Node):
    def __init__(self):
        super().__init__('sobel_edge_node')

        self.declare_parameter('device_index', 0)
        self.declare_parameter('frame_rate', 30.0)
        self.declare_parameter('ksize', 3)
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)

        self.preferred_index = self.get_parameter('device_index').value
        self.frame_rate      = self.get_parameter('frame_rate').value
        self.ksize           = self.get_parameter('ksize').value
        self.width           = self.get_parameter('width').value
        self.height          = self.get_parameter('height').value

        image_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.pub_raw  = self.create_publisher(Image, 'camera/image_raw',  image_qos)
        self.pub_edge = self.create_publisher(Image, 'sobel/image_edge', image_qos)
        self.bridge   = CvBridge()
        self.cap      = None

        # 카메라 재연결: 2초마다 (30Hz 프레임 타이머와 분리)
        self.reconnect_timer = self.create_timer(2.0, self._reconnect_callback)
        # 프레임 캡처: frame_rate Hz
        self.frame_timer = self.create_timer(1.0 / self.frame_rate, self._frame_callback)

        self._open_camera()

    def _open_camera(self):
        idx = _find_video_device(self.preferred_index)
        if idx is None:
            self.get_logger().warn('카메라 장치 없음 — usbipd attach 확인')
            return

        cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, self.frame_rate)

        if not cap.isOpened():
            cap.release()
            self.get_logger().warn(f'/dev/video{idx} 열기 실패 — 재시도 대기')
            return

        actual_w   = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_h   = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        actual_fps = cap.get(cv2.CAP_PROP_FPS)
        self.get_logger().info(
            f'/dev/video{idx} 연결 성공 — {actual_w}x{actual_h} @ {actual_fps}fps [MJPG]'
        )
        self.cap = cap

    def _reconnect_callback(self):
        if self.cap is None:
            self._open_camera()

    def _frame_callback(self):
        if self.cap is None:
            return

        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warn('프레임 읽기 실패 — 재연결 대기')
            self.cap.release()
            self.cap = None
            return

        stamp = self.get_clock().now().to_msg()

        msg_raw = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg_raw.header.stamp = stamp
        self.pub_raw.publish(msg_raw)

        gray      = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        sobel_x   = cv2.Sobel(gray, cv2.CV_64F, dx=1, dy=0, ksize=self.ksize)
        sobel_y   = cv2.Sobel(gray, cv2.CV_64F, dx=0, dy=1, ksize=self.ksize)
        magnitude = cv2.magnitude(sobel_x, sobel_y)
        edge      = np.uint8(np.clip(magnitude, 0, 255))

        msg_edge = self.bridge.cv2_to_imgmsg(edge, encoding='mono8')
        msg_edge.header.stamp = stamp
        self.pub_edge.publish(msg_edge)

    def destroy_node(self):
        if self.cap is not None:
            self.cap.release()
            self.cap = None
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SobelEdgeNode()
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
