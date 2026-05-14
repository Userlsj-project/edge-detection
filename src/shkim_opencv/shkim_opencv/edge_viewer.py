import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np


PANEL_W = 480
PANEL_H = 360

TOPICS = [
    ('camera/image_raw', 'bgr8',  'Raw'),
    ('edge/sobel',       'mono8', 'Sobel'),
    ('edge/canny',       'mono8', 'Canny'),
    ('edge/laplacian',   'mono8', 'Laplacian(LoG)'),
    ('edge/scharr',      'mono8', 'Scharr'),
    ('edge/prewitt',     'mono8', 'Prewitt'),
]

GRID_W = PANEL_W * 3
GRID_H = PANEL_H * 2


class EdgeViewer(Node):
    def __init__(self):
        super().__init__('edge_viewer_node')

        image_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self.bridge  = CvBridge()
        self.latest  = {t: None             for t, _, _ in TOPICS}
        self.fps_buf = {t: deque(maxlen=30) for t, _, _ in TOPICS}
        self._quit   = False

        for topic, encoding, _ in TOPICS:
            self.create_subscription(
                Image, topic,
                lambda msg, t=topic, e=encoding: self._cb(msg, t, e),
                image_qos,
            )

        cv2.namedWindow('Edge Detection Comparison', cv2.WINDOW_NORMAL)
        cv2.resizeWindow('Edge Detection Comparison', GRID_W // 2, GRID_H // 2)

        self.create_timer(1.0 / 30.0, self._display_cb)

    def _cb(self, msg, topic, encoding):
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding=encoding)
        if encoding == 'mono8':
            img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
        self.latest[topic] = img
        self.fps_buf[topic].append(time.monotonic())

    def _fps(self, topic):
        buf = self.fps_buf[topic]
        if len(buf) < 2:
            return 0.0
        return (len(buf) - 1) / (buf[-1] - buf[0])

    def _make_panel(self, topic, label):
        img = self.latest[topic]
        if img is None:
            panel = np.zeros((PANEL_H, PANEL_W, 3), dtype=np.uint8)
            cv2.putText(panel, 'Waiting...', (10, PANEL_H // 2),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (80, 80, 80), 2)
        else:
            panel = cv2.resize(img, (PANEL_W, PANEL_H))

        text = f'{label}  {self._fps(topic):.1f} fps'
        (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.65, 2)
        cv2.rectangle(panel, (0, 0), (tw + 12, th + 12), (0, 0, 0), -1)
        cv2.putText(panel, text, (6, th + 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)
        return panel

    def _display_cb(self):
        panels = [self._make_panel(t, l) for t, _, l in TOPICS]
        grid   = np.vstack([np.hstack(panels[:3]), np.hstack(panels[3:])])

        cv2.imshow('Edge Detection Comparison', grid)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            self._quit = True

    def destroy_node(self):
        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = EdgeViewer()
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
