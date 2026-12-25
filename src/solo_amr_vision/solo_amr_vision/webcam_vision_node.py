"""Fixed webcam YOLO26n node (supports ROS image topic, USB device, or IP-cam URL)."""

from typing import Optional

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray

from solo_amr_vision.vision_utils import (
    DetectorBackend,
    UltralyticsDetector,
    build_detection_2d_array,
    resolve_weight_path,
    select_target_detections,
)


class WebcamVisionNode(Node):
    """Detects RC cars on fixed overhead/side webcam and publishes /webcam/detections."""

    def __init__(self, detector: Optional[DetectorBackend] = None) -> None:
        super().__init__('webcam_vision_node')

        self.declare_parameter('use_ros_topic', True)
        self.declare_parameter('image_topic', '/webcam/image_raw')
        self.declare_parameter('video_source', '/dev/video2')
        self.declare_parameter('fps', 15.0)
        self.declare_parameter('model_path', resolve_weight_path('webcam_yolo26n.pt'))
        self.declare_parameter('target_classes', ['rc_car', 'car'])
        self.declare_parameter('ignore_classes', ['dummy'])
        self.declare_parameter('conf_threshold', 0.70)
        self.declare_parameter('detections_topic', '/webcam/detections')
        self.declare_parameter('debug_image_topic', '/webcam/debug_image')

        self.target_classes = list(self.get_parameter('target_classes').value)
        self.ignore_classes = list(self.get_parameter('ignore_classes').value)
        self.conf_threshold = float(self.get_parameter('conf_threshold').value)

        if detector is not None:
            self.detector = detector
        else:
            model_path = str(self.get_parameter('model_path').value)
            self.get_logger().info(f'Loading webcam YOLO model: {model_path}')
            self.detector = UltralyticsDetector(model_path=model_path, tracker_cfg='')

        self.bridge = CvBridge()
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.pub_det = self.create_publisher(
            Detection2DArray,
            str(self.get_parameter('detections_topic').value),
            reliable_qos,
        )
        self.pub_debug = self.create_publisher(
            Image,
            str(self.get_parameter('debug_image_topic').value),
            sensor_qos,
        )

        self.cap: Optional[cv2.VideoCapture] = None
        if bool(self.get_parameter('use_ros_topic').value):
            topic = str(self.get_parameter('image_topic').value)
            self.create_subscription(Image, topic, self._on_image, sensor_qos)
            self.get_logger().info(f'webcam_vision_node subscribing to {topic}')
        else:
            src = str(self.get_parameter('video_source').value)
            source_arg = int(src) if src.isdigit() else src
            self.cap = cv2.VideoCapture(source_arg)
            period = 1.0 / max(1.0, float(self.get_parameter('fps').value))
            self.create_timer(period, self._on_timer)
            self.get_logger().info(f'webcam_vision_node capturing from {src}')

    def _on_image(self, msg: Image) -> None:
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        self._process_frame(bgr, msg.header.stamp, msg.header.frame_id or 'webcam_frame')

    def _on_timer(self) -> None:
        if self.cap is None or not self.cap.isOpened():
            return
        ok, frame = self.cap.read()
        if not ok:
            return
        self._process_frame(frame, self.get_clock().now().to_msg(), 'webcam_frame')

    def _process_frame(self, bgr, stamp, frame_id: str) -> None:
        raw = self.detector.detect(bgr, self.conf_threshold)
        targets, _, _ = select_target_detections(
            raw, target_classes=self.target_classes, ignore_classes=self.ignore_classes
        )
        self.pub_det.publish(build_detection_2d_array(targets, stamp, frame_id))

        vis = bgr.copy()
        for det in targets:
            cv2.rectangle(
                vis,
                (int(det.x1), int(det.y1)),
                (int(det.x2), int(det.y2)),
                (0, 255, 0),
                2,
            )
            cv2.putText(
                vis,
                f'{det.class_name} {det.confidence:.2f}',
                (int(det.x1), max(16, int(det.y1) - 6)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 255, 0),
                2,
            )
        dbg = self.bridge.cv2_to_imgmsg(vis, encoding='bgr8')
        dbg.header.stamp = stamp
        dbg.header.frame_id = frame_id
        self.pub_debug.publish(dbg)

    def destroy_node(self) -> bool:
        if self.cap is not None:
            self.cap.release()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WebcamVisionNode()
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
