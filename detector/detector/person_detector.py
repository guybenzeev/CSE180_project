"""Latest-frame ROS 2 person detection using a pretrained Ultralytics model."""

from concurrent.futures import ThreadPoolExecutor
import math
from pathlib import Path
import time

from detector.messages import image_to_bgr, make_detections
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import numpy as np
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray

TUNABLES = {
    'confidence_threshold': (0.5, lambda v: math.isfinite(v) and 0 < v <= 1),
    'max_inference_hz': (3.0, lambda v: math.isfinite(v) and 0 < v <= 60),
    'input_size': (640, lambda v: 32 <= v <= 1280 and v % 32 == 0),
}


class PersonDetector(Node):
    """Subscribe to RGB and publish completed detections with original headers."""

    def __init__(self):
        """Load the model once and set up bounded camera input and output queues."""
        super().__init__('person_detector')
        fixed = {
            'image_topic': '/rgbd_camera/image',
            'detection_topic': '/person_detections',
            'model': '~/.cache/cse180-detector/yolo11n.pt',
            'device': 'cpu',
            'cpu_threads': 2,
            'inference_worker': False,
            'publish_annotated': False,
            'annotated_topic': '/person_detections/image',
            'metrics_topic': '',
        }
        for name, default in fixed.items():
            self.declare_parameter(name, default, ParameterDescriptor(read_only=True))
        for name, (default, _) in TUNABLES.items():
            self.declare_parameter(name, default)
        self._check_tunables([self.get_parameter(name) for name in TUNABLES])
        self.add_on_set_parameters_callback(self._validate_parameters)
        self.device = self.get_parameter('device').value
        self.model = self._load_model()
        person_ids = [index for index, label in self.model.names.items() if label == 'person']
        if len(person_ids) != 1:
            raise ValueError('The selected detection model must expose exactly one person class')
        self.person_id = person_ids[0]

        self.latest = None
        self.pending = None
        self.last_start = -math.inf
        self.received = self.overwritten = self.processed = 0
        self.worker = None
        self._predict(np.zeros((240, 320, 3), dtype=np.uint8),
                      self.get_parameter('confidence_threshold').value,
                      self.get_parameter('input_size').value)
        if self.get_parameter('inference_worker').value:
            self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix='yolo')

        camera_qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                                reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, self.get_parameter('image_topic').value,
                                 self._on_image, camera_qos)
        self.detections = self.create_publisher(
            Detection2DArray, self.get_parameter('detection_topic').value, 5)
        self.annotated = None
        if self.get_parameter('publish_annotated').value:
            self.annotated = self.create_publisher(
                Image, self.get_parameter('annotated_topic').value, camera_qos)
        metrics_topic = self.get_parameter('metrics_topic').value
        self.metrics = (self.create_publisher(DiagnosticArray, metrics_topic, 10)
                        if metrics_topic else None)
        # A steady clock keeps the wall-time CPU budget independent of Gazebo's real-time factor.
        self.create_timer(.01, self._process_latest, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'Person detector ready on {self.device} (class {self.person_id})')

    @staticmethod
    def _check_tunables(parameters):
        for parameter in parameters:
            if parameter.name in TUNABLES:
                _, valid = TUNABLES[parameter.name]
                if not valid(parameter.value):
                    raise ValueError(f'Invalid {parameter.name}: {parameter.value}')

    def _validate_parameters(self, parameters):
        try:
            self._check_tunables(parameters)
        except (ValueError, TypeError) as error:
            return SetParametersResult(successful=False, reason=str(error))
        return SetParametersResult(successful=True)

    def _load_model(self):
        from ultralytics import YOLO
        import torch

        threads = self.get_parameter('cpu_threads').value
        if threads < 1:
            raise ValueError('cpu_threads must be positive')
        if self.device == 'cpu':
            torch.set_num_threads(threads)
        weights = Path(self.get_parameter('model').value).expanduser()
        if not weights.is_file():
            raise FileNotFoundError(
                f'Weights not found: {weights}. See detector setup in README.md',
            )
        self.get_logger().info(f'Loading {weights}')
        return YOLO(str(weights), task='detect')

    def _predict(self, bgr, confidence, size):
        return self.model.predict(
            bgr, classes=[self.person_id], conf=confidence,
            imgsz=size, device=self.device,
            verbose=False, save=False,
        )[0]

    def _on_image(self, image):
        self.received += 1
        self.overwritten += self.latest is not None
        self.latest = (image, time.monotonic())

    def _process_latest(self):
        now = time.monotonic()
        if self.pending is not None:
            if not self.pending.done():
                return
            pending, self.pending = self.pending, None
            self._complete(pending.result)
        period = 1 / self.get_parameter('max_inference_hz').value
        if self.latest is None or now - self.last_start < period:
            return
        frame, self.latest = self.latest, None
        self.last_start = now
        confidence = self.get_parameter('confidence_threshold').value
        size = self.get_parameter('input_size').value
        if self.worker:
            self.pending = self.worker.submit(self._infer, frame, confidence, size)
        else:
            self._complete(lambda: self._infer(frame, confidence, size))

    def _infer(self, frame, confidence, size):
        image, received = frame
        started = time.monotonic()
        bgr = image_to_bgr(image)
        inference_started = time.monotonic()
        result = self._predict(bgr, confidence, size)
        elapsed_ms = 1000 * (time.monotonic() - inference_started)
        if result.orig_shape != (image.height, image.width):
            raise ValueError(f'Model returned unexpected original shape {result.orig_shape}')
        # Ultralytics has already undone resize and letterbox padding for xyxy.
        predictions = result.boxes.data.cpu().numpy() if result.boxes is not None else []
        output = make_detections(image, predictions, self.person_id, confidence)
        return (image, bgr, output, elapsed_ms, started, received, size, confidence)

    def _complete(self, result):
        try:
            image, bgr, output, elapsed_ms, started, received, size, confidence = result()
        except (ValueError, RuntimeError) as error:
            self.get_logger().error(f'Frame processing failed: {error}', throttle_duration_sec=2.0)
            return
        if not self.context.ok():
            return
        self.detections.publish(output)
        self.processed += 1
        if self.metrics:
            self._publish_metrics(image, elapsed_ms, 1000 * (time.monotonic() - started),
                                  1000 * (started - received), size, confidence)
        if self.annotated and self.annotated.get_subscription_count():
            self._publish_annotation(image, bgr, output)

    def destroy_node(self):
        """Join any in-flight inference before destroying ROS publishers."""
        if self.worker:
            self.worker.shutdown(wait=True)
        return super().destroy_node()

    def _publish_metrics(self, image, inference_ms, processing_ms, queue_ms, size, confidence):
        stamp = image.header.stamp
        age_ns = self.get_clock().now().nanoseconds - (stamp.sec * 1_000_000_000 + stamp.nanosec)
        fields = {
            'inference_ms': inference_ms,
            'processing_ms': processing_ms,
            'processed': self.processed,
            'received': self.received,
            'overwritten': self.overwritten,
            'input_size': size,
            'confidence_threshold': confidence,
            'queue_ms': queue_ms,
            'acquisition_to_publish_ms': age_ns / 1e6,
        }
        status = DiagnosticStatus(level=DiagnosticStatus.OK, name='person_detector/frame',
                                  message='Completed inference', hardware_id=self.device)
        status.values = [KeyValue(key=key, value=str(value)) for key, value in fields.items()]
        self.metrics.publish(DiagnosticArray(header=image.header, status=[status]))

    def _publish_annotation(self, image, bgr, output):
        import cv2

        canvas = bgr.copy()
        for detection in output.detections:
            box = detection.bbox
            x, y = box.center.position.x, box.center.position.y
            left, right = int(x - box.size_x / 2), int(x + box.size_x / 2)
            top, bottom = int(y - box.size_y / 2), int(y + box.size_y / 2)
            score = detection.results[0].hypothesis.score
            cv2.rectangle(canvas, (left, top), (right, bottom), (70, 240, 100), 1)
            cv2.putText(canvas, f'person {score:.2f}', (left, max(9, top - 2)),
                        cv2.FONT_HERSHEY_SIMPLEX, .35, (70, 240, 100), 1)
        self.annotated.publish(Image(
            header=image.header, height=image.height, width=image.width, encoding='bgr8',
            step=3 * image.width, data=canvas.tobytes(),
        ))


def main(args=None):
    """Run the standalone detector until shutdown."""
    rclpy.init(args=args)
    node = None
    try:
        node = PersonDetector()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except rclpy_implementation.RCLError:
        if rclpy.ok():
            raise
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
