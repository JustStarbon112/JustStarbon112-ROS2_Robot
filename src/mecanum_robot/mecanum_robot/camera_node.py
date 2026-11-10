import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from .qos import CAMERA_QOS, SENSOR_QOS


class UsbCameraNode(Node):
    def __init__(self):
        super().__init__("usb_camera")
        self.declare_parameter("device", "/dev/video0")
        self.declare_parameter("width", 1280)
        self.declare_parameter("height", 720)
        self.declare_parameter("fps", 25.0)
        self.declare_parameter("frame_id", "camera_link")
        self.declare_parameter("publish_raw", False)
        self.declare_parameter("jpeg_quality", 75)
        # YUYV avoids the corrupt MJPEG packets seen on this USB camera.  The
        # node still publishes JPEG to ROS after receiving a complete frame.
        self.declare_parameter("capture_format", "YUYV")

        self.device = str(self.get_parameter("device").value)
        self.width = int(self.get_parameter("width").value)
        self.height = int(self.get_parameter("height").value)
        self.fps = float(self.get_parameter("fps").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.publish_raw = bool(self.get_parameter("publish_raw").value)
        self.jpeg_quality = int(self.get_parameter("jpeg_quality").value)
        self.capture_format = str(self.get_parameter("capture_format").value).upper()
        if self.capture_format not in {"YUYV", "MJPG"}:
            self.capture_format = "YUYV"
        self.configured_capture_format = self.capture_format
        self.bridge = CvBridge()
        self.image_pub = self.create_publisher(Image, "/camera/image_raw", SENSOR_QOS)
        self.compressed_pub = self.create_publisher(CompressedImage, "/camera/image_raw/compressed", CAMERA_QOS)
        self.info_pub = self.create_publisher(CameraInfo, "/camera/camera_info", SENSOR_QOS)
        self.capture = None
        self.last_open_attempt = 0.0
        self.read_failures = 0
        self.create_timer(1.0 / max(1.0, self.fps), self.capture_frame)

    def open_if_needed(self) -> bool:
        if self.capture is not None and self.capture.isOpened():
            return True
        if time.monotonic() - self.last_open_attempt < 2.0:
            return False
        self.last_open_attempt = time.monotonic()
        if self.capture is not None:
            self.capture.release()
        self.capture = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        fourcc_name = "MJPG" if self.capture_format == "MJPG" else "YUYV"
        self.capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc_name))
        self.capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        self.capture.set(cv2.CAP_PROP_FPS, self.fps)
        if not self.capture.isOpened():
            self.capture.release()
            self.capture = None
            self.get_logger().warning(f"Không mở được camera {self.device}", throttle_duration_sec=5.0)
            return False
        actual_w = int(self.capture.get(cv2.CAP_PROP_FRAME_WIDTH) or self.width)
        actual_h = int(self.capture.get(cv2.CAP_PROP_FRAME_HEIGHT) or self.height)
        actual_fps = self.capture.get(cv2.CAP_PROP_FPS)
        self.read_failures = 0
        self.get_logger().info(
            f"Camera đã mở: {self.device} ({actual_w}x{actual_h}@{actual_fps:g}, {fourcc_name})"
        )
        return True

    def capture_frame(self) -> None:
        if not self.open_if_needed():
            return
        ok, frame = self.capture.read()
        if not ok or frame is None or frame.size == 0:
            self.read_failures += 1
            self.get_logger().warning("Mất khung hình camera", throttle_duration_sec=2.0)
            # A transient USB read failure should not permanently kill the
            # stream. Re-open after a few consecutive failures.
            if self.read_failures >= 3:
                self.capture.release()
                self.capture = None
                if self.capture_format == "YUYV":
                    # Some UVC firmwares advertise YUYV but never deliver it
                    # at the requested mode. Fall back automatically instead
                    # of leaving the stream permanently frozen.
                    self.capture_format = "MJPG"
                    self.get_logger().warning(
                        "Camera không trả frame ở YUYV; chuyển tự động sang MJPG",
                        throttle_duration_sec=5.0,
                    )
            return
        self.read_failures = 0
        stamp = self.get_clock().now().to_msg()
        header_frame = self.frame_id
        if self.publish_raw:
            image = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
            image.header.stamp = stamp
            image.header.frame_id = header_frame
            self.image_pub.publish(image)
        ok, encoded = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
        if ok:
            compressed = CompressedImage()
            compressed.header.stamp = stamp
            compressed.header.frame_id = header_frame
            compressed.format = "jpeg"
            compressed.data = encoded.tobytes()
            self.compressed_pub.publish(compressed)

        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = header_frame
        info.width = frame.shape[1]
        info.height = frame.shape[0]
        # Intrinsics remain zero until a real calibration YAML is supplied.
        self.info_pub.publish(info)

    def destroy_node(self):
        if self.capture is not None:
            self.capture.release()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = UsbCameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
