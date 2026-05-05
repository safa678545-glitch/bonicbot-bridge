"""
Camera manager for robot camera streaming and control
"""

import base64
import time
from io import BytesIO

from roslibpy import Service, ServiceRequest, Topic

from .exceptions import BonicBotError

HAS_CV2 = False
HAS_PIL = False

try:
    import cv2
    import numpy as np

    HAS_CV2 = True
except ImportError:
    try:
        from PIL import Image
        import numpy as np

        HAS_PIL = True
    except ImportError:
        HAS_PIL = False

CAMERA_INFO_TOPIC = "/camera/camera_info"
COMPRESSED_IMAGE_TOPIC = "/camera/image_raw/compressed"
CAMERA_INFO_MESSAGE_TYPE = "sensor_msgs/CameraInfo"
COMPRESSED_IMAGE_MESSAGE_TYPE = "sensor_msgs/CompressedImage"
TRIGGER_SERVICE_TYPE = "std_srvs/Trigger"

START_CAMERA_SERVICE = "/robot/start_camera"
STOP_CAMERA_SERVICE = "/robot/stop_camera"

DEFAULT_CAMERA_INFO_WAIT_SECONDS = 0.3
DEFAULT_STREAM_THROTTLE_MS = 100
DEFAULT_IMAGE_WAIT_TIMEOUT_SECONDS = 5.0
IMAGE_POLL_INTERVAL_SECONDS = 0.1
DEFAULT_DISTORTION_MODEL = "plumb_bob"
RAW_IMAGE_DATA_TYPES = (list, bytes)


class CameraManager:
    def __init__(self, ros_client):
        """
        Initialize camera manager

        Args:
            ros_client: Connected roslibpy Ros instance
        """
        self.ros = ros_client

        # Camera topics
        self.image_sub = None
        self.info_sub = Topic(
            self.ros,
            CAMERA_INFO_TOPIC,
            CAMERA_INFO_MESSAGE_TYPE,
        )

        # Camera services
        self.start_camera_srv = Service(
            self.ros,
            START_CAMERA_SERVICE,
            TRIGGER_SERVICE_TYPE,
        )
        self.stop_camera_srv = Service(
            self.ros,
            STOP_CAMERA_SERVICE,
            TRIGGER_SERVICE_TYPE,
        )

        # Camera state
        self.latest_image = None
        self.camera_info = None
        self.is_streaming_active = False
        self.user_callback = None

        # Subscribe to camera info
        self.info_sub.subscribe(self._camera_info_callback)

        # Wait for camera info
        time.sleep(DEFAULT_CAMERA_INFO_WAIT_SECONDS)

    def _camera_info_callback(self, msg):
        """Update camera info"""
        self.camera_info = {
            "width": msg["width"],
            "height": msg["height"],
            "distortion_model": msg.get(
                "distortion_model",
                DEFAULT_DISTORTION_MODEL,
            ),
        }

    def _image_callback(self, msg):
        """
        Process incoming compressed image

        Args:
            msg: CompressedImage message from ROS
        """
        try:
            # Extract image data
            image_data = msg.get("data")

            if not image_data:
                return

            # Handle different data formats
            if isinstance(image_data, str):
                # Base64 encoded string
                image_bytes = base64.b64decode(image_data)
            elif isinstance(image_data, RAW_IMAGE_DATA_TYPES):
                # Raw byte array
                image_bytes = bytes(image_data)
            else:
                print(f"⚠️ Unknown image data type: {type(image_data)}")
                return

            # Decode image
            if HAS_CV2:
                # Use OpenCV to decode JPEG
                nparr = np.frombuffer(image_bytes, np.uint8)
                image = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
            elif HAS_PIL:
                # Use Pillow to decode JPEG
                pil_image = Image.open(BytesIO(image_bytes))
                image = np.array(pil_image)
            else:
                # No decoder available, store raw bytes
                image = image_bytes

            self.latest_image = image

            # Call user callback if provided
            if self.user_callback:
                try:
                    self.user_callback(image)
                except Exception as exc:
                    print(f"⚠️ Error in user callback: {exc}")

        except Exception as exc:
            print(f"❌ Error processing image: {exc}")

    def start_streaming(self, callback=None, throttle_ms=DEFAULT_STREAM_THROTTLE_MS):
        """
        Start camera streaming

        Args:
            callback: Optional callback function(image) called on each frame
            throttle_ms: Throttle rate in milliseconds (default: 100ms = 10 FPS)

        Returns:
            bool: True if streaming started successfully
        """
        if not HAS_CV2 and not HAS_PIL:
            raise BonicBotError(
                "No image library available. Please install opencv-python or Pillow:\n"
                "  pip install opencv-python\n"
                "  or\n"
                "  pip install Pillow"
            )

        try:
            # Store user callback
            self.user_callback = callback

            # Subscribe to compressed image topic
            if not self.image_sub:
                self.image_sub = Topic(
                    self.ros,
                    COMPRESSED_IMAGE_TOPIC,
                    COMPRESSED_IMAGE_MESSAGE_TYPE,
                    throttle_rate=throttle_ms,
                )
                self.image_sub.subscribe(self._image_callback)

            self.is_streaming_active = True
            print(f"📷 Camera streaming started (throttle: {throttle_ms}ms)")
            return True

        except Exception as exc:
            raise BonicBotError(f"Failed to start camera streaming: {str(exc)}")

    def stop_streaming(self):
        """
        Stop camera streaming

        Returns:
            bool: True if streaming stopped successfully
        """
        try:
            if self.image_sub:
                self.image_sub.unsubscribe()
                self.image_sub = None

            self.is_streaming_active = False
            self.user_callback = None
            print("🛑 Camera streaming stopped")
            return True

        except Exception as exc:
            print(f"⚠️ Error stopping camera stream: {exc}")
            return False

    def get_latest_image(self):
        """
        Get the most recent camera image

        Returns:
            numpy.ndarray: Image as numpy array (BGR format if using OpenCV)
                          or raw bytes if no decoder available
            None: If no image received yet
        """
        return self.latest_image

    def get_camera_info(self):
        """
        Get camera information

        Returns:
            dict: Camera metadata (width, height, distortion_model)
            None: If camera info not received yet
        """
        return self.camera_info

    def is_streaming(self):
        """
        Check if camera is actively streaming

        Returns:
            bool: True if streaming is active
        """
        return self.is_streaming_active

    def save_image(self, filepath):
        """
        Save the current image to file

        Args:
            filepath: Path to save image (e.g., 'robot_view.jpg')

        Returns:
            bool: True if image saved successfully
        """
        if self.latest_image is None:
            print("⚠️ No image available to save")
            return False

        try:
            if HAS_CV2:
                cv2.imwrite(filepath, self.latest_image)
            elif HAS_PIL:
                pil_image = Image.fromarray(self.latest_image)
                pil_image.save(filepath)
            else:
                # Save raw bytes
                with open(filepath, "wb") as file_obj:
                    file_obj.write(self.latest_image)

            print(f"💾 Image saved to: {filepath}")
            return True

        except Exception as exc:
            print(f"❌ Failed to save image: {exc}")
            return False

    def start_camera_service(self):
        """
        Start camera via ROS service

        Returns:
            bool: True if camera service started successfully
        """
        try:
            request = ServiceRequest()
            response = self.start_camera_srv.call(request)

            if not response["success"]:
                raise BonicBotError(f"Failed to start camera: {response['message']}")

            print("📷 Camera service started")
            return True

        except Exception as exc:
            raise BonicBotError(f"Camera service start failed: {str(exc)}")

    def stop_camera_service(self):
        """
        Stop camera via ROS service

        Returns:
            bool: True if camera service stopped successfully
        """
        try:
            request = ServiceRequest()
            response = self.stop_camera_srv.call(request)

            if not response["success"]:
                raise BonicBotError(f"Failed to stop camera: {response['message']}")

            print("🛑 Camera service stopped")
            return True

        except Exception as exc:
            raise BonicBotError(f"Camera service stop failed: {str(exc)}")

    def wait_for_image(self, timeout=DEFAULT_IMAGE_WAIT_TIMEOUT_SECONDS):
        """
        Wait for first image to arrive

        Args:
            timeout: Maximum time to wait in seconds

        Returns:
            bool: True if image received, False on timeout
        """
        start_time = time.time()

        while (time.time() - start_time) < timeout:
            if self.latest_image is not None:
                return True
            time.sleep(IMAGE_POLL_INTERVAL_SECONDS)

        return False
