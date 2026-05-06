"""
Core BonicBot class for robot control
"""

import time

from roslibpy import Ros

from .camera import CameraManager
from .exceptions import ConnectionError
from .motion import MotionController
from .sensors import SensorManager
from .servo import ServoController
from .system import SystemController

DEFAULT_HOST = "localhost"
DEFAULT_PORT = 9090
DEFAULT_CONNECTION_TIMEOUT_SECONDS = 10
CONNECTION_POLL_INTERVAL_SECONDS = 0.1
DEFAULT_LINEAR_SPEED = 0.3
DEFAULT_TURN_SPEED = 0.5
DEFAULT_GOAL_TIMEOUT_SECONDS = 30


class BonicBot:
    def __init__(
        self,
        host=DEFAULT_HOST,
        port=DEFAULT_PORT,
        timeout=DEFAULT_CONNECTION_TIMEOUT_SECONDS,
    ):
        """
        Initialize BonicBot connection

        Args:
            host: Robot IP address or hostname (default: localhost)
            port: rosbridge port (default: 9090)
            timeout: Connection timeout in seconds
        """
        self.host = host
        self.port = port
        self.ros = None
        self.connected = False

        # Controllers
        self.motion = None
        self.sensors = None
        self.system = None
        self._camera = None
        self.servo = None

        # Connect to robot
        self.connect(timeout)

    def connect(self, timeout=DEFAULT_CONNECTION_TIMEOUT_SECONDS):
        """Establish connection to robot"""
        if timeout <= 0:
            raise ValueError("Connection timeout must be greater than 0")

        if self.connected:
            return True

        try:
            self.ros = Ros(host=self.host, port=self.port)
            self.ros.run()

            # Wait for connection
            start_time = time.time()
            while not self.ros.is_connected and (time.time() - start_time) < timeout:
                time.sleep(CONNECTION_POLL_INTERVAL_SECONDS)

            if not self.ros.is_connected:
                raise ConnectionError(f"Failed to connect to robot at {self.host}:{self.port}")

            # Initialize controllers
            self.motion = MotionController(self.ros)
            self.sensors = SensorManager(self.ros)
            self.system = SystemController(self.ros)
            self.motion.system = self.system
            self._camera = None
            self.servo = ServoController(self.ros)

            self.connected = True
            print(f"🤖 Connected to BonicBot at {self.host}:{self.port}")
            return True

        except Exception as exc:
            raise ConnectionError(f"Connection failed: {str(exc)}")

    def disconnect(self):
        """Disconnect from robot"""
        if self.ros and self.ros.is_connected:
            for controller in (
                self.motion,
                self.sensors,
                self.system,
                self._camera,
                self.servo,
            ):
                if not controller:
                    continue
                try:
                    if hasattr(controller, "shutdown"):
                        controller.shutdown()
                except Exception as exc:
                    print(f"⚠️ Error during controller shutdown: {exc}")

            try:
                if self.motion:
                    self.motion.stop()  # Safety stop
            except Exception as exc:
                print(f"⚠️ Error stopping motion during disconnect: {exc}")

            self.ros.terminate()
            self.connected = False
            print("🔌 Disconnected from BonicBot")

    def _get_camera(self):
        if self._camera is None:
            self._camera = CameraManager(self.ros)
        return self._camera

    @property
    def camera(self):
        return self._get_camera()

    def __enter__(self):
        """Context manager entry"""
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        """Context manager exit"""
        self.disconnect()

    # Quick access methods (delegate to controllers)
    def move_forward(self, speed=DEFAULT_LINEAR_SPEED, duration=None):
        """Move robot forward"""
        return self.motion.move_forward(speed, duration)

    def move_backward(self, speed=DEFAULT_LINEAR_SPEED, duration=None):
        """Move robot backward"""
        return self.motion.move_backward(speed, duration)

    def turn_left(self, speed=DEFAULT_TURN_SPEED, duration=None):
        """Turn robot left"""
        return self.motion.turn_left(speed, duration)

    def turn_right(self, speed=DEFAULT_TURN_SPEED, duration=None):
        """Turn robot right"""
        return self.motion.turn_right(speed, duration)

    def stop(self):
        """Stop robot movement"""
        return self.motion.stop()

    def go_to(self, x, y, theta=0):
        """Navigate to specific coordinate"""
        return self.motion.go_to(x, y, theta)

    def get_battery(self):
        """Get battery percentage"""
        if not self.is_connected():
            return None
        return self.sensors.get_battery()

    def get_position(self):
        """Get current robot position"""
        return self.sensors.get_position()

    def get_x(self):
        """Get current X position in meters"""
        return self.sensors.get_x()

    def get_y(self):
        """Get current Y position in meters"""
        return self.sensors.get_y()
    
    def get_heading(self):
        """Get current robot heading in degrees"""
        return self.sensors.get_heading()

    def start_mapping(self):
        """Start mapping mode"""
        return self.system.start_mapping()

    def stop_mapping(self):
        """Stop mapping mode"""
        return self.system.stop_mapping()

    def save_map(self):
        """Save current map"""
        return self.system.save_map()

    def start_navigation(self):
        """Start navigation system"""
        return self.system.start_navigation()

    def stop_navigation(self):
        """Stop navigation system"""
        if not self.system:
            return False
        return self.system.stop_navigation()

    def cancel_goal(self):
        """Cancel current navigation goal"""
        return self.motion.cancel_goal()

    def get_nav_status(self):
        """Get current navigation status"""
        return self.motion.get_nav_status()

    def is_moving(self):
        """Check if robot is currently moving"""
        return self.motion.is_moving()

    def get_system_status(self):
        """Get system status information"""
        return self.system.get_system_status()

    def is_mapping(self):
        """Check if robot is currently mapping"""
        return self.system.is_mapping()

    def is_navigating(self):
        """Check if navigation system is active"""
        return self.system.is_navigating()

    def is_connected(self):
        """Check if connected to robot"""
        return self.connected and self.ros and self.ros.is_connected

    def wait_for_goal(self, timeout=DEFAULT_GOAL_TIMEOUT_SECONDS):
        """Wait for current navigation goal to complete"""
        return self.motion.wait_for_goal(timeout)

    def get_distance_to_goal(self):
        """Get distance to current navigation goal"""
        return self.motion.get_distance_to_goal()

    def set_initial_pose(self, x, y, theta=0):
        """Set initial pose for localization"""
        return self.motion.set_initial_pose(x, y, theta)

    # Camera methods
    def start_camera(self, callback=None):
        """
        Start camera streaming (client-side subscription)

        Note: Call bot.system.start_camera() first to activate robot's camera hardware,
        then call this to start receiving images in your script.

        Args:
            callback: Optional function(image) called for each frame
        """
        return self._get_camera().start_streaming(callback=callback)

    def stop_camera(self):
        """
        Stop camera streaming (client-side subscription)
        
        Note: Call bot.system.stop_camera() after this to deactivate robot's camera
        hardware for better performance.
        """
        if not self._camera:
            return False
        return self._camera.stop_streaming()

    def get_image(self):
        """Get latest camera image"""
        if not self._camera:
            return None
        return self._camera.get_latest_image()

    def save_image(self, filepath):
        """Save current camera image"""
        if not self._camera:
            return False
        return self._camera.save_image(filepath)

    # Servo shortcuts
    def set_servos(self, angles):
        """Set servo angles (dictionary of joint_name: angle_degrees)"""
        return self.servo.set_servo_angles(angles)

    def move_left_arm(self, shoulder, elbow, wait=True):
        """Move left arm (shoulder, elbow angles in degrees)"""
        return self.servo.move_left_arm(shoulder, elbow, wait=wait)

    def move_right_arm(self, shoulder, elbow, wait=True):
        """Move right arm (shoulder, elbow angles in degrees)"""
        return self.servo.move_right_arm(shoulder, elbow, wait=wait)

    def set_grippers(self, left, right):
        """Set gripper angles in degrees"""
        return self.servo.set_grippers(left, right)

    def open_grippers(self):
        """Open both grippers"""
        return self.servo.open_grippers()

    def close_grippers(self):
        """Close both grippers"""
        return self.servo.close_grippers()
    
    def set_neck(self, yaw):
        """Set neck yaw angle in degrees"""
        return self.servo.set_neck(yaw)
    
    def look_left(self):
        """Turn neck fully left"""
        return self.servo.look_left()
    
    def look_right(self):
        """Turn neck fully right"""
        return self.servo.look_right()
    
    def look_center(self):
        """Center the neck"""
        return self.servo.look_center()
    
    def reset_servos(self):
        """Reset all servos to neutral position"""
        return self.servo.reset_all_servos()
