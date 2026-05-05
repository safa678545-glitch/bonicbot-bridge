"""
Motion controller for robot movement and navigation
"""

import math
import time

from roslibpy import Service, ServiceRequest, Topic

from .exceptions import NavigationError

TWIST_MESSAGE_TYPE = "geometry_msgs/Twist"
POSE_STAMPED_MESSAGE_TYPE = "geometry_msgs/PoseStamped"
POSE_WITH_COVARIANCE_MESSAGE_TYPE = "geometry_msgs/PoseWithCovarianceStamped"
STRING_MESSAGE_TYPE = "std_msgs/String"
FLOAT32_MESSAGE_TYPE = "std_msgs/Float32"
TRIGGER_SERVICE_TYPE = "std_srvs/Trigger"

CMD_VEL_TOPIC = "/cmd_vel"
GOAL_POSE_TOPIC = "/goal_pose"
INITIAL_POSE_TOPIC = "/initialpose"
NAV_STATUS_TOPIC = "/robot/nav_status"
DISTANCE_TO_GOAL_TOPIC = "/robot/distance_to_goal"

START_NAVIGATION_SERVICE = "/robot/start_navigation"
STOP_NAVIGATION_SERVICE = "/robot/stop_navigation"
CANCEL_NAVIGATION_SERVICE = "/robot/cancel_navigation"

DEFAULT_LINEAR_SPEED = 0.3
DEFAULT_TURN_SPEED = 0.5
DEFAULT_GOAL_TIMEOUT_SECONDS = 30
CMD_VEL_PUBLISH_RATE_HZ = 10
STATUS_POLL_INTERVAL_SECONDS = 0.1
INITIAL_POSE_TOPIC_READY_DELAY_SECONDS = 0.15
INITIAL_POSE_PUBLISH_SETTLE_DELAY_SECONDS = 0.2

MAP_FRAME_ID = "map"
NAV_STATUS_IDLE = "idle"
NAV_STATUS_NAVIGATING = "navigating"
NAV_STATUS_GOAL_REACHED = "goal_reached"
NAV_STATUS_GOAL_FAILED = "goal_failed"
NAV_STATUS_CANCELLED = "cancelled"
NAV_STATUS_TIMEOUT = "timeout"
TERMINAL_NAV_STATUSES = (
    NAV_STATUS_GOAL_REACHED,
    NAV_STATUS_GOAL_FAILED,
    NAV_STATUS_CANCELLED,
)

GOAL_STAMP_SECONDS = 0
GOAL_STAMP_NANOSECONDS = 0
NANOSECONDS_PER_SECOND = 1_000_000_000
POSE_COVARIANCE_LENGTH = 36


class MotionController:
    def __init__(self, ros_client):
        self.ros = ros_client

        # Movement publisher
        self.cmd_vel_pub = Topic(self.ros, CMD_VEL_TOPIC, TWIST_MESSAGE_TYPE)

        # Navigation topics and services
        self.goal_pub = Topic(self.ros, GOAL_POSE_TOPIC, POSE_STAMPED_MESSAGE_TYPE)
        self.nav_status_sub = Topic(self.ros, NAV_STATUS_TOPIC, STRING_MESSAGE_TYPE)
        self.distance_sub = Topic(self.ros, DISTANCE_TO_GOAL_TOPIC, FLOAT32_MESSAGE_TYPE)

        # Navigation services
        self.start_nav_srv = Service(
            self.ros,
            START_NAVIGATION_SERVICE,
            TRIGGER_SERVICE_TYPE,
        )
        self.stop_nav_srv = Service(
            self.ros,
            STOP_NAVIGATION_SERVICE,
            TRIGGER_SERVICE_TYPE,
        )
        self.cancel_nav_srv = Service(
            self.ros,
            CANCEL_NAVIGATION_SERVICE,
            TRIGGER_SERVICE_TYPE,
        )

        # State tracking
        self.nav_status = NAV_STATUS_IDLE
        self.distance_to_goal = 0.0

        # Subscribe to status updates
        self.nav_status_sub.subscribe(self._nav_status_callback)
        self.distance_sub.subscribe(self._distance_callback)

    def _nav_status_callback(self, msg):
        """Update navigation status"""
        self.nav_status = msg["data"]

    def _distance_callback(self, msg):
        """Update distance to goal"""
        self.distance_to_goal = msg["data"]

    def _move_for_duration(self, duration, linear_x=0, linear_y=0, angular_z=0):
        interval = 1.0 / CMD_VEL_PUBLISH_RATE_HZ
        start_time = time.time()

        while (time.time() - start_time) < duration:
            self.move(linear_x=linear_x, linear_y=linear_y, angular_z=angular_z)
            time.sleep(interval)

        self.stop()

    def move(self, linear_x=0, linear_y=0, angular_z=0):
        """
        Send velocity command to robot

        Args:
            linear_x: Forward/backward velocity (m/s)
            linear_y: Left/right velocity (m/s) - for omnidirectional robots
            angular_z: Rotational velocity (deg/s)
        """
        # Convert angular velocity from deg/s to rad/s for ROS
        angular_z_rad = math.radians(angular_z)

        msg = {
            "linear": {"x": linear_x, "y": linear_y, "z": 0.0},
            "angular": {"x": 0.0, "y": 0.0, "z": angular_z_rad},
        }
        self.cmd_vel_pub.publish(msg)

    def move_forward(self, speed=DEFAULT_LINEAR_SPEED, duration=None):
        """
        Move robot forward

        Args:
            speed: Forward speed in m/s (default: 0.3)
            duration: Time to move in seconds (None for continuous)
        """
        if duration:
            self._move_for_duration(duration, linear_x=speed)
            return

        # Continuous movement (single command)
        self.move(linear_x=speed)

    def move_backward(self, speed=DEFAULT_LINEAR_SPEED, duration=None):
        """Move robot backward"""
        if duration:
            self._move_for_duration(duration, linear_x=-speed)
            return

        # Continuous movement (single command)
        self.move(linear_x=-speed)

    def turn_left(self, speed=DEFAULT_TURN_SPEED, duration=None):
        """Turn robot left (counter-clockwise)"""
        if duration:
            self._move_for_duration(duration, angular_z=speed)
            return

        # Continuous movement (single command)
        self.move(angular_z=speed)

    def turn_right(self, speed=DEFAULT_TURN_SPEED, duration=None):
        """Turn robot right (clockwise)"""
        if duration:
            self._move_for_duration(duration, angular_z=-speed)
            return

        # Continuous movement (single command)
        self.move(angular_z=-speed)

    def stop(self):
        """Stop all robot movement"""
        self.move(0, 0, 0)

    def go_to(self, x, y, theta=0):
        """
        Navigate to specific coordinate using Nav2

        Args:
            x: Target X coordinate (meters)
            y: Target Y coordinate (meters)
            theta: Target orientation (degrees, default: 0)

        Returns:
            bool: True if goal was sent successfully
        """
        try:
            # Convert degrees to radians for ROS message
            theta_rad = math.radians(theta)

            # Create goal message
            goal_msg = {
                'header': {
                    'stamp': {'sec': GOAL_STAMP_SECONDS, 'nanosec': GOAL_STAMP_NANOSECONDS},
                    'frame_id': MAP_FRAME_ID
                },
                'pose': {
                    'position': {'x': x, 'y': y, 'z': 0.0},
                    'orientation': {
                        'x': 0.0, 'y': 0.0, 
                        'z': math.sin(theta_rad / 2),
                        'w': math.cos(theta_rad / 2)
                    }
                }
            }

            # Publish goal
            self.goal_pub.publish(goal_msg)
            print(f"🎯 Navigation goal set: ({x:.2f}, {y:.2f}, θ={theta:.1f}°)")
            return True

        except Exception as exc:
            raise NavigationError(f"Failed to set navigation goal: {str(exc)}")

    def start_navigation(self):
        """Start navigation system"""
        request = ServiceRequest()
        response = self.start_nav_srv.call(request)

        if not response['success']:
            raise NavigationError(f"Failed to start navigation: {response['message']}")

        print("🧭 Navigation system started")
        return True

    def stop_navigation(self):
        """Stop navigation system"""
        request = ServiceRequest()
        response = self.stop_nav_srv.call(request)

        if not response['success']:
            raise NavigationError(f"Failed to stop navigation: {response['message']}")

        print("🛑 Navigation system stopped")
        return True

    def cancel_goal(self):
        """Cancel current navigation goal"""
        request = ServiceRequest()
        response = self.cancel_nav_srv.call(request)

        if not response['success']:
            raise NavigationError(f"Failed to cancel goal: {response['message']}")

        print("❌ Navigation goal cancelled")
        return True

    def set_initial_pose(self, x, y, theta=0):
        """
        Set initial pose for robot localization

        Args:
            x: Initial X coordinate (meters)
            y: Initial Y coordinate (meters)
            theta: Initial orientation (degrees, default: 0)

        Returns:
            bool: True if pose was set successfully
        """
        try:
            # Convert degrees to radians for ROS message
            theta_rad = math.radians(theta)
            
            # Create initial pose topic
            initial_pose_pub = Topic(
                self.ros,
                INITIAL_POSE_TOPIC,
                POSE_WITH_COVARIANCE_MESSAGE_TYPE
            )

            initial_pose_pub.advertise()
            time.sleep(INITIAL_POSE_TOPIC_READY_DELAY_SECONDS)

            # Create pose message
            pose_msg = {
                'header': {
                    'stamp': {
                        'sec': int(time.time()),
                        'nanosec': int((time.time() % 1) * NANOSECONDS_PER_SECOND)
                    },
                    'frame_id': MAP_FRAME_ID
                },
                'pose': {
                    'pose': {
                        'position': {'x': x, 'y': y, 'z': 0.0},
                        'orientation': {
                            'x': 0.0,
                            'y': 0.0,
                            'z': math.sin(theta_rad / 2),
                            'w': math.cos(theta_rad / 2)
                        }
                    },
                    'covariance': [0.0] * POSE_COVARIANCE_LENGTH
                }
            }

            # Publish initial pose
            initial_pose_pub.publish(pose_msg)
            print(f"📍 Initial pose set: ({x:.2f}, {y:.2f}, θ={theta:.1f}°)")

            time.sleep(INITIAL_POSE_PUBLISH_SETTLE_DELAY_SECONDS)
            initial_pose_pub.unadvertise()

            return True

        except Exception as exc:
            raise NavigationError(f"Failed to set initial pose: {str(exc)}")

    def wait_for_goal(self, timeout=DEFAULT_GOAL_TIMEOUT_SECONDS):
        """
        Wait for current navigation goal to complete

        Args:
            timeout: Maximum time to wait in seconds

        Returns:
            str: Final navigation status ('goal_reached', 'goal_failed', 'cancelled')
        """
        start_time = time.time()

        while (time.time() - start_time) < timeout:
            if self.nav_status in TERMINAL_NAV_STATUSES:
                if self.nav_status == NAV_STATUS_GOAL_REACHED:
                    print("✅ Goal reached!")
                elif self.nav_status == NAV_STATUS_GOAL_FAILED:
                    print("❌ Goal failed!")
                else:
                    print("🚫 Goal cancelled!")
                return self.nav_status

            time.sleep(STATUS_POLL_INTERVAL_SECONDS)

        print(f"⏰ Navigation timeout after {timeout}s")
        return NAV_STATUS_TIMEOUT

    def get_nav_status(self):
        """Get current navigation status"""
        return self.nav_status

    def get_distance_to_goal(self):
        """Get distance to current navigation goal in meters"""
        return self.distance_to_goal

    def is_moving(self):
        """Check if robot is currently moving"""
        return self.nav_status == NAV_STATUS_NAVIGATING
