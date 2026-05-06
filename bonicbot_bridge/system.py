"""
System controller for high-level robot operations
"""

import time

from roslibpy import Service, ServiceRequest, Topic

from .exceptions import SystemError
from .utils import (
    BOOL_MESSAGE_TYPE,
    STRING_MESSAGE_TYPE,
    TRIGGER_SERVICE_TYPE,
    call_trigger_service,
    safe_unsubscribe,
)

START_MAPPING_SERVICE = "/robot/start_mapping"
STOP_MAPPING_SERVICE = "/robot/stop_mapping"
SAVE_MAP_SERVICE = "/robot/save_map"
START_NAVIGATION_SERVICE = "/robot/start_navigation"
STOP_NAVIGATION_SERVICE = "/robot/stop_navigation"
START_CAMERA_SERVICE = "/robot/start_camera"
STOP_CAMERA_SERVICE = "/robot/stop_camera"

DEFAULT_ROBOT_STATE = "idle"
DEFAULT_MAP_NAME = "my_map"
NAVIGATION_READY_TIMEOUT_SECONDS = 5.0
NAVIGATION_READY_POLL_INTERVAL_SECONDS = 0.1
INACTIVE_RESPONSE_TEXT = "not active"
SERVICE_CALL_TIMEOUT_SECONDS = 2.0


class SystemController:
    def __init__(self, ros_client):
        self.ros = ros_client

        # System status topics
        self.state_sub = Topic(self.ros, ROBOT_STATE_TOPIC, STRING_MESSAGE_TYPE)
        self.mapping_status_sub = Topic(
            self.ros,
            MAPPING_STATUS_TOPIC,
            BOOL_MESSAGE_TYPE,
        )
        self.nav_status_sub = Topic(
            self.ros,
            NAVIGATION_STATUS_TOPIC,
            BOOL_MESSAGE_TYPE,
        )
        self.camera_status_sub = Topic(
            self.ros,
            CAMERA_STATUS_TOPIC,
            BOOL_MESSAGE_TYPE,
        )

        # System control services
        self.start_mapping_srv = Service(
            self.ros,
            START_MAPPING_SERVICE,
            TRIGGER_SERVICE_TYPE,
        )
        self.stop_mapping_srv = Service(
            self.ros,
            STOP_MAPPING_SERVICE,
            TRIGGER_SERVICE_TYPE,
        )
        self.save_map_srv = Service(self.ros, SAVE_MAP_SERVICE, TRIGGER_SERVICE_TYPE)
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

        # System state
        self.robot_state = DEFAULT_ROBOT_STATE
        self.mapping_active = False
        self.navigation_active = False
        self.camera_active = False

        # Subscribe to status updates
        self.state_sub.subscribe(self._state_callback)
        self.mapping_status_sub.subscribe(self._mapping_callback)
        self.nav_status_sub.subscribe(self._nav_callback)
        self.camera_status_sub.subscribe(self._camera_callback)

    def _state_callback(self, msg):
        """Update robot state"""
        self.robot_state = msg["data"]

    def _mapping_callback(self, msg):
        """Update mapping status"""
        self.mapping_active = msg["data"]

    def _nav_callback(self, msg):
        """Update navigation status"""
        self.navigation_active = msg["data"]

    def _camera_callback(self, msg):
        """Update camera status"""
        self.camera_active = msg["data"]

    def _is_inactive_response(self, response):
        message = str(response.get("message", "")).lower()
        return INACTIVE_RESPONSE_TEXT in message

    def _wait_for_navigation_ready(self):
        start_time = time.time()
        while (time.time() - start_time) < NAVIGATION_READY_TIMEOUT_SECONDS:
            if self.is_navigating():
                return True
            time.sleep(NAVIGATION_READY_POLL_INTERVAL_SECONDS)
        return self.is_navigating()

    def start_mapping(self):
        """
        Start SLAM mapping mode

        Returns:
            bool: True if mapping started successfully
        """
        try:
            call_trigger_service(
                self.start_mapping_srv,
                SERVICE_CALL_TIMEOUT_SECONDS,
                SystemError,
                "Failed to start mapping",
            )
            self.mapping_active = True
            print("🗺️ Mapping started - robot will create a map as it moves")
            return True
        except SystemError as exc:
            raise SystemError(f"Mapping start failed: {str(exc)}")

    def stop_mapping(self):
        """
        Stop SLAM mapping mode

        Returns:
            bool: True if mapping stopped successfully
        """
        if not self.mapping_active:
            return False

        try:
            call_trigger_service(
                self.stop_mapping_srv,
                SERVICE_CALL_TIMEOUT_SECONDS,
                SystemError,
                "Failed to stop mapping",
            )
            self.mapping_active = False
            print("🛑 Mapping stopped")
            return True
        except SystemError as exc:
            if INACTIVE_RESPONSE_TEXT in str(exc).lower():
                return False
            raise SystemError(f"Mapping stop failed: {str(exc)}")

    def save_map(self, name=DEFAULT_MAP_NAME):
        """
        Save the current map

        Args:
            name: Map name (default: "my_map")

        Returns:
            bool: True if map saved successfully
        """
        if not self.mapping_active:
            return False

        try:
            call_trigger_service(
                self.save_map_srv,
                SERVICE_CALL_TIMEOUT_SECONDS,
                SystemError,
                "Failed to save map",
            )
            print("💾 Map saved successfully")
            return True
        except SystemError as exc:
            if INACTIVE_RESPONSE_TEXT in str(exc).lower():
                return False
            raise SystemError(f"Map save failed: {str(exc)}")

    def start_navigation(self):
        """
        Start navigation mode (requires saved map or active mapping)

        Returns:
            bool: True if navigation started successfully
        """
        if self.is_mapping():
            return False

        try:
            call_trigger_service(
                self.start_nav_srv,
                SERVICE_CALL_TIMEOUT_SECONDS,
                SystemError,
                "Failed to start navigation",
            )
            if not self._wait_for_navigation_ready():
                return False

            self.navigation_active = True
            print("🧭 Navigation started - robot can now navigate to goals")
            return True
        except SystemError as exc:
            raise SystemError(f"Navigation start failed: {str(exc)}")

    def stop_navigation(self):
        """
        Stop navigation mode

        Returns:
            bool: True if navigation stopped successfully
        """
        try:
            call_trigger_service(
                self.stop_nav_srv,
                SERVICE_CALL_TIMEOUT_SECONDS,
                SystemError,
                "Failed to stop navigation",
            )
            self.navigation_active = False
            print("🛑 Navigation stopped")
            return True
        except SystemError as exc:
            raise SystemError(f"Navigation stop failed: {str(exc)}")

    def get_system_status(self):
        """
        Get current system status

        Returns:
            dict: System status information
        """
        return {
            "state": self.robot_state,
            "mapping_active": self.mapping_active,
            "navigation_active": self.navigation_active,
            "camera_active": self.camera_active,
            "ready_for_goals": self.navigation_active,
        }

    def is_mapping(self):
        """Check if robot is currently mapping"""
        return self.mapping_active

    def is_navigating(self):
        """Check if navigation system is active"""
        return self.navigation_active

    def get_robot_state(self):
        """Get current robot state string"""
        return self.robot_state

    def start_camera(self):
        """
        Start camera system

        Returns:
            bool: True if camera started successfully
        """
        try:
            call_trigger_service(
                self.start_camera_srv,
                SERVICE_CALL_TIMEOUT_SECONDS,
                SystemError,
                "Failed to start camera",
            )
            print("📷 Camera started")
            return True
        except SystemError as exc:
            raise SystemError(f"Camera start failed: {str(exc)}")

    def stop_camera(self):
        """
        Stop camera system

        Returns:
            bool: True if camera stopped successfully
        """
        try:
            call_trigger_service(
                self.stop_camera_srv,
                SERVICE_CALL_TIMEOUT_SECONDS,
                SystemError,
                "Failed to stop camera",
            )
            print("🛑 Camera stopped")
            return True
        except SystemError as exc:
            raise SystemError(f"Camera stop failed: {str(exc)}")

    def is_camera_active(self):
        """Check if camera system is active"""
        return self.camera_active

    def setup_for_mapping(self):
        """
        Helper function to set up robot for mapping

        Returns:
            bool: True if setup successful
        """
        print("🔧 Setting up robot for mapping...")

        # Stop navigation if active
        if self.navigation_active:
            self.stop_navigation()
        
        # Start mapping
        return self.start_mapping()

    def setup_for_navigation(self):
        """
        Helper function to set up robot for autonomous navigation

        Returns:
            bool: True if setup successful
        """
        print("🔧 Setting up robot for navigation...")
        
        # Start navigation (will automatically check for saved map)
        return self.start_navigation()

    def quick_map_and_nav(self):
        """
        Helper function for simultaneous mapping and navigation
        Useful for exploring unknown areas

        Returns:
            bool: True if both started successfully
        """
        print("🔧 Starting mapping and navigation together...")

        success = self.start_mapping()

        if success:
            print("✅ Robot ready for exploration (mapping)")
        else:
            print("❌ Failed to start mapping")

        return success

    def shutdown(self):
        """Release system subscriptions during teardown."""
        for topic in (
            self.state_sub,
            self.mapping_status_sub,
            self.nav_status_sub,
            self.camera_status_sub,
        ):
            safe_unsubscribe(topic)
