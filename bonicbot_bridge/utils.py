"""
Shared utilities for BonicBot controllers
"""

from roslibpy import ServiceRequest

# Common message types
TRIGGER_SERVICE_TYPE = "std_srvs/Trigger"
STRING_MESSAGE_TYPE = "std_msgs/String"
BOOL_MESSAGE_TYPE = "std_msgs/Bool"
FLOAT32_MESSAGE_TYPE = "std_msgs/Float32"
FLOAT64_MULTI_ARRAY_MESSAGE_TYPE = "std_msgs/Float64MultiArray"
TWIST_MESSAGE_TYPE = "geometry_msgs/Twist"
POSE_STAMPED_MESSAGE_TYPE = "geometry_msgs/PoseStamped"
POSE_WITH_COVARIANCE_MESSAGE_TYPE = "geometry_msgs/PoseWithCovarianceStamped"
ODOMETRY_MESSAGE_TYPE = "nav_msgs/Odometry"
CAMERA_INFO_MESSAGE_TYPE = "sensor_msgs/CameraInfo"
COMPRESSED_IMAGE_MESSAGE_TYPE = "sensor_msgs/CompressedImage"
JOINT_STATE_MESSAGE_TYPE = "sensor_msgs/JointState"

def call_trigger_service(service, timeout_secs, exception_cls, error_prefix):
    """
    Utility to call a standard trigger service.
    
    Args:
        service: Initialized roslibpy.Service
        timeout_secs: Service call timeout in seconds
        exception_cls: Exception class to raise on failure
        error_prefix: Prefix for the error message
        
    Returns:
        The response dictionary from the service call.
    """
    try:
        request = ServiceRequest()
        response = service.call(request, timeout=timeout_secs)
        
        if not response['success']:
            raise exception_cls(f"{error_prefix}: {response['message']}")
            
        return response
    except Exception as exc:
        if isinstance(exc, exception_cls):
            raise
        raise exception_cls(f"{error_prefix} failed: {str(exc)}")

def safe_unsubscribe(topic):
    """Safely unsubscribe from a topic, catching and logging any errors."""
    if topic:
        try:
            topic.unsubscribe()
        except Exception as exc:
            print(f"⚠️ Error unsubscribing from topic {getattr(topic, 'name', 'unknown')}: {exc}")

def safe_unadvertise(publisher):
    """Safely unadvertise a publisher, catching and logging any errors."""
    if publisher:
        try:
            publisher.unadvertise()
        except Exception as exc:
            print(f"⚠️ Error unadvertising publisher {getattr(publisher, 'name', 'unknown')}: {exc}")
