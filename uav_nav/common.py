import json
import math
import os
from typing import Optional, Tuple

from rcl_interfaces.msg import ParameterDescriptor
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String

from uav_core.config import load_yaml, validate_params

PACKAGE = "uav_nav"
MAP_FRAME = "map"
BASE_FRAME = "base_link"

TOPIC_GOAL = "/uav/goal"
TOPIC_PATH = "/uav/path"
TOPIC_PLANNER_STATS = "/uav/planner/stats"
TOPIC_REPLAN = "/uav/planner/replan"
TOPIC_MISSION_STATE = "/uav/mission/state"
TOPIC_SAFETY = "/uav/safety"
TOPIC_FOLLOWER_STATUS = "/uav/follower/status"
TOPIC_EVENTS = "/uav/events"

MAP_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
CMD_QOS = 10


def config_path(filename: str) -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        candidate = os.path.join(get_package_share_directory(PACKAGE), "config", filename)
        if os.path.exists(candidate):
            return candidate
    except (ImportError, LookupError):
        pass
    return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", filename)


def load_node_config(node: Node) -> dict:
    params_file = node.declare_parameter("params_file", config_path("params.yaml")).value
    params = load_yaml(params_file)
    dynamic = ParameterDescriptor(dynamic_typing=True)
    for key, value in list(params.items()):
        if isinstance(value, (bool, int, float, str)):
            params[key] = node.declare_parameter(key, value, dynamic).value
    for key in ("offset_sign",):
        params[key] = float(params[key])
    params["routes_file"] = node.declare_parameter("routes_file", config_path("routes.yaml")).value
    params["scenarios_file"] = node.declare_parameter("scenarios_file",
                                                      config_path("scenarios.yaml")).value
    params["scenario"] = node.declare_parameter("scenario", "T2").value
    return validate_params(params)


def to_json_msg(data: dict) -> String:
    return String(data=json.dumps(data, default=_json_default))


def _json_default(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if hasattr(value, "value"):
        return value.value
    if hasattr(value, "tolist"):
        return value.tolist()
    return str(value)


def from_json_msg(msg: String) -> dict:
    try:
        data = json.loads(msg.data)
    except (ValueError, TypeError):
        return {}
    return data if isinstance(data, dict) else {}


def now_seconds(node: Node) -> float:
    return node.get_clock().now().nanoseconds * 1e-9


class EventLog:

    def __init__(self, node: Node):
        self._node = node
        self._publisher = node.create_publisher(String, TOPIC_EVENTS, 50)

    def __call__(self, event: str, level: str = "info", **data):
        payload = {"t": round(now_seconds(self._node), 3), "node": self._node.get_name(),
                   "event": event, "level": level, **data}
        self._publisher.publish(to_json_msg(payload))
        text = f"{event}: " + ", ".join(f"{k}={v}" for k, v in data.items())
        logger = self._node.get_logger()
        if level == "error":
            logger.error(text)
        elif level == "warn":
            logger.warning(text)
        else:
            logger.info(text)


def yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def lookup_pose(tf_buffer, target: str = MAP_FRAME, source: str = BASE_FRAME,
                stamp: Optional[Time] = None) -> Optional[Tuple[float, float, float, float]]:
    try:
        transform = tf_buffer.lookup_transform(target, source, stamp or Time(),
                                               timeout=Duration(seconds=0.0))
    except Exception:
        return None
    translation = transform.transform.translation
    stamp_s = transform.header.stamp.sec + transform.header.stamp.nanosec * 1e-9
    return translation.x, translation.y, yaw_from_quaternion(transform.transform.rotation), stamp_s


def run_node(node_class, on_stop: str = ""):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.signals import SignalHandlerOptions

    import signal

    stopping = []

    def interrupt(signum, frame):
        stopping.append(signum)
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = node_class()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException, SystemExit):
        pass
    except RuntimeError:
        if not stopping:
            raise
    finally:
        if on_stop and rclpy.ok():
            getattr(node, on_stop)()
        if hasattr(node, "close"):
            node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
