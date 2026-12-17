from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from uav_core.config import load_route, load_route_corrections
from uav_core.mission_logic import CALL, EVENT, FINISH, GOAL, MissionConfig, MissionInputs, MissionLogic

from .common import (MAP_FRAME, TOPIC_GOAL, TOPIC_MISSION_STATE, TOPIC_PLANNER_STATS, TOPIC_SAFETY,
                     EventLog, from_json_msg, load_node_config, lookup_pose, now_seconds, to_json_msg, run_node)

GUIDED_MODE = 4
LAND_MODE = 9
PERIOD = 0.2
EXIT_DELAY = 3.0


class MissionManagerNode(Node):
    def __init__(self):
        super().__init__("mission_manager")
        p = self.params = load_node_config(self)
        offsets = load_route(p["routes_file"], p["route"])
        self.corrections = load_route_corrections(p["routes_file"], p["route"])
        fields = MissionConfig.__dataclass_fields__
        config = MissionConfig(**{key: float(p[key]) for key in fields if key in p})
        self.logic = MissionLogic(offsets, config)
        self.events = EventLog(self)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.status = None
        self.ground_z = None
        self.altitude = None
        self.safety = {}
        self.planner = {}
        self.finished_at = None
        self.goal_point = None

        self.goal_pub = self.create_publisher(PointStamped, TOPIC_GOAL, 10)
        self.state_pub = self.create_publisher(String, TOPIC_MISSION_STATE, 10)
        self.create_subscription(Status, "/ap/v1/status", self.on_status, 10)
        self.create_subscription(Odometry, "/odometry", self.on_odometry, 10)
        self.create_subscription(String, TOPIC_SAFETY, lambda m: setattr(self, "safety", from_json_msg(m)), 10)
        self.create_subscription(String, TOPIC_PLANNER_STATS, self.on_planner_stats, 10)
        self.clients_by_name = {
            "prearm": self.create_client(Trigger, "/ap/v1/prearm_check"),
            "mode": self.create_client(ModeSwitch, "/ap/v1/mode_switch"),
            "arm": self.create_client(ArmMotors, "/ap/v1/arm_motors"),
            "takeoff": self.create_client(Takeoff, "/ap/v1/experimental/takeoff"),
        }
        self.create_timer(PERIOD, self.tick)
        self.events("mission_manager_started", route=p["route"], offsets=[list(o) for o in offsets],
                    corrections=self.corrections,
                    offset_sign=p["offset_sign"], scenario=p["scenario"])

    def on_status(self, msg: Status):
        self.status = msg

    def on_odometry(self, msg: Odometry):
        z = msg.pose.pose.position.z
        if self.ground_z is None:
            self.ground_z = z
        self.altitude = z - self.ground_z

    def on_planner_stats(self, msg: String):
        data = from_json_msg(msg)
        if "goal" in data:
            self.planner = data

    def system_ready(self) -> bool:
        services = all(client.service_is_ready() for client in self.clients_by_name.values())
        data_ok = bool(self.safety) and not self.safety.get("stale")
        return self.status is not None and services and data_ok

    def inputs(self) -> MissionInputs:
        pose = lookup_pose(self.tf_buffer)
        return MissionInputs(
            now=now_seconds(self), system_ready=self.system_ready(),
            armed=bool(self.status and self.status.armed), flying=bool(self.status and self.status.flying),
            position=None if pose is None else (pose[0], pose[1]), altitude=self.altitude,
            safety_level=self.safety.get("level", "ok"), safety_reasons=self.safety.get("reasons", []),
            planner_goal=self.planner.get("goal"), planner_found=self.planner.get("found"),
            planner_reason=self.planner.get("reason", ""))

    def tick(self):
        if self.finished_at is not None:
            if now_seconds(self) - self.finished_at >= EXIT_DELAY:
                raise SystemExit
            return
        previous = self.logic.state
        inputs = self.inputs()
        actions = self.logic.step(inputs)
        self.publish_state(force=previous != self.logic.state)
        for action in actions:
            self.execute(action)

    def execute(self, action):
        if action.kind == EVENT:
            level = "error" if action.name == "failure" else "info"
            extra = {"offset_sign": self.params["offset_sign"], "corrections": self.corrections} \
                if action.name == "route" else {}
            self.events(action.name, level=level, **action.value, **extra)
        elif action.kind == GOAL:
            self.publish_goal(int(action.name), action.value)
        elif action.kind == CALL:
            self.call_service(action.name, action.value)
        elif action.kind == FINISH:
            self.events("mission_finished", level="info" if action.value["success"] else "error",
                        **action.value)
            self.finished_at = now_seconds(self)

    def publish_goal(self, index, point):
        self.goal_point = point
        msg = PointStamped()
        msg.header.frame_id = MAP_FRAME
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.point.x, msg.point.y = float(point[0]), float(point[1])
        msg.point.z = float(index)
        self.goal_pub.publish(msg)

    def publish_state(self, force=False):
        logic = self.logic
        self.state_pub.publish(to_json_msg({
            "state": logic.state.value, "waypoint": logic.waypoint_index,
            "since": round(now_seconds(self) - (logic.state_since or now_seconds(self)), 2),
            "goal": self.goal_point, "targets": logic.targets, "failure": logic.failure}))

    def call_service(self, name, value):
        if name == "prearm":
            client, request = self.clients_by_name["prearm"], Trigger.Request()
        elif name in ("guided", "land"):
            client, request = self.clients_by_name["mode"], ModeSwitch.Request()
            request.mode = GUIDED_MODE if name == "guided" else LAND_MODE
        elif name == "arm":
            client, request = self.clients_by_name["arm"], ArmMotors.Request()
            request.arm = True
        else:
            client, request = self.clients_by_name["takeoff"], Takeoff.Request()
            request.alt = float(value)
        future = client.call_async(request)
        future.add_done_callback(lambda f, n=name: self.on_service_done(n, f))

    def on_service_done(self, name, future):
        try:
            response = future.result()
        except Exception as error:
            self.logic.on_service_result(name, False, str(error), armed=self.is_armed())
            return
        if name == "prearm":
            ok, detail = response.success, response.message
        elif name in ("guided", "land"):
            expected = GUIDED_MODE if name == "guided" else LAND_MODE
            ok, detail = bool(response.status) and response.curr_mode == expected, f"mode={response.curr_mode}"
        elif name == "arm":
            ok, detail = bool(response.result), ""
        else:
            ok, detail = bool(response.status), ""
        self.logic.on_service_result(name, ok, detail, armed=self.is_armed())

    def is_armed(self) -> bool:
        return bool(self.status and self.status.armed)


def main():
    run_node(MissionManagerNode)
