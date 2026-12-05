import math
from typing import override

from geometry_msgs.msg import Pose, PoseStamped
from nav_msgs.msg import OccupancyGrid
from pennair_planner.srv import PlanPath

from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.time import Time

from tf2_ros import Buffer, TransformListener, TransformException

from vehicle_common.mode import Mode
from vehicle_common.mode_loader import ParamsBase, register_mode

from payload.payload import Payload


class ApproachParams(ParamsBase):
    approach_x: float = 0.0
    approach_y: float = -1.0
    approach_yaw: float = math.pi / 2
    rover_frame: str = "base_link"


@register_mode(
    id="payload.PayloadApproachMode",
    targets=[Payload],
    params_cls=ApproachParams,
)
class PayloadApproachMode(Mode):

    @override
    def initialize(
        self,
        node: Node,
        vehicle: Payload,
        params: ApproachParams,
    ) -> None:
        self.node = node
        self.vehicle = vehicle
        self.params = params

        self.drone_pose = None
        self.costmap = None
        self.plan_future = None
        self.planned_path = None
        self.planning_finished = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            node,
        )

        self.drone_pose_sub = node.create_subscription(
            PoseStamped,
            "/drone_pose",
            self.drone_pose_callback,
            10,
        )

        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.costmap_sub = node.create_subscription(
            OccupancyGrid,
            "/costmap",
            self.costmap_callback,
            qos,
        )

        self.goal_pub = node.create_publisher(
            PoseStamped,
            "/approach_goal",
            qos,
        )

        self.plan_client = node.create_client(
            PlanPath,
            "/plan_path",
        )

    def drone_pose_callback(self, msg: PoseStamped) -> None:
        if msg.header.frame_id != "world":
            return

        self.drone_pose = msg

    def costmap_callback(self, msg: OccupancyGrid) -> None:
        if msg.header.frame_id != "world":
            return

        self.costmap = msg

    def calculate_approach_goal(self) -> PoseStamped:
        position = self.drone_pose.pose.position
        q = self.drone_pose.pose.orientation

        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

        c = math.cos(yaw)
        s = math.sin(yaw)

        a = self.params.approach_x
        b = self.params.approach_y

        goal = PoseStamped()

        goal.header.frame_id = "world"
        goal.header.stamp = self.node.get_clock().now().to_msg()

        goal.pose.position.x = position.x + a * c - b * s
        goal.pose.position.y = position.y + a * s + b * c
        goal.pose.position.z = 0.0

        goal_yaw = yaw + self.params.approach_yaw

        goal.pose.orientation.z = math.sin(goal_yaw / 2.0)
        goal.pose.orientation.w = math.cos(goal_yaw / 2.0)

        return goal

    def get_rover_pose(self) -> Pose | None:
        try:
            transform = self.tf_buffer.lookup_transform(
                "world",
                self.params.rover_frame,
                Time(),
            )
        except TransformException:
            return None

        translation = transform.transform.translation
        rotation = transform.transform.rotation

        pose = Pose()

        pose.position.x = translation.x
        pose.position.y = translation.y
        pose.position.z = 0.0

        pose.orientation = rotation

        return pose

    def request_path(self, start: Pose, goal: Pose) -> None:
        request = PlanPath.Request()

        request.start_pose = start
        request.goal_pose = goal

        self.log(
            f"Planning from "
            f"({start.position.x:.2f}, {start.position.y:.2f}) "
            f"to ({goal.position.x:.2f}, {goal.position.y:.2f})"
        )

        self.plan_future = self.plan_client.call_async(request)

    def process_plan_result(self) -> None:
        if not self.plan_future.done():
            return

        self.planning_finished = True

        try:
            response = self.plan_future.result()
        except Exception as exc:
            self.log(f"Planning service failed: {exc}")
            return

        if response is None or not response.path.poses:
            self.log("Planning failed: empty path")
            return

        self.planned_path = response.path

        self.log(
            f"Planning succeeded: "
            f"{len(self.planned_path.poses)} waypoints"
        )

    @override
    def on_enter(self) -> None:
        self.plan_future = None
        self.planned_path = None
        self.planning_finished = False

        self.log("Waiting for navigation inputs")

    @override
    def on_update(self, time_delta: float) -> None:
        if self.planning_finished:
            return

        if self.plan_future is not None:
            self.process_plan_result()
            return

        if self.drone_pose is None:
            return

        goal = self.calculate_approach_goal()
        self.goal_pub.publish(goal)

        if self.costmap is None:
            return

        if not self.plan_client.service_is_ready():
            return

        rover_pose = self.get_rover_pose()

        if rover_pose is None:
            return

        self.request_path(rover_pose, goal.pose)

    @override
    def check_status(self) -> str:
        return "continue"

    @override
    def on_exit(self) -> None:
        if self.plan_future is not None:
            if not self.plan_future.done():
                self.plan_future.cancel()