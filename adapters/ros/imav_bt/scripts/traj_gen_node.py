#!/usr/bin/env python3
import math

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PointStamped
from imav_msgs.action import RunManeuver
from imav_msgs.msg import WaypointOffset
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from rclpy._rclpy_pybind11 import RCLError
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from rclpy.task import Future
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker

from imav_bt.traj_gen.executor import ManeuverExecutor
from imav_bt.traj_gen.maneuvers import ManeuverLibrary, local_routes
from imav_bt.traj_gen.path import Gate


def load_gates(survey_path, v_gate, origin=(0.0, 0.0, 0.0)):
    with open(survey_path) as stream:
        survey = yaml.safe_load(stream)
    return [
        Gate(
            g["element_id"],
            tuple(p - o for p, o in zip(g["plane_point"], origin)),
            tuple(g["direction"]),
            v_gate if v_gate > 0.0 else g["v_gate"],
            g.get("half_length", 0.5),
        )
        for g in survey["gates"]
    ]


def yaw_from_quaternion(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class TrajGenNode(Node):
    def __init__(self):
        super().__init__("traj_gen")
        self.declare_parameter("survey", "")
        self.declare_parameter("routes", "")
        self.declare_parameter("action_name", "/traj_gen/run_maneuver")
        self.declare_parameter("out_topic", "/drone_0_planning/pos_cmd")
        self.declare_parameter("offset_topic", "/waypoint_offset")
        self.declare_parameter("waypoint_topic", "/traj_gen/waypoint")
        self.declare_parameter(
            "accepted_offset_topic", "/traj_gen/accepted_offset"
        )
        self.declare_parameter("target_topic", "/traj_gen/target_gate")
        self.declare_parameter("odom_topic", "/odometry")
        self.declare_parameter(
            "trajectory_path_topic", "/traj_gen/trajectory_path"
        )
        self.declare_parameter("rate_hz", 100.0)
        self.declare_parameter("v_gate", 0.0)
        self.declare_parameter("local_survey", False)
        self.declare_parameter("v_max", 0.4)
        self.declare_parameter("a_max", 0.5)
        self.declare_parameter("v_descent", 0.3)
        self.declare_parameter("a_descent", 0.5)
        self.declare_parameter("stage_distance", 1.0)
        self.declare_parameter("yaw_rate", 0.6)
        self.declare_parameter("yaw_tolerance", 0.10)
        self.declare_parameter("goal_tolerance", 0.20)
        self.declare_parameter("speed_tolerance", 0.2)
        self.declare_parameter("entry_tolerance", 0.15)
        self.declare_parameter("settle_timeout", 4.0)
        with open(self.get_parameter("survey").value) as stream:
            survey = yaml.safe_load(stream)
        origin = tuple(survey["origin"]) if self.get_parameter("local_survey").value else (0.0, 0.0, 0.0)
        finish = survey.get("finish")
        transitions = {
            (item["from"], item["to"]): {
                **item,
                "point": tuple(
                    p - o for p, o in zip(item["point"], origin)
                ),
                "velocity": tuple(item["velocity"]),
            }
            for item in survey.get("transitions", ())
        }
        route_path = self.get_parameter("routes").value
        routes = (
            local_routes(yaml.safe_load(open(route_path))["routes"], origin)
            if route_path
            else {}
        )

        library = ManeuverLibrary(
            load_gates(
                self.get_parameter("survey").value,
                self.get_parameter("v_gate").value,
                origin,
            ),
            routes=routes,
            transitions=transitions,
            v_max=self.get_parameter("v_max").value,
            a_max=self.get_parameter("a_max").value,
            v_descent=self.get_parameter("v_descent").value,
            a_descent=self.get_parameter("a_descent").value,
            stage_distance=self.get_parameter("stage_distance").value,
            finish=(
                tuple(p - o for p, o in zip(finish, origin))
                if finish is not None
                else None
            ),
        )
        self._maneuver_executor = ManeuverExecutor(
            library,
            goal_tolerance=self.get_parameter("goal_tolerance").value,
            speed_tolerance=self.get_parameter("speed_tolerance").value,
            entry_tolerance=self.get_parameter("entry_tolerance").value,
            settle_timeout=self.get_parameter("settle_timeout").value,
            yaw_rate=self.get_parameter("yaw_rate").value,
            yaw_tolerance=self.get_parameter("yaw_tolerance").value,
        )

        self.pub = self.create_publisher(
            PositionCommand, self.get_parameter("out_topic").value, 50
        )
        self.offset_pub = self.create_publisher(
            WaypointOffset,
            self.get_parameter("accepted_offset_topic").value,
            10,
        )
        self.target_pub = self.create_publisher(
            String, self.get_parameter("target_topic").value, 1
        )
        self.marker_pub = self.create_publisher(
            Marker, self.get_parameter("trajectory_path_topic").value, 10
        )
        self._target = ""
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(
            Odometry,
            self.get_parameter("odom_topic").value,
            self.on_odom,
            sensor_qos,
        )
        self.create_subscription(
            WaypointOffset,
            self.get_parameter("offset_topic").value,
            self.on_offset,
            10,
        )
        self.create_subscription(
            PointStamped,
            self.get_parameter("waypoint_topic").value,
            self.on_waypoint,
            10,
        )

        self._goal_handle = None
        self._result_future = None
        self._goal_reserved = False
        self._action_group = ReentrantCallbackGroup()
        self._action = ActionServer(
            self,
            RunManeuver,
            self.get_parameter("action_name").value,
            execute_callback=self.execute,
            goal_callback=self.on_goal,
            cancel_callback=self.on_cancel,
            callback_group=self._action_group,
        )
        self._reported_phase = None
        self._last_align_log = 0.0
        rate = self.get_parameter("rate_hz").value
        self.create_timer(1.0 / rate, self.tick)
        self.stopped = False
        self.create_service(Trigger, "~/stop", self.on_stop)
        self.create_service(Trigger, "~/start", self.on_start)
        self.get_logger().info(
            f"traj_gen ready: {len(library.maneuver_ids)} maneuvers at {rate:.0f} Hz"
        )

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_stop(self, request, response):
        del request
        self.stopped = True
        self._maneuver_executor.cancel()
        response.success = True
        response.message = "traj_gen stopped commanding"
        return response

    def on_start(self, request, response):
        del request
        self.stopped = False
        response.success = True
        response.message = "traj_gen ready to command"
        return response

    def on_odom(self, msg):
        p = msg.pose.pose.position
        v = msg.twist.twist.linear
        self._maneuver_executor.update_odometry(
            (p.x, p.y, p.z),
            (v.x, v.y, v.z),
            yaw_from_quaternion(msg.pose.pose.orientation),
        )

    def on_offset(self, msg):
        if self._maneuver_executor.replan(
            msg.element_id, (msg.offset.x, msg.offset.y, msg.offset.z), self.now()
        ):
            self.offset_pub.publish(msg)

    def on_waypoint(self, msg):
        self._maneuver_executor.library.set_waypoint(
            (msg.point.x, msg.point.y, msg.point.z)
        )

    def on_goal(self, request):
        self.get_logger().info(f"received maneuver {request.maneuver_id}")
        if self._goal_reserved:
            self.get_logger().warn(
                f"rejecting {request.maneuver_id}: another maneuver is reserved"
            )
            return GoalResponse.REJECT
        ok, reason = self._maneuver_executor.can_start(request.maneuver_id)
        if not ok:
            self.get_logger().warn(f"rejecting {request.maneuver_id}: {reason}")
            return GoalResponse.REJECT
        self._goal_reserved = True
        self.get_logger().info(f"accepted maneuver {request.maneuver_id}")
        return GoalResponse.ACCEPT

    def on_cancel(self, goal_handle):
        return CancelResponse.ACCEPT

    async def execute(self, goal_handle):
        self._goal_handle = goal_handle
        ok, reason = self._maneuver_executor.start(
            goal_handle.request.maneuver_id, self.now()
        )
        self.get_logger().info(
            f"started maneuver {goal_handle.request.maneuver_id}"
        )
        if not ok:
            goal_handle.abort()
            result = RunManeuver.Result()
            result.detail = reason
            self._goal_handle = None
            self._goal_reserved = False
            return result
        self._result_future = Future()
        return await self._result_future

    def tick(self):
        target = self._maneuver_executor.target_at(self.now())
        if target != self._target:
            self._target = target
            self.target_pub.publish(String(data=target))
        if (
            self._goal_handle is not None
            and self._goal_handle.is_cancel_requested
        ):
            event = self._maneuver_executor.cancel()
            self._finish(GoalStatus.STATUS_CANCELED, event.detail)

        now = self.now()
        command, event = self._maneuver_executor.sample(now)
        self._publish_trajectory_path(now)
        active = self._maneuver_executor.active_id
        path = self._maneuver_executor.library.path
        if active == "circuit" and path is not None:
            phase = path.phase_at(
                max(0.0, now - self._maneuver_executor.started_at)
            )
            if phase != self._reported_phase:
                self._reported_phase = phase
                self.get_logger().info(f"{phase[1]} obstacle {phase[0]}")
        if command is not None and command.phase == "aligning":
            if now - self._last_align_log >= 1.0:
                self._last_align_log = now
                self.get_logger().info(
                    "aligning yaw: "
                    f"measured={self._maneuver_executor.yaw:.3f}, "
                    f"target={self._maneuver_executor.desired_yaw:.3f}, "
                    f"command={command.yaw:.3f}"
                )
        if command is not None:
            self.publish_command(command)
        if self._goal_handle is not None:
            feedback = RunManeuver.Feedback()
            feedback.phase = command.phase if command else "waiting"
            feedback.progress = command.progress if command else 0.0
            self._goal_handle.publish_feedback(feedback)
        if event is not None:
            status = (
                GoalStatus.STATUS_SUCCEEDED
                if event.status == "succeeded"
                else GoalStatus.STATUS_ABORTED
            )
            self._finish(status, event.detail)

    def publish_command(self, command):
        if self.stopped:
            return
        msg = PositionCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "odom"
        msg.position.x, msg.position.y, msg.position.z = command.position
        msg.velocity.x, msg.velocity.y, msg.velocity.z = command.velocity
        msg.yaw = command.yaw
        msg.trajectory_flag = PositionCommand.TRAJECTORY_STATUS_READY
        self.pub.publish(msg)

    def _publish_trajectory_path(self, now):
        points = self._maneuver_executor.remaining_path(now)
        marker = Marker()
        marker.header.frame_id = "odom"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "traj_gen_trajectory"
        marker.id = 0
        if len(points) < 2:
            marker.action = Marker.DELETE
            self.marker_pub.publish(marker)
            return
        marker.action = Marker.ADD
        marker.type = Marker.LINE_STRIP
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.04
        marker.color.b = 1.0
        marker.color.a = 1.0
        for position in points:
            point = Point()
            point.x, point.y, point.z = position
            marker.points.append(point)
        self.marker_pub.publish(marker)

    def _finish(self, status, detail):
        if self._goal_handle is None:
            return
        maneuver = self._goal_handle.request.maneuver_id
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f"{maneuver}: {detail}")
        else:
            self.get_logger().error(f"{maneuver}: {detail}")
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._goal_handle.succeed()
        elif status == GoalStatus.STATUS_CANCELED:
            self._goal_handle.canceled()
        else:
            self._goal_handle.abort()
        result = RunManeuver.Result()
        result.detail = detail
        if self._result_future is not None and not self._result_future.done():
            self._result_future.set_result(result)
        self._goal_handle = None
        self._result_future = None
        self._goal_reserved = False

    def destroy_node(self):
        self._action.destroy()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TrajGenNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except ExternalShutdownException:
        pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
