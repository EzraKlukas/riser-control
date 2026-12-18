"""Typed, asynchronous ROS graph observation and lifecycle requests."""
import time

import rclpy
from control_msgs.msg import DynamicJointState
from controller_manager_msgs.srv import ListControllers, SwitchController
from rcl_interfaces.srv import GetParameters
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import String

from .session import Observation


class Graph:
    def __init__(self, log):
        self.log = log
        self.node = Node("riser_operator")
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.observation = Observation()
        self.nodes = []
        self.pending = {}
        self.list_client = self.node.create_client(
            ListControllers, "/controller_manager/list_controllers"
        )
        self.switch_client = self.node.create_client(
            SwitchController, "/controller_manager/switch_controller"
        )
        self.calibration_client = self.node.create_client(
            GetParameters, "/calibration_controller/get_parameters"
        )
        self.node.create_subscription(
            String, "/robot_description", self.description,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.node.create_subscription(
            DynamicJointState, "/g5_plot/dynamic_joint_states",
            self.feedback, qos_profile_sensor_data,
        )
        self.node.create_subscription(
            DynamicJointState, "/ankle_wrench_plot_broadcaster/dynamic_joint_states",
            self.wrench, qos_profile_sensor_data,
        )
        self.poll_at = 0
        self.started_at = time.monotonic()
        self.feedback_stamp = None

    def description(self, msg):
        try:
            previous = (self.observation.backend, self.observation.token)
            self.observation.description(msg.data)
            if previous != (self.observation.backend, self.observation.token):
                self.observation.feedback_at = 0
                self.observation.calibration.clear()
                self.feedback_stamp = None
        except (ValueError, SyntaxError) as exc:
            self.observation.backend = ""
            self.log(f"Invalid robot description: {exc}")

    def feedback(self, msg):
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if self.feedback_stamp == stamp:
            return
        self.feedback_stamp = stamp
        if self.observation.backend == "real":
            age = self.node.get_clock().now().nanoseconds * 1e-9 - (stamp[0] + stamp[1] * 1e-9)
            if abs(age) > 1:
                self.observation.feedback_at = 0
                return
        self.observation.motors = {
            name: dict(zip(values.interface_names, values.values))
            for name, values in zip(msg.joint_names, msg.interface_values)
        }
        self.observation.source_stamp = (
            f"{msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d}"
        )
        self.observation.feedback_at = time.monotonic()

    def wrench(self, msg):
        for name, values in zip(msg.joint_names, msg.interface_values):
            if name == "ankle_wrench":
                self.observation.wrench_valid = (
                    dict(zip(values.interface_names, values.values)).get("valid") == 1
                )
                self.observation.wrench_at = time.monotonic()

    def request(self, key, client, request, callback, timeout=4):
        if key in self.pending or not client.service_is_ready():
            return False
        self.pending[key] = (
            client, client.call_async(request), time.monotonic() + timeout, callback
        )
        return True

    def controllers(self, result):
        obs = self.observation
        if result is None:
            obs.graph_at = 0
            return
        obs.controllers = {item.name: item.state for item in result.controller}
        obs.claims = {item.name: list(item.claimed_interfaces) for item in result.controller}
        obs.graph_at = time.monotonic()

    def calibration(self, axes, result):
        self.observation.calibration = {
            axis: value.type == 1 and value.bool_value
            for axis, value in zip(axes, result.values)
        } if result else {}

    def switch(self, activate, deactivate, callback):
        request = SwitchController.Request(
            activate_controllers=activate, deactivate_controllers=deactivate,
            strictness=SwitchController.Request.STRICT, activate_asap=True,
        )
        request.timeout.sec = 5
        self.log(f"ROS API /controller_manager/switch_controller {request}")

        def completed(result):
            success = result is not None and result.ok
            self.log(f"ROS API switch response.ok={success} {result}")
            callback(success)

        return self.request("switch", self.switch_client, request, completed, 8)

    def tick(self):
        for _ in range(8):
            self.executor.spin_once(timeout_sec=0)
        now = time.monotonic()
        for key, (client, future, deadline, callback) in list(self.pending.items()):
            if not future.done() and now < deadline:
                continue
            del self.pending[key]
            result = None
            if future.done():
                try:
                    result = future.result()
                except Exception as exc:
                    self.log(f"ROS API {key}: {exc}")
            else:
                client.remove_pending_request(future)
                future.cancel()
                self.log(f"ROS API {key}: timeout")
            callback(result)
        if now < self.poll_at:
            return
        self.poll_at = now + 0.5
        self.nodes = [
            ns.rstrip("/") + "/" + name
            for name, ns in self.node.get_node_names_and_namespaces()
        ]
        self.observation.graph_unique = (
            self.nodes.count("/controller_manager") == 1
            and self.node.count_publishers("/robot_description") == 1
            and self.node.count_publishers("/g5_plot/dynamic_joint_states") == 1
        )
        self.request("controllers", self.list_client, ListControllers.Request(), self.controllers)
        axes = sorted(self.observation.axes)
        if axes:
            request = GetParameters.Request(names=[f"result.{axis}_motor.valid" for axis in axes])
            self.request("calibration", self.calibration_client, request,
                         lambda result: self.calibration(axes, result))

    def close(self):
        self.executor.remove_node(self.node)
        self.executor.shutdown()
        self.node.destroy_node()
