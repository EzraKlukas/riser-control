import pytest

pytest.importorskip("rclpy")
from controller_manager_msgs.srv import SwitchController

from riser_operator.ros_graph import Graph


@pytest.mark.parametrize("result,expected", [
    (SwitchController.Response(ok=True), True),
    (SwitchController.Response(ok=False), False),
    (None, False),
])
def test_switch_result_is_observed(result, expected):
    graph = Graph.__new__(Graph)
    messages, outcomes = [], []
    graph.log = messages.append
    graph.switch_client = object()

    def request(key, client, request, callback, timeout):
        assert key == "switch"
        assert request.strictness == SwitchController.Request.STRICT
        assert request.activate_controllers == ["calibration_controller"]
        callback(result)
        return True

    graph.request = request
    assert graph.switch(["calibration_controller"], [], outcomes.append)
    assert outcomes == [expected]
    assert any(f"response.ok={expected}" in message for message in messages)
