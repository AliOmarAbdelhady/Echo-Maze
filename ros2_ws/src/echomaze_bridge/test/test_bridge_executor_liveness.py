"""Regression: safety services must stay answerable while a primitive is executing.

Bug (found in E2E S10, ARM 504 'Timed out waiting for compatible firmware ARM response'): the bridge spun a
SingleThreadedExecutor, and the ExecutePrimitive action callback blocks up to 15 s waiting for PRIMITIVE_DONE,
so /arm, /disarm, /estop and /cmd_wheels were not served during a primitive (ui_bridge answers 504 after 3 s,
and the ESTOP/DISARM service could not run until the move ended).
"""
import threading
import time

import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from std_srvs.srv import Trigger

from echomaze_interfaces.action import ExecutePrimitive
from echomaze_bridge.bridge_node import EchoMazeBridgeNode, run_spin_worker
from test_bridge_ros_node import MockRobotServer


def _call(cli_node, cli, timeout):
    t0 = time.monotonic()
    fut = cli.call_async(Trigger.Request())
    while not fut.done() and time.monotonic() - t0 < timeout:
        time.sleep(0.01)
    return fut.done(), time.monotonic() - t0


@pytest.mark.parametrize("service,port", [("/arm", 5791), ("/disarm", 5792), ("/estop", 5793)])
def test_safety_services_answer_while_a_primitive_blocks(service, port):
    server = MockRobotServer(port=port)
    rclpy.init()
    node = EchoMazeBridgeNode(host="127.0.0.1", port=port)
    cli_node = rclpy.create_node("liveness_client")
    ex = SingleThreadedExecutor()
    ex.add_node(cli_node)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        for _ in range(50):
            if node.client.is_connected:
                break
            time.sleep(0.1)
        assert node.client.is_connected
        # The primitive callback blocks for 4 s (mock robot never answers a CMD_PRIMITIVE).
        node.client.execute_primitive_sync = lambda **k: (time.sleep(4.0) or {"success": True, "reason": 0, "ticks_traveled": 0})
        threading.Thread(target=run_spin_worker, args=(node,), daemon=True).start()
        ac = ActionClient(cli_node, ExecutePrimitive, "/execute_primitive")
        assert ac.wait_for_server(timeout_sec=5.0)
        goal = ExecutePrimitive.Goal()
        goal.request_id, goal.primitive_type, goal.param = 1, 1, 1
        ac.send_goal_async(goal)
        time.sleep(0.8)                      # primitive callback is now blocking inside the bridge
        cli = cli_node.create_client(Trigger, service)
        assert cli.wait_for_service(timeout_sec=5.0)
        done, dt = _call(cli_node, cli, timeout=2.0)
        assert done and dt < 1.0, f"{service} not served during a running primitive (waited {dt:.2f}s)"
    finally:
        ex.shutdown()
        node.destroy_node()
        cli_node.destroy_node()
        rclpy.shutdown()
        server.running = False
        server.server_sock.close()
