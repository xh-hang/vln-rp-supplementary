#!/usr/bin/env python3
"""Activate Nav2 lifecycle nodes that the launch manager left inactive.

Under Fast DDS the map/navigation lifecycle managers occasionally time out on
a change_state response and leave nodes configured but inactive. This helper
drives each node's lifecycle services directly (configure if needed, then
activate) with retries.

All service calls are async + spin_until_future_complete: a bare blocking
client.call() never processes the response because nothing spins the node.
"""

from __future__ import annotations

import time

import rclpy
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.node import Node

NODES = [
    "global_costmap/global_costmap",
    "local_costmap/local_costmap",
    "planner_server",
    "controller_server",
    "behavior_server",
    "bt_navigator",
    "waypoint_follower",
    "velocity_smoother",
    "smoother_server",
]


def spin_call(node: Node, client, request, timeout_s: float = 10.0):
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_s)
    try:
        return future.result()
    except Exception:
        return None


def wait_client(node: Node, client, deadline: float) -> bool:
    while time.time() < deadline:
        if client.service_is_ready():
            return True
        rclpy.spin_once(node, timeout_sec=0.2)
    return client.service_is_ready()


def main() -> None:
    rclpy.init()
    node = Node("nav_activate")
    deadline = time.time() + 180.0
    for name in NODES:
        gc = node.create_client(GetState, f"/{name}/get_state")
        if not wait_client(node, gc, min(deadline, time.time() + 15.0)):
            print(f"{name}: service not found", flush=True)
            continue
        cc = node.create_client(ChangeState, f"/{name}/change_state")
        state = None
        for _ in range(10):
            res = spin_call(node, gc, GetState.Request())
            state = res.current_state.id if res is not None else None
            if state == State.PRIMARY_STATE_ACTIVE:
                break
            if not wait_client(node, cc, deadline):
                break
            if state == State.PRIMARY_STATE_UNCONFIGURED:
                spin_call(
                    node, cc,
                    ChangeState.Request(
                        transition=Transition(
                            id=Transition.TRANSITION_CONFIGURE
                        )
                    ),
                )
            spin_call(
                node, cc,
                ChangeState.Request(
                    transition=Transition(
                        id=Transition.TRANSITION_ACTIVATE
                    )
                ),
            )
            time.sleep(0.5)
        print(f"{name}: state={state}", flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
