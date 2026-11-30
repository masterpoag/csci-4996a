import os
import sys
from time import monotonic
from uuid import uuid4

from logger import error, log


def main() -> int:
    log(f"Python: {sys.executable}")
    log(f"ROS_DISTRO: {os.environ.get('ROS_DISTRO', '(not set)')}")

    try:
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import String
    except ImportError as exc:
        error(f"A required ROS 2 Python package is unavailable: {exc}")
        return 1

    initialized = False
    nodes = []
    executor = None
    try:
        rclpy.init()
        initialized = True
        node_a = rclpy.create_node("ros2_python_test_a")
        nodes.append(node_a)
        node_b = rclpy.create_node("ros2_python_test_b")
        nodes.append(node_b)

        topic_prefix = f"/ros2_python_smoke_test_{uuid4().hex}"
        topic_a_to_b = f"{topic_prefix}/a_to_b"
        topic_b_to_a = f"{topic_prefix}/b_to_a"
        received_by_a = []
        received_by_b = []

        node_a.create_subscription(
            String, topic_b_to_a, lambda message: received_by_a.append(message.data), 10
        )
        node_b.create_subscription(
            String, topic_a_to_b, lambda message: received_by_b.append(message.data), 10
        )
        publisher_a = node_a.create_publisher(String, topic_a_to_b, 10)
        publisher_b = node_b.create_publisher(String, topic_b_to_a, 10)

        executor = SingleThreadedExecutor()
        executor.add_node(node_a)
        executor.add_node(node_b)

        message_a = "hello from node A"
        message_b = "hello from node B"
        deadline = monotonic() + 10.0
        next_publish = 0.0
        while monotonic() < deadline and (not received_by_a or not received_by_b):
            now = monotonic()
            if now >= next_publish:
                publisher_a.publish(String(data=message_a))
                publisher_b.publish(String(data=message_b))
                next_publish = now + 0.1
            executor.spin_once(timeout_sec=0.05)

        if message_b not in received_by_a or message_a not in received_by_b:
            missing = []
            if message_b not in received_by_a:
                missing.append("node A did not receive from node B")
            if message_a not in received_by_b:
                missing.append("node B did not receive from node A")
            error(f"ROS 2 communication test failed: {', '.join(missing)}")
            return 1

        log(f"Node A received: {received_by_a[0]}")
        log(f"Node B received: {received_by_b[0]}")
    except Exception as exc:
        error(f"ROS 2 Python test failed: {exc}")
        return 1
    finally:
        if executor is not None:
            executor.shutdown()
        for node in nodes:
            node.destroy_node()
        if initialized and rclpy.ok():
            rclpy.shutdown()

    log("ROS 2 two-way communication test passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())