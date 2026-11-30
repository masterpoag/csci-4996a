import sys
from time import monotonic
from uuid import uuid4

from logger import error, log


REQUEST_TOPIC = "/avc/messages/request"
REPLY_TOPIC = "/avc/messages/reply"
RESPONSE_TIMEOUT_SECONDS = 15.0
RETRY_INTERVAL_SECONDS = 0.5


def main() -> int:
    try:
        import rclpy
        from std_msgs.msg import String
    except ImportError as exc:
        error(f"A required ROS 2 Python package is unavailable: {exc}")
        return 1

    message_text = " ".join(sys.argv[1:]) or "Hello from the ROS client"
    request_id = uuid4().hex
    response_text = []
    node = None
    initialized = False
    try:
        rclpy.init()
        initialized = True
        node = rclpy.create_node("avc_message_client")
        publisher = node.create_publisher(String, REQUEST_TOPIC, 10)

        def handle_reply(message: String) -> None:
            reply_id, separator, text = message.data.partition("\t")
            if separator and reply_id == request_id:
                response_text.append(text)

        node.create_subscription(String, REPLY_TOPIC, handle_reply, 10)
        log(f"Looking for a host listening on {REQUEST_TOPIC}")

        request = String(data=f"{request_id}\t{message_text}")
        deadline = monotonic() + RESPONSE_TIMEOUT_SECONDS
        next_send = 0.0
        sent = False
        while monotonic() < deadline and not response_text:
            now = monotonic()
            if publisher.get_subscription_count() > 0 and now >= next_send:
                publisher.publish(request)
                if not sent:
                    log(f"Sent to host: {message_text}")
                    sent = True
                next_send = now + RETRY_INTERVAL_SECONDS
            rclpy.spin_once(node, timeout_sec=0.05)

        if not response_text:
            if sent:
                error("Timed out waiting for a reply from the ROS host")
            else:
                error("No ROS host found; start ros_host.py and try again")
            return 1

        log(f"Reply from host: {response_text[0]}")
    except KeyboardInterrupt:
        log("Client stopped")
    except Exception as exc:
        error(f"ROS 2 client failed: {exc}")
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if initialized and rclpy.ok():
            rclpy.shutdown()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())