from logger import error, log, warning


REQUEST_TOPIC = "/avc/messages/request"
REPLY_TOPIC = "/avc/messages/reply"


def main() -> int:
    try:
        import rclpy
        from std_msgs.msg import String
    except ImportError as exc:
        error(f"A required ROS 2 Python package is unavailable: {exc}")
        return 1

    node = None
    initialized = False
    try:
        rclpy.init()
        initialized = True
        node = rclpy.create_node("avc_message_host")
        reply_publisher = node.create_publisher(String, REPLY_TOPIC, 10)

        def handle_request(message: String) -> None:
            request_id, separator, text = message.data.partition("\t")
            if not separator:
                warning("Ignoring a client message with an invalid format")
                return

            log(f"Received from client: {text}")
            reply_publisher.publish(
                String(data=f"{request_id}\tHost received: {text}")
            )

        node.create_subscription(String, REQUEST_TOPIC, handle_request, 10)
        log(f"Host ready; listening on {REQUEST_TOPIC}")
        log(f"Host replies on {REPLY_TOPIC}")
        rclpy.spin(node)
    except KeyboardInterrupt:
        log("Host stopped")
    except Exception as exc:
        error(f"ROS 2 host failed: {exc}")
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if initialized and rclpy.ok():
            rclpy.shutdown()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())