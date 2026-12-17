"""Exercise the unmodified example_class_pubsub_executor against rmw_zenoh_cpp."""
import subprocess
import sys
import time

import rclpy
from std_msgs.msg import String


def check_executor(binary):
    node = rclpy.create_node("pico_example_test")
    messages = []
    sub = node.create_subscription(String, "topic", messages.append, 10)
    pub = node.create_publisher(String, "topic", 10)
    with subprocess.Popen(["stdbuf", "-oL", binary], stdout=subprocess.PIPE, text=True) as app:
        try:
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                if (pub.get_subscription_count() >= 2 and sub.get_publisher_count() >= 2
                        and any(m.data.startswith("Hello, world!") for m in messages)):
                    pub.publish(String(data="from_ros"))
                    time.sleep(0.5)
                    break
            else:
                raise RuntimeError("No timer publication or missing graph entities")
        finally:
            app.terminate()
            output, _ = app.communicate(timeout=5)
            node.destroy_node()
    assert "I heard: 'from_ros'" in output, output
    assert "I heard: 'Hello, world!" in output, output


if __name__ == "__main__":
    rclpy.init(args=[])
    try:
        check_executor(sys.argv[1])
    finally:
        rclpy.shutdown()
