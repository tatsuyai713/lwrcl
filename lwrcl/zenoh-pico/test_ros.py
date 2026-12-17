"""Run with a local rmw_zenohd and the HOST_ONCE executable."""
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String, UInt8MultiArray


def check(binary, message):
    node = rclpy.create_node("pico_test")
    pub = node.create_publisher(type(message), "stm32_in", 1)
    result = []
    sub = node.create_subscription(type(message), "stm32_out", result.append, 1)
    with subprocess.Popen([binary]) as process:
        try:
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline and not result:
                rclpy.spin_once(node, timeout_sec=0.1)
                if pub.get_subscription_count() and sub.get_publisher_count():
                    pub.publish(message)
            assert result == [message], result
            assert process.wait(timeout=5) == 0
        finally:
            if process.poll() is None:
                process.terminate()
            node.destroy_node()


if __name__ == "__main__":
    rclpy.init(args=[])
    try:
        sample = Twist()
        sample.linear.x = 1.25
        sample.angular.z = -3.5
        if "--array" in sys.argv:
            sample = UInt8MultiArray(data=list(range(256)))
        elif "--twist" not in sys.argv:
            sample = String(data="テスト")
        check(sys.argv[1], sample)
    finally:
        rclpy.shutdown()
