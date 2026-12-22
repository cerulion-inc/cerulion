#!/usr/bin/env python3
import signal, sys
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterEvent

def main():
    rclpy.init()
    node = Node("cerulion_v220_peer")
    sub = node.create_subscription(ParameterEvent, "/parameter_events", lambda msg: None, 10)
    node.get_logger().info("v220_peer started")
    def _stop(signum, frame):
        raise SystemExit(0)
    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGINT, _stop)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_subscription(sub)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
