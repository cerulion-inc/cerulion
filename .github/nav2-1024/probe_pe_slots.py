#!/usr/bin/env python3
import signal, sys, time
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterEvent

def main():
    rclpy.init()
    node = Node("cerulion_pe_slot_probe")
    sub = node.create_subscription(ParameterEvent, "/parameter_events", lambda msg: None, 10)
    print("PROBE_READY", flush=True)
    def _stop(signum, frame):
        raise SystemExit(0)
    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGINT, _stop)
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_subscription(sub)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
