#!/usr/bin/env python3
"""Forward Isaac Sim /clock to the Jetson SIL container.

Isaac's bundled Humble and the container's Ubuntu Humble advertise the same
/clock type and do not deliver the messages. Run this with the same ROS
libraries the bridge is using. The container republishes the datagram as a
native Humble /clock.
"""

import argparse
import socket
import struct

import rclpy
from rosgraph_msgs.msg import Clock


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--address", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=39001)
    args = parser.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    dest = (args.address, args.port)
    rclpy.init()
    node = rclpy.create_node("sil_clock_relay")
    last_ns = -1

    def on_clock(msg: Clock) -> None:
        # The container republishes on /clock. Forwarding that echo makes the
        # stamp go backwards, and the wrapper then ignores /clock.
        nonlocal last_ns
        stamp_ns = msg.clock.sec * 1_000_000_000 + msg.clock.nanosec
        if stamp_ns <= last_ns:
            return
        last_ns = stamp_ns
        sock.sendto(struct.pack("<iI", msg.clock.sec, msg.clock.nanosec), dest)

    node.create_subscription(Clock, "/clock", on_clock, 10)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        sock.close()


if __name__ == "__main__":
    main()
