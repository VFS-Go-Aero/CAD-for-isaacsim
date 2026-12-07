#!/usr/bin/env python3
"""Republish the host clock relay as this container's /clock."""

import socket
import struct

import rclpy
from builtin_interfaces.msg import Time
from rosgraph_msgs.msg import Clock


def main() -> None:
    rclpy.init()
    node = rclpy.create_node("sil_clock_relay")
    port = int(node.declare_parameter("port", 39001).value)
    pub = node.create_publisher(Clock, "/clock", 10)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", port))
    sock.setblocking(False)

    def drain() -> None:
        while True:
            try:
                data, _ = sock.recvfrom(16)
            except BlockingIOError:
                return
            sec, nsec = struct.unpack("<iI", data)
            pub.publish(Clock(clock=Time(sec=sec, nanosec=nsec)))

    node.create_timer(0.02, drain)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        sock.close()


if __name__ == "__main__":
    main()
