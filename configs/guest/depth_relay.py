#!/usr/bin/env python3
"""Pull host Z16 depth frames and publish the official RealSense topic when ROS 2 is present."""

import socket
import struct
import sys
import time

HOST = sys.argv[1] if len(sys.argv) > 1 else "10.0.2.2"
PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 8775
MAGIC = b"DPTH"
HEADER = struct.Struct("<4sHHI")
TOPIC = "/camera/camera/depth/image_rect_raw"


def publisher():
    try:
        import rclpy
        from sensor_msgs.msg import Image
    except ImportError:
        return None, None
    rclpy.init(args=None)
    node = rclpy.create_node("robospace_depth")
    return node, node.create_publisher(Image, TOPIC, 10)


def read_exact(sock, size):
    chunks = bytearray()
    while len(chunks) < size:
        piece = sock.recv(size - len(chunks))
        if not piece:
            raise ConnectionError("depth socket closed")
        chunks.extend(piece)
    return bytes(chunks)


def publish(node, pub, width, height, payload):
    from sensor_msgs.msg import Image

    msg = Image()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = "camera_depth_optical_frame"
    msg.height = height
    msg.width = width
    msg.encoding = "16UC1"
    msg.is_bigendian = 0
    msg.step = width * 2
    msg.data = payload
    pub.publish(msg)


def session(node, pub):
    sock = socket.create_connection((HOST, PORT), timeout=5)
    sock.settimeout(5)
    try:
        while True:
            header = read_exact(sock, HEADER.size)
            magic, width, height, _seq = HEADER.unpack(header)
            if magic != MAGIC or width == 0 or height == 0:
                continue
            payload = read_exact(sock, width * height * 2)
            if node is not None and pub is not None:
                publish(node, pub, width, height, payload)
                import rclpy

                rclpy.spin_once(node, timeout_sec=0.0)
    finally:
        sock.close()


def main():
    node, pub = publisher()
    while True:
        try:
            session(node, pub)
        except OSError:
            time.sleep(1.0)


if __name__ == "__main__":
    main()
