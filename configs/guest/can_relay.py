#!/usr/bin/env python3
"""Bridge SocketCAN can0-can3 to the host robospace frame socket."""

import socket
import struct
import sys
import threading
import time

HOST = sys.argv[1] if len(sys.argv) > 1 else "10.0.2.2"
PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 8772
CAN_RAW = 1
# Linux can_frame: id u32, dlc u8, pad 3, data 8.
FRAME = struct.Struct("<IB3x8s")


def open_can(name):
    while True:
        sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, CAN_RAW)
        try:
            sock.bind((name,))
            return sock
        except OSError:
            sock.close()
            time.sleep(0.5)


def connect_host():
    while True:
        try:
            return socket.create_connection((HOST, PORT), timeout=2)
        except OSError:
            time.sleep(1)


def send_can(sock, packed):
    # PCI CAN has a short TX queue. A full queue must not kill the relay.
    while True:
        try:
            sock.send(packed)
            return
        except OSError:
            time.sleep(0.01)


def main():
    channels = [(index, open_can(f"can{index}")) for index in range(4)]
    host = connect_host()
    host_lock = threading.Lock()

    def can_to_host(index, can):
        while True:
            try:
                raw = can.recv(16)
            except OSError:
                time.sleep(0.1)
                continue
            if len(raw) < 16:
                continue
            can_id, _dlc, data = FRAME.unpack(raw)
            payload = bytes([index, 0]) + (can_id & 0x7FF).to_bytes(2, "little") + data[:8]
            with host_lock:
                host.sendall(payload)

    def host_to_can():
        buf = b""
        while True:
            chunk = host.recv(4096)
            if not chunk:
                return
            buf += chunk
            while len(buf) >= 12:
                frame, buf = buf[:12], buf[12:]
                index = frame[0]
                can_id = int.from_bytes(frame[2:4], "little")
                data = frame[4:12]
                if index >= len(channels):
                    continue
                send_can(channels[index][1], FRAME.pack(can_id, 8, data))

    for index, can in channels:
        threading.Thread(target=can_to_host, args=(index, can), daemon=True).start()
    host_to_can()


if __name__ == "__main__":
    main()
