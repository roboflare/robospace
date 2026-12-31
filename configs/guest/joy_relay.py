#!/usr/bin/env python3
"""Expose a virtual Xbox 360 pad fed by the host robospace joy socket."""

import fcntl
import os
import socket
import struct
import sys
import time

HOST = sys.argv[1] if len(sys.argv) > 1 else "10.0.2.2"
PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 8774
FRAME_LEN = 14
IDLE_S = 0.2
FRAME = struct.Struct("<H6h")

# linux/uinput.h and linux/input-event-codes.h
UI_SET_EVBIT = 0x40045564
UI_SET_KEYBIT = 0x40045565
UI_SET_ABSBIT = 0x40045567
UI_DEV_CREATE = 0x5501
UI_DEV_DESTROY = 0x5502
EV_SYN = 0x00
EV_KEY = 0x01
EV_ABS = 0x03
SYN_REPORT = 0
BUS_USB = 0x03
VENDOR = 0x045E
PRODUCT = 0x028E
ABS_X, ABS_Y, ABS_Z = 0x00, 0x01, 0x02
ABS_RX, ABS_RY, ABS_RZ = 0x03, 0x04, 0x05
AXES = (ABS_X, ABS_Y, ABS_Z, ABS_RX, ABS_RY, ABS_RZ)
# A B X Y LB RB back start guide LS RS
BUTTONS = (0x130, 0x131, 0x133, 0x134, 0x136, 0x137, 0x13A, 0x13B, 0x13C, 0x13D, 0x13E)
# Native `struct input_event`: two longs for timeval, then type, code, value.
EVENT = struct.Struct("@llHHi")
USER_DEV = struct.Struct("<80s4H I 64i 64i 64i 64i")


def idle_axes():
    return (0, 0, -32767, 0, 0, -32767)


def emit(fd, ev_type, code, value):
    now = time.time()
    sec = int(now)
    usec = int((now - sec) * 1_000_000)
    os.write(fd, EVENT.pack(sec, usec, ev_type, code, value))


def open_uinput():
    while True:
        try:
            return os.open("/dev/uinput", os.O_WRONLY | os.O_NONBLOCK)
        except OSError:
            time.sleep(0.5)


def create_pad():
    fd = open_uinput()
    fcntl.ioctl(fd, UI_SET_EVBIT, EV_KEY)
    fcntl.ioctl(fd, UI_SET_EVBIT, EV_ABS)
    fcntl.ioctl(fd, UI_SET_EVBIT, EV_SYN)
    for code in BUTTONS:
        fcntl.ioctl(fd, UI_SET_KEYBIT, code)
    absmax = [0] * 64
    absmin = [0] * 64
    absfuzz = [0] * 64
    absflat = [0] * 64
    for axis in (ABS_X, ABS_Y, ABS_RX, ABS_RY):
        absmin[axis] = -32768
        absmax[axis] = 32767
        absflat[axis] = 128
    for axis in (ABS_Z, ABS_RZ):
        absmin[axis] = -32768
        absmax[axis] = 32767
    name = b"Microsoft X-Box 360 pad"
    os.write(
        fd,
        USER_DEV.pack(
            name,
            BUS_USB,
            VENDOR,
            PRODUCT,
            0x0110,
            0,
            *absmax,
            *absmin,
            *absfuzz,
            *absflat,
        ),
    )
    fcntl.ioctl(fd, UI_DEV_CREATE)
    time.sleep(0.2)
    for node in ("/dev/input/js0", "/dev/input/event0", "/dev/input/event1"):
        try:
            os.chmod(node, 0o666)
        except OSError:
            pass
    try:
        for entry in os.listdir("/dev/input"):
            if entry.startswith("js") or entry.startswith("event"):
                os.chmod(os.path.join("/dev/input", entry), 0o666)
    except OSError:
        pass
    return fd


def apply(fd, buttons, axes, previous):
    prev_buttons, prev_axes = previous
    changed = False
    for index, code in enumerate(BUTTONS):
        value = 1 if buttons & (1 << index) else 0
        if prev_buttons is None or ((prev_buttons >> index) & 1) != value:
            emit(fd, EV_KEY, code, value)
            changed = True
    for index, code in enumerate(AXES):
        value = axes[index]
        if prev_axes is None or prev_axes[index] != value:
            emit(fd, EV_ABS, code, value)
            changed = True
    if changed:
        emit(fd, EV_SYN, SYN_REPORT, 0)
    return (buttons, axes)


def decode(frame):
    buttons, *axes = FRAME.unpack(frame)
    return buttons, tuple(axes)


def connect():
    while True:
        try:
            sock = socket.create_connection((HOST, PORT), timeout=2)
            sock.settimeout(0.05)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            return sock
        except OSError:
            time.sleep(1)


def main():
    fd = create_pad()
    previous = (None, None)
    previous = apply(fd, 0, idle_axes(), previous)
    sock = None
    buf = b""
    last = 0.0
    idle = False
    try:
        while True:
            if sock is None:
                sock = connect()
                buf = b""
            try:
                chunk = sock.recv(4096)
                if not chunk:
                    sock.close()
                    sock = None
                    continue
                buf += chunk
                while len(buf) >= FRAME_LEN:
                    frame, buf = buf[:FRAME_LEN], buf[FRAME_LEN:]
                    buttons, axes = decode(frame)
                    previous = apply(fd, buttons, axes, previous)
                    last = time.monotonic()
                    idle = False
            except socket.timeout:
                pass
            except OSError:
                if sock is not None:
                    sock.close()
                sock = None
            if last and not idle and time.monotonic() - last > IDLE_S:
                previous = apply(fd, 0, idle_axes(), previous)
                idle = True
    finally:
        try:
            fcntl.ioctl(fd, UI_DEV_DESTROY)
        except OSError:
            pass
        os.close(fd)


if __name__ == "__main__":
    main()
