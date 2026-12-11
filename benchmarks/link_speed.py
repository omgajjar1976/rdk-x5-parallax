#!/usr/bin/env python3
"""Raw TCP speed of the link between PC and board, no ROS.
board:  python3 link_speed.py server <board ip>
PC:     python3 link_speed.py client <board ip>"""

import socket, sys, time

PORT, N = 5055, 300 * 1024 * 1024


def recvn(c, n):
    got = 0
    while got < n:
        b = c.recv(min(1 << 20, n - got))
        if not b:
            break
        got += len(b)
    return got


if sys.argv[1] == 'server':
    s = socket.socket()
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind((sys.argv[2], PORT))
    s.listen(1)
    s.settimeout(40)
    c, _ = s.accept()
    c.settimeout(40)
    recvn(c, N)
    c.sendall(b'k')  # laptop -> board
    c.sendall(bytes(N))
    recvn(c, 1)  # board -> laptop
    for size in (675840, 1351680):  # one NV12 pair, one bgr8 pair: send, get 1 byte back
        for _ in range(100):
            recvn(c, size)
            c.sendall(b'k')
else:
    c = socket.create_connection((sys.argv[2], PORT), timeout=40)
    buf = bytes(N)
    t = time.perf_counter()
    c.sendall(buf)
    recvn(c, 1)
    up = N * 8 / (time.perf_counter() - t) / 1e6
    t = time.perf_counter()
    recvn(c, N)
    down = N * 8 / (time.perf_counter() - t) / 1e6
    c.sendall(b'k')
    print(f'raw TCP: laptop -> board {up:.0f} Mbit/s | board -> laptop {down:.0f} Mbit/s')
    for name, size in (('one NV12 pair   0.68 MB', 675840), ('one bgr8 pair   1.35 MB', 1351680)):
        ms = []
        for _ in range(100):
            data = bytes(size)
            t = time.perf_counter()
            c.sendall(data)
            recvn(c, 1)
            ms.append(1e3 * (time.perf_counter() - t))
        ms.sort()
        print(f'  {name}: time to arrive median {ms[50]:.1f} ms, p95 {ms[95]:.1f} ms')
