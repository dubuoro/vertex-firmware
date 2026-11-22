"""Realistic web load for experiment 8 of issue #22:
python load_realistic.py BOARD_IP SECONDS [UPLOAD_KB_PER_S [HTTP_PER_S [GO_QUERY]]].

Starts the run (GET /go), then for SECONDS: HTTP GET / at 20 requests per second, a WebSocket
client on /ws that reads the status frames (the board pushes them at 10 Hz), and an upload to the
TCP sink on port 5001 (1,000 KB/s and 20 requests per second unless given). Prints what each part did. Standard library only; run it
from the PC on Ethernet, as tools/load_pc.py is run for experiments 3 and 5.
"""

import base64
import os
import socket
import sys
import threading
import time
import urllib.request

HTTP_RATE = 20  # requests per second
UPLOAD_BYTES_PER_S = 1_000_000
START = time.monotonic()

stop = threading.Event()
stats = {"http_ok": 0, "http_err": 0, "ws_frames": 0, "ws_bytes": 0, "ws_err": 0, "tcp_bytes": 0, "tcp_err": 0}


def http_load(ip):
    period = 1.0 / HTTP_RATE
    next_at = time.monotonic()
    while not stop.is_set():
        try:
            with urllib.request.urlopen(f"http://{ip}/", timeout=2) as r:
                r.read()
            stats["http_ok"] += 1
        except OSError:
            stats["http_err"] += 1
        next_at += period
        time.sleep(max(0.0, next_at - time.monotonic()))


def read_exact(sock, n):
    data = b""
    while len(data) < n:
        chunk = sock.recv(n - len(data))
        if not chunk:
            raise OSError("closed")
        data += chunk
    return data


def ws_client(ip):
    while not stop.is_set():
        try:
            sock = socket.create_connection((ip, 80), timeout=3)
            key = base64.b64encode(os.urandom(16)).decode()
            request = (
                f"GET /ws HTTP/1.1\r\nHost: {ip}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n"
            )
            sock.sendall(request.encode())
            response = b""
            while b"\r\n\r\n" not in response:
                response += sock.recv(1024)
            if b" 101 " not in response.split(b"\r\n")[0] + b" ":
                raise OSError("no upgrade")
            sock.settimeout(5)
            while not stop.is_set():
                head = read_exact(sock, 2)
                length = head[1] & 0x7F
                if length == 126:
                    length = int.from_bytes(read_exact(sock, 2), "big")
                elif length == 127:
                    length = int.from_bytes(read_exact(sock, 8), "big")
                payload = read_exact(sock, length)
                stats["ws_frames"] += 1
                stats["ws_bytes"] += len(payload)
        except OSError:
            stats["ws_err"] += 1
            time.sleep(1)


def tcp_upload(ip):
    chunk = bytes(1000)
    while not stop.is_set():
        try:
            sock = socket.create_connection((ip, 5001), timeout=3)
            began = time.monotonic()
            sent = 0
            while not stop.is_set():
                # Paced by elapsed time: the sleep of Windows rounds to 15.6 ms, so a sleep per
                # chunk gave about half of the rate asked for.
                due = int((time.monotonic() - began) * UPLOAD_BYTES_PER_S)
                while sent < due:
                    sock.sendall(chunk)
                    sent += len(chunk)
                    stats["tcp_bytes"] += len(chunk)
                time.sleep(0.005)
        except OSError:
            stats["tcp_err"] += 1
            time.sleep(1)


def main():
    global UPLOAD_BYTES_PER_S, HTTP_RATE
    if len(sys.argv) not in (3, 4, 5, 6):
        print(__doc__)
        return 2
    ip, seconds = sys.argv[1], float(sys.argv[2])
    if len(sys.argv) >= 4:
        UPLOAD_BYTES_PER_S = int(float(sys.argv[3]) * 1000)
    if len(sys.argv) >= 5:
        HTTP_RATE = int(sys.argv[4])
    query = "?" + sys.argv[5] if len(sys.argv) == 6 else ""
    print(f"upload {UPLOAD_BYTES_PER_S} B/s, HTTP {HTTP_RATE} req/s, {seconds:.0f} s")
    with urllib.request.urlopen(f"http://{ip}/go{query}", timeout=5) as r:
        print("go:", r.read().decode().strip())
    threads = [threading.Thread(target=f, args=(ip,), daemon=True) for f in (http_load, ws_client, tcp_upload)]
    for t in threads:
        t.start()
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        time.sleep(30)
        print(f"[{seconds - (end - time.monotonic()):6.0f} s] {stats}", flush=True)
    stop.set()
    for t in threads:
        t.join(timeout=5)
    print("final:", stats)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
