"""Network load for experiment 3. XX
point 'vertex-spike' (password vertexspike); the board is 192.168.4.1.

Usage: python load_pc.py <seconds> [host]

Starts a UDP flood, a TCP stream and HTTP request loops, then asks the board to start
(GET /go). Stops after <seconds> and prints what it sent. Ctrl+C stops it earlier.
"""
import socket
import sys
import threading
import time
import urllib.request

seconds = float(sys.argv[1])
host = sys.argv[2]
udp_rate = float(sys.argv[3]) * 1e6 if len(sys.argv) > 3 else 4e6
stop = threading.Event()
sent = {"udp": 0, "tcp": 0, "http": 0, "http_err": 0}
lock = threading.Lock()


def add(key, n):
    with lock:
        sent[key] += n


def udp_flood():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    payload = b"u" * 1400
    t0, total = time.time(), 0
    while not stop.is_set():
        try:
            s.sendto(payload, (host, 5000))
            add("udp", len(payload))
            total += len(payload)
            ahead = total / udp_rate - (time.time() - t0)
            if ahead > 0.002:
                time.sleep(ahead)
        except OSError:
            time.sleep(0.01)


def tcp_stream():
    payload = b"t" * 4096
    while not stop.is_set():
        try:
            with socket.create_connection((host, 5001), timeout=3) as s:
                while not stop.is_set():
                    s.sendall(payload)
                    add("tcp", len(payload))
        except OSError:
            time.sleep(0.2)


def http_loop():
    while not stop.is_set():
        try:
            with urllib.request.urlopen(f"http://{host}/", timeout=3) as r:
                add("http", len(r.read()))
        except OSError:
            add("http_err", 1)
            time.sleep(0.05)


for attempt in range(10):
    try:
        urllib.request.urlopen(f"http://{host}/go", timeout=3).read()
        print("board told to go", flush=True)
        break
    except OSError as exc:
        print(f"GET /go failed ({exc}), retrying", flush=True)
        time.sleep(1)
else:
    sys.exit("the board did not answer /go")
threads = [threading.Thread(target=f, daemon=True)
           for f in (udp_flood, tcp_stream, http_loop, http_loop)]
for t in threads:
    t.start()
t0 = time.time()
try:
    while time.time() - t0 < seconds:
        time.sleep(5)
        with lock:
            print(f"[{time.time() - t0:6.0f} s] udp {sent['udp'] / 1e6:.0f} MB  tcp "
                  f"{sent['tcp'] / 1e6:.0f} MB  http {sent['http'] / 1e6:.1f} MB "
                  f"errors {sent['http_err']}", flush=True)
except KeyboardInterrupt:
    pass
stop.set()
print("stopped", flush=True)
