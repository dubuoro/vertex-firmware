"""Command the main board over its WebSocket, to try the server without an interface (#185).

    python tools/web_client.py <address> status
    python tools/web_client.py <address> script "G28"        (lines separated by a newline)
    python tools/web_client.py <address> stop
    python tools/web_client.py <address> watch

Standard library only. It sends no Origin, which the board accepts.
"""

import base64
import json
import os
import socket
import struct
import sys

PORT = 7125
TEXT = 1
CLOSE = 8
OBJECTS = {"webhooks": None, "toolhead": None, "gcode_move": None, "print_stats": None}


def encode_text(payload: str, mask: bytes) -> bytes:
    """One masked text frame, as a client has to send it (RFC 6455 §5)."""
    data = payload.encode()
    head = bytes([0x80 | TEXT])
    if len(data) < 126:
        head += bytes([0x80 | len(data)])
    elif len(data) < 0x10000:
        head += bytes([0x80 | 126]) + struct.pack(">H", len(data))
    else:
        head += bytes([0x80 | 127]) + struct.pack(">Q", len(data))
    return head + mask + bytes(b ^ mask[i % 4] for i, b in enumerate(data))


def decode_frame(buffer: bytes):
    """The opcode, payload and length of the first frame, or None while it is not whole."""
    if len(buffer) < 2:
        return None
    length, at = buffer[1] & 0x7F, 2
    if length >= 126:
        size = 2 if length == 126 else 8
        if len(buffer) < at + size:
            return None
        length, at = int.from_bytes(buffer[at : at + size], "big"), at + size
    mask = b""
    if buffer[1] & 0x80:
        mask, at = buffer[at : at + 4], at + 4
    if len(buffer) < at + length:
        return None
    payload = buffer[at : at + length]
    if mask:
        payload = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
    return buffer[0] & 0x0F, payload, at + length


def connect(address: str):
    """The socket and what came after the handshake."""
    link = socket.create_connection((address, PORT), timeout=5)
    key = base64.b64encode(os.urandom(16)).decode()
    link.sendall(
        f"GET /websocket HTTP/1.1\r\nHost: {address}:{PORT}\r\nUpgrade: websocket\r\n"
        f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\n"
        "Sec-WebSocket-Version: 13\r\n\r\n".encode()
    )
    head = b""
    while b"\r\n\r\n" not in head:
        part = link.recv(4096)
        if not part:
            raise ConnectionError("closed during the handshake")
        head += part
    head, rest = head.split(b"\r\n\r\n", 1)
    if b" 101 " not in head.split(b"\r\n")[0] + b" ":
        raise ConnectionError(head.decode(errors="replace"))
    return link, rest


def messages(link, buffer: bytes):
    while True:
        frame = decode_frame(buffer)
        if frame is None:
            part = link.recv(4096)
            if not part:
                return
            buffer += part
            continue
        opcode, payload, used = frame
        buffer = buffer[used:]
        if opcode == CLOSE:
            return
        if opcode == TEXT:
            yield payload.decode(errors="replace")


def request(command: str, argument: str):
    method, params = {
        "status": ("printer.objects.query", {"objects": OBJECTS}),
        "watch": ("printer.objects.subscribe", {"objects": OBJECTS}),
        "script": ("printer.gcode.script", {"script": argument}),
        "stop": ("printer.emergency_stop", {}),
    }[command]
    return {"jsonrpc": "2.0", "method": method, "params": params, "id": 1}


def main(argv) -> int:
    if len(argv) < 2 or argv[1] not in ("status", "watch", "script", "stop"):
        print(__doc__)
        return 2
    address, command = argv[0], argv[1]
    link, rest = connect(address)
    with link:
        link.sendall(encode_text(json.dumps(request(command, " ".join(argv[2:]))), os.urandom(4)))
        # A homing takes longer than a handshake; a watch has no end.
        link.settimeout(None if command == "watch" else 120)
        for text in messages(link, rest):
            print(text, flush=True)
            reply = json.loads(text)
            if command != "watch" and reply.get("id") == 1:
                return 1 if "error" in reply else 0
    print("closed by the board", file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
