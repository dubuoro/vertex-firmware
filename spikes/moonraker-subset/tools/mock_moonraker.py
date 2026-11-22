"""Mock of a Moonraker subset for the web spike (#27). Standard library only.

Usage: python mock_moonraker.py <www_dir> <log.jsonl> [port]

Serves the Mainsail files from <www_dir>, answers the HTTP endpoints and JSON-RPC methods it knows
with fixed values, and records every request Mainsail makes (and every method it calls) in
<log.jsonl>, so the subset the adapter needs can be read from what the client asked for.
A method or endpoint not in the tables is answered with an error and logged as UNKNOWN.
"""
import base64
import hashlib
import json
import os
import struct
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

WWW, LOG, PORT = sys.argv[1], sys.argv[2], int(sys.argv[3]) if len(sys.argv) > 3 else 8080
GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
LOG_LOCK = threading.Lock()
START = time.time()

# Printer objects: the fields the client reads. Values are fixed; the state snapshot of #28 feeds
# these in the real adapter.
OBJECTS = {
    "webhooks": {"state": "ready", "state_message": "Printer is ready"},
    "print_stats": {"state": "standby", "filename": "", "total_duration": 0.0, "print_duration": 0.0,
                    "filament_used": 0.0, "message": "", "info": {"total_layer": None, "current_layer": None}},
    "toolhead": {"position": [0.0, 0.0, 0.0, 0.0], "homed_axes": "", "print_time": 0.0,
                 "estimated_print_time": 0.0, "extruder": "extruder", "max_velocity": 300.0,
                 "max_accel": 3000.0, "minimum_cruise_ratio": 0.5, "square_corner_velocity": 5.0,
                 "axis_minimum": [0.0, 0.0, 0.0, 0.0], "axis_maximum": [220.0, 220.0, 250.0, 0.0],
                 "stalls": 0},
    "gcode_move": {"speed_factor": 1.0, "speed": 0.0, "extrude_factor": 1.0, "absolute_coordinates": True,
                   "absolute_extrude": True, "homing_origin": [0.0, 0.0, 0.0, 0.0],
                   "position": [0.0, 0.0, 0.0, 0.0], "gcode_position": [0.0, 0.0, 0.0, 0.0]},
    "heaters": {"available_heaters": ["extruder", "heater_bed"], "available_sensors": ["extruder", "heater_bed"],
                "available_monitors": []},
    "heater_bed": {"temperature": 25.0, "target": 0.0, "power": 0.0},
    "extruder": {"temperature": 25.0, "target": 0.0, "power": 0.0, "pressure_advance": 0.0,
                 "smooth_time": 0.04, "can_extrude": False},
    "fan": {"speed": 0.0, "rpm": None},
    "idle_timeout": {"state": "Idle", "printing_time": 0.0},
    "pause_resume": {"is_paused": False},
    "display_status": {"progress": 0.0, "message": None},
    "virtual_sdcard": {"file_path": None, "progress": 0.0, "is_active": False, "file_position": 0,
                       "file_size": 0},
    "motion_report": {"live_position": [0.0, 0.0, 0.0, 0.0], "live_velocity": 0.0,
                      "live_extruder_velocity": 0.0, "steppers": ["stepper_x", "stepper_y", "stepper_z", "extruder"],
                      "trapq": ["toolhead", "extruder"]},
    "system_stats": {"sysload": 0.0, "cputime": 0.0, "memavail": 0},
    "configfile": {"config": {}, "settings": {"printer": {"kinematics": "cartesian", "max_velocity": 300.0,
                                                          "max_accel": 3000.0},
                                              "extruder": {"min_temp": 0.0, "max_temp": 300.0},
                                              "heater_bed": {"min_temp": 0.0, "max_temp": 120.0}},
                   "warnings": [], "save_config_pending": False, "save_config_pending_items": {}},
}

SERVER_INFO = {"klippy_connected": True, "klippy_state": "ready", "components": [], "failed_components": [],
               "registered_directories": ["gcodes", "config"], "warnings": [], "websocket_count": 1,
               "moonraker_version": "v0.9.3-vertex", "api_version": [1, 5, 0], "api_version_string": "1.5.0"}
PRINTER_INFO = {"state": "ready", "state_message": "Printer is ready", "hostname": "vertex",
                "software_version": "vertex-spike", "cpu_info": "ESP32-S3",
                "klipper_path": "", "python_path": "", "log_file": "", "config_file": ""}


def log(kind, **fields):
    rec = {"t": round(time.time() - START, 3), "kind": kind, **fields}
    with LOG_LOCK:
        with open(LOG, "a", encoding="utf-8") as f:
            f.write(json.dumps(rec) + "\n")


def status_for(objects):
    """objects: dict name -> list of fields or None. Returns the fields we have for each."""
    out = {}
    for name in objects:
        if name in OBJECTS:
            fields = objects[name]
            out[name] = OBJECTS[name] if not fields else {k: v for k, v in OBJECTS[name].items() if k in fields}
    return out


def rpc(method, params):
    """Returns (ok, result_or_message)."""
    if method == "server.connection.identify":
        return True, {"connection_id": 1}
    if method == "server.info":
        return True, SERVER_INFO
    if method == "printer.info":
        return True, PRINTER_INFO
    if method == "printer.objects.list":
        return True, {"objects": sorted(OBJECTS)}
    if method in ("printer.objects.query", "printer.objects.subscribe"):
        return True, {"eventtime": time.time() - START, "status": status_for(params.get("objects", {}))}
    if method == "printer.gcode.script":
        return True, "ok"
    if method == "printer.gcode.help":
        return True, {"G28": "Home", "G1": "Move", "M104": "Set extruder temperature", "M140": "Set bed temperature"}
    if method == "server.config":
        return True, {"config": {"server": {}, "file_manager": {}}, "orig": {}, "files": []}
    if method == "server.temperature_store":
        n = 20
        return True, {"extruder": {"temperatures": [25.0] * n, "targets": [0.0] * n, "powers": [0.0] * n},
                      "heater_bed": {"temperatures": [25.0] * n, "targets": [0.0] * n, "powers": [0.0] * n}}
    if method == "server.gcode_store":
        return True, {"gcode_store": []}
    if method == "server.files.list":
        return True, []
    if method == "server.files.metadata":
        return True, {"filename": params.get("filename"), "size": 1234, "modified": time.time(), "slicer": "Vertex",
                      "estimated_time": 60, "filament_total": 100.0, "object_height": 10.0, "layer_height": 0.2,
                      "first_layer_height": 0.2, "thumbnails": []}
    if method == "server.files.get_directory":
        files = [{"filename": "test.gcode", "modified": time.time(), "size": 1234, "permissions": "rw"}] \
            if params.get("path") == "gcodes" else []
        return True, {"dirs": [], "files": files, "disk_usage": {"total": 0, "used": 0, "free": 0}, "root_info": {"name": "gcodes", "permissions": "rw"}}
    if method == "server.files.roots":
        return True, [{"name": "gcodes", "path": "/gcodes", "permissions": "rw"},
                      {"name": "config", "path": "/config", "permissions": "rw"}]
    if method == "server.database.list":
        return True, {"namespaces": ["mainsail"], "backups": []}
    if method == "server.database.get_item":
        return True, {"namespace": params.get("namespace"), "key": params.get("key"), "value": {}}
    if method == "server.database.post_item":
        return True, {"namespace": params.get("namespace"), "key": params.get("key"), "value": params.get("value")}
    if method == "machine.system_info":
        return True, {"system_info": {"cpu_info": {"cpu_count": 2, "bits": "32bit", "processor": "xtensa",
                                                   "cpu_desc": "ESP32-S3", "serial_number": "", "hardware_desc": "",
                                                   "model": "ESP32-S3", "total_memory": 0, "memory_units": "kB"},
                                      "sd_info": {}, "distribution": {"name": "vertex"}, "available_services": [],
                                      "service_state": {}, "virtualization": {"virt_type": "none", "virt_identifier": "none"}}}
    if method == "machine.proc_stats":
        return True, {"moonraker_stats": [], "throttled_state": None, "cpu_temp": None, "network": {}, "system_cpu_usage": {},
                      "system_memory": {}, "websocket_connections": 1}
    if method == "server.history.list":
        return True, {"count": 0, "jobs": []}
    if method == "server.history.totals":
        return True, {"job_totals": {"total_jobs": 0, "total_time": 0, "total_print_time": 0,
                                     "total_filament_used": 0, "longest_job": 0, "longest_print": 0}}
    if method == "server.job_queue.status":
        return True, {"queued_jobs": [], "queue_state": "ready"}
    if method == "machine.update.status":
        return True, {"version_info": {}, "github_rate_limit": 0, "github_requests_remaining": 0,
                      "github_limit_reset_time": 0, "busy": False}
    if method == "server.webcams.list":
        return True, {"webcams": []}
    if method == "access.get_api_key":
        return True, ""
    if method == "server.announcements.list":
        return True, {"entries": [], "feeds": []}
    if method == "server.spoolman.status":
        return True, {"spoolman_connected": False}
    return False, "Method not found"


# GET endpoints answered over HTTP, by path.
def http_get(path, query):
    if path == "/server/info":
        return SERVER_INFO
    if path == "/printer/info":
        return PRINTER_INFO
    if path == "/server/files/roots":
        return rpc("server.files.roots", {})[1]
    if path == "/server/files/list":
        return []
    if path == "/server/database/item":
        return {"namespace": query.get("namespace", [""])[0], "key": query.get("key", [""])[0], "value": {}}
    if path == "/access/oneshot_token":
        return "0" * 32
    if path == "/server/database/list":
        return rpc("server.database.list", {})[1]
    return None


def recv_exact(sock_file, n):
    buf = b""
    while len(buf) < n:
        chunk = sock_file.read(n - len(buf))
        if not chunk:
            raise EOFError
        buf += chunk
    return buf


def recv_frame(rfile):
    b1, b2 = recv_exact(rfile, 2)
    opcode, masked, length = b1 & 0x0F, b2 & 0x80, b2 & 0x7F
    if length == 126:
        length = struct.unpack(">H", recv_exact(rfile, 2))[0]
    elif length == 127:
        length = struct.unpack(">Q", recv_exact(rfile, 8))[0]
    mask = recv_exact(rfile, 4) if masked else b""
    data = recv_exact(rfile, length)
    if masked:
        data = bytes(b ^ mask[i % 4] for i, b in enumerate(data))
    return opcode, data


def send_frame(wfile, lock, payload, opcode=0x1):
    data = payload.encode() if isinstance(payload, str) else payload
    head = bytes([0x80 | opcode])
    if len(data) < 126:
        head += bytes([len(data)])
    elif len(data) < 65536:
        head += bytes([126]) + struct.pack(">H", len(data))
    else:
        head += bytes([127]) + struct.pack(">Q", len(data))
    with lock:
        wfile.write(head + data)
        wfile.flush()


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *args):
        pass

    def reply(self, code, body, ctype="application/json"):
        data = body if isinstance(body, bytes) else body.encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        url = urlparse(self.path)
        if url.path == "/websocket" and self.headers.get("Upgrade", "").lower() == "websocket":
            return self.websocket()
        api = url.path.startswith(("/server", "/printer", "/access", "/machine", "/api", "/websocket", "/gcodes", "/config"))
        if api:
            result = http_get(url.path, parse_qs(url.query))
            log("http", method="GET", path=url.path, query=url.query, known=result is not None)
            if result is None:
                return self.reply(404, json.dumps({"error": {"code": 404, "message": "Not Found"}}))
            return self.reply(200, json.dumps({"result": result}))
        rel = url.path.lstrip("/") or "index.html"
        full = os.path.normpath(os.path.join(WWW, rel))
        if not full.startswith(os.path.normpath(WWW)) or not os.path.isfile(full):
            full = os.path.join(WWW, "index.html")
        ctype = {"js": "text/javascript", "css": "text/css", "html": "text/html", "json": "application/json",
                 "svg": "image/svg+xml", "png": "image/png", "woff2": "font/woff2", "woff": "font/woff",
                 "webmanifest": "application/manifest+json"}.get(full.rsplit(".", 1)[-1], "application/octet-stream")
        with open(full, "rb") as f:
            self.reply(200, f.read(), ctype)

    def do_POST(self):
        length = int(self.headers.get("Content-Length", 0))
        body = self.rfile.read(length) if length else b""
        log("http", method="POST", path=urlparse(self.path).path, body=body[:200].decode("utf-8", "replace"), known=False)
        self.reply(404, json.dumps({"error": {"code": 404, "message": "Not Found"}}))

    def websocket(self):
        key = self.headers["Sec-WebSocket-Key"]
        accept = base64.b64encode(hashlib.sha1((key + GUID).encode()).digest()).decode()
        self.send_response(101, "Switching Protocols")
        self.send_header("Upgrade", "websocket")
        self.send_header("Connection", "Upgrade")
        self.send_header("Sec-WebSocket-Accept", accept)
        self.end_headers()
        self.wfile.flush()
        lock = threading.Lock()
        subscribed = {}
        stop = threading.Event()
        log("ws", event="open")

        def pusher():
            while not stop.wait(1.0):
                # A moving value, to see the client follow the subscription.
                OBJECTS["extruder"]["temperature"] = round(OBJECTS["extruder"]["temperature"] + 0.5, 1)
                if subscribed:
                    msg = {"jsonrpc": "2.0", "method": "notify_status_update",
                           "params": [status_for(subscribed), time.time() - START]}
                    try:
                        send_frame(self.wfile, lock, json.dumps(msg))
                    except OSError:
                        return

        threading.Thread(target=pusher, daemon=True).start()
        try:
            while True:
                opcode, data = recv_frame(self.rfile)
                if opcode == 0x8:
                    break
                if opcode == 0x9:
                    send_frame(self.wfile, lock, data, 0xA)
                    continue
                if opcode != 0x1:
                    continue
                req = json.loads(data)
                # A JSON-RPC batch is an array: Mainsail sends them, and the answer is an array too.
                batch = isinstance(req, list)
                responses = []
                for item in req if batch else [req]:
                    method, params, rid = item.get("method"), item.get("params") or {}, item.get("id")
                    ok, result = rpc(method, params if isinstance(params, dict) else {})
                    log("rpc", method=method, params=json.dumps(params)[:300], known=ok, batch=batch)
                    if method == "printer.objects.subscribe" and isinstance(params, dict):
                        subscribed.update(params.get("objects", {}))
                    if rid is not None:
                        resp = {"jsonrpc": "2.0", "id": rid}
                        if ok:
                            resp["result"] = result
                        else:
                            resp["error"] = {"code": -32601, "message": result}
                        responses.append(resp)
                if responses:
                    send_frame(self.wfile, lock, json.dumps(responses if batch else responses[0]))
                for item in req if batch else [req]:
                    if item.get("method") == "printer.gcode.script":
                        # The console shows what arrives here, not the result of the call.
                        script = str((item.get("params") or {}).get("script"))
                        note = {"jsonrpc": "2.0", "method": "notify_gcode_response",
                                "params": ["// vertex: command accepted: " + script]}
                        send_frame(self.wfile, lock, json.dumps(note))
        except (EOFError, OSError, json.JSONDecodeError):
            pass
        finally:
            stop.set()
            log("ws", event="close")
            self.close_connection = True


if __name__ == "__main__":
    open(LOG, "w").close()
    print(f"serving {WWW} on http://127.0.0.1:{PORT}, log {LOG}")
    ThreadingHTTPServer(("127.0.0.1", PORT), Handler).serve_forever()
