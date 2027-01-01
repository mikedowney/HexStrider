"""Web server: standard library only. Serves the UI, streams robot state (Server-Sent Events) and takes commands (POST)."""
import json
import os
import socket
import threading
import time
from urllib.parse import parse_qs
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from .robot import CommandError
from .script import MAX_TEXT, ScriptStore

WEB_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web")
MAX_BODY = 4096

def make_handler(robot, pad=None, imu=None, camera=None, scripts=None):
    scripts = scripts or ScriptStore()

    def snap():
        d = robot.snapshot()
        if pad is not None:
            d["pad"] = pad.status()
        if imu is not None:
            d["imu"] = imu.status()
        if camera is not None:
            d["cam"] = camera.status()
        return d

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"
        server_version = "pxhex"

        def log_message(self, fmt, *args):          # keep the console quiet
            pass

        def _send(self, code, body, ctype="application/json", extra=None):
            if isinstance(body, (dict, list)):
                body = json.dumps(body)
            if isinstance(body, str):
                body = body.encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            if self.close_connection:
                self.send_header("Connection", "close")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            try:
                if path in ("/", "/index.html"):
                    with open(os.path.join(WEB_DIR, "index.html"), "rb") as f:
                        self._send(200, f.read(), "text/html; charset=utf-8")
                elif path in ("/docs", "/docs.html"):
                    with open(os.path.join(WEB_DIR, "docs.html"), "rb") as f:
                        self._send(200, f.read(), "text/html; charset=utf-8")
                elif path == "/favicon.ico":
                    self.send_response(204)
                    self.send_header("Content-Length", "0")
                    self.end_headers()
                elif path == "/api/info":
                    self._send(200, robot.info())
                elif path == "/api/state":
                    self._send(200, snap())
                elif path == "/api/scripts":
                    self._send(200, scripts.list())
                elif path == "/api/script":
                    q = parse_qs(self.path.partition("?")[2])
                    try:
                        self._send(200, {"ok": True, "text": scripts.read(q.get("where", [""])[0], q.get("name", [""])[0])})
                    except (OSError, ValueError) as e:
                        self._send(404, {"ok": False, "error": "cannot open this script: %s" % (e.strerror if isinstance(e, OSError) else e)})
                elif path == "/api/history":
                    self._send(200, robot.supply_history())
                elif path == "/api/events":
                    self._events()
                elif path == "/camera.mjpg":
                    self._video()
                else:
                    self._send(404, {"ok": False, "error": "not found"})
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass

        def _video(self):
            """Motion JPEG: always the newest frame, so a slow link drops frames instead of falling behind."""
            self.close_connection = True
            if camera is None:
                return self._send(404, {"ok": False, "error": "no camera"})
            try:
                camera.join()
            except CommandError as e:
                return self._send(503, {"ok": False, "error": str(e)})
            try:
                self.connection.settimeout(10.0)                 # a viewer that vanished must not hold the camera on
                self.connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 65536)
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Connection", "close")
                self.end_headers()
                seen, t0 = 0, time.monotonic()
                while not self.server.stopping.is_set():
                    got = camera.next_frame(seen)
                    if got is None:
                        if time.monotonic() - t0 > 15.0:
                            break                                # nothing for a long time: let the page reconnect
                        continue
                    seen, jpg = got
                    t0 = time.monotonic()
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg) + jpg + b"\r\n")
            except OSError:
                pass
            finally:
                camera.leave()

        def _events(self):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "keep-alive")
            self.end_headers()
            try:
                while not self.server.stopping.is_set():
                    self.wfile.write(("data: " + json.dumps(snap()) + "\n\n").encode("utf-8"))
                    self.wfile.flush()
                    time.sleep(0.05)
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                pass
            self.close_connection = True

        def do_POST(self):
            path = self.path.split("?", 1)[0]
            if path not in ("/api/cmd", "/api/script"):
                self.close_connection = True
                return self._send(404, {"ok": False, "error": "not found"})
            try:
                n = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                n = -1
            if path == "/api/script" and self.headers.get("Content-Type", "").split(";")[0].strip() != "application/json":
                self.close_connection = True          # keeps other web sites from posting here through the browser
                return self._send(415, {"ok": False, "error": "send JSON"})
            if n <= 0 or n > (MAX_BODY if path == "/api/cmd" else 6 * MAX_TEXT + MAX_BODY):
                self.close_connection = True      # the body is unread, so this connection cannot be reused
                return self._send(400, {"ok": False, "error": "bad body size"})
            try:
                msg = json.loads(self.rfile.read(n).decode("utf-8"))
                if not isinstance(msg, dict):
                    raise ValueError("expected an object")
            except (ValueError, UnicodeDecodeError) as e:
                return self._send(400, {"ok": False, "error": "bad JSON: %s" % e})
            if path == "/api/script":
                return self._script(msg)
            try:
                if str(msg.get("type", "")).startswith("gp_"):
                    if pad is None:
                        raise CommandError("gamepad support is off")
                    result = pad.command(msg)
                elif str(msg.get("type", "")).startswith("imu_"):
                    if imu is None:
                        raise CommandError("the IMU is off")
                    result = imu.command(msg)
                elif str(msg.get("type", "")).startswith("cam_"):
                    if camera is None:
                        raise CommandError("the camera is off")
                    result = camera.command(msg)
                else:
                    result = robot.command(msg)
                self._send(200, {"ok": True, "message": result})
            except CommandError as e:
                self._send(409, {"ok": False, "error": str(e)})
            except Exception as e:                      # never leave the browser hanging on an unexpected failure
                self._send(500, {"ok": False, "error": "internal error: %s" % e})

        def _script(self, msg):
            """Script files and starting a script: op = check, run, save, delete."""
            op, text = msg.get("op"), msg.get("text")
            try:
                if op in ("check", "run", "save") and not isinstance(text, str):
                    raise CommandError("no script text")
                if op == "check":
                    self._send(200, dict(robot.script.check(text), ok=True))
                elif op == "run":
                    self._send(200, {"ok": True, "message": robot.script.start(msg.get("name") or "unnamed", text)})
                elif op == "save":
                    try:
                        self._send(200, {"ok": True, "name": scripts.save(msg.get("name"), text, msg.get("replace") is True)})
                    except FileExistsError:
                        self._send(409, {"ok": False, "exists": True, "error": "a script with this name exists already"})
                elif op == "delete":
                    scripts.delete(msg.get("name")); self._send(200, {"ok": True})
                else:
                    raise CommandError("unknown script command")
            except (CommandError, ValueError) as e:
                self._send(409, {"ok": False, "error": str(e)})
            except OSError as e:
                self._send(500, {"ok": False, "error": "the file could not be written: %s" % e.strerror})

    return Handler

class Server(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def handle_error(self, request, client_address):
        import sys
        if isinstance(sys.exc_info()[1], (ConnectionError, OSError)):
            return                                  # a browser went away mid-response: not worth a traceback
        ThreadingHTTPServer.handle_error(self, request, client_address)

def serve(robot, host, port, pad=None, imu=None, camera=None, scripts=None):
    """Create (but do not start) the HTTP server."""
    srv = Server((host, port), make_handler(robot, pad, imu, camera, scripts))
    srv.stopping = threading.Event()
    return srv
