"""api_server.py -- 本地 HTTP 控制面，让外部 AI（DSH / Claude / 脚本）直接接管这个软件。

设计要点：几何对象只活在主线程，所以所有 HTTP 请求都排队到 Qt 主线程执行，
HTTP 线程只负责等结果。这样外部调用和界面按钮走的是完全同一条路径，行为一致。
"""

import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from PySide6.QtCore import QObject, Qt, Signal


class _QuietServer(ThreadingHTTPServer):
    """连接类异常不打 Traceback：客户端断开是常态，不是故障。"""

    daemon_threads = True

    def handle_error(self, request, client_address):
        import sys
        exc = sys.exc_info()[1]
        if isinstance(exc, (BrokenPipeError, ConnectionResetError,
                            ConnectionAbortedError, TimeoutError)):
            return
        super().handle_error(request, client_address)


class _Bridge(QObject):
    request = Signal(str, object, object)


class ApiServer(QObject):
    def __init__(self, dispatch, port=8765, parent=None):
        super().__init__(parent)
        self._dispatch = dispatch
        self._port = int(port)
        self._httpd = None
        self._thread = None
        self._bridge = _Bridge()
        self._bridge.request.connect(self._on_request, Qt.QueuedConnection)

    # ------------------------------------------------------------ 主线程侧
    def _on_request(self, action, payload, box):
        try:
            box["result"] = self._dispatch(action, payload)
        except Exception as e:
            box["error"] = "%s: %s" % (type(e).__name__, e)
        finally:
            box["event"].set()

    def call(self, action, payload=None, timeout=600.0):
        box = {"event": threading.Event()}
        self._bridge.request.emit(action, payload or {}, box)
        if not box["event"].wait(timeout):
            raise TimeoutError("api timeout: %s" % action)
        if "error" in box:
            raise RuntimeError(box["error"])
        return box["result"]

    # ------------------------------------------------------------ 服务
    @property
    def port(self):
        return self._port

    def start(self):
        outer = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, fmt, *args):
                pass

            def _send(self, code, obj):
                body = json.dumps(obj, ensure_ascii=False, default=str).encode("utf-8")
                self.send_response(code)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                try:
                    self.wfile.write(body)
                except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                    # 客户端提前断开（浏览器刷新 / curl 超时 / 脚本 Ctrl+C）是常态，
                    # 不是错误：静默吞掉，否则 socketserver 会打整段 Traceback 并污染日志。
                    self.close_connection = True

            def _body(self):
                n = int(self.headers.get("Content-Length") or 0)
                if not n:
                    return {}
                raw = self.rfile.read(n)
                try:
                    return json.loads(raw.decode("utf-8"))
                except Exception:
                    return {}

            def do_OPTIONS(self):
                self.send_response(204)
                self.send_header("Access-Control-Allow-Origin", "*")
                self.send_header("Access-Control-Allow-Methods", "GET,POST,OPTIONS")
                self.send_header("Access-Control-Allow-Headers", "Content-Type")
                self.send_header("Content-Length", "0")
                self.end_headers()

            def do_GET(self):
                raw = self.path
                path, _, qs = raw.partition("?")
                path = path.rstrip("/") or "/"
                payload = {}
                if qs:
                    from urllib.parse import parse_qs
                    for k, v in parse_qs(qs).items():
                        payload[k] = v[0]
                    if "params" in payload and isinstance(payload["params"], str):
                        try:
                            payload["params"] = json.loads(payload["params"])
                        except Exception:
                            pass
                action = {
                    "/api/health": "health",
                    "/api/spec": "get_spec",
                    "/api/measure": "measure",
                    "/api/features": "list_features",
                    "/api/query": "query",
                    "/api/check": "check",
                    "/api/ops": "ops",
                    "/api/draft": "query",
                    "/api/faces": "query",
                }.get(path)
                if not action:
                    return self._send(404, {"ok": False, "error": "unknown path " + path})
                if path == "/api/draft":
                    payload.setdefault("kind", "draft")
                elif path == "/api/faces":
                    payload.setdefault("kind", "faces")
                try:
                    return self._send(200, {"ok": True, "data": outer.call(action, payload)})
                except Exception as e:
                    return self._send(500, {"ok": False, "error": str(e)})

            def do_POST(self):
                path = self.path.split("?")[0].rstrip("/") or "/"
                payload = self._body()
                action = {
                    "/api/spec": "set_spec",
                    "/api/build": "build",
                    "/api/nl": "nl",
                    "/api/export": "export",
                    "/api/query": "query",
                    "/api/check": "check",
                    "/api/import": "import",
                    "/api/undo": "undo",
                    "/api/redo": "redo",
                    "/api/draft": "query",
                    "/api/faces": "query",
                }.get(path)
                if not action:
                    return self._send(404, {"ok": False, "error": "unknown path " + path})
                if path == "/api/draft":
                    payload.setdefault("kind", "draft")
                elif path == "/api/faces":
                    payload.setdefault("kind", "faces")
                try:
                    return self._send(200, {"ok": True, "data": outer.call(action, payload)})
                except Exception as e:
                    return self._send(500, {"ok": False, "error": str(e)})

        last = None
        for port in range(self._port, self._port + 12):
            try:
                self._httpd = _QuietServer(("127.0.0.1", port), Handler)
                self._httpd.daemon_threads = True
                self._port = port
                break
            except OSError as e:
                last = e
                self._httpd = None
        if self._httpd is None:
            raise RuntimeError("端口都被占用: %s" % last)
        self._thread = threading.Thread(target=self._httpd.serve_forever, daemon=True)
        self._thread.start()
        return self._port

    def stop(self):
        if self._httpd is not None:
            try:
                self._httpd.shutdown()      # 停 serve_forever 循环
                self._httpd.server_close()  # 关监听 socket（端口立即释放）
            except Exception:
                pass
            self._httpd = None
        th = self._thread
        if th is not None and th.is_alive():
            try:
                th.join(2.0)               # 等线程收尾，避免退出时残留
            except Exception:
                pass
        self._thread = None
