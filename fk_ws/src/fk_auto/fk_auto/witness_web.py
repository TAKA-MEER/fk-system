"""仮の画面の HTTP の配役（DetailedDesign-witness.md §4。ROS なし）。

ThreadingHTTPServer を標準ライブラリで立て、1 枚のページ（fk_auto のパッケージの資源。
外部のライブラリを使わない）と JSON の読み書きを返す。
HTTP のスレッドは受け箱（queue.Queue）に積むだけ。口や WitnessRunner を呼ばない
（WitnessRunner は ROS の実行器の周期で受け箱を読む）。

POST /api/witness/start は JSON の形と 3 つの値の範囲をここで確かめる（範囲の外は受けない）。
範囲の内の値だけが受け箱に入る。POST の応答は受け付けたことだけを返す（結果は GET で読む）。
"""
from __future__ import annotations

import json
import os
import queue
import threading
from dataclasses import asdict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Callable, Dict, Optional

# 受け箱の指示の形（HTTP の스レッドが積むだけ。ROS の周期で WitnessRunner へ渡す）:
#   ("start", raise_height_mm, range_target_mm, lower_max_mm)
#   ("stop",) / ("continue",) / ("abort",) / ("stow_confirm",)


def load_resource(name: str) -> str:
    path = os.path.join(os.path.dirname(__file__), "witness_web", name)
    with open(path, "r", encoding="utf-8") as f:
        return f.read()


def validate_start_payload(payload, limits: Dict) -> tuple:
    """POST /api/witness/start の身体が 3 つの値の範囲内か。

    limits は {"raise_max_mm": ..., "range_min_mm": 60, "range_max_mm": 400,
    "lower_min_mm": 1, "lower_max_mm": 600}（§5 と §13.1 の腕の範囲）。
    戻りは (ok, reason, (raise, range_target, lower_max))。範囲の外・形が違うものは受けない。
    """
    if not isinstance(payload, dict):
        return (False, "bad_argument", None)
    vals = {}
    for key in ("raise_height_mm", "range_target_mm", "lower_max_mm"):
        v = payload.get(key)
        if isinstance(v, bool) or not isinstance(v, (int, float)):
            return (False, "bad_argument", None)
        vals[key] = float(v)
    raise_h = vals["raise_height_mm"]
    range_t = vals["range_target_mm"]
    lower_m = vals["lower_max_mm"]
    if not (0.0 < raise_h <= float(limits["raise_max_mm"])):
        return (False, "bad_argument", None)
    if not (limits["range_min_mm"] <= range_t <= limits["range_max_mm"]):
        return (False, "bad_argument", None)
    if not (limits["lower_min_mm"] <= lower_m <= limits["lower_max_mm"]):
        return (False, "bad_argument", None)
    return (True, "", (raise_h, range_t, lower_m))


class WitnessWebServer:
    """ThreadingHTTPServer の入れ物。受け箱・view・既定値を渡す。"""

    def __init__(self, host: str, port: int, inbox: "queue.Queue",
                 view_fn: Callable, defaults: Dict, limits: Dict):
        self._inbox = inbox
        self._view_fn = view_fn
        self._defaults = defaults
        self._limits = limits
        server_self = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):  # 試験中・実機でログにうるさいので落とす
                pass

            def _send(self, code: int, body, content_type="application/json"):
                if isinstance(body, dict):
                    data = json.dumps(body).encode("utf-8")
                elif isinstance(body, str):
                    data = body.encode("utf-8")
                else:
                    data = body
                self.send_response(code)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            def do_GET(self):
                if self.path == "/":
                    self._send(200, load_resource("index.html"), "text/html; charset=utf-8")
                elif self.path == "/app.js":
                    self._send(200, load_resource("app.js"),
                               "application/javascript; charset=utf-8")
                elif self.path == "/page.js":
                    self._send(200, load_resource("page.js"),
                               "application/javascript; charset=utf-8")
                elif self.path == "/api/witness":
                    view = server_self._view_fn()
                    self._send(200, {"view": asdict(view),
                                     "defaults": server_self._defaults})
                else:
                    self._send(404, {"accepted": False, "reject_reason": "not_found"})

            def do_POST(self):
                n = int(self.headers.get("Content-Length") or 0)
                raw = self.rfile.read(n) if n > 0 else b""
                try:
                    payload = json.loads(raw) if raw else {}
                except ValueError:
                    self._send(400, {"accepted": False, "reject_reason": "bad_argument"})
                    return
                if self.path == "/api/witness/start":
                    ok, reason, vals = validate_start_payload(
                        payload, server_self._limits)
                    if not ok:
                        self._send(400, {"accepted": False, "reject_reason": reason})
                        return
                    server_self._inbox.put(("start", vals[0], vals[1], vals[2]))
                    self._send(202, {"accepted": True})
                elif self.path == "/api/witness/stop":
                    server_self._inbox.put(("stop",))
                    self._send(202, {"accepted": True})
                elif self.path == "/api/witness/continue":
                    server_self._inbox.put(("continue",))
                    self._send(202, {"accepted": True})
                elif self.path == "/api/witness/abort":
                    server_self._inbox.put(("abort",))
                    self._send(202, {"accepted": True})
                elif self.path == "/api/witness/stow_confirm":
                    server_self._inbox.put(("stow_confirm",))
                    self._send(202, {"accepted": True})
                else:
                    self._send(404, {"accepted": False, "reject_reason": "not_found"})

        self._httpd = ThreadingHTTPServer((host, int(port)), Handler)
        self._thread = threading.Thread(target=self._httpd.serve_forever,
                                        name="witness-web", daemon=True)

    @property
    def port(self) -> int:
        return self._httpd.server_address[1]

    def start(self):
        self._thread.start()

    def close(self):
        self._httpd.shutdown()
        self._httpd.server_close()


def start_witness_web(host: str, port: int, inbox: "queue.Queue",
                      view_fn: Callable, defaults: Dict, limits: Dict) -> WitnessWebServer:
    """仮の画面の HTTP を立てて返す（起動と片付けは呼び出し側）。
    # WAIVER(demo): W-2 本来の画面（fk_web。DetailedDesign-web.md）の代わりの仮の画面
    """
    srv = WitnessWebServer(host, port, inbox, view_fn, defaults, limits)
    srv.start()
    return srv
