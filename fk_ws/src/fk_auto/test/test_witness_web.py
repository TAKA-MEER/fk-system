"""仮の画面の HTTP の試験（WP-WIT-02）。

HTTP の受け箱と範囲の外の値を受けないこと（DetailedDesign-witness.md §4）。ROS なし。
"""
import json
import os
import queue
import re
import shutil
import subprocess
import urllib.error
import urllib.request

import pytest

from fk_auto.witness import WitnessView
from fk_auto.witness_web import start_witness_web, validate_start_payload

LIMITS = {'raise_max_mm': 2500.0, 'range_min_mm': 60.0, 'range_max_mm': 400.0,
          'lower_min_mm': 1.0, 'lower_max_mm': 600.0}
DEFAULTS = {'witness_range_target_mm': 180.0, 'witness_lower_max_mm': 400.0, 'th_rosbridge_port': 9090}


def _post(url, body):
    req = urllib.request.Request(url, data=json.dumps(body).encode(),
                                 method="POST",
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status, json.loads(r.read().decode())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read().decode())


def _get(url):
    with urllib.request.urlopen(url, timeout=5) as r:
        return r.status, r.read()


def _start_server(view=None):
    inbox = queue.Queue()
    v = view or WitnessView(phase="IDLE", th_mode="AT_PANEL", th_state="WORKING")
    srv = start_witness_web("127.0.0.1", 0, inbox, lambda: v, DEFAULTS, LIMITS)
    return srv, inbox


def test_validate_start_payload_ranges():
    ok, _, vals = validate_start_payload(
        {"raise_height_mm": 1000, "range_target_mm": 180, "lower_max_mm": 400}, LIMITS)
    assert ok and vals == (1000.0, 180.0, 400.0)
    for bad in ({"raise_height_mm": 0, "range_target_mm": 180, "lower_max_mm": 400},
                {"raise_height_mm": 2501, "range_target_mm": 180, "lower_max_mm": 400},
                {"raise_height_mm": 1000, "range_target_mm": 59, "lower_max_mm": 400},
                {"raise_height_mm": 1000, "range_target_mm": 401, "lower_max_mm": 400},
                {"raise_height_mm": 1000, "range_target_mm": 180, "lower_max_mm": 0},
                {"raise_height_mm": 1000, "range_target_mm": 180, "lower_max_mm": 601},
                {"raise_height_mm": "x", "range_target_mm": 180, "lower_max_mm": 400},
                {}, None, {"raise_height_mm": 1000}):
        ok, reason, _ = validate_start_payload(bad, LIMITS)
        assert not ok and reason == "bad_argument"
    ok, _, _ = validate_start_payload(
        {"raise_height_mm": 2500, "range_target_mm": 60, "lower_max_mm": 1}, LIMITS)
    assert ok
    ok, _, _ = validate_start_payload(
        {"raise_height_mm": 2500, "range_target_mm": 400, "lower_max_mm": 600}, LIMITS)
    assert ok


def test_api_witness_returns_view_and_defaults():
    srv, _ = _start_server()
    try:
        status, body = _get(f"http://127.0.0.1:{srv.port}/api/witness")
        assert status == 200
        data = json.loads(body.decode())
        assert data["view"]["phase"] == "IDLE"
        assert data["view"]["th_mode"] == "AT_PANEL"
        assert data["defaults"]["witness_range_target_mm"] == 180.0
        assert data["defaults"]["th_rosbridge_port"] == 9090
    finally:
        srv.close()


def test_index_and_app_js_are_served():
    srv, _ = _start_server()
    try:
        status, body = _get(f"http://127.0.0.1:{srv.port}/")
        assert status == 200 and "測定".encode() in body
        assert "格納を確かめた".encode() in body
        status, page_body = _get(f"http://127.0.0.1:{srv.port}/page.js")
        assert status == 200 and b"S-21" in page_body
        status, body = _get(f"http://127.0.0.1:{srv.port}/app.js")
        assert status == 200 and b"stowConfirmVisible" in body
    finally:
        srv.close()


def test_start_out_of_range_is_not_queued():
    srv, inbox = _start_server()
    try:
        code, _ = _post(f"http://127.0.0.1:{srv.port}/api/witness/start",
                        {"raise_height_mm": 0, "range_target_mm": 180, "lower_max_mm": 400})
        assert code == 400
        assert inbox.empty()
        code, _ = _post(f"http://127.0.0.1:{srv.port}/api/witness/start",
                        {"raise_height_mm": 1000, "range_target_mm": 9999, "lower_max_mm": 400})
        assert code == 400
        assert inbox.empty()
        code, _ = _post(f"http://127.0.0.1:{srv.port}/api/witness/start",
                        {"raise_height_mm": 1000, "range_target_mm": 180, "lower_max_mm": 400})
        assert code == 202
        assert inbox.get_nowait() == ("start", 1000.0, 180.0, 400.0)
    finally:
        srv.close()


def test_stop_continue_abort_stow_confirm_are_queued_only():
    srv, inbox = _start_server()
    try:
        for name, expected in (("stop", ("stop",)), ("continue", ("continue",)),
                               ("abort", ("abort",)),
                               ("stow_confirm", ("stow_confirm",))):
            code, _ = _post(f"http://127.0.0.1:{srv.port}/api/witness/{name}", {})
            assert code == 202
            assert inbox.get_nowait() == expected
    finally:
        srv.close()


def _web_dir():
    return os.path.join(os.path.dirname(__file__), "..", "fk_auto", "witness_web")


def test_index_has_no_inline_script_and_scripts_are_served():
    # WP-WIT-04: ページのスクリプトは index.html に書かない（app.js・page.js だけ）
    with open(os.path.join(_web_dir(), "index.html"), encoding="utf-8") as f:
        html = f.read()
    assert '<script src="/app.js">' in html
    assert '<script src="/page.js">' in html
    # src の無い <script> が無いこと
    inline = [m for m in re.finditer(r"<script(?P<attrs>[^>]*)>", html)
              if "src=" not in m.group("attrs")]
    assert inline == [], inline
    assert "昇降機を上げる高さ（下端から mm）" in html
    # page.js も配信される
    srv, _ = _start_server()
    try:
        status, body = _get(f"http://127.0.0.1:{srv.port}/page.js")
        assert status == 200 and b"shouldSendPresence" in body
        assert b"shouldApplyDefaults" in body
    finally:
        srv.close()


@pytest.mark.parametrize("name", ["app.js", "page.js"])
def test_served_js_passes_node_check(name):
    # WP-WIT-04: 配信する JS に文法の誤りが無いこと（# のコメントのような誤り）
    node = shutil.which("node")
    if node is None:
        pytest.skip("node が無い環境（この試験だけスキップ。ホストでは走る）")
    path = os.path.join(_web_dir(), name)
    r = subprocess.run([node, "--check", path], capture_output=True, text=True, timeout=30)
    assert r.returncode == 0, r.stderr


def test_unknown_paths_are_404():
    srv, _ = _start_server()
    try:
        try:
            _get(f"http://127.0.0.1:{srv.port}/nope")
            assert False
        except urllib.error.HTTPError as e:
            assert e.code == 404
        code, data = _post(f"http://127.0.0.1:{srv.port}/api/witness/nope", {})
        assert code == 404
    finally:
        srv.close()


def test_built_package_can_load_every_resource(tmp_path):
    # colcon（setup.py）でビルドしたものから、仮の画面の資源がすべて読めること。
    # ソースのフォルダから読む試験では、資源がインストール先に入らないことを見逃した（2026-12-11）
    pkg_dir = os.path.join(os.path.dirname(__file__), "..")
    lib = tmp_path / "lib"
    subprocess.run(["python3", "setup.py", "-q", "build", "--build-base", str(tmp_path / "b"),
                    "--build-lib", str(lib)], cwd=pkg_dir, check=True,
                   stdout=subprocess.DEVNULL)
    names = sorted(n for n in os.listdir(_web_dir()) if not n.startswith("."))
    assert {"index.html", "app.js", "page.js"} <= set(names)
    code = ("import sys; sys.path.insert(0, sys.argv[1]); "
            "import fk_auto.witness_web as w; "
            "assert w.__file__.startswith(sys.argv[1]), w.__file__; "
            "[w.load_resource(n) for n in sys.argv[2:]]")
    subprocess.run(["python3", "-I", "-c", code, str(lib), *names], check=True)
