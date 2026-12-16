"""WsLiftPort の試験（WP-AUTO-05）。

- 写し方の純関数 (lift_status_from_state) はホストで回す（ROS なし・依存なし）。
- hve の偽物 (tools/fake_lift_server.py) を試験の中で起こして WsLiftPort を繋ぐ。
  偽物は aiohttp を要る。無い環境では、hve の .venv の python を使う。
  それも無ければ明示的に skip する（コンテナには python3-aiohttp が入るのでそこで走る）。
"""
import importlib.util
import json
import os
import shutil
import socket
import struct
import subprocess
import sys
import threading
import time
import urllib.request
from pathlib import Path

import pytest

from fk_auto import core
from fk_auto.ws_lift import WsLiftPort, _WsConnection, lift_status_from_state

# hve の置き場（fk-system の隣。相対で歩く。Windows でも Ubuntu でも同じ）
# この PC の worktree の置き場（orca/workspaces/...）でも、fk-system と hve-system の
# 隣同士の置き場（TM/...）でも拾えるように、祖先を上から見て隣を探す
_HERE = Path(__file__).resolve()


def _hve_dir():
    for anc in _HERE.parents:
        if (anc / "hve-system" / "tools" / "fake_lift_server.py").exists():
            return anc / "hve-system"
        if (anc.parent / "hve-system" / "tools" / "fake_lift_server.py").exists():
            return anc.parent / "hve-system"
    return None


_HVE_DIR = _hve_dir()

FAKE_CANDIDATES = [
    os.environ.get("FAKE_LIFT_SERVER", ""),
    os.environ.get("HVE_REPO", "") + "/tools/fake_lift_server.py"
    if os.environ.get("HVE_REPO") else "",
    "/root/hve-system/tools/fake_lift_server.py",
    str(_HVE_DIR / "tools" / "fake_lift_server.py") if _HVE_DIR else "",
]
HVE_VENV_PYTHONS = [
    str(_HVE_DIR / ".venv" / "bin" / "python"),
    str(_HVE_DIR / ".venv" / "Scripts" / "python.exe"),
] if _HVE_DIR else []


def _fake_server_python():
    if importlib.util.find_spec("aiohttp") is not None:
        return sys.executable
    for p in HVE_VENV_PYTHONS:
        if os.path.exists(p):
            return p
    return None


FAKE_PATH = next((p for p in FAKE_CANDIDATES if p and os.path.exists(p)), None)
FAKE_PYTHON = _fake_server_python()
needs_fake = pytest.mark.skipif(
    FAKE_PATH is None or FAKE_PYTHON is None,
    reason="hve の偽物 (fake_lift_server.py) か aiohttp が無い環境")


def _free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


class FakeLiftServer:
    def __init__(self):
        self.port = _free_port()
        self.proc = subprocess.Popen(
            [FAKE_PYTHON, FAKE_PATH, "--port", str(self.port)],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            if self.proc.poll() is not None:
                raise RuntimeError("fake lift server exited early")
            try:
                with socket.create_connection(("127.0.0.1", self.port), timeout=0.2):
                    return
            except OSError:
                time.sleep(0.05)
        self.stop()
        raise RuntimeError("fake lift server did not start")

    def post_fake(self, body):
        req = urllib.request.Request(
            f"http://127.0.0.1:{self.port}/api/fake",
            data=json.dumps(body).encode(), method="POST",
            headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status

    def stop(self):
        self.proc.terminate()
        try:
            self.proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.proc.kill()


def _wait_until(cond, timeout_s=10.0, interval_s=0.05):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if cond():
            return True
        time.sleep(interval_s)
    return bool(cond())


def _make_port(port):
    return WsLiftPort(host="127.0.0.1", port=port, cmd_period_ms=50,
                      state_stale_ms=500, lower_speed_mmps=255)


class StateReader:
    """試験側の WS 接続。最新の state を読むだけ（hello は送らない）。"""

    def __init__(self, port, path="/ws/module"):
        self.conn = _WsConnection("127.0.0.1", port, path)
        self.state = None

    def pump(self):
        # 届いている分を全部読む（1 つだけ読むとバッファの古い state で遅れる）
        while True:
            text = self.conn.poll_text()
            if text is None:
                break
            msg = json.loads(text)
            if isinstance(msg, dict) and msg.get("t") == "state":
                self.state = msg

    def latest(self, timeout_s=3.0):
        _wait_until(lambda: self._pump() or self.state is not None, timeout_s)
        return self.state

    def _pump(self):
        self.pump()
        return self.state is not None

    def close(self):
        self.conn.close()


# ---------------------------------------------------------------------------
# 写し方の純関数
# ---------------------------------------------------------------------------

def _state(**over):
    s = {"t": "state", "bottom": False, "height_mm": 800, "height_ok": True,
         "homed": True, "owner": "module", "owner_name": "fk",
         "owner_operator": "auto",
         "arm": {"attached": True, "link": True, "confirm": None, "out": False}}
    s.update(over)
    return s


def test_map_every_field():
    st = lift_status_from_state(_state(), 1000.0, 1100.0, 500)
    assert st == core.LiftStatus(
        height_read_ms=1000.0, at_bottom=False, height_above_bottom_mm=800.0,
        height_mm=800.0,
        arm_read_ms=1000.0, arm_stowed=True, mechanism_attached=True,
        arm_link_ok=True, origin_ok=True, operator_is_human=False)


def test_map_human_owner():
    st = lift_status_from_state(
        _state(owner="ui", owner_name=None, owner_operator="human"), 0.0, 0.0, 500)
    assert st.operator_is_human is True


def test_map_no_owner_is_not_human():
    # 持ち主なし (null) のときは False。None にすると状態機械が「走行」を受けなくなる
    st = lift_status_from_state(
        _state(owner=None, owner_name=None, owner_operator=None), 0.0, 0.0, 500)
    assert st.operator_is_human is False


def test_map_height_not_ok():
    st = lift_status_from_state(_state(height_ok=False), 0.0, 0.0, 500)
    assert st.height_above_bottom_mm is None


def test_map_arm_out_null_and_missing():
    st = lift_status_from_state(
        _state(arm={"attached": None, "link": None, "confirm": None, "out": None}),
        0.0, 0.0, 500)
    assert st.arm_stowed is None
    assert st.arm_link_ok is None
    assert st.mechanism_attached is None
    s = _state()
    del s["arm"]
    st2 = lift_status_from_state(s, 0.0, 0.0, 500)
    assert st2.arm_stowed is None and st2.arm_link_ok is None


def test_map_stale_and_missing():
    assert lift_status_from_state(_state(), 0.0, 501.0, 500) is None
    assert lift_status_from_state(_state(), 0.0, 500.0, 500) is not None
    assert lift_status_from_state(None, 0.0, 0.0, 500) is None
    assert lift_status_from_state(_state(), None, 0.0, 500) is None
    assert lift_status_from_state({"t": "state"}, 0.0, 0.0, 500) is not None


# ---------------------------------------------------------------------------
# hve の偽物相手の結合
# ---------------------------------------------------------------------------

@needs_fake
def test_lower_to_bottom_and_release():
    srv = FakeLiftServer()
    port = _make_port(srv.port)
    reader = StateReader(srv.port)
    try:
        assert _wait_until(lambda: port.status() is not None), "state が来ない"
        assert port.status().height_above_bottom_mm == 800.0
        # 下げ始める（高さが 0 になるまで lower() を送り続ける。状態機械の呼び方）
        def reached_zero():
            port.lower()
            st = port.status()
            return st is not None and st.height_above_bottom_mm == 0.0
        assert _wait_until(reached_zero, timeout_s=20), "下がらない"
        # hve の偽物は 0 に着くと下端スイッチを自分で立てる（c798949 以降）
        assert _wait_until(
            lambda: port.status() is not None and port.status().at_bottom is True,
            timeout_s=5), "下端にならない"
        # 昇降機が止まり、fk が持ち主でなくなる
        def released():
            reader.pump()
            return reader.state is not None and reader.state.get("owner") is None
        assert _wait_until(released, timeout_s=5), "持ち主が残っている"
        reader.pump()
        assert reader.state.get("dir") == "stop"
        # もう一度下げられること（press は接続ごとに増え続ける。止めたあとに
        # 同じ press では持ち主を取り返せない）
        srv.post_fake({"height_mm": 800, "bottom": False})
        # post 後の state を読む（古い state の高さ 0 で通らないように）
        assert _wait_until(
            lambda: port.status() is not None
            and port.status().height_above_bottom_mm == 800.0, timeout_s=5)

        def lowering_again():
            port.lower()
            st = port.status()
            return st is not None and st.height_above_bottom_mm <= 750.0
        assert _wait_until(lowering_again, timeout_s=10), "2 度目に下がらない"
    finally:
        port.close()
        reader.close()
        srv.stop()


@needs_fake
def test_human_interrupt_stops_fk():
    srv = FakeLiftServer()
    port = _make_port(srv.port)
    ui = None
    try:
        assert _wait_until(lambda: port.status() is not None)

        def lowering():
            port.lower()
            st = port.status()
            return st is not None and st.height_above_bottom_mm <= 750.0
        assert _wait_until(lowering, timeout_s=10), "下がり始めない"
        # 人の口 (/ws/ui) から別の press で止める。600 ms 途切れると持ち主を失う
        # （人の割り込みが解けたことになる）ので、送り続けながら確かめる
        ui = _WsConnection("127.0.0.1", srv.port, "/ws/ui")
        ui_stop = threading.Event()

        def ui_hold_loop():
            while not ui_stop.is_set():
                ui.send_text(json.dumps({"t": "hold", "press": 1, "dir": "stop", "speed": 0}))
                time.sleep(0.1)

        threading.Thread(target=ui_hold_loop, daemon=True).start()
        assert _wait_until(
            lambda: port.status() is not None and port.status().operator_is_human is True,
            timeout_s=5), "人の割り込みにならない"
        height = port.status().height_above_bottom_mm
        # fk が lower() を送り続けても、人は優先で高さは動かない（押し直さない）
        deadline = time.monotonic() + 1.2
        while time.monotonic() < deadline:
            port.lower()
            time.sleep(0.05)
        st = port.status()
        assert st is not None and st.height_above_bottom_mm == height
        assert st.operator_is_human is True
        # 人が離したら割り込みは解ける
        ui_stop.set()
        ui.send_text(json.dumps({"t": "release", "press": 1}))
        assert _wait_until(
            lambda: port.status() is not None and port.status().operator_is_human is False,
            timeout_s=5), "人の割り込みが解けない"
    finally:
        port.close()
        if ui is not None:
            ui.close()
        srv.stop()


@needs_fake
def test_ss_holding_is_not_preempted():
    srv = FakeLiftServer()
    port = _make_port(srv.port)
    ss = None
    stop_flag = threading.Event()

    def ss_hold_loop():
        while not stop_flag.is_set():
            ss.send_text(json.dumps({"t": "hold", "press": 1, "dir": "stop", "speed": 0}))
            time.sleep(0.1)

    try:
        assert _wait_until(lambda: port.status() is not None)
        ss = _WsConnection("127.0.0.1", srv.port, "/ws/module")
        ss.send_text(json.dumps({
            "t": "hello", "name": "ss", "role": "control", "operator": "auto",
            "ceiling_sensor": False, "busy_label": "画像認識で操作中", "fw": "0.1.0"}))
        t = threading.Thread(target=ss_hold_loop, daemon=True)
        t.start()
        # ss が持ち主になる
        reader = StateReader(srv.port)
        try:
            def ss_owner():
                reader.pump()
                return reader.state is not None and reader.state.get("owner_name") == "ss"
            assert _wait_until(ss_owner, timeout_s=5), "ss が持ち主にならない"
            # fk が lower() を送っても ss の持ち主は取られない（press を増やさない）
            deadline = time.monotonic() + 1.5
            while time.monotonic() < deadline:
                port.lower()
                time.sleep(0.05)
            reader.pump()
            assert reader.state.get("owner_name") == "ss", "fk が ss から持ち主を奪った"
        finally:
            reader.close()
    finally:
        stop_flag.set()
        port.close()
        if ss is not None:
            ss.close()
        srv.stop()


@needs_fake
def test_reconnect_after_fake_restart():
    srv = FakeLiftServer()
    port = _make_port(srv.port)
    try:
        assert _wait_until(lambda: port.status() is not None)
        srv.post_fake({"restart": True})
        saw_none = _wait_until(lambda: port.status() is None, timeout_s=5)
        assert saw_none, "再起動のあと status() が None にならない"
        assert _wait_until(lambda: port.status() is not None, timeout_s=15), \
            "繋ぎ直して戻らない"
    finally:
        port.close()
        srv.stop()


# ---------------------------------------------------------------------------
# 自前の小さなサーバ（socket だけ。フレームの分割・state を送らない場面用）
# ---------------------------------------------------------------------------

def _server_frame(text):
    payload = text.encode("utf-8")
    n = len(payload)
    if n < 126:
        head = bytes([0x81, n])
    elif n < 65536:
        head = bytes([0x81, 126]) + struct.pack(">H", n)
    else:
        head = bytes([0x81, 127]) + struct.pack(">Q", n)
    return head + payload


def _recv_exact(conn, n):
    data = b""
    while len(data) < n:
        chunk = conn.recv(n - len(data))
        if not chunk:
            raise RuntimeError("closed")
        data += chunk
    return data


def _read_client_frame(conn):
    """client → server の frame（mask あり）を 1 つ読む。"""
    b0, b1 = _recv_exact(conn, 2)
    length = b1 & 0x7F
    if length == 126:
        length = struct.unpack(">H", _recv_exact(conn, 2))[0]
    elif length == 127:
        length = struct.unpack(">Q", _recv_exact(conn, 8))[0]
    mask = _recv_exact(conn, 4) if b1 & 0x80 else None
    payload = _recv_exact(conn, length) if length else b""
    if mask:
        payload = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
    return b0 & 0x0F, payload


class _RawLiftServer:
    """handshake に答えて hello を数え、on_conn(conn, server) を呼ぶだけのサーバ。"""

    def __init__(self, on_conn):
        self.on_conn = on_conn
        self.hellos = 0
        self._lock = threading.Lock()
        self._listener = socket.socket()
        self._listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._listener.bind(("127.0.0.1", 0))
        self.port = self._listener.getsockname()[1]
        self._listener.listen(8)
        self._listener.settimeout(0.1)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._accept_loop, daemon=True)
        self._thread.start()

    def _accept_loop(self):
        while not self._stop.is_set():
            try:
                conn, _ = self._listener.accept()
            except (socket.timeout, TimeoutError):
                continue
            except OSError:
                return
            threading.Thread(target=self._handle, args=(conn,), daemon=True).start()

    def _handle(self, conn):
        try:
            conn.settimeout(5)
            data = b""
            while b"\r\n\r\n" not in data:
                chunk = conn.recv(4096)
                if not chunk:
                    return
                data += chunk
            conn.sendall(b"HTTP/1.1 101 Switching Protocols\r\n"
                         b"Upgrade: websocket\r\nConnection: Upgrade\r\n\r\n")
            opcode, payload = _read_client_frame(conn)
            if opcode == 1 and json.loads(payload).get("t") == "hello":
                with self._lock:
                    self.hellos += 1
            self.on_conn(conn, self)
        except Exception:
            pass
        finally:
            try:
                conn.close()
            except OSError:
                pass

    def hello_count(self):
        with self._lock:
            return self.hellos

    def stop(self):
        self._stop.set()
        self._thread.join(timeout=2)
        try:
            self._listener.close()
        except OSError:
            pass


def test_split_frame_does_not_reconnect():
    """state のフレームを 2 つに分けて送っても、時間切れで繋ぎ直さないこと。"""
    state = json.dumps(_state())
    frame = _server_frame(state)
    cut = 7                       # ヘッダ＋中身の途中
    assert len(frame) > cut + 10

    def on_conn(conn, _srv):
        conn.sendall(frame[:cut])
        time.sleep(0.25)          # 接続の poll の時間切れ（50 ms）より長い
        conn.sendall(frame[cut:])
        conn.settimeout(5)
        while True:               # あとは client の frame を捨てるだけ
            if not conn.recv(4096):
                return

    srv = _RawLiftServer(on_conn)
    port = WsLiftPort(host="127.0.0.1", port=srv.port, cmd_period_ms=50,
                      state_stale_ms=10000, lower_speed_mmps=100)
    try:
        assert _wait_until(
            lambda: port.status() is not None
            and port.status().height_above_bottom_mm == 800.0, timeout_s=5), \
            "分割された state を受けられない"
        time.sleep(1.0)
        assert srv.hello_count() == 1, "フレームの途中で繋ぎ直した"
    finally:
        port.close()
        srv.stop()


def test_no_state_reconnects():
    """state が一度も来ない接続は、lift_reconnect_ms を過ぎたら繋ぎ直すこと。"""
    def on_conn(conn, _srv):
        conn.settimeout(10)
        while True:
            if not conn.recv(4096):
                return

    srv = _RawLiftServer(on_conn)
    port = WsLiftPort(host="127.0.0.1", port=srv.port, cmd_period_ms=50,
                      state_stale_ms=500, lower_speed_mmps=100)
    try:
        assert _wait_until(lambda: srv.hello_count() >= 2, timeout_s=8), \
            "state が来ないのに繋ぎ直さない"
    finally:
        port.close()
        srv.stop()


# ---------------------------------------------------------------------------
# hve の偽物の改訂（下降で 0 に着くと下端を自分で立てる版か）
# ---------------------------------------------------------------------------

def test_hve_fake_revision():
    """hve の作業ツリーが c798949 以降（偽物が下端を自分で立てる版）であること。"""
    if FAKE_PATH is None:
        pytest.skip("hve の偽物が無い環境")
    hve_root = os.path.dirname(os.path.dirname(FAKE_PATH))
    git = shutil.which("git")
    if git is not None and os.path.exists(os.path.join(hve_root, ".git")):
        # コンテナでは所有者が違うので safe.directory を付ける
        r = subprocess.run([git, "-c", f"safe.directory={hve_root}", "-C", hve_root,
                            "merge-base", "--is-ancestor", "c798949", "HEAD"])
        assert r.returncode == 0, "hve の作業ツリーが c798949 より前"
    else:
        # git が無い環境（コンテナ）では、偽物の内容で確かめる
        # （下端で 0 に丸めて bottom を立てるコードがあるか）
        with open(FAKE_PATH, encoding="utf-8") as f:
            src = f.read()
        assert "下端スイッチの真似" in src, "偽物が下端を自分で立てない版かも"


def test_state_stops_mid_connection_reconnects():
    """state を受けたあとソケットは開いたまま state が止まると（半死の接続）、
    lift_reconnect_ms を過ぎたら繋ぎ直すこと（それより前は繋いだまま値を使わない）。"""
    state = _server_frame(json.dumps(_state()))
    first = [True]

    def on_conn(conn, _srv):
        if first[0]:
            first[0] = False
            for _ in range(3):
                conn.sendall(state)
                time.sleep(0.1)
        # あとは閉じずに送るのをやめる（FIN は来ない）
        conn.settimeout(10)
        while True:
            if not conn.recv(4096):
                return

    srv = _RawLiftServer(on_conn)
    port = WsLiftPort(host="127.0.0.1", port=srv.port, cmd_period_ms=50,
                      state_stale_ms=500, lower_speed_mmps=100)
    try:
        assert _wait_until(lambda: port.status() is not None, timeout_s=5), \
            "state を受けられない"
        t_last = time.monotonic()
        assert _wait_until(lambda: port.status() is None, timeout_s=2), \
            "state が止まっているのに status() が None にならない"
        assert srv.hello_count() == 1, "lift_reconnect_ms より前に繋ぎ直した"
        assert _wait_until(lambda: srv.hello_count() >= 2, timeout_s=8), \
            "state が止まっても繋ぎ直さない"
        waited = time.monotonic() - t_last
        assert waited >= 2.5, f"lift_reconnect_ms（3000）より早く繋ぎ直した: {waited:.2f} s"
    finally:
        port.close()
        srv.stop()


@needs_fake
def test_stop_during_lowering_releases_owner():
    """下げている途中で stop() されたら、昇降部の 600 ms の途絶を待たずに
    stop と release を送って持ち主を離すこと（下端の release は
    test_lower_to_bottom_and_release が縛っている）。"""
    srv = FakeLiftServer()
    port = _make_port(srv.port)
    reader = StateReader(srv.port)
    try:
        assert _wait_until(lambda: port.status() is not None)

        def lowering():
            port.lower()
            st = port.status()
            return st is not None and st.height_above_bottom_mm <= 600.0
        assert _wait_until(lowering, timeout_s=10), "下がり始めない"
        port.stop()
        t0 = time.monotonic()

        def released():
            reader.pump()
            return (reader.state is not None and reader.state.get("dir") == "stop"
                    and reader.state.get("owner") is None)
        assert _wait_until(released, timeout_s=5), "stop と release が届かない"
        elapsed_ms = (time.monotonic() - t0) * 1000.0
        # stop と release を送れば数周期（~200 ms）で終わる。送らなければ昇降部の
        # 600 ms の途絶を待つので、450 ms で区切れる
        assert elapsed_ms < 450.0, f"止めるのが遅すぎる: {elapsed_ms:.0f} ms"
        # 高さはそこで止まる（下がり続けない）
        height = port.status().height_above_bottom_mm
        time.sleep(0.6)
        st = port.status()
        assert st is not None and st.height_above_bottom_mm == height
    finally:
        port.close()
        reader.close()
        srv.stop()


# ---------------------------------------------------------------------------
# goto（WP-WIT-02。hve protocol-modules §2.2）
# ---------------------------------------------------------------------------

class _FakeConn:
    """送ったものを受ける偽の接続（ネットワーク無し）。"""

    def __init__(self):
        self.sent = []

    def send_text(self, text):
        self.sent.append(text)


def _port_no_network():
    """WsLiftPort をネットワーク無しで作る（スレッドを起こさない）。"""
    import threading as _threading
    port = WsLiftPort.__new__(WsLiftPort)
    port._host, port._port = "127.0.0.1", 1
    port._period_ms = 100.0
    port._stale_ms = 500.0
    port._speed = 100
    port._goto_speed = 40
    port._lock = _threading.Lock()
    port._state, port._state_ms = None, None
    port._lowering = False
    port._last_lower_call_ms = 0.0
    port._press = 0
    port._press_active = False
    port._last_hold_ms = 0.0
    port._goto_target = None
    port._goto_press = None
    port._goto_active = False
    port._goto_result = None
    port._closed = False
    return port


def _state_arrived(press, target=1000.0):
    return {"t": "state", "bottom": False,
            "goto": {"by": "fk", "press": press, "target_mm": target,
                     "status": "ARRIVED", "reason": "NONE"}}


def test_ws_lift_goto_same_destination_preserves_arrived_no_new_press():
    """毎周期 goto(同じ行き先) → ARRIVED → また goto(同じ行き先) でも結果を保ち、新しい press を送らない。"""
    port = _port_no_network()
    conn = _FakeConn()
    port.goto(1000.0)
    assert port.goto_status() is None
    port._update_goto_result(_state_arrived(1))
    assert port.goto_status() == "ARRIVED"
    # 状態が ARRIVED のあと、毎周期 goto(同じ行き先) を呼んでも press は増えず、送らない
    port.goto(1000.0)
    port.goto(1000.0)
    assert port.goto_status() == "ARRIVED"
    port._maybe_send(conn, _state_arrived(1))
    assert conn.sent == []
    # new=True なら新しい press で結果は None に戻り、送る
    port.goto(1000.0, new=True)
    assert port.goto_status() is None
    import json as _json
    port._last_hold_ms = 0.0
    port._maybe_send(conn, _state_arrived(1))
    assert len(conn.sent) == 1
    assert _json.loads(conn.sent[0]) == {"t": "goto", "press": 2, "target_mm": 1000, "speed": 40}
    # 行き先を変えると新しい press
    port.goto(1200.0)
    assert port.goto_status() is None
    port._update_goto_result(_state_arrived(3, 1200.0))
    assert port.goto_status() == "ARRIVED"
    port.goto(1200.0)
    assert port.goto_status() == "ARRIVED"
    # stop() のあとの同じ行き先は新しい press
    port.stop()
    port.goto(1200.0)
    assert port.goto_status() is None
    port._last_hold_ms = 0.0
    port._maybe_send(conn, _state_arrived(3, 1200.0))
    assert len(conn.sent) == 2
    assert _json.loads(conn.sent[-1])["press"] == 4


def test_goto_status_from_state_discriminates_by_and_press():
    """自分の goto の結果だけを返す。別人の goto と取り違えない（WP-ARM-05）。"""
    from fk_auto.ws_lift import goto_status_from_state
    def st(**g):
        base = {"t": "state", "goto": {"by": "fk", "press": 3, "target_mm": 1200,
                                        "status": "MOVING", "reason": "NONE"}}
        base["goto"].update(g)
        return base
    assert goto_status_from_state(st(status="ARRIVED"), 3, 1200.0) == "ARRIVED"
    assert goto_status_from_state(st(status="NOT_ARRIVED", reason="PREEMPTED"), 3, 1200.0) == "PREEMPTED"
    assert goto_status_from_state(st(status="NOT_ARRIVED"), 3, 1200.0) == "NOT_ARRIVED"
    assert goto_status_from_state(st(status="MOVING"), 3, 1200.0) is None
    assert goto_status_from_state(st(status="ARRIVED", by="fk-arm"), 3, 1200.0) is None
    assert goto_status_from_state(st(status="ARRIVED", press=9), 3, 1200.0) is None
    assert goto_status_from_state(st(status="ARRIVED", target_mm=800), 3, 1200.0) is None
    assert goto_status_from_state({"t": "state", "goto": None}, 3, 1200.0) is None
    assert goto_status_from_state(None, 3, 1200.0) is None


@needs_fake
def test_goto_arrives_and_status_is_recorded():
    """goto(target) を呼ばれ続けていると昇降機は目標へ行き、ARRIVED の結果が残る。

    上げるのは天井の値が要る（昇降部は CEILING_STALE で拒む）。カメラモジュールを
    繋いだ状態で確かめる（実機の配線と同じ）。
    """
    srv = FakeLiftServer()
    port = WsLiftPort(host="127.0.0.1", port=srv.port, cmd_period_ms=50,
                      state_stale_ms=500, lower_speed_mmps=255, goto_speed_mmps=200)
    cam = None
    cam_stop = threading.Event()

    def cam_loop():
        while not cam_stop.is_set():
            cam.send_text(json.dumps({"t": "ceiling", "status": "MEASURED",
                                      "mm": 3000, "age_ms": 0}))
            time.sleep(0.1)

    try:
        assert _wait_until(lambda: port.status() is not None), "state が来ない"
        assert port.status().height_mm == 800.0
        cam = _WsConnection("127.0.0.1", srv.port, "/ws/module")
        cam.send_text(json.dumps({
            "t": "hello", "name": "hve-cam", "role": "control", "operator": "auto",
            "ceiling_sensor": True, "busy_label": None, "fw": "0.1.0"}))
        threading.Thread(target=cam_loop, daemon=True).start()
        import json as _json
        def going_up():
            # target は hve の偽物の上端（LIFT_TOP_MM=845）以内でなければならない
            # （それを超えると TARGET_RANGE で NOT_ARRIVED になる。WP-LIFT-26 で 845 に定めた）
            port.goto(840.0)
            st = port.status()
            return st is not None and st.height_mm is not None and st.height_mm >= 800.0
        assert _wait_until(going_up, timeout_s=25), "goto で上がらない"
        assert _wait_until(lambda: port.goto_status() == "ARRIVED", timeout_s=5), \
            "ARRIVED が goto_status() に出ない"
    finally:
        cam_stop.set()
        port.close()
        if cam is not None:
            cam.close()
        srv.stop()


def test_short_gap_keeps_connection_and_sends_nothing():
    """state が lift_state_stale_ms より長く・lift_reconnect_ms より短く途切れたとき:
    繋ぎ直さない・値を使わない・その間は下げる指示を送らない・届き直したら戻る
    （2026-12-11。無線の 0.4〜1 秒の詰まりで繋ぎ直しを繰り返さない。hve protocol-modules §3.2）。"""
    free = _server_frame(json.dumps(_state(owner=None, owner_name=None, owner_operator=None)))
    gap = {"on": False}
    holds = []          # (受けた時刻, dir)
    lock = threading.Lock()

    def on_conn(conn, _srv):
        def reader():
            try:
                while True:
                    op, payload = _read_client_frame(conn)
                    if op == 8:
                        return
                    if op == 1:
                        msg = json.loads(payload)
                        if msg.get("t") == "hold":
                            with lock:
                                holds.append((time.monotonic(), msg.get("dir")))
            except Exception:
                return
        threading.Thread(target=reader, daemon=True).start()
        try:
            while True:
                if not gap["on"]:
                    conn.sendall(free)
                time.sleep(0.1)
        except Exception:
            return

    srv = _RawLiftServer(on_conn)
    port = WsLiftPort(host="127.0.0.1", port=srv.port, cmd_period_ms=50,
                      state_stale_ms=500, lower_speed_mmps=100, reconnect_ms=3000)
    stop_lowering = threading.Event()

    def keep_lowering():
        while not stop_lowering.is_set():
            port.lower()
            time.sleep(0.03)
    lw = threading.Thread(target=keep_lowering, daemon=True)
    try:
        assert _wait_until(lambda: port.status() is not None, timeout_s=5), "state を受けられない"
        lw.start()
        assert _wait_until(lambda: any(d == "down" for _, d in list(holds)), timeout_s=3), \
            "下げる指示が出ない（試験の前提）"
        gap["on"] = True
        t_gap = time.monotonic()
        assert _wait_until(lambda: port.status() is None, timeout_s=1.0), \
            "途切れているのに値を使い続けている"
        time.sleep(1.2 - (time.monotonic() - t_gap))
        # 途切れてから 0.6 s 以降（古いとみなしてから）に下げる指示を送っていない
        with lock:
            late = [t - t_gap for t, d in holds if d == "down" and t - t_gap > 0.6]
        assert not late, f"古い state のまま下げる指示を送った: {late[:3]}"
        gap["on"] = False
        assert _wait_until(lambda: port.status() is not None, timeout_s=2), "届き直しても戻らない"
        assert srv.hello_count() == 1, "1.2 s の途切れで繋ぎ直した"
    finally:
        stop_lowering.set()
        port.close()
        srv.stop()


def test_goto_reason_and_ceiling_ok_from_state():
    """理由と ceiling.ok を取り出す。別人の goto の理由を自分のものと取り違えない（WP-PANEL-10）。"""
    from fk_auto.ws_lift import ceiling_ok_from_state, goto_reason_from_state
    def st(**g):
        base = {"t": "state", "goto": {"by": "fk", "press": 3, "target_mm": 1000,
                                        "status": "NOT_ARRIVED", "reason": "CEILING_STALE"},
                "ceiling": {"used": True, "status": "READ_ERROR", "mm": None, "ok": False,
                            "reason": "CEILING_STALE"}}
        base["goto"].update(g)
        return base
    assert goto_reason_from_state(st(), 3, 1000.0) == "CEILING_STALE"
    assert goto_reason_from_state(st(reason="MAX_RUN"), 3, 1000.0) == "MAX_RUN"
    assert goto_reason_from_state(st(by="fk-arm"), 3, 1000.0) is None
    assert goto_reason_from_state(st(press=9), 3, 1000.0) is None
    assert goto_reason_from_state(st(target_mm=800), 3, 1000.0) is None
    assert goto_reason_from_state(st(status="MOVING"), 3, 1000.0) is None
    assert goto_reason_from_state(st(status="ARRIVED"), 3, 1000.0) is None
    assert goto_reason_from_state(None, 3, 1000.0) is None
    assert ceiling_ok_from_state(st()) is False
    s2 = st()
    s2["ceiling"]["ok"] = True
    assert ceiling_ok_from_state(s2) is True
    assert ceiling_ok_from_state({"t": "state"}) is None
    assert ceiling_ok_from_state({"ceiling": {"ok": "yes"}}) is None
    assert ceiling_ok_from_state(None) is None
