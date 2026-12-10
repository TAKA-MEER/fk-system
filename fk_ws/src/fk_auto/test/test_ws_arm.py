"""WsArmPort の試験（WP-WIT-02）。

- 写し方の純関数 (arm_status_from_state) はホストで回す（ROS なし・依存なし）。
- 腕の制御器の偽物（このファイルの FakeArmServer）を試験の中で起こして WsArmPort を繋ぐ。
  偽物は標準ライブラリだけで書く（socket の WebSocket の最小）。
"""
import json
import os
import socket
import struct
import threading
import time

from fk_auto import core
from fk_auto.ws_arm import WsArmPort, arm_status_from_state
from fk_auto.ws_lift import _WsConnection


def _free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


class FakeArmServer:
    """偽の腕の制御器（/ws/pc）。hello を受けたら state を送り続ける。

    受けた指示（hello・ping・goto・measure・stop・stow_confirm）は texts に集める。
    """

    def __init__(self):
        self.port = _free_port()
        self.texts = []
        self._lock = threading.Lock()
        self._stop = False
        self._hold = False
        self._conn = None
        self._state = self.default_state()
        self._srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._srv.bind(("127.0.0.1", self.port))
        self._srv.listen(5)
        self._srv.settimeout(0.1)
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    @staticmethod
    def default_state():
        return {"t": "state", "state": "IDLE", "angle_deg": 30.0, "angle_ok": True,
                "adc": 0, "stow_sw": False, "deploy_sw": True, "duty": 0.0,
                "reason": "NONE", "seq": 1, "calibrated": True,
                "link": True, "out": None, "precheck_failed": False,
                "equip": {"stow_sw": False, "deploy_sw": True, "tip_drive": True,
                          "tip_contact": True, "tip_range": True},
                "equip_full": False, "equip_rejected": False,
                "tip": {"dir": None, "steps": 0, "contact": False, "range_mm": 500},
                "stowed": False, "deployed": False, "pc_link": True,
                "meas_ready": True, "meas_touch": True,
                "stow_confirm_wait": False, "stow_confirmed": False,
                "stow_confirm_rejected": False,
                "meas": {"phase": "idle", "result": None, "reason": None,
                         "start_height_mm": 0, "lowered_mm": 0, "tip_steps": 0,
                         "id": None, "tip_clear": True, "touched": None}}

    def set_state(self, **over):
        with self._lock:
            self._state.update(over)

    def got(self, t):
        with self._lock:
            return any(m.get("t") == t for m in self.texts)

    def got_measure(self):
        with self._lock:
            return next((m for m in self.texts if m.get("t") == "measure"), None)

    def count(self, t):
        with self._lock:
            return sum(1 for m in self.texts if m.get("t") == t)

    def drop_and_hold(self):
        """今の接続を切って、新しい接続も受けない。切れている間に積まれた指示が
        つなぎ直したあと届かないことを見る。"""
        with self._lock:
            conn = self._conn
            self._hold = True
        if conn is not None:
            try:
                conn.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            conn.close()

    def resume(self):
        with self._lock:
            self._hold = False

    def _run(self):
        while not self._stop:
            with self._lock:
                hold = self._hold
            if hold:
                time.sleep(0.05)
                continue
            try:
                conn, _ = self._srv.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            self._handle(conn)

    def _handle(self, sock):
        with self._lock:
            self._conn = sock
        sock.settimeout(0.05)
        buf = b""
        while not self._stop:
            try:
                data = sock.recv(4096)
                if not data:
                    sock.close()
                    return
                buf += data
            except (socket.timeout, TimeoutError):
                pass
            except OSError:
                sock.close()
                return
            while True:
                frame = self._try_frame(buf)
                if frame is None:
                    break
                buf = frame[3]
                fin, opcode, payload = frame[0], frame[1], frame[2]
                if opcode in (0x1, 0x2):
                    try:
                        msg = json.loads(payload.decode("utf-8", "replace"))
                    except ValueError:
                        msg = None
                    if isinstance(msg, dict):
                        with self._lock:
                            self.texts.append(msg)
                        # state を返し続ける（100 ms ごと）
                        with self._lock:
                            st = json.dumps(self._state)
                        self._send_text(sock, st)
            # handshake を処理する（最初のデータは HTTP ヘッダ）
            if b"\r\n\r\n" in buf and b"Upgrade" in buf:
                head, _, rest = buf.partition(b"\r\n\r\n")
                if b" 101 " not in head.split(b"\r\n", 1)[0]:
                    import hashlib, base64
                    accept_key = ""
                    for line in head.split(b"\r\n"):
                        if line.lower().startswith(b"sec-websocket-key:"):
                            key = line.split(b":", 1)[1].strip().decode()
                            accept_key = base64.b64encode(
                                hashlib.sha1((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest()).decode()
                    resp = (b"HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\n"
                            b"Connection: Upgrade\r\nSec-WebSocket-Accept: " +
                            accept_key.encode() + b"\r\n\r\n")
                    sock.sendall(resp)
                    buf = rest
                    with self._lock:
                        st = json.dumps(self._state)
                    self._send_text(sock, st)

    @staticmethod
    def _send_text(sock, text):
        payload = text.encode("utf-8")
        n = len(payload)
        if n < 126:
            head = bytes([0x81, n])
        elif n < 65536:
            head = bytes([0x81, 126]) + struct.pack(">H", n)
        else:
            head = bytes([0x81, 127]) + struct.pack(">Q", n)
        sock.sendall(head + payload)

    @staticmethod
    def _try_frame(buf):
        if len(buf) < 2:
            return None
        fin = bool(buf[0] & 0x80)
        opcode = buf[0] & 0x0F
        length = buf[1] & 0x7F
        pos = 2
        if length == 126:
            if len(buf) < pos + 2:
                return None
            length = struct.unpack(">H", buf[pos:pos + 2])[0]
            pos += 2
        elif length == 127:
            if len(buf) < pos + 8:
                return None
            length = struct.unpack(">Q", buf[pos:pos + 8])[0]
            pos += 8
        mask = None
        if buf[1] & 0x80:
            if len(buf) < pos + 4:
                return None
            mask = buf[pos:pos + 4]
            pos += 4
        if len(buf) < pos + length:
            return None
        payload = buf[pos:pos + length]
        rest = buf[pos + length:]
        if mask:
            payload = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        return fin, opcode, payload, rest

    def close(self):
        self._stop = True
        with self._lock:
            self._hold = False
            conn = self._conn
        if conn is not None:
            try:
                conn.close()
            except OSError:
                pass
        try:
            self._srv.close()
        except OSError:
            pass


def _wait_until(cond, timeout_s=10.0, interval_s=0.05):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if cond():
            return True
        time.sleep(interval_s)
    return bool(cond())


def _make_port(port):
    return WsArmPort(host="127.0.0.1", port=port, state_stale_ms=500)


# ---------------------------------------------------------------------------
# 写し方の純関数
# ---------------------------------------------------------------------------

def _state(**over):
    s = {"t": "state", "state": "IDLE", "stowed": False, "deployed": False,
         "meas_ready": True, "meas_touch": True, "stow_confirm_wait": False,
         "stow_confirmed": False, "stow_confirm_rejected": False,
         "equip": {"stow_sw": False, "deploy_sw": True, "tip_drive": True,
                   "tip_contact": True, "tip_range": True},
         "tip": {"dir": None, "steps": 0, "contact": None, "range_mm": None},
         "meas": {"phase": "idle", "result": None, "reason": None,
                  "id": None, "tip_clear": True, "touched": None}}
    s.update(over)
    return s


def test_map_every_field():
    st = arm_status_from_state(_state(), 1000.0, 1100.0, 500)
    assert st == core.ArmCtlStatus(
        read_ms=1000.0, state="IDLE", stowed=False, deployed=False, meas_phase="idle",
        meas_result="", meas_reason="", meas_ready=True, tip_moving=False,
        meas_id=None, tip_clear=True, meas_touch=True, meas_touched=None,
        stow_sw=False, stow_confirm_wait=False, stow_confirmed=False,
        stow_confirm_rejected=False)


def test_map_with_results():
    st = arm_status_from_state(_state(
        state="HOLD", stowed=False, deployed=True, meas_ready=True, meas_touch=False,
        stow_confirm_wait=True, stow_confirmed=True, stow_confirm_rejected=True,
        tip={"dir": "down", "steps": 10, "contact": True, "range_mm": 200},
        meas={"phase": "lower", "result": "fault", "reason": "x", "id": 7,
              "tip_clear": False, "touched": False}), 0.0, 0.0, 500)
    assert st.state == "HOLD" and st.deployed is True and st.stowed is False
    assert st.meas_ready is True and st.meas_touch is False
    assert st.tip_moving is True
    assert st.meas_phase == "lower" and st.meas_result == "fault" and st.meas_reason == "x"
    assert st.meas_id == 7 and st.tip_clear is False
    assert st.meas_touched is False
    assert st.stow_confirm_wait is True and st.stow_confirmed is True
    assert st.stow_confirm_rejected is True
    assert st.stow_sw is False


def test_map_missing_and_stale():
    assert arm_status_from_state(None, 0.0, 0.0, 500) is None
    assert arm_status_from_state(_state(), 0.0, 501.0, 500) is None
    assert arm_status_from_state(_state(), 0.0, 500.0, 500) is not None
    assert arm_status_from_state({"t": "state"}, None, 0.0, 500) is None
    st = arm_status_from_state({"t": "state"}, 0.0, 0.0, 500)
    assert st is not None and st.state is None and st.meas_phase == "idle" and st.stowed is None


def test_map_warn_present():
    # 動く前の警告の音（DetailedDesign-arm.md §16.4 の state.warn）
    st = arm_status_from_state(_state(
        warn={"on": True, "preroll": True, "audible": False, "reason": "no_reply"}), 0.0, 0.0, 500)
    assert st is not None
    assert st.warn_on is True and st.warn_preroll is True
    assert st.warn_audible is False and st.warn_reason == "no_reply"


def test_map_warn_missing_or_broken_is_unknown():
    # warn が無い・壊れている欄は不明（None）。ほかの欄には効かない
    for s in ({"t": "state"}, _state(), _state(warn=None), _state(warn="x"),
              _state(warn={"on": 1, "preroll": "yes", "audible": 0, "reason": 3})):
        st = arm_status_from_state(s, 0.0, 0.0, 500)
        assert st is not None, s
        assert st.warn_on is None and st.warn_preroll is None
        assert st.warn_audible is None and st.warn_reason is None
    # 一部だけ壊れていても、読める欄は読む
    st = arm_status_from_state(_state(warn={"on": True, "audible": "yes", "reason": 3}), 0.0, 0.0, 500)
    assert st is not None and st.warn_on is True and st.warn_audible is None
    assert st.warn_preroll is None and st.warn_reason is None


def test_map_tip_clear_missing_or_not_bool_is_false():
    # 分からないときは先端が上がっていないとみなす（meas.tip_clear が無い・bool でないときは False）
    base = {"t": "state"}
    st = arm_status_from_state(base, 0.0, 0.0, 500)
    assert st is not None and st.tip_clear is False

    for bad in (None, 0, 1, "yes", 0.0, []):
        s = _state(meas={"phase": "idle", "result": None, "reason": None,
                         "id": None, "tip_clear": bad, "touched": None})
        st = arm_status_from_state(s, 0.0, 0.0, 500)
        assert st is not None
        assert st.tip_clear is False, bad


# ---------------------------------------------------------------------------
# 偽の腕の制御器相手の結合
# ---------------------------------------------------------------------------

def test_hello_ping_and_state():
    srv = FakeArmServer()
    port = _make_port(srv.port)
    try:
        assert _wait_until(lambda: srv.got("hello"))
        assert _wait_until(lambda: srv.got("ping"))
        with srv._lock:
            assert srv.texts[0].get("name") == "fk"
        st = port.status()
        assert _wait_until(lambda: port.status() is not None)
        assert port.status().state == "IDLE"
        assert port.status().stow_sw is False
        assert port.status().meas_touch is True
    finally:
        port.close()
        srv.close()


def test_goto_measure_stop_stow_confirm():
    srv = FakeArmServer()
    port = _make_port(srv.port)
    try:
        assert _wait_until(lambda: srv.got("hello"))
        # 繋がって状態が出てから積んだ指示は届く（つないでいない間の指示は捨てる）
        assert _wait_until(lambda: port.status() is not None)
        port.goto("deploy")
        assert _wait_until(lambda: srv.got("goto"))
        port.measure(180.0, 400.0, 3)
        assert _wait_until(lambda: srv.got_measure() is not None)
        m = srv.got_measure()
        assert m["id"] == 3 and m["range_target_mm"] == 180 and m["lower_max_mm"] == 400
        port.stop()
        assert _wait_until(lambda: srv.got("stop"))
        port.stow_confirm()
        assert _wait_until(lambda: srv.got("stow_confirm"))
    finally:
        port.close()
        srv.close()


def test_disconnected_goto_is_not_delivered_after_reconnect():
    """つなぎ直したあと古い指示（goto・measure・stop）が hello の直後に届かないこと。
    繋がっている間に積んだ goto は届く（test_goto_measure_stop_stow_confirm）。"""
    srv = FakeArmServer()
    port = _make_port(srv.port)
    try:
        assert _wait_until(lambda: srv.got("hello"))
        assert _wait_until(lambda: port.status() is not None)
        hellos_before = srv.count("hello")
        # 切る（新しい接続も受けない）
        srv.drop_and_hold()
        assert _wait_until(lambda: port.status() is None)
        # 切れている間に積む指示（捨てるべきもの）
        port.goto("deploy")
        port.measure(180.0, 400.0, 9)
        port.stop()
        port.stow_confirm()
        time.sleep(0.3)
        # つなぎ直す
        srv.resume()
        assert _wait_until(lambda: srv.count("hello") >= hellos_before + 1)
        assert _wait_until(lambda: port.status() is not None)
        time.sleep(0.5)
        assert not srv.got("goto")
        assert not srv.got("measure")
        assert not srv.got("stop")
        assert not srv.got("stow_confirm")
    finally:
        port.close()
        srv.close()
