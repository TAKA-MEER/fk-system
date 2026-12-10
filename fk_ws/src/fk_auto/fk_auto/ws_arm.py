"""腕の制御器の口の本物 WsArmPort（DetailedDesign-witness.md §1.1・DetailedDesign-arm.md §13.1）。

名前と形は DetailedDesign-arm.md §13.1 と firmware/arm/lib/arm_core/arm_codec.*（/ws/pc の JSON の正）
だけを使う:
- つなぎ先 ws://<host>:<port>/ws/pc。hello は {"t":"hello","name":"fk"}（最初に 1 回。来るまでほかの指示は捨てる）
- ping は口が 200 ms ごとに送る（接続の確かめ。途切れは腕の制御器側で PC_LINK になる）
- 送るのは goto（deploy/stow）・measure（id 付き）・stop・stow_confirm（WAIVER(demo): W-4）
- 状態は画面と同じ配信（encode_ui_state）。meas の欄（phase・result・reason・id・tip_clear・touched）と
  stowed・deployed・meas_ready・meas_touch・equip.stow_sw と warn（on・preroll・audible・reason。
  §16.4。無い・壊れている欄は None＝不明）などを ArmCtlStatus に読む

WebSocket のクライアントは標準ライブラリ（socket）だけで書く。新しい依存を増やさないため、
最小の WebSocket 実装は fk_auto.ws_lift の _WsConnection を使う。
受信は別スレッドで行い、最新の状態と受けた時刻だけを status() に渡す。ROS 2 の実行器は塞がない。
WitnessRunner は ROS の周期で status() を読むだけ（WebSocket のスレッドから直接呼ばない）。
ここだけが時計 (time.monotonic) を読む。
"""
from __future__ import annotations

import json
import threading
import time
from typing import Dict, List, Optional

from fk_auto import core
from fk_auto.ports import ArmCtlPort
from fk_auto.ws_lift import _WsConnection

MODULE_NAME = "fk"
PING_PERIOD_MS = 200.0


def _now_ms() -> float:
    return time.monotonic() * 1000.0


def _bool_or_none(v) -> Optional[bool]:
    return v if isinstance(v, bool) else None


# ---------------------------------------------------------------------------
# state の写し方（純関数。DetailedDesign-witness.md §1.1・-arm.md §13.1）
# ---------------------------------------------------------------------------

def arm_status_from_state(state: Optional[dict], received_ms: Optional[float],
                          now_ms: float, stale_ms: float) -> Optional[core.ArmCtlStatus]:
    """腕の制御器の state の JSON と受けた時刻から core.ArmCtlStatus を作る。

    state が無い・読めない・stale_ms を超えて古いときは None（切れた）。
    meas は無い／result は null のときは meas_result は ""、meas_phase は idle。
    meas.id は null（まだ無ければ）のとき None。meas.touched は null（流していなければ）のとき None。
    tip.dir は up/down のとき先端が動いている（tip_moving True）。
    """
    if not isinstance(state, dict) or received_ms is None:
        return None
    if now_ms - received_ms > stale_ms:
        return None
    meas = state.get("meas")
    meas = meas if isinstance(meas, dict) else {}
    mp = meas.get("phase")
    meas_phase = mp if isinstance(mp, str) else "idle"
    mr = meas.get("result")
    meas_result = mr if isinstance(mr, str) else ""
    mreason = meas.get("reason")
    meas_reason = mreason if isinstance(mreason, str) else ""
    mid = meas.get("id")
    meas_id = int(mid) if isinstance(mid, (int, float)) and not isinstance(mid, bool) else None
    tip_clear = meas.get("tip_clear")
    tip_clear = bool(tip_clear) if isinstance(tip_clear, bool) else False
    touched = meas.get("touched")
    meas_touched = bool(touched) if isinstance(touched, bool) else None
    warn = state.get("warn")
    warn = warn if isinstance(warn, dict) else {}
    warn_reason = warn.get("reason")
    tip = state.get("tip")
    tip = tip if isinstance(tip, dict) else {}
    tip_dir = tip.get("dir")
    tip_moving = tip_dir in ("up", "down")
    equip = state.get("equip")
    equip = equip if isinstance(equip, dict) else {}
    st = state.get("state")
    scw = state.get("stow_confirm_wait")
    scd = state.get("stow_confirmed")
    scr = state.get("stow_confirm_rejected")
    return core.ArmCtlStatus(
        read_ms=received_ms,
        state=st if isinstance(st, str) else None,
        stowed=_bool_or_none(state.get("stowed")),
        deployed=_bool_or_none(state.get("deployed")),
        meas_phase=meas_phase,
        meas_result=meas_result,
        meas_reason=meas_reason,
        meas_ready=_bool_or_none(state.get("meas_ready")),
        tip_moving=tip_moving,
        meas_id=meas_id,
        tip_clear=tip_clear,
        meas_touch=_bool_or_none(state.get("meas_touch")),
        meas_touched=meas_touched,
        stow_sw=_bool_or_none(equip.get("stow_sw")),
        stow_confirm_wait=bool(scw) if isinstance(scw, bool) else False,
        stow_confirmed=bool(scd) if isinstance(scd, bool) else False,
        stow_confirm_rejected=bool(scr) if isinstance(scr, bool) else False,
        warn_on=_bool_or_none(warn.get("on")),
        warn_preroll=_bool_or_none(warn.get("preroll")),
        warn_audible=_bool_or_none(warn.get("audible")),
        warn_reason=warn_reason if isinstance(warn_reason, str) else None,
    )


# ---------------------------------------------------------------------------
# WsArmPort
# ---------------------------------------------------------------------------

class WsArmPort(ArmCtlPort):
    """腕の制御器の口。hello は接続ごとに 1 回。ping は 200 ms ごと。

    送る指示は口の中の送り列に入れ、受信スレッドが送る（ROS の実行器は塞がない）。
    受信スレッドは state が stale_ms 届かなければ閉じて hello からやり直す
    （WsLiftPort と同じ）。
    """

    def __init__(self, host: str = "fk-arm.local", port: int = 80,
                 state_stale_ms: float = 1000, ping_period_ms: float = PING_PERIOD_MS):
        self._host, self._port = host, int(port)
        self._stale_ms = float(state_stale_ms)
        self._ping_ms = float(ping_period_ms)
        self._lock = threading.Lock()
        self._state: Optional[dict] = None
        self._state_ms: Optional[float] = None
        self._outbox: List[Dict] = []
        self._connected_ms = 0.0
        self._last_ping_ms = 0.0
        self._closed = False
        self._thread = threading.Thread(target=self._run, name="ws-arm", daemon=True)
        self._thread.start()

    # --- ArmCtlPort ---
    def status(self) -> Optional[core.ArmCtlStatus]:
        with self._lock:
            state, received = self._state, self._state_ms
        return arm_status_from_state(state, received, _now_ms(), self._stale_ms)

    def goto(self, pos: str) -> None:
        self._enqueue({"t": "goto", "pos": pos})

    def measure(self, range_target_mm: float, lower_max_mm: float, measure_id: int) -> None:
        self._enqueue({"t": "measure", "id": int(measure_id),
                       "range_target_mm": int(range_target_mm),
                       "lower_max_mm": int(lower_max_mm)})

    def stop(self) -> None:
        self._enqueue({"t": "stop"})

    # WAIVER(demo): W-4 格納の確かめ（DetailedDesign-witness.md §8.2）。/ws/pc だけ。
    def stow_confirm(self) -> None:
        self._enqueue({"t": "stow_confirm"})

    def close(self) -> None:
        with self._lock:
            self._closed = True

    # --- 送り列 ---
    def _enqueue(self, msg: Dict) -> None:
        # つないでいない間の指示は積まない（つなぎ直したあと古い指示が届く危険）。
        # 腕の制御器はつながりが切れると PC_LINK で自分で止まるので stop も積まない。
        with self._lock:
            if not self._closed and self._state_ms is not None:
                self._outbox.append(msg)

    def _drain_outbox(self, conn: _WsConnection) -> None:
        while True:
            with self._lock:
                if not self._outbox:
                    break
                msg = self._outbox.pop(0)
            conn.send_text(json.dumps(msg))

    def _is_closed(self) -> bool:
        with self._lock:
            return self._closed

    # --- 受信スレッド ---
    def _run(self) -> None:
        while not self._is_closed():
            conn: Optional[_WsConnection] = None
            try:
                conn = _WsConnection(self._host, self._port, "/ws/pc")
                # つなぎ直した直後の hello の前に、古い送り列を空にする（切れている間の指示は送らない）
                with self._lock:
                    self._outbox = []
                conn.send_text(json.dumps({"t": "hello", "name": MODULE_NAME}))
                connected_ms = _now_ms()
                with self._lock:
                    self._connected_ms = connected_ms
                    self._last_ping_ms = connected_ms
                    self._state, self._state_ms = None, None
                while not self._is_closed():
                    text = conn.poll_text()
                    if text is not None:
                        try:
                            msg = json.loads(text)
                        except ValueError:
                            msg = None
                        if isinstance(msg, dict) and msg.get("t") == "state":
                            with self._lock:
                                self._state, self._state_ms = msg, _now_ms()
                    self._drain_outbox(conn)
                    # ping は口が自分で出す（200 ms ごと。§13.1）
                    now = _now_ms()
                    with self._lock:
                        due_ping = (now - self._last_ping_ms) >= self._ping_ms
                    if due_ping:
                        conn.send_text(json.dumps({"t": "ping"}))
                        with self._lock:
                            self._last_ping_ms = now
                    with self._lock:
                        received = self._state_ms
                    if received is not None and now - received > self._stale_ms:
                        break
                    if received is None and now - connected_ms > self._stale_ms:
                        break
            except Exception:
                time.sleep(0.05)
            finally:
                if conn is not None:
                    conn.close()
                with self._lock:
                    self._state, self._state_ms = None, None
