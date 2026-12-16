"""アームの制御器の偽物 fk_sim.fake_arm（WP-PANEL-02。DetailedDesign-panel.md §6）。

真似るもの: fk-system ファーム（firmware/arm。DetailedDesign-arm.md §6・§13・§14）。
平面の話（状態の遷移・測定の流れ・止め方）は `arm_machine.cpp`・`measure_machine.cpp`
の規則を、時刻駆動の純粋な model（`FakeArmModel`）として写した。
WebSocket の出入り（`/ws/pc` のサーバ・昇降部の `/ws/module` のクライアント）は
この model の薄皮で、model の試験は ROS なし・aiohttp なしで回る。

- `/ws/pc`（1 本だけ。2 本目は即閉じる。ファーム §13.1）: hello・ping・goto deploy/stow・
  measure・stop・stow_confirm を受け、状態を 100 ms ごとに配信する。
  欄は `arm_codec.cpp` の `encode_ui_state` と同じ書く（`meas.tip_clear`・`meas.touched`・
  `meas_touch`・`stow_confirm_*` 等を含む）。
- 昇降部: `/ws/module` に `role: arm`（`name: fk-arm`。hve protocol-arm §2.1）で繋ぎ、
  `{"t":"arm","out":…}` を 100 ms ごとに送る。`out` の決め方はファーム §6
  （格納していて止まっていれば `false`、PRECHECK 以降は `true`、起動直後は `null`）。
- `goto deploy` は PRECHECK → `fake_arm_move_s` 秒で deployed。`goto stow` は
  `fake_arm_move_s` 秒で stowed。`goto deploy` は昇降部の `state.arm.link` と
  `out` が `true` で返るまで動かない（§6 の約束）。
- `measure` はファーム §13.2（`W-3` で `meas_touch: true` の流れ）:
  `lower`（昇降部へ `hold down`。下げた量が `fake_arm_lower_mm` に届いたら止める）→
  `contact`（先端を下げる。`fake_arm_phase_s` 秒）→ `saved`（`fake_arm_phase_s` 秒）→
  `tip_up`（`fake_arm_phase_s` 秒。先端を戻す）→ `raise_back`（`goto` で始めの高さへ）→
  `done`。`fake_arm_cover_count` 回目までは `lower` の途中で止めて上げ戻し、結果 `cover`。
- カバーを場所で判定する選び（`--pose-source gazebo`。WP-PANEL-13）: 起動時に裏スレッドが
  機体の真の位置（Gazebo の `/get_entity_state`。描画サービスと同じ取り方・実体名）を
  周期に取り、最新の位置を持っておく。`measure` を受けたときはその最新値を読むだけにし
  （同期に取らない。初回のサービス発見の遅れで状態の配信を止めない）、先の位置の円
  （半径 `fake_arm_tip_radius_m`）がシーンの `covers` のどれかの天板の長方形にかかれば、
  回数の選びとどちらかが当たったときに `cover` の流れにする。最新値が無い・古いときは
  かからない扱いで警告を 1 回だけ出す。既定は `none`（今までどおり位置を取らない）。
- やめる（`stop`・`pc_link` の途切れ・昇降部の state の途切れ・持ち主が arm でなくなった。
  §13.2 の「やめる」）: 昇降部へ `hold stop` → `release`。先端は止めるが下げたままにし、
  `tip_clear` は `false` のまま残る。自分からは上げ戻さない・続きをしない。
- `stow_confirm` は `stow_sw` オン（この偽物）では受け付けない（`stow_confirm_rejected`
  を 1 秒間 `true`。ファーム §14.2 と同じ扱い）。

値（名前は DetailedDesign-names.md §2・§5.1 の形に倣う。文書は実装管理担当が直す）:
  fake_arm_move_s・fake_arm_phase_s・fake_arm_lower_mm・fake_arm_cover_count・
  fake_arm_pc_port・fake_arm_lift_host・fake_arm_lift_port。
起動の引数・環境変数の両方で渡す。既定は下の `FakeArmConfig`。
"""
from __future__ import annotations

import argparse
import json
import math
import os
import threading
import time
from dataclasses import dataclass, field

# --- 値（DetailedDesign-arm.md §8・§13.4 の仮値。速度だけ既定を持つ）---
PC_LINK_TIMEOUT_MS = 1000.0      # ARM_PC_LINK_TIMEOUT_MS（§13.4）
LIFT_STATE_TIMEOUT_MS = 2500.0   # ARM_LIFT_STATE_TIMEOUT_MS（§8）
PRECHECK_TIMEOUT_MS = 3000.0     # ARM_PRECHECK_TIMEOUT_MS（§8）
LIFT_CMD_PERIOD_MS = 100.0       # ARM_LIFT_CMD_PERIOD_MS（§13.4）
LIFT_MEAS_LOWER_SPEED = 30       # ARM_MEAS_LOWER_SPEED（§13.4）
LIFT_MEAS_RAISE_SPEED = 50       # ARM_MEAS_RAISE_SPEED（§13.4）
STATE_PERIOD_MS = 100.0          # 配信の周期（§5・§13.1）
ARM_PERIOD_MS = 100.0            # `arm` を送る周期（§6 の LIFT_ARM_PERIOD_MS と同じ 100）
ARM_NAME = "fk-arm"              # hve protocol-arm §2.1 の取り決める名前
ARM_HELLO = {"t": "hello", "name": ARM_NAME, "role": "arm", "operator": "auto",
             "ceiling_sensor": False, "busy_label": "測定操作中", "fw": "fake-0.1.0"}

# 使い慣れた既定（sim の腕ありの選びで回すときの既定。試験は短く渡す）
DEFAULT_MOVE_S = 1.0
DEFAULT_PHASE_S = 0.3
DEFAULT_LOWER_MM = 100.0
DEFAULT_COVER_COUNT = 0
DEFAULT_PC_PORT = 8930
DEFAULT_TIP_FORWARD_M = 1.76      # fake_arm_tip_forward_m（機体の中心から先の前への距離）
DEFAULT_TIP_RADIUS_M = 0.02       # fake_arm_tip_radius_m（先の円の半径）
GAZEBO_STATE_SERVICE = "/get_entity_state"   # sim_render と同じサービス
ROBOT_ENTITY = "th_robot"                  # sim_render と同じ実体名（既定）
POSE_TIMEOUT_S = 2.0
POSE_POLL_S = 0.2       # 位置の裏スレッドが取り手を呼ぶ周期（5 Hz）
POSE_MAX_AGE_S = 1.0    # この秒数より古い最新値は「位置が取れない」として扱う


def _now_ms() -> float:
    return time.monotonic() * 1000.0


def _tri_str(v) -> object:
    """True/False/None を JSON の true/false/null の値にそのまま返す（Python の True/False/None）。"""
    if v is True:
        return True
    if v is False:
        return False
    return None


def tip_position(pose, tip_forward_m):
    """機体の位置 `(x, y, yaw)` と先の前への距離から、先の位置 `(x, y)` を出す（純関数）。"""
    x, y, yaw = (float(pose[0]), float(pose[1]), float(pose[2]))
    f = float(tip_forward_m)
    return (x + f * math.cos(yaw), y + f * math.sin(yaw))


def tip_cover_hit(pose, tip_forward_m, tip_radius_m, covers):
    """先の円がカバーの天板の長方形にかかるか（純関数。ROS を読まない）。

    戻り値は `(かかったか, かかったカバーの番号か None)`。番号は `covers` の並びでの位置。
    カバーの `yaw` は盤の `front_yaw` と同じ取り方: `w` の向きは yaw の向きに直交する
    盤の幅の向き（単位ベクトル `(-sin yaw, cos yaw)`）、`d` の向きは奥行きの向き
    （yaw の向き。その逆向きでも長方形は同じ）。判定は長方形の局所座標での最近点との
    距離が半径以下かで、角の丸みも正しく扱う（各軸の比較だけでは角の外側を誤判定する）。
    """
    tx, ty = tip_position(pose, tip_forward_m)
    r = float(tip_radius_m)
    for i, cover in enumerate(covers or []):
        dx, dy = tx - float(cover["x"]), ty - float(cover["y"])
        yaw = float(cover["yaw"])
        sy, cy = math.sin(yaw), math.cos(yaw)
        u = -sy * dx + cy * dy     # 幅の向き（w）
        v = -cy * dx - sy * dy     # 奥行きの向き（d）
        du = max(abs(u) - float(cover["w"]) / 2.0, 0.0)
        dv = max(abs(v) - float(cover["d"]) / 2.0, 0.0)
        if math.hypot(du, dv) <= r:
            return True, i
    return False, None


def _flatten_scene_json_covers(data):
    out = []
    for panel in data.get("panels", []):
        for cover in panel.get("covers", []) or []:
            out.append({**cover, "panel_id": panel.get("id", "")})
    return out


def load_covers(scene_dir):
    """シーンのディレクトリ（生成物の `scene.json`）か記述のパスからカバーの一覧を読む。

    `--scene-dir` は生成物のディレクトリを受け、無いときは記述 YAML のパスも受ける
    （既存の起動の流儀は描画サービスの `scene_dir`＝生成物のディレクトリ）。
    """
    if not scene_dir:
        return []
    path = str(scene_dir)
    if os.path.isdir(path):
        json_path = os.path.join(path, "scene.json")
        if os.path.isfile(json_path):
            with open(json_path, encoding="utf-8") as f:
                return _flatten_scene_json_covers(json.load(f))
        for name in sorted(os.listdir(path)):
            if name.endswith((".yaml", ".yml")):
                return load_covers(os.path.join(path, name))
        raise FileNotFoundError(f"scene.json も記述 YAML もありません: {path}")
    if path.endswith(".json"):
        with open(path, encoding="utf-8") as f:
            return _flatten_scene_json_covers(json.load(f))
    if path.endswith((".yaml", ".yml")):
        from fk_sim.scene.model import all_covers, load_scene
        return all_covers(load_scene(path))
    raise ValueError(f"シーンのディレクトリか YAML/JSON のパスでなければいけません: {path}")


@dataclass
class FakeArmConfig:
    """起動の値（引数・環境変数で渡す。名前は names §2・§5.1 に倣った）。"""
    move_s: float = DEFAULT_MOVE_S          # fake_arm_move_s
    phase_s: float = DEFAULT_PHASE_S        # fake_arm_phase_s
    lower_mm: float = DEFAULT_LOWER_MM      # fake_arm_lower_mm
    cover_count: int = DEFAULT_COVER_COUNT  # fake_arm_cover_count
    pc_port: int = DEFAULT_PC_PORT          # fake_arm_pc_port
    lift_host: str = "127.0.0.1"            # fake_arm_lift_host
    lift_port: int = 18080                  # fake_arm_lift_port
    tip_forward_m: float = DEFAULT_TIP_FORWARD_M  # fake_arm_tip_forward_m
    tip_radius_m: float = DEFAULT_TIP_RADIUS_M    # fake_arm_tip_radius_m
    pose_source: str = "none"                     # fake_arm_pose_source（gazebo | none）
    scene_dir: str = ""                           # fake_arm_scene_dir（生成物のディレクトリ）
    covers: list = field(default_factory=list)    # 場所で判定するカバーの一覧


# ---------------------------------------------------------------------------
# 偽物の判定（arm_core の真似。時刻駆動）
# ---------------------------------------------------------------------------

class FakeArmModel:
    """アームの制御器の状態と判定。`advance(now_ms)` で時間を進める（ROS・通信なし）。

    時刻は monotonic 由来の ms（呼び出し側＝サーバの時計）。通信（`/ws/pc` の受信・
    昇降部の state）を `on_pc`・`on_lift_state` で渡し、昇降部への命令を
    `due_lift_cmds` で取り出す。呼び出し側は 1 スレッド（tick）+ 昇降部の受信スレッド
    から呼ぶだけ（錠は内側でかける）。
    """

    def __init__(self, config: FakeArmConfig | None = None):
        self.cfg = config or FakeArmConfig()
        self._lock = threading.Lock()
        # --- 腕の状態（ArmMachine）。stow_sw オン（付いている。§11 既定）の作り ---
        self.state = "IDLE"                 # IDLE / PRECHECK / MOVING / HOLD
        self.move_to = ""                   # deploy / stow（MOVING の行き先）
        self.move_due_ms: float | None = None
        self.precheck_since_ms = 0.0
        self.precheck_failed = False
        self.stowed = True
        self.deployed = False
        self.seq = 0
        # --- 本システムとの接続（pc_link）---
        self.pc_hello = False
        self._have_ping = False
        self._last_ping_ms = 0.0
        self._move_from_pc = False          # いまの動きが本システムの指示か
        # --- 機器の構成（§11。全部オンの作り。meas_ready / meas_touch は true）---
        self.equip = {"stow_sw": True, "deploy_sw": True, "tip_drive": True,
                      "tip_contact": True, "tip_range": True}
        self.stow_confirmed = False         # W-4。stow_sw オンでは立たない
        self.stow_confirm_rejected = False
        self._stow_reject_until_ms = 0.0
        # --- 昇降部の state（受けた時刻で古さを数える）---
        self._have_lift = False
        self._lift_at_ms = 0.0
        self._lift_link: bool | None = None
        self._lift_out: bool | None = None
        self._lift_height: float | None = None
        self._lift_height_ok = False
        self._lift_owner: str | None = None
        self._lift_goto_by: str | None = None
        self._lift_goto_press: int | None = None
        self._lift_goto_target: float | None = None
        self._lift_goto_status: str | None = None
        self._lift_goto_reason: str | None = None
        # --- 測定の流れ（MeasureMachine。W-3 meas_touch true の流れ）---
        self.meas_phase = "idle"            # idle / lower / contact / saved / tip_up / raise_back
        self.meas_result: str | None = None  # None は null（まだ流していない・受けたばかり）
        self.meas_reason: str | None = None
        self.meas_id: int | None = None
        self.start_height_mm = 0
        self.lowered_mm = 0
        self.tip_steps = 0                  # 先端の歩数（contact で増える）
        self.tip_clear = True
        self.touched: bool | None = None    # None は null（流していなければ）
        self._have_flow = False
        self._tip_baseline_steps = 0
        self._range_target_mm = 0
        self._lower_max_mm = 0
        self._press = 0                     # 昇降部への press（接続ごとでなく通し番号でよい）
        self._phase_since_ms = 0.0
        self._contact_start_steps = 0
        self._pending_result: str | None = None   # not_reached / no_contact / cover
        self._cover_seen = 0                # 受けた measure の数（cover の回数に使う）
        self._saw_owner_arm = False
        self._outbox: list[dict] = []
        # --- カバーを場所で判定する選び（WP-PANEL-13）---
        # pose_provider は () -> (x, y, yaw) | None の呼び手。試験が差し替え、
        # gazebo のときはサーバが Gazebo の取り手を入れる。measure の処理では
        # これを呼ばない。起動時に裏スレッドが周期で呼び、最新の位置を下に持っておく。
        self.pose_provider = None
        self._pose_lock = threading.Lock()
        self._latest_pose = None
        self._latest_pose_at: float | None = None
        self._pose_poll_thread = None
        self._pose_poll_stop = None
        self._pose_warned = False
        self.pose_warnings: list[str] = []
        self.cover_judge_logs: list[str] = []
        self._geom_cover = False
        self._geom_cover_index: int | None = None
        self._geom_tip = None

    # ------------------------------------------------------------------ 受信

    def on_lift_state(self, state: dict, now_ms: float) -> None:
        with self._lock:
            if not isinstance(state, dict) or state.get("t") != "state":
                return
            self._have_lift = True
            self._lift_at_ms = now_ms
            arm = state.get("arm")
            arm = arm if isinstance(arm, dict) else {}
            link, out = arm.get("link"), arm.get("out")
            self._lift_link = link if isinstance(link, bool) else None
            self._lift_out = out if isinstance(out, bool) else None
            h = state.get("height_mm")
            if state.get("height_ok") is True and isinstance(h, (int, float)) and not isinstance(h, bool):
                self._lift_height = float(h)
            else:
                self._lift_height = None
            self._lift_height_ok = state.get("height_ok") is True
            owner = state.get("owner")
            self._lift_owner = owner if isinstance(owner, str) else None
            goto = state.get("goto")
            if isinstance(goto, dict):
                self._lift_goto_by = goto.get("by") if isinstance(goto.get("by"), str) else None
                self._lift_goto_press = goto.get("press") if isinstance(goto.get("press"), int) else None
                self._lift_goto_target = goto.get("target_mm") if isinstance(goto.get("target_mm"), int) else None
                self._lift_goto_status = goto.get("status") if isinstance(goto.get("status"), str) else None
                self._lift_goto_reason = goto.get("reason") if isinstance(goto.get("reason"), str) else None
            else:
                self._lift_goto_by = None
                self._lift_goto_press = None
                self._lift_goto_target = None
                self._lift_goto_status = None
                self._lift_goto_reason = None

    def on_pc(self, msg: dict, now_ms: float) -> None:
        """`/ws/pc` のメッセージ（hello の前は指示だけ捨てる。§13.1）。"""
        if not isinstance(msg, dict):
            return
        t = msg.get("t")
        if t == "hello":
            with self._lock:
                self.pc_hello = True
                self._have_ping = True
                self._last_ping_ms = now_ms
            return
        if t == "ping":
            with self._lock:
                if self.pc_hello:
                    self._have_ping = True
                    self._last_ping_ms = now_ms
            return
        if not self.pc_hello:
            return  # hello の前に来た指示は捨てる
        if t == "goto":
            with self._lock:
                self._on_goto(msg.get("pos"), now_ms)
        elif t == "measure":
            with self._lock:
                self._on_measure(msg.get("id"), msg.get("range_target_mm"),
                                 msg.get("lower_max_mm"), now_ms)
        elif t == "stop":
            with self._lock:
                self._on_stop(now_ms)
        elif t == "stow_confirm":
            with self._lock:
                # stow_sw オンなので受け付けない（§14.2 の条件を満たさない）。
                self.stow_confirm_rejected = True
                self._stow_reject_until_ms = now_ms + 1000.0

    # ------------------------------------------------------------------ 置く

    def _on_goto(self, pos, now_ms: float) -> None:
        if pos not in ("deploy", "stow"):
            return
        if self.meas_phase != "idle":
            return  # 測定の流れの間はドラムの goto を受けない（§13.2）
        if self.state not in ("IDLE", "HOLD"):
            return
        if pos == "deploy":
            # §6: PRECHECK へ。out はこの時点で true になる（送り始める）
            self.state = "PRECHECK"
            self.move_to = "deploy"
            self.precheck_since_ms = now_ms
            self._move_from_pc = True
        else:
            # 格納は §6 の確かめを通さない（§5 の表）
            self.state = "MOVING"
            self.move_to = "stow"
            self.move_due_ms = now_ms + self.cfg.move_s * 1000.0
            self._move_from_pc = True

    def _on_measure(self, mid, range_mm, lower_max_mm, now_ms: float) -> None:
        # 測定の流れの間は measure を受けない（ファーム §13.2。id も触らない）。
        if self._meas_phase_active():
            return
        # 受けた・拒んだどちらの measure の id も状態に返す（§13.1。まだ無ければ null）。
        if isinstance(mid, (int, float)) and not isinstance(mid, bool) and int(mid) > 0:
            self.meas_id = int(mid)
        else:
            return
        if not isinstance(range_mm, (int, float)) or isinstance(range_mm, bool) \
                or not isinstance(lower_max_mm, (int, float)) or isinstance(lower_max_mm, bool):
            self._reject("bad_numbers")
            return
        # 受けるとき（§13.2）。1 つでも欠ければ rejected。
        if not self.deployed:
            self._reject("not_deployed")
        elif self._meas_phase_active():
            self._reject("busy")
        elif self._lift_stale(now_ms) or self._lift_height is None or not self._lift_height_ok:
            self._reject("height_unknown")
        elif not self._pc_link(now_ms):
            self._reject("PC_LINK")
        else:
            self._cover_seen += 1
            self._judge_cover()
            self.meas_result = None
            self.meas_reason = None
            self._range_target_mm = int(range_mm)
            self._lower_max_mm = int(lower_max_mm)
            self.start_height_mm = int(self._lift_height or 0)
            self.lowered_mm = 0
            self._phase_since_ms = now_ms
            self._have_flow = True
            self._tip_baseline_steps = self.tip_steps
            self.touched = False
            self._pending_result = None
            self._saw_owner_arm = False
            self.meas_phase = "lower"
            self._press += 1
            self._outbox.append({"t": "hold", "press": self._press, "dir": "down",
                                 "speed": LIFT_MEAS_LOWER_SPEED})

    def set_latest_pose(self, pose, at: float | None = None) -> None:
        """裏スレッドが取った最新の位置を置く（`None` は置かない）。"""
        if pose is None:
            return
        with self._pose_lock:
            self._latest_pose = (float(pose[0]), float(pose[1]), float(pose[2]))
            self._latest_pose_at = time.monotonic() if at is None else float(at)

    def latest_pose(self, max_age_s: float = POSE_MAX_AGE_S):
        """最新の位置を返す。まだ無い・`max_age_s` より古いときは `None`。"""
        with self._pose_lock:
            pose, at = self._latest_pose, self._latest_pose_at
        if pose is None or at is None or time.monotonic() - at > max_age_s:
            return None
        return pose

    def _judge_cover(self) -> None:
        """measure を受けたときのカバーの場所の判定（`pose_source: gazebo` のときだけ）。

        裏スレッドが持っている最新の位置を読むだけにし、取り手を同期に呼ばない
        （初回のサービス発見の遅れで状態の配信が止まらないようにする）。最新値が
        まだ無い・古いときは「位置が取れない」と同じ扱い（かからない・警告1回）。
        判定したら 1 行ログを残す。
        """
        self._geom_cover = False
        self._geom_cover_index = None
        self._geom_tip = None
        if self.cfg.pose_source != "gazebo":
            return
        pose = self.latest_pose()
        if pose is None:
            if not self._pose_warned:
                self._pose_warned = True
                msg = ("fake_arm: 機体の位置が取れないためカバーはなしとして扱います"
                       "（警告は 1 回だけ）")
                self.pose_warnings.append(msg)
                print(msg, flush=True)
            line = "fake_arm cover判定: tip=(unknown) cover=なし（位置が取れない）"
            self.cover_judge_logs.append(line)
            print(line, flush=True)
            return
        hit, index = tip_cover_hit(pose, self.cfg.tip_forward_m,
                                   self.cfg.tip_radius_m, self.cfg.covers)
        self._geom_cover = hit
        self._geom_cover_index = index if hit else None
        self._geom_tip = tip_position(pose, self.cfg.tip_forward_m)
        line = (f"fake_arm cover判定: tip=({self._geom_tip[0]:.3f},{self._geom_tip[1]:.3f}) "
                f"cover={index if hit else 'なし'}")
        self.cover_judge_logs.append(line)
        print(line, flush=True)

    def _reject(self, reason: str) -> None:
        self.meas_result = "rejected"
        self.meas_reason = reason
        self.meas_phase = "idle"

    def _on_stop(self, now_ms: float) -> None:
        if self.meas_phase != "idle":
            self._abort("stopped", "stop", now_ms)
        elif self.state in ("MOVING", "PRECHECK"):
            self.state = "IDLE"
            self.deployed = False
            self.move_due_ms = None

    # ------------------------------------------------------------------ 進める

    def _pc_link(self, now_ms: float) -> bool:
        return (self.pc_hello and self._have_ping
                and (now_ms - self._last_ping_ms) <= PC_LINK_TIMEOUT_MS)

    def _lift_stale(self, now_ms: float) -> bool:
        return (not self._have_lift or (now_ms - self._lift_at_ms) > LIFT_STATE_TIMEOUT_MS)

    def _meas_phase_active(self) -> bool:
        return self.meas_phase != "idle"

    def _abort(self, result: str, reason: str, now_ms: float) -> None:
        """§13.2「やめる」（どの phase でも）: hold stop → release、先端は止める。
        下がったままなら tip_clear は false のまま。自分からは上げ戻さない。
        """
        self.meas_phase = "idle"
        self.meas_result = result
        self.meas_reason = reason
        self._pending_result = None
        self._tip_clear_refresh()
        self._press += 1
        self._outbox.append({"t": "hold", "press": self._press, "dir": "stop", "speed": 0})
        self._outbox.append({"t": "release", "press": self._press})

    def _tip_clear_refresh(self) -> None:
        # §13.1: 一度も流していない、または下げた歩数をすべて戻している
        self.tip_clear = (not self._have_flow) or (self.tip_steps <= self._tip_baseline_steps)

    def advance(self, now_ms: float) -> None:
        """時間を 1 段進める（呼び出し側は周期で呼ぶ）。"""
        with self._lock:
            link = self._pc_link(now_ms)
            # stow_confirm_rejected は 1 秒間（§14.2 の配信）
            if self.stow_confirm_rejected and now_ms >= self._stow_reject_until_ms:
                self.stow_confirm_rejected = False
            # --- 本システムと切れた（PC_LINK。§13.3。FAULT にはしない）---
            if self.meas_phase != "idle":
                if not link:
                    self._abort("stopped", "PC_LINK", now_ms)
                elif self._lift_stale(now_ms):
                    self._abort("fault", "LIFT_LINK", now_ms)
                elif self._owner_lost() and not self._raise_back_arrived():
                    self._abort("stopped", "owner", now_ms)
            if self._move_from_pc and self.state in ("PRECHECK", "MOVING") and not link:
                # 起こしている途中で PC_LINK なら止めて IDLE（§13.3）
                self.state = "IDLE"
                self.deployed = False
                self.move_due_ms = None
            # --- 腕の状態ごとの動き ---
            if self.state == "PRECHECK":
                ready = (not self._lift_stale(now_ms) and self._lift_link is True
                         and self._lift_out is True)
                if ready:
                    self.state = "MOVING"
                    self.move_due_ms = now_ms + self.cfg.move_s * 1000.0
                    self.precheck_failed = False
                elif (now_ms - self.precheck_since_ms) > PRECHECK_TIMEOUT_MS:
                    self.state = "IDLE"
                    self.precheck_failed = True
                    self._move_from_pc = False
            elif self.state == "MOVING":
                if self.move_due_ms is not None and now_ms >= self.move_due_ms:
                    if self.move_to == "deploy":
                        self.state = "HOLD"
                        self.deployed, self.stowed = True, False
                    else:
                        self.state = "IDLE"
                        self.deployed, self.stowed = False, True
                    self.move_due_ms = None
                    self._move_from_pc = False
            # --- 測定の流れ ---
            self._step_measure(now_ms)

    def _raise_back_arrived(self) -> bool:
        # 自分の raise_back の goto が着いた周期は、昇降部が持ち主を離す（owner が null）と
        # 同じ state に ARRIVED を出す。自分の離し方と同じく正常として、先に流れを終える。
        return (self.meas_phase == "raise_back"
                and self._lift_goto_by == "fk-arm"
                and self._lift_goto_press == self._press
                and self._lift_goto_status == "ARRIVED")

    def _owner_lost(self) -> bool:
        # measure_machine.cpp と同じ見方（差し戻し）。昇降部の state が古い間は「やめる」側
        # （LIFT_LINK）で扱うので、ここでは state が新しい前提で owner だけを見る。
        commanding = self.meas_phase in ("lower", "raise_back")
        if commanding:
            if self._lift_owner == "arm":
                self._saw_owner_arm = True
            return bool(self._saw_owner_arm and self._lift_owner != "arm")
        owner = self._lift_owner
        return bool(owner is not None and owner != "arm")

    def _step_measure(self, now_ms: float) -> None:
        ph = self.meas_phase
        if ph == "idle":
            return
        if self._lift_height is not None and not self._lift_stale(now_ms):
            self.lowered_mm = int(round(self.start_height_mm - self._lift_height))
        if ph == "lower":
            span = (now_ms - self._phase_since_ms) / 1000.0
            count_cover = self._cover_seen <= self.cfg.cover_count
            if (count_cover or self._geom_cover) and span >= self.cfg.phase_s:
                # cover: 回数の選びか場所の判定のどちらかが当たれば、lower の途中で
                # 止めて上げ戻し、結果 cover（§6 の設定・WP-PANEL-13）
                self._press += 1
                self._outbox.append({"t": "hold", "press": self._press, "dir": "stop", "speed": 0})
                self._outbox.append({"t": "release", "press": self._press})
                self._pending_result = "cover"
                self._start_raise_back(now_ms)
            elif self.lowered_mm >= self._lower_max_mm:
                self._press += 1
                self._outbox.append({"t": "hold", "press": self._press, "dir": "stop", "speed": 0})
                self._outbox.append({"t": "release", "press": self._press})
                self._pending_result = "not_reached"
                self.meas_reason = "lower_max"
                self._start_raise_back(now_ms)
            elif self.lowered_mm >= self.cfg.lower_mm:
                # 距離の目標は「下げた量」で置く（架空の値。距離計は使わない）。
                self._press += 1
                self._outbox.append({"t": "hold", "press": self._press, "dir": "stop", "speed": 0})
                self._outbox.append({"t": "release", "press": self._press})
                self.meas_phase = "contact"
                self._phase_since_ms = now_ms
                self._contact_start_steps = self.tip_steps
                self.touched = True
        elif ph == "contact":
            span = (now_ms - self._phase_since_ms) / 1000.0
            frac = min(1.0, span / max(self.cfg.phase_s, 1e-9))
            self.tip_steps = self._contact_start_steps + int(round(100 * frac))
            if span >= self.cfg.phase_s:
                self.meas_phase = "saved"
                self._phase_since_ms = now_ms
        elif ph == "saved":
            if (now_ms - self._phase_since_ms) / 1000.0 >= self.cfg.phase_s:
                self.meas_phase = "tip_up"
                self._phase_since_ms = now_ms
        elif ph == "tip_up":
            span = (now_ms - self._phase_since_ms) / 1000.0
            frac = min(1.0, span / max(self.cfg.phase_s, 1e-9))
            self.tip_steps = self._contact_start_steps + int(round(100 * (1.0 - frac)))
            if span >= self.cfg.phase_s:
                self.tip_steps = self._tip_baseline_steps
                self._tip_clear_refresh()
                self._start_raise_back(now_ms)
        elif ph == "raise_back":
            own = (self._lift_goto_by == ARM_NAME and self._lift_goto_press == self._press)
            if own and self._lift_goto_status == "ARRIVED":
                self.meas_phase = "idle"
                if self._pending_result in ("not_reached", "cover"):
                    self.meas_result = self._pending_result
                    if self._pending_result == "cover":
                        self.meas_reason = "cover"
                else:
                    self.meas_result = "done"
                    self.meas_reason = None
                self._pending_result = None
                self._tip_clear_refresh()
            elif own and self._lift_goto_status in ("NOT_ARRIVED", "PREEMPTED"):
                self.meas_phase = "idle"
                self.meas_result = "fault"
                self.meas_reason = self._lift_goto_reason or "goto"
                self._pending_result = None
                self._press += 1
                self._outbox.append({"t": "hold", "press": self._press, "dir": "stop", "speed": 0})
                self._outbox.append({"t": "release", "press": self._press})

    def _start_raise_back(self, now_ms: float) -> None:
        self.meas_phase = "raise_back"
        self._phase_since_ms = now_ms
        self._saw_owner_arm = False   # 新しい press のたびに見た印を戻す（measure_machine.cpp 差し戻し）
        self._press += 1
        self._outbox.append({"t": "goto", "press": self._press,
                             "target_mm": int(self.start_height_mm),
                             "speed": LIFT_MEAS_RAISE_SPEED})

    # ------------------------------------------------------------------ 送る

    def due_lift_cmds(self, now_ms: float):
        """昇降部へ送る命令（この呼び出しで取り出す。送り続ける命令は 100 ms ごとに返る）。"""
        with self._lock:
            cmds = list(self._outbox)
            self._outbox.clear()
            if self.meas_phase == "lower":
                pass  # 初めの hold は受けたときに既に出す。出直しは下の周期で
            return cmds

    def out_value(self):
        """昇降部へ送る `out`（§6: 格納し止まっていれば false、PRECHECK 以降 true、起動直後 null）。"""
        with self._lock:
            if not self._have_lift:
                return None  # 起動直後（arm を送る前）は分からない
            if self.state == "IDLE" and self.stowed:
                return False
            return True

    def lift_resend(self, now_ms: float) -> dict | None:
        """送り続ける命令（lower の hold・raise_back の goto）の 100 ms ごとの出直し。"""
        with self._lock:
            if self.meas_phase == "lower":
                return {"t": "hold", "press": self._press, "dir": "down",
                        "speed": LIFT_MEAS_LOWER_SPEED}
            if self.meas_phase == "raise_back":
                return {"t": "goto", "press": self._press,
                        "target_mm": int(self.start_height_mm),
                        "speed": LIFT_MEAS_RAISE_SPEED}
            return None

    # ------------------------------------------------------------------ 送る状態

    def state_dict(self, now_ms: float) -> dict:
        """`/ws/pc` の状態（`encode_ui_state` と同じ欄・形）。"""
        with self._lock:
            angle = 90.0 if self.state == "HOLD" else 0.0
            tip_dir: str | None = None
            if self.meas_phase == "contact":
                tip_dir = "down"
            elif self.meas_phase == "tip_up":
                tip_dir = "up"
            return {
                "t": "state",
                "state": self.state,
                "angle_deg": angle,
                "angle_ok": True,
                "adc": 0,
                "stow_sw": True,
                "deploy_sw": True,
                "duty": 0.0,
                "reason": "",
                "seq": self.seq,
                "calibrated": True,
                "link": _tri_str(self._lift_link if self._have_lift else None),
                "out": _tri_str(self._lift_out if self._have_lift else None),
                "lift_height_mm": None if self._lift_height is None else int(self._lift_height),
                "precheck_failed": self.precheck_failed,
                "equip": dict(self.equip),
                "equip_full": True,
                "equip_rejected": False,
                "tip": {"dir": tip_dir, "steps": self.tip_steps, "contact": False,
                        "range_mm": None},
                "stowed": self.stowed,
                "deployed": self.deployed,
                "pc_link": self._pc_link(now_ms),
                "meas_ready": True,
                "meas_touch": True,
                "stow_confirm_wait": False,
                "stow_confirmed": self.stow_confirmed,
                "stow_confirm_rejected": self.stow_confirm_rejected,
                "meas": {
                    "phase": self.meas_phase,
                    "result": self.meas_result,
                    "reason": self.meas_reason,
                    "start_height_mm": self.start_height_mm,
                    "lowered_mm": self.lowered_mm,
                    "tip_steps": self.tip_steps,
                    "id": self.meas_id,
                    "tip_clear": self.tip_clear,
                    "touched": self.touched,
                },
            }

    def tick_seq(self) -> None:
        with self._lock:
            self.seq += 1


# ---------------------------------------------------------------------------
# サーバ（`/ws/pc`）と昇降部のクライアント
# ---------------------------------------------------------------------------

def _env(name: str, default: str) -> str:
    v = os.environ.get(name, "").strip()
    return v or default


def _env_float(name: str, default: float) -> float:
    try:
        return float(_env(name, str(default)))
    except ValueError:
        return float(default)


def _env_int(name: str, default: int) -> int:
    try:
        return int(float(_env(name, str(default))))
    except ValueError:
        return int(default)


def lift_link_thread(model: FakeArmModel, cfg: FakeArmConfig, send_queue, stop) -> None:
    """昇降部の `/ws/module` に `role: arm` で繋ぎ、`arm` を 100 ms ごとに送る。

    `send_queue` は tick（asyncio 側）から昇降部への命令を受け、`model.on_lift_state`
    で state を model に入れる。切れたら繋ぎ直す。
    """
    from fk_auto.ws_lift import _WsConnection

    while not stop.is_set():
        conn = None
        try:
            conn = _WsConnection(cfg.lift_host, cfg.lift_port, "/ws/module")
            conn.send_text(json.dumps(ARM_HELLO))
            while not stop.is_set():
                text = conn.poll_text()
                now = _now_ms()
                if text is not None:
                    try:
                        msg = json.loads(text)
                    except ValueError:
                        msg = None
                    if isinstance(msg, dict) and msg.get("t") == "state":
                        model.on_lift_state(msg, now)
                # 送り列
                try:
                    while True:
                        cmd = send_queue.get_nowait()
                        conn.send_text(json.dumps(cmd))
                except Exception:
                    pass
                # `arm` を 100 ms ごとに送る
                conn.send_text(json.dumps({"t": "arm", "out": model.out_value()}))
                time.sleep(0.05)
        except Exception:
            time.sleep(0.05)
        finally:
            if conn is not None:
                try:
                    conn.close()
                except Exception:
                    pass


class GazeboPoseProvider:
    """Gazebo の `/get_entity_state` から機体の真の位置を取る取り手（遅れて rclpy を読む）。

    描画サービス（`sim_render.poll_gazebo_once`）と同じサービス・実体名・応答の読み方
    (`pose_from_gazebo`) を使い、起動時に回し始める裏スレッドが周期で 1 回ずつ取る。
    measure の処理からは呼ばず、その裏スレッドが持つ最新値を読むだけにする
    （初回のサービス発見に約2秒かかっても状態の配信を止めないため）。
    専用の実行器を別スレッドで回し、呼び出し側は終わるまで待つだけにする。
    rclpy が無い・サービスが見えない・時間切れのときは `None`（かからない扱い）。
    """

    def __init__(self, entity: str = ROBOT_ENTITY, service: str = GAZEBO_STATE_SERVICE,
                 timeout_s: float = POSE_TIMEOUT_S):
        self._entity = str(entity)
        self._service = str(service)
        self._timeout_s = float(timeout_s)
        self._client = None
        self._try_init_done = False

    def _ensure(self):
        if self._try_init_done:
            return self._client
        self._try_init_done = True
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
            from gazebo_msgs.srv import GetEntityState
            if not rclpy.ok():
                rclpy.init()
            node = Node("fk_fake_arm_pose")
            self._client = node.create_client(GetEntityState, self._service)
            executor = SingleThreadedExecutor()
            executor.add_node(node)
            thread = threading.Thread(target=executor.spin, daemon=True)
            thread.start()
            self._node, self._executor, self._thread = node, executor, thread
        except Exception:
            self._client = None
        return self._client

    def get(self):
        client = self._ensure()
        if client is None:
            return None
        try:
            from gazebo_msgs.srv import GetEntityState
            from fk_sim.sim_render import pose_from_gazebo
            if not client.wait_for_service(timeout_sec=self._timeout_s):
                return None
            req = GetEntityState.Request()
            req.name = self._entity
            future = client.call_async(req)
            deadline = time.monotonic() + self._timeout_s
            while not future.done():
                if time.monotonic() >= deadline:
                    return None
                time.sleep(0.01)
            return pose_from_gazebo(future.result())
        except Exception:
            return None

    __call__ = get


def _pose_poll_loop(model: FakeArmModel, stop: threading.Event) -> None:
    """裏スレッドで取り手を周期に呼び、最新の位置を model に持っておく。

    取り手は毎回 `model.pose_provider` を見直すので、起動後に差し替えられても
    新しい取り手を使う。measure の処理はここでブロックしない。
    終了の合図は通常来ない（サーバと一緒に終わる）ため、スレッドは daemon にする。
    """
    while not stop.is_set():
        provider = model.pose_provider
        pose = None
        if provider is not None:
            try:
                pose = provider()
            except Exception:
                pose = None
        if pose is not None:
            try:
                model.set_latest_pose(pose)
            except Exception:
                pass
        stop.wait(POSE_POLL_S)


def attach_gazebo_pose_provider(model: FakeArmModel, cfg: FakeArmConfig,
                                provider_factory=None):
    """サーバの起動時に Gazebo の位置の取り手と裏スレッドを入れる（aiohttp なしで呼べる）。

    `pose_source` が `gazebo` で取り手がまだ無いときだけ入れる。既に入っていれば
    変えず、`none` のときも入れない。`provider_factory` は試験が差し替える
    （既定は `GazeboPoseProvider`）。入れた（または既にある）取り手を返す。
    裏スレッドは `POSE_POLL_S` ごとに取り手を呼び `model.set_latest_pose` で
    最新値を持っておくので、measure の処理はブロックしない。
    """
    if cfg.pose_source != "gazebo":
        return model.pose_provider
    if model.pose_provider is None:
        provider = (provider_factory or GazeboPoseProvider)()
        model.pose_provider = provider.get
    thread = getattr(model, "_pose_poll_thread", None)
    if thread is None or not thread.is_alive():
        stop = threading.Event()
        thread = threading.Thread(target=_pose_poll_loop, args=(model, stop),
                                  daemon=True, name="fake-arm-pose-poll")
        model._pose_poll_stop = stop
        model._pose_poll_thread = thread
        thread.start()
    return model.pose_provider


def run_server(model: FakeArmModel, cfg: FakeArmConfig) -> None:
    """`/ws/pc` のサーバを回す（aiohttp。無ければ異常終了する）。"""
    from aiohttp import web

    attach_gazebo_pose_provider(model, cfg)

    import asyncio
    import queue

    send_queue: "queue.Queue[dict]" = queue.Queue()
    stop = threading.Event()
    link = threading.Thread(target=lift_link_thread, args=(model, cfg, send_queue, stop),
                            daemon=True)
    link.start()

    clients: set = set()
    current = {"ws": None}

    def hello_ok(msg: dict) -> bool:
        return isinstance(msg, dict) and msg.get("t") == "hello"

    async def pc_handler(request: web.Request) -> web.WebSocketResponse:
        ws = web.WebSocketResponse()
        await ws.prepare(request)
        if current["ws"] is not None and not current["ws"].closed:
            # `/ws/pc` は 1 本だけ（2 本目は繋いだ時点で閉じる。§13.1）
            await ws.close()
            return ws
        current["ws"] = ws
        try:
            async for msg in ws:
                if msg.type != web.WSMsgType.TEXT:
                    continue
                try:
                    body = json.loads(msg.data)
                except ValueError:
                    continue
                if isinstance(body, dict):
                    model.on_pc(body, _now_ms())
        finally:
            if current["ws"] is ws:
                current["ws"] = None
        return ws

    async def broadcast(app: web.Application) -> None:
        while True:
            await asyncio.sleep(STATE_PERIOD_MS / 1000.0)
            model.tick_seq()
            ws = current["ws"]
            if ws is not None and not ws.closed:
                try:
                    await ws.send_str(json.dumps(model.state_dict(_now_ms())))
                except (ConnectionResetError, RuntimeError):
                    pass

    async def tick(app: web.Application) -> None:
        last: dict = {}
        while True:
            await asyncio.sleep(0.02)
            model.advance(_now_ms())
            for cmd in model.due_lift_cmds(_now_ms()):
                send_queue.put(cmd)
                last["at"] = _now_ms()
            resend = model.lift_resend(_now_ms())
            if resend is not None:
                at = last.get("at", 0.0)
                if _now_ms() - at >= LIFT_CMD_PERIOD_MS:
                    send_queue.put(resend)
                    last["at"] = _now_ms()

    async def on_startup(app: web.Application) -> None:
        app["broadcaster"] = asyncio.create_task(broadcast(app))
        app["ticker"] = asyncio.create_task(tick(app))

    async def on_cleanup(app: web.Application) -> None:
        app["broadcaster"].cancel()
        app["ticker"].cancel()
        stop.set()

    app = web.Application()
    app.router.add_get("/ws/pc", pc_handler)
    app.on_startup.append(on_startup)
    app.on_cleanup.append(on_cleanup)
    print(f"fake_arm: /ws/pc を {cfg.pc_port} で待ち、昇降部 {cfg.lift_host}:{cfg.lift_port} に繋ぎます",
          flush=True)
    # `web.run_app` はシグナル処理を入れるので、試験のスレッドでは回らない。
    # AppRunner で直接回す（main でも同じ始動。互換のためここに寄せる）。
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    runner = web.AppRunner(app)
    loop.run_until_complete(runner.setup())
    site = web.TCPSite(runner, "0.0.0.0", cfg.pc_port)
    loop.run_until_complete(site.start())
    loop.run_until_complete(asyncio.sleep(1e9))


def build_config(args=None) -> FakeArmConfig:
    p = argparse.ArgumentParser(description="アームの制御器の偽物（/ws/pc のサーバ）")
    p.add_argument("--pc-port", type=int, default=None, help="fake_arm_pc_port")
    p.add_argument("--lift-host", default=None, help="fake_arm_lift_host")
    p.add_argument("--lift-port", type=int, default=None, help="fake_arm_lift_port")
    p.add_argument("--move-s", type=float, default=None, help="fake_arm_move_s")
    p.add_argument("--phase-s", type=float, default=None, help="fake_arm_phase_s")
    p.add_argument("--lower-mm", type=float, default=None, help="fake_arm_lower_mm")
    p.add_argument("--cover-count", type=int, default=None, help="fake_arm_cover_count")
    p.add_argument("--tip-forward-m", type=float, default=None, help="fake_arm_tip_forward_m")
    p.add_argument("--tip-radius-m", type=float, default=None, help="fake_arm_tip_radius_m")
    p.add_argument("--pose-source", choices=("gazebo", "none"), default=None,
                   help="fake_arm_pose_source")
    p.add_argument("--scene-dir", default=None, help="fake_arm_scene_dir")
    ns, _ = p.parse_known_args(args)
    scene_dir = ns.scene_dir if ns.scene_dir is not None else _env("FAKE_ARM_SCENE_DIR", "")
    return FakeArmConfig(
        move_s=ns.move_s if ns.move_s is not None else _env_float("FAKE_ARM_MOVE_S", DEFAULT_MOVE_S),
        phase_s=ns.phase_s if ns.phase_s is not None else _env_float("FAKE_ARM_PHASE_S", DEFAULT_PHASE_S),
        lower_mm=ns.lower_mm if ns.lower_mm is not None else _env_float("FAKE_ARM_LOWER_MM", DEFAULT_LOWER_MM),
        cover_count=ns.cover_count if ns.cover_count is not None else _env_int("FAKE_ARM_COVER_COUNT", DEFAULT_COVER_COUNT),
        pc_port=ns.pc_port if ns.pc_port is not None else _env_int("FAKE_ARM_PC_PORT", DEFAULT_PC_PORT),
        lift_host=ns.lift_host if ns.lift_host is not None else _env("FAKE_ARM_LIFT_HOST", "127.0.0.1"),
        lift_port=ns.lift_port if ns.lift_port is not None else _env_int("FAKE_ARM_LIFT_PORT", 18080),
        tip_forward_m=ns.tip_forward_m if ns.tip_forward_m is not None else _env_float("FAKE_ARM_TIP_FORWARD_M", DEFAULT_TIP_FORWARD_M),
        tip_radius_m=ns.tip_radius_m if ns.tip_radius_m is not None else _env_float("FAKE_ARM_TIP_RADIUS_M", DEFAULT_TIP_RADIUS_M),
        pose_source=ns.pose_source if ns.pose_source is not None else _env("FAKE_ARM_POSE_SOURCE", "none"),
        scene_dir=scene_dir,
        covers=load_covers(scene_dir) if scene_dir else [],
    )


def main(args=None):
    cfg = build_config(args)
    run_server(FakeArmModel(cfg), cfg)


if __name__ == "__main__":
    main()
