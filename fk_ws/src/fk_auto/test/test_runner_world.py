"""Runner の試験の道具（偽の口を組んで、盤のある世界を作る）。試験そのものは test_runner_*.py。

世界の盤は地図の座標。盤の正面の向き yaw は盤から外向き（既定は π: 機体の側 −x に向く）。
ss の偽物は、依頼の時点の th の位置から見た機体基準の矩形と吊り金具を返す
（方位角の範囲・距離で絞る。自律測定は金具の側だけを使う）。地図には盤の矩形だけ塞がっている。
"""
import math
from dataclasses import dataclass
from typing import List, Optional

from fk_auto import core
from fk_auto.core import Grid, Params, SsLug, SsRect
from fk_auto.fakes import FakeArm, FakeLift, FakeSs, FakeTh, Sim, SsResponse, ThModel, facing_ss_rect
from fk_auto.ports import NoMechanism
from fk_auto.runner import Runner

TWO_PI = 2 * math.pi


@dataclass
class WPanel:
    x: float
    y: float
    yaw: float = math.pi
    w: float = 1.0
    d: float = 0.6
    pos_std: float = 0.02
    yaw_std: float = 1.0
    unmeasured: bool = False   # 奥行きを測れていない盤（正面側では 0.86 m を返す。背面側から見れば測れる）


def body_rect(wp: WPanel, pose, **over) -> SsRect:
    """世界の盤を機体基準の矩形にする。ss は機体に向いていた辺を基準に返すので、
    背面側から見れば背面が基準の辺（向きが反対）になる奧行きが測れていない盤は、
    正面側では 0.86 m を返す（fakes.facing_ss_rect の置き方）。"""
    fx, fy = math.cos(wp.yaw), math.sin(wp.yaw)
    front_side = (pose.x - wp.x) * fx + (pose.y - wp.y) * fy > 0
    kw_over = dict(over)
    if "depth_m" in kw_over:   # 明示の上書き（既存の試験用）: 中心は世界のまま
        d = kw_over.pop("depth_m")
        meas = kw_over.pop("depth_measured", True)
        return facing_ss_rect(wp.x, wp.y, wp.yaw, wp.w, d, pose,
                              depth_measured=meas, pos_std_m=wp.pos_std,
                              yaw_std_deg=wp.yaw_std, **kw_over)
    kw_over.pop("depth_measured", None)
    if wp.unmeasured and front_side:
        return facing_ss_rect(wp.x, wp.y, wp.yaw, wp.w, wp.d, pose, assumed_depth_m=0.86,
                              depth_measured=False, pos_std_m=wp.pos_std,
                              yaw_std_deg=wp.yaw_std, **kw_over)
    return facing_ss_rect(wp.x, wp.y, wp.yaw, wp.w, wp.d, pose,
                          pos_std_m=wp.pos_std, yaw_std_deg=wp.yaw_std, **kw_over)


def visible(wp: WPanel, pose, frm: float, span: float, max_d: float) -> bool:
    rect = body_rect(wp, pose)
    if math.hypot(rect.x_m, rect.y_m) > (max_d or 5.0):
        return False
    rel = (math.atan2(rect.y_m, rect.x_m) - frm) % TWO_PI
    return span >= TWO_PI - 1e-9 or rel <= span


class World:
    """th・昇降機・ss・測定機構なしの口と Runner を組み、盤のある世界で回す。"""

    def __init__(self, panels: List[WPanel], mechanism: Optional[bool] = False,
                 lift_height_mm: float = 0.0, arm=None, params: Optional[Params] = None,
                 th_kw=None, lift_kw=None, ss_kw=None, command_id_prefix=None,
                 estimate_proxy=None, diag=None):
        self.panels = panels
        # mechanism=False（測定機構なし）はバイパスで入り、True はバイパスでない（§2.3）
        # panel_depth_min_m は浅い盤（既定 0.6 m）の金具の線の距離（0.4 m）を通すよう緩める
        import dataclasses as _dc
        # WP-AUTO-44 の既定 Mahalanobis 閾値は個別の合成試験で縛る。
        # Runner の既存フロー試験では浅い架空盤の前後金具を誤って同一化しないよう、
        # 関連付けを意図的に厳しくし、他の状態遷移を独立に検証する。
        self.p = params or Params(mechanism_bypass=not bool(mechanism), lug_merge_chi2=1.0)
        if self.p.panel_depth_min_m > 0.3:
            self.p = _dc.replace(self.p, panel_depth_min_m=0.3)
        # 既存の盤の場面は立ち位置が盤の面から 0.389 m（Params 既定の stand_margin_m=0）で、
        # 本物の th の発進前の確認（0.689 m）の内側に止まる。発進の拒否が目的な場面は
        # th_kw=dict(departure_check_m=0.689) と stand_margin_m=0.5 の Params を渡す
        # （WP-AUTO-17 の場面）。既定では確認を切って既存の場面の振る舞いを保つ。
        _th_kw = dict(th_kw or {})
        _th_kw.setdefault("departure_check_m", 0)
        self.th = FakeTh(ThModel(**_th_kw))
        lift_kw = dict(lift_kw or {})
        lift_kw.setdefault("mechanism_attached", mechanism)
        self.lift = FakeLift(height_mm=lift_height_mm, **lift_kw)
        self.ss = FakeSs(responder=self.respond, **(ss_kw or {}))
        self.arm = arm if arm is not None else NoMechanism(self.p)
        self.runner = Runner(self.th, self.lift, self.ss, self.arm, self.p,
                             command_id_prefix=command_id_prefix,
                             estimate_proxy=estimate_proxy, diag=diag)
        self.sim = Sim(self.runner, self.th, self.lift, self.ss,
                       self.arm if hasattr(self.arm, "advance") else None)
        self.hide: set = set()           # 見えなくする盤の番号（見つからない筋書き用）
        self.recheck_shift: List[float] = []   # 盤前の認識し直しで盤の x をずらす量（依頼ごとに 1 つ使う）
        # 地図は盤の矩形だけ塞がっている（金具の道の推定が内側を空きでないと確かめるため）
        self.th.model.grid = self._make_grid()

    def _make_grid(self) -> Grid:
        # ThModel の既定の地図と同じ寸法（-10..10・0.1）。盤の矩形だけ塞ぐ。
        # 同じ金具の線（中心と奥行きが同じ盤が並ぶ）に複数の盤があるときは、
        # 線の外向きの確かめが盤の間を空きと誤認しないよう、その盤の列を
        # 1 つの矩形として塞ぐ（列でない盤はそれぞれの矩形のまま）。
        w = h = 200
        res = 0.1
        ox, oy = -10.0, -10.0
        data = [0] * (w * h)
        rects = []
        for wp in self.panels:
            fx, fy = math.cos(wp.yaw), math.sin(wp.yaw)
            rx, ry = -fy, fx
            corners = []
            for sa in (1, -1):
                for sd in (1, -1):
                    corners.append((wp.x + sa * wp.w / 2.0 * rx - sd * wp.d / 2.0 * fx,
                                    wp.y + sa * wp.w / 2.0 * ry - sd * wp.d / 2.0 * fy))
            # 幅の向きに 0.3 m 広げる（盤の辺の向きの金具の線が、辺に沿った線に
            # 取り違えられないよう。立ち位置の塞がり判定には影響しない）
            rects.append((min(c[0] for c in corners), min(c[1] for c in corners) - 0.3,
                          max(c[0] for c in corners), max(c[1] for c in corners) + 0.3))
        groups = {}
        for wp, r in zip(self.panels, rects):
            groups.setdefault((round(wp.x, 3), round(wp.d, 3)), []).append(r)
        rects = []
        for rs in groups.values():
            rects.append((min(r[0] for r in rs), min(r[1] for r in rs),
                          max(r[2] for r in rs), max(r[3] for r in rs)))
        for row in range(h):
            for col in range(w):
                cx, cy = ox + (col + 0.5) * res, oy + (row + 0.5) * res
                if any(x0 <= cx <= x1 and y0 <= cy <= y1 for (x0, y0, x1, y1) in rects):
                    data[row * w + col] = 100
        return Grid(res, ox, oy, w, h, data)

    # --- ss の中身 ---
    def pose(self):
        m = self.th.model
        return core.Pose(m.x, m.y, m.yaw)

    def respond(self, req):
        pose = self.pose()
        shift = 0.0
        if req.azimuth_span_rad < TWO_PI - 1e-6 and self.recheck_shift:   # 盤前の認識し直し
            shift = self.recheck_shift.pop(0)
        rects = tuple(body_rect(WPanel(wp.x + shift, wp.y, wp.yaw, wp.w, wp.d, wp.pos_std,
                                       wp.yaw_std, wp.unmeasured), pose)
                      for i, wp in enumerate(self.panels)
                      if i not in self.hide and visible(wp, pose, req.azimuth_from_rad,
                                                        req.azimuth_span_rad, req.max_distance_m))
        lugs = []
        for i, wp in enumerate(self.panels):
            if i in self.hide:
                continue
            lugs.extend(self._lugs_of(WPanel(wp.x + shift, wp.y, wp.yaw, wp.w, wp.d,
                                             wp.pos_std, wp.yaw_std, wp.unmeasured),
                                      pose, req))
        return SsResponse("completed" if (rects or lugs) else "no_lugs", rects,
                          (req.azimuth_from_rad,), (req.azimuth_span_rad,), lugs=tuple(lugs))

    def _lugs_of(self, wp: WPanel, pose, req):
        """盤の四隅の金具（横 0.025 m・奥行き方向 0.135 m 内側）から、依頼の範囲・距離に入るものを機体基準で返す。"""
        fx, fy = math.cos(wp.yaw), math.sin(wp.yaw)
        rx, ry = -fy, fx
        half_along = max(0.0, wp.w / 2.0 - 0.025)
        half_depth = max(0.0, wp.d / 2.0 - 0.135)
        out = []
        for sa, sd in ((1, 1), (-1, 1), (1, -1), (-1, -1)):
            wx = wp.x + sa * half_along * rx - sd * half_depth * fx
            wy = wp.y + sa * half_along * ry - sd * half_depth * fy
            dx, dy = wx - pose.x, wy - pose.y
            if math.hypot(dx, dy) > (req.max_distance_m or 10.0):
                continue
            c, s = math.cos(pose.yaw), math.sin(pose.yaw)
            bx, by = c * dx + s * dy, -s * dx + c * dy
            rel = (math.atan2(by, bx) - req.azimuth_from_rad) % TWO_PI
            if req.azimuth_span_rad < TWO_PI - 1e-6 and rel > req.azimuth_span_rad:
                continue
            out.append(SsLug(bx, by, 2.39, 0.9))
        return out

    # --- 進める ---
    def tick(self, n=1):
        self.sim.tick(n)

    def until(self, pred, max_ms=600_000):
        ok = self.sim.run_until(pred, max_ms)
        assert ok, f"時間内に満たされなかった: phase={self.phase} {self.runner.get_state()}"

    def until_phase(self, phase, max_ms=600_000):
        self.until(lambda: self.phase == phase, max_ms)

    @property
    def phase(self):
        return self.runner.phase

    @property
    def now(self):
        return self.sim.now

    def cmd(self, name, **kw):
        return self.runner.command(name, **kw)

    # --- 筋書きの入口 ---
    def begin(self):
        self.tick(2)                     # 生存確認が届き、状態が読める
        assert self.th.model.human_enter_auto()
        self.tick(2)
        r = self.cmd("auto.begin")
        assert r.accepted, r
        return r

    def to_select(self):
        self.begin()
        self.until_phase("SELECT")

    def ids(self) -> List[str]:
        return [p.panel_id for p in self.runner.get_layout().panels]

    def start(self, ids=None):
        r = self.cmd("auto.start", panel_ids=ids if ids is not None else self.ids())
        assert r.accepted, r
        return r

    def results(self):
        return [(r.panel_id, r.result, r.reason) for r in self.runner.get_results()]

    def results_side(self):
        return [(r.panel_id, r.result, r.reason, r.side) for r in self.runner.get_results()]

    def th_cmds(self):
        return self.th.commands()
