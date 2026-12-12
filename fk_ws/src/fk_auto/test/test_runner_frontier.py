"""WP-AUTO-16 状態機械（§2.10）と偽の th の地図の外の振る舞い。
WP-AUTO-17: 幅 1.5 m の切れ目で中継を置かず見通しの候補で地図を広げる場面と、
今いる所のまわりの分からないマスで中継に入らない場面もここ。

場面: 2 m の盤 (3,0)。正面側の立ち位置 (1.611,0) は地図の中の空き、背面側の立ち位置
(4.389,0) は地図の分からない所（x>=4.05 のマスが -1）にある。
"""
import dataclasses

from fk_auto import core
from fk_auto.core import Grid, Params
from fk_auto.fakes import ThModel
from test_runner_world import WPanel, World


def unknown_beyond(w, x_from=4.05):
    """地図の x>=x_from のマスを分からないマスにする（背面側の通路はまだ写っていない）。"""
    g = w.th.model.grid
    data = list(g.data)
    for row in range(g.height):
        for col in range(g.width):
            cx = g.origin_x + (col + 0.5) * g.resolution
            if cx >= x_from:
                data[row * g.width + col] = -1
    w.th.model.grid = Grid(g.resolution, g.origin_x, g.origin_y, g.width, g.height, data,
                           g.origin_yaw)


def expand_beyond(w, x_from=4.05, when_x=3.0):
    """機体が x>when_x まで来たら、x>=x_from のマスが空きになる（列の切れ目を抜けた）。
    WP-AUTO-18 から中継は境から 0.95 m 以上離れて止まるので、境の手前で地図が広がる。"""
    def fn(model):
        if model.x <= when_x:
            return
        g = model.grid
        data = list(g.data)
        for row in range(g.height):
            for col in range(g.width):
                cx = g.origin_x + (col + 0.5) * g.resolution
                if cx >= x_from:
                    data[row * g.width + col] = 0
        model.grid = Grid(g.resolution, g.origin_x, g.origin_y, g.width, g.height, data,
                          g.origin_yaw)
    w.th.model.expand_fn = fn


def goals(w):
    return [c for c in w.th.sent if c.command == "meas.goal"]


def record_kinds(w):
    kinds = []
    orig = w.runner.step

    def step(now_ms):
        orig(now_ms)
        kinds.append(w.runner.get_state().goal_kind)
    w.runner.step = step
    return kinds


def test_back_stand_outside_map_reached_via_waypoint():
    w = World([WPanel(3.0, 0.0, d=2.0)])
    unknown_beyond(w)
    expand_beyond(w)
    kinds = record_kinds(w)
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert w.results_side() == [
        ("P001", "SKIPPED", "no_mechanism", "front"),
        ("P001", "SKIPPED", "no_mechanism", "back"),
    ]
    gs = goals(w)
    # 正面側の立ち位置（1.611）→ 中継（境から空きの側へ下がった所）→ 背面側の立ち位置
    assert gs[0].x < 2.0
    assert any(g.x != gs[0].x and g.x != gs[-1].x for g in gs)   # 中継の目的地が出ている
    assert gs[-1].x > 4.3
    assert "waypoint" in kinds and "stand" in kinds
    assert kinds.index("waypoint") < kinds.index("stand", kinds.index("waypoint"))
    # 中継に着いたときに ss へ依頼しない: 依頼は調査＋正面側＋背面側の 3 回だけ
    assert len(w.ss.requests) == 3
    assert w.runner.get_state().goal_kind == ""     # FINISH では空


def test_rejected_waypoint_is_tried_and_next_candidate_is_sent():
    w = World([WPanel(3.0, 0.0, d=2.0)])
    unknown_beyond(w)
    expand_beyond(w)
    model = w.th.model
    orig_reject = model._reject_by_state
    rejected = []
    bad = []

    def reject(cmd, args):
        # 最初の中継の候補への goal は、同じ候補が来るたびに corner_obstacle で断る
        # （「試した」にしなければ同じ候補を出し続ける）。中継は正面側・背面側の
        # 立ち位置のどちらでもないもの（WP-AUTO-18 から置き場はどちらでもない所）。
        is_waypoint = cmd == "meas.goal" and abs(args.get("x", 0) - 1.611) > 0.05 \
            and abs(args.get("x", 0) - 4.389) > 0.05
        if is_waypoint:
            if not bad:
                bad.append((args["x"], args["y"]))
            if (args["x"], args["y"]) == bad[0]:
                rejected.append(args["x"])
                return "corner_obstacle"
        return orig_reject(cmd, args)
    model._reject_by_state = reject
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert rejected, "中継の候補が断られなかった"
    assert w.results_side() == [
        ("P001", "SKIPPED", "no_mechanism", "front"),
        ("P001", "SKIPPED", "no_mechanism", "back"),
    ]
    # 断られた候補のあとに別の候補（または立ち位置）が出ている
    assert goals(w)[-1].x > 4.3


def test_blocked_waypoint_is_tried_and_next_candidate_is_sent():
    w = World([WPanel(3.0, 0.0, d=2.0)])
    unknown_beyond(w)
    expand_beyond(w)
    model = w.th.model
    orig_handle = model._handle
    done = []
    bad = []

    def handle(cid, cmd, args):
        # 最初の中継の候補への経路は塞ぎ続ける（「試した」にしなければ出し続ける）。
        # 中継は正面側・背面側の立ち位置のどちらでもないもの。
        is_waypoint = cmd == "meas.goal" and abs(args.get("x", 0) - 1.611) > 0.05 \
            and abs(args.get("x", 0) - 4.389) > 0.05
        if is_waypoint:
            if not bad:
                bad.append((args["x"], args["y"]))
            if (args["x"], args["y"]) == bad[0]:
                model.blocked = True
                done.append(args["x"])
        if cmd == "meas.abort":
            model.blocked = False
        return orig_handle(cid, cmd, args)
    model._handle = handle
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert done, "中継の候補が塞がれなかった"
    assert ("P001", "SKIPPED", "no_mechanism", "back") in w.results_side()


def test_explore_max_goals_cutoff_skips_back_with_no_path_keeps_front():
    p = Params(mechanism_bypass=True, explore_max_goals=1)
    w = World([WPanel(3.0, 0.0, d=2.0)], params=p)
    unknown_beyond(w)                     # 地図は広がらない
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert w.results_side() == [
        ("P001", "SKIPPED", "no_mechanism", "front"),
        ("P001", "SKIPPED", "no_path", "back"),
    ]
    # 中継の目的地（正面側・背面側の立ち位置のどちらでもないもの）を 1 回だけ出す
    wps = [g for g in goals(w) if abs(g.x - 1.611) > 0.05 and abs(g.x - 4.389) > 0.05]
    # WP-AUTO-36: 背面側の no_path は終わりに 1 回だけ試し直す。1 回の中継で打ち切るのは各回 1 回で、合計 2 回
    assert len(wps) == 2
    assert len(w.ss.requests) == 2        # 調査＋正面側だけ。背面側の RECHECK には行かない


def test_view_waypoint_through_1_5m_gap_expands_map_and_exits_to_back_stand():
    """WP-AUTO-17: 東の通路に機体、西の通路に背面側の立ち位置、間は幅 1.5 m の切れ目だけ。

    盤 (-3,0) 奥行き 2 m・正面は東（yaw=0）。正面側の立ち位置は東 (-1.111,0)、
    背面側の立ち位置は西 (-4.889,0)。その間を x=-4.15 の壁が仕切り、y=2.0..3.5 の
    幅 1.5 m の切れ目だけが通る。西は分からない。切れ目の中（両側から 0.75 m）は
    explore_clear_m=0.95 で境の候補にならない。見通しの候補（切れ目の正面の広い所）
    に着くと地図が広がり、西の立ち位置へ一度に抜ける。発進前の確認（0.689 m）を
    入れた偽の th が corner_obstacle で断る場面は一度も起きない。
    """
    import dataclasses as _dc
    p = Params(mechanism_bypass=True, stand_margin_m=0.5, explore_clear_m=0.95)
    # explore_view_* は既定（step 0.5 m・range 6 m・rays 72・min 40）
    w = World([WPanel(-3.0, 0.0, yaw=0.0, w=1.0, d=2.0)], params=p,
              th_kw=dict(departure_check_m=0.689))
    # 壁と西の分からない所を足す。地図の縁のマスは塞がったマスにする
    # （縁の空きマスが境の候補になり、切れ目より先に試されてしまうため）
    g = w.th.model.grid
    data = list(g.data)
    for row in range(g.height):
        for col in range(g.width):
            cx = g.origin_x + (col + 0.5) * g.resolution
            cy = g.origin_y + (row + 0.5) * g.resolution
            # 壁は背面側の立ち位置（-4.889,0）から th の着く所の確認（0.689 m）の外に置く
            # （WP-AUTO-19 で偽の th が goal_obstacle を出すようになり、壁が円に入ると止まる）
            if cx < -4.2:
                data[row * g.width + col] = -1
            if -4.2 <= cx < -4.1 and not (2.0 <= cy < 3.5):
                data[row * g.width + col] = 100
            if -4.2 <= cx < -4.1 and (2.0 <= cy < 3.5):
                data[row * g.width + col] = -1
    # 縁は光線の刻み（0.2 m）より厚くする。薄い縁は光線が飛び越えて範囲の外を数えてしまう。
    for row in range(3):
        for col in range(g.width):
            data[row * g.width + col] = 100
            data[(g.height - 1 - row) * g.width + col] = 100
    for row in range(g.height):
        for col in range(3):
            data[row * g.width + col] = 100
            data[row * g.width + g.width - 1 - col] = 100
    w.th.model.grid = Grid(g.resolution, g.origin_x, g.origin_y, g.width, g.height, data,
                           g.origin_yaw)
    rejected = []
    model = w.th.model
    orig_reject = model._reject_by_state

    def reject(cmd, args):
        r = orig_reject(cmd, args)
        if r == "corner_obstacle":
            rejected.append(cmd)
        return r
    model._reject_by_state = reject

    def expand(model):
        # 見通しの候補（切れ目の正面 x<-3.0・y>2.0）に着たら西の地図が広がる
        if not (model.x < -3.0 and model.y > 2.0):
            return
        gg = model.grid
        dd = list(gg.data)
        for row in range(gg.height):
            for col in range(gg.width):
                cx = gg.origin_x + (col + 0.5) * gg.resolution
                if cx < -4.2:
                    dd[row * gg.width + col] = 0
        model.grid = Grid(gg.resolution, gg.origin_x, gg.origin_y, gg.width, gg.height, dd,
                          gg.origin_yaw)
    model.expand_fn = expand
    kinds = record_kinds(w)
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert w.results_side() == [
        ("P001", "SKIPPED", "no_mechanism", "front"),
        ("P001", "SKIPPED", "no_mechanism", "back"),
    ]
    gs = goals(w)
    # 中継は切れ目の中（x -4.2..-4.1・y 2.0..3.5 の中）に置かれていない
    for gg in gs:
        assert not (-4.3 < gg.x < -4.0 and 2.0 < gg.y < 3.5), (gg.x, gg.y)
    # 見通しの候補（切れ目の正面の広い所: x > -4.0・y 2.0..3.5 付近）に着いている
    assert any(gg.x > -4.0 and 2.0 < gg.y < 3.5 for gg in gs), [(gg.x, gg.y) for gg in gs]
    # そのあと西の立ち位置へ一度に抜けている
    assert gs[-1].x < -4.8
    assert "waypoint" in kinds and "stand" in kinds
    # 発進前の確認で断られた場面は一度もない
    assert rejected == [], rejected


def test_stand_on_unknown_patch_near_free_cells_does_not_enter_explore():
    """今いる所のまわりの分からないマスに立ち位置が掛かる場面で、中継に入らず立ち位置を出す。

    正面側の立ち位置 (1.611,0) のマスだけ分からないマスにし、まわりは空きのままにする。
    explore_known_m 以内に空きがあるので中継に入らない。
    """
    w = World([WPanel(3.0, 0.0, d=2.0)])
    g = w.th.model.grid
    data = list(g.data)
    # 立ち位置 (1.611,0) が入るマスだけ -1 にする
    col = int((1.611 - g.origin_x) / g.resolution)
    row = int((0.0 - g.origin_y) / g.resolution)
    data[row * g.width + col] = -1
    w.th.model.grid = Grid(g.resolution, g.origin_x, g.origin_y, g.width, g.height, data,
                           g.origin_yaw)
    kinds = record_kinds(w)
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert "waypoint" not in kinds
    gs = goals(w)
    assert gs and abs(gs[0].x - 1.611) < 0.05 and abs(gs[0].y) < 0.05
    # 偽の th は分からないマスの目的地へ経路を引かない（WP-AUTO-16 の決まり）ので、
    # この訪問は no_path で飛ばされるが、中継に入らず立ち位置を出したことは縛れている


def test_inside_free_stand_never_enters_explore():
    # 地図が全部分かっている場面: 今までどおり中継に入らない
    w = World([WPanel(3.0, 0.0, d=2.0)])
    kinds = record_kinds(w)
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert "waypoint" not in kinds
    assert len(w.ss.requests) == 3


def test_stop_and_go_progress_resets_reroute_count_and_reaches_panel():
    """「止まっては進む」（WP-AUTO-18 §2.10）。BLOCKED を 5 回繰り返す（reroute_max 3 より多い）
    が、そのあいだに毎回 progress_min_m 以上進んでいるため、no_path にならずに着く。"""
    w = World([WPanel(3.0, 0.0)],
              th_kw=dict(nav_time_ms=3000, stop_and_go_ms=6000, stop_and_go_count=5))
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert w.results() == [("P001", "SKIPPED", "no_mechanism")]
    # BLOCKED が blocked_wait_s（5 s）を超えるたびに meas.reroute が出る（止まる時間 6 s のため）。
    # reroute_max（3）を超える回数（4 回）reroute が出るが、進んでいるので積み上がらず打ち切られない。
    assert w.th_cmds().count("meas.reroute") > Params().reroute_max
    assert ("P001", "SKIPPED", "no_path") not in w.results()


def test_stop_and_go_without_enough_progress_still_no_path():
    """止まっては進むが、進み具合が progress_min_m 未満なら今までどおり reroute_max で
    no_path にする。進み具合の線が効いていることを縛る（progress_min_m を大きくした場面）。"""
    p = Params(mechanism_bypass=True, progress_min_m=10.0)
    w = World([WPanel(3.0, 0.0)], params=p,
              th_kw=dict(nav_time_ms=3000, stop_and_go_ms=6000, stop_and_go_count=5))
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert ("P001", "SKIPPED", "no_path") in w.results()
    # WP-AUTO-36: 試し直しでもう 1 回同じ数え方をするので合計 2 × reroute_max
    assert w.th_cmds().count("meas.reroute") == 2 * p.reroute_max


def test_stop_and_go_small_steps_cumulative_progress_reaches_goal():
    """「止まっては進む」は累計で数える（WP-AUTO-23 §2.10）。1 回の進みが 2 cm（progress_min_m
    未満）でも、目的地を出した所から数回分累計が progress_min_m に達するたびに
    再計算の回数が 0 に戻るので、0.6 m 先の目的地への 20 回以上の BLOCKED のあいだ no_path にならない。
    旧形（BLOCKED の間ごとに見ると 2 cm を「進んでいない」と数える）ではこの場面は
    reroute_max で no_path になる。"""
    import math
    p = Params(mechanism_bypass=True, progress_min_m=0.055, look_max=0)
    w = World([WPanel(1.30, 0.0)], params=p,
              th_kw=dict(nav_time_ms=60000, stop_and_go_ms=6000, stop_and_go_count=30))
    entries = []
    orig_status = w.th.model.status

    def status():
        s = orig_status()
        if s.state == "BLOCKED" and (not entries or entries[-1] != "BLOCKED"):
            entries.append("BLOCKED")
        elif s.state != "BLOCKED":
            entries.append(s.state)
        return s
    w.th.model.status = status
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    gs = goals(w)
    assert gs and abs(math.hypot(gs[0].x, gs[0].y) - 0.6) < 0.06, gs[0]  # 目的地は 0.6 m 先
    assert w.results() == [("P001", "SKIPPED", "no_mechanism")]   # 着いた（no_path でない）
    assert entries.count("BLOCKED") >= 20, entries.count("BLOCKED")  # 2 cm ずつ 20 回以上
    assert w.th_cmds().count("meas.reroute") > p.reroute_max


def test_stalled_blocked_without_any_progress_still_no_path():
    """進まないまま BLOCKED を繰り返す場面は今までどおり reroute_max で no_path（WP-AUTO-23）。"""
    w = World([WPanel(3.0, 0.0)])
    w.to_select()
    w.start()
    w.until(lambda: w.th.model.state == "NAV")
    w.th.model.set_blocked(True)
    w.until_phase("FINISH")
    assert ("P001", "SKIPPED", "no_path") in w.results()
    # WP-AUTO-36: 試し直しでもう 1 回同じ数え方をするので合計 2 × reroute_max
    assert w.th_cmds().count("meas.reroute") == 2 * Params().reroute_max


def test_waypoint_beyond_frontier_unseen_obstacle_no_departure_rejection():
    """境の先に「着いてから見える物」がある場面で、中継に着いたあと th が発進を
    corner_obstacle で断る場面が一度も起きず、次の目的地へ進む（WP-AUTO-18）。

    地図: x>=4.05 が分からない。機体が x>3.0 まで来たら東が空きになるが、
    (4.45, -1.7) 付近に塞がったパッチが現れる（境の先の物）。
    中継は境から空きの側へ下がった所に止まるので、発進前の確認（0.689 m）の
    範囲にそのパッチが入らない。"""
    p = Params(mechanism_bypass=True, stand_margin_m=0.5, explore_clear_m=0.95)
    w = World([WPanel(3.0, 0.0, d=2.0)], params=p,
              th_kw=dict(departure_check_m=0.689))
    unknown_beyond(w)
    rejected = []
    model = w.th.model
    orig_reject = model._reject_by_state

    def reject(cmd, args):
        r = orig_reject(cmd, args)
        if r == "corner_obstacle":
            rejected.append(cmd)
        return r
    model._reject_by_state = reject

    def expand(model):
        if model.x <= 3.0:
            return
        g = model.grid
        data = list(g.data)
        for row in range(g.height):
            for col in range(g.width):
                cx = g.origin_x + (col + 0.5) * g.resolution
                cy = g.origin_y + (row + 0.5) * g.resolution
                if cx >= 4.05:
                    data[row * g.width + col] = 0
                # 着いてから見える物（境の先のパッチ。発進前の確認と着く所の確認の
                # 距離に入ってはいけない。WP-AUTO-19 で偽の th が goal_obstacle を出す）
                if 4.3 <= cx < 4.6 and -2.0 <= cy < -1.4:
                    data[row * g.width + col] = 100
        model.grid = Grid(g.resolution, g.origin_x, g.origin_y, g.width, g.height, data,
                          g.origin_yaw)
    model.expand_fn = expand
    kinds = record_kinds(w)
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert w.results_side() == [
        ("P001", "SKIPPED", "no_mechanism", "front"),
        ("P001", "SKIPPED", "no_mechanism", "back"),
    ]
    gs = goals(w)
    assert "waypoint" in kinds and "stand" in kinds
    assert kinds.index("waypoint") < kinds.index("stand", kinds.index("waypoint"))
    # 中継が境の上ではなく離れた所に出ている（正面側の立ち位置と背面側の立ち位置の間）
    wps = [g for g in gs if not (abs(g.x - gs[0].x) < 1e-9 or g.x == gs[-1].x)]
    assert any(2.5 < g.x < 3.6 for g in wps), [(g.x, g.y) for g in gs]
    assert gs[-1].x > 4.5
    # 発進前の確認で断られた場面は一度もない
    assert rejected == [], rejected


def test_reentry_discards_tried_candidates():
    w = World([WPanel(3.0, 0.0, d=2.0)])
    unknown_beyond(w)                     # 最初の走行では地図は広がらない
    def wps():
        return [g for g in goals(w) if abs(g.x - 1.611) > 0.05 and abs(g.x - 4.389) > 0.05]
    w.to_select()
    w.start()
    w.until(lambda: wps())   # 中継の候補を出した
    first_waypoint = wps()[0]
    n_first = len(wps())
    w.th.model.lose_localization()
    w.until_phase("REENTRY")
    # 入り直す（入り直しで試した候補も捨てる）
    w.th.model.human_exit()
    expand_beyond(w)                      # 2 回目の走行では地図が広がる
    w.begin()
    w.until_phase("SELECT")
    w.start()
    w.until_phase("FINISH")
    # 捨てられた候補がもう一度出て、背面側に着く
    def wps2():
        return [g for g in goals(w) if abs(g.x - 1.611) > 0.05 and abs(g.x - 4.389) > 0.05]
    second = wps2()
    assert len(second) > n_first, "2 回目の走行で中継が出なかった"
    nxt = second[n_first]   # 2 回目の走行で最初に出た中継（goals は蓄積する）
    assert abs(nxt.x - first_waypoint.x) < 1e-9
    assert abs(nxt.y - first_waypoint.y) < 1e-9
    assert any(r[3] == "back" and r[1] == "SKIPPED" and r[2] == "no_mechanism"
               for r in w.results_side())


# --- 偽の th: 地図の外か分からないマスの目的地には経路が引けない ---

class Th:
    def __init__(self, **kw):
        self.m = ThModel(**kw)
        self.now = 0.0
        self.replies, self.results = [], []
        self.n = 0
        self.tick()

    def tick(self, ms=100):
        self.now += ms
        self.m.on_heartbeat("1", self.now)
        self.m.advance(self.now)
        self.replies += self.m.drain_replies()
        self.results += self.m.drain_results()

    def send(self, cmd, cid=None, **args):
        self.n += 1
        cid = f"c{self.n}" if cid is None else cid
        self.m.submit(cid, cmd, self.now, **args)
        self.tick()
        return cid


def entered(**kw):
    t = Th(**kw)
    assert t.m.human_enter_auto()
    t.tick()
    return t


def test_fake_th_cannot_plan_to_unknown_or_outside_cell_but_reroute_does_not_solve():
    # 地図: x>=2 のマスが分からない（-1）。目的地 (3,0) は分からない所
    data = [0] * (20 * 20)
    for row in range(20):
        for col in range(20):
            if col >= 12:
                data[row * 20 + col] = -1
    t = entered(grid=Grid(1.0, -10.0, -10.0, 20, 20, data))
    cid = t.send("meas.goal", map_instance_id=t.m.map_instance_id, x=3.0, y=0.0, yaw=0.0)
    for _ in range(30):
        t.tick()
    assert t.m.state == "BLOCKED"
    assert not any(r.command_id == cid and r.result == "ARRIVED" for r in t.results)
    # reroute でも解けない
    t.send("meas.reroute")
    for _ in range(30):
        t.tick()
    assert t.m.state == "BLOCKED"
    assert not any(r.command_id == cid and r.result == "ARRIVED" for r in t.results)
    # 地図の外の目的地も同じ
    t2 = entered()
    t2.send("meas.goal", map_instance_id=t2.m.map_instance_id, x=100.0, y=0.0, yaw=0.0)
    for _ in range(30):
        t2.tick()
    assert t2.m.state == "BLOCKED"


def test_fake_th_serves_known_goal_and_expand_fn_widens_map():
    data = [0] * (20 * 20)
    for row in range(20):
        for col in range(20):
            if col >= 12:
                data[row * 20 + col] = -1
    t = entered(grid=Grid(1.0, -10.0, -10.0, 20, 20, data))

    def expand(model):
        if model.x >= 1.0:
            g = model.grid
            model.grid = Grid(g.resolution, g.origin_x, g.origin_y, g.width, g.height,
                              [0] * (g.width * g.height), g.origin_yaw)
    t.m.expand_fn = expand
    cid = t.send("meas.goal", map_instance_id=t.m.map_instance_id, x=1.0, y=0.0, yaw=0.0)
    for _ in range(30):
        t.tick()
    assert any(r.command_id == cid and r.result == "ARRIVED" for r in t.results)
    # 広がったあとは分からない所への目的地も引ける
    cid2 = t.send("meas.goal", map_instance_id=t.m.map_instance_id, x=3.0, y=0.0, yaw=0.0)
    for _ in range(30):
        t.tick()
    assert any(r.command_id == cid2 and r.result == "ARRIVED" for r in t.results)
