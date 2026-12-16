"""WP-AUTO-29 調べ物の記録（DetailedDesign-auto.md §2.9）。

場面はすべて試験の中で合成した架空の値。auto_runner の diag_dir の配線そのもの（ROS）は
コンテナ側で確かめる。ここでは Runner が口に渡す記録の中身と、書く口（DiagWriter）を縛る。
"""
import json
import os

from fk_auto import core, diag
from fk_auto.core import Params
from fk_auto.fakes import FakeEstimateProxy, NeverEstimateProxy, scene_lug_responder
from fk_auto.ports import SsResult
from test_lug_runner import PANEL, make_grid
from test_runner_recheck_async import RaisingEstimateProxy
from test_runner_world import World

P = Params(mechanism_bypass=True)


class Sink:
    def __init__(self):
        self.recs = []

    def __call__(self, kind, data):
        # 書く口と同じ形（JSON を通す）で持つ
        self.recs.append(dict(json.loads(json.dumps(data)), kind=kind))

    def of(self, kind):
        return [r for r in self.recs if r["kind"] == kind]


def world(sink, hide_back=True, proxy=None, params=P, scene=None):
    w = World([], params=params, estimate_proxy=proxy, diag=sink)
    w.th.model.grid = make_grid()
    w.ss.responder = scene or scene_lug_responder(w.pose, PANEL, hide_back=hide_back)
    return w


# --- 書く口 ---

def test_make_diag_empty_dir_is_none():
    assert diag.make_diag("") is None


def test_writer_writes_one_json_per_line_with_time(tmp_path):
    wr = diag.make_diag(str(tmp_path / "d"))
    wr("skip", {"a": 1})
    wr("map", {"b": [1, 2]})
    wr.close()
    assert os.path.basename(wr.path).startswith("diag_") and wr.path.endswith(".jsonl")
    lines = open(wr.path, encoding="utf-8").read().splitlines()
    recs = [json.loads(x) for x in lines]
    assert [r["kind"] for r in recs] == ["skip", "map"]
    assert all("t" in r for r in recs) and recs[0]["a"] == 1


# --- 3 種が書かれる／口が無ければ何も書かない ---

def test_no_diag_writes_nothing_and_flow_unchanged(tmp_path):
    w = World([], params=P)           # diag を渡さない
    w.th.model.grid = make_grid()
    w.ss.responder = scene_lug_responder(w.pose, PANEL, hide_back=True)
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert w.runner._diag_fn is None
    assert list(tmp_path.iterdir()) == []


def test_three_kinds_are_written():
    s = Sink()
    w = world(s)
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    kinds = {r["kind"] for r in s.recs}
    assert {"ss_result", "estimate"} <= kinds
    # ss_result: 依頼したときの機体の位置と、返った金具
    ss = s.of("ss_result")
    assert {r["job"] for r in ss} == {"survey", "recheck"}
    for r in ss:
        assert set(r["req_pose"]) == {"x", "y", "yaw"} and "now_ms" in r
        assert r["lugs"] and set(r["lugs"][0]) == {"x_m", "y_m", "height_m", "conf",
                                                      "ring_yaw_rad", "ring_yaw_std_deg"}
    est = s.of("estimate")
    assert {r["phase"] for r in est} == {"SURVEY", "RECHECK"}
    assert est[0]["ledger"] and est[0]["panels"]
    assert {"x", "y", "front_yaw", "front_length_m", "front_half_m", "depth_measured",
            "panel_id"} <= set(est[0]["panels"][0])
    assert {"x", "y", "count", "weight_sum", "ring_yaw_rad", "ring_yaw_std_deg",
            "info_xx", "info_xy", "info_yy", "info_bx", "info_by"} <= set(est[0]["ledger"][0])
    # 作り直し（RECHECK）の台帳は SURVEY より見えた回数が増えるか金具が増える
    assert len(est[-1]["ledger"]) >= len(est[0]["ledger"])


def test_skip_record_has_panel_side_reason():
    s = Sink()
    w = world(s, proxy=NeverEstimateProxy(), params=core.Params(
        mechanism_bypass=True, estimate_timeout_s=1.0))
    w.to_select()
    w.start(["P001"])
    w.until(lambda: w.results_side()[:1] == [("P001", "SKIPPED", "top_not_found", "front")])
    sk = s.of("skip")
    assert len(sk) == 1
    assert sk[0]["panel_id"] == "P001" and sk[0]["side"] == "front"
    assert sk[0]["reason"] == "top_not_found"


def test_map_is_written_only_when_diag_map():
    s = Sink()
    w = world(s)
    w.to_select()
    assert s.of("map") == []
    s2 = Sink()
    w2 = world(s2, params=Params(mechanism_bypass=True, diag_map=True))
    w2.to_select()
    m = s2.of("map")
    assert len(m) == 1
    assert m[0]["width"] * m[0]["height"] == len(m[0]["data"])
    assert {"resolution", "origin_x", "origin_y", "origin_yaw"} <= set(m[0])


# --- top_not_found の細目 4 つ ---

def _detail(s):
    sk = [r for r in s.of("skip") if r["reason"] == "top_not_found"]
    assert len(sk) == 1, sk
    return sk[0]


def test_detail_estimate_timeout():
    s = Sink()
    w = world(s, proxy=NeverEstimateProxy(),
              params=Params(mechanism_bypass=True, estimate_timeout_s=1.0))
    w.to_select()
    w.start(["P001"])
    w.until(lambda: w.results_side()[:1] == [("P001", "SKIPPED", "top_not_found", "front")])
    d = _detail(s)
    assert d["detail"] == "estimate_timeout"
    est = [r for r in s.of("estimate") if r["phase"] == "RECHECK"]
    assert est and est[0]["error"] == "timeout" and est[0]["ledger"]


def test_detail_estimate_exception_has_message():
    s = Sink()
    proxy = RaisingEstimateProxy()
    w = world(s, proxy=proxy)
    w.to_select()
    w.start(["P001"])
    w.until(lambda: w.phase == "RECHECK" and proxy.submitted)

    def boom():
        raise RuntimeError("estimate failed 123")
    for h in list(proxy._jobs):
        proxy._jobs[h][0] = boom
    w.until(lambda: w.results_side()[:1] == [("P001", "SKIPPED", "top_not_found", "front")])
    d = _detail(s)
    assert d["detail"] == "estimate_exception"
    assert "estimate failed 123" in d["error"] and "RuntimeError" in d["error"]


def test_detail_no_inherited_id_lists_nearby_panels():
    s = Sink()
    proxy = FakeEstimateProxy(delay_polls=0)
    w = world(s, proxy=proxy)
    w.to_select()
    before = w.runner._core_panels["P001"]
    w.start(["P001"])
    w.until(lambda: w.phase == "RECHECK" and proxy.submitted)
    # 今の盤の近く（中心から 0.3 m の 2 倍以内）に、ID を引き継げなかった盤が出る場面
    near = core.Panel("", before.x + 0.2, before.y, before.front_yaw, before.front_half_m,
                      before.front_length_m, False, 2, before.top_height_m)
    far = core.Panel("", before.x + 5.0, before.y, before.front_yaw, before.front_half_m,
                     before.front_length_m, False, 2, before.top_height_m)
    for h in list(proxy._jobs):
        proxy._jobs[h][0] = lambda: [near, far]
    w.until(lambda: w.results_side()[:1] == [("P001", "SKIPPED", "top_not_found", "front")])
    d = _detail(s)
    assert d["detail"] == "no_inherited_id"
    assert len(d["near_panels"]) == 1
    assert abs(d["near_panels"][0]["x"] - (before.x + 0.2)) < 1e-9


def test_detail_back_depth_not_measured():
    s = Sink()
    base = None

    def responder(rec):
        if w.pose().x > 3.0:      # 背面側の依頼には何も返さない
            from fk_auto.fakes import SsResponse
            return SsResponse("no_lugs", (), (rec.azimuth_from_rad,), (rec.azimuth_span_rad,))
        return base(rec)
    w = world(s)
    base = scene_lug_responder(w.pose, PANEL, hide_back=True)
    w.ss.responder = responder
    w.to_select()
    w.start(["P001"])
    w.until_phase("FINISH")
    d = _detail(s)
    assert d["detail"] == "back_depth_not_measured" and d["side"] == "back"


# --- 台帳の往復と ss_result の向き（WP-AUTO-39） ---

def test_ledger_record_roundtrip_keeps_ring_yaw_and_information():
    ledger = [core.LedgerLug(1.0, 2.0, 2.39, 3.0, 2, core.Pose(0.0, 0.0, 0.5),
                             ring_yaw_rad=0.7, ring_yaw_std_deg=2.5,
                             info_xx=4.0, info_xy=0.5, info_yy=5.0, info_bx=6.0, info_by=7.0),
              core.LedgerLug(3.0, 4.0, None, 1.0, 1, None)]
    rows = diag.ledger_to_record(ledger)
    assert rows[0]["ring_yaw_rad"] == 0.7 and rows[0]["ring_yaw_std_deg"] == 2.5
    assert [rows[0][key] for key in ("info_xx", "info_xy", "info_yy", "info_bx", "info_by")] == [4.0, 0.5, 5.0, 6.0, 7.0]
    assert rows[1]["ring_yaw_rad"] is None and rows[1]["ring_yaw_std_deg"] is None
    assert diag.ledger_from_record(rows) == ledger


def test_ledger_from_record_old_form_without_ring_yaw():
    rows = diag.ledger_to_record([core.LedgerLug(1.0, 2.0, 2.39, 3.0, 2, None,
                                                 ring_yaw_rad=0.7, ring_yaw_std_deg=2.5)])
    for r in rows:
        for key in ("ring_yaw_rad", "ring_yaw_std_deg", "info_xx", "info_xy", "info_yy", "info_bx", "info_by"):
            del r[key]
    back = diag.ledger_from_record(rows)
    assert back[0].ring_yaw_rad is None and back[0].ring_yaw_std_deg is None
    assert (back[0].info_xx, back[0].info_xy, back[0].info_yy, back[0].info_bx, back[0].info_by) == (None,) * 5
    assert (back[0].x, back[0].y, back[0].count) == (1.0, 2.0, 2)


def test_diag_ss_result_writes_ring_yaw():
    s = Sink()
    w = World([], params=P, diag=s)
    res = SsResult("r1", "completed", lugs=(
        core.SsLug(1.0, 0.5, 2.39, 0.9, 0.7, 3.0),
        core.SsLug(2.0, 0.5, None, 0.8)))
    w.runner._diag_ss_result("survey", core.Pose(1.0, 2.0, 0.3), res)
    rec = s.of("ss_result")[-1]
    assert rec["lugs"][0] == {"x_m": 1.0, "y_m": 0.5, "height_m": 2.39, "conf": 0.9,
                               "ring_yaw_rad": 0.7, "ring_yaw_std_deg": 3.0}
    assert rec["lugs"][1]["ring_yaw_rad"] is None and rec["lugs"][1]["ring_yaw_std_deg"] is None


# --- 記録から推定をやり直すと同じ盤が出る ---

def _replay(recs):
    maps = {}
    n = 0
    for r in recs:
        if r["kind"] == "map":
            maps[r["map_id"]] = r
        if r["kind"] != "estimate" or r["error"]:
            continue
        g = diag.grid_from_record(maps[r["map_id"]])
        ledger = diag.ledger_from_record(r["ledger"])
        prev = [diag.panel_from_record(x) for x in r["prev"]]
        again = core.estimate_panels(ledger, g, prev, P)
        assert again == [diag.panel_from_record(x) for x in r["panels"]], r["phase"]
        n += 1
    return n


def test_replay_estimate_from_record_gives_same_panels(tmp_path):
    wr = diag.make_diag(str(tmp_path))
    w = World([], params=Params(mechanism_bypass=True, diag_map=True), diag=wr)
    w.th.model.grid = make_grid()
    w.ss.responder = scene_lug_responder(w.pose, PANEL, hide_back=True)
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    wr.close()
    recs = [json.loads(x) for x in open(wr.path, encoding="utf-8").read().splitlines()]
    assert _replay(recs) >= 2          # SURVEY と RECHECK（正面・背面）
    assert any(r["kind"] == "estimate" and r["phase"] == "RECHECK" and r["panels"] for r in recs)


def test_replay_with_async_proxy():
    s = Sink()
    w = world(s, proxy=FakeEstimateProxy(delay_polls=2),
              params=Params(mechanism_bypass=True, diag_map=True))
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert _replay(s.recs) >= 2


def test_diag_failure_does_not_stop_runner():
    def broken(kind, data):
        raise OSError("disk full")
    w = World([], params=P, diag=broken)
    w.th.model.grid = make_grid()
    w.ss.responder = scene_lug_responder(w.pose, PANEL, hide_back=True)
    w.to_select()
    w.start()
    w.until_phase("FINISH")
    assert len(w.runner.get_results()) == 2


def test_real_defaults_write_nothing():
    # 実機の既定は書かない（Params の既定と、params.yaml の値の型・値）
    assert core.Params().diag_dir == "" and core.Params().diag_map is False
    here = os.path.dirname(__file__)
    yml = os.path.join(here, "..", "..", "fk_bringup", "config", "params.yaml")
    text = open(yml, encoding="utf-8").read()
    assert '    diag_dir: ""\n' in text and "    diag_map: false\n" in text
