#!/usr/bin/env python3
"""本物の th（Gazebo）と本システムで自律測定を最初から最後まで通す道具。

`sim_fk` の像の中で回す（ROS 2 と `fk_msgs`・`th_system_msgs` があるので）:

    docker exec sim_fk python3 /work/tools/sim_auto_check/run.py \\
        --scene /work/sim_out/scenes/public_room [--panels P001,P002] \\
        [--out /work/sim_out/auto_check/<時刻>]

手順（DetailedDesign-sim.md §7.1 の道具の行）:
  1. th の `/measure/status` が `IDLE` で本システムの生存確認（`link_ok`）が届くまで待つ
  2. th の `/system/trigger` に `ui.goto`（`{"kind":"AUTO_MEASURE"}`）を送る
     （断られたら理由を残して時間をおいて送り直す）
  3. 本システムに `auto.begin` → 配置図（`/fk/auto/layout`）を待つ
  4. 盤を選んで `auto.start`（既定は全部）
  5. 結果（`/fk/auto/results`）・`AutoState`・th の `/measure/status` を
     時刻つきで記録し続ける（出力先。既定は `sim_out/auto_check/<時刻>/`）
  6. 終わりで、盤ごとの結果と、配置図の盤と `scene.json` の正解の盤の
     対応（中心のずれ）を表で出す

指示・トピックの型は本システムの既存のもの（`fk_msgs`）と th の
取り込んだ型（`th_system_msgs`）に従う。名前は発明しない。
`ROS_DOMAIN_ID=78` で回すこと。
"""

from __future__ import annotations

import argparse
import json
import os
import random
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from check import (ACTIVE_SCREEN_PERIOD_S, active_screen_fields,  # noqa: E402
                   classify_end, count_results, DEFAULT_GATE_REJECT_HOLD_S,
                   DEFAULT_RESULTS_SETTLE_S, format_failures, format_missing,
                   format_table, GateRejectHold, match_layout_to_truth,
                   merged_results, merge_results, missing_visible,
                   next_round_panels, ResultsSettle, should_start_next_round,
                   table_truths)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", required=True, help="scene.json のあるディレクトリ")
    ap.add_argument("--panels", default="",
                    help="選ぶ盤（カンマ区切り。既定は配置図の全部）")
    ap.add_argument("--out", default="",
                    help="出力先（既定は sim_out/auto_check/<時刻>/）")
    ap.add_argument("--timeout", type=float, default=600.0, help="全体の上限 [s]")
    ap.add_argument("--goto-retry-s", type=float, default=5.0,
                    help="ui.goto が断られたときの送り直しの間隔 [s]")
    ap.add_argument("--gate-reject-hold-s", type=float,
                    default=DEFAULT_GATE_REJECT_HOLD_S,
                    help="gate_reason が同じ理由のままこの秒数続いたときだけ "
                         "rejected で終える [s]（WP-SIM-15）")
    ap.add_argument("--results-settle-s", type=float,
                    default=DEFAULT_RESULTS_SETTLE_S,
                    help="FINISH のあと結果がこの秒数変わらなくなったら合否を "
                         "決める [s]（WP-SIM-16）")
    ap.add_argument("--rounds", type=int, default=1,
                    help="FINISH のあとに増えた盤を選んで再開する回数（WP-SIM-17）。"
                         "既定 1 は今までどおり 1 回だけ")
    args = ap.parse_args()

    import rclpy
    from rclpy.node import Node
    from fk_msgs.msg import AutoState, Layout, PanelResults
    from fk_msgs.srv import AutoCommand
    from th_system_msgs.msg import ActiveScreen, MeasureStatus
    from th_system_msgs.srv import UiTrigger

    out_dir = args.out or os.path.join(
        "sim_out/auto_check", time.strftime("%Y%m%d-%H%M%S"))
    os.makedirs(out_dir, exist_ok=True)
    log_path = os.path.join(out_dir, "trace.jsonl")
    logf = open(log_path, "a", encoding="utf-8")

    def record(kind, obj):
        line = {"t": time.time(), "kind": kind, **obj}
        logf.write(json.dumps(line, ensure_ascii=False) + "\n")
        logf.flush()
        print(f"[{time.strftime('%H:%M:%S')}] {kind}: {obj}", flush=True)

    rclpy.init()
    node = Node("sim_auto_check")
    latest = {"th": {}, "state": {}, "layout": {}, "results": {}}

    def on_th(msg):
        latest["th"] = {"mode": msg.mode, "state": msg.state,
                        "link_ok": msg.link_ok, "working": msg.working,
                        "reentry_required": msg.reentry_required}
        record("th_status", latest["th"])

    def on_state(msg):
        latest["state"] = {"phase": msg.phase, "panel_id": msg.panel_id,
                           "queue": list(msg.queue), "halt_reason": msg.halt_reason,
                           "gate_reason": msg.gate_reason,
                           "th_mode": msg.th_mode, "th_state": msg.th_state,
                           "th_reject_reason": msg.th_reject_reason}
        record("auto_state", latest["state"])

    def on_layout(msg):
        latest["layout"] = {
            "map_instance_id": msg.map_instance_id,
            "survey_reason": msg.survey_reason,
            "panels": [{"panel_id": p.panel_id, "x": p.x, "y": p.y,
                        "front_yaw": p.front_yaw, "width_m": p.width_m,
                        "depth_m": p.depth_m} for p in msg.panels]}
        record("layout", latest["layout"])

    def on_results(msg):
        latest["results"] = {"results": [
            {"panel_id": r.panel_id, "result": r.result,
             "reason": r.reason, "side": r.side} for r in msg.results]}
        record("results", latest["results"])

    # 測定機能の画面の在席（/ui/active_screen、2 Hz）。無いと th が
    # speed_limit stop で機体を動かさない（DetailedDesign-sim.md §7.1）。
    client_id = f"fk-sim-{random.randint(0, 0xFFFFFFFF):08x}"
    pub_screen = node.create_publisher(ActiveScreen, "/ui/active_screen", 10)

    def publish_screen():
        now = node.get_clock().now()
        f = active_screen_fields(client_id, now.nanoseconds / 1e9,
                                 now.nanoseconds % 1_000_000_000)
        msg = ActiveScreen()
        msg.screen_id = f["screen_id"]
        msg.client_id = f["client_id"]
        msg.interacting = f["interacting"]
        msg.last_input.sec = f["last_input_sec"]
        msg.last_input.nanosec = f["last_input_nanosec"]
        pub_screen.publish(msg)

    node.create_timer(ACTIVE_SCREEN_PERIOD_S, publish_screen)

    node.create_subscription(MeasureStatus, "/measure/status", on_th, 10)
    node.create_subscription(AutoState, "/fk/auto/state", on_state, 10)
    node.create_subscription(Layout, "/fk/auto/layout", on_layout, 10)
    node.create_subscription(PanelResults, "/fk/auto/results", on_results, 10)
    trigger = node.create_client(UiTrigger, "/system/trigger")
    auto_cmd = node.create_client(AutoCommand, "/fk/auto/command")

    def spin_until(cond, deadline):
        while time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if cond():
                return True
        return False

    def call(client, req, deadline):
        fut = client.call_async(req)
        return spin_until(fut.done, deadline) and fut.result()

    end = time.time() + args.timeout
    try:
        # 1. th が IDLE で生存確認が届くまで待つ
        # th の MeasureStatus は mode=IDLE・state=NONE（state の IDLE は無い）。
        record("wait", {"what": "th mode IDLE + link_ok"})
        if not spin_until(lambda: latest["th"].get("mode") == "IDLE"
                          and latest["th"].get("link_ok"), end):
            record("end", {"reason": "th_not_ready", **latest})
            return 2
        # 2. ui.goto（断られたら理由を残して送り直す）
        while time.time() < end:
            req = UiTrigger.Request()
            req.trigger, req.arg_json, req.requester = \
                "ui.goto", '{"kind":"AUTO_MEASURE"}', "sim_auto_check"
            res = call(trigger, req, min(end, time.time() + 10))
            record("ui_goto", {"accepted": bool(res and res.accepted),
                               "reject_reason_key": getattr(res, "reject_reason_key", "")})
            if res and res.accepted:
                break
            time.sleep(args.goto_retry_s)
        else:
            record("end", {"reason": "ui_goto_rejected", **latest})
            return 2
        # 3. auto.begin（受け付けられるまで出し直す）
        while time.time() < end:
            req = AutoCommand.Request()
            req.command = "auto.begin"
            res = call(auto_cmd, req, min(end, time.time() + 10))
            record("auto_begin", {"accepted": bool(res and res.accepted),
                                  "reject_reason": getattr(res, "reject_reason", "")})
            if res and res.accepted:
                break
            time.sleep(1.0)
        else:
            record("end", {"reason": "auto_begin_rejected", **latest})
            return 2
        # 4. 配置図を待つ
        if not spin_until(lambda: bool(latest["layout"].get("panels")), end):
            record("end", {"reason": "no_layout", **latest})
            return 2
        selected = [p["panel_id"] for p in latest["layout"]["panels"]]
        if args.panels:
            selected = [s.strip() for s in args.panels.split(",") if s.strip()]
        record("selected", {"panels": selected})
        # 5. auto.start
        req = AutoCommand.Request()
        req.command, req.panel_ids = "auto.start", selected
        res = call(auto_cmd, req, min(end, time.time() + 10))
        record("auto_start", {"accepted": bool(res and res.accepted),
                              "reject_reason": getattr(res, "reject_reason", "")})
        if not (res and res.accepted):
            record("end", {"reason": "auto_start_rejected", **latest})
            return 2
        # 6-7. 終わりまで記録し続ける。FINISH で止まれば増えた盤で次の回を出す。
        # gate_reason の保持の係数・results_settle は回ごとに作り直す
        # （WP-SIM-15・WP-SIM-16）。時刻は今の時刻を渡す。
        # `--panels` は 1 回目だけ（`selected`）。2 回目からは配置図の盤を
        # 回ごとの選んだ盤で引いた新しい盤だけを選ぶ。
        max_rounds = args.rounds if args.rounds and args.rounds >= 1 else 1
        rounds = [list(selected)]
        accumulated = {}

        def collect_results():
            return merged_results(merge_results(
                accumulated, latest["results"].get("results", [])))

        cls = "running"
        while time.time() < end:
            gate_hold = GateRejectHold(args.gate_reject_hold_s)
            results_settle = ResultsSettle(args.results_settle_s)
            while time.time() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
                results = collect_results()
                all_selected = [pid for rd in rounds for pid in rd]
                cls = classify_end(latest["state"], results, all_selected,
                                   now=time.time(), gate_hold=gate_hold,
                                   results_settle=results_settle)
                if cls in ("finished_waiting", "finished_with_failures",
                           "halted", "rejected"):
                    break
            else:
                cls = "timeout"
            if cls == "timeout" or time.time() >= end:
                break
            nxt = next_round_panels(
                [p["panel_id"] for p in latest["layout"].get("panels", [])],
                rounds)
            if not should_start_next_round(cls, len(rounds), max_rounds, nxt):
                break
            record("next_round", {"round": len(rounds) + 1, "panels": nxt})
            res = None
            for _ in range(5):
                req = AutoCommand.Request()
                req.command, req.panel_ids = "auto.start", nxt
                res = call(auto_cmd, req, min(end, time.time() + 10))
                record("auto_start", {"accepted": bool(res and res.accepted),
                                      "reject_reason": getattr(res, "reject_reason", "")})
                if res and res.accepted:
                    break
                time.sleep(1.0)
            if not (res and res.accepted):
                break
            rounds.append(list(nxt))
        selected = [pid for rd in rounds for pid in rd]
        results = collect_results()
        record("end", {"reason": cls, "counts": count_results(results), **latest})
        # 7. 正解との対応を表で出す
        with open(os.path.join(args.scene, "scene.json"), encoding="utf-8") as f:
            scene = json.load(f)
        layout_panels = latest["layout"].get("panels", [])
        # 盤の対応の表はシーンのすべての盤と比べる（WP-SIM-16）。
        # 見えていた盤だけと比べると、見えていなかった盤を離れた別の盤に
        # 誤って対応させる（「欠け」は見えていた盤だけで見る）。
        rows = match_layout_to_truth(layout_panels, table_truths(scene))
        lines = format_table(rows, results)
        if cls == "finished_with_failures":
            lines += format_failures(results, selected)
        missing = missing_visible(layout_panels, scene)
        lines += format_missing(missing)
        for line in lines:
            print(line)
        record("missing_visible", {"missing": missing})
        summary = {"outcome": cls, "selected": selected, "rounds": rounds,
                   "counts": count_results(results), "table": lines,
                   "missing_visible": missing,
                   "th": latest["th"], "state": latest["state"]}
        with open(os.path.join(out_dir, "summary.json"), "w", encoding="utf-8") as f:
            json.dump(summary, f, ensure_ascii=False, indent=2)
        print(f"記録: {out_dir}（trace.jsonl・summary.json）")
        return 0 if cls == "finished_waiting" else 1
    finally:
        logf.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
