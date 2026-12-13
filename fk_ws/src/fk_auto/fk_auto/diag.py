"""調べ物の記録（DetailedDesign-auto.md §2.9「調べ物の記録」。WP-AUTO-29。ROS なし）。

diag_dir を与えたときだけ、起動ごとのファイル diag_<起動時刻>.jsonl に 1 行 1 件（JSON Lines）で書く。
Runner には diag(kind, data) を呼べる口として渡す（渡さなければ何もしない）。
記録から台帳と地図を作り直して estimate_panels をやり直せる（ledger_from_record ほか）。
現場では使わない（sim の調べ物用）。
"""
from __future__ import annotations

import json
import os
import time
from typing import Callable, Dict, List, Optional

from fk_auto import core


class DiagWriter:
    """1 行 1 件で書く。書けなくても呼び出し側を止めない（例外は握る）。"""

    def __init__(self, directory: str, wall_time: Callable[[], float] = time.time):
        self._wall = wall_time
        os.makedirs(directory, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S", time.localtime(self._wall()))
        self.path = os.path.join(directory, f"diag_{stamp}.jsonl")
        self._fh = open(self.path, "a", encoding="utf-8", buffering=1)

    def __call__(self, kind: str, data: Dict) -> None:
        try:
            rec = {"t": round(self._wall(), 3), "kind": kind}
            rec.update(data)
            self._fh.write(json.dumps(rec, ensure_ascii=False, separators=(",", ":")) + "\n")
        except Exception:      # noqa: BLE001 記録の失敗で状態機械を止めない
            pass

    def close(self) -> None:
        try:
            self._fh.close()
        except Exception:      # noqa: BLE001
            pass


def make_diag(directory: str) -> Optional[DiagWriter]:
    """diag_dir が空なら None（何も書かない）。"""
    if not directory:
        return None
    return DiagWriter(directory)


# --- 記録 → 型（手元で推定をやり直すため） ---

def ledger_to_record(ledger) -> List[Dict]:
    return [{"x": l.x, "y": l.y, "height_m": l.height_m, "weight_sum": l.weight_sum,
             "count": l.count,
             "ring_yaw_rad": l.ring_yaw_rad, "ring_yaw_std_deg": l.ring_yaw_std_deg,
             "info_xx": l.info_xx, "info_xy": l.info_xy, "info_yy": l.info_yy,
             "info_bx": l.info_bx, "info_by": l.info_by,
             "first_pose": None if l.first_pose is None else
             {"x": l.first_pose.x, "y": l.first_pose.y, "yaw": l.first_pose.yaw}}
            for l in ledger]


def ledger_from_record(rows) -> List[core.LedgerLug]:
    out = []
    for r in rows:
        fp = r.get("first_pose")
        out.append(core.LedgerLug(
            r["x"], r["y"], r["height_m"], r["weight_sum"], r["count"],
            None if fp is None else core.Pose(fp["x"], fp["y"], fp["yaw"]),
            ring_yaw_rad=r.get("ring_yaw_rad"), ring_yaw_std_deg=r.get("ring_yaw_std_deg"),
            info_xx=r.get("info_xx"), info_xy=r.get("info_xy"), info_yy=r.get("info_yy"),
            info_bx=r.get("info_bx"), info_by=r.get("info_by")))
    return out


def panel_to_record(p: core.Panel) -> Dict:
    return {"panel_id": p.panel_id, "x": p.x, "y": p.y, "front_yaw": p.front_yaw,
            "front_half_m": p.front_half_m, "front_length_m": p.front_length_m,
            "depth_measured": p.depth_measured, "lugs": p.lugs, "top_height_m": p.top_height_m}


def panel_from_record(r: Dict) -> core.Panel:
    return core.Panel(r["panel_id"], r["x"], r["y"], r["front_yaw"], r["front_half_m"],
                      r["front_length_m"], r["depth_measured"], r["lugs"], r["top_height_m"])


def grid_to_record(g: core.Grid) -> Dict:
    return {"resolution": g.resolution, "origin_x": g.origin_x, "origin_y": g.origin_y,
            "origin_yaw": g.origin_yaw, "width": g.width, "height": g.height,
            "data": list(g.data)}


def grid_from_record(r: Dict) -> core.Grid:
    return core.Grid(r["resolution"], r["origin_x"], r["origin_y"], r["width"], r["height"],
                     list(r["data"]), r.get("origin_yaw", 0.0))
