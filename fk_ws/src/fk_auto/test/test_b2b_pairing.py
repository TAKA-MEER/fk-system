"""WP-AUTO-30 の試験。偽の金具に強い背中合わせの相手選びと、対の分け方。

場面はすべて試験の中で合成した架空の値。期待値は場面の値から手で書く。
列は y 方向。盤は幅 0.7 m（金具の間隔 0.5 m）が 6 面・隙間なく並ぶ。
手前の線 x=0.8・奥の線 x=2.8（線の距離 2.0 m）。機体は x=0 側。
"""
import math

from fk_auto.core import Grid, LedgerLug, Params, Pose, estimate_panels

P = Params()


def make_grid(occupied=(), background=0):
    w = h = 80
    res = 0.1
    ox, oy = -2.0, -2.0
    data = [background] * (w * h)
    for (x0, y0, x1, y1) in occupied:
        for row in range(h):
            for col in range(w):
                cx, cy = ox + (col + 0.5) * res, oy + (row + 0.5) * res
                if x0 <= cx <= x1 and y0 <= cy <= y1:
                    data[row * w + col] = 100
    return Grid(res, ox, oy, w, h, data)


def lug(x, y, pose_x):
    return LedgerLug(x, y, None, 1.0, 1, Pose(pose_x, y, 0))


def _row_lugs(xs, ys, pose_x):
    return [lug(x, y, pose_x) for x in xs for y in ys]


def _row_y():
    ys = []
    for k in range(6):
        ys += [k * 0.7 - 0.25, k * 0.7 + 0.25]
    return ys


ROW_Y = _row_y()
ROW_CENTERS = [0.0, 0.7, 1.4, 2.1, 2.8, 3.5]


def _outward_from_points(points):
    # 試験内の座標だけから、点列の主軸の法線（x が負の側＝正面方向）を求める。
    mx = sum(x for x, _ in points) / len(points)
    my = sum(y for _, y in points) / len(points)
    sxx = sum((x - mx) ** 2 for x, _ in points)
    sxy = sum((x - mx) * (y - my) for x, y in points)
    syy = sum((y - my) ** 2 for _, y in points)
    direction = 0.5 * math.atan2(2 * sxy, sxx - syy)

    def variance(angle):
        ux, uy = math.cos(angle), math.sin(angle)
        return sum(((x - mx) * ux + (y - my) * uy) ** 2 for x, y in points)

    if variance(direction + math.pi / 2) > variance(direction):
        direction += math.pi / 2
    normals = ((math.cos(direction + math.pi / 2), math.sin(direction + math.pi / 2)),
               (math.cos(direction - math.pi / 2), math.sin(direction - math.pi / 2)))
    outward = next(n for n in normals if n[0] < 0)
    return outward, (math.cos(direction), math.sin(direction))


def _row_panels_by_y(panels):
    # 手前の線（x=0.8）の盤だけを列に沿った中心で返す
    front = [pn for pn in panels if math.cos(pn.front_yaw) < -0.9 and pn.x < 2.5]
    return {round(pn.y, 6): pn for pn in front}


def test_false_row_of_close_lugs_does_not_steal_back_line():
    # (a) 偽の並び: 奥の線の外側 0.6 m（x=3.4）に 0.15 m おきの偽の金具 10 個。
    # 1.5 m にわたって列の 2 面（y=0.0・0.7）の対の内側に重なる。0.15 m おきでは
    # 対にならない（間隔 0.15 m < lug_pair_min_m）ので、対ができる所（0.30 m の
    # 隙間 1 つ）だけが線の対になる。偽の並びの対は手前の対と揃わない。
    # 偽の並びのあたりの地図は分からない（-1）。
    # 直す前は偽の並びが距離 0.6 m で最も近い相手になり、奥の線の外向きが
    # 逆になって列の盤がすべて depth_measured=False になった。
    false_y = [-0.25, -0.10, 0.05, 0.20, 0.50, 0.65, 0.80, 0.95, 1.10, 1.25]
    lugs = (_row_lugs([0.8], ROW_Y, 0) + _row_lugs([2.8], ROW_Y, 3)
            + _row_lugs([3.4], false_y, 3))
    grid = make_grid(occupied=[(0.7, -0.4, 2.9, 4.0)], background=-1)
    panels = estimate_panels(lugs, grid, [], P)
    by_y = _row_panels_by_y(panels)
    assert sorted(by_y) == ROW_CENTERS
    for y in ROW_CENTERS:
        pn = by_y[y]
        assert pn.depth_measured, pn
        assert pn.lugs == 4
        assert abs(pn.x - 1.8) < 0.05           # 0.8 - 0.135 + (2.0 + 2*0.135) / 2
        assert abs(2 * pn.front_half_m - 2.27) < 0.05   # 線の距離 2.0 + 2 × lug_front_inset_m 0.135
        assert abs(pn.front_length_m - 0.55) < 0.05   # 間隔 0.5 + 2 × lug_side_inset_m 0.025


def test_extra_lug_beyond_row_end_resolves_end_panel():
    # (b) 端の外の 1 個: 奥の線の端の外に、端の金具から盤の幅ほど
    # （0.66 m。lug_pair_min_m〜lug_pair_max_m の範囲）離れた一直線の金具を 1 個足す。
    # 直す前は端の 3 個（-0.91, -0.25, 0.25）が (0,0.66) とも (0.66,1.32) とも
    # 対になれて決まらず、端の盤の depth_measured が偽になった。
    lugs = (_row_lugs([0.8], ROW_Y, 0) + _row_lugs([2.8], ROW_Y, 3)
            + [lug(2.8, -0.25 - 0.66, 3)])
    grid = make_grid(occupied=[(0.7, -0.4, 2.9, 4.0)])
    panels = estimate_panels(lugs, grid, [], P)
    by_y = _row_panels_by_y(panels)
    # 正面（見えた回数の多い線）は奥の線になるので、向きは +x 側の盤も含めて見る
    all_by_y = {round(pn.y, 6): pn for pn in panels if pn.depth_measured}
    assert sorted(all_by_y) == ROW_CENTERS
    end = all_by_y[0.0]
    assert end.depth_measured
    assert end.lugs == 4
    assert abs(2 * end.front_half_m - 2.27) < 0.05
    assert abs(end.front_length_m - 0.55) < 0.05


def test_ambiguous_end_panel_stays_unknown():
    # (c) 決まらないままにする場面: 背中合わせの線があっても、そろう対の数が
    # 同じ分け方が 2 通り残る。奥の線に端の外の 1 個（-0.91）を足し、手前の線の
    # 端の金具（-0.25）を欠ける。奥の線の端はどちらの分け方でも両端がそろわず、
    # 手前の線にも端の対が無い。取り違えより分からないを選ぶ。
    front_y = [y for y in ROW_Y if y != -0.25]
    lugs = (_row_lugs([0.8], front_y, 0) + _row_lugs([2.8], ROW_Y, 3)
            + [lug(2.8, -0.91, 3)])
    grid = make_grid(occupied=[(0.7, -1.1, 2.9, 4.0)])
    panels = estimate_panels(lugs, grid, [], P)
    # 端の盤（y=0.0）は出さない（決まらない分け方を 1 つ選んで出すと取り違える）
    assert all(abs(pn.y - 0.0) > 0.1 for pn in panels), panels
    # ほかの盤は出て奥行きが測れる
    measured = sorted(round(pn.y, 6) for pn in panels if pn.depth_measured)
    assert measured == [0.7, 1.4, 2.1, 2.8, 3.5]


def test_empty_map_beyond_row_end_does_not_poison_pairing_count():
    # WP-AUTO-42: 端の外の地図が空きなので、-0.91 を含む対は分け方を数える前に外す。
    # 手前の線の端の金具は欠けているため、奥行きは測れないが奥の線の 1 面は出る。
    front_y = [y for y in ROW_Y if y != -0.25]
    lugs = (_row_lugs([0.8], front_y, 0) + _row_lugs([2.8], ROW_Y, 3)
            + [lug(2.8, -0.91, 3)])
    grid = make_grid(occupied=[(0.7, -0.4, 2.9, 4.0)])
    panels = estimate_panels(lugs, grid, [], P)
    end = [pn for pn in panels if math.cos(pn.front_yaw) > 0.9 and abs(pn.y) < 0.1]
    assert len(end) == 1, panels
    assert not end[0].depth_measured
    assert end[0].lugs == 2
    assert all(abs(pn.y + 0.58) > 0.1 for pn in panels), panels


def test_no_counterpart_pairing_excludes_inside_free_adjacent_pairs():
    # WP-AUTO-42: 背中合わせの線が無いときも、内側が空きの隣接対は分け方から外す。
    ys = [-1.4, -0.75, 0.675, 0.725, 1.375, 2.625, 3.175, 3.925]
    lugs = _row_lugs([0.8], ys, 0)
    occupied = [(0.7, -1.5, 2.9, 1.4), (0.7, 2.6, 2.9, 4.6)]

    def centers(grid):
        return sorted(round(pn.y, 2) for pn in estimate_panels(lugs, grid, [], P))

    open_corridor = make_grid(occupied=occupied)
    assert centers(open_corridor) == [-1.08, 1.05]
    unknown_corridor = make_grid(occupied=occupied, background=-1)
    assert centers(unknown_corridor) == [-1.08]
    blocked_corridor = make_grid(occupied=occupied + [(0.7, 1.4, 2.9, 2.6)])
    assert centers(blocked_corridor) == [-1.08]


def test_depth_uses_each_pair_midpoint_on_tilted_back_line():
    # WP-AUTO-43: 手前の線を 3°、奥の線を -2.5° 傾け、手前の対を盤ごとにずらす
    # （中央の対だけ +0.12 m）。手前の線の最初の金具を奥の対の中点のままで使う
    # 呼び出し側の変異（手前だけ members[0] に戻す）が、中央の盤で赤くなる場面。
    # 期待値は盤ごとの手前・奥の対の中点と正面方向を、試験内の座標だけから計算する。
    front_slope = math.tan(math.radians(3.0))
    back_slope = math.tan(math.radians(-2.5))
    centers = (-0.7, 0.0, 0.7)
    shifts = {-0.7: 0.0, 0.0: 0.12, 0.7: 0.0}
    front_by_center = {}
    back_mid_by_center = {}
    lugs = []
    for cy in centers:
        front_x = 0.8 + front_slope * cy + shifts[cy]
        back_x = 2.6 + back_slope * cy
        front_by_center[cy] = [(front_x, cy - 0.25), (front_x, cy + 0.25)]
        back_mid_by_center[cy] = (back_x, cy)
        # 正面側の金具は多く見えたことにする（盤は正面側から出る）。
        for x, y in front_by_center[cy]:
            lugs.append(LedgerLug(x, y, None, 1.0, 5, Pose(0, y, 0)))
        lugs += [lug(back_x, cy - 0.25, 3), lug(back_x, cy + 0.25, 3)]
    grid = make_grid(occupied=[(0.3, -1.4, 3.4, 1.4)])
    panels = estimate_panels(lugs, grid, [], P)
    front_panels = [pn for pn in panels if math.cos(pn.front_yaw) < -0.9]
    assert len(front_panels) == 3, panels
    front_points = [pt for cy in centers for pt in front_by_center[cy]]
    outward, along_dir = _outward_from_points(front_points)
    # 手前の線で最も手前の金具（members[0] に相当する座標）。
    first_front = min(front_points,
                      key=lambda pt: pt[0] * along_dir[0] + pt[1] * along_dir[1])
    for cy in centers:
        front_mid = (sum(x for x, _ in front_by_center[cy]) / 2,
                     sum(y for _, y in front_by_center[cy]) / 2)
        back_mid = back_mid_by_center[cy]
        distance = abs((back_mid[0] - front_mid[0]) * outward[0]
                       + (back_mid[1] - front_mid[1]) * outward[1])
        if cy == 0.0:
            # 中央の対の中点は最初の金具から外向きの投影で遠い（変異を赤にする条件）。
            assert abs((front_mid[0] - first_front[0]) * outward[0]
                       + (front_mid[1] - first_front[1]) * outward[1]) > 0.05
        pn = min(front_panels, key=lambda p: abs(p.y - cy))
        assert abs(pn.y - cy) < 0.35, panels
        assert pn.depth_measured and pn.lugs == 4
        assert abs(2 * pn.front_half_m - (distance + 2 * P.lug_front_inset_m)) < 0.01
        actual_front = (pn.x + pn.front_half_m * math.cos(pn.front_yaw),
                        pn.y + pn.front_half_m * math.sin(pn.front_yaw))
        expected_front = (front_mid[0] + P.lug_front_inset_m * outward[0],
                          front_mid[1] + P.lug_front_inset_m * outward[1])
        assert math.dist(actual_front, expected_front) < 0.01


def test_l_shape_depth_uses_front_pair_midpoint():
    # WP-AUTO-43: L 字の奥の 1 個も、手前の対の中点から同じ向きで距離を測る。
    # 手前の線を 3° 傾け、中央の対だけ線の当てはめから 5 cm ずらして、手前の対の
    # 中点と最初の金具（members[0] に相当する座標）の外向きの投影差を大きくする。
    slope = math.tan(math.radians(3.0))
    centers = (-0.7, 0.0, 0.7)
    lugs = []
    for y in centers:
        front_x = 0.8 + slope * y + (0.05 if y == 0.0 else 0.0)
        lugs += [lug(front_x, y - 0.25, 0), lug(front_x, y + 0.25, 0)]
    target_y = 0.0
    front_mid = (0.8 + 0.05, target_y)
    single = (front_mid[0] + 1.8, target_y + 0.25)
    lugs.append(lug(single[0], single[1], 3))
    grid = make_grid(occupied=[(0.3, -1.4, 3.4, 1.4)])
    panels = estimate_panels(lugs, grid, [], P)
    l_shape = [pn for pn in panels if pn.lugs == 3]
    assert len(l_shape) == 1, panels

    front_points = [(0.8 + slope * y + (0.05 if y == 0.0 else 0.0), y + dy)
                    for y in centers for dy in (-0.25, 0.25)]
    outward, along_dir = _outward_from_points(front_points)
    first_front = min(front_points,
                      key=lambda pt: pt[0] * along_dir[0] + pt[1] * along_dir[1])
    assert abs((front_mid[0] - first_front[0]) * outward[0]
               + (front_mid[1] - first_front[1]) * outward[1]) > 0.04
    distance = abs((single[0] - front_mid[0]) * outward[0]
                   + (single[1] - front_mid[1]) * outward[1])
    pn = l_shape[0]
    assert pn.depth_measured
    assert abs(2 * pn.front_half_m - (distance + 2 * P.lug_front_inset_m)) < 0.01
    actual_front = (pn.x + pn.front_half_m * math.cos(pn.front_yaw),
                    pn.y + pn.front_half_m * math.sin(pn.front_yaw))
    expected_front = (front_mid[0] + P.lug_front_inset_m * outward[0],
                      front_mid[1] + P.lug_front_inset_m * outward[1])
    assert math.dist(actual_front, expected_front) < 0.01


def test_tie_in_match_count_picks_nearest_line():
    # (d) 段 2 の同点: 対の揃う数が同じ候補が 2 本なら近い方を相手にする。
    # 奥の線の外側 0.6 m に、手前の対とそろう対を持つ線（同じ y の金具）を置く。
    # 揃う数が本当の相手（6 組）と偽の線（6 組）で同じなので、近い偽の線が
    # 相手になり、奥の線の外向きは逆のまま（今の振る舞い）。
    lugs = (_row_lugs([0.8], ROW_Y, 0) + _row_lugs([2.8], ROW_Y, 3)
            + _row_lugs([3.4], ROW_Y, 3))
    grid = make_grid(occupied=[(0.7, -0.4, 3.8, 4.0)])
    panels = estimate_panels(lugs, grid, [], P)
    front = [pn for pn in panels if math.cos(pn.front_yaw) < -0.9 and pn.x < 2.5]
    assert len(front) == 6
    assert sorted(round(pn.y, 6) for pn in front) == ROW_CENTERS
    for pn in front:
        assert not pn.depth_measured, pn
        assert pn.lugs == 2
