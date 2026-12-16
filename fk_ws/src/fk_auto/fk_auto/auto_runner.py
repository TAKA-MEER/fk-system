"""ノード auto_runner（DetailedDesign-auto.md §1.2）。

RosThPort（th の口の ROS 2 の実装）と、Runner（fk_auto.runner。ROS なし）の配線。
状態機械のタイマーと生存確認のタイマーを、1 つのシングルスレッドの実行器で回す。
生存確認は、状態機械が **step を呼び終えた** 最後の時刻が runner_stall_ms 以内のときだけ出す
（判断が止まれば生存確認も止まり、th が一時停止に落とす）。生存確認を別のノード・スレッドで
出してはいけない。

th への指示は Runner の送り口（Runner._emit）からだけ。このファイルのどこからも
RosThPort.send を直接呼ばない。お立会試験の仮の流れ（WitnessRunner。WP-WIT-02）は
同じノードで動く。WitnessRunner が IDLE でない間は Runner に自律測定を始めさせない
（WS の口との住み分けは DetailedDesign-witness.md §1.2）。
ss の口は、ros_ss=True のとき本物 (RosSsPort) を作る。渡されなければ None で、関門が何も通さない。
昇降機の口は、ros_lift=True のとき本物 (WsLiftPort) を作る。渡されなければ None で、関門が何も通さない。
腕の制御器の口（WsArmPort）は、ros_arm=True のとき作る（渡されなければ None で、関門が何も通さない）。
"""
import dataclasses
import math
import queue
import time
from concurrent.futures import ThreadPoolExecutor
from typing import List, Optional

import rclpy
from geometry_msgs.msg import Point32, Polygon
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from fk_auto import core
from fk_auto.diag import make_diag
from fk_auto.panel_work import PanelWorker, make_arm_port
from fk_auto.ports import ThPort, ThReply, ThResult
from fk_auto.ros_ss import RosSsPort
from fk_auto.runner import Runner, _startup_prefix
from fk_auto.witness import WitnessRunner
from fk_auto.witness_web import start_witness_web
from fk_auto.ws_arm import WsArmPort
from fk_auto.ws_lift import WsLiftPort
from fk_msgs.msg import AutoState, Layout, Panel, PanelResult, PanelResults
from fk_msgs.srv import AutoCommand
from th_system_msgs.msg import MeasureHeartbeat, MeasureResult, MeasureStatus
from th_system_msgs.srv import CheckArmClearance, MeasureCommand

TH_INTERFACE_VERSION = core.TH_INTERFACE_VERSION
SENDER = 'fk-system'

# QoS: th DetailedDesign-measure.md §2 / names.md §3
QOS_STATUS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)
QOS_RESULT = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
QOS_HEARTBEAT = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
QOS_MAP = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
QOS_LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)

# 型は yaml が整数でも小数でも受ける（rclpy は整数と小数を変換しない）
_DYN = ParameterDescriptor(dynamic_typing=True)
# core.Params 以外の names.md §5 の値（ノードが使うもの・今は使わないもの）
_NODE_PARAMS = {
    'heartbeat_period_ms': 200, 'runner_stall_ms': 500, 'runner_period_ms': 100,
    'state_period_ms': 500, 'lift_cmd_period_ms': 100, 'lift_host': 'hve-lift.local',
    'lift_port': 80, 'lift_lower_speed_mmps': 100, 'no_lower_move_max_m': 0.0,
    'lift_reconnect_ms': 3000.0,
    # お立会試験の仮の流れ（DetailedDesign-witness.md §5。WAIVER(demo): W-2）
    'arm_ctl_host': 'fk-arm.local', 'arm_ctl_port': 80, 'lift_goto_speed_mmps': 40,
    'fk_web_host': '0.0.0.0', 'fk_web_port': 8091, 'th_rosbridge_port': 9090,
}


def now_ms() -> float:
    return time.monotonic() * 1000.0


class ThreadEstimateProxy:
    """盤前の推定を作業用のスレッドで回す口（WP-AUTO-28）。
    submit(fn) -> Future・poll(handle) -> (done, result)。例外は結果として返す。"""

    def __init__(self, max_workers=1):
        self._executor = ThreadPoolExecutor(max_workers=max_workers)

    def submit(self, fn):
        return self._executor.submit(fn)

    def poll(self, handle):
        if not handle.done():
            return (False, None)
        try:
            return (True, handle.result())
        except Exception as e:      # noqa: BLE001 失敗も結果として返し、状態機械で捨てる
            return (True, e)

    def shutdown(self):
        self._executor.shutdown(wait=False, cancel_futures=True)


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RosThPort(ThPort):
    """th の口。/measure/command は非同期で呼び、返事は溜めて poll_replies で渡す（待って塞がない）。"""

    def __init__(self, node: Node, subscribe_map: bool = True):
        self._node = node
        self._subscribe_map = bool(subscribe_map)
        self._status: Optional[core.ThStatus] = None
        self._grid: Optional[core.Grid] = None
        self._replies: List[ThReply] = []
        self._results: List[ThResult] = []
        self._clearances: List["ClearanceResult"] = []
        node.create_subscription(MeasureStatus, '/measure/status', self._on_status, QOS_STATUS)
        node.create_subscription(MeasureResult, '/measure/result', self._on_result, QOS_RESULT)
        # お立会試験の流れは地図を使わない（DetailedDesign-witness.md §2.1）ので、WitnessRunner 用では /map を購読しない
        if self._subscribe_map:
            node.create_subscription(OccupancyGrid, '/map', self._on_map, QOS_MAP)
        self._cli = node.create_client(MeasureCommand, '/measure/command')
        self._clear_cli = node.create_client(CheckArmClearance, '/measure/check_arm_clearance')

    # --- 購読 ---
    def _on_status(self, m: MeasureStatus) -> None:
        self._status = core.ThStatus(
            read_ms=now_ms(), interface_version=m.interface_version, mode=m.mode, state=m.state,
            pose_valid=m.pose_valid, map_instance_id=m.map_instance_id, x=m.x, y=m.y, yaw=m.yaw,
            blocked_reason=m.blocked_reason, reentry_required=m.reentry_required)

    def _on_result(self, m: MeasureResult) -> None:
        self._results.append(ThResult(m.command_id, m.command, m.result, m.reason))

    def _on_map(self, m: OccupancyGrid) -> None:
        o = m.info.origin
        self._grid = core.Grid(m.info.resolution, o.position.x, o.position.y, m.info.width,
                               m.info.height, list(m.data), yaw_of(o.orientation))

    # --- ThPort ---
    def status(self):
        return self._status

    def grid(self):
        if not self._subscribe_map:
            return None
        return self._grid

    def send(self, command_id, command, map_instance_id='', x=0.0, y=0.0, yaw=0.0,
             angle_rad=0.0, side='', distance_m=0.0) -> None:
        req = MeasureCommand.Request()
        req.command_id, req.command, req.map_instance_id = command_id, command, map_instance_id
        req.x, req.y, req.yaw = float(x), float(y), float(yaw)
        req.angle_rad = float(angle_rad)
        req.side, req.distance_m = side, float(distance_m)
        # サービスが見えなければ溜めて後で送らず、その場で拒否（th_unreachable）の返事にする
        # （関門を通した時点から様子が変わっているかもしれないため）
        if not self._cli.service_is_ready():
            self._unreachable(command_id)
            return
        try:
            fut = self._cli.call_async(req)
        except Exception:
            self._unreachable(command_id)
            return
        fut.add_done_callback(lambda f, cid=command_id: self._on_reply(cid, f))

    def _unreachable(self, command_id: str) -> None:
        self._replies.append(ThReply(command_id, False, 'th_unreachable'))

    def _on_reply(self, command_id: str, fut) -> None:
        try:
            r = fut.result()
        except Exception:
            r = None
        if r is None:
            self._unreachable(command_id)
            return
        self._replies.append(ThReply(command_id, r.accepted, r.reject_reason, r.mode, r.state))

    def poll_replies(self):
        out, self._replies = self._replies, []
        return out

    def poll_results(self):
        out, self._results = self._results, []
        return out

    def check_clearance(self, request_id, sides, region) -> None:
        """腕が振れる範囲の問い合わせ（WP-WIT-02。非同期のサービス呼び出し）。

        th §3.5: region は回ったあとの base_link 基準の Polygon（x 前・y 左）。
        結果は poll_clearances() で取り出す。サービスが見えなければ何も出さない
        （問い合わせの側は待つ。締め切りで止まる）。
        """
        if not self._clear_cli.service_is_ready():
            return
        req = CheckArmClearance.Request()
        poly = Polygon()
        x0, x1, y0, y1 = (float(v) for v in region)
        for px, py in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
            pt = Point32()
            pt.x, pt.y, pt.z = px, py, 0.0
            poly.points.append(pt)
        req.region = poly
        req.sides = list(sides)
        try:
            fut = self._clear_cli.call_async(req)
        except Exception:
            return
        fut.add_done_callback(lambda f, rid=request_id, sd=tuple(sides):
                              self._on_clearance(rid, sd, f))

    def _on_clearance(self, request_id, sides, fut) -> None:
        try:
            r = fut.result()
        except Exception:
            return
        if r is None or not r.accepted:
            return   # 拒否のときは結果を出さない（問い合わせの側は待つ）
        from fk_auto.ports import ClearanceResult
        reasons = list(r.unknown_reasons) if r.unknown_reasons else []
        if len(reasons) < len(r.sides):
            reasons += [""] * (len(r.sides) - len(reasons))
        for side, result, unknown_reason in zip(r.sides, r.results, reasons):
            self._clearances.append(ClearanceResult(request_id, side, result, unknown_reason))

    def poll_clearances(self):
        out, self._clearances = self._clearances, []
        return out


class AutoRunner(Node):
    def __init__(self, lift=None, ss=None, arm=None, pre_step=(), ros_ss=False, ros_lift=False,
                 ros_arm=False, arm_ctl=None, estimate_proxy=None, **kwargs):
        """lift・ss: 昇降機・ss の口（渡されなければ None）。pre_step: step の前に now_ms を渡して
        呼ぶ関数（試験で偽の口の時刻を進める）。ros_ss=True なら本物の ss の口 (RosSsPort) を
        作る（ss= が渡されたときはそちらが勝つ。既存の試験は ss=FakeSs(...) のまま使える）。
        ros_lift=True なら本物の昇降機の口 (WsLiftPort) を作る（lift= が渡されたときはそちらが勝つ）。
        ros_arm=True なら本物の腕の制御器の口 (WsArmPort) を作る。
        arm_ctl: 腕の制御器の口（ArmCtlPort。お立会試験の仮の流れ用。渡されなければ None）。
        kwargs: parameter_overrides など。"""
        super().__init__('auto_runner', **kwargs)
        defaults = core.Params()
        for f in dataclasses.fields(core.Params):
            if f.name != 'th_interface_version':
                self.declare_parameter(f.name, getattr(defaults, f.name), _DYN)
        for k, v in _NODE_PARAMS.items():
            self.declare_parameter(k, v, _DYN)

        self._stall_s = self._ms('runner_stall_ms')
        self._pre_step = list(pre_step)
        self._seq = 0
        self._last_run = time.monotonic()   # 状態機械が最後に step を呼び終えた時刻
        self._last_state_key = None
        self._last_layout_key = None
        self._last_results_key = None

        self._th = RosThPort(self)
        if ros_ss and ss is None:
            ss = RosSsPort(self)
        self._lift_port = None
        if ros_lift and lift is None:
            lift = WsLiftPort(
                host=str(self.get_parameter('lift_host').value),
                port=int(self.get_parameter('lift_port').value),
                cmd_period_ms=self.get_parameter('lift_cmd_period_ms').value,
                state_stale_ms=self.get_parameter('lift_state_stale_ms').value,
                lower_speed_mmps=int(self.get_parameter('lift_lower_speed_mmps').value),
                goto_speed_mmps=int(self.get_parameter('lift_goto_speed_mmps').value),
                reconnect_ms=self.get_parameter('lift_reconnect_ms').value)
            self._lift_port = lift
        self._arm_ctl = None
        if ros_arm and arm_ctl is None:
            arm_ctl = WsArmPort(
                host=str(self.get_parameter('arm_ctl_host').value),
                port=int(self.get_parameter('arm_ctl_port').value),
                state_stale_ms=self.get_parameter('witness_arm_stale_ms').value)
            self._arm_ctl = arm_ctl
        self._cp = self._params()
        # WAIVER(demo): W-1 起動時にバイパスの値をログに出す（DetailedDesign-auto.md §2.3）。
        self.get_logger().info(f"mechanism_bypass={self._cp.mechanism_bypass}")
        # WP-AUTO-28: 推定は作業用のスレッドで回し、状態機械は回り続ける（生存確認を止めない）
        self._estimate_proxy = estimate_proxy if estimate_proxy is not None \
            else ThreadEstimateProxy(max_workers=1)
        # WP-AUTO-29: diag_dir があるときだけ調べ物の記録を書く（実機の既定は空＝書かない）
        self._diag = make_diag(self._cp.diag_dir)
        if self._diag is not None:
            self.get_logger().info(f"diag: {self._diag.path}")
        # 自律測定の盤前の作業（DetailedDesign-panel.md §2）。mechanism_bypass が false のとき
        # NoMechanism の代わりに PanelWorker を作る。th の口は PanelWorker 専用にもう 1 本
        # 持つ（WitnessRunner と同じ理由。返事・結果を取る口は使い分けが必要）。盤の引き方は
        # Runner の今の盤の表を読む。
        self._panel_worker = None
        self._panel_halt_seq = 0
        arm_impl = arm
        if arm_impl is None:
            arm_impl = make_arm_port(
                self._cp,
                lambda: RosThPort(self, subscribe_map=False),
                lift, arm_ctl, self._panel_lookup,
                command_id_prefix=_startup_prefix())
            if isinstance(arm_impl, PanelWorker):
                self._panel_worker = arm_impl
                self._th_panel = arm_impl._th
        self.runner = Runner(self._th, lift, ss, arm_impl,
                             self._cp, command_id_prefix=_startup_prefix(),
                             estimate_proxy=self._estimate_proxy, diag=self._diag)
        # WAIVER(demo): W-2 ss が無い間のお立会試験の仮の流れ。同じノードで WitnessRunner を回す。
        # 腕の口が無いときは None のまま（関門が何も通さず、仮の流れは動かない）。
        # th の口は WitnessRunner 専用に もう 1 本持つ。返事・結果を取る口は使い分けが
        # 必要で、同じ口を Runner と分けると Runner の drain が先に結果を吸ってしまう。
        self._th_witness = RosThPort(self, subscribe_map=False)
        self._inbox: "queue.Queue" = queue.Queue()
        self.witness = WitnessRunner(self._th_witness, lift, arm_ctl, runner=self.runner, params=self._cp,
                                     command_id_prefix=_startup_prefix())
        self._web = None
        self._start_witness_web()

        self._hb_pub = self.create_publisher(MeasureHeartbeat, '/measure/heartbeat', QOS_HEARTBEAT)
        self._state_pub = self.create_publisher(AutoState, '/fk/auto/state', QOS_LATCHED)
        self._layout_pub = self.create_publisher(Layout, '/fk/auto/layout', QOS_LATCHED)
        self._results_pub = self.create_publisher(PanelResults, '/fk/auto/results', QOS_LATCHED)
        self.create_service(AutoCommand, '/fk/auto/command', self._on_command)

        self._runner_timer = self.create_timer(self._ms('runner_period_ms'), self._run_state_machine)
        self._hb_timer = self.create_timer(self._ms('heartbeat_period_ms'), self._on_heartbeat_timer)
        self._state_timer = self.create_timer(self._ms('state_period_ms'), self._publish_state)

    def _panel_lookup(self, panel_id):
        """Runner の今の盤の表から盤を引く（PanelWorker の盤の引き方）。"""
        runner = getattr(self, "runner", None)
        if runner is None:
            return None
        return runner._core_panels.get(panel_id)

    def _start_witness_web(self):
        """仮の画面の HTTP を立てる（§4）。HTTP のスレッドは受け箱に積むだけ。"""
        port = int(self.get_parameter('fk_web_port').value)
        if port <= 0:
            return
        host = str(self.get_parameter('fk_web_host').value)
        defaults = {
            # witness_raise_height_mm は無い（DetailedDesign-witness.md §5：既定なし。画面で毎回入れる）
            'witness_range_target_mm': float(self._cp.witness_range_target_mm),
            'witness_lower_max_mm': float(self._cp.witness_lower_max_mm),
            'th_rosbridge_port': int(self.get_parameter('th_rosbridge_port').value),
        }
        limits = {
            'raise_max_mm': float(self._cp.witness_raise_height_max_mm),
            'range_min_mm': 60.0, 'range_max_mm': 400.0,
            'lower_min_mm': 1.0, 'lower_max_mm': 600.0,
        }
        # WAIVER(demo): W-2 本来の画面（fk_web）の代わりの仮の画面
        self._web = start_witness_web(
            host, port, self._inbox, lambda: self.witness.view(), defaults, limits)
        self.get_logger().info(f"witness web: http://{host}:{self._web.port}/")

    def _drain_inbox(self):
        """受け箱の指示を、ROS の実行器の周期で WitnessRunner へ渡す。"""
        while True:
            try:
                item = self._inbox.get_nowait()
            except queue.Empty:
                return
            kind = item[0]
            if kind == "start":
                self.witness.start(item[1], item[2], item[3])
            elif kind == "stop":
                self.witness.stop()
            elif kind == "continue":
                self.witness.continue_()
            elif kind == "abort":
                self.witness.abort()
            elif kind == "stow_confirm":
                self.witness.stow_confirm()

    def _ms(self, name):
        return self.get_parameter(name).value / 1000.0

    def _params(self) -> core.Params:
        d = core.Params()
        kw = {}
        for f in dataclasses.fields(core.Params):
            if f.name == 'th_interface_version':
                continue
            v = self.get_parameter(f.name).value
            default = getattr(d, f.name)
            # bool は int の subclass なので先に見る（int/float の変換に通すと bool が消える）
            if isinstance(default, bool):
                kw[f.name] = bool(v)
            elif isinstance(default, str):
                kw[f.name] = str(v)
            elif isinstance(default, tuple):
                kw[f.name] = tuple(float(x) for x in v)
            elif isinstance(default, int):
                kw[f.name] = int(v)
            else:
                kw[f.name] = float(v)
        return core.Params(**kw)

    # --- 試験用: 状態機械だけを止める／戻す（実行器は動いたまま） ---
    def stop_state_machine(self):
        self._runner_timer.cancel()

    def resume_state_machine(self):
        self._runner_timer.reset()

    # --- 状態機械 ---
    def _run_state_machine(self):
        t = now_ms()
        for fn in self._pre_step:
            fn(t)
        self._drain_inbox()
        self.runner.step(t)             # 例外は握りつぶさない
        if self._panel_worker is not None:
            self._panel_worker.step(t)
            seq = getattr(self._panel_worker, "halt_seq", 0)
            if seq != self._panel_halt_seq:
                self.get_logger().warn(
                    f"PanelWorker stopped: {self._panel_worker.last_halt_reason}")
                self._panel_halt_seq = seq
        self.witness.step(t)
        self._last_run = time.monotonic()   # step を呼び終えてから記録する
        self._publish_if_changed()

    def _on_command(self, request, response):
        # §1.2: WitnessRunner が IDLE でない間は Runner に自律測定を始めさせない
        if request.command == "auto.start" and self.witness.phase != "IDLE":
            response.accepted, response.reject_reason = False, "phase_not_accepting"
            return response
        r = self.runner.command(request.command, list(request.panel_ids), request.arm_confirmed)
        response.accepted, response.reject_reason = r.accepted, r.reject_reason
        self._publish_if_changed()
        return response

    # --- 生存確認 ---
    def _on_heartbeat_timer(self):
        # 状態機械が runner_stall_ms 以内に回っていなければ出さない（th が途絶とみなす）
        if time.monotonic() - self._last_run > self._stall_s:
            return
        msg = MeasureHeartbeat()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.interface_version = TH_INTERFACE_VERSION
        msg.sender = SENDER
        self._seq += 1
        msg.seq = self._seq
        self._hb_pub.publish(msg)

    # --- 出す ---
    def _th_gate_reason(self) -> str:
        """Runner が何も送ろうとしていないあいだも、th の様子が使えないことを画面に出す。"""
        st = self._th.status()
        if st is None or now_ms() - st.read_ms > self._cp.th_status_stale_ms:
            return 'state_unreadable'
        if st.interface_version != TH_INTERFACE_VERSION:
            return 'version_mismatch'
        return ''

    def _build_state(self):
        v = self.runner.get_state()
        m = AutoState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.phase, m.panel_id, m.queue = v.phase, v.panel_id, list(v.queue)
        m.side, m.queue_side = v.side, list(v.queue_side)
        m.halt_reason = v.halt_reason
        m.gate_reason = v.gate_reason or self._th_gate_reason()
        m.lift_at_bottom, m.lift_readable = v.lift_at_bottom, v.lift_readable
        m.arm_stowed, m.mechanism_attached = v.arm_stowed, v.mechanism_attached
        m.mechanism_bypass = v.mechanism_bypass
        m.reentry_required = v.reentry_required
        m.th_mode, m.th_state, m.th_reject_reason = v.th_mode, v.th_state, v.th_reject_reason
        m.goal_kind = v.goal_kind
        return m

    @staticmethod
    def _state_key(m):
        return (m.phase, m.panel_id, tuple(m.queue), m.side, tuple(m.queue_side), m.halt_reason, m.gate_reason,
                m.lift_at_bottom, m.lift_readable, m.arm_stowed, m.mechanism_attached,
                m.mechanism_bypass, m.reentry_required, m.th_mode, m.th_state, m.th_reject_reason,
                m.goal_kind)

    def _publish_state(self):
        m = self._build_state()
        self._last_state_key = self._state_key(m)
        self._state_pub.publish(m)

    def _publish_if_changed(self):
        m = self._build_state()
        key = self._state_key(m)
        if key != self._last_state_key:
            self._last_state_key = key
            self._state_pub.publish(m)
        lv = self.runner.get_layout()
        lkey = (lv.map_instance_id, tuple(lv.panels), tuple(lv.unseen_from_rad),
                tuple(lv.unseen_to_rad), lv.survey_reason)
        if lkey != self._last_layout_key:
            self._last_layout_key = lkey
            lm = Layout()
            lm.header.stamp = self.get_clock().now().to_msg()
            lm.map_instance_id, lm.survey_reason = lv.map_instance_id, lv.survey_reason
            lm.unseen_from_rad, lm.unseen_to_rad = list(lv.unseen_from_rad), list(lv.unseen_to_rad)
            for p in lv.panels:
                pm = Panel()
                for f in dataclasses.fields(p):
                    setattr(pm, f.name, getattr(p, f.name))
                lm.panels.append(pm)
            self._layout_pub.publish(lm)
        res = self.runner.get_results()
        rkey = tuple(res)
        if rkey != self._last_results_key:
            self._last_results_key = rkey
            rm = PanelResults()
            rm.header.stamp = self.get_clock().now().to_msg()
            for r in res:
                prm = PanelResult()
                prm.panel_id, prm.result, prm.reason, prm.side = r.panel_id, r.result, r.reason, r.side
                rm.results.append(prm)
            self._results_pub.publish(rm)


def main(args=None):
    rclpy.init(args=args)
    node = AutoRunner(ros_ss=True, ros_lift=True, ros_arm=True)   # 本番の起動は本物の ss・昇降機・腕の口を使う
    try:
        rclpy.spin(node)   # シングルスレッドの実行器
    except KeyboardInterrupt:
        pass
    finally:
        node._estimate_proxy.shutdown()
        if node._diag is not None:
            node._diag.close()
        if node._lift_port is not None:
            node._lift_port.close()   # 受信スレッドを止める（auto_runner を止めたら止まる）
        if node._arm_ctl is not None:
            node._arm_ctl.close()
        if node._web is not None:
            node._web.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
