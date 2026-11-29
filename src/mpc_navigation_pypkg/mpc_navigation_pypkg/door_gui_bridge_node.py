#!/usr/bin/env python3
"""視線GUI(main.py) と 出入口検出/経路生成サービス をつなぐ中継ノード (単一ファイル)。

  python3 door_gui_bridge_node.py [--ros-args -p udp_port:=12347 -p map_range:=4.0 ...]

door_service_node.py / door_planner_node.py / pointcloud_2d_viewer.py と同じフォルダに置くこと。

GUI(視線入力PC) とは UDP(JSON) でやり取りする。返信は要求元アドレスへ送る。
  GUI -> 本ノード
    {"type": "detect", "seq": n}                              : 出入口候補を検出
    {"type": "plan", "seq": n, "detect_id": k, "rank": r}     : 候補 r までの経路を生成
    {"type": "event", "seq": n, "event": "...", ...}          : 自動走行の開始/終了など (ログ用)
  本ノード -> GUI
    {"type": "detect", "seq", "ok", "detect_id", "candidates": [{rank,width,center,goal_yaw}], "info"}
    {"type": "plan", "seq", "ok", "rank", "reached", "dt", "pe", "ae",
     "steps": [[cmd, n, amount], ...]}
         cmd: "w"=前進 / "a"=その場左旋回(CCW) / "d"=その場右旋回(CW)
         n  : プランナーのステップ数 (dt刻み), amount: 前進なら距離[m]、旋回なら角度[rad](絶対値)
    失敗時は "ok": false と "error": 文字列
    検出・経路生成の後には、俯瞰図(JPEG のバイト列そのまま) も同じ宛先へ送る。
    JSON は '{' で、JPEG は 0xFF 0xD8 で始まるので、受信側は先頭バイトで見分ける。
    自動走行中 (GUIの auto_start ～ auto_end の間) は、オドメトリ (odom_topic) を odom_rate_hz で流す:
    {"type": "odom", "x", "y", "yaw", "t", "age"}   t: オドメトリの header.stamp [s] (差分だけ使う), age: 受信からの経過 [s]
"""

import json
import math
import os
import socket
import threading
import time

import cv2
import numpy as np

from pointcloud_2d_viewer import describe_path, format_path_text, parse_response, render

try:   # 保存用の図 (無ければ GUI と同じ OpenCV の図を保存する)
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure
    from matplotlib.patches import Polygon
    HAVE_MPL = True
except ImportError:
    HAVE_MPL = False

# プランナーの動作ラベル -> GUIのボタン指令
LABEL_TO_CMD = {"前進": "w", "左旋回": "a", "右旋回": "d"}
UDP_MAX = 60000   # 1パケットの上限 (UDPの理論上限 65507 より少し小さく)


def path_to_steps(path, dt):
    """経路(N,3) -> [[cmd, n, amount], ...]。同じ動作の連続は1つにまとめる。静止は捨てる。"""
    if path is None or len(path) < 2:
        return []
    _, groups = describe_path(path, dt)
    steps = []
    for g in groups:
        cmd = LABEL_TO_CMD.get(g["label"])
        if cmd is None:
            continue
        amount = g["dist"] if cmd == "w" else abs(g["dth"])
        if steps and steps[-1][0] == cmd:       # 静止を挟んだ同じ動作もまとめる
            steps[-1][1] += g["n"]
            steps[-1][2] += amount
        else:
            steps.append([cmd, g["n"], amount])
    return [[c, int(n), round(float(a), 5)] for c, n, a in steps]


def encode_jpeg(img, quality):
    """UDP 1パケットに収まるまで画質を下げてJPEG化。"""
    q = int(quality)
    while True:
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, q])
        if ok and (len(buf) <= UDP_MAX or q <= 20):
            return buf.tobytes() if len(buf) <= UDP_MAX else None
        q -= 10


# ----------------------------------------------------------------------
# 保存用の図 (matplotlib)
# ----------------------------------------------------------------------
_FIG_RC = {"font.family": "serif", "font.serif": ["DejaVu Serif"], "mathtext.fontset": "dejavuserif",
           "font.size": 12, "axes.linewidth": 0.8}
_FIG_LOCK = threading.Lock()


def save_plan_figure(base, points, path, cand, footprint, margin=1.5, dpi=200, formats=("png", "pdf"),
                     plot_height=4.0, legend_width=2.6):
    """経路の図を base.<fmt> に保存する。座標は点群フレーム (原点=LiDAR, +x=前方, +y=左)。
    points: (N,2) 点群, path: (M,3) 経路 (x, y, yaw), cand: 選んだ出入口候補。保存したファイルのリストを返す。"""
    path = np.asarray(path, dtype=np.float64)
    p1, p2, ctr, gyaw = np.array(cand["p1"]), np.array(cand["p2"]), np.array(cand["center"]), cand["goal_yaw"]
    fx0, fx1, fhw = footprint
    local = np.array([[fx0, -fhw], [fx1, -fhw], [fx1, fhw], [fx0, fhw]])

    # 表示範囲: 自機・経路・出入口・車体枠を含む範囲 + margin。点群もその範囲だけ描く
    bodies = [np.column_stack((x + math.cos(th) * local[:, 0] - math.sin(th) * local[:, 1],
                               y + math.sin(th) * local[:, 0] + math.cos(th) * local[:, 1]))
              for x, y, th in path]
    key = np.vstack([path[:, :2], p1, p2, ctr + 0.8 * np.array([math.cos(gyaw), math.sin(gyaw)])] + bodies)
    lo, hi = key.min(axis=0) - margin, key.max(axis=0) + margin
    pts = np.empty((0, 2)) if points is None else np.asarray(points)
    if len(pts):
        pts = pts[np.all((pts >= lo) & (pts <= hi), axis=1)]

    # 図の大きさ: 縦横比 1:1 の描画領域 (高さ plot_height [in]) + 右側の凡例
    dw, dh = hi - lo
    plot_w = min(max(plot_height * dw / dh, 2.5), 9.0)
    files = []
    with _FIG_LOCK, matplotlib.rc_context(_FIG_RC):
        fig = Figure(figsize=(plot_w + legend_width + 0.8, plot_height + 0.7), dpi=dpi)
        FigureCanvasAgg(fig)
        ax = fig.add_subplot()
        ax.scatter(pts[:, 0], pts[:, 1], s=2, c="k", lw=0, label="Point cloud", zorder=2)
        for b in bodies:
            ax.add_patch(Polygon(b, closed=True, fill=False, ec="0.72", lw=0.8, zorder=1))
        ax.plot(path[:, 0], path[:, 1], c="tab:blue", lw=2.5, label="Path", zorder=3)
        sx, sy, sth = path[0]
        ax.arrow(sx, sy, 0.3 * math.cos(sth), 0.3 * math.sin(sth), width=0.03, head_width=0.11,
                 head_length=0.1, length_includes_head=True, fc="#009E73", ec="#009E73",
                 label="Robot heading", zorder=5)
        ax.plot([sx], [sy], "x", c="k", ms=12, mew=3, label="Start", zorder=6)
        ax.plot([p1[0], p2[0]], [p1[1], p2[1]], "--", c="red", lw=1.2, zorder=4)
        ax.plot([p1[0], p2[0]], [p1[1], p2[1]], "o", c="red", mec="k", ms=10, lw=0,
                label="Door endpoints", zorder=6)
        ax.plot([ctr[0]], [ctr[1]], "*", c="red", mec="k", ms=18, label="Door center (Goal)", zorder=7)
        ax.arrow(ctr[0], ctr[1], 0.7 * math.cos(gyaw), 0.7 * math.sin(gyaw), width=0.02, head_width=0.14,
                 head_length=0.16, length_includes_head=True, fc="#F5C400", ec="k", lw=0.8,
                 label="Goal direction", zorder=5)
        ax.set_xlim(lo[0], hi[0])
        ax.set_ylim(lo[1], hi[1])
        ax.set_aspect("equal")
        ax.grid(True, alpha=0.3)
        ax.set_xlabel("$x$ [m]")
        ax.set_ylabel("$y$ [m]")
        ax.legend(loc="upper left", bbox_to_anchor=(1.02, 1.0), borderaxespad=0.0, framealpha=0.95)
        fig.tight_layout()
        for fmt in formats:
            fn = f"{base}.{fmt}"
            fig.savefig(fn, format=fmt)
            files.append(fn)
    return files


# ----------------------------------------------------------------------
# 中継ロジック (ROS非依存。サービス呼び出しは関数として外から渡す)
# ----------------------------------------------------------------------
class BridgeCore:
    """call_detect(cb)        : 検出サービスを非同期で呼び、cb(Trigger応答 or None) を呼ぶ
       call_plan(frame_id, goal(x,y,yaw), tol, cb) : cb(経路 (N,3) ndarray or None) を呼ぶ
       send(bytes, addr)      : UDP送信
       log(level, text)       : ログ"""

    def __init__(self, cfg, call_detect, call_plan, send, log):
        self.cfg = dict(cfg)
        self.call_detect, self.call_plan, self.send, self.log = call_detect, call_plan, send, log
        self._lock = threading.Lock()
        self._detect_pending = self._plan_pending = None   # 要求を出した時刻 (なければ None)
        self.detect_id = 0
        self.points, self.cands, self.frame_id = None, [], ""
        self.selected, self.path = None, None
        self._odom = None          # (x, y, yaw, 受信時刻, 計測時刻)
        self._odom_addr = None     # 自動走行中だけ、このGUIへオドメトリを流す

    # ---- オドメトリ (自動走行中にGUIへ流す) ----
    def set_odom(self, x, y, yaw, stamp=None):
        """stamp: オドメトリの計測時刻 [s] (速度推定用)。None なら受信時刻。"""
        now = time.monotonic()
        with self._lock:
            self._odom = (float(x), float(y), float(yaw), now, now if stamp is None else float(stamp))

    def odom_tick(self):
        """タイマーから周期的に呼ぶ。自動走行中なら最新のオドメトリをGUIへ送る。"""
        with self._lock:
            addr, od = self._odom_addr, self._odom
        if addr is None or od is None:
            return
        x, y, yaw, t_rx, stamp = od
        self.send(json.dumps({"type": "odom", "x": round(x, 4), "y": round(y, 4), "yaw": round(yaw, 5),
                              "t": round(stamp, 4), "age": round(time.monotonic() - t_rx, 3)}).encode("utf-8"), addr)

    # ---- 受信 ----
    def handle_packet(self, data, addr):
        try:
            req = json.loads(data.decode("utf-8"))
            kind = req.get("type")
        except (UnicodeDecodeError, json.JSONDecodeError, AttributeError):
            self.log("warn", f"不正なパケット from {addr}")
            return
        if kind == "detect":
            self._detect(req, addr)
        elif kind == "plan":
            self._plan(req, addr)
        elif kind == "event":
            ev = req.get("event")
            with self._lock:
                if ev == "auto_start":
                    self._odom_addr = addr
                elif ev == "auto_end":
                    self._odom_addr = None
            self.log("info", f"GUI event: {json.dumps(req, ensure_ascii=False)}")
        else:
            self._reply(addr, {"type": kind, "seq": req.get("seq"), "ok": False,
                               "error": f"未知の要求: {kind}"})

    def _busy(self, t_req, timeout):
        return t_req is not None and time.monotonic() - t_req < timeout

    # ---- 検出 ----
    def _detect(self, req, addr):
        seq = req.get("seq")
        with self._lock:
            if self._busy(self._detect_pending, self.cfg["detect_timeout_sec"]) or \
                    self._busy(self._plan_pending, self.cfg["plan_timeout_sec"]):
                self._reply(addr, {"type": "detect", "seq": seq, "ok": False, "error": "処理中です"})
                return
            self._detect_pending = time.monotonic()
        self.call_detect(lambda res: self._on_detect(res, addr, seq))

    def _on_detect(self, res, addr, seq):
        with self._lock:
            self._detect_pending = None
        if res is None:
            self._reply(addr, {"type": "detect", "seq": seq, "ok": False,
                               "error": "検出サービスに接続できません (door_service_node は起動していますか)"})
            return
        pts, cands, info, frame_id = parse_response(res)
        with self._lock:
            self.detect_id += 1
            if pts is not None:
                self.points, self.frame_id = pts, frame_id
            self.cands, self.selected, self.path = cands, None, None
            did = self.detect_id
        ok = pts is not None and len(cands) > 0
        out = {"type": "detect", "seq": seq, "ok": ok, "detect_id": did, "info": info[0] if info else "",
               "candidates": [{"rank": c["rank"], "width": round(c["width"], 3),
                               "center": [round(v, 3) for v in c["center"]],
                               "goal_yaw": round(c["goal_yaw"], 4)} for c in cands]}
        if not ok:
            out["error"] = info[0] if info else "候補なし"
        self.log("info", f"detect #{did}: {len(cands)} 件")
        self._reply(addr, out)
        self._send_map(addr)

    # ---- 経路生成 ----
    def _plan(self, req, addr):
        seq, rank = req.get("seq"), req.get("rank")
        base = {"type": "plan", "seq": seq, "rank": rank, "ok": False}
        with self._lock:
            if req.get("detect_id") != self.detect_id:
                self._reply(addr, {**base, "error": "検出結果が古いです。もう一度検出してください"})
                return
            cand = next((c for c in self.cands if c["rank"] == rank), None)
            if cand is None:
                self._reply(addr, {**base, "error": f"候補 {rank} がありません"})
                return
            if self._busy(self._plan_pending, self.cfg["plan_timeout_sec"]):
                self._reply(addr, {**base, "error": "経路生成中です"})
                return
            self._plan_pending = time.monotonic()
            self.selected, self.path = rank, None
            did, frame_id = self.detect_id, self.frame_id
        goal = (float(cand["center"][0]), float(cand["center"][1]), float(cand["goal_yaw"]))
        t0 = time.monotonic()
        self.call_plan(frame_id, goal, self.cfg["position_tolerance"],
                       lambda path: self._on_plan(path, addr, seq, rank, did, cand, goal, t0))
        self._send_map(addr)   # 選択中の候補を強調した図を先に返す

    def _on_plan(self, path, addr, seq, rank, did, cand, goal, t0):
        with self._lock:
            self._plan_pending = None
        base = {"type": "plan", "seq": seq, "rank": rank, "ok": False}
        if path is None or len(path) == 0:
            self._reply(addr, {**base, "error": "経路が見つかりません (plannerのログを確認)"})
            return
        path = np.asarray(path, dtype=np.float64)
        dt = float(self.cfg["dt"])
        pe = math.hypot(path[-1, 0] - goal[0], path[-1, 1] - goal[1])
        ae = abs(math.atan2(math.sin(path[-1, 2] - goal[2]), math.cos(path[-1, 2] - goal[2])))
        reached = pe <= self.cfg["position_tolerance"] and ae <= math.radians(self.cfg["angle_tolerance_deg"])
        steps = path_to_steps(path, dt)
        with self._lock:
            if did != self.detect_id:   # 計画中に再検出された
                self._reply(addr, {**base, "error": "計画中に再検出されたため破棄しました"})
                return
            self.path = path
        ms = (time.monotonic() - t0) * 1000.0
        ok = bool(steps) and (reached or bool(self.cfg["allow_partial"]))
        out = {**base, "ok": ok, "reached": bool(reached), "dt": dt, "steps": steps,
               "pe": round(pe, 3), "ae": round(ae, 4), "plan_ms": round(ms)}
        if not ok:
            out["error"] = "経路がゴールに届いていません" if steps else "動作のない経路です"
        self.log("info", f"plan #{did} rank {rank}: {'到達' if reached else '未到達'} "
                         f"{len(path) - 1} steps -> {steps}  ({ms:.0f} ms)")
        self._reply(addr, out)
        self._send_map(addr)
        if self.cfg["save_dir"]:
            self._save(path, cand, goal, reached, pe, ae)

    # ---- 出力 ----
    def _reply(self, addr, obj):
        self.send(json.dumps(obj, ensure_ascii=False, separators=(",", ":")).encode("utf-8"), addr)

    def render_map(self):
        c = self.cfg
        with self._lock:
            points, cands, selected, path = self.points, list(self.cands), self.selected, self.path
        if selected is not None:   # 選択後は選択した候補だけ描く
            cands = [x for x in cands if x["rank"] == selected]
        # 候補は色で区別する (番号は描かない)
        return render(points, cands, c["map_size"], c["map_range"], c["point_size"], {}, {},
                      selected_rank=selected, path=path, footprint=c["footprint"], show_buttons=False)

    def _send_map(self, addr):
        try:
            jpg = encode_jpeg(self.render_map(), self.cfg["jpeg_quality"])
            if jpg is None:
                self.log("warn", "俯瞰図が大きすぎて送れません (map_size を小さく)")
                return
            self.send(jpg, addr)
        except Exception as e:
            self.log("error", f"俯瞰図の送信に失敗: {e!r}")

    def _save(self, path, cand, goal, reached, pe, ae):
        """経路の図 (matplotlib: png/pdf) と手順TEXTを保存。描画は別スレッドで行い、応答を待たせない。"""
        with self._lock:
            points = self.points
            frame_id = self.frame_id
        threading.Thread(target=self._save_worker, daemon=True,
                         args=(path, cand, goal, reached, pe, ae, points, frame_id)).start()

    def _save_worker(self, path, cand, goal, reached, pe, ae, points, frame_id):
        c = self.cfg
        try:
            os.makedirs(c["save_dir"], exist_ok=True)
            stamp = time.strftime("%Y%m%d_%H%M%S")
            base = os.path.join(c["save_dir"], f"auto_door{cand['rank']}_{stamp}")
            res = dict(path=path, goal=goal, cand=cand, reached=reached, pe=pe, ae=ae, frame_id=frame_id)
            text = format_path_text(res, float(c["dt"]),
                                    (c["position_tolerance"], math.radians(c["angle_tolerance_deg"])),
                                    time.strftime("%Y-%m-%d %H:%M:%S"))
            with open(base + ".txt", "w", encoding="utf-8") as f:
                f.write(text)
            if HAVE_MPL:
                files = save_plan_figure(base, points, path, cand, c["footprint"],
                                         margin=float(c.get("fig_margin", 1.5)), dpi=int(c.get("fig_dpi", 200)),
                                         formats=tuple(f.strip() for f in str(c.get("fig_formats", "png,pdf")).split(",")
                                                       if f.strip()))
            else:
                cv2.imwrite(base + ".png", self.render_map())
                files = [base + ".png"]
                self.log("warn", "matplotlib が無いため、GUIと同じ図を保存しました")
            self.log("info", f"saved {', '.join(files)}, {base}.txt")
        except Exception as e:
            self.log("warn", f"経路の保存に失敗: {e!r}")


def udp_loop(sock, core, alive):
    while alive():
        try:
            data, addr = sock.recvfrom(65536)
        except socket.timeout:
            continue
        except OSError:
            break
        core.handle_packet(data, addr)


# ----------------------------------------------------------------------
# ROS2 ノード
# ----------------------------------------------------------------------
def _make_node_class():
    import rclpy  # noqa: F401  (ROS2 の初期化前に読み込んでおく)
    from geometry_msgs.msg import Pose
    from nav_msgs.srv import GetPlan
    from rclpy.node import Node
    from std_srvs.srv import Trigger
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data

    class DoorGuiBridgeNode(Node):
        def __init__(self):
            super().__init__("door_gui_bridge")
            for name, default in [
                ("udp_port", 12347),
                ("service_name", "detect_doors"), ("plan_service_name", "plan_path"),
                ("detect_timeout_sec", 5.0), ("plan_timeout_sec", 30.0),
                ("position_tolerance", 0.15), ("angle_tolerance_deg", 10.0),   # プランナーと揃える
                ("dt", 0.5),                                                   # プランナーと揃える
                ("robot_x_min", 0.0), ("robot_x_max", 0.9), ("robot_half_width", 0.275),
                ("allow_partial", False),     # ゴールに届かない経路でも走行を許可するか
                ("map_range", 4.0), ("map_size", 480), ("point_size", 2), ("jpeg_quality", 80),
                ("save_dir", "./output"),     # 生成した経路の図+手順TEXT ("" で保存しない)
                ("fig_formats", "png,pdf"), ("fig_dpi", 200),   # 保存する図 (matplotlib) の形式と解像度
                ("fig_margin", 1.5),          # 図の表示範囲: 経路・出入口の周り [m]
                ("odom_topic", "/whill/odom"), ("odom_rate_hz", 20.0),
            ]:
                self.declare_parameter(name, default)
            p = lambda n: self.get_parameter(n).value  # noqa: E731  (パラメータ値を取り出す短縮形)
            cfg = {n: p(n) for n in ["detect_timeout_sec", "plan_timeout_sec", "position_tolerance",
                                     "angle_tolerance_deg", "dt", "allow_partial", "map_range",
                                     "map_size", "point_size", "jpeg_quality", "save_dir",
                                     "fig_formats", "fig_dpi", "fig_margin"]}
            cfg["footprint"] = (float(p("robot_x_min")), float(p("robot_x_max")), float(p("robot_half_width")))
            cfg["map_size"], cfg["point_size"] = int(cfg["map_size"]), int(cfg["point_size"])

            self.detect_client = self.create_client(Trigger, p("service_name"))
            self.plan_client = self.create_client(GetPlan, p("plan_service_name"))
            self._Pose, self._GetPlan, self._Trigger = Pose, GetPlan, Trigger

            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.bind(("0.0.0.0", int(p("udp_port"))))
            self.sock.settimeout(0.5)
            self.core = BridgeCore(cfg, self._call_detect, self._call_plan, self._send, self._log)
            # オドメトリ: 自動走行中に odom_rate_hz でGUIへ流す (QoSはbest effortで受ける: どちらの発行側とも互換)
            self.create_subscription(Odometry, p("odom_topic"), self._on_odom, qos_profile_sensor_data)
            self.create_timer(1.0 / float(p("odom_rate_hz")), self.core.odom_tick)
            self._alive = True
            threading.Thread(target=udp_loop, args=(self.sock, self.core, lambda: self._alive),
                             daemon=True).start()
            self.get_logger().info(f"UDP {p('udp_port')} で GUI を待ち受け中")

        def _log(self, level, text):
            getattr(self.get_logger(), level)(text)

        def _send(self, data, addr):
            try:
                self.sock.sendto(data, addr)
            except OSError as e:
                self.get_logger().warn(f"UDP送信失敗 {addr}: {e!r}")

        def _on_odom(self, msg):
            q = msg.pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.core.set_odom(msg.pose.pose.position.x, msg.pose.pose.position.y, yaw, st if st > 0 else None)

        def _call_detect(self, cb):
            if not self.detect_client.service_is_ready():
                cb(None)
                return
            fut = self.detect_client.call_async(self._Trigger.Request())
            fut.add_done_callback(lambda f: cb(f.result() if f.exception() is None else None))

        def _call_plan(self, frame_id, goal, tol, cb):
            if not self.plan_client.service_is_ready():
                self.get_logger().warn("plan_path サービスがありません (door_planner_node は起動していますか)")
                cb(None)
                return
            gx, gy, gyaw = goal
            req = self._GetPlan.Request()
            req.start.header.frame_id = req.goal.header.frame_id = frame_id
            req.start.pose = self._Pose()
            req.start.pose.orientation.w = 1.0          # 現在位置 = 点群フレーム原点
            req.goal.pose.position.x, req.goal.pose.position.y = float(gx), float(gy)
            req.goal.pose.orientation.z, req.goal.pose.orientation.w = math.sin(gyaw / 2), math.cos(gyaw / 2)
            req.tolerance = float(tol)

            def done(f):
                if f.exception() is not None:
                    cb(None)
                    return
                poses = f.result().plan.poses
                cb(np.array([[ps.pose.position.x, ps.pose.position.y,
                              math.atan2(2 * ps.pose.orientation.w * ps.pose.orientation.z,
                                         1 - 2 * ps.pose.orientation.z ** 2)] for ps in poses])
                   if poses else None)
            self.plan_client.call_async(req).add_done_callback(done)

        def destroy_node(self):
            self._alive = False
            try:
                self.sock.close()
            except OSError:
                pass
            super().destroy_node()

    return DoorGuiBridgeNode


def main(args=None):
    import rclpy
    rclpy.init(args=args)
    node = _make_node_class()()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
