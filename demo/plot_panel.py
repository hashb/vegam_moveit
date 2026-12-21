#!/usr/bin/env python3
"""Frameless PyQt5 + Matplotlib side panel synced live to /joint_states.

Pre-renders four stacked plots (Position, Velocity, Acceleration, Jerk) once
per move, then paints a 60 Hz vertical cursor line and per-joint dots directly
from the robot's /joint_states so RViz and the profile share the exact same
screen-capture frame with zero clock drift.
"""
import json
import os
import signal
import sys
import threading

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.ticker import MaxNLocator
import numpy as np

from PyQt5.QtCore import QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QImage, QPainter, QPen, QPixmap
from PyQt5.QtWidgets import QApplication, QWidget

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String

PLOT_X = int(os.environ.get("DEMO_PLOT_X", "940"))
PLOT_Y = int(os.environ.get("DEMO_PLOT_Y", "0"))
PLOT_W = int(os.environ.get("DEMO_PLOT_W", "660"))
PLOT_H = int(os.environ.get("DEMO_PLOT_H", "900"))
HEADER_H = 68

BG_COLOR = "#181a1f"
AXES_BG = "#1e2026"
DIVIDER_COLOR = "#323539"
GRID_COLOR = "#2b2e36"
ZERO_COLOR = "#454954"
TEXT_PRIMARY = "#eef0f4"
TEXT_MUTED = "#9ca3af"
TIME_COLOR = "#67e8f9"

# Exact 7-joint dark-theme palette from docs/style.css.
JOINT_COLORS = [
    "#338ced",
    "#e76624",
    "#00a888",
    "#d28e05",
    "#e24d8b",
    "#0aac23",
    "#9887ef",
]

PANELS = [
    ("q", "Position (rad)"),
    ("qd", "Velocity (rad/s)"),
    ("qdd", "Acceleration (rad/s²)"),
    ("qddd", "Jerk (rad/s³)"),
]


def compute_jerk(t, qdd):
    """Forward differences of acceleration samples; last sample repeats."""
    if len(t) < 2:
        return np.zeros_like(qdd)
    dt = np.diff(t)
    dt = np.where(dt > 1e-9, dt, 1e-9)[:, None]
    j = np.diff(qdd, axis=0) / dt
    return np.vstack([j, j[-1:]])


def nice_limit_label(val):
    return str(int(round(val))) if abs(val - round(val)) < 1e-6 else f"{val:g}"


def render_figure(width, height, traj=None):
    """Render the 4 stacked subplots into a QPixmap and return axis geometry."""
    dpi = 100
    fig = plt.figure(figsize=(width / dpi, height / dpi), dpi=dpi, facecolor=BG_COLOR)
    canvas = FigureCanvasAgg(fig)
    axes = fig.subplots(4, 1, sharex=True)
    fig.subplots_adjust(left=0.125, right=0.965, top=0.955, bottom=0.075, hspace=0.24)

    t = None
    series = {}
    t_max = 1.0
    max_jerk = None
    if traj is not None:
        t = traj["t"]
        t_max = float(t[-1]) if len(t) else 1.0
        if t_max <= 1e-6:
            t_max = 1.0
        series = {
            "q": traj["q"],
            "qd": traj["qd"],
            "qdd": traj["qdd"],
            "qddd": traj["qddd"],
        }
        max_jerk = traj.get("max_jerk")

    for idx, (ax, (key, label)) in enumerate(zip(axes, PANELS)):
        ax.set_facecolor(AXES_BG)
        ax.grid(True, axis="y", color=GRID_COLOR, linewidth=0.8)
        ax.grid(True, axis="x", color=GRID_COLOR, linewidth=0.6, alpha=0.6)
        ax.set_axisbelow(True)
        for spine in ("top", "right"):
            ax.spines[spine].set_visible(False)
        for spine in ("left", "bottom"):
            ax.spines[spine].set_color(DIVIDER_COLOR)
            ax.spines[spine].set_linewidth(0.9)

        ax.axhline(0.0, color=ZERO_COLOR, linewidth=0.9, zorder=1)
        ax.set_title(
            label,
            loc="left",
            fontsize=10.5,
            fontweight="semibold",
            color=TEXT_PRIMARY,
            pad=5,
        )
        ax.tick_params(axis="y", colors=TEXT_MUTED, labelsize=8.8, length=3, pad=4)
        ax.yaxis.set_major_locator(MaxNLocator(nbins=4))
        ax.set_xlim(0.0, t_max)

        if idx < 3:
            ax.tick_params(axis="x", which="both", bottom=False, labelbottom=False)
        else:
            ax.tick_params(axis="x", colors=TEXT_MUTED, labelsize=9.0, length=3, pad=4)
            ax.set_xlabel("Time (s)", fontsize=9.5, color=TEXT_MUTED, labelpad=4)
            ax.xaxis.set_major_locator(MaxNLocator(nbins=6))

        if traj is None:
            if key == "qddd":
                ax.set_ylim(-60.0, 60.0)
            else:
                ax.set_ylim(-1.0, 1.0)
            continue

        arr = series[key]
        lo = float(np.min(arr))
        hi = float(np.max(arr))
        if key == "qddd" and max_jerk:
            mj = float(max_jerk)
            lo = min(lo, -mj)
            hi = max(hi, mj)
            ax.axhline(mj, color="#9ca3af", linestyle=(0, (5, 4)), linewidth=1.0, zorder=2)
            ax.axhline(-mj, color="#9ca3af", linestyle=(0, (5, 4)), linewidth=1.0, zorder=2)

        span = hi - lo
        if span < 1e-6:
            lo -= 0.5
            hi += 0.5
            pad = 0.0
        else:
            pad = 0.10 * span
        ax.set_ylim(lo - pad, hi + pad)

        if key == "qddd" and max_jerk:
            mj = float(max_jerk)
            ax.text(
                t_max,
                mj + 0.02 * (hi - lo + 2 * pad),
                f"limit ±{nice_limit_label(mj)}",
                ha="right",
                va="bottom",
                fontsize=8.2,
                color=TEXT_MUTED,
            )

        n_joints = arr.shape[1]
        for j in range(n_joints):
            color = JOINT_COLORS[j % len(JOINT_COLORS)]
            ax.plot(t, arr[:, j], color=color, linewidth=1.65, solid_capstyle="round", zorder=3)

    canvas.draw()
    buf = np.asarray(canvas.buffer_rgba())
    img_h, img_w = buf.shape[0], buf.shape[1]
    raw = buf.tobytes()
    qimg = QImage(raw, img_w, img_h, img_w * 4, QImage.Format_RGBA8888).copy()
    pixmap = QPixmap.fromImage(qimg)

    geom = []
    for ax, (key, _label) in zip(axes, PANELS):
        xlim = ax.get_xlim()
        ylim = ax.get_ylim()
        p_bl = ax.transData.transform((xlim[0], ylim[0]))
        p_tr = ax.transData.transform((xlim[1], ylim[1]))
        qx0 = float(p_bl[0])
        qx1 = float(p_tr[0])
        # Matplotlib display Y=0 is at bottom; Qt Y=0 is at top below header.
        qy_bot = HEADER_H + float(img_h - p_bl[1])
        qy_top = HEADER_H + float(img_h - p_tr[1])
        geom.append(
            {
                "key": key,
                "qx0": qx0,
                "qx1": qx1,
                "qy_top": qy_top,
                "qy_bot": qy_bot,
                "ylo": float(ylim[0]),
                "yhi": float(ylim[1]),
            }
        )

    plt.close(fig)
    return pixmap, geom


class SharedState:
    def __init__(self):
        self.lock = threading.Lock()
        self.traj = None
        self.traj_version = 0
        self.exec_state = "idle"
        self.seq = -1
        self.q_latest = {}
        self.t_curr = 0.0
        self.last_idx = 0

    def set_trajectory(self, data):
        t = np.asarray(data["t"], dtype=np.float64)
        q = np.asarray(data["q"], dtype=np.float64)
        qd = np.asarray(data["qd"], dtype=np.float64)
        qdd = np.asarray(data["qdd"], dtype=np.float64)
        qddd = compute_jerk(t, qdd)
        traj = {
            "seq": int(data.get("seq", 0)),
            "name": data.get("name", ""),
            "joint_names": list(data["joint_names"]),
            "max_jerk": data.get("max_jerk"),
            "t": t,
            "q": q,
            "qd": qd,
            "qdd": qdd,
            "qddd": qddd,
            "duration": float(t[-1]) if len(t) else 0.0,
        }
        with self.lock:
            self.traj = traj
            self.seq = traj["seq"]
            self.traj_version += 1
            self.exec_state = "planned"
            self.t_curr = 0.0
            self.last_idx = 0

    def set_exec_state(self, data):
        seq = int(data.get("seq", -1))
        state = data.get("state", "idle")
        with self.lock:
            if seq != self.seq:
                return
            self.exec_state = state
            if state == "planned":
                self.t_curr = 0.0
                self.last_idx = 0
            elif state == "done" and self.traj is not None:
                self.t_curr = self.traj["duration"]
                self.last_idx = max(0, len(self.traj["t"]) - 1)

    def update_joint_states(self, names, positions):
        with self.lock:
            for n, p in zip(names, positions):
                self.q_latest[n] = float(p)
            if self.traj is None or self.exec_state != "executing":
                return
            self._advance_cursor_locked()

    def _advance_cursor_locked(self):
        traj = self.traj
        jnames = traj["joint_names"]
        if not all(n in self.q_latest for n in jnames):
            return
        t_arr = traj["t"]
        q_arr = traj["q"]
        n_pts = len(t_arr)
        if n_pts == 0:
            return
        if n_pts == 1:
            self.t_curr = float(t_arr[0])
            self.last_idx = 0
            return

        q_curr = np.array([self.q_latest[n] for n in jnames], dtype=np.float64)
        lo = self.last_idx
        hi = min(n_pts - 1, lo + 125)
        window = q_arr[lo : hi + 1]
        diffs = window - q_curr
        d2 = np.einsum("ij,ij->i", diffs, diffs)
        k = lo + int(np.argmin(d2))

        def project_segment(a, b):
            seg = q_arr[b] - q_arr[a]
            denom = float(np.dot(seg, seg))
            if denom < 1e-12:
                return 0.0, float(np.dot(q_curr - q_arr[a], q_curr - q_arr[a]))
            u = float(np.clip(np.dot(q_curr - q_arr[a], seg) / denom, 0.0, 1.0))
            pt = q_arr[a] + u * seg
            err = float(np.dot(q_curr - pt, q_curr - pt))
            return u, err

        best_t = float(t_arr[k])
        best_err = float(np.dot(q_curr - q_arr[k], q_curr - q_arr[k]))
        if k + 1 < n_pts:
            u, err = project_segment(k, k + 1)
            if err <= best_err:
                best_err = err
                best_t = float(t_arr[k] + u * (t_arr[k + 1] - t_arr[k]))
        if k - 1 >= lo:
            u, err = project_segment(k - 1, k)
            if err < best_err:
                best_t = float(t_arr[k - 1] + u * (t_arr[k] - t_arr[k - 1]))

        t_max = float(t_arr[-1])
        best_t = max(0.0, min(t_max, best_t))
        self.t_curr = max(self.t_curr, best_t)
        self.last_idx = max(self.last_idx, k)


class PlotBridgeNode(Node):
    def __init__(self, state):
        super().__init__("vegam_plot_panel")
        self.state = state
        latched = QoSProfile(
            depth=5,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(String, "/demo/active_trajectory", self._on_traj, latched)
        self.create_subscription(String, "/demo/exec_state", self._on_exec, latched)
        self.create_subscription(JointState, "/joint_states", self._on_js, 20)

    def _on_traj(self, msg):
        try:
            self.state.set_trajectory(json.loads(msg.data))
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"bad active_trajectory message: {exc}")

    def _on_exec(self, msg):
        try:
            self.state.set_exec_state(json.loads(msg.data))
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"bad exec_state message: {exc}")

    def _on_js(self, msg):
        self.state.update_joint_states(msg.name, msg.position)


class ProfilePanelWindow(QWidget):
    def __init__(self, state):
        super().__init__()
        self.state = state
        self.setWindowTitle("VegamProfilePanel")
        self.setWindowFlags(Qt.FramelessWindowHint)
        self.setGeometry(PLOT_X, PLOT_Y, PLOT_W, PLOT_H)
        self.setFixedSize(PLOT_W, PLOT_H)
        self.setAttribute(Qt.WA_OpaquePaintEvent, True)

        self._rendered_version = -1
        self._pixmap, self._geom = render_figure(PLOT_W, PLOT_H - HEADER_H, None)
        self._active_traj = None
        self._t_curr = 0.0

        self._title_font = QFont("DejaVu Sans", 14, QFont.Bold)
        self._time_font = QFont("DejaVu Sans Mono", 12, QFont.Bold)
        self._legend_font = QFont("DejaVu Sans", 9)

        self._timer = QTimer(self)
        self._timer.timeout.connect(self._tick)
        self._timer.start(16)  # ~60 Hz

    def _tick(self):
        with self.state.lock:
            ver = self.state.traj_version
            traj = self.state.traj
            t_curr = self.state.t_curr

        if ver != self._rendered_version and traj is not None:
            self._pixmap, self._geom = render_figure(PLOT_W, PLOT_H - HEADER_H, traj)
            self._active_traj = traj
            self._rendered_version = ver

        self._t_curr = t_curr
        self.update()

    def paintEvent(self, _event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        p.fillRect(self.rect(), QColor(BG_COLOR))

        # Cached Matplotlib subplots
        p.drawPixmap(0, HEADER_H, self._pixmap)

        traj = self._active_traj
        t_curr = self._t_curr

        # Header
        p.setPen(QColor(TEXT_PRIMARY))
        p.setFont(self._title_font)
        if traj is not None:
            title_text = traj["name"]
            t_max = max(traj["duration"], 1e-6)
            time_text = f"t = {t_curr:.2f} / {traj['duration']:.2f} s"
        else:
            title_text = "Waiting for trajectory..."
            t_max = 1.0
            time_text = "t = 0.00 / 0.00 s"

        p.drawText(QRectF(20, 10, PLOT_W - 220, 28), Qt.AlignLeft | Qt.AlignVCenter, title_text)

        p.setPen(QColor(TIME_COLOR))
        p.setFont(self._time_font)
        p.drawText(QRectF(PLOT_W - 210, 10, 190, 28), Qt.AlignRight | Qt.AlignVCenter, time_text)

        # Compact single-row J1..J7 legend
        p.setFont(self._legend_font)
        lx = 22.0
        ly = 50.0
        jnames = traj["joint_names"] if traj is not None else [f"panda_joint{i}" for i in range(1, 8)]
        for j, jname in enumerate(jnames):
            label = jname.replace("panda_joint", "J")
            color = QColor(JOINT_COLORS[j % len(JOINT_COLORS)])
            p.setPen(Qt.NoPen)
            p.setBrush(color)
            p.drawRoundedRect(QRectF(lx, ly - 2.0, 14.0, 4.0), 1.5, 1.5)
            p.setPen(QColor(TEXT_MUTED))
            p.drawText(QRectF(lx + 19.0, ly - 9.0, 28.0, 18.0), Qt.AlignLeft | Qt.AlignVCenter, label)
            lx += 54.0

        # Live vertical cursor + dots + future dim veil
        if traj is not None and len(traj["t"]) >= 1:
            t_arr = traj["t"]
            frac = max(0.0, min(1.0, t_curr / t_max))
            n_joints = traj["q"].shape[1]
            hi_idx = int(np.searchsorted(t_arr, t_curr, side="right"))
            if hi_idx <= 0:
                i0, i1, alpha = 0, 0, 0.0
            elif hi_idx >= len(t_arr):
                i0, i1, alpha = len(t_arr) - 1, len(t_arr) - 1, 0.0
            else:
                i0, i1 = hi_idx - 1, hi_idx
                dt = float(t_arr[i1] - t_arr[i0])
                alpha = (t_curr - float(t_arr[i0])) / dt if dt > 1e-9 else 0.0

            outline_pen = QPen(QColor(BG_COLOR), 1.2)
            halo_pen = QPen(QColor(0, 0, 0, 120), 4.0)
            line_pen = QPen(QColor(255, 255, 255, 235), 2.0)

            for g in self._geom:
                qx0, qx1 = g["qx0"], g["qx1"]
                qy_top, qy_bot = g["qy_top"], g["qy_bot"]
                ylo, yhi = g["ylo"], g["yhi"]
                cx = qx0 + frac * (qx1 - qx0)

                # Subtle future-region veil
                if cx < qx1:
                    p.fillRect(QRectF(cx, qy_top, qx1 - cx, qy_bot - qy_top), QColor(15, 17, 22, 42))

                # Vertical cursor line (halo + crisp white core)
                p.setPen(halo_pen)
                p.drawLine(int(round(cx)), int(round(qy_top)), int(round(cx)), int(round(qy_bot)))
                p.setPen(line_pen)
                p.drawLine(int(round(cx)), int(round(qy_top)), int(round(cx)), int(round(qy_bot)))

                # Interpolated per-joint dots on cursor line
                arr = traj[g["key"]]
                yspan = yhi - ylo
                if yspan <= 1e-12:
                    continue
                vals = arr[i0] if i0 == i1 else arr[i0] + alpha * (arr[i1] - arr[i0])
                p.save()
                p.setClipRect(QRectF(qx0 - 4, qy_top - 4, (qx1 - qx0) + 8, (qy_bot - qy_top) + 8))
                p.setPen(outline_pen)
                for j in range(n_joints):
                    v = float(vals[j])
                    cy = qy_bot - ((v - ylo) / yspan) * (qy_bot - qy_top)
                    p.setBrush(QColor(JOINT_COLORS[j % len(JOINT_COLORS)]))
                    p.drawEllipse(QRectF(cx - 3.2, cy - 3.2, 6.4, 6.4))
                p.restore()

        # Subtle 1 px divider between RViz and plot panel
        p.setPen(QPen(QColor(DIVIDER_COLOR), 1.0))
        p.drawLine(0, 0, 0, self.height())
        p.end()


def main():
    rclpy.init()
    state = SharedState()
    node = PlotBridgeNode(state)

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    app = QApplication(sys.argv)
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    signal.signal(signal.SIGTERM, lambda *_: app.quit())

    win = ProfilePanelWindow(state)
    win.show()
    # Keep Qt event loop responsive to Python signals.
    sig_timer = QTimer()
    sig_timer.start(200)
    sig_timer.timeout.connect(lambda: None)

    rc = app.exec_()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(rc)


if __name__ == "__main__":
    main()
