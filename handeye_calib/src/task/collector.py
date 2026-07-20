"""样本采集 + Rich UI。

状态机: 实时显示 → (Enter) 采集 → (d) 撤销 → (q) 求解
"""
from __future__ import annotations

import os
import select
import sys
import termios
import threading
import time
import tty
from typing import Any

import cv2
import numpy as np

try:
    from rich.console import Console
    from rich.layout import Layout
    from rich.live import Live
    from rich.panel import Panel
    from rich.table import Table
    from rich.text import Text
except ImportError:
    print("pip install rich", file=sys.stderr)
    raise

from .schema import Sample


def _euler_from_quat_wxyz(q_wxyz: list[float]) -> list[float]:
    w, x, y, z = q_wxyz
    roll = np.arctan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = np.arcsin(2.0 * (w * y - z * x))
    yaw = np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return [float(roll), float(pitch), float(yaw)]


def _pose_table(title: str, pos: list[float], quat_wxyz: list[float], extra: str = "") -> Table:
    t = Table(title=title, expand=True, show_header=False, border_style="dim")
    t.add_column("key", style="cyan", width=12)
    t.add_column("value", style="white")
    t.add_row("Position", f"[{pos[0]:+.6f}, {pos[1]:+.6f}, {pos[2]:+.6f}]")
    t.add_row("Quat wxyz", f"[{quat_wxyz[0]:+.6f}, {quat_wxyz[1]:+.6f}, {quat_wxyz[2]:+.6f}, {quat_wxyz[3]:+.6f}]")
    rpy = _euler_from_quat_wxyz(quat_wxyz)
    t.add_row("RPY (rad)", f"[{rpy[0]:+.4f}, {rpy[1]:+.4f}, {rpy[2]:+.4f}]")
    t.add_row("RPY (deg)", f"[{np.degrees(rpy[0]):+.2f}, {np.degrees(rpy[1]):+.2f}, {np.degrees(rpy[2]):+.2f}]")
    if extra:
        t.add_row("", extra)
    return t


class CollectState:
    """采集状态（线程安全）。"""

    def __init__(self, min_samples: int = 3) -> None:
        self.lock = threading.Lock()
        self.min_samples = min_samples

        # 实时位姿
        self.tcp: dict | None = None
        self.tcp_error: str | None = None
        self.aruco: dict | None = None
        self.aruco_error: str | None = None

        # 采样
        self.samples: list[Sample] = []

        # 控制
        self.running = True
        self.solved = False
        self.status = "就绪"


class Collector:
    """交互式采集器。"""

    def __init__(self, camera, robot, config: dict[str, Any]) -> None:
        self.camera = camera
        self.robot = robot
        self.cfg = config
        self.state = CollectState(min_samples=config["calibration"]["min_samples"])
        self._cam_thread: threading.Thread | None = None
        self._tcp_thread: threading.Thread | None = None
        self.console = Console()

    # ── 背景线程 ──────────────────────────────────────────────────

    def _cam_loop(self) -> None:
        while self.state.running:
            try:
                result = self.camera.snapshot()
                with self.state.lock:
                    self.state.aruco = result
                    self.state.aruco_error = None
            except Exception as e:
                with self.state.lock:
                    self.state.aruco_error = str(e)
            time.sleep(0.05)

    def _tcp_loop(self) -> None:
        interval = self.cfg["display"].get("tcp_interval", 0.3)
        while self.state.running:
            try:
                result = self.robot.fetch_tcp()
                with self.state.lock:
                    self.state.tcp = result
                    self.state.tcp_error = None
            except Exception as e:
                with self.state.lock:
                    self.state.tcp_error = str(e)
            time.sleep(interval)

    # ── Rich 渲染 ──────────────────────────────────────────────────

    def _render(self) -> Layout:
        layout = Layout()
        layout.split(Layout(name="top", size=3), Layout(name="body"), Layout(name="bottom", size=5))

        s = self.state
        header = Table(show_header=False, expand=True, box=None)
        header.add_column(style="bold white")
        header.add_row(f"TRON2 手眼标定 │ {s.status} │ 已采样: {len(s.samples)}")

        body = Layout()
        body.split_row(Layout(name="left"), Layout(name="right"))

        with s.lock:
            # 左栏 TCP
            if s.tcp is not None:
                left = Panel(_pose_table("TCP Pose (base_Link)", s.tcp["position"], s.tcp["quat_wxyz"],
                                         f"Arm: {s.tcp['arm']}"), border_style="green")
            elif s.tcp_error:
                left = Panel(f"[red]{s.tcp_error}", title="TCP Pose", border_style="red")
            else:
                left = Panel("[dim]等待 TCP 数据...", title="TCP Pose", border_style="dim")

            # 右栏 ArUco
            if s.aruco is not None:
                T = s.aruco["T_cam_marker"]
                pos = T[:3, 3].tolist()
                q_wxyz = _matrix_to_wxyz(T)
                right = Panel(_pose_table("ArUco (camera)", pos, q_wxyz,
                                          f"ID:{s.aruco['detected_id']} Area:{int(s.aruco['area'])}"),
                              border_style="green")
            elif s.aruco_error:
                right = Panel(f"[red]{s.aruco_error}", title="ArUco Marker", border_style="red")
            else:
                right = Panel("[dim]等待检测...", title="ArUco Marker", border_style="dim")

        body["left"].update(left)
        body["right"].update(right)

        # 底栏
        ops = ["[bold][Enter][/bold] 采样"]
        if s.samples:
            ops.append("[bold]d[/bold] 撤销")
        if len(s.samples) >= s.min_samples:
            ops.append("[bold yellow]q[/bold yellow] 求解保存")
        ops.append("[bold]Ctrl+C[/bold] 退出")
        bottom = Panel(Text.from_markup("  │  ".join(ops)), border_style="blue")

        layout["top"].update(Panel(header, border_style="bold white"))
        layout["body"].update(body)
        layout["bottom"].update(bottom)
        return layout

    # ── 主循环 ────────────────────────────────────────────────────

    def _handle_key(self, key: str) -> bool:
        """处理按键；返回 True 表示应退出循环。"""
        min_n = self.state.min_samples
        if key == "enter":
            with self.state.lock:
                if self.state.tcp is None:
                    self.state.status = "TCP 无数据"
                    return False
                if self.state.aruco is None:
                    self.state.status = "ArUco 无检测"
                    return False
                s = Sample(
                    T_base_tcp=self.state.tcp["T_base_tcp"].copy(),
                    T_cam_marker=self.state.aruco["T_cam_marker"].copy(),
                    index=len(self.state.samples) + 1,
                )
                self.state.samples.append(s)
                self.state.status = f"已采样 #{s.index}"
        elif key == "d" and self.state.samples:
            with self.state.lock:
                removed = self.state.samples.pop()
                self.state.status = f"撤销 #{removed.index} → 剩余 {len(self.state.samples)}"
        elif key == "q" and len(self.state.samples) >= min_n:
            self.state.solved = True
            return True
        elif key == "c" or key == "esc":
            self.state.running = False
            return True
        return False

    def _enable_cbreak(self) -> None:
        """终端设为 cbreak 模式，可逐字符读取无需回车。"""
        self._saved_termios = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin)

    def _restore_terminal(self) -> None:
        """恢复终端设置。"""
        if hasattr(self, "_saved_termios"):
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self._saved_termios)

    def run(self) -> list[Sample]:
        self._cam_thread = threading.Thread(target=self._cam_loop, daemon=True)
        self._tcp_thread = threading.Thread(target=self._tcp_loop, daemon=True)
        self._cam_thread.start()
        self._tcp_thread.start()

        self._enable_cbreak()
        try:
            with Live(self._render(), console=self.console, refresh_per_second=8, screen=True) as live:
                try:
                    while self.state.running:
                        live.update(self._render())
                        ch = self._read_key()

                        if ch:
                            if self._handle_key(ch):
                                break
                except KeyboardInterrupt:
                    pass
        finally:
            self._restore_terminal()

        return self.state.samples

    def _read_key(self) -> str:
        """非阻塞读取单次按键（合并终端 cbreak + cv2 窗口）。"""
        # 驱动 cv2 窗口刷新
        cv_key = self.camera.show()

        # 终端 stdin（cbreak 模式，逐字节可读）
        if select.select([sys.stdin], [], [], 0.01)[0]:
            b = os.read(sys.stdin.fileno(), 1)
            if b == b"\r":
                return "enter"
            if b == b"\n":
                return "enter"
            if b == b"\x1b":
                # ESC 序列：读更多字节判断方向键等
                if select.select([sys.stdin], [], [], 0.0)[0]:
                    rest = os.read(sys.stdin.fileno(), 2)
                    if rest == b"[":
                        # 可能是方向键开头，继续读
                        if select.select([sys.stdin], [], [], 0.0)[0]:
                            os.read(sys.stdin.fileno(), 1)
                        return ""
                    return "esc"
                return "esc"
            if b:
                return b.decode("utf-8", errors="replace").lower()
            return ""

        # cv2 窗口按键（终端无输入时检查）
        if cv_key not in (255, 0) and 0 < cv_key < 128:
            if cv_key in (13, 141):
                return "enter"
            if cv_key == 27:
                return "esc"
            return chr(cv_key).lower()

        return ""

    def stop(self) -> None:
        self.state.running = False
        self._restore_terminal()
        if self._cam_thread:
            self._cam_thread.join(timeout=2)
        if self._tcp_thread:
            self._tcp_thread.join(timeout=2)


def _matrix_to_wxyz(T: np.ndarray) -> list[float]:
    """4x4 → quat(w,x,y,z)。"""
    from .solver import _matrix_to_quat_xyzw

    q = _matrix_to_quat_xyzw(T)
    return [q[3], q[0], q[1], q[2]]
