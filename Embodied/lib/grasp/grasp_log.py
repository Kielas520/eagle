"""抓取管线日志：默认精简，--verbose 才打满量。"""

from __future__ import annotations

_VERBOSE = False


def set_verbose(enabled: bool) -> None:
    global _VERBOSE
    _VERBOSE = bool(enabled)


def is_verbose() -> bool:
    return _VERBOSE


def vprint(msg: str) -> None:
    """仅 verbose 时打印。"""
    if _VERBOSE:
        print(msg)


def summarize_cmd(title: str, data: dict | None) -> str:
    """单行命令摘要（替代整段 JSON）。"""
    d = data or {}
    t = d.get("time")
    t_s = f" t={float(t):.1f}s" if t is not None else ""
    if "movep" in title:
        pos = d.get("pos") or []
        if len(pos) >= 10:
            xyz = [round(float(pos[7]), 3), round(float(pos[8]), 3), round(float(pos[9]), 3)]
            return f"[cmd] {title}{t_s} right_xyz={xyz}"
        return f"[cmd] {title}{t_s}"
    if "movej" in title:
        return f"[cmd] {title}{t_s}"
    if "claw" in title or "limx_2fclaw" in title:
        op = d.get("right_opening")
        if op is not None:
            return f"[cmd] {title} opening={float(op):.1f}"
        return f"[cmd] {title}"
    return f"[cmd] {title}{t_s}"


def should_print_notify(status) -> bool:
    """UNKNOW 保留字段默认不刷屏；verbose 或异常状态才打。"""
    if _VERBOSE:
        return True
    if status is None:
        return False
    s = str(status).strip().upper()
    return s not in ("UNKNOW", "UNKNOWN", "")
