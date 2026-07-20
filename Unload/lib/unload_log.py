"""Unload 日志：默认精简，--verbose 打满。"""

from __future__ import annotations

_VERBOSE = False


def set_verbose(enabled: bool) -> None:
    global _VERBOSE
    _VERBOSE = bool(enabled)


def is_verbose() -> bool:
    return _VERBOSE


def info(msg: str) -> None:
    print(msg)


def warn(msg: str) -> None:
    print(f"[WARN] {msg}")


def error(msg: str) -> None:
    print(f"[ERROR] {msg}")


def vprint(msg: str) -> None:
    if _VERBOSE:
        print(msg)


def summarize_movej(title: str, q, duration_s: float | None = None) -> str:
    t_s = f" t={duration_s:.1f}s" if duration_s is not None else ""
    q = list(q) if q is not None else []
    if len(q) >= 10:
        return f"[cmd] {title}{t_s} L={[round(float(x), 3) for x in q[:5]]} R={[round(float(x), 3) for x in q[5:10]]}"
    return f"[cmd] {title}{t_s} q={[round(float(x), 3) for x in q]}"


def summarize_movep(title: str, xyz, duration_s: float | None = None) -> str:
    t_s = f" t={duration_s:.1f}s" if duration_s is not None else ""
    if xyz is not None and len(xyz) >= 3:
        return f"[cmd] {title}{t_s} xyz={[round(float(x), 3) for x in xyz[:3]]}"
    return f"[cmd] {title}{t_s}"
