"""抓取逼近路点：先对齐 base_Link Y（及 Z），再沿 X 到位，减少侧向擦碰。"""

from __future__ import annotations


def build_y_then_x_waypoints(
    right_cur_xyz: list[float],
    target_xyz: list[float],
    *,
    y_eps: float = 0.02,
    enabled: bool = True,
) -> list[tuple[str, list[float]]]:
    """返回 [(标签, xyz), ...]，末点为最终抓取位。

    中继点：保留当前右手 X，Y/Z 用目标值 → 先横移对齐，再沿 X 进入。
    """
    tx, ty, tz = (float(target_xyz[0]), float(target_xyz[1]), float(target_xyz[2]))
    cx, cy, cz = (
        float(right_cur_xyz[0]),
        float(right_cur_xyz[1]),
        float(right_cur_xyz[2]),
    )
    final: tuple[str, list[float]] = ("grasp (X)", [tx, ty, tz])
    if not enabled:
        return [final]

    # Y、Z 都已接近：直接最终抓取（主要沿 X）
    if abs(ty - cy) <= y_eps and abs(tz - cz) <= y_eps:
        return [final]

    y_align = [cx, ty, tz]
    if (
        abs(y_align[0] - tx) < 1e-4
        and abs(y_align[1] - ty) < 1e-4
        and abs(y_align[2] - tz) < 1e-4
    ):
        return [final]

    return [("Y-align (keep X)", y_align), final]
