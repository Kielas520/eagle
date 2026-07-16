"""抓取逼近路点：先对齐 base_Link Y（及 Z），再沿 X 到位（与 once 原逻辑一致）。"""

from __future__ import annotations


def clamp_right_z(
    xyz: list[float],
    z_min: float | None,
) -> tuple[list[float], bool]:
    """右臂 base Z 下限钳位；返回 (xyz, 是否被钳位)。z_min=None 不限制。"""
    out = [float(xyz[0]), float(xyz[1]), float(xyz[2])]
    if z_min is None:
        return out, False
    z_floor = float(z_min)
    if out[2] < z_floor:
        out[2] = z_floor
        return out, True
    return out, False


def build_y_then_x_waypoints(
    right_cur_xyz: list[float],
    target_xyz: list[float],
    *,
    y_eps: float = 0.02,
    x_standoff_m: float = 0.0,
    x_eps: float = 0.01,
    enabled: bool = True,
) -> list[tuple[str, list[float]]]:
    """返回 [(标签, xyz), ...]，末点为最终抓取位。

    once 原逻辑：
      1) Y-align：保留当前右手 X，Y/Z 用目标 → 先横移/高度对齐
      2) grasp (X)：再到目标 XYZ（主要沿 X）

    x_standoff_m 默认 0（关闭）；>0 时 Y 对齐用 min(当前X, 目标X-standoff)，一般不改。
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

    # 默认：保持当前 X（与 once 一致）
    pre_x = cx
    standoff = float(x_standoff_m)
    if standoff > 0:
        pre_x = min(cx, tx - standoff)

    y_align = [pre_x, ty, tz]
    if (
        abs(y_align[0] - tx) < 1e-4
        and abs(y_align[1] - ty) < 1e-4
        and abs(y_align[2] - tz) < 1e-4
    ):
        return [final]

    return [("Y-align (keep X)", y_align), final]


def stitch_right_movej(left_hold_14: list[float], right_pose_14: list[float]) -> list[float]:
    """拼装 MoveJ：左手保持 left_hold 的前 7 关节，右手用 right_pose 的后 7 关节。

    用于 home 抬起后全程锁定左臂，只让右臂走 via/drop/home。
    """
    if len(left_hold_14) < 7 or len(right_pose_14) < 14:
        raise ValueError("stitch_right_movej 需要 left≥7、right≥14 维关节")
    return list(left_hold_14[:7]) + [float(x) for x in right_pose_14[7:14]]
