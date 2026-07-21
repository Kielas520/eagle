"""抓取逼近路点：先对齐 base_Link Y（及 Z），再沿 X 到位（与 once 原逻辑一致）。"""

from __future__ import annotations

import math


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


def _unit_xy(v: list[float] | tuple[float, float]) -> list[float]:
    x, y = float(v[0]), float(v[1])
    n = math.hypot(x, y)
    if n < 1e-9:
        return [1.0, 0.0]
    return [x / n, y / n]


def _decompose_xy(
    pos: list[float], approach_dir: list[float], lateral_dir: list[float]
) -> tuple[float, float]:
    px, py = float(pos[0]), float(pos[1])
    s = px * approach_dir[0] + py * approach_dir[1]
    l = px * lateral_dir[0] + py * lateral_dir[1]
    return s, l


def _compose_xy(
    s: float, l: float, approach_dir: list[float], lateral_dir: list[float]
) -> list[float]:
    return [
        s * approach_dir[0] + l * lateral_dir[0],
        s * approach_dir[1] + l * lateral_dir[1],
    ]


def quat_multiply_wxyz(q1: list[float], q2: list[float]) -> list[float]:
    """Hamilton 积 q1 * q2，均为 wxyz。"""
    w1, x1, y1, z1 = (float(q1[0]), float(q1[1]), float(q1[2]), float(q1[3]))
    w2, x2, y2, z2 = (float(q2[0]), float(q2[1]), float(q2[2]), float(q2[3]))
    return [
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    ]


def quat_rotate_z_wxyz(q: list[float], angle_rad: float) -> list[float]:
    """绕 base +Z 旋转四元数（左乘）。"""
    half = float(angle_rad) * 0.5
    qz = [math.cos(half), 0.0, 0.0, math.sin(half)]
    return quat_multiply_wxyz(qz, [float(x) for x in q])


def grasp_quat_for_approach_dir(
    base_quat_wxyz: list[float],
    approach_xy: list[float] | tuple[float, float],
    *,
    positive_scale: float = 1.0,
) -> list[float]:
    """默认 quat 对应沿 base +X 逼近；绕 Z 转到 approach_xy（水平）。

    positive_scale: 邪门参数。ang>0 时把角度乘这个倍率再转，补偿转向不足。
    1.0=不改；>1=转更多。仅 use_box_yaw / use_close_box_yaw 生效。
    """
    sa = _unit_xy(approach_xy)
    ang = math.atan2(sa[1], sa[0])
    if ang > 0 and positive_scale != 1.0:
        ang = ang * float(positive_scale)
    return quat_rotate_z_wxyz(base_quat_wxyz, ang)


def grasp_quat_for_short_side(
    base_quat_wxyz: list[float],
    short_axis_xy: list[float] | tuple[float, float],
    *,
    positive_scale: float = 1.0,
) -> list[float]:
    """兼容旧名：历史上把 short 当逼近轴；现请优先用 grasp_quat_for_approach_dir。"""
    return grasp_quat_for_approach_dir(base_quat_wxyz, short_axis_xy, positive_scale=positive_scale)


def final_along_approach_with_inset(
    center_xyz: list[float],
    approach_xy: list[float] | tuple[float, float],
    *,
    width_m: float,
    length_m: float,
    approach_limit_m: float = 0.0,
    grasp_along_inset_ratio: float = 0.2,
    grasp_along_inset_m: float | None = None,
) -> tuple[list[float], float, float, float, float]:
    """沿逼近方向的最终抓取点（相对物体中心）。

    约定：沿**长边**方向逼近以抓短边。因此「短边端面」距中心 = **长边/2**
    （不是短边/2；短边/2 是沿短边方向碰到长边侧面的距离）。

    inset：若 grasp_along_inset_m>=0 用绝对米数，否则 = 长边×ratio。
    stop_dist = 长边/2 + limit - inset
      limit>0 → 停在端面外侧；inset>0 → 越过端面深入盒内。
    final = center - approach_unit * stop_dist
      （approach_unit 从外侧指向中心）

    返回 (final_xyz, stop_dist, inset_m, long_m, short_m)。
    """
    tx, ty, tz = float(center_xyz[0]), float(center_xyz[1]), float(center_xyz[2])
    au = _unit_xy(approach_xy)
    long_m = max(float(length_m), float(width_m))
    short_m = min(float(length_m), float(width_m))
    if short_m <= 1e-9:
        short_m = long_m
    if grasp_along_inset_m is not None and float(grasp_along_inset_m) >= 0.0:
        inset_m = float(grasp_along_inset_m)
    else:
        inset_m = max(0.0, long_m * float(grasp_along_inset_ratio))
    # 沿长边逼近：端面在 long/2
    face_dist = long_m * 0.5
    stop_dist = face_dist + float(approach_limit_m) - inset_m
    final_xyz = [tx - au[0] * stop_dist, ty - au[1] * stop_dist, tz]
    return final_xyz, stop_dist, inset_m, long_m, short_m


def build_y_rotate_long_waypoints(
    right_cur_xyz: list[float],
    target_xyz: list[float],
    *,
    long_dir: list[float],
    y_eps: float = 0.02,
    long_standoff_m: float = 0.05,
    enabled: bool = True,
) -> list[tuple[str, list[float], bool]]:
    """盒子 yaw 逼近（抓短边 = 沿长边方向推入）：

    1) Y-move to face：保持当前 X，沿 Y 移到「x=当前X」与「过目标点的长边直线」的交点
       （不是物体的 Y！）；home quat
    2) rotate yaw：在交点原地转爪，朝向沿长边指向物体；yaw quat
    3) pre-approach / grasp：沿该朝向（长边）推入目标，不是沿 base +X；yaw quat

    返回 [(label, xyz, use_yaw_quat), ...]
    """
    tx, ty, tz = (float(target_xyz[0]), float(target_xyz[1]), float(target_xyz[2]))
    cx, cy, cz = (
        float(right_cur_xyz[0]),
        float(right_cur_xyz[1]),
        float(right_cur_xyz[2]),
    )
    final_xyz = [tx, ty, tz]
    out: list[tuple[str, list[float], bool]] = []

    if not enabled:
        return [("grasp (long)", final_xyz, True)]

    ld = _unit_xy(long_dir)
    # 「x=cx」与「过 (tx,ty) 沿长边」的交点
    # (tx,ty) + t*ld = (cx, y)  =>  t = (cx-tx)/ld_x
    lx, ly = ld[0], ld[1]
    if abs(lx) < 0.12:
        # 长边几乎平行 base Y：与 x=cx 无稳定交点 → 退化为移到物体 Y
        print(
            f"[approach] long≈∥Y (lx={lx:.3f})，交点退化：Y→物体Y"
        )
        face = [cx, ty, tz]
        # 逼近方向仍沿长边，取指向目标侧
        to_tgt = [tx - cx, ty - cy]
        if to_tgt[0] * lx + to_tgt[1] * ly < 0:
            ld = [-lx, -ly]
            lx, ly = ld[0], ld[1]
    else:
        t_hit = (cx - tx) / lx
        y_hit = ty + t_hit * ly
        face = [cx, y_hit, tz]
        # 交点 → 目标 应沿长边；统一 ld 指向目标
        to_tgt = [tx - face[0], ty - face[1]]
        if to_tgt[0] * lx + to_tgt[1] * ly < 0:
            ld = [-lx, -ly]
            lx, ly = ld[0], ld[1]
            # 翻转后交点不变（同一直线）
            t_hit = (cx - tx) / lx
            y_hit = ty + t_hit * ly
            face = [cx, y_hit, tz]

    standoff = max(0.0, float(long_standoff_m))
    # 目标沿长边外侧的预瞄点；standoff=0 则不做 pre-approach
    pre = [tx - lx * standoff, ty - ly * standoff, tz] if standoff > 1e-6 else list(final_xyz)

    def _far(a: list[float], b: list[float], eps: float = 0.015) -> bool:
        return math.hypot(a[0] - b[0], a[1] - b[1]) > eps or abs(a[2] - b[2]) > eps

    # 1) 沿 Y 到交点（保持 X）
    if _far([cx, cy, cz], face, eps=y_eps):
        out.append(("Y-to-long-line (keep X)", list(face), False))
        rotate_at = list(face)
    else:
        rotate_at = list(face)
        # 已在交点附近，仍先到 face（含 Z）
        if _far([cx, cy, cz], face, eps=0.01):
            out.append(("Y-to-long-line (keep X)", list(face), False))

    # 2) 原地转爪，朝向沿长边指向物体
    out.append(("rotate yaw (face long)", list(rotate_at), True))

    # 3) 沿长边：仅当 standoff>0 时插入 pre，再 grasp
    s_face = (face[0] - tx) * lx + (face[1] - ty) * ly
    if (
        standoff > 1e-6
        and s_face < -standoff * 0.5
        and _far(rotate_at, pre)
    ):
        out.append(("pre-approach (along long)", pre, True))
    if _far(out[-1][1], final_xyz):
        out.append(("grasp (along long)", final_xyz, True))
    elif not any(lb.startswith("grasp") for lb, _, _ in out):
        out.append(("grasp (along long)", final_xyz, True))

    print(
        f"[approach] face(交点)=[{face[0]:.3f},{face[1]:.3f},{face[2]:.3f}] "
        f"long_dir=[{lx:.3f},{ly:.3f}]  objectY={ty:.3f}≠faceY 除非长边∥X"
    )

    dedup: list[tuple[str, list[float], bool]] = []
    for item in out:
        if (
            dedup
            and dedup[-1][2] == item[2]
            and abs(dedup[-1][1][0] - item[1][0]) < 1e-4
            and abs(dedup[-1][1][1] - item[1][1]) < 1e-4
            and abs(dedup[-1][1][2] - item[1][2]) < 1e-4
        ):
            dedup[-1] = item
            continue
        dedup.append(item)
    return dedup


def build_lateral_then_approach_waypoints(
    right_cur_xyz: list[float],
    target_xyz: list[float],
    *,
    approach_dir: list[float],
    lateral_dir: list[float],
    y_eps: float = 0.02,
    x_standoff_m: float = 0.0,
    enabled: bool = True,
) -> list[tuple[str, list[float]]]:
    """旧接口兼容：转调 Y→转爪→长边逼近，丢弃 use_yaw 标志。"""
    # approach_dir 现约定为长边（沿长边抓短边）
    wps = build_y_rotate_long_waypoints(
        right_cur_xyz,
        target_xyz,
        long_dir=approach_dir,
        y_eps=y_eps,
        long_standoff_m=float(x_standoff_m),
        enabled=enabled,
    )
    return [(lb, xyz) for lb, xyz, _ in wps]


def stitch_right_movej(left_hold_14: list[float], right_pose_14: list[float]) -> list[float]:
    """拼装 MoveJ：左手保持 left_hold 的前 7 关节，右手用 right_pose 的后 7 关节。

    用于 home 抬起后全程锁定左臂，只让右臂走 via/drop/home。
    """
    if len(left_hold_14) < 7 or len(right_pose_14) < 14:
        raise ValueError("stitch_right_movej 需要 left≥7、right≥14 维关节")
    return list(left_hold_14[:7]) + [float(x) for x in right_pose_14[7:14]]


def _sign(x: float) -> float:
    return 1.0 if x >= 0 else -1.0


def _far_xy(a: list[float], b: list[float], eps: float = 0.015) -> bool:
    return math.hypot(a[0] - b[0], a[1] - b[1]) > eps or abs(a[2] - b[2]) > eps


def build_close_box_yaw_waypoints(
    right_cur_xyz: list[float],
    target_xyz: list[float],
    *,
    long_dir: list[float],
    length_m: float,
    width_m: float,
    rect_multiplier: float = 2.0,
    approach_limit_m: float = 0.0,
    grasp_along_inset_ratio: float = 0.2,
    grasp_along_inset_m: float | None = None,
    long_standoff_m: float = 0.05,
    y_eps: float = 0.02,
    enabled: bool = True,
) -> list[tuple[str, list[float], bool]]:
    """close_box_yaw 逼近（box_yaw 优化版）：

    Phase 1 — 约束矩形求交：
      以物体中心为原点、边长 = length_m * rect_multiplier 的轴对齐正方形，
      沿 base X 方向朝 baseLink(原点) 移动，与矩形边界求交 → wp1 (home quat)。

    Phase 2 — 同矩形边缘上的 box_yaw 流程：
      1) 过物体中心的长边直线与 wp1 所在矩形边缘求交 → wp2 (home quat)
      2) 沿 base Y 从 wp1 平移到 wp2
      3) 原地转 yaw (yaw quat)
      4) 可选 pre-approach
      5) 沿长边逼近；最终点见 final_along_approach_with_inset

    返回 [(label, xyz, use_yaw_quat), ...]
    """
    tx, ty, tz = (float(target_xyz[0]), float(target_xyz[1]), float(target_xyz[2]))
    cx, cy, cz = (
        float(right_cur_xyz[0]),
        float(right_cur_xyz[1]),
        float(right_cur_xyz[2]),
    )
    out: list[tuple[str, list[float], bool]] = []

    if not enabled:
        ld = _unit_xy(long_dir)
        final_xyz, _, _, _, _ = final_along_approach_with_inset(
            [tx, ty, tz],
            ld,
            width_m=width_m,
            length_m=length_m,
            approach_limit_m=approach_limit_m,
            grasp_along_inset_ratio=grasp_along_inset_ratio,
            grasp_along_inset_m=grasp_along_inset_m,
        )
        return [("grasp (along long)", final_xyz, True)]

    # ── Phase 1: 约束矩形求交 ──
    L = float(length_m) * float(rect_multiplier) * 0.5
    if L < 1e-6:
        L = 0.05  # 最小约束矩形

    if abs(tx) < 1e-6:
        rect_edge_x = cx
        print(f"[approach] close_box_yaw tx≈0，保持当前 X={cx:.3f}")
    else:
        sx = _sign(tx)
        rect_edge_x = tx - sx * L

    wp1 = [rect_edge_x, ty, tz]

    # ── Phase 2: 长边直线与同矩形边缘求交 ──
    ld = _unit_xy(long_dir)
    lx, ly = ld[0], ld[1]

    if abs(lx) < 0.12:
        print(f"[approach] close_box_yaw long≈∥Y (lx={lx:.3f})，交点退化 → 物体 Y")
        wp2 = [rect_edge_x, ty, tz]
        to_tgt = [tx - rect_edge_x, ty - cy]
        if to_tgt[0] * lx + to_tgt[1] * ly < 0:
            ld = [-lx, -ly]
    else:
        s = (rect_edge_x - tx) / lx
        wp2_y = ty + s * ly
        wp2 = [rect_edge_x, wp2_y, tz]
        to_tgt = [tx - wp2[0], ty - wp2[1]]
        if to_tgt[0] * lx + to_tgt[1] * ly < 0:
            ld = [-lx, -ly]
            lx, ly = ld[0], ld[1]
            s = (rect_edge_x - tx) / lx
            wp2_y = ty + s * ly
            wp2 = [rect_edge_x, wp2_y, tz]

    approach_unit = _unit_xy([tx - wp2[0], ty - wp2[1]])
    final_xyz, stop_dist, inset_m, long_m, short_m = final_along_approach_with_inset(
        [tx, ty, tz],
        approach_unit,
        width_m=width_m,
        length_m=length_m,
        approach_limit_m=approach_limit_m,
        grasp_along_inset_ratio=grasp_along_inset_ratio,
        grasp_along_inset_m=grasp_along_inset_m,
    )
    if stop_dist < 0.0:
        print(
            f"[approach] close_box_yaw stop_dist={stop_dist:.3f}<0 "
            f"（越过中心，深入较多）；将夹到中心偏里侧"
        )

    standoff = max(0.0, float(long_standoff_m))

    # ── 组装路点 ──
    if _far_xy([cx, cy, cz], wp1, eps=y_eps):
        out.append(("Y-to-rect (keep X)", list(wp1), False))
        rotate_at = list(wp1)
    else:
        rotate_at = list(wp1)
        if _far_xy([cx, cy, cz], wp1, eps=0.01):
            out.append(("Y-to-rect (keep X)", list(wp1), False))

    if _far_xy(rotate_at, wp2, eps=0.01):
        out.append(("Y-align on rect (keep X)", list(wp2), False))
        rotate_at = list(wp2)

    out.append(("rotate yaw (face long)", list(rotate_at), True))

    if standoff > 1e-6:
        pre_xyz = [
            tx - approach_unit[0] * (stop_dist + standoff),
            ty - approach_unit[1] * (stop_dist + standoff),
            tz,
        ]
        if _far_xy(rotate_at, pre_xyz):
            out.append(("pre-approach (along long)", pre_xyz, True))

    if _far_xy(out[-1][1], final_xyz):
        out.append(("grasp (along long)", final_xyz, True))
    elif not any(lb.startswith("grasp") for lb, _, _ in out):
        out.append(("grasp (along long)", final_xyz, True))

    print(
        f"[approach] close_box_yaw L={L:.3f} rect_edge_x={rect_edge_x:.3f} "
        f"wp1=({wp1[0]:.3f},{wp1[1]:.3f}) wp2=({wp2[0]:.3f},{wp2[1]:.3f}) "
        f"stop_dist={stop_dist:.3f} (long/2+limit-inset="
        f"{long_m*0.5:.3f}+{approach_limit_m:.3f}-{inset_m:.3f}; "
        f"long={long_m:.3f} short={short_m:.3f}) "
        f"final=({final_xyz[0]:.3f},{final_xyz[1]:.3f}) "
        f"long_dir=[{ld[0]:.3f},{ld[1]:.3f}] approach=[{approach_unit[0]:.3f},{approach_unit[1]:.3f}]"
    )

    # 去重
    dedup: list[tuple[str, list[float], bool]] = []
    for item in out:
        if (
            dedup
            and dedup[-1][2] == item[2]
            and abs(dedup[-1][1][0] - item[1][0]) < 1e-4
            and abs(dedup[-1][1][1] - item[1][1]) < 1e-4
            and abs(dedup[-1][1][2] - item[1][2]) < 1e-4
        ):
            dedup[-1] = item
            continue
        dedup.append(item)
    return dedup
