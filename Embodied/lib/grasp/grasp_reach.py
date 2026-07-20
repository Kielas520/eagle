"""识别后、伸臂前的实用可达预检（比 SDK 轴对齐方盒更紧）。"""

from __future__ import annotations

import math
from typing import Sequence

from lib.grasp.approach import final_along_approach_with_inset
from lib.grasp.targets import PlannedTarget, base_xy_distance


def estimate_grasp_final_xyz(pt: PlannedTarget, args) -> list[float]:
    """估计实际 MoveP 最终抓取点（含 inset），供预检。"""
    center = [float(pt.xyz[0]), float(pt.xyz[1]), float(pt.xyz[2])]
    ad = pt.approach_dir
    len_m = float(pt.length_m or 0.0)
    wid_m = float(pt.width_m or 0.0)
    if ad is None or len(ad) < 2 or len_m < 1e-6 or wid_m < 1e-6:
        return center

    inset_ratio = float(getattr(args, "grasp_along_inset_ratio", 0.15))
    approach_limit = float(getattr(args, "approach_limit_m", 0.0))
    raw_inset = getattr(args, "grasp_along_inset_m", None)
    inset_m = None
    if raw_inset is not None and raw_inset != "":
        inset_m = float(raw_inset)
        if inset_m < 0:
            inset_m = None

    # 长轴两向：取更靠近机身（XY 模更小）的那侧停靠点
    cands: list[list[float]] = []
    for sign in (1.0, -1.0):
        ax = [sign * float(ad[0]), sign * float(ad[1])]
        fin, _, _, _, _ = final_along_approach_with_inset(
            center,
            ax,
            width_m=wid_m,
            length_m=len_m,
            approach_limit_m=approach_limit,
            grasp_along_inset_ratio=inset_ratio,
            grasp_along_inset_m=inset_m,
        )
        cands.append(fin)
    return min(cands, key=lambda p: base_xy_distance(p))


def practical_reach_reasons(
    xyz: Sequence[float],
    *,
    x_max: float | None,
    xy_max: float | None,
) -> list[str]:
    """实用可达原因；空=通过。None 表示该项不检查。"""
    x, y = float(xyz[0]), float(xyz[1])
    reasons: list[str] = []
    if x_max is not None and x > float(x_max) + 1e-9:
        reasons.append(f"X={x:.3f}>{float(x_max):.3f}(实用前伸)")
    if xy_max is not None:
        d = math.hypot(x, y)
        if d > float(xy_max) + 1e-9:
            reasons.append(f"XY={d:.3f}>{float(xy_max):.3f}(实用平面距)")
    return reasons


def _yaw_abs_for_precheck(pt: PlannedTarget) -> float | None:
    """相对 home +X 的 |yaw|(度)，折到 [0,90]。"""
    if pt.yaw_deg is not None:
        y = abs(float(pt.yaw_deg))
    elif pt.approach_dir is not None and len(pt.approach_dir) >= 2:
        y = abs(
            math.degrees(
                math.atan2(float(pt.approach_dir[1]), float(pt.approach_dir[0]))
            )
        )
    else:
        return None
    if y > 90.0:
        y = 180.0 - y
    return y


def filter_reachable_targets(
    planned: list[PlannedTarget],
    *,
    args,
    items: list[dict] | None = None,
) -> list[PlannedTarget]:
    """识别排序后过滤：超实用极限 / |yaw|过大 → 跳过（不伸臂）。"""
    x_max = getattr(args, "right_x_max_practical_m", None)
    xy_max = getattr(args, "right_xy_max_practical_m", None)
    raw_yaw_max = getattr(args, "yaw_max_grasp_deg", None)
    yaw_max: float | None
    if raw_yaw_max is None or raw_yaw_max == "":
        yaw_max = 30.0
    else:
        yaw_max = float(raw_yaw_max)
        if yaw_max <= 0:
            yaw_max = None  # ≤0 关闭 yaw 预检

    kept: list[PlannedTarget] = []
    for pt in planned:
        reasons: list[str] = []

        yaw_abs = _yaw_abs_for_precheck(pt)
        if yaw_max is not None and yaw_abs is not None and yaw_abs >= yaw_max - 1e-9:
            reasons.append(f"|yaw|={yaw_abs:.1f}°≥{yaw_max:.0f}°(转爪预检)")

        if x_max is not None or xy_max is not None:
            final = estimate_grasp_final_xyz(pt, args)
            reasons += practical_reach_reasons(final, x_max=x_max, xy_max=xy_max)
            reasons += [
                r
                for r in practical_reach_reasons(pt.xyz, x_max=x_max, xy_max=xy_max)
                if r not in reasons
            ]
        else:
            final = list(pt.xyz)

        if not reasons:
            kept.append(pt)
            continue

        short = "; ".join(reasons)
        print(
            f"[skip] 预检不可达，不伸臂  "
            f"center={[round(float(x), 3) for x in pt.xyz]}  "
            f"final={[round(float(x), 3) for x in final]}  {short}"
        )
        if items:
            _mark_item_skip(items, pt, f"预检不可达 {short}")
    return kept


def _mark_item_skip(items: list[dict], pt: PlannedTarget, reason: str) -> None:
    if pt.cam_xyz is not None:
        cx = [float(pt.cam_xyz[0]), float(pt.cam_xyz[1]), float(pt.cam_xyz[2])]
        for it in items:
            if it.get("skip_reason"):
                continue
            cam = it.get("cam_xyz")
            if cam is None:
                continue
            d = sum((float(cam[k]) - cx[k]) ** 2 for k in range(3))
            if d < 1e-6:
                it["skip_reason"] = reason
                return
    raw = [float(pt.base_raw[0]), float(pt.base_raw[1]), float(pt.base_raw[2])]
    for it in items:
        if it.get("skip_reason"):
            continue
        b = it.get("base_xyz")
        if b is None:
            continue
        d = sum((float(b[k]) - raw[k]) ** 2 for k in range(3))
        if d < 0.02**2:
            it["skip_reason"] = reason
            return
    for it in items:
        if not it.get("skip_reason"):
            it["skip_reason"] = reason
            return
