"""抓取目标：偏置、限位过滤（任一轴超限则跳过）、按 base 远近排序。"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Sequence


@dataclass
class PlannedTarget:
    """规划后的右手抓取点（base_Link）。"""

    xyz: list[float]
    dist_xy: float
    base_raw: list[float]
    z_clamped: bool  # 兼容；现策略超限直接 skip
    cam_xyz: list[float] | None = None
    area: float = 0.0
    # 仅 use_box_yaw 时填充
    grasp_quat: list[float] | None = None
    approach_dir: list[float] | None = None  # 短边单位向量 (base XY)
    lateral_dir: list[float] | None = None  # 长边单位向量 (base XY)
    yaw_deg: float | None = None
    length_m: float = 0.0
    width_m: float = 0.0


def base_xy_distance(xyz: Sequence[float]) -> float:
    return (float(xyz[0]) ** 2 + float(xyz[1]) ** 2) ** 0.5


def format_limit_errors(
    pos: Sequence[float],
    *,
    right_z_min: float | None,
    check_xyz: Callable[[str, list[float], tuple], list[str]],
    ws_right: tuple,
) -> list[str]:
    """返回人类可读的超限原因（空=合法）。"""
    xyz = [float(pos[0]), float(pos[1]), float(pos[2])]
    reasons: list[str] = []
    if right_z_min is not None and xyz[2] < float(right_z_min) - 1e-9:
        reasons.append(
            f"Z={xyz[2]:+.4f} < right_z_min={float(right_z_min):+.4f}（桌面极限）"
        )
    reasons.extend(check_xyz("RIGHT", xyz, ws_right))
    return reasons


def plan_and_rank_targets(
    base_xyz_list: Sequence[Sequence[float]],
    *,
    offset: Sequence[float],
    right_z_min: float | None,
    check_xyz: Callable[[str, list[float], tuple], list[str]],
    ws_right: tuple,
    sort_by: str = "base_xy",
    cam_xyz_list: Sequence[Sequence[float] | None] | None = None,
    areas: Sequence[float] | None = None,
    grasp_quats: Sequence[list[float] | None] | None = None,
    approach_dirs: Sequence[list[float] | None] | None = None,
    lateral_dirs: Sequence[list[float] | None] | None = None,
    yaw_degs: Sequence[float | None] | None = None,
    lengths: Sequence[float] | None = None,
    widths: Sequence[float] | None = None,
    skip_reasons_by_index: dict[int, str] | None = None,
) -> list[PlannedTarget]:
    """偏置后检查：X/Y/Z 任一超限 → 打印并跳过（右手不动作）。"""
    out: list[PlannedTarget] = []
    for i, base in enumerate(base_xyz_list):
        raw = [float(base[0]), float(base[1]), float(base[2])]
        target = [
            raw[0] + float(offset[0]),
            raw[1] + float(offset[1]),
            raw[2] + float(offset[2]),
        ]
        reasons = format_limit_errors(
            target,
            right_z_min=right_z_min,
            check_xyz=check_xyz,
            ws_right=ws_right,
        )
        if reasons:
            short = "; ".join(
                r.strip().lstrip("· ").replace("RIGHT ", "") for r in reasons
            )
            print(
                f"[skip] 目标{i} 识别超限，右手不动作  "
                f"xyz=[{target[0]:+.4f},{target[1]:+.4f},{target[2]:+.4f}]  "
                f"raw_base={raw}"
            )
            for r in reasons:
                print(f"       · {r}")
            if skip_reasons_by_index is not None:
                skip_reasons_by_index[i] = f"目标超限 {short}"
            continue

        if sort_by == "base_x":
            dist = abs(target[0])
        else:
            dist = base_xy_distance(target)
        cam = None
        if cam_xyz_list is not None and i < len(cam_xyz_list) and cam_xyz_list[i] is not None:
            c = cam_xyz_list[i]
            cam = [float(c[0]), float(c[1]), float(c[2])]
        area = float(areas[i]) if areas is not None and i < len(areas) else 0.0
        gq = None
        ad = None
        ld = None
        yd = None
        if grasp_quats is not None and i < len(grasp_quats):
            gq = grasp_quats[i]
        if approach_dirs is not None and i < len(approach_dirs):
            ad = approach_dirs[i]
        if lateral_dirs is not None and i < len(lateral_dirs):
            ld = lateral_dirs[i]
        if yaw_degs is not None and i < len(yaw_degs):
            yd = yaw_degs[i]
        len_m = float(lengths[i]) if lengths is not None and i < len(lengths) else 0.0
        wid_m = float(widths[i]) if widths is not None and i < len(widths) else 0.0
        out.append(
            PlannedTarget(
                xyz=target,
                dist_xy=dist,
                base_raw=raw,
                z_clamped=False,
                cam_xyz=cam,
                area=area,
                grasp_quat=gq,
                approach_dir=ad,
                lateral_dir=ld,
                yaw_deg=yd,
                length_m=len_m,
                width_m=wid_m,
            )
        )

    out.sort(key=lambda t: t.dist_xy)
    return out
