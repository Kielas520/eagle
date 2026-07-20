"""快递盒桌面长边 yaw 估计（更稳：去桌面 + 顶面掩膜 + minAreaRect）。

流程：
  1) 用检测框外围深度估计桌面/背景深度
  2) 框内取「明显更近」的点作为盒体（再取其中更近的一层作顶面）
  3) 对这些像素做 cv2.minAreaRect → 长边
  4) 长边两端反投影到 3D，有手眼则转到 base 算 yaw
"""

from __future__ import annotations

from dataclasses import dataclass, field

import cv2
import numpy as np


@dataclass
class BoxYawEstimate:
    """yaw_rad：长边相对 base +X（有手眼）或图像长边角。"""

    yaw_rad: float
    long_axis_xy: np.ndarray
    short_axis_xy: np.ndarray
    center_base: np.ndarray | None
    center_cam: np.ndarray | None
    length_m: float
    width_m: float
    n_points: int
    method: str
    # 图像上旋转框四角 [(u,v), ...]，便于预览
    image_corners: list[tuple[float, float]] = field(default_factory=list)
    # 长边两端像素
    long_ends_px: tuple[tuple[float, float], tuple[float, float]] | None = None
    short_arrow_px: tuple[tuple[float, float], tuple[float, float]] | None = None
    yaw_source: str = ""  # base_3d | image_rect


def _roi_ints(box: dict, w: int, h: int, shrink: float = 0.05) -> tuple[int, int, int, int]:
    x1, y1 = float(box["x1"]), float(box["y1"])
    x2, y2 = float(box["x2"]), float(box["y2"])
    bw, bh = max(1.0, x2 - x1), max(1.0, y2 - y1)
    x1 += bw * shrink * 0.5
    x2 -= bw * shrink * 0.5
    y1 += bh * shrink * 0.5
    y2 -= bh * shrink * 0.5
    return (
        max(0, int(x1)),
        max(0, int(y1)),
        min(w - 1, int(x2)),
        min(h - 1, int(y2)),
    )


def _border_depth_m(
    depth: np.ndarray,
    ix1: int,
    iy1: int,
    ix2: int,
    iy2: int,
    *,
    pad: int = 12,
    depth_min: float,
    depth_max: float,
) -> float | None:
    """框外围一圈深度中位数 ≈ 桌面。"""
    h, w = depth.shape
    x0, y0 = max(0, ix1 - pad), max(0, iy1 - pad)
    x1, y1 = min(w - 1, ix2 + pad), min(h - 1, iy2 + pad)
    ring = []
    # 上下带
    for y in range(y0, iy1):
        ring.append(depth[y, x0 : x1 + 1])
    for y in range(iy2 + 1, y1 + 1):
        ring.append(depth[y, x0 : x1 + 1])
    # 左右带（不含角重复）
    for y in range(iy1, iy2 + 1):
        if x0 < ix1:
            ring.append(depth[y, x0:ix1])
        if ix2 + 1 <= x1:
            ring.append(depth[y, ix2 + 1 : x1 + 1])
    if not ring:
        return None
    vals = np.concatenate([np.asarray(a, dtype=np.float64).ravel() for a in ring])
    z = vals * 0.001
    ok = (z >= depth_min) & (z <= depth_max) & np.isfinite(z) & (vals > 0)
    if ok.sum() < 20:
        return None
    return float(np.median(z[ok]))


def _elevated_uv(
    depth: np.ndarray,
    ix1: int,
    iy1: int,
    ix2: int,
    iy2: int,
    *,
    table_z: float,
    depth_min: float,
    depth_max: float,
    above_m: float = 0.012,
    top_band_m: float = 0.035,
    stride: int = 1,
) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
    """返回抬高点的 u,v,z_m（相对桌面更近 / 更高的顶面层）。"""
    ys = np.arange(iy1, iy2 + 1, stride)
    xs = np.arange(ix1, ix2 + 1, stride)
    if ys.size == 0 or xs.size == 0:
        return None
    grid_y, grid_x = np.meshgrid(ys, xs, indexing="ij")
    u = grid_x.ravel().astype(np.float64)
    v = grid_y.ravel().astype(np.float64)
    z = depth[grid_y.ravel(), grid_x.ravel()].astype(np.float64) * 0.001
    # 俯视桌面：物体顶面通常比桌面更近（depth 更小）
    closer = (z > depth_min) & (z < depth_max) & (z < table_z - above_m) & np.isfinite(z)
    if closer.sum() < 40:
        return None
    z_obj = z[closer]
    # 只要最靠近相机的一层（盒顶），去掉侧壁更远的点
    z_top = float(np.percentile(z_obj, 15))  # 更近
    on_top = closer & (z <= z_top + top_band_m) & (z >= z_top - 0.005)
    if on_top.sum() < 40:
        on_top = closer
    return u[on_top], v[on_top], z[on_top]


def _min_area_rect_long_edge(
    u: np.ndarray, v: np.ndarray
) -> tuple[np.ndarray, float, float, float, list[tuple[float, float]]] | None:
    """minAreaRect → (center_uv, yaw_img_rad, length_px, width_px, corners)."""
    pts = np.stack([u, v], axis=1).astype(np.float32)
    if len(pts) < 40:
        return None
    # 轻度去离群
    med = np.median(pts, axis=0)
    d = np.linalg.norm(pts - med, axis=1)
    pts = pts[d <= np.percentile(d, 92)]
    if len(pts) < 30:
        return None
    rect = cv2.minAreaRect(pts)
    (cu, cv_), (w, h), angle = rect
    # OpenCV: angle in [-90,0)；边 (w,h) 对应
    box = cv2.boxPoints(rect)
    corners = [(float(p[0]), float(p[1])) for p in box]
    # 四边，取最长为长边
    edges = []
    for i in range(4):
        p0 = box[i]
        p1 = box[(i + 1) % 4]
        vec = p1 - p0
        edges.append((float(np.linalg.norm(vec)), p0, p1, vec))
    edges.sort(key=lambda e: e[0], reverse=True)
    # 相邻两边一长一短；排序后 [0][1] 常为两条长边，短边取与长边不共线的第一条
    length_px, p0, p1, vec = edges[0]
    width_px = edges[0][0]
    for e in edges[1:]:
        v2 = e[3]
        # 点积接近 0 → 垂直边
        if abs(float(np.dot(vec, v2))) < 0.25 * (length_px * e[0] + 1e-6):
            width_px = e[0]
            break
    else:
        width_px = min(e[0] for e in edges)
    yaw_img = float(np.arctan2(float(vec[1]), float(vec[0])))
    # 归一化到 [-pi/2, pi/2]
    while yaw_img > np.pi / 2:
        yaw_img -= np.pi
    while yaw_img < -np.pi / 2:
        yaw_img += np.pi
    return (
        np.array([cu, cv_], dtype=np.float64),
        yaw_img,
        float(length_px),
        float(width_px),
        corners,
    )


def _unproject(
    u: float, v: float, z: float, fx: float, fy: float, cx: float, cy: float
) -> np.ndarray:
    return np.array([(u - cx) * z / fx, (v - cy) * z / fy, z], dtype=np.float64)


def _depth_at(depth: np.ndarray, u: float, v: float, r: int = 2) -> float | None:
    h, w = depth.shape
    ui, vi = int(round(u)), int(round(v))
    x0, x1 = max(0, ui - r), min(w, ui + r + 1)
    y0, y1 = max(0, vi - r), min(h, vi + r + 1)
    patch = depth[y0:y1, x0:x1].astype(np.float64) * 0.001
    ok = (patch > 0.05) & (patch < 5.0) & np.isfinite(patch)
    if ok.sum() < 1:
        return None
    return float(np.median(patch[ok]))


def estimate_box_long_edge_yaw(
    box: dict,
    depth_mm: object,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    *,
    R_cam_to_base: np.ndarray | None = None,
    t_cam_to_base: np.ndarray | None = None,
    depth_min: float = 0.1,
    depth_max: float = 5.0,
) -> BoxYawEstimate | None:
    if depth_mm is None:
        return None
    depth = np.asarray(depth_mm)
    if depth.ndim != 2:
        return None
    h, w = depth.shape
    ix1, iy1, ix2, iy2 = _roi_ints(box, w, h, shrink=0.04)
    if ix2 - ix1 < 12 or iy2 - iy1 < 12:
        return None

    table_z = _border_depth_m(
        depth, ix1, iy1, ix2, iy2, depth_min=depth_min, depth_max=depth_max
    )
    if table_z is None:
        # 退回：框内深度的远侧分位作桌面
        roi = depth[iy1 : iy2 + 1, ix1 : ix2 + 1].astype(np.float64) * 0.001
        ok = (roi >= depth_min) & (roi <= depth_max)
        if ok.sum() < 30:
            return None
        table_z = float(np.percentile(roi[ok], 75))

    elev = _elevated_uv(
        depth,
        ix1,
        iy1,
        ix2,
        iy2,
        table_z=table_z,
        depth_min=depth_min,
        depth_max=depth_max,
    )
    if elev is None:
        return None
    u, v, z_pts = elev

    rect = _min_area_rect_long_edge(u, v)
    if rect is None:
        return None
    center_uv, yaw_img, length_px, width_px, corners = rect

    # 长边两端：corners 中最长边
    best_len = -1.0
    long_a = long_b = corners[0]
    for i in range(4):
        a, b = corners[i], corners[(i + 1) % 4]
        L = float(np.hypot(b[0] - a[0], b[1] - a[1]))
        if L > best_len:
            best_len = L
            long_a, long_b = a, b
    # 短边方向：中心 → 短边外侧（垂直于长边）
    long_vec = np.array([long_b[0] - long_a[0], long_b[1] - long_a[1]], dtype=np.float64)
    long_vec = long_vec / (np.linalg.norm(long_vec) + 1e-12)
    short_vec = np.array([-long_vec[1], long_vec[0]], dtype=np.float64)
    half_s = 0.5 * width_px
    c_px = (float(center_uv[0]), float(center_uv[1]))
    short_end = (c_px[0] + short_vec[0] * half_s, c_px[1] + short_vec[1] * half_s)

    # 3D：长边两端 + 中心
    za = _depth_at(depth, long_a[0], long_a[1]) or float(np.median(z_pts))
    zb = _depth_at(depth, long_b[0], long_b[1]) or float(np.median(z_pts))
    zc = _depth_at(depth, c_px[0], c_px[1]) or float(np.median(z_pts))
    pa = _unproject(long_a[0], long_a[1], za, fx, fy, cx, cy)
    pb = _unproject(long_b[0], long_b[1], zb, fx, fy, cx, cy)
    pc = _unproject(c_px[0], c_px[1], zc, fx, fy, cx, cy)

    use_base = R_cam_to_base is not None and t_cam_to_base is not None
    if use_base:
        R = np.asarray(R_cam_to_base, dtype=np.float64)
        tvec = np.asarray(t_cam_to_base, dtype=np.float64).reshape(3)
        Pa = R @ pa + tvec
        Pb = R @ pb + tvec
        Pc = R @ pc + tvec
        dxy = Pb[:2] - Pa[:2]
        n = np.linalg.norm(dxy)
        if n < 1e-4:
            return None
        long_xy = dxy / n
        if long_xy[0] < 0:
            long_xy = -long_xy
        short_xy = np.array([-long_xy[1], long_xy[0]], dtype=np.float64)
        yaw = float(np.arctan2(long_xy[1], long_xy[0]))
        length_m = float(n)
        # 短边长度：用像素比估算
        width_m = length_m * (width_px / max(length_px, 1.0))
        method = "topmask+minAreaRect+base"
        yaw_source = "base_3d"
        center_base = Pc
    else:
        long_xy = long_vec.copy()
        if long_xy[0] < 0:
            long_xy = -long_xy
        short_xy = np.array([-long_xy[1], long_xy[0]], dtype=np.float64)
        yaw = yaw_img
        # 粗糙米制：用中心深度把像素边长换成米
        length_m = float(length_px * zc / fx)
        width_m = float(width_px * zc / fy)
        method = "topmask+minAreaRect+image"
        yaw_source = "image_rect"
        center_base = None

    return BoxYawEstimate(
        yaw_rad=yaw,
        long_axis_xy=long_xy.astype(np.float64),
        short_axis_xy=short_xy.astype(np.float64),
        center_base=center_base.astype(np.float64) if center_base is not None else None,
        center_cam=pc.astype(np.float64),
        length_m=length_m,
        width_m=width_m,
        n_points=int(u.size),
        method=method,
        image_corners=corners,
        long_ends_px=(long_a, long_b),
        short_arrow_px=(c_px, short_end),
        yaw_source=yaw_source,
    )


def fuse_aruco_into_box_yaw(
    depth_est: BoxYawEstimate | None,
    frame_bgr,
    box: dict,
    *,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    R_cam_to_base: np.ndarray | None = None,
    t_cam_to_base: np.ndarray | None = None,
    aruco_cfg: dict | None = None,
) -> tuple[BoxYawEstimate | None, object | None]:
    """有 ArUco 时用其覆盖朝向；尺寸/中心仍优先 depth。返回 (est, aruco_est|None)。"""
    from lib.vision.aruco_yaw import detect_aruco_yaw

    cfg = aruco_cfg or {}
    if not bool(cfg.get("enabled", False)):
        return depth_est, None
    if frame_bgr is None:
        return depth_est, None

    aruco = detect_aruco_yaw(
        np.asarray(frame_bgr),
        fx=fx,
        fy=fy,
        cx=cx,
        cy=cy,
        R_cam_to_base=R_cam_to_base,
        t_cam_to_base=t_cam_to_base,
        box=box,
        dictionary=str(cfg.get("dictionary", "DICT_4X4_50")),
        marker_id=int(cfg.get("marker_id", 0)),
        marker_size_m=float(cfg.get("marker_size_m", 0.025)),
        long_axis=str(cfg.get("long_axis", "x")),
        yaw_offset_deg=float(cfg.get("yaw_offset_deg", 0.0)),
        require_in_box=bool(cfg.get("require_in_box", True)),
    )
    if aruco is None:
        return depth_est, None

    if depth_est is None:
        # 仅 ArUco：占位尺寸，跳过 L/W 扁盒检查时用
        fused = BoxYawEstimate(
            yaw_rad=aruco.yaw_rad,
            long_axis_xy=aruco.long_axis_xy,
            short_axis_xy=aruco.short_axis_xy,
            center_base=aruco.center_base,
            center_cam=aruco.center_cam,
            length_m=float(cfg.get("marker_size_m", 0.025)) * 4.0,
            width_m=float(cfg.get("marker_size_m", 0.025)) * 2.0,
            n_points=4,
            method="aruco_only",
            image_corners=[(float(p[0]), float(p[1])) for p in aruco.corners_px],
            long_ends_px=(
                (float(aruco.corners_px[0, 0]), float(aruco.corners_px[0, 1])),
                (float(aruco.corners_px[1, 0]), float(aruco.corners_px[1, 1])),
            ),
            short_arrow_px=None,
            yaw_source=aruco.yaw_source,
        )
        return fused, aruco

    fused = BoxYawEstimate(
        yaw_rad=aruco.yaw_rad,
        long_axis_xy=aruco.long_axis_xy.copy(),
        short_axis_xy=aruco.short_axis_xy.copy(),
        center_base=depth_est.center_base,
        center_cam=depth_est.center_cam,
        length_m=depth_est.length_m,
        width_m=depth_est.width_m,
        n_points=depth_est.n_points,
        method=f"aruco+{depth_est.method}",
        image_corners=list(depth_est.image_corners),
        long_ends_px=depth_est.long_ends_px,
        short_arrow_px=depth_est.short_arrow_px,
        yaw_source=aruco.yaw_source,
    )
    return fused, aruco


def project_base_xy_to_pixel(
    p_base_xy: np.ndarray,
    z_base: float,
    *,
    R: np.ndarray,
    t: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
) -> tuple[float, float] | None:
    p_base = np.array([p_base_xy[0], p_base_xy[1], z_base], dtype=np.float64)
    p_cam = R.T @ (p_base - t.reshape(3))
    if p_cam[2] < 1e-4:
        return None
    return float(fx * p_cam[0] / p_cam[2] + cx), float(fy * p_cam[1] / p_cam[2] + cy)


def draw_box_yaw_overlay(
    draw,
    est: BoxYawEstimate,
    box: dict,
    *,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    R: np.ndarray | None = None,
    t: np.ndarray | None = None,
    font=None,
) -> None:
    """黄=旋转外接框/长边，品红=短边方向。"""
    x1, y1 = float(box["x1"]), float(box["y1"])

    if est.image_corners and len(est.image_corners) == 4:
        seq = est.image_corners + [est.image_corners[0]]
        for i in range(4):
            a, b = seq[i], seq[i + 1]
            draw.line((a[0], a[1], b[0], b[1]), fill=(255, 220, 0), width=3)

    if est.long_ends_px is not None:
        a, b = est.long_ends_px
        draw.line((a[0], a[1], b[0], b[1]), fill=(0, 200, 255), width=4)

    if est.short_arrow_px is not None:
        a, b = est.short_arrow_px
        draw.line((a[0], a[1], b[0], b[1]), fill=(255, 0, 180), width=3)
        draw.ellipse((b[0] - 4, b[1] - 4, b[0] + 4, b[1] + 4), fill=(255, 0, 180))

    yaw_deg = float(np.degrees(est.yaw_rad))
    label = (
        f"long yaw={yaw_deg:.1f}° [{est.yaw_source}]  "
        f"L={est.length_m:.2f}m W={est.width_m:.2f}m  n={est.n_points}"
    )
    draw.text((x1, max(4, y1 - 18)), label, fill=(255, 220, 0), font=font)


约定：码贴在物体顶面。默认用 marker +X（OpenCV 角点 0→1）在 base XY 的投影作为长边方向；
可用 long_axis / yaw_offset_deg 对齐你实际贴纸方向。
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

DICT_MAP = {
    "DICT_4X4_50": cv2.aruco.DICT_4X4_50,
    "DICT_4X4_100": cv2.aruco.DICT_4X4_100,
    "DICT_4X4_250": cv2.aruco.DICT_4X4_250,
    "DICT_4X4_1000": cv2.aruco.DICT_4X4_1000,
    "4X4": cv2.aruco.DICT_4X4_50,
    "DICT_4X4": cv2.aruco.DICT_4X4_50,
}


@dataclass
class ArucoYawEstimate:
    yaw_rad: float
    long_axis_xy: np.ndarray
    short_axis_xy: np.ndarray
    center_cam: np.ndarray
    center_base: np.ndarray | None
    marker_id: int
    corners_px: np.ndarray  # (4, 2)
    rvec: np.ndarray
    tvec: np.ndarray
    method: str = "aruco_pnp"
    yaw_source: str = "aruco_base"


def _dictionary(name: str):
    key = str(name).strip()
    if key not in DICT_MAP:
        raise ValueError(f"不支持的 ArUco 字典: {name}；可选 {list(DICT_MAP)}")
    return cv2.aruco.getPredefinedDictionary(DICT_MAP[key])


def _marker_in_box(corners: np.ndarray, box: dict | None, *, margin: float = 0.05) -> bool:
    if box is None:
        return True
    c = corners.reshape(-1, 2).mean(axis=0)
    x1, y1 = float(box["x1"]), float(box["y1"])
    x2, y2 = float(box["x2"]), float(box["y2"])
    bw, bh = max(1.0, x2 - x1), max(1.0, y2 - y1)
    x1 -= bw * margin
    x2 += bw * margin
    y1 -= bh * margin
    y2 += bh * margin
    return bool(x1 <= c[0] <= x2 and y1 <= c[1] <= y2)


def detect_aruco_yaw(
    frame_bgr: np.ndarray,
    *,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    R_cam_to_base: np.ndarray | None = None,
    t_cam_to_base: np.ndarray | None = None,
    box: dict | None = None,
    dictionary: str = "DICT_4X4_50",
    marker_id: int = 0,
    marker_size_m: float = 0.025,
    long_axis: str = "x",
    yaw_offset_deg: float = 0.0,
    require_in_box: bool = True,
    dist_coeffs: np.ndarray | None = None,
) -> ArucoYawEstimate | None:
    """在 RGB 上检测指定 ArUco，解 PnP，得到 base 水平长边方向。"""
    if frame_bgr is None or frame_bgr.size == 0:
        return None
    size = float(marker_size_m)
    if size <= 1e-4:
        return None

    dict_try = [str(dictionary).strip()]
    # Dictionary4X4 常见两种；同 id 图案不同，检不到时自动试另一套
    for alt in ("DICT_4X4_50", "DICT_4X4_1000", "DICT_4X4_100", "DICT_4X4_250"):
        if alt not in dict_try:
            dict_try.append(alt)

    last_ids = None
    for dict_name in dict_try:
        try:
            aruco_dict = _dictionary(dict_name)
        except ValueError:
            continue
        params = cv2.aruco.DetectorParameters()
        if hasattr(params, "minMarkerPerimeterRate"):
            params.minMarkerPerimeterRate = 0.02
        detector = cv2.aruco.ArucoDetector(aruco_dict, params)
        corners, ids, _rej = detector.detectMarkers(frame_bgr)
        last_ids = ids
        if ids is None or len(ids) == 0:
            continue

        candidates: list[tuple[float, int, np.ndarray, str]] = []
        for i, mid in enumerate(ids.flatten().tolist()):
            c = corners[i][0].astype(np.float32)
            if int(mid) != int(marker_id):
                continue
            if require_in_box and box is not None and not _marker_in_box(c, box):
                continue
            area = float(cv2.contourArea(c))
            candidates.append((area, int(mid), c, dict_name))

        if not candidates and not require_in_box:
            for i, mid in enumerate(ids.flatten().tolist()):
                if int(mid) != int(marker_id):
                    continue
                c = corners[i][0].astype(np.float32)
                candidates.append(
                    (float(cv2.contourArea(c)), int(mid), c, dict_name)
                )

        if not candidates:
            continue

        candidates.sort(key=lambda x: x[0], reverse=True)
        _area, mid, c, used_dict = candidates[0]
        break
    else:
        return None

    half = size * 0.5
    # 与 handeye opencv_aruco_pose_node 一致的物体点顺序
    obj_pts = np.array(
        [
            [-half, half, 0.0],
            [half, half, 0.0],
            [half, -half, 0.0],
            [-half, -half, 0.0],
        ],
        dtype=np.float64,
    )
    K = np.array(
        [[float(fx), 0.0, float(cx)], [0.0, float(fy), float(cy)], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    D = (
        np.zeros(5, dtype=np.float64)
        if dist_coeffs is None
        else np.asarray(dist_coeffs, dtype=np.float64).reshape(-1)
    )
    ok, rvec, tvec = cv2.solvePnP(
        obj_pts, c.astype(np.float64), K, D, flags=cv2.SOLVEPNP_ITERATIVE
    )
    if not ok:
        return None

    R_cm, _ = cv2.Rodrigues(rvec)
    t_cam = tvec.reshape(3)
    axis_name = str(long_axis).strip().lower()
    if axis_name in ("y", "1", "marker_y"):
        axis_cam = R_cm[:, 1].copy()
    else:
        axis_cam = R_cm[:, 0].copy()  # marker +X

    use_base = R_cam_to_base is not None and t_cam_to_base is not None
    if use_base:
        R_cb = np.asarray(R_cam_to_base, dtype=np.float64)
        t_cb = np.asarray(t_cam_to_base, dtype=np.float64).reshape(3)
        axis_base = R_cb @ axis_cam
        center_base = R_cb @ t_cam + t_cb
        long_xy = np.array([axis_base[0], axis_base[1]], dtype=np.float64)
        yaw_source = "aruco_base"
    else:
        # 无手眼：用图像平面方向（角点）
        if axis_name in ("y", "1", "marker_y"):
            # 角点 1→2 ≈ +Y
            v = c[2] - c[1]
        else:
            v = c[1] - c[0]
        long_xy = np.array([float(v[0]), float(v[1])], dtype=np.float64)
        center_base = None
        yaw_source = "aruco_image"

    n = float(np.linalg.norm(long_xy))
    if n < 1e-9:
        return None
    long_xy /= n
    off = float(yaw_offset_deg) * np.pi / 180.0
    if abs(off) > 1e-9:
        c0, s0 = float(np.cos(off)), float(np.sin(off))
        long_xy = np.array(
            [c0 * long_xy[0] - s0 * long_xy[1], s0 * long_xy[0] + c0 * long_xy[1]],
            dtype=np.float64,
        )
        n = float(np.linalg.norm(long_xy))
        long_xy /= max(n, 1e-12)

    # 与 depth yaw 相同：统一到 long_x>=0（二指爪 180° 周期）
    if long_xy[0] < 0:
        long_xy = -long_xy
    short_xy = np.array([-long_xy[1], long_xy[0]], dtype=np.float64)
    yaw = float(np.arctan2(long_xy[1], long_xy[0]))

    return ArucoYawEstimate(
        yaw_rad=yaw,
        long_axis_xy=long_xy,
        short_axis_xy=short_xy,
        center_cam=t_cam.astype(np.float64),
        center_base=center_base.astype(np.float64) if center_base is not None else None,
        marker_id=mid,
        corners_px=c.astype(np.float64),
        rvec=rvec.reshape(3).astype(np.float64),
        tvec=t_cam.astype(np.float64),
        method=f"aruco_pnp:{used_dict}",
        yaw_source=yaw_source,
    )


def draw_aruco_yaw_overlay(draw, est: ArucoYawEstimate, *, font=None) -> None:
    """绿框=ArUco；青线=角点边示意采用轴。"""
    c = est.corners_px
    for i in range(4):
        a, b = c[i], c[(i + 1) % 4]
        draw.line((a[0], a[1], b[0], b[1]), fill=(0, 255, 80), width=3)
    tip_img = (c[0] + c[1]) * 0.5
    base_img = c.mean(axis=0)
    draw.line(
        (base_img[0], base_img[1], tip_img[0], tip_img[1]),
        fill=(0, 220, 255),
        width=4,
    )
    yaw_deg = float(np.degrees(est.yaw_rad))
    draw.text(
        (float(c[0, 0]), float(max(4, c[0, 1] - 18))),
        f"ArUco id={est.marker_id} yaw={yaw_deg:.1f}° [{est.yaw_source}] {est.method}",
        fill=(0, 255, 80),
        font=font,
    )
