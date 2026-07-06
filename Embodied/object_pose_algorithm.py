"""2D bbox + 深度 → 相机系 3D 点（改编自 Magpie object_pose_pkg，无 ROS 依赖）。"""

from __future__ import annotations

from typing import Any

import cv2
import numpy as np

_buffer_roi_float: dict[tuple, np.ndarray] = {}
_buffer_smoothed: dict[tuple, np.ndarray] = {}
_buffer_closed: dict[tuple, np.ndarray] = {}
_KERNEL_5x5 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))


def smooth_position(
    current: np.ndarray,
    previous: np.ndarray | None,
    alpha: float,
) -> np.ndarray:
    alpha = float(np.clip(alpha, 0.0, 1.0))
    if previous is None:
        return current
    return alpha * current + (1.0 - alpha) * previous


def _get_buf(cache: dict, shape: tuple, dtype: type) -> np.ndarray:
    key = (shape[0], shape[1])
    buf = cache.get(key)
    if buf is None or buf.shape[:2] != shape[:2]:
        buf = np.empty(shape, dtype=dtype)
        cache[key] = buf
    return buf


def get_robust_3d_centroid(
    depth_image: np.ndarray,
    encoding: str,
    cx_box: float,
    cy_box: float,
    box_width: float,
    box_height: float,
    depth_min: float,
    depth_max: float,
    roi_shrink: float,
    fx: float,
    fy: float,
    cx_cam: float,
    cy_cam: float,
    depth_percentile: float = 10.0,
    debug: bool = False,
) -> tuple[float, float, float] | None:
    """bbox ROI 内取稳健深度，反投影到彩色相机坐标系 (X,Y,Z)，单位米。"""
    if depth_image is None or depth_image.size == 0:
        return None

    img_h, img_w = depth_image.shape[:2]
    shrink = float(np.clip(roi_shrink, 0.05, 1.0))
    w_roi = int(box_width * shrink)
    h_roi = int(box_height * shrink)

    u_min = max(0, int(cx_box - w_roi / 2))
    u_max = min(img_w - 1, int(cx_box + w_roi / 2))
    v_min = max(0, int(cy_box - h_roi / 2))
    v_max = min(img_h - 1, int(cy_box + h_roi / 2))

    if u_max <= u_min or v_max <= v_min:
        return None

    roi_depth = depth_image[v_min:v_max, u_min:u_max]
    rh, rw = roi_depth.shape[:2]
    roi_float_shape = (rh, rw)

    if encoding == "16UC1":
        roi_depth_m = _get_buf(_buffer_roi_float, roi_float_shape, np.float32)
        np.multiply(roi_depth, 1.0 / 1000.0, out=roi_depth_m, dtype=np.float32)
    elif encoding == "32FC1":
        roi_depth_m = roi_depth.astype(np.float32)
    else:
        return None

    roi_depth_smoothed = _get_buf(_buffer_smoothed, roi_float_shape, np.float32)
    cv2.medianBlur(roi_depth_m, 5, dst=roi_depth_smoothed)

    valid_mask_raw = (roi_depth_smoothed >= depth_min) & (roi_depth_smoothed <= depth_max)
    valid_count = int(np.count_nonzero(valid_mask_raw))
    if valid_count < 20:
        return None

    fill_ratio = valid_count / (rh * rw)
    if fill_ratio < 0.70:
        valid_mask_8u = valid_mask_raw.view(np.uint8)
        closed_mask_8u = _get_buf(_buffer_closed, roi_float_shape, np.uint8)
        cv2.morphologyEx(valid_mask_8u, cv2.MORPH_CLOSE, _KERNEL_5x5, dst=closed_mask_8u)
        valid_mask = closed_mask_8u.view(bool)
    else:
        valid_mask = valid_mask_raw

    valid_depths = roi_depth_smoothed[valid_mask]
    if len(valid_depths) < 20:
        return None

    bins = np.arange(depth_min, depth_max + 0.05, 0.05)
    hist, bin_edges = np.histogram(valid_depths, bins=bins)

    threshold = len(valid_depths) * 0.15
    valid_peaks_indices = np.where(hist >= threshold)[0]
    if len(valid_peaks_indices) == 0:
        target_bin_idx = int(np.argmax(hist))
    else:
        target_bin_idx = valid_peaks_indices[0]

    peak_min = bin_edges[target_bin_idx]
    peak_max = bin_edges[target_bin_idx + 1]
    peak_mask = valid_mask & (roi_depth_smoothed >= peak_min) & (roi_depth_smoothed <= peak_max)
    fg_depths = roi_depth_smoothed[peak_mask]
    if len(fg_depths) == 0:
        return None

    m = cv2.moments(peak_mask.view(np.uint8))
    if m["m00"] > 0:
        u_c = u_min + m["m10"] / m["m00"]
        v_c = v_min + m["m01"] / m["m00"]
    else:
        u_c = cx_box
        v_c = cy_box

    depth_percentile = float(np.clip(depth_percentile, 0.0, 100.0))
    z_used = float(np.percentile(fg_depths, depth_percentile)) if depth_percentile > 0.0 else float(np.mean(fg_depths))

    x_center = (u_c - cx_cam) * z_used / fx
    y_center = (v_c - cy_cam) * z_used / fy

    if debug:
        import sys

        sys.stderr.write(
            f"[depth] bbox=({cx_box:.0f},{cy_box:.0f}) xyz=({x_center:.3f},{y_center:.3f},{z_used:.3f}) m\n"
        )

    return x_center, y_center, z_used
