"""单次抓取：校验路点 → 开爪 → MoveP(Y 再 X，到位校验) → 闭爪 → via/drop/home。"""

from __future__ import annotations

import math
import time
from typing import Any, Callable


def _xyz_err(a: list[float], b: list[float]) -> float:
    return max(abs(float(a[i]) - float(b[i])) for i in range(3))


def _quat_ang_err_deg(q_a: list[float], q_b: list[float]) -> float:
    """两四元数姿态角差（度）；q 与 -q 等价。"""
    dot = abs(
        float(q_a[0]) * float(q_b[0])
        + float(q_a[1]) * float(q_b[1])
        + float(q_a[2]) * float(q_b[2])
        + float(q_a[3]) * float(q_b[3])
    )
    dot = min(1.0, max(0.0, dot))
    return math.degrees(2.0 * math.acos(dot))


def execute_one_grasp(
    *,
    ws: Any,
    args: Any,
    do_send: bool,
    target_xyz: list[float],
    grasp_q: list[float],
    left_p: list[float],
    left_q: list[float],
    left_hold_joint: list[float],
    home_joint: list[float],
    via_joint: list[float] | None,
    drop_joint: list[float] | None,
    send_fn: Callable[..., bool],
    fetch_tcp_fn: Callable | None,
    check_xyz_fn: Callable,
    ws_right: tuple,
    titles: dict[str, str],
    approach_dir: list[float] | None = None,
    lateral_dir: list[float] | None = None,
    grasp_q_final: list[float] | None = None,
    length_m: float = 0.0,
    width_m: float = 0.0,
) -> int:
    """成功 0；运动失败 2；超限/未到位跳过 4（跳过时尽量不留在半途）。

    grasp_q：Y 对齐段姿态（home 固定 quat）。
    grasp_q_final：若给定，转爪及之后路点使用（box yaw 模式）。
    approach_dir：盒子 yaw 时传长边方向（沿长边逼近以抓短边）。
    length_m / width_m：close_box_yaw 时传盒体尺寸。
    """
    from lib.grasp.approach import (
        build_close_box_yaw_waypoints,
        build_y_rotate_long_waypoints,
        build_y_then_x_waypoints,
        stitch_right_movej,
    )
    from lib.grasp.params import close_opening_pct, movep_duration
    from lib.grasp.targets import format_limit_errors

    title_movej = titles["movej"]
    title_movej_resp = titles["movej_resp"]
    title_movep = titles["movep"]
    title_movep_resp = titles["movep_resp"]
    title_claw = titles["claw"]
    title_claw_resp = titles["claw_resp"]

    close_pct = close_opening_pct(args, width_m if float(width_m) > 1e-6 else None)
    if bool(getattr(args, "close_from_short_side", False)) and float(width_m) > 1e-6:
        gap_m = float(width_m) * float(getattr(args, "close_short_ratio", 0.7))
        print(
            f"[claw] 闭合按短边: W={float(width_m)*100:.1f}cm × "
            f"{float(getattr(args, 'close_short_ratio', 0.7)):.2f} = {gap_m*100:.1f}cm "
            f"→ opening={close_pct:.1f}% "
            f"(max_open={float(getattr(args, 'claw_max_open_m', 0.08))*100:.0f}cm)"
        )
    else:
        print(f"[claw] 闭合用固定 close_pct={close_pct:.1f}%")

    claw_open = {
        "right_opening": float(args.open_pct),
        "right_speed": float(args.claw_speed),
        "right_force": float(args.claw_force),
    }
    claw_close = {
        "right_opening": float(close_pct),
        "right_speed": float(args.claw_speed),
        "right_force": float(args.claw_force),
    }
    reach_eps = float(
        getattr(args, "movep_reach_eps", getattr(args, "movep_reach_eps_m", 0.035))
    )
    z_min = getattr(args, "right_z_min", None)

    def _retreat_home() -> None:
        """逼近失败时右臂回 home，避免停在 Y 对齐位去夹。"""
        t_fin = float(args.time_movej_home_after_drop)
        j_home_r = stitch_right_movej(left_hold_joint, home_joint)
        print(f"[recover] MoveJ → home (right-only)  time={t_fin}s")
        send_fn(
            ws,
            args.accid,
            title_movej,
            {"time": t_fin, "joint": j_home_r},
            title_movej_resp,
            args.timeout,
            do_send,
        )
        if do_send:
            time.sleep(t_fin + 0.5)

    def _wait_reach(
        label: str,
        want: list[float],
        *,
        eps: float | None = None,
        want_quat: list[float] | None = None,
        quat_eps_deg: float | None = None,
        min_wait_s: float = 0.0,
    ) -> bool:
        """等位置到位；若给定 want_quat，还要等姿态转够（原地转 yaw 必须用）。"""
        tol = float(reach_eps if eps is None else eps)
        q_tol = float(
            quat_eps_deg
            if quat_eps_deg is not None
            else getattr(args, "movep_quat_eps_deg", 12.0)
        )
        if not do_send or ws is None or fetch_tcp_fn is None:
            return True
        t0 = time.time()
        # 额外留裕量；原地转爪时 min_wait 逼近完整 MoveP 时长，避免位置已满足就提前开下一段
        deadline = t0 + max(float(min_wait_s), float(movep_duration(args, label))) + 1.5
        last = None
        last_q = None
        while time.time() < deadline:
            tcp = fetch_tcp_fn(ws, args.accid, args.timeout)
            last = list(tcp["right_position"])
            last_q = list(tcp.get("right_quat_wxyz") or [])
            err = _xyz_err(last, want)
            q_err = (
                _quat_ang_err_deg(last_q, want_quat)
                if (want_quat is not None and len(last_q) == 4)
                else 0.0
            )
            elapsed = time.time() - t0
            pos_ok = err <= tol
            quat_ok = want_quat is None or q_err <= q_tol
            # 原地转爪：至少等到规划时长大半，再认姿态
            time_ok = elapsed >= float(min_wait_s)
            if pos_ok and quat_ok and time_ok:
                if want_quat is not None:
                    print(
                        f"[approach] {label} 到位 err={err:.3f}m  "
                        f"quat_err={q_err:.1f}°  now={last}"
                    )
                else:
                    print(f"[approach] {label} 到位 err={err:.3f}m now={last}")
                return True
            time.sleep(0.12)
        q_msg = ""
        if want_quat is not None and last_q is not None and len(last_q) == 4:
            q_msg = (
                f" quat_err={_quat_ang_err_deg(last_q, want_quat):.1f}°"
                f"(eps={q_tol}°) want={want_quat} now_q={last_q}"
            )
        print(
            f"[skip] {label} 未到位（可能 MoveP 空成功/不可达/转爪未完），"
            f"目标={want} 实际={last} eps={tol}m{q_msg} → 不闭爪，回 home，抓下一个"
        )
        return False

    # 目标点本身再检一次（任一轴超限 → 完全不动作）
    reasons = format_limit_errors(
        target_xyz,
        right_z_min=z_min,
        check_xyz=check_xyz_fn,
        ws_right=ws_right,
    )
    if reasons:
        print(
            f"[skip] 抓取目标超限，右手不动作  "
            f"xyz=[{target_xyz[0]:+.4f},{target_xyz[1]:+.4f},{target_xyz[2]:+.4f}]"
        )
        for r in reasons:
            print(f"       · {r}")
        return 4

    if do_send and ws is not None and fetch_tcp_fn is not None:
        tcp_r = fetch_tcp_fn(ws, args.accid, args.timeout)
        right_cur = list(tcp_r["right_position"])
        print(f"[approach] RIGHT now xyz={right_cur}")
    else:
        right_cur = [float(target_xyz[0]) - 0.05, 0.0, float(target_xyz[2])]
        print(f"[approach] RIGHT dry-run assume xyz={right_cur}")

    use_box_yaw = (
        approach_dir is not None
        and len(approach_dir) >= 2
        and grasp_q_final is not None
    )
    want_close = bool(getattr(args, "use_close_box_yaw", False))
    len_m = float(length_m)
    wid_m = float(width_m)
    inset_ratio = float(getattr(args, "grasp_along_inset_ratio", 0.2))
    approach_limit = float(getattr(args, "approach_limit_m", 0.0))
    # 绝对深入(米)；>=0 时优先于 ratio。null/缺省则用 ratio
    _raw_inset_m = getattr(args, "grasp_along_inset_m", None)
    inset_m_abs: float | None
    if _raw_inset_m is None or _raw_inset_m == "":
        inset_m_abs = None
    else:
        inset_m_abs = float(_raw_inset_m)
        if inset_m_abs < 0:
            inset_m_abs = None

    use_close_box_yaw = want_close and use_box_yaw and len_m > 1e-6 and wid_m > 1e-6
    if want_close and not use_close_box_yaw:
        print(
            f"[warn] 已开 use_close_box_yaw 但无法用 close 路点 "
            f"(use_box_yaw={use_box_yaw} L={len_m:.4f} W={wid_m:.4f})；"
            f"将在最终抓取点上仍应用 inset"
        )

    # waypoints: (label, xyz, use_yaw)
    if use_close_box_yaw:
        tagged = build_close_box_yaw_waypoints(
            right_cur,
            target_xyz,
            long_dir=approach_dir,  # type: ignore[arg-type]
            length_m=len_m,
            width_m=wid_m,
            rect_multiplier=float(getattr(args, "close_rect_multiplier", 2.0)),
            approach_limit_m=approach_limit,
            grasp_along_inset_ratio=inset_ratio,
            grasp_along_inset_m=inset_m_abs,
            long_standoff_m=float(getattr(args, "x_standoff_m", 0.0)),
            y_eps=float(args.approach_y_eps),
            enabled=bool(args.y_first),
        )
    elif use_box_yaw:
        standoff = float(getattr(args, "x_standoff_m", 0.0))
        tagged = build_y_rotate_long_waypoints(
            right_cur,
            target_xyz,
            long_dir=approach_dir,  # type: ignore[arg-type]
            y_eps=float(args.approach_y_eps),
            long_standoff_m=standoff,
            enabled=bool(args.y_first),
        )
    else:
        plain = build_y_then_x_waypoints(
            right_cur,
            target_xyz,
            y_eps=float(args.approach_y_eps),
            x_standoff_m=float(getattr(args, "x_standoff_m", 0.0)),
            enabled=bool(args.y_first),
        )
        tagged = [(lb, xyz, False) for lb, xyz in plain]

    # 统一按「转爪点→中心」方向重写最终 grasp 点，保证 inset 一定生效
    if (
        use_box_yaw
        and len_m > 1e-6
        and wid_m > 1e-6
        and tagged
    ):
        from lib.grasp.approach import final_along_approach_with_inset

        rot_xyz = next((xyz for lb, xyz, _ in tagged if "rotate" in lb), None)
        if rot_xyz is None:
            rot_xyz = list(right_cur)
        ax = float(target_xyz[0]) - float(rot_xyz[0])
        ay = float(target_xyz[1]) - float(rot_xyz[1])
        if math.hypot(ax, ay) < 1e-4 and approach_dir is not None:
            ax, ay = float(approach_dir[0]), float(approach_dir[1])
        if math.hypot(ax, ay) >= 1e-4:
            new_final, stop_dist, inset_m, long_m, short_m = (
                final_along_approach_with_inset(
                    target_xyz,
                    [ax, ay],
                    width_m=wid_m,
                    length_m=len_m,
                    approach_limit_m=approach_limit,
                    grasp_along_inset_ratio=inset_ratio,
                    grasp_along_inset_m=inset_m_abs,
                )
            )
            replaced = False
            for i in range(len(tagged) - 1, -1, -1):
                lb, _xyz, uy = tagged[i]
                if lb.startswith("grasp"):
                    old = tagged[i][1]
                    tagged[i] = (lb, list(new_final), uy)
                    replaced = True
                    mode = (
                        f"绝对{inset_m*100:.1f}cm"
                        if inset_m_abs is not None
                        else f"长边{long_m*100:.1f}cm×{inset_ratio:.0%}={inset_m*100:.1f}cm"
                    )
                    print(
                        f"[approach] inset 生效 ({mode}):  "
                        f"估 L={len_m*100:.1f}cm W={wid_m*100:.1f}cm → "
                        f"long={long_m*100:.1f}cm short={short_m*100:.1f}cm  "
                        f"端面(长边/2)={long_m*50:.1f}cm  "
                        f"深入={inset_m*100:.1f}cm  "
                        f"stop距中心={stop_dist*100:.1f}cm  "
                        f"limit={approach_limit*100:.1f}cm  "
                        f"grasp {[round(x,3) for x in old]} → "
                        f"{[round(x,3) for x in new_final]}"
                    )
                    break
            if not replaced:
                tagged.append(("grasp (along long)", list(new_final), True))
                print(
                    f"[approach] inset 追加 grasp: inset={inset_m*100:.1f}cm "
                    f"stop={stop_dist*100:.1f}cm final={[round(x,3) for x in new_final]}"
                )

    print(
        f"[approach] waypoints={len(tagged)} → "
        f"{[(lb, 'yaw' if uy else 'home') for lb, _, uy in tagged]}"
    )

    # 用「转爪点 → 目标」实际方向重算 yaw quat，与路点内 long_dir 翻向一致
    if (use_box_yaw or use_close_box_yaw) and grasp_q_final is not None:
        from lib.grasp.approach import grasp_quat_for_approach_dir

        rot_xyz = next((xyz for lb, xyz, _ in tagged if "rotate" in lb), None)
        if rot_xyz is not None:
            dx = float(target_xyz[0]) - float(rot_xyz[0])
            dy = float(target_xyz[1]) - float(rot_xyz[1])
            if math.hypot(dx, dy) > 1e-4:
                q_aligned = grasp_quat_for_approach_dir(
                    grasp_q, [dx, dy],
                    positive_scale=float(getattr(args, "yaw_positive_scale", 1.0)),
                )
                dang = _quat_ang_err_deg(grasp_q_final, q_aligned)
                if dang > 1.0:
                    print(
                        f"[yaw] 按交点→目标方向重算 quat "
                        f"(与估计 long 差 {dang:.1f}°，多为 180° 翻向)"
                    )
                grasp_q_final = q_aligned

    if bool(args.y_first) and (use_box_yaw or use_close_box_yaw) and len(tagged) < 2:
        print("[skip] box-yaw / close-box-yaw 路点过少，为安全跳过本目标、不动作")
        return 4
    if (
        bool(args.y_first)
        and not use_box_yaw
        and abs(float(target_xyz[0]) - float(right_cur[0]))
        > float(getattr(args, "approach_y_eps", 0.02))
        and len(tagged) < 2
    ):
        print(
            "[skip] 需要先 Y 再 X 逼近但只规划了 "
            f"{len(tagged)} 段，为安全跳过本目标、不动作"
        )
        return 4

    for label, xyz, _uy in tagged:
        wp_reasons = format_limit_errors(
            xyz,
            right_z_min=z_min,
            check_xyz=check_xyz_fn,
            ws_right=ws_right,
        )
        if wp_reasons:
            print(f"[skip] 路点 {label} 超限，右手不动作  xyz={xyz}")
            for r in wp_reasons:
                print(f"       · {r}")
            return 4

    print("[plan] claw open (before grasp)")
    ok = send_fn(
        ws,
        args.accid,
        title_claw,
        claw_open,
        title_claw_resp,
        args.timeout,
        do_send,
    )
    if do_send and not ok:
        return 2
    if do_send:
        time.sleep(0.8)

    moved = False
    for label, xyz, use_yaw in tagged:
        t_mp = movep_duration(args, label)
        q_mp = grasp_q_final if (use_yaw and grasp_q_final is not None) else grasp_q
        is_rotate = "rotate" in label
        if use_yaw and grasp_q_final is not None:
            print(f"[plan] MoveP → {label} 使用 yaw quat={[round(x, 4) for x in q_mp]}")
        else:
            print(f"[plan] MoveP → {label} 使用 home quat")
        pos14 = list(left_p) + list(left_q) + list(xyz) + list(q_mp)
        print(f"[plan] MoveP → {label} xyz={xyz}  time={t_mp}s")
        ok = send_fn(
            ws,
            args.accid,
            title_movep,
            {"time": t_mp, "pos": pos14},
            title_movep_resp,
            args.timeout,
            do_send,
        )
        if do_send and not ok:
            if moved:
                _retreat_home()
            return 2
        moved = True
        if do_send:
            # 原地转爪：不能只看 XYZ（上一拍已到位会立刻通过），必须等满时长 + 校验 quat
            if is_rotate:
                settle = max(0.0, float(t_mp) - 0.05)
                print(
                    f"[approach] {label} 等待转爪完成 ≥{settle:.2f}s "
                    f"(避免位置已满足就开下一段打断姿态)"
                )
                time.sleep(settle)
                eps = reach_eps * 1.5
                ok_pose = _wait_reach(
                    label,
                    xyz,
                    eps=eps,
                    want_quat=list(q_mp),
                    min_wait_s=0.0,
                )
                if not ok_pose:
                    # 再发一次同姿态慢速 settle，给 IK/跟踪补完角度
                    t_retry = max(float(t_mp), 2.0)
                    print(
                        f"[approach] {label} 姿态未到位，再发 settle MoveP "
                        f"time={t_retry}s"
                    )
                    ok = send_fn(
                        ws,
                        args.accid,
                        title_movep,
                        {"time": t_retry, "pos": pos14},
                        title_movep_resp,
                        args.timeout,
                        do_send,
                    )
                    if not ok:
                        _retreat_home()
                        return 2
                    time.sleep(max(0.0, t_retry - 0.05))
                    if not _wait_reach(
                        label + " settle",
                        xyz,
                        eps=eps,
                        want_quat=list(q_mp),
                        min_wait_s=0.0,
                    ):
                        _retreat_home()
                        return 4
            else:
                time.sleep(0.3)
                if not _wait_reach(label, xyz, eps=reach_eps):
                    _retreat_home()
                    return 4

    print("[plan] claw close")
    ok = send_fn(
        ws,
        args.accid,
        title_claw,
        claw_close,
        title_claw_resp,
        args.timeout,
        do_send,
    )
    if do_send and not ok:
        return 2
    if do_send:
        time.sleep(max(0.5, float(args.hold_after_grasp)))

    if args.skip_return_home:
        return 0

    if via_joint is None:
        print("[error] 需要 via_joint_14（抓后中转）")
        return 1

    t_via1 = float(args.time_movej_via_after_grasp)
    j_via = stitch_right_movej(left_hold_joint, via_joint)
    print(f"[plan] MoveJ → via (after grasp, right-only)  time={t_via1}s")
    ok = send_fn(
        ws,
        args.accid,
        title_movej,
        {"time": t_via1, "joint": j_via},
        title_movej_resp,
        args.timeout,
        do_send,
    )
    if do_send and not ok:
        return 2
    if do_send:
        time.sleep(t_via1 + 0.5)

    if not args.skip_drop and drop_joint is not None:
        t_drop = float(args.time_movej_to_drop)
        j_drop = stitch_right_movej(left_hold_joint, drop_joint)
        print(f"[plan] MoveJ → drop (right-only)  time={t_drop}s")
        ok = send_fn(
            ws,
            args.accid,
            title_movej,
            {"time": t_drop, "joint": j_drop},
            title_movej_resp,
            args.timeout,
            do_send,
        )
        if do_send and not ok:
            return 2
        if do_send:
            time.sleep(t_drop + 0.5)

        print("[plan] claw open at drop")
        ok = send_fn(
            ws,
            args.accid,
            title_claw,
            claw_open,
            title_claw_resp,
            args.timeout,
            do_send,
        )
        if do_send and not ok:
            return 2
        if do_send:
            time.sleep(0.5)

    if not args.skip_via:
        t_via2 = float(args.time_movej_to_via)
        j_via2 = stitch_right_movej(left_hold_joint, via_joint)
        print(f"[plan] MoveJ → via (after drop, right-only)  time={t_via2}s")
        ok = send_fn(
            ws,
            args.accid,
            title_movej,
            {"time": t_via2, "joint": j_via2},
            title_movej_resp,
            args.timeout,
            do_send,
        )
        if do_send and not ok:
            return 2
        if do_send:
            time.sleep(t_via2 + 0.5)

    t_fin = float(args.time_movej_home_after_drop)
    j_home_r = stitch_right_movej(left_hold_joint, home_joint)
    print(f"[plan] MoveJ → home (right-only)  time={t_fin}s")
    ok = send_fn(
        ws,
        args.accid,
        title_movej,
        {"time": t_fin, "joint": j_home_r},
        title_movej_resp,
        args.timeout,
        do_send,
    )
    if do_send and not ok:
        return 2
    if do_send:
        time.sleep(t_fin + 0.5)
    return 0
