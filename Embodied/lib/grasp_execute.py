"""单次抓取：校验路点 → 开爪 → MoveP(Y 再 X，到位校验) → 闭爪 → via/drop/home。"""

from __future__ import annotations

import time
from typing import Any, Callable


def _xyz_err(a: list[float], b: list[float]) -> float:
    return max(abs(float(a[i]) - float(b[i])) for i in range(3))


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
) -> int:
    """成功 0；运动失败 2；超限/未到位跳过 4（跳过时尽量不留在半途）。

    grasp_q：Y 对齐段姿态（home 固定 quat）。
    grasp_q_final：若给定，转爪及之后路点使用（box yaw 模式）。
    approach_dir：盒子 yaw 时传长边方向（沿长边逼近以抓短边）。
    """
    from grasp_approach import (
        build_y_rotate_long_waypoints,
        build_y_then_x_waypoints,
        stitch_right_movej,
    )
    from grasp_params import movep_duration
    from grasp_targets import format_limit_errors

    title_movej = titles["movej"]
    title_movej_resp = titles["movej_resp"]
    title_movep = titles["movep"]
    title_movep_resp = titles["movep_resp"]
    title_claw = titles["claw"]
    title_claw_resp = titles["claw_resp"]

    claw_open = {
        "right_opening": float(args.open_pct),
        "right_speed": float(args.claw_speed),
        "right_force": float(args.claw_force),
    }
    claw_close = {
        "right_opening": float(args.close_pct),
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

    def _wait_reach(label: str, want: list[float], eps: float | None = None) -> bool:
        tol = float(reach_eps if eps is None else eps)
        if not do_send or ws is None or fetch_tcp_fn is None:
            return True
        deadline = time.time() + float(movep_duration(args, label)) + 1.5
        last = None
        while time.time() < deadline:
            tcp = fetch_tcp_fn(ws, args.accid, args.timeout)
            last = list(tcp["right_position"])
            err = _xyz_err(last, want)
            if err <= tol:
                print(f"[approach] {label} 到位 err={err:.3f}m now={last}")
                return True
            time.sleep(0.15)
        print(
            f"[skip] {label} 未到位（可能 MoveP 空成功/不可达），"
            f"目标={want} 实际={last} eps={tol}m → 不闭爪，回 home，抓下一个"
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
    # waypoints: (label, xyz, use_yaw)
    if use_box_yaw:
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

    print(
        f"[approach] waypoints={len(tagged)} → "
        f"{[(lb, 'yaw' if uy else 'home') for lb, _, uy in tagged]}"
    )

    if bool(args.y_first) and use_box_yaw and len(tagged) < 2:
        print("[skip] box-yaw 路点过少，为安全跳过本目标、不动作")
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
        if use_yaw and grasp_q_final is not None:
            print(f"[plan] MoveP → {label} 使用 yaw quat")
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
            time.sleep(0.3)
            # 原地转爪：位置几乎不变，容差略放宽
            eps = reach_eps * 1.5 if "rotate" in label else reach_eps
            if not _wait_reach(label, xyz, eps=eps):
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
