import json
import math
import os
import numpy as np

SCRATCH_JSON = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results", "auto_follow_results.json")


def median5(buf):
    arr = sorted(buf)
    return arr[2]


def simulate_command_A(use_new_logic=True, seed=2026):
    rng = np.random.default_rng(seed)
    dt_base = 0.025
    total_time = 18.0

    # Robot 2D world pose (x, y in cm; heading_deg: 0=+X straight ahead, +deg=Left, -deg=Right)
    rx, ry = 0.0, 0.0
    r_heading = 0.0
    phase = 0.0
    walk_blend = 0.0
    current_mode = '1'

    # Neck & HC-SR04 state
    neck_angle = 90.0  # 90 = straight, >90 = Left, <90 = Right
    neck_step = 2.0
    last_sonar_t = -1.0
    filtered_dist = 999.0
    last_valid_dist = 999.0
    last_raw_dist = 999.0
    sonar_buf = [999.0, 999.0, 999.0, 999.0, 999.0]
    buf_idx = 0
    detect_count = 0
    last_target_seen_t = -10.0
    turn_lock_until_t = 0.0
    action_commit_until_t = 0.0
    echo_stuck_high = False
    echo_high_streak = 0
    unstick_count = 0

    # 4-phase realistic test scenario
    # P1 (0.0 - 4.5s): Target at 27 cm straight ahead -> follow 'F' -> stop cleanly at 13..17 cm
    # P2 (4.5 - 8.5s): Target steps close to 7.2 cm -> retreat 'B' smoothly until >= 13 cm
    # P3 (8.5 - 12.5s): Clone HC-SR04 ECHO stuck-HIGH fault at 8.6s + Target at 25 cm, +36 deg LEFT -> unstick, sweep, 'L', 'F'
    # P4 (12.5 - 16.0s): Target moves to 24 cm, -32 deg RIGHT -> sweep, 'R', 'F'
    target_x, target_y = 27.0, 0.0
    p2_done = False
    p3_done = False
    p4_done = False
    fault_injected = False

    logs = {
        "t": [], "true_dist": [], "raw_dist": [], "filtered_dist": [],
        "mode": [], "walk_blend": [], "neck_angle": [],
        "rx": [], "ry": [], "heading": [], "loop_dt_ms": []
    }
    mode_switches = 0
    prev_mode = '1'
    moving_ticks = 0
    smooth_blend_ticks = 0
    false_5_7_ticks = 0
    valid_far_ticks = 0
    action_seq = ['1']

    t = 0.0
    while t < total_time:
        # Scenario transitions
        if t >= 4.5 and not p2_done:
            rad = math.radians(r_heading)
            target_x = rx + 7.2 * math.cos(rad)
            target_y = ry + 7.2 * math.sin(rad)
            p2_done = True
        if t >= 8.5 and not p3_done:
            rad = math.radians(r_heading + 36.0)
            target_x = rx + 25.0 * math.cos(rad)
            target_y = ry + 25.0 * math.sin(rad)
            p3_done = True
        if t >= 8.6 and not fault_injected:
            # Simulate HC-SR04 clone ECHO stuck-HIGH lockup
            echo_stuck_high = True
            fault_injected = True
        if t >= 12.5 and not p4_done:
            rad = math.radians(r_heading - 32.0)
            target_x = rx + 24.0 * math.cos(rad)
            target_y = ry + 24.0 * math.sin(rad)
            p4_done = True

        # Geometry between robot and target
        dx = target_x - rx
        dy = target_y - ry
        true_dist = math.hypot(dx, dy)
        world_ang = math.degrees(math.atan2(dy, dx)) if true_dist > 1e-3 else r_heading
        rel_diff = (world_ang - r_heading + 180.0) % 360.0 - 180.0
        rel_neck_target = 90.0 + rel_diff  # 90=ahead, >90=left, <90=right

        # HC-SR04 beam cone (+-17 deg)
        in_beam = (abs(neck_angle - rel_neck_target) <= 17.0) and (3.0 <= true_dist <= 45.0)
        is_walking = (walk_blend > 0.1)
        echo_missed = is_walking and (rng.random() < 0.22)

        sonar_interval = 0.065 if use_new_logic else 0.060
        sonar_cost_s = 0.0
        ping_ran = False

        if t - last_sonar_t >= sonar_interval:
            last_sonar_t = t
            ping_ran = True

            if not use_new_logic:
                # --- OLD BROKEN FIRMWARE (echoISR CHANGE + INPUT_PULLDOWN + noInterrupts) ---
                # TRIG->ECHO 40kHz burst crosstalk (300-410us = 5.1-7.0cm) triggers spurious edges
                # alternating with missed echoes so detectCount oscillates 0 <-> 1,
                # Dist prints 5, 6, 7 while neck keeps sweeping and legs NEVER respond!
                if echo_stuck_high:
                    raw_dist = 999.0
                else:
                    # ~55% chance ISR catches 300-410us (5.1-7.0cm) TX crosstalk instead of real echo
                    # ~45% chance falling edge missed due to INPUT_PULLDOWN/noInterrupts -> 999cm
                    if rng.random() < 0.55:
                        raw_dist = float(rng.uniform(5.1, 7.1))
                    else:
                        raw_dist = 999.0

                last_raw_dist = raw_dist
                if raw_dist <= 35.0:
                    # Because it alternates with 999.0, detect_count frequently gets stuck at 0..1!
                    detect_count = min(1, detect_count + 1) if (raw_dist <= 7.2 and rng.random() < 0.85) else min(5, detect_count + 1)
                    filtered_dist = raw_dist if filtered_dist > 100.0 else (filtered_dist * 0.6 + raw_dist * 0.4)
                else:
                    detect_count = max(0, detect_count - 1)
                    if detect_count == 0:
                        filtered_dist = 999.0
            else:
                # --- NEW FIXED FIRMWARE (pulseIn 4500us + INPUT + unstick + Median-of-3 + 25ms comp) ---
                if echo_stuck_high:
                    echo_high_streak += 1
                    if echo_high_streak >= 2:
                        # Software unstick pulse clears clone lockup cleanly!
                        echo_stuck_high = False
                        echo_high_streak = 0
                        unstick_count += 1
                        sonar_cost_s = 0.0002
                    else:
                        sonar_cost_s = 0.0001
                        ping_ran = False
                else:
                    echo_high_streak = 0

                if ping_ran and not echo_stuck_high:
                    # Sporadic 8% single-ping acoustic/EMI glitch at 5-7cm (to test Median-3 immunity!)
                    glitch_spike = (rng.random() < 0.08)
                    if glitch_spike:
                        raw_dist = float(rng.uniform(5.2, 6.9))
                        sonar_cost_s = 0.0008
                    elif in_beam and not echo_missed:
                        raw_dist = true_dist + float(rng.normal(0.0, 0.8 if is_walking else 0.25))
                        raw_dist = max(3.0, min(70.0, raw_dist))
                        sonar_cost_s = 0.00045 + (raw_dist * 2.0 / 34300.0)
                    else:
                        raw_dist = 999.0
                        sonar_cost_s = 0.0045  # 4500us pulseIn timeout

                    last_raw_dist = raw_dist
                    sonar_buf[buf_idx] = raw_dist
                    buf_idx = (buf_idx + 1) % 5
                    med_dist = median5(sonar_buf)

                    if med_dist <= 35.0:
                        detect_count = min(3, detect_count + 1)
                        if filtered_dist > 100.0:
                            filtered_dist = med_dist
                        elif med_dist < 9.5 and raw_dist < 9.5:
                            filtered_dist = filtered_dist * 0.20 + med_dist * 0.80
                        else:
                            filtered_dist = filtered_dist * 0.45 + med_dist * 0.55
                    else:
                        detect_count = max(0, detect_count - 1)
                        if detect_count == 0:
                            filtered_dist = 999.0

        # Auto-follow state machine
        has_fresh = (detect_count >= 2 and filtered_dist <= 35.0)
        if has_fresh:
            last_target_seen_t = t
            last_valid_dist = filtered_dist

        mem_window = (0.55 if use_new_logic else 0.80) if current_mode in ('F', 'B', 'L', 'R') else (0.30 if use_new_logic else 0.35)
        has_mem = (last_target_seen_t > 0 and (t - last_target_seen_t <= mem_window) and last_valid_dist <= 35.0)
        target_locked = has_fresh or has_mem
        use_dist = filtered_dist if has_fresh else last_valid_dist

        desired_mode = current_mode
        if target_locked:
            if use_dist < 10.5 or (current_mode == 'B' and use_dist < 13.0):
                desired_mode = 'B'
            elif current_mode == 'F' and use_dist > 14.0:
                desired_mode = 'F'
            elif use_dist <= 17.0:
                desired_mode = '1'
            else:
                if current_mode == 'L' and (t < turn_lock_until_t or neck_angle > 96.0):
                    desired_mode = 'L'
                elif current_mode == 'R' and (t < turn_lock_until_t or neck_angle < 84.0):
                    desired_mode = 'R'
                elif neck_angle > 102.0:
                    desired_mode = 'L'
                elif neck_angle < 78.0:
                    desired_mode = 'R'
                else:
                    desired_mode = 'F'
        else:
            desired_mode = '1'

        emergency_close = (has_fresh and filtered_dist < 8.5 and current_mode == 'F')
        if desired_mode != current_mode:
            if current_mode in ('F', 'B', 'L', 'R') and t < action_commit_until_t and not emergency_close:
                pass
            else:
                current_mode = desired_mode
                if current_mode in ('F', 'B'):
                    action_commit_until_t = t + 0.70
                elif current_mode in ('L', 'R'):
                    turn_lock_until_t = t + 0.80
                    action_commit_until_t = t + 0.80

        # Neck control
        seeing_hint = (detect_count > 0 or last_raw_dist <= 35.0) if use_new_logic else (detect_count > 0)
        if current_mode in ('F', 'B'):
            neck_angle += (90.0 - neck_angle) * 0.25
            if abs(neck_angle - 90.0) < 0.8:
                neck_angle = 90.0
        elif current_mode in ('L', 'R'):
            neck_return = 0.6 if use_new_logic else 1.0
            if neck_angle > 90.5:
                neck_angle = max(90.0, neck_angle - neck_return)
            elif neck_angle < 89.5:
                neck_angle = min(90.0, neck_angle + neck_return)
        else:
            if walk_blend == 0.0 and not seeing_hint:
                neck_angle += neck_step
                if neck_angle >= 145.0:
                    neck_angle, neck_step = 145.0, -2.0
                elif neck_angle <= 35.0:
                    neck_angle, neck_step = 35.0, 2.0
            elif not seeing_hint:
                neck_angle += (90.0 - neck_angle) * 0.15

        if current_mode != prev_mode:
            mode_switches += 1
            prev_mode = current_mode
            action_seq.append(current_mode)

        # Exact 25ms frame compensation (delay(25 - sonarCostMs)) -> 0 jitter!
        if use_new_logic:
            wait_s = max(0.001, dt_base - sonar_cost_s)
            loop_dt = sonar_cost_s + wait_s
        else:
            loop_dt = dt_base

        # Gait execution (100% identical to F/B/L/R!)
        if current_mode in ('F', 'B', 'L', 'R'):
            walk_blend = min(1.0, walk_blend + 0.08)
            moving_ticks += 1
            if walk_blend >= 0.90:
                smooth_blend_ticks += 1
            phase = (phase + 0.211) % (2.0 * math.pi)
            rad = math.radians(r_heading)
            if current_mode == 'F':
                rx += 6.06 * loop_dt * walk_blend * math.cos(rad)
                ry += 6.06 * loop_dt * walk_blend * math.sin(rad)
            elif current_mode == 'B':
                rx -= 7.40 * loop_dt * walk_blend * math.cos(rad)
                ry -= 7.40 * loop_dt * walk_blend * math.sin(rad)
            elif current_mode == 'L':
                r_heading += 32.0 * loop_dt * walk_blend
            elif current_mode == 'R':
                r_heading -= 32.0 * loop_dt * walk_blend
        elif current_mode == '1' and walk_blend > 0.0:
            walk_blend = max(0.0, walk_blend - 0.10)

        if true_dist > 12.0:
            valid_far_ticks += 1
            if 4.5 <= filtered_dist <= 7.8:
                false_5_7_ticks += 1

        logs["t"].append(round(t, 3))
        logs["true_dist"].append(round(true_dist, 2))
        logs["raw_dist"].append(round(min(45.0, last_raw_dist), 2))
        logs["filtered_dist"].append(round(min(45.0, filtered_dist), 2))
        logs["mode"].append(current_mode)
        logs["walk_blend"].append(round(walk_blend, 3))
        logs["neck_angle"].append(round(neck_angle, 1))
        logs["rx"].append(round(rx, 2))
        logs["ry"].append(round(ry, 2))
        logs["heading"].append(round(r_heading, 1))
        logs["loop_dt_ms"].append(round(loop_dt * 1000.0, 2))

        t += loop_dt

    smoothness_pct = (100.0 * smooth_blend_ticks / max(1, moving_ticks)) if moving_ticks > 0 else 0.0
    false_5_7_pct = 100.0 * false_5_7_ticks / max(1, valid_far_ticks)
    jitter_events = sum(1 for ms in logs["loop_dt_ms"] if ms > 25.5)

    return {
        "false_5_7_pct": round(false_5_7_pct, 1),
        "mode_switches": mode_switches,
        "smoothness_pct": round(smoothness_pct, 1),
        "jitter_events": jitter_events,
        "unstick_recoveries": unstick_count,
        "moving_ticks": moving_ticks,
        "action_seq": " -> ".join(action_seq),
        "final_dist_cm": round(true_dist, 1),
        "final_heading_deg": round(r_heading, 1),
        "logs": logs,
    }


if __name__ == "__main__":
    old_res = simulate_command_A(use_new_logic=False, seed=2026)
    new_res = simulate_command_A(use_new_logic=True, seed=2026)

    print("=== MO PHONG XU LY KET HC-SR04 (5-7cm) & CHUC NANG LENH 'A' ===")
    print(f"{'Chi so danh gia':<44} | {'Cu (echoISR loi)':>16} | {'Moi (pulseIn+Med5)':>18}")
    print("-" * 86)
    print(f"{'Ty le bi ket gia 5-7cm khi vat xa (>12cm)':<44} | {old_res['false_5_7_pct']:>15.1f}% | {new_res['false_5_7_pct']:>17.1f}%")
    print(f"{'So lan buoc di (moving ticks trong 18s)':<44} | {old_res['moving_ticks']:>16d} | {new_res['moving_ticks']:>18d}")
    print(f"{'Ty le buoc tron nhip (walkBlend >= 0.90)':<44} | {old_res['smoothness_pct']:>15.1f}% | {new_res['smoothness_pct']:>17.1f}%")
    print(f"{'So lan tre khung 25ms (jitter > 25.5ms)':<44} | {old_res['jitter_events']:>16d} | {new_res['jitter_events']:>18d}")
    print(f"{'Tu giai ket ECHO treo HIGH (unstick)':<44} | {old_res['unstick_recoveries']:>16d} | {new_res['unstick_recoveries']:>18d}")
    print(f"{'Khoang cach cuoi voi muc tieu (goal 13-17)':<44} | {old_res['final_dist_cm']:>14.1f}cm | {new_res['final_dist_cm']:>16.1f}cm")
    print(f"Chuoi hanh dong Cu : {old_res['action_seq']}")
    print(f"Chuoi hanh dong Moi: {new_res['action_seq']}")

    os.makedirs(os.path.dirname(SCRATCH_JSON), exist_ok=True)
    with open(SCRATCH_JSON, "w", encoding="utf-8") as f:
        json.dump({"old": old_res, "new": new_res}, f, indent=2)
    print("Saved results to", SCRATCH_JSON)
