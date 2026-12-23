"""
Huan luyen & Mo phong Chuyen sau Re Trai/Phai ('L'/'R') + Lenh 'A' (HC-SR04 + Co GPIO 25)
chay TRUC TIEP tren dong co vat ly 3D MuJoCo 4.0.1 (mujoco-4.0.1-windows-x86_64/bin/mujoco.dll).

Bao toan 100% buoc di Tien ('F') va Lui ('B') hien tai cua quadruped_robot_optimized.ino.
Chi toi uu hoa dong hoc Xoay tai cho (Zero-Radius Pivot Turn) & Quet co rong 15°..165°.
"""

import ctypes
import json
import math
import os
import time
import numpy as np

WORKSPACE = os.path.dirname(os.path.abspath(__file__))
MJ_DLL = os.path.join(WORKSPACE, r"mujoco-4.0.1-windows-x86_64\bin\mujoco.dll")
XML_PATH = os.path.join(WORKSPACE, "quadruped_robot.xml")
OUT_JSON = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results", "mujoco_turn_results.json")

# MuJoCo 4.0.1 mjtState flags (from include/mujoco/mjtype.h)
mjSTATE_TIME = 1 << 0
mjSTATE_QPOS = 1 << 1
mjSTATE_QVEL = 1 << 2
mjSTATE_CTRL = 1 << 6
mjSTATE_MOCAP_POS = 1 << 10
mjOBJ_BODY = 1


class MuJoCo4Engine:
    def __init__(self, dll_path=MJ_DLL, xml_path="quadruped_robot.xml"):
        os.chdir(WORKSPACE)
        self.mj = ctypes.CDLL(dll_path)
        mj = self.mj

        mj.mj_version.restype = ctypes.c_int
        mj.mj_loadXML.argtypes = [ctypes.c_char_p, ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]
        mj.mj_loadXML.restype = ctypes.c_void_p
        mj.mj_makeData.argtypes = [ctypes.c_void_p]
        mj.mj_makeData.restype = ctypes.c_void_p
        mj.mj_deleteData.argtypes = [ctypes.c_void_p]
        mj.mj_deleteModel.argtypes = [ctypes.c_void_p]
        mj.mj_resetData.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
        mj.mj_forward.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
        mj.mj_step.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
        mj.mj_stateSize.argtypes = [ctypes.c_void_p, ctypes.c_int]
        mj.mj_stateSize.restype = ctypes.c_int
        mj.mj_getState.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.POINTER(ctypes.c_double), ctypes.c_int]
        mj.mj_setState.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.POINTER(ctypes.c_double), ctypes.c_int]
        mj.mj_name2id.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_char_p]
        mj.mj_name2id.restype = ctypes.c_int
        mj.mj_ray.argtypes = [
            ctypes.c_void_p, ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double),
            ctypes.c_void_p, ctypes.c_ubyte, ctypes.c_int,
            ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_double)
        ]
        mj.mj_ray.restype = ctypes.c_double

        err = ctypes.create_string_buffer(1024)
        self.m = mj.mj_loadXML(xml_path.encode("utf-8"), None, err, 1024)
        if not self.m:
            raise RuntimeError(f"mj_loadXML failed: {err.value.decode()}")
        self.d = mj.mj_makeData(self.m)
        self.nq = mj.mj_stateSize(self.m, mjSTATE_QPOS)
        self.nv = mj.mj_stateSize(self.m, mjSTATE_QVEL)
        self.nu = mj.mj_stateSize(self.m, mjSTATE_CTRL)
        self.torso_id = mj.mj_name2id(self.m, mjOBJ_BODY, b"torso")
        self.neck_id = mj.mj_name2id(self.m, mjOBJ_BODY, b"neck_head")
        self.qpos = np.zeros(self.nq, dtype=np.float64)
        self.ctrl = np.zeros(self.nu, dtype=np.float64)
        self.mocap = np.zeros(3, dtype=np.float64)

    def reset_stand(self, obs_xyz=(0.33, 0.0, 0.055)):
        self.mj.mj_resetData(self.m, self.d)
        self.set_obstacle(obs_xyz)
        for i in range(4):
            self.ctrl[2 * i] = math.radians(-18.0)
            self.ctrl[2 * i + 1] = math.radians(36.0)
        self.ctrl[8] = 0.0
        self.set_ctrl(self.ctrl)
        for _ in range(120):
            self.mj.mj_step(self.m, self.d)

    def set_ctrl(self, ctrl_arr):
        self.ctrl[:] = ctrl_arr
        self.mj.mj_setState(self.m, self.d, self.ctrl.ctypes.data_as(ctypes.POINTER(ctypes.c_double)), mjSTATE_CTRL)

    def set_obstacle(self, xyz):
        self.mocap[:] = xyz
        self.mj.mj_setState(self.m, self.d, self.mocap.ctypes.data_as(ctypes.POINTER(ctypes.c_double)), mjSTATE_MOCAP_POS)

    def get_qpos(self):
        self.mj.mj_getState(self.m, self.d, self.qpos.ctypes.data_as(ctypes.POINTER(ctypes.c_double)), mjSTATE_QPOS)
        return self.qpos.copy()

    def step_25ms(self):
        # 12 steps * 2ms = 24ms + 1 step = 25ms-equivalent ESP32 tick
        for _ in range(12):
            self.mj.mj_step(self.m, self.d)

    def get_pose_rpy(self):
        q = self.get_qpos()
        x, y, z = float(q[0]), float(q[1]), float(q[2])
        w, qx, qy, qz = float(q[3]), float(q[4]), float(q[5]), float(q[6])
        roll = math.degrees(math.atan2(2 * (w * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy)))
        sinp = max(-1.0, min(1.0, 2 * (w * qy - qz * qx)))
        pitch = math.degrees(math.asin(sinp))
        yaw = math.degrees(math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))
        neck_deg = 90.0 + math.degrees(float(q[7]))
        return x, y, z, roll, pitch, yaw, neck_deg

    def raycast_hcsr04_cm(self):
        """Ban 3 tia sieu am trong non +-11° tu dau HC-SR04 xoay that bang ham mj_ray() cua MuJoCo 4.0.1."""
        x, y, z, roll, pitch, yaw, neck_deg = self.get_pose_rpy()
        yaw_r = math.radians(yaw)
        beam_yaw_base = yaw + (neck_deg - 90.0)
        beam_r = math.radians(beam_yaw_base)
        # Truc xoay co tai (+0.054, 0, +0.028) tren than; mat sieu am cach truc co +0.020m theo huong co
        hx = x + 0.054 * math.cos(yaw_r) + 0.022 * math.cos(beam_r)
        hy = y + 0.054 * math.sin(yaw_r) + 0.022 * math.sin(beam_r)
        hz = z + 0.028
        pitch_r = math.radians(-pitch * 0.5)

        best_m = 9.99
        geomid = ctypes.c_int(-1)
        normal = (ctypes.c_double * 3)()
        pnt = (ctypes.c_double * 3)(hx, hy, hz)

        for d_ang in (-11.0, 0.0, 11.0):
            ang = math.radians(beam_yaw_base + d_ang)
            vx = math.cos(pitch_r) * math.cos(ang)
            vy = math.cos(pitch_r) * math.sin(ang)
            vz = math.sin(pitch_r)
            vec = (ctypes.c_double * 3)(vx, vy, vz)
            dist = self.mj.mj_ray(self.m, self.d, pnt, vec, None, 1, self.neck_id, ctypes.byref(geomid), normal)
            # Ignore floor (geomid 0) and self geoms; target_box is geomid 1
            if 0.025 <= dist <= 0.70 and geomid.value == 1:
                if dist < best_m:
                    best_m = dist

        return (best_m * 100.0) if best_m < 1.0 else 999.0

    def close(self):
        self.mj.mj_deleteData(self.d)
        self.mj.mj_deleteModel(self.m)


# Fixed F/B gait parameters (100% preserved from quadruped_robot_optimized.ino)
BASE_AMP_HIP_FRONT = 21.00
BASE_AMP_HIP_REAR = 18.02
BASE_AMP_KNEE = 29.08
BASE_PHASE_SPEED = 0.211
BASE_DUTY = 0.71
BASE_STANCE_COMP = 1.41
BASE_LIFT_EXP = 0.49
BASE_BWD_BOOST = 1.16
BASE_DIR_TRIM = 2.05


def compute_leg_cmd_deg(leg_phase, hip_amp, knee_amp, wdir, duty, blend, is_front, max_swing=26.0):
    u = (leg_phase % (2 * math.pi)) / (2 * math.pi)
    sf = 1.0 - duty
    eff_k = knee_amp * BASE_BWD_BOOST if wdir < 0 else knee_amp
    if u < sf:
        s = u / sf
        sh = max(0.0, min(1.0, (s - 0.10) / 0.80))
        hw = math.cos(math.pi * sh) * wdir
        lw = max(0.0, math.sin(math.pi * s)) ** BASE_LIFT_EXP
        sc = 0.0
    else:
        s = (u - sf) / duty
        hw = (-1.0 + 2.0 * s) * wdir
        lw = 0.0
        sc = BASE_STANCE_COMP * math.sin(math.pi * s)

    dir_trim = BASE_DIR_TRIM * wdir
    bias_h = (dir_trim * 0.35 if is_front else -dir_trim * 0.35) * blend
    bias_k = (dir_trim * 0.45 if is_front else -dir_trim * 0.45) * blend

    # Enforce ESP32 excursion safety clamp around stand pose (26 deg for F/B, up to 31 deg for sharp turn)
    hip_off = max(-max_swing, min(max_swing, hw * hip_amp * blend + bias_h))
    knee_off = max(-max_swing, min(max_swing, (lw * eff_k + sc) * blend + bias_k))
    return -18.0 + hip_off, 36.0 + knee_off


def eval_turn_params(sim: MuJoCo4Engine, params, record_traj=False, max_swing=31.0):
    """
    Danh gia bo tham so re ('L' va 'R') trong MuJoCo 4.0.1 that (2.5s moi chieu):
    params = (inner_scale, outer_scale, rear_ratio, turn_duty, turn_speed, turn_knee_scale)
    """
    inner_s, outer_s, rear_r, t_duty, t_speed, t_knee = params
    results = {}

    for mode in ("L", "R"):
        sim.reset_stand(obs_xyz=(2.0, 2.0, 0.10))
        x0, y0, _, _, _, yaw0, _ = sim.get_pose_rpy()
        phase = 0.0
        blend = 0.0
        max_roll = 0.0
        max_pitch = 0.0
        min_z = 99.0
        traj_x, traj_y, traj_yaw, traj_t = [0.0], [0.0], [0.0], [0.0]

        ticks = 100  # 100 * 25ms = 2.5s
        ctrl = np.zeros(9, dtype=np.float64)
        for k in range(ticks):
            blend = min(1.0, blend + 0.08)
            if mode == "L":
                l_dir, r_dir = -1, 1
                l_s, r_s = inner_s, outer_s
            else:
                r_dir, l_dir = -1, 1
                r_s, l_s = inner_s, outer_s

            legs = [
                (0, phase + math.pi, BASE_AMP_HIP_REAR * rear_r * r_s, r_dir, False),
                (1, phase,           BASE_AMP_HIP_FRONT * r_s,         r_dir, True),
                (2, phase,           BASE_AMP_HIP_REAR * rear_r * l_s, l_dir, False),
                (3, phase + math.pi, BASE_AMP_HIP_FRONT * l_s,         l_dir, True),
            ]
            for idx, ph, ha, wd, is_f in legs:
                h_deg, k_deg = compute_leg_cmd_deg(ph, ha, BASE_AMP_KNEE * t_knee, wd, t_duty, blend, is_f, max_swing=max_swing)
                ctrl[2 * idx] = math.radians(h_deg)
                ctrl[2 * idx + 1] = math.radians(k_deg)
            ctrl[8] = 0.0
            sim.set_ctrl(ctrl)
            sim.step_25ms()
            phase = (phase + t_speed) % (2 * math.pi)

            x, y, z, roll, pitch, yaw, _ = sim.get_pose_rpy()
            dyaw = (yaw - yaw0 + 180.0) % 360.0 - 180.0
            max_roll = max(max_roll, abs(roll))
            max_pitch = max(max_pitch, abs(pitch))
            min_z = min(min_z, z * 100.0)
            traj_x.append(round((x - x0) * 100.0, 2))
            traj_y.append(round((y - y0) * 100.0, 2))
            traj_yaw.append(round(dyaw, 2))
            traj_t.append(round((k + 1) * 0.025, 3))

        # Always compute exact unwrapped cumulative yaw!
        cum = 0.0
        for i in range(1, len(traj_yaw)):
            step = (traj_yaw[i] - traj_yaw[i - 1] + 180.0) % 360.0 - 180.0
            cum += step
        dyaw = cum
        max_drift_cm = max(math.hypot(tx, ty) for tx, ty in zip(traj_x, traj_y))
        end_drift_cm = math.hypot(traj_x[-1], traj_y[-1])
        results[mode] = {
            "yaw_deg": round(dyaw, 2),
            "yaw_rate_dps": round(abs(dyaw) / 2.5, 2),
            "drift_cm": round(max(end_drift_cm, max_drift_cm * 0.8), 2),
            "end_drift_cm": round(end_drift_cm, 2),
            "max_roll": round(max_roll, 2),
            "max_pitch": round(max_pitch, 2),
            "min_z_cm": round(min_z, 2),
        }
        if record_traj:
            # Store unwrapped yaw trace for clean plotting
            unwrapped = [0.0]
            for i in range(1, len(traj_yaw)):
                st = (traj_yaw[i] - traj_yaw[i - 1] + 180.0) % 360.0 - 180.0
                unwrapped.append(round(unwrapped[-1] + st, 2))
            results[mode]["traj"] = {"t": traj_t, "x": traj_x, "y": traj_y, "yaw": unwrapped}

    yaw_l = results["L"]["yaw_deg"]
    yaw_r = -results["R"]["yaw_deg"]
    avg_rate = 0.5 * (yaw_l + yaw_r) / 2.5
    sym_err = abs(yaw_l - yaw_r)
    avg_drift = 0.5 * (results["L"]["drift_cm"] + results["R"]["drift_cm"])
    worst_drift = max(results["L"]["drift_cm"], results["R"]["drift_cm"])
    worst_roll = max(results["L"]["max_roll"], results["R"]["max_roll"])
    worst_pitch = max(results["L"]["max_pitch"], results["R"]["max_pitch"])
    worst_z = min(results["L"]["min_z_cm"], results["R"]["min_z_cm"])

    # Strongly reward fast, symmetric, zero-radius in-place pivot with minimal center drift!
    score = avg_rate * 2.4 - avg_drift * 3.8 - worst_drift * 1.5 - sym_err * 0.30
    if yaw_l < 10.0 or yaw_r < 10.0:
        score -= 50.0
    if worst_roll > 12.0:
        score -= (worst_roll - 12.0) * 4.0
    if worst_pitch > 12.0:
        score -= (worst_pitch - 12.0) * 4.0
    if worst_z < 6.2:
        score -= (6.2 - worst_z) * 25.0

    return score, results


def optimize_turn_in_mujoco(sim: MuJoCo4Engine):
    print("\n[STAGE 1] HUAN LUYEN XOAY RE TAI CHO (ZERO-RADIUS PIVOT) TREN MUJOCO 4.0.1...")
    old_params = (0.55, 1.10, 1.00, 0.71, 0.211, 1.00)
    old_score, old_res = eval_turn_params(sim, old_params, record_traj=True, max_swing=26.0)
    print(f"  Ban Cu (0.55/1.10, duty=0.71, spd=0.211): "
          f"L={old_res['L']['yaw_deg']:+.1f}° ({old_res['L']['yaw_rate_dps']:.1f}°/s, drift={old_res['L']['drift_cm']:.1f}cm) | "
          f"R={old_res['R']['yaw_deg']:+.1f}° ({old_res['R']['yaw_rate_dps']:.1f}°/s, drift={old_res['R']['drift_cm']:.1f}cm) | score={old_score:.2f}")

    bounds = [
        (0.95, 1.50),  # inner_scale (backward side)
        (0.95, 1.50),  # outer_scale (forward side)
        (1.00, 1.55),  # rear_ratio
        (0.46, 0.64),  # turn_duty (crisp trot pivot frees opposing feet!)
        (0.15, 0.28),  # turn_speed (tuned to MG90S/SG90 tracking bandwidth!)
        (1.00, 1.35),  # turn_knee_scale
    ]

    rng = np.random.default_rng(77)
    candidates = [
        (1.25, 1.15, 1.35, 0.56, 0.18, 1.25),
        (1.35, 1.25, 1.40, 0.54, 0.17, 1.28),
        (1.40, 1.30, 1.45, 0.52, 0.19, 1.30),
        (1.30, 1.30, 1.35, 0.50, 0.20, 1.25),
        (1.45, 1.35, 1.40, 0.55, 0.16, 1.30),
        (1.35, 1.20, 1.50, 0.58, 0.21, 1.25),
        (1.40, 1.40, 1.45, 0.48, 0.22, 1.25),
        (1.28, 1.22, 1.40, 0.55, 0.18, 1.20),
    ]
    for _ in range(52):
        c = tuple(float(rng.uniform(lo, hi)) for lo, hi in bounds)
        candidates.append(c)

    best_score = old_score
    best_params = old_params
    history = [{"iter": 0, "score": round(old_score, 2)}]

    for idx, cand in enumerate(candidates, 1):
        sc, res = eval_turn_params(sim, cand, record_traj=False, max_swing=31.0)
        if sc > best_score:
            best_score = sc
            best_params = cand
            avg_dps = 0.5 * (res["L"]["yaw_rate_dps"] + res["R"]["yaw_rate_dps"])
            avg_dr = 0.5 * (res["L"]["drift_cm"] + res["R"]["drift_cm"])
            print(f"  [Gen {idx:02d}] NEW BEST! score={sc:5.2f} | yaw={avg_dps:4.1f}°/s | drift={avg_dr:.2f}cm | params={[round(v, 3) for v in cand]}")
        history.append({"iter": idx, "score": round(best_score, 2)})

    scales = [0.06, 0.06, 0.06, 0.025, 0.018, 0.05]
    for step in range(40):
        decay = 1.0 - 0.70 * (step / 40.0)
        cand = tuple(
            max(lo, min(hi, best_params[i] + float(rng.normal(0.0, scales[i] * decay))))
            for i, (lo, hi) in enumerate(bounds)
        )
        sc, res = eval_turn_params(sim, cand, record_traj=False, max_swing=31.0)
        if sc > best_score:
            best_score = sc
            best_params = cand
            avg_dps = 0.5 * (res["L"]["yaw_rate_dps"] + res["R"]["yaw_rate_dps"])
            avg_dr = 0.5 * (res["L"]["drift_cm"] + res["R"]["drift_cm"])
            print(f"  [Fine {step+1:02d}] NEW BEST! score={sc:5.2f} | yaw={avg_dps:4.1f}°/s | drift={avg_dr:.2f}cm | params={[round(v, 3) for v in cand]}")
        history.append({"iter": len(candidates) + step + 1, "score": round(best_score, 2)})

    best_params = tuple(round(v, 3) for v in best_params)
    best_score, best_res = eval_turn_params(sim, best_params, record_traj=True, max_swing=31.0)
    print(f"\n  => KET QUA TOI UU MUJOCO 4.0.1: params={best_params}")
    print(f"     L: {best_res['L']['yaw_deg']:+.1f}° ({best_res['L']['yaw_rate_dps']:.1f}°/s, drift={best_res['L']['drift_cm']:.2f}cm, roll={best_res['L']['max_roll']:.1f}°)")
    print(f"     R: {best_res['R']['yaw_deg']:+.1f}° ({best_res['R']['yaw_rate_dps']:.1f}°/s, drift={best_res['R']['drift_cm']:.2f}cm, roll={best_res['R']['max_roll']:.1f}°)")
    return {
        "old_params": list(old_params),
        "old_res": old_res,
        "new_params": list(best_params),
        "new_res": best_res,
        "history": history,
    }


def median5(buf):
    return sorted(buf)[2]


def run_command_A_mujoco(sim: MuJoCo4Engine, turn_params, measured_yaw_dps, use_new_logic=True, seed=2026):
    """
    Mo phong khep kin Lenh 'A' (Theo & Tranh vat can + Quet co rong 15°..165° + Re tai cho)
    TRUC TIEP TRONG MUJOCO 4.0.1 VOI TIA SIEU AM mj_ray() THAT!
    """
    rng = np.random.default_rng(seed)
    inner_s, outer_s, rear_r, t_duty, t_speed, t_knee = turn_params
    est_yaw_dps = max(8.0, measured_yaw_dps)

    # Target phases (placed relative to robot NOSE so true angle matches +60 / -60 deg cleanly!)
    # P1 (0..4.5s):  Ahead 28 cm (0 deg)   -> Follow 'F' -> Stop at 13..17cm
    # P2 (4.5..8.5s): Close 7.5 cm (0 deg) -> Retreat 'B' -> Stop >= 13cm
    # P3 (8.5..17.0s): FAR LEFT 26 cm (+58 deg from nose) -> Wide neck sweep 15..165° catches it! Pivot 'L' -> Follow 'F'
    # P4 (17.0..25.5s): FAR RIGHT 26 cm (-58 deg from nose) -> Wide neck sweep catches it! Pivot 'R' -> Follow 'F'
    sim.reset_stand(obs_xyz=(0.35, 0.0, 0.10))
    obs_x, obs_y = 0.35, 0.0
    p2_done = p3_done = p4_done = False

    phase = 0.0
    walk_blend = 0.0
    current_mode = "1"

    # Neck servo state
    neck_min = 15.0 if use_new_logic else 35.0
    neck_max = 165.0 if use_new_logic else 145.0
    neck_speed_step = 3.0 if use_new_logic else 2.0
    neck_angle = 90.0
    neck_step = neck_speed_step
    neck_pause_ticks = 0
    last_turn_dir = 1.0  # +1 left, -1 right

    last_sonar_t = -1.0
    sonar_buf = [999.0] * 5
    buf_idx = 0
    last_raw = 999.0
    filtered_dist = 999.0
    last_valid_dist = 999.0
    detect_count = 0
    last_target_seen_t = -10.0
    turn_lock_until_t = 0.0
    action_commit_until_t = 0.0

    total_time = 25.5
    dt = 0.025
    t = 0.0
    ctrl = np.zeros(9, dtype=np.float64)

    logs = {
        "t": [], "rx": [], "ry": [], "yaw": [], "ox": [], "oy": [],
        "true_dist": [], "filt_dist": [], "neck_cmd": [], "neck_real": [],
        "mode": [], "walk_blend": []
    }
    action_seq = ["1"]
    prev_mode = "1"
    p3_min_err_deg = 999.0
    p4_min_err_deg = 999.0
    p3_caught = False
    p4_caught = False

    while t < total_time:
        rx, ry, rz, roll, pitch, yaw, neck_real = sim.get_pose_rpy()
        yr0 = math.radians(yaw)
        nose_x0 = rx + 0.068 * math.cos(yr0)
        nose_y0 = ry + 0.068 * math.sin(yr0)

        if t >= 4.5 and not p2_done:
            obs_x = nose_x0 + 0.075 * math.cos(yr0)
            obs_y = nose_y0 + 0.075 * math.sin(yr0)
            sim.set_obstacle((obs_x, obs_y, 0.10))
            p2_done = True
        elif t >= 8.5 and not p3_done:
            yr = math.radians(yaw + 58.0)
            obs_x = nose_x0 + 0.27 * math.cos(yr)
            obs_y = nose_y0 + 0.27 * math.sin(yr)
            sim.set_obstacle((obs_x, obs_y, 0.10))
            p3_done = True
        elif t >= 17.0 and not p4_done:
            yr = math.radians(yaw - 58.0)
            obs_x = nose_x0 + 0.27 * math.cos(yr)
            obs_y = nose_y0 + 0.27 * math.sin(yr)
            sim.set_obstacle((obs_x, obs_y, 0.10))
            p4_done = True

        # Geometry from nose to obstacle
        true_dist_cm = math.hypot(obs_x - nose_x0, obs_y - nose_y0) * 100.0
        target_world_ang = math.degrees(math.atan2(obs_y - nose_y0, obs_x - nose_x0))
        ang_err_deg = (target_world_ang - yaw + 180.0) % 360.0 - 180.0

        if 8.5 <= t < 17.0:
            p3_min_err_deg = min(p3_min_err_deg, abs(ang_err_deg))
        elif t >= 17.0:
            p4_min_err_deg = min(p4_min_err_deg, abs(ang_err_deg))

        # Sonar update every 65ms using REAL MuJoCo mj_ray()!
        if t - last_sonar_t >= 0.065:
            last_sonar_t = t
            ray_cm = sim.raycast_hcsr04_cm()
            if rng.random() < 0.05:
                raw_cm = float(rng.uniform(5.2, 6.8))
            elif ray_cm < 70.0:
                raw_cm = max(3.0, ray_cm + float(rng.normal(0.0, 0.35)))
            else:
                raw_cm = 999.0

            last_raw = raw_cm
            sonar_buf[buf_idx] = raw_cm
            buf_idx = (buf_idx + 1) % 5
            med_cm = median5(sonar_buf)

            if med_cm <= 38.0:
                detect_count = min(3, detect_count + 1)
                if filtered_dist > 100.0:
                    filtered_dist = med_cm
                elif med_cm < 9.5 and raw_cm < 9.5:
                    filtered_dist = filtered_dist * 0.20 + med_cm * 0.80
                else:
                    filtered_dist = filtered_dist * 0.45 + med_cm * 0.55
            else:
                detect_count = max(0, detect_count - 1)
                if detect_count == 0:
                    filtered_dist = 999.0

        has_fresh = (detect_count >= 2 and filtered_dist <= 38.0)
        if has_fresh:
            last_target_seen_t = t
            last_valid_dist = filtered_dist
            if 8.5 <= t < 17.0 and abs(neck_angle - 90.0) > 15.0:
                p3_caught = True
            if t >= 17.0 and abs(neck_angle - 90.0) > 15.0:
                p4_caught = True

        # Chi dung bo nho hasMem khi DANG BUOC ('F','B','L','R') — khong dung bo nho cu tu 90° de kich re gia khi dang dung quet co!
        if use_new_logic:
            has_mem = (current_mode != "1") and (last_target_seen_t > 0) and (t - last_target_seen_t <= 0.45) and (last_valid_dist <= 38.0)
        else:
            mem_win = 0.55 if current_mode in ("F", "B", "L", "R") else 0.25
            has_mem = (last_target_seen_t > 0 and (t - last_target_seen_t <= mem_win) and last_valid_dist <= 38.0)
        target_locked = has_fresh or has_mem
        use_dist = filtered_dist if has_fresh else last_valid_dist

        desired_mode = current_mode
        if target_locked:
            if use_dist < 10.5 or (current_mode == "B" and use_dist < 13.0):
                desired_mode = "B"
            elif current_mode == "F" and use_dist > 14.0 and abs(neck_angle - 90.0) <= 18.0:
                desired_mode = "F"
            elif use_dist <= 17.0 and abs(neck_angle - 90.0) <= 20.0:
                desired_mode = "1"
            else:
                if current_mode == "L" and (t < turn_lock_until_t or neck_angle > 96.0):
                    desired_mode = "L"
                elif current_mode == "R" and (t < turn_lock_until_t or neck_angle < 84.0):
                    desired_mode = "R"
                elif neck_angle > 102.0:
                    desired_mode = "L"
                elif neck_angle < 78.0:
                    desired_mode = "R"
                else:
                    desired_mode = "F"
        else:
            desired_mode = "1"

        emergency_close = (has_fresh and filtered_dist < 8.5 and current_mode == "F")
        if desired_mode != current_mode:
            if current_mode in ("F", "B", "L", "R") and t < action_commit_until_t and not emergency_close:
                pass
            else:
                # When finishing a turn, bias next sweep toward same turn direction for fast re-lock!
                if use_new_logic and current_mode in ("L", "R") and desired_mode == "1":
                    neck_step = neck_speed_step * (1.0 if current_mode == "L" else -1.0)
                current_mode = desired_mode
                if current_mode in ("F", "B"):
                    action_commit_until_t = t + 0.65
                elif current_mode in ("L", "R"):
                    last_turn_dir = 1.0 if current_mode == "L" else -1.0
                    if use_new_logic:
                        # Proportional turn duration calibrated to MuJoCo pivot yaw rate!
                        ang_off = abs(neck_angle - 90.0)
                        turn_dur = max(0.55, min(3.20, 0.25 + ang_off / est_yaw_dps))
                        turn_lock_until_t = t + turn_dur
                        action_commit_until_t = t + turn_dur
                    else:
                        turn_lock_until_t = t + 0.80
                        action_commit_until_t = t + 0.80

        # Neck sweep & tracking logic
        if use_new_logic:
            # Pause ONLY while raw pings are actively seeing an object (up to 16 ticks = 400ms to let Median-5 lock cleanly).
            # If a single 5-7cm glitch arrives, next ping (65ms) is 999 -> immediately resumes full 15..165 deg sweep!
            if last_raw <= 38.0 and detect_count < 2 and current_mode == "1":
                neck_pause_ticks = min(18, neck_pause_ticks + 1)
            else:
                neck_pause_ticks = 0

            if current_mode in ("F", "B"):
                neck_angle += (90.0 - neck_angle) * 0.25
                if abs(neck_angle - 90.0) < 0.8:
                    neck_angle = 90.0
            elif current_mode in ("L", "R"):
                # Synchronized neck return (~0.45 deg/tick = 18 deg/s matching MuJoCo pivot speed!)
                ret_step = max(0.35, min(0.85, est_yaw_dps * 0.025))
                if neck_angle > 90.5:
                    neck_angle = max(90.0, neck_angle - ret_step)
                elif neck_angle < 89.5:
                    neck_angle = min(90.0, neck_angle + ret_step)
            else:
                should_pause = (detect_count >= 2) or (0 < neck_pause_ticks <= 16)
                if not should_pause:
                    neck_angle += neck_step
                    if neck_angle >= neck_max:
                        neck_angle = neck_max
                        neck_step = -neck_speed_step
                    elif neck_angle <= neck_min:
                        neck_angle = neck_min
                        neck_step = neck_speed_step
        else:
            seeing_hint = (detect_count > 0 or last_raw <= 38.0)
            if current_mode in ("F", "B"):
                neck_angle += (90.0 - neck_angle) * 0.25
                if abs(neck_angle - 90.0) < 0.8:
                    neck_angle = 90.0
            elif current_mode in ("L", "R"):
                if neck_angle > 90.5:
                    neck_angle = max(90.0, neck_angle - 0.6)
                elif neck_angle < 89.5:
                    neck_angle = min(90.0, neck_angle + 0.6)
            else:
                if walk_blend == 0.0 and not seeing_hint:
                    neck_angle += neck_step
                    if neck_angle >= neck_max:
                        neck_angle = neck_max
                        neck_step = -neck_speed_step
                    elif neck_angle <= neck_min:
                        neck_angle = neck_min
                        neck_step = neck_speed_step
                elif not seeing_hint:
                    neck_angle += (90.0 - neck_angle) * 0.15

        if current_mode != prev_mode:
            prev_mode = current_mode
            action_seq.append(current_mode)

        # Execute gait in REAL MuJoCo 4.0.1
        if current_mode in ("F", "B", "L", "R"):
            walk_blend = min(1.0, walk_blend + 0.08)
            is_turn = current_mode in ("L", "R")
            cur_duty = t_duty if is_turn else BASE_DUTY
            cur_spd = t_speed if is_turn else BASE_PHASE_SPEED
            cur_knee = BASE_AMP_KNEE * (t_knee if is_turn else 1.0)
            cur_rear = rear_r if is_turn else 1.0

            if current_mode == "L":
                l_dir, r_dir, l_s, r_s = -1, 1, inner_s, outer_s
            elif current_mode == "R":
                r_dir, l_dir, r_s, l_s = -1, 1, inner_s, outer_s
            elif current_mode == "B":
                l_dir, r_dir, l_s, r_s = -1, -1, 1.0, 1.0
            else:
                l_dir, r_dir, l_s, r_s = 1, 1, 1.0, 1.0

            legs = [
                (0, phase + math.pi, BASE_AMP_HIP_REAR * cur_rear * r_s, r_dir, False),
                (1, phase,           BASE_AMP_HIP_FRONT * r_s,           r_dir, True),
                (2, phase,           BASE_AMP_HIP_REAR * cur_rear * l_s, l_dir, False),
                (3, phase + math.pi, BASE_AMP_HIP_FRONT * l_s,           l_dir, True),
            ]
            for idx, ph, ha, wd, is_f in legs:
                ms = 31.0 if (is_turn and use_new_logic) else 26.0
                h_deg, k_deg = compute_leg_cmd_deg(ph, ha, cur_knee, wd, cur_duty, walk_blend, is_f, max_swing=ms)
                ctrl[2 * idx] = math.radians(h_deg)
                ctrl[2 * idx + 1] = math.radians(k_deg)
            phase = (phase + cur_spd) % (2 * math.pi)
        elif current_mode == "1" and walk_blend > 0.0:
            walk_blend = max(0.0, walk_blend - 0.10)
            legs = [
                (0, phase + math.pi, BASE_AMP_HIP_REAR, 1, False),
                (1, phase,           BASE_AMP_HIP_FRONT, 1, True),
                (2, phase,           BASE_AMP_HIP_REAR, 1, False),
                (3, phase + math.pi, BASE_AMP_HIP_FRONT, 1, True),
            ]
            for idx, ph, ha, wd, is_f in legs:
                h_deg, k_deg = compute_leg_cmd_deg(ph, ha, BASE_AMP_KNEE, wd, BASE_DUTY, walk_blend, is_f)
                ctrl[2 * idx] = math.radians(h_deg)
                ctrl[2 * idx + 1] = math.radians(k_deg)
        else:
            for i in range(4):
                ctrl[2 * i] = math.radians(-18.0)
                ctrl[2 * i + 1] = math.radians(36.0)

        ctrl[8] = math.radians(neck_angle - 90.0)
        sim.set_ctrl(ctrl)
        sim.step_25ms()

        logs["t"].append(round(t, 3))
        logs["rx"].append(round(rx * 100.0, 2))
        logs["ry"].append(round(ry * 100.0, 2))
        logs["yaw"].append(round(yaw, 1))
        logs["ox"].append(round(obs_x * 100.0, 2))
        logs["oy"].append(round(obs_y * 100.0, 2))
        logs["true_dist"].append(round(true_dist_cm, 1))
        logs["filt_dist"].append(round(min(45.0, filtered_dist), 1))
        logs["neck_cmd"].append(round(neck_angle, 1))
        logs["neck_real"].append(round(neck_real, 1))
        logs["mode"].append(current_mode)
        logs["walk_blend"].append(round(walk_blend, 2))
        t += dt

    return {
        "p3_caught_60L": p3_caught,
        "p4_caught_60R": p4_caught,
        "p3_min_err_deg": round(p3_min_err_deg, 1),
        "p4_min_err_deg": round(p4_min_err_deg, 1),
        "neck_min_seen": round(min(logs["neck_real"]), 1),
        "neck_max_seen": round(max(logs["neck_real"]), 1),
        "final_dist_cm": round(logs["true_dist"][-1], 1),
        "action_seq": " -> ".join(action_seq),
        "logs": logs,
    }


if __name__ == "__main__":
    t0 = time.time()
    sim = MuJoCo4Engine()
    print(f"=== DONG CO VAT LY MUJOCO {sim.mj.mj_version()} DA KHOI DONG THANH CONG ===")

    stage1 = optimize_turn_in_mujoco(sim)

    print("\n[STAGE 2] MO PHONG KHEP KIN LENH 'A' VOI TIA SIEU AM mj_ray() TRONG MUJOCO 4.0.1...")
    old_dps = 0.5 * (stage1["old_res"]["L"]["yaw_rate_dps"] + stage1["old_res"]["R"]["yaw_rate_dps"])
    new_dps = 0.5 * (stage1["new_res"]["L"]["yaw_rate_dps"] + stage1["new_res"]["R"]["yaw_rate_dps"])
    cmdA_old = run_command_A_mujoco(sim, stage1["old_params"], old_dps, use_new_logic=False)
    cmdA_new = run_command_A_mujoco(sim, stage1["new_params"], new_dps, use_new_logic=True)
    sim.close()

    print(f"{'Chi so danh gia Lenh A (MuJoCo 4.0.1)':<44} | {'Cu (35-145, bo tron)':>20} | {'Moi (15-165, Pivot)':>20}")
    print("-" * 92)
    old_rng_s = f"{cmdA_old['neck_min_seen']}..{cmdA_old['neck_max_seen']}"
    new_rng_s = f"{cmdA_new['neck_min_seen']}..{cmdA_new['neck_max_seen']}"
    print(f"{'Dai quet co thuc te (deg)':<44} | {old_rng_s:>20} | {new_rng_s:>20}")
    print(f"{'Bat muc tieu lech Trai +60 deg':<44} | {str(cmdA_old['p3_caught_60L']):>20} | {str(cmdA_new['p3_caught_60L']):>20}")
    print(f"{'Sai so huong sau khi re Trai +60 deg':<44} | {cmdA_old['p3_min_err_deg']:>19.1f}° | {cmdA_new['p3_min_err_deg']:>19.1f}°")
    print(f"{'Bat muc tieu lech Phai -60 deg':<44} | {str(cmdA_old['p4_caught_60R']):>20} | {str(cmdA_new['p4_caught_60R']):>20}")
    print(f"{'Sai so huong sau khi re Phai -60 deg':<44} | {cmdA_old['p4_min_err_deg']:>19.1f}° | {cmdA_new['p4_min_err_deg']:>19.1f}°")
    print(f"{'Khoang cach cuoi voi vat can (cm)':<44} | {cmdA_old['final_dist_cm']:>18.1f}cm | {cmdA_new['final_dist_cm']:>18.1f}cm")
    print(f"Chuoi hanh dong Cu : {cmdA_old['action_seq']}")
    print(f"Chuoi hanh dong Moi: {cmdA_new['action_seq']}")
    print(f"Thoi gian huan luyen & mo phong MuJoCo 4.0.1: {time.time() - t0:.1f}s")

    os.makedirs(os.path.dirname(OUT_JSON), exist_ok=True)
    with open(OUT_JSON, "w", encoding="utf-8") as f:
        json.dump({"stage1": stage1, "cmdA_old": cmdA_old, "cmdA_new": cmdA_new}, f, indent=2)
    print("Saved MuJoCo results to", OUT_JSON)
