"""
So sanh & Toi uu Hoa Do Muot (Smoothness) tren MuJoCo 4.0.1 tu phan tich video demo .mp4:
  - Baseline: Ban cu 40 Hz (25 ms) diagonal trot (lech pha PWM 50 Hz -> khung 10 Hz!)
  - Ung vien A: 50 Hz (20 ms) C2-Smooth 4-Beat Walk / Amble (3 chan luon cham dat!)
  - Ung vien B: 50 Hz (20 ms) C2-Smooth Diagonal Trot (song cycloid + sin^2 em!)
  - Kiem thu tren chieu truc tron (mu=0.40) & san go bam (mu=0.85) + lech co khi 8% + IMU Yaw-Hold
"""

import ctypes
import json
import math
import os
import time
import numpy as np
from PIL import Image, ImageDraw, ImageFont

WORKSPACE = os.path.dirname(os.path.abspath(__file__))
MJ_DLL = os.path.join(WORKSPACE, r"mujoco-4.0.1-windows-x86_64\bin\mujoco.dll")
XML_PATH = os.path.join(WORKSPACE, "quadruped_robot.xml")
SCRATCH_DIR = os.path.join(WORKSPACE, "results")
OUT_JSON = os.path.join(SCRATCH_DIR, "mujoco_50hz_smooth_results.json")
OUT_PNG = os.path.join(WORKSPACE, "ket_qua_mo_phong_di_va_re_mujoco.png")

mjSTATE_QPOS = 1 << 1
mjSTATE_CTRL = 1 << 6
mjOBJ_GEOM = 5


class MuJoCo4Sim:
    def __init__(self, xml_path=XML_PATH, dll_path=MJ_DLL):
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
        mj.mj_step.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
        mj.mj_stateSize.argtypes = [ctypes.c_void_p, ctypes.c_int]
        mj.mj_stateSize.restype = ctypes.c_int
        mj.mj_getState.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.POINTER(ctypes.c_double), ctypes.c_int]
        mj.mj_setState.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.POINTER(ctypes.c_double), ctypes.c_int]
        mj.mj_name2id.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_char_p]
        mj.mj_name2id.restype = ctypes.c_int
        mj.mj_geomDistance.argtypes = [
            ctypes.c_void_p, ctypes.c_void_p, ctypes.c_int, ctypes.c_int,
            ctypes.c_double, ctypes.POINTER(ctypes.c_double),
        ]
        mj.mj_geomDistance.restype = ctypes.c_double

        err = ctypes.create_string_buffer(1024)
        self.m = mj.mj_loadXML(xml_path.encode("utf-8"), None, err, 1024)
        if not self.m:
            raise RuntimeError(f"mj_loadXML failed: {err.value.decode()}")
        self.d = mj.mj_makeData(self.m)
        self.nq = mj.mj_stateSize(self.m, mjSTATE_QPOS)
        self.nu = mj.mj_stateSize(self.m, mjSTATE_CTRL)
        self.floor_gid = mj.mj_name2id(self.m, mjOBJ_GEOM, b"floor")
        self.foot_gids = [
            mj.mj_name2id(self.m, mjOBJ_GEOM, b"rr_foot"),
            mj.mj_name2id(self.m, mjOBJ_GEOM, b"fr_foot"),
            mj.mj_name2id(self.m, mjOBJ_GEOM, b"rl_foot"),
            mj.mj_name2id(self.m, mjOBJ_GEOM, b"fl_foot"),
        ]
        self.qpos = np.zeros(self.nq, dtype=np.float64)
        self.ctrl = np.zeros(self.nu, dtype=np.float64)

    def reset_stand(self):
        self.mj.mj_resetData(self.m, self.d)
        for i in range(4):
            self.ctrl[2 * i] = math.radians(-18.0)
            self.ctrl[2 * i + 1] = math.radians(36.0)
        self.set_ctrl(self.ctrl)
        for _ in range(140):
            self.mj.mj_step(self.m, self.d)

    def set_ctrl(self, arr):
        self.ctrl[:] = arr
        self.mj.mj_setState(self.m, self.d, self.ctrl.ctypes.data_as(ctypes.POINTER(ctypes.c_double)), mjSTATE_CTRL)

    def step_slew(self, tgt_rad, cur_rad, substeps=10):
        dt = 0.002
        lim_mg = math.radians(380.0 * dt)
        lim_sg = math.radians(330.0 * dt)
        for _ in range(substeps):
            for ch in range(8):
                lim = lim_sg if ch in (3, 7) else lim_mg
                diff = tgt_rad[ch] - cur_rad[ch]
                if diff > lim:
                    cur_rad[ch] += lim
                elif diff < -lim:
                    cur_rad[ch] -= lim
                else:
                    cur_rad[ch] = tgt_rad[ch]
            self.set_ctrl(cur_rad)
            self.mj.mj_step(self.m, self.d)
        return cur_rad

    def step_25ms_slew(self, tgt_rad, cur_rad):
        return self.step_slew(tgt_rad, cur_rad, substeps=12)

    def step_20ms_slew(self, tgt_rad, cur_rad):
        return self.step_slew(tgt_rad, cur_rad, substeps=10)

    def get_pose_rpy(self):
        self.mj.mj_getState(self.m, self.d, self.qpos.ctypes.data_as(ctypes.POINTER(ctypes.c_double)), mjSTATE_QPOS)
        q = self.qpos
        x, y, z = float(q[0]), float(q[1]), float(q[2])
        w, qx, qy, qz = float(q[3]), float(q[4]), float(q[5]), float(q[6])
        roll = math.degrees(math.atan2(2 * (w * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy)))
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (w * qy - qz * qx)))))
        yaw = math.degrees(math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))
        return x, y, z, roll, pitch, yaw

    def get_foot_clears_mm(self):
        return [
            max(0.0, float(self.mj.mj_geomDistance(self.m, self.d, self.floor_gid, gid, 0.25, None)) * 1000.0)
            for gid in self.foot_gids
        ]

    def close(self):
        self.mj.mj_deleteData(self.d)
        self.mj.mj_deleteModel(self.m)


def make_surface_xml(base_xml, out_xml, mu_slide):
    txt = open(base_xml, "r", encoding="utf-8").read()
    txt = txt.replace('friction="0.90 0.025 0.01"', f'friction="{mu_slide:.2f} 0.020 0.01"')
    txt = txt.replace('friction="0.95 0.025 0.01"', f'friction="{mu_slide:.2f} 0.020 0.01"')
    os.makedirs(os.path.dirname(out_xml), exist_ok=True)
    open(out_xml, "w", encoding="utf-8").write(txt)
    return out_xml


# ===================== BASELINE: CURRENT 40 Hz TROT =========================
CUR_WALK = {
    "ampHipFront": 20.81, "ampHipRear": 21.29,
    "ampKneeFront": 32.00, "ampKneeRear": 32.12, "ampKnee": 32.00,
    "phaseSpeed": 0.197, "dutyFactor": 0.640, "stanceKneeComp": -2.50,
    "hipCenterBias": 0.02, "rearBiasDeg": 0.57, "liftExp": 0.88,
    "bwdKneeBoost": 0.99, "dirPitchTrim": 1.63,
    "swingHipStart": 0.14, "swingHipEnd": 0.85,
    "maxHipSwing": 24.0, "maxKneeSwing": 35.5,
}

CUR_TURN = {
    "turnInnerScale": 1.034, "turnOuterScale": 1.133, "turnRearRatio": 1.042,
    "turnDutyFactor": 0.645, "turnPhaseSpeed": 0.198,
    "turnInnerKnee": 24.76, "turnOuterKnee": 26.00, "turnKneeAmp": 26.00,
    "turnStanceComp": -1.45, "turnLiftExp": 0.80, "turnHipBias": 3.33,
    "swingHipStart": 0.14, "swingHipEnd": 0.85,
    "maxHipSwing": 25.0, "maxKneeSwing": 35.0,
}

KP_YAW = 0.012
KD_YAW = 0.0022


def stance_smooth_s(s, edge=0.12):
    # C1 ease-in/out velocity blend over first & last `edge` fraction of stance
    if edge <= 0.0:
        return s
    if s < edge:
        u = s / edge
        return 0.5 * edge * u * u
    if s > 1.0 - edge:
        u = (1.0 - s) / edge
        return 1.0 - 0.5 * edge * u * u
    return 0.5 * edge + (s - edge)


def leg_cmd_walk(leg_phase, hip_amp, knee_amp, wdir, p, blend, is_front, knee_trim=0.0, c2_smooth=True):
    u = (leg_phase % (2.0 * math.pi)) / (2.0 * math.pi)
    duty = p["dutyFactor"]
    sf = 1.0 - duty
    eff_k = knee_amp * p["bwdKneeBoost"] if wdir < 0 else knee_amp
    in_sw = u < sf
    if c2_smooth:
        if in_sw:
            s = u / sf
            s_hip = s - math.sin(2.0 * math.pi * s) / (2.0 * math.pi)
            hw = math.cos(math.pi * s_hip) * wdir
            lw = 0.5 * (1.0 - math.cos(2.0 * math.pi * s))
            sc = 0.0
        else:
            s = (u - sf) / duty
            ss = stance_smooth_s(s, 0.12)
            # normalize so ss goes 0..1 cleanly
            denom = 1.0 - 0.12
            ss_n = max(0.0, min(1.0, ss / denom))
            hw = (-1.0 + 2.0 * ss_n) * wdir
            lw = 0.0
            sc = p["stanceKneeComp"] * (0.5 * (1.0 - math.cos(2.0 * math.pi * s)))
    else:
        if in_sw:
            s = u / sf
            hs, he = p["swingHipStart"], p["swingHipEnd"]
            sh = max(0.0, min(1.0, (s - hs) / max(0.30, he - hs)))
            hw = math.cos(math.pi * sh) * wdir
            lw = max(0.0, math.sin(math.pi * s)) ** p["liftExp"]
            sc = 0.0
        else:
            s = (u - sf) / duty
            hw = (-1.0 + 2.0 * s) * wdir
            lw = 0.0
            sc = p["stanceKneeComp"] * math.sin(math.pi * s)

    dt = p["dirPitchTrim"] * wdir
    rb = p["rearBiasDeg"]
    bh = (p["hipCenterBias"] + ((-rb + dt) * 0.35 if is_front else (rb - dt) * 0.35)) * blend
    bk = ((-rb + dt) * 0.45 if is_front else (rb - dt) * 0.45) * blend
    hip_off = max(-p["maxHipSwing"], min(p["maxHipSwing"], hw * hip_amp * blend + bh))
    knee_off = max(-5.0, min(p["maxKneeSwing"], (lw * eff_k + sc + knee_trim) * blend + bk))
    return -18.0 + hip_off, 36.0 + knee_off, in_sw, (u / sf if in_sw else 0.0)


def leg_cmd_turn(leg_phase, hip_amp, knee_amp, wdir, tp, blend, knee_trim=0.0, c2_smooth=True):
    u = (leg_phase % (2.0 * math.pi)) / (2.0 * math.pi)
    duty = tp["turnDutyFactor"]
    sf = 1.0 - duty
    in_sw = u < sf
    if c2_smooth:
        if in_sw:
            s = u / sf
            s_hip = s - math.sin(2.0 * math.pi * s) / (2.0 * math.pi)
            hw = math.cos(math.pi * s_hip) * wdir
            lw = 0.5 * (1.0 - math.cos(2.0 * math.pi * s))
            sc = 0.0
        else:
            s = (u - sf) / duty
            ss = stance_smooth_s(s, 0.12)
            ss_n = max(0.0, min(1.0, ss / (1.0 - 0.12)))
            hw = (-1.0 + 2.0 * ss_n) * wdir
            lw = 0.0
            sc = tp["turnStanceComp"] * (0.5 * (1.0 - math.cos(2.0 * math.pi * s)))
    else:
        if in_sw:
            s = u / sf
            hs, he = tp["swingHipStart"], tp["swingHipEnd"]
            sh = max(0.0, min(1.0, (s - hs) / max(0.30, he - hs)))
            hw = math.cos(math.pi * sh) * wdir
            lw = max(0.0, math.sin(math.pi * s)) ** tp["turnLiftExp"]
            sc = 0.0
        else:
            s = (u - sf) / duty
            hw = (-1.0 + 2.0 * s) * wdir
            lw = 0.0
            sc = tp["turnStanceComp"] * math.sin(math.pi * s)

    hb = tp.get("turnHipBias", 0.0) * blend
    hip_off = max(-tp["maxHipSwing"], min(tp["maxHipSwing"], hw * hip_amp * blend + hb))
    knee_off = max(-5.0, min(tp["maxKneeSwing"], (lw * knee_amp + sc + knee_trim) * blend))
    return -18.0 + hip_off, 36.0 + knee_off


def eval_walk_surface(sim: MuJoCo4Sim, p: dict, gait="trot", dt=0.020, c2_smooth=True,
                      record=False, dur_s=4.5, use_imu_ctrl=True, asym_left_scale=0.92):
    substeps = int(round(dt / 0.002))
    ticks = int(round(dur_s / dt))
    out = {}
    for mode, wdir in (("F", 1), ("B", -1)):
        sim.reset_stand()
        x0, y0, z0, _, _, yaw0 = sim.get_pose_rpy()
        cur = np.array([math.radians(-18.0), math.radians(36.0)] * 4, dtype=np.float64)
        tgt = cur.copy()
        ph = 0.0
        bl = 0.0
        prev_yaw = yaw0
        prev_x = x0
        yaw_err = 0.0
        zs = [z0, z0]
        az_list, vx_list, rolls, pitches = [], [], [], []
        max_r = max_p = max_y = 0.0
        min_z = 99.0
        drag = mid_cnt = 0
        traj = {"t": [], "x": [], "yaw": [], "az": [], "vx": [], "r": []}
        kf = p.get("ampKneeFront", p.get("ampKnee", 30.0))
        kr = p.get("ampKneeRear", p.get("ampKnee", 31.0))

        for k in range(ticks):
            bl = min(1.0, bl + (0.064 if dt <= 0.021 else 0.08))
            _, _, _, roll, pitch, yaw = sim.get_pose_rpy()
            yrate = ((yaw - prev_yaw + 180.0) % 360.0 - 180.0) / dt

            if use_imu_ctrl and k >= 5:
                yaw_err = max(-25.0, min(25.0, yaw_err + yrate * dt))
                u_yaw = max(-0.22, min(0.22, KP_YAW * yaw_err + KD_YAW * yrate))
                left_c = max(0.78, min(1.22, 1.0 + wdir * u_yaw))
                right_c = max(0.78, min(1.22, 1.0 - wdir * u_yaw))
            else:
                left_c = right_c = 1.0

            left_s = asym_left_scale * left_c
            right_s = right_c

            if gait == "crawl":
                # 4-beat lateral-sequence walk: RL -> FL -> RR -> FR (3 feet always down!)
                legs = [
                    (0, ph + math.pi,       p["ampHipRear"]  * right_s, kr, False),
                    (1, ph + 0.5 * math.pi, p["ampHipFront"] * right_s, kf, True),
                    (2, ph,                 p["ampHipRear"]  * left_s,  kr, False),
                    (3, ph + 1.5 * math.pi, p["ampHipFront"] * left_s,  kf, True),
                ]
            else:
                legs = [
                    (0, ph + math.pi, p["ampHipRear"]  * right_s, kr, False),
                    (1, ph,           p["ampHipFront"] * right_s, kf, True),
                    (2, ph,           p["ampHipRear"]  * left_s,  kr, False),
                    (3, ph + math.pi, p["ampHipFront"] * left_s,  kf, True),
                ]

            sw = [False] * 4
            sf_l = [0.0] * 4
            for idx, lph, ha, ka, is_f in legs:
                hd, kd, isw, sfv = leg_cmd_walk(lph, ha, ka, wdir, p, bl, is_f, 0.0, c2_smooth)
                tgt[2 * idx] = math.radians(hd)
                tgt[2 * idx + 1] = math.radians(kd)
                sw[idx] = isw
                sf_l[idx] = sfv

            prev_yaw = yaw
            cur = sim.step_slew(tgt, cur, substeps=substeps)
            ph = (ph + p["phaseSpeed"]) % (2.0 * math.pi)
            x, y, z, r, pi, yaw2 = sim.get_pose_rpy()
            cl = sim.get_foot_clears_mm()

            vx_cms = (x - prev_x) * 100.0 * wdir / dt
            prev_x = x
            az_g = 1.0 + (z - 2.0 * zs[-1] + zs[-2]) / (dt * dt * 9.81)
            zs.append(z)
            dyaw = (yaw2 - yaw0 + 180.0) % 360.0 - 180.0

            if k >= int(0.6 / dt):
                az_list.append(az_g)
                vx_list.append(vx_cms)
                rolls.append(r)
                pitches.append(pi)
                max_r = max(max_r, abs(r))
                max_p = max(max_p, abs(pi))
                max_y = max(max_y, abs(dyaw))
                min_z = min(min_z, z * 100.0)
                for i in range(4):
                    if sw[i] and 0.2 <= sf_l[i] <= 0.8:
                        mid_cnt += 1
                        if cl[i] < 1.2:
                            drag += 1

            if record:
                traj["t"].append(round((k + 1) * dt, 3))
                traj["x"].append(round((x - x0) * 100.0 * wdir, 2))
                traj["yaw"].append(round(dyaw, 2))
                traj["az"].append(round(az_g, 3))
                traj["vx"].append(round(vx_cms, 2))
                traj["r"].append(round(r, 2))

        dx = (x - x0) * 100.0 * wdir
        spd = dx / (ticks * dt)
        vx_arr = np.array(vx_list)
        v_ripple = float(np.std(vx_arr) / max(1.0, abs(float(np.mean(vx_arr)))))
        out[mode] = {
            "speed_cms": round(spd, 2),
            "vel_ripple": round(v_ripple, 2),
            "az_pp_g": round(float(max(az_list) - min(az_list)), 3),
            "max_roll": round(max_r, 2),
            "max_pitch": round(max_p, 2),
            "roll_rms": round(float(np.std(rolls)), 2),
            "pitch_rms": round(float(np.std(pitches)), 2),
            "max_yaw": round(max_y, 2),
            "drag_pct": round(100.0 * drag / max(1, mid_cnt), 1),
            "min_z_cm": round(min_z, 2),
        }
        if record:
            out[mode]["traj"] = traj
    return out


def score_walk(sim_t, sim_m, p, gait, dt=0.020, c2_smooth=True, record=False):
    rt = eval_walk_surface(sim_t, p, gait=gait, dt=dt, c2_smooth=c2_smooth, record=record)
    rm = eval_walk_surface(sim_m, p, gait=gait, dt=dt, c2_smooth=c2_smooth, record=record)
    sc = 0.0
    for sw, r in ((0.60, rt), (0.40, rm)):
        for mw, m in ((0.65, "F"), (0.35, "B")):
            d = r[m]
            s = d["speed_cms"] * 9.0
            if d["speed_cms"] < 5.0:
                s -= (5.0 - d["speed_cms"]) * 22.0
            # Heavy reward for smoothness ("mượt", low velocity ripple, low bounce, low roll/pitch RMS!)
            s -= d["vel_ripple"] * 18.0
            s -= d["az_pp_g"] * 50.0
            s -= d["roll_rms"] * 10.0
            s -= d["pitch_rms"] * 9.0
            s -= max(0.0, d["max_roll"] - 3.5) * 9.0
            s -= max(0.0, d["max_yaw"] - 3.0) * 3.0
            s -= d["drag_pct"] * 0.25
            sc += sw * mw * s
    return round(sc, 2), {"tile": rt, "mat": rm}


def eval_turn_surface(sim: MuJoCo4Sim, base_hf, base_hr, tp: dict, dt=0.020, c2_smooth=True, record=False, dur_s=3.0):
    substeps = int(round(dt / 0.002))
    ticks = int(round(dur_s / dt))
    out = {}
    for mode in ("L", "R"):
        sim.reset_stand()
        x0, y0, z0, _, _, yaw0 = sim.get_pose_rpy()
        cur = np.array([math.radians(-18.0), math.radians(36.0)] * 4, dtype=np.float64)
        tgt = cur.copy()
        ph = bl = cum_yaw = 0.0
        prev_yaw = yaw0
        zs = [z0, z0]
        az_list = []
        max_r = max_p = 0.0
        traj = {"t": [0.0], "x": [0.0], "y": [0.0], "yaw": [0.0]}

        for k in range(ticks):
            bl = min(1.0, bl + 0.064)
            tl = (mode == "L")
            ld, rd = (-1, 1) if tl else (1, -1)
            ls = tp["turnInnerScale"] if tl else tp["turnOuterScale"]
            rs = tp["turnOuterScale"] if tl else tp["turnInnerScale"]
            lk = tp["turnInnerKnee"] if tl else tp["turnOuterKnee"]
            rk = tp["turnOuterKnee"] if tl else tp["turnInnerKnee"]
            rr_r = tp["turnRearRatio"]

            legs = [
                (0, ph + math.pi, base_hr * rr_r * rs, rk, rd),
                (1, ph,           base_hf * rs,        rk, rd),
                (2, ph,           base_hr * rr_r * ls, lk, ld),
                (3, ph + math.pi, base_hf * ls,        lk, ld),
            ]
            for idx, lph, ha, ka, wd in legs:
                hd, kd = leg_cmd_turn(lph, ha, ka, wd, tp, bl, 0.0, c2_smooth)
                tgt[2 * idx] = math.radians(hd)
                tgt[2 * idx + 1] = math.radians(kd)
            cur = sim.step_slew(tgt, cur, substeps=substeps)
            ph = (ph + tp["turnPhaseSpeed"]) % (2.0 * math.pi)
            x, y, z, r, pi, yaw = sim.get_pose_rpy()
            cum_yaw += (yaw - prev_yaw + 180.0) % 360.0 - 180.0
            prev_yaw = yaw
            az_g = 1.0 + (z - 2.0 * zs[-1] + zs[-2]) / (dt * dt * 9.81)
            zs.append(z)
            if k >= 15:
                az_list.append(az_g)
                max_r = max(max_r, abs(r))
                max_p = max(max_p, abs(pi))
            traj["t"].append(round((k + 1) * dt, 3))
            traj["x"].append(round((x - x0) * 100.0, 2))
            traj["y"].append(round((y - y0) * 100.0, 2))
            traj["yaw"].append(round(cum_yaw, 2))

        end_dr = math.hypot(traj["x"][-1], traj["y"][-1])
        max_dr = max(math.hypot(tx, ty) for tx, ty in zip(traj["x"], traj["y"]))
        out[mode] = {
            "yaw_deg": round(cum_yaw, 2),
            "yaw_dps": round(abs(cum_yaw) / (ticks * dt), 2),
            "az_pp_g": round(float(max(az_list) - min(az_list)), 3),
            "drift_cm": round(max(end_dr, max_dr * 0.85), 2),
            "max_roll": round(max_r, 2),
            "max_pitch": round(max_p, 2),
        }
        if record:
            out[mode]["traj"] = traj
    return out


def score_turn(sim_t, sim_m, base_hf, base_hr, tp, record=False):
    rt = eval_turn_surface(sim_t, base_hf, base_hr, tp, dt=0.020, c2_smooth=True, record=record)
    rm = eval_turn_surface(sim_m, base_hf, base_hr, tp, dt=0.020, c2_smooth=True, record=record)
    sc = 0.0
    for sw, r in ((0.60, rt), (0.40, rm)):
        avg_dps = 0.5 * (r["L"]["yaw_dps"] + r["R"]["yaw_dps"])
        sym = abs(r["L"]["yaw_dps"] - r["R"]["yaw_dps"])
        dr = 0.5 * (r["L"]["drift_cm"] + r["R"]["drift_cm"])
        waz = max(r["L"]["az_pp_g"], r["R"]["az_pp_g"])
        wr = max(r["L"]["max_roll"], r["R"]["max_roll"])
        s = avg_dps * 2.5 - dr * 4.5 - sym * 2.2 - waz * 45.0 - max(0.0, wr - 3.5) * 10.0
        if avg_dps < 18.0:
            s -= (18.0 - avg_dps) * 8.0
        sc += sw * s
    return round(sc, 2), {"tile": rt, "mat": rm}


def load_font(sz, bold=False):
    for p in (r"C:\Windows\Fonts\segoeuib.ttf" if bold else r"C:\Windows\Fonts\segoeui.ttf",
              r"C:\Windows\Fonts\arialbd.ttf" if bold else r"C:\Windows\Fonts\arial.ttf"):
        if os.path.exists(p):
            return ImageFont.truetype(p, sz)
    return ImageFont.load_default()


def render_dashboard(old_w, crawl_w, trot_w, new_t, crawl_p, trot_p, tp, winner):
    W, H = 1600, 960
    img = Image.new("RGB", (W, H), (15, 23, 42))
    dr = ImageDraw.Draw(img)
    ft, fs, fl, fsm, fv = load_font(23, True), load_font(14, True), load_font(12), load_font(11), load_font(12, True)
    dr.text((28, 16), "SO SANH DO MUOT 50 Hz C2-SMOOTH: 4-BEAT CRAWL vs TROT vs BAN CU 40 Hz", fill=(248, 250, 252), font=ft)
    dr.text((28, 48), f"San chieu truc tron (mu=0.40) & san go (mu=0.85) | Lech co khi 8% + IMU Yaw-Hold | Mac dinh duoc chon: {winner.upper()}", fill=(148, 163, 184), font=fl)

    def box(x0, y0, x1, y1, title):
        dr.rounded_rectangle([x0, y0, x1, y1], radius=12, fill=(30, 41, 59), outline=(71, 85, 105), width=2)
        dr.text((x0 + 14, y0 + 10), title, fill=(241, 245, 249), font=fs)
        return x0 + 52, y0 + 40, x1 - 18, y1 - 34

    def grid(px0, py0, px1, py1, x0, x1, y0, y1, nx=4, ny=4, xf="{:.1f}", yf="{:.0f}"):
        dr.rectangle([px0, py0, px1, py1], fill=(15, 23, 42), outline=(71, 85, 105), width=1)
        for i in range(ny + 1):
            yy = py1 - (py1 - py0) * i / ny
            dr.line([px0, yy, px1, yy], fill=(51, 65, 85), width=1)
            dr.text((px0 - 46, yy - 7), yf.format(y0 + (y1 - y0) * i / ny), fill=(148, 163, 184), font=fsm)
        for i in range(nx + 1):
            xx = px0 + (px1 - px0) * i / nx
            dr.line([xx, py0, xx, py1], fill=(51, 65, 85), width=1)
            dr.text((xx - 12, py1 + 6), xf.format(x0 + (x1 - x0) * i / nx), fill=(148, 163, 184), font=fsm)

    def pline(px0, py0, px1, py1, xs, ys, x0, x1, y0, y1, col, w=2, dash=False):
        pts = [(px0 + (x - x0) / max(1e-9, x1 - x0) * (px1 - px0),
                max(py0, min(py1, py1 - (y - y0) / max(1e-9, y1 - y0) * (py1 - py0))))
               for x, y in zip(xs, ys) if x0 <= x <= x1]
        if not dash and len(pts) >= 2:
            dr.line(pts, fill=col, width=w)
        else:
            for i in range(0, len(pts) - 1, 2):
                dr.line([pts[i], pts[i + 1]], fill=col, width=w)

    # Panel 1: Distance on bamboo mat mu=0.40
    px0, py0, px1, py1 = box(24, 80, 535, 490, "1. Quang duong Di Tien 'F' tren chieu (mu=0.40)")
    ym = max(35.0, max(old_w["tile"]["F"]["traj"]["x"] + crawl_w["tile"]["F"]["traj"]["x"] + trot_w["tile"]["F"]["traj"]["x"]) + 5)
    grid(px0, py0, px1, py1, 0, 4.5, 0, ym, 4, 5, "{:.1f}s", "{:.0f}cm")
    pline(px0, py0, px1, py1, old_w["tile"]["F"]["traj"]["t"], old_w["tile"]["F"]["traj"]["x"], 0, 4.5, 0, ym, (248, 113, 113), 2, True)
    pline(px0, py0, px1, py1, crawl_w["tile"]["F"]["traj"]["t"], crawl_w["tile"]["F"]["traj"]["x"], 0, 4.5, 0, ym, (52, 211, 153), 3)
    pline(px0, py0, px1, py1, trot_w["tile"]["F"]["traj"]["t"], trot_w["tile"]["F"]["traj"]["x"], 0, 4.5, 0, ym, (56, 189, 248), 3)
    ly = py0 + 8
    for col, txt in [
        ((248, 113, 113), f"CU  40Hz Trot : {old_w['tile']['F']['speed_cms']:.1f} cm/s"),
        ((52, 211, 153),  f"MOI 50Hz Crawl: {crawl_w['tile']['F']['speed_cms']:.1f} cm/s (4-nhip)"),
        ((56, 189, 248),  f"MOI 50Hz Trot : {trot_w['tile']['F']['speed_cms']:.1f} cm/s (C2-smooth)"),
    ]:
        dr.rectangle([px0 + 8, ly + 3, px0 + 22, ly + 11], fill=col)
        dr.text((px0 + 28, ly), txt, fill=(241, 245, 249), font=fsm)
        ly += 17

    # Panel 2: Roll wobble comparison
    px0, py0, px1, py1 = box(555, 80, 1065, 490, "2. Do lac ngang Roll ('F') - chong lach bach")
    grid(px0, py0, px1, py1, 0.8, 3.8, -5.5, 5.5, 3, 4, "{:.1f}s", "{:+.1f}°")
    pline(px0, py0, px1, py1, old_w["tile"]["F"]["traj"]["t"], old_w["tile"]["F"]["traj"]["r"], 0.8, 3.8, -5.5, 5.5, (248, 113, 113), 2, True)
    pline(px0, py0, px1, py1, trot_w["tile"]["F"]["traj"]["t"], trot_w["tile"]["F"]["traj"]["r"], 0.8, 3.8, -5.5, 5.5, (56, 189, 248), 2)
    pline(px0, py0, px1, py1, crawl_w["tile"]["F"]["traj"]["t"], crawl_w["tile"]["F"]["traj"]["r"], 0.8, 3.8, -5.5, 5.5, (52, 211, 153), 3)
    dr.text((px0 + 8, py0 + 8), f"Roll RMS: CU={old_w['tile']['F']['roll_rms']:.2f}° | Crawl={crawl_w['tile']['F']['roll_rms']:.2f}° | Trot={trot_w['tile']['F']['roll_rms']:.2f}°", fill=(226, 232, 240), font=fsm)

    # Panel 3: Turn L/R 50Hz C2-smooth
    px0, py0, px1, py1 = box(1085, 80, 1576, 490, "3. Re Trai/Phai 50 Hz C2-Smooth (3.0s)")
    ym3 = max(70.0, max(abs(v) for v in new_t["tile"]["L"]["traj"]["yaw"] + new_t["tile"]["R"]["traj"]["yaw"]) + 10)
    grid(px0, py0, px1, py1, 0, 3.0, -ym3, ym3, 3, 4, "{:.1f}s", "{:+.0f}°")
    pline(px0, py0, px1, py1, new_t["tile"]["L"]["traj"]["t"], new_t["tile"]["L"]["traj"]["yaw"], 0, 3.0, -ym3, ym3, (56, 189, 248), 3)
    pline(px0, py0, px1, py1, new_t["tile"]["R"]["traj"]["t"], new_t["tile"]["R"]["traj"]["yaw"], 0, 3.0, -ym3, ym3, (52, 211, 153), 3)
    dr.text((px0 + 8, py0 + 8), f"L: {new_t['tile']['L']['yaw_dps']:.1f}°/s (az {new_t['tile']['L']['az_pp_g']:.2f}g, dr {new_t['tile']['L']['drift_cm']:.1f}cm)", fill=(186, 230, 253), font=fsm)
    dr.text((px0 + 8, py0 + 25), f"R: {new_t['tile']['R']['yaw_dps']:.1f}°/s (az {new_t['tile']['R']['az_pp_g']:.2f}g, dr {new_t['tile']['R']['drift_cm']:.1f}cm)", fill=(167, 243, 208), font=fsm)

    # Panel 4: Vertical Bounce az
    px0, py0, px1, py1 = box(24, 510, 620, 938, "4. Giam xoc thang dung az ('F', chieu mu=0.40)")
    grid(px0, py0, px1, py1, 1.0, 3.6, 0.70, 1.35, 4, 4, "{:.1f}s", "{:.2f}g")
    pline(px0, py0, px1, py1, old_w["tile"]["F"]["traj"]["t"], old_w["tile"]["F"]["traj"]["az"], 1.0, 3.6, 0.70, 1.35, (248, 113, 113), 2, True)
    pline(px0, py0, px1, py1, trot_w["tile"]["F"]["traj"]["t"], trot_w["tile"]["F"]["traj"]["az"], 1.0, 3.6, 0.70, 1.35, (56, 189, 248), 2)
    pline(px0, py0, px1, py1, crawl_w["tile"]["F"]["traj"]["t"], crawl_w["tile"]["F"]["traj"]["az"], 1.0, 3.6, 0.70, 1.35, (52, 211, 153), 3)
    dr.text((px0 + 8, py0 + 8), f"az p-p: CU={old_w['tile']['F']['az_pp_g']:.2f}g | Crawl={crawl_w['tile']['F']['az_pp_g']:.2f}g | Trot={trot_w['tile']['F']['az_pp_g']:.2f}g", fill=(226, 232, 240), font=fv)

    # Panel 5: Grouped Bars
    px0, py0, px1, py1 = box(640, 510, 1140, 938, "5. So sanh 3 che do (Do=CU | Xanh la=Crawl | Xanh duong=Trot)")
    cats = [
        ("Toc do 'F'\n(cm/s)", old_w["tile"]["F"]["speed_cms"], crawl_w["tile"]["F"]["speed_cms"], trot_w["tile"]["F"]["speed_cms"], 10.0),
        ("Xoc az\n(g)", old_w["tile"]["F"]["az_pp_g"], crawl_w["tile"]["F"]["az_pp_g"], trot_w["tile"]["F"]["az_pp_g"], 0.45),
        ("Roll RMS\n(°)", old_w["tile"]["F"]["roll_rms"], crawl_w["tile"]["F"]["roll_rms"], trot_w["tile"]["F"]["roll_rms"], 3.5),
        ("Giat van\ntoc (rip)", old_w["tile"]["F"]["vel_ripple"], crawl_w["tile"]["F"]["vel_ripple"], trot_w["tile"]["F"]["vel_ripple"], 2.0),
    ]
    dr.rectangle([px0, py0, px1, py1], fill=(15, 23, 42), outline=(71, 85, 105), width=1)
    sw = (px1 - px0) / len(cats)
    bw = sw * 0.22
    for i, (lbl, v1, v2, v3, vm) in enumerate(cats):
        cx = px0 + sw * (i + 0.5)
        for j, (vv, col) in enumerate([(v1, (248, 113, 113)), (v2, (52, 211, 153)), (v3, (56, 189, 248))]):
            hh = min(1.0, max(0.0, vv / vm)) * (py1 - py0 - 38)
            xx0 = cx + (j - 1.5) * (bw + 2)
            dr.rectangle([xx0, py1 - hh, xx0 + bw, py1 - 1], fill=col)
            dr.text((xx0 - 2, py1 - hh - 14), f"{vv:.2f}" if vv < 2 else f"{vv:.1f}", fill=col, font=fsm)
        for li, ln in enumerate(lbl.split("\n")):
            dr.text((cx - 26, py1 + 4 + li * 13), ln, fill=(203, 213, 225), font=fsm)

    # Panel 6: Summary Card
    px0, py0, px1, py1 = box(1160, 510, 1576, 938, "6. Bo thong so 50 Hz C2-Smooth nap ESP32")
    dr.rectangle([px0 - 36, py0, px1, py1 + 12], fill=(15, 23, 42), outline=(71, 85, 105), width=1)
    rows = [
        (f"MAC DINH: {winner.upper()} (CO NUT CHUYEN 'C')", ""),
        ("CRAWL 4-NHIP (3 chan cham dat)", ""),
        ("  Hip F/R | Knee F/R", f"{crawl_p['ampHipFront']}/{crawl_p['ampHipRear']}° | {crawl_p['ampKneeFront']}/{crawl_p['ampKneeRear']}°"),
        ("  duty / speed @50Hz", f"{crawl_p['dutyFactor']} / {crawl_p['phaseSpeed']}"),
        ("  Speed chieu / go", f"{crawl_w['tile']['F']['speed_cms']:.1f} / {crawl_w['mat']['F']['speed_cms']:.1f} cm/s"),
        ("TROT C2-SMOOTH (2 nhip em)", ""),
        ("  Hip F/R | Knee F/R", f"{trot_p['ampHipFront']}/{trot_p['ampHipRear']}° | {trot_p['ampKneeFront']}/{trot_p['ampKneeRear']}°"),
        ("  duty / speed @50Hz", f"{trot_p['dutyFactor']} / {trot_p['phaseSpeed']}"),
        ("  Speed chieu / go", f"{trot_w['tile']['F']['speed_cms']:.1f} / {trot_w['mat']['F']['speed_cms']:.1f} cm/s"),
        ("RE 50 Hz C2-SMOOTH", ""),
        ("  in/out/rear", f"{tp['turnInnerScale']}/{tp['turnOuterScale']}/{tp['turnRearRatio']}"),
        ("  L/R | Roll max", f"{new_t['tile']['L']['yaw_dps']:.1f}/{new_t['tile']['R']['yaw_dps']:.1f}°/s | {max(new_t['tile']['L']['max_roll'],new_t['tile']['R']['max_roll']):.1f}°"),
    ]
    yy = py0 + 8
    for k, v in rows:
        if not v:
            dr.text((px0 - 26, yy), k, fill=(56, 189, 248), font=fv)
        else:
            dr.text((px0 - 26, yy), k, fill=(148, 163, 184), font=fl)
            dr.text((px0 + 135, yy), v, fill=(52, 211, 153), font=fv)
        yy += 27

    img.save(OUT_PNG)
    print(f"[OK] Saved dashboard: {OUT_PNG}")


def optimize_gait(sim_t, sim_m, gait, bounds, seeds, scales, rng, fine_steps=28):
    def v2p(v):
        return {
            "ampHipFront": round(float(v[0]), 2), "ampHipRear": round(float(v[1]), 2),
            "ampKneeFront": round(float(v[2]), 2), "ampKneeRear": round(float(v[3]), 2),
            "ampKnee": round(float(v[2]), 2),
            "phaseSpeed": round(float(v[4]), 3), "dutyFactor": round(float(v[5]), 3),
            "stanceKneeComp": round(float(v[6]), 2), "hipCenterBias": round(float(v[7]), 2),
            "rearBiasDeg": round(float(v[8]), 2), "liftExp": 1.0,
            "bwdKneeBoost": round(float(v[9]), 2), "dirPitchTrim": round(float(v[10]), 2),
            "swingHipStart": 0.14, "swingHipEnd": 0.85,
            "maxHipSwing": 24.0, "maxKneeSwing": 35.0,
        }
    best_sc, best_vec, best_p = -1e9, seeds[0], v2p(seeds[0])
    all_s = list(seeds) + [[float(rng.uniform(lo, hi)) for lo, hi in bounds] for _ in range(36)]
    for i, c in enumerate(all_s, 1):
        p = v2p(c)
        sc, r = score_walk(sim_t, sim_m, p, gait=gait, dt=0.020, c2_smooth=True)
        if sc > best_sc:
            best_sc, best_vec, best_p = sc, list(c), p
            f = r["tile"]["F"]
            print(f"  [{gait.upper()}-Gen {i:02d}] sc={sc:6.2f} | F={f['speed_cms']:4.1f}cm/s rip={f['vel_ripple']:.2f} az={f['az_pp_g']:.2f}g rRMS={f['roll_rms']:.2f}°")
    for st in range(fine_steps):
        dec = 1.0 - 0.7 * (st / fine_steps)
        cand = list(best_vec)
        for idx in rng.choice(len(bounds), size=3, replace=False):
            lo, hi = bounds[idx]
            cand[idx] = max(lo, min(hi, cand[idx] + float(rng.normal(0, scales[idx] * dec))))
        p = v2p(cand)
        sc, r = score_walk(sim_t, sim_m, p, gait=gait, dt=0.020, c2_smooth=True)
        if sc > best_sc:
            best_sc, best_vec, best_p = sc, cand, p
            f = r["tile"]["F"]
            print(f"  [{gait.upper()}-Fine {st+1:02d}] sc={sc:6.2f} | F={f['speed_cms']:4.1f}cm/s rip={f['vel_ripple']:.2f} az={f['az_pp_g']:.2f}g rRMS={f['roll_rms']:.2f}°")
    sc, res = score_walk(sim_t, sim_m, best_p, gait=gait, dt=0.020, c2_smooth=True, record=True)
    return sc, best_p, res


def main():
    t0 = time.time()
    os.makedirs(SCRATCH_DIR, exist_ok=True)
    xml_t = make_surface_xml(XML_PATH, os.path.join(SCRATCH_DIR, "quadruped_bamboo.xml"), 0.40)
    xml_m = make_surface_xml(XML_PATH, os.path.join(SCRATCH_DIR, "quadruped_mat.xml"), 0.85)
    sim_t = MuJoCo4Sim(xml_t)
    sim_m = MuJoCo4Sim(xml_m)
    rng = np.random.default_rng(77)

    # 1. Baseline: current 40 Hz (25 ms) Trot on bamboo mat mu=0.40
    ow_sc, ow_res = score_walk(sim_t, sim_m, CUR_WALK, gait="trot", dt=0.025, c2_smooth=False, record=True)
    of = ow_res["tile"]["F"]
    print(f"[BASELINE 40Hz TROT] sc={ow_sc:.2f} | F={of['speed_cms']}cm/s rip={of['vel_ripple']} az={of['az_pp_g']}g rRMS={of['roll_rms']}° pRMS={of['pitch_rms']}°")

    # 2. Gait A: 50 Hz C2-Smooth 4-Beat Walk / Amble (3 legs always on ground!)
    print("\n[GAIT A] Optimizing 50 Hz C2-Smooth 4-Beat WALK (Amble)...")
    c_bounds = [
        (16.0, 22.0), (16.0, 22.0), (24.0, 31.0), (26.0, 33.0),
        (0.135, 0.195), (0.700, 0.780), (-2.0, 0.5), (0.0, 3.0),
        (-0.5, 2.0), (0.92, 1.05), (0.0, 1.8),
    ]
    c_seeds = [
        [20.0, 20.5, 28.0, 30.0, 0.175, 0.740, -1.0, 0.5, 0.5, 0.98, 0.8],
        [21.0, 21.5, 29.5, 31.5, 0.185, 0.725, -1.2, 0.8, 0.6, 0.96, 1.0],
        [19.0, 19.5, 26.5, 28.5, 0.165, 0.750, -0.8, 0.4, 0.5, 1.00, 0.6],
    ]
    c_scales = [0.8, 0.8, 1.0, 1.0, 0.008, 0.015, 0.35, 0.4, 0.35, 0.03, 0.3]
    cw_sc, cw_p, cw_res = optimize_gait(sim_t, sim_m, "crawl", c_bounds, c_seeds, c_scales, rng)

    # 3. Gait B: 50 Hz C2-Smooth Diagonal Trot
    print("\n[GAIT B] Optimizing 50 Hz C2-Smooth Diagonal TROT...")
    t_bounds = [
        (17.0, 21.5), (17.0, 21.5), (26.0, 32.0), (28.0, 34.0),
        (0.140, 0.175), (0.620, 0.700), (-2.2, 0.4), (0.0, 3.0),
        (-0.5, 2.0), (0.92, 1.05), (0.0, 1.8),
    ]
    t_seeds = [
        [20.5, 21.0, 30.0, 32.0, 0.160, 0.650, -1.5, 0.2, 0.6, 0.98, 1.2],
        [21.0, 21.2, 31.0, 33.0, 0.168, 0.640, -1.8, 0.4, 0.5, 0.96, 1.4],
        [19.5, 20.0, 28.5, 30.5, 0.152, 0.665, -1.2, 0.3, 0.7, 1.00, 1.0],
    ]
    t_scales = [0.8, 0.8, 1.0, 1.0, 0.007, 0.015, 0.35, 0.4, 0.35, 0.03, 0.3]
    tw_sc, tw_p, tw_res = optimize_gait(sim_t, sim_m, "trot", t_bounds, t_seeds, t_scales, rng)

    print(f"\n=== SUMMARY (bamboo mat mu=0.40) ===")
    print(f"OLD 40Hz TROT  : sc={ow_sc:6.2f} | F={ow_res['tile']['F']['speed_cms']}cm/s | rip={ow_res['tile']['F']['vel_ripple']} | az={ow_res['tile']['F']['az_pp_g']}g | rRMS={ow_res['tile']['F']['roll_rms']}° | pRMS={ow_res['tile']['F']['pitch_rms']}°")
    print(f"NEW 50Hz CRAWL : sc={cw_sc:6.2f} | F={cw_res['tile']['F']['speed_cms']}cm/s | rip={cw_res['tile']['F']['vel_ripple']} | az={cw_res['tile']['F']['az_pp_g']}g | rRMS={cw_res['tile']['F']['roll_rms']}° | pRMS={cw_res['tile']['F']['pitch_rms']}°")
    print(f"NEW 50Hz TROT  : sc={tw_sc:6.2f} | F={tw_res['tile']['F']['speed_cms']}cm/s | rip={tw_res['tile']['F']['vel_ripple']} | az={tw_res['tile']['F']['az_pp_g']}g | rRMS={tw_res['tile']['F']['roll_rms']}° | pRMS={tw_res['tile']['F']['pitch_rms']}°")

    # Prefer Crawl if its bamboo speed >= 4.5 cm/s and score/smoothness beats Trot; otherwise pick higher score
    winner = "crawl" if (cw_res["tile"]["F"]["speed_cms"] >= 4.5 and cw_sc >= tw_sc - 8.0) else ("crawl" if cw_sc > tw_sc else "trot")
    print(f"=> DEFAULT WINNER: {winner.upper()}")

    # 4. Optimize 50 Hz C2-Smooth Turn
    base_p = cw_p if winner == "crawl" else tw_p
    bhf, bhr = max(20.0, base_p["ampHipFront"]), max(20.5, base_p["ampHipRear"])
    print("\n[TURN] Optimizing 50 Hz C2-Smooth Turn...")
    tn_bounds = [
        (0.88, 1.08), (1.02, 1.18), (0.98, 1.10),
        (0.640, 0.720), (0.145, 0.180),
        (23.0, 29.0), (25.0, 31.0), (-2.0, 0.2), (1.0, 4.0),
    ]
    def v2tn(v):
        return {
            "turnInnerScale": round(float(v[0]), 3), "turnOuterScale": round(float(v[1]), 3),
            "turnRearRatio": round(float(v[2]), 3), "turnDutyFactor": round(float(v[3]), 3),
            "turnPhaseSpeed": round(float(v[4]), 3),
            "turnInnerKnee": round(float(v[5]), 2), "turnOuterKnee": round(float(v[6]), 2),
            "turnKneeAmp": round(float(v[6]), 2), "turnStanceComp": round(float(v[7]), 2),
            "turnLiftExp": 1.0, "turnHipBias": round(float(v[8]), 2),
            "swingHipStart": 0.14, "swingHipEnd": 0.85,
            "maxHipSwing": 25.0, "maxKneeSwing": 35.0,
        }
    tn_seeds = [
        [1.02, 1.12, 1.04, 0.650, 0.165, 25.0, 27.0, -1.2, 3.0],
        [0.98, 1.10, 1.03, 0.660, 0.160, 24.5, 26.5, -1.4, 2.8],
    ] + [[float(rng.uniform(lo, hi)) for lo, hi in tn_bounds] for _ in range(32)]
    bt_sc, bt_vec, bt_p = -1e9, tn_seeds[0], v2tn(tn_seeds[0])
    for i, c in enumerate(tn_seeds, 1):
        tp = v2tn(c)
        sc, r = score_turn(sim_t, sim_m, bhf, bhr, tp)
        if sc > bt_sc:
            bt_sc, bt_vec, bt_p = sc, list(c), tp
            print(f"  [TURN-Gen {i:02d}] sc={sc:6.2f} | L={r['tile']['L']['yaw_dps']:.1f}°/s R={r['tile']['R']['yaw_dps']:.1f}°/s az={max(r['tile']['L']['az_pp_g'],r['tile']['R']['az_pp_g']):.2f}g")
    tn_scales = [0.04, 0.04, 0.03, 0.015, 0.007, 1.0, 1.0, 0.35, 0.5]
    for st in range(24):
        dec = 1.0 - 0.7 * (st / 24.0)
        cand = list(bt_vec)
        for idx in rng.choice(len(tn_bounds), size=3, replace=False):
            lo, hi = tn_bounds[idx]
            cand[idx] = max(lo, min(hi, cand[idx] + float(rng.normal(0, tn_scales[idx] * dec))))
        tp = v2tn(cand)
        sc, r = score_turn(sim_t, sim_m, bhf, bhr, tp)
        if sc > bt_sc:
            bt_sc, bt_vec, bt_p = sc, cand, tp
            print(f"  [TURN-Fine {st+1:02d}] sc={sc:6.2f} | L={r['tile']['L']['yaw_dps']:.1f}°/s R={r['tile']['R']['yaw_dps']:.1f}°/s az={max(r['tile']['L']['az_pp_g'],r['tile']['R']['az_pp_g']):.2f}g")
    bt_sc, bt_res = score_turn(sim_t, sim_m, bhf, bhr, bt_p, record=True)
    print(f"=> TURN BEST: L={bt_res['tile']['L']['yaw_dps']}°/s (az {bt_res['tile']['L']['az_pp_g']}g dr {bt_res['tile']['L']['drift_cm']}cm) | R={bt_res['tile']['R']['yaw_dps']}°/s (az {bt_res['tile']['R']['az_pp_g']}g dr {bt_res['tile']['R']['drift_cm']}cm)")
    print(f"\nCRAWL_PARAMS={json.dumps(cw_p)}")
    print(f"TROT_PARAMS={json.dumps(tw_p)}")
    print(f"TURN_PARAMS={json.dumps(bt_p)}")
    print(f"Total time: {time.time() - t0:.1f}s")

    with open(OUT_JSON, "w", encoding="utf-8") as f:
        json.dump({"winner": winner, "old_walk": ow_res, "crawl_walk": cw_res, "trot_walk": tw_res,
                   "crawl_params": cw_p, "trot_params": tw_p, "turn_params": bt_p, "turn_res": bt_res}, f, indent=2)
    render_dashboard(ow_res, cw_res, tw_res, bt_res, cw_p, tw_p, bt_p, winner)
    sim_t.close(); sim_m.close()


if __name__ == "__main__":
    main()
