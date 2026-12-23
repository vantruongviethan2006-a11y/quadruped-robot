"""
Huan luyen & Mo phong Chuyen sau Dang Di Tien ('F') & Lui ('B') CHONG LET SAN
chay TRUC TIEP tren dong co vat ly 3D MuJoCo 4.0.1 (mujoco-4.0.1-windows-x86_64/bin/mujoco.dll).

Phat hien vat ly goc tu MuJoCo 4.0.1:
  1. Trong firmware cu, maxSwingDeg=26° cat cut ampKnee=29°/33.7°, trong khi hong vung toi -21°
     lam goc ong chan gan nhu khong gap -> chan chi nhac 0.1..2.0mm (LET SAN 100%!).
  2. Trong tam pin/mach hoi lech sau -> chan sau (RR/RL) ganh tai nang hon, khi nhac cap cheo
     bi bap benh do nguoc xuong san (0.1mm). Dich nhe trung tam hong (hipCenterBias) dat duong
     cheo do dung duoi CoM + tach ampKneeFront/ampKneeRear + Active Stance Push-Up (stanceKneeComp < 0)
     giup CA 4 CHAN nhac cao dong deu 14..20mm va giam let san tu 100% xuong gan 0%!

Kiem thu da be mat: San gach men tron (mu=0.55) & San nham/tham (mu=0.90)
Co gioi han toc do thuc te cua servo MG90S (380°/s) & SG90 (330°/s).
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
OUT_JSON = os.path.join(SCRATCH_DIR, "mujoco_walk_results.json")
OUT_PNG = os.path.join(WORKSPACE, "ket_qua_huan_luyen_buoc_di_mujoco.png")

mjSTATE_QPOS = 1 << 1
mjSTATE_CTRL = 1 << 6
mjSTATE_MOCAP_POS = 1 << 10
mjOBJ_GEOM = 5


class MuJoCo4WalkEngine:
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
            ctypes.c_void_p, ctypes.c_void_p,
            ctypes.c_int, ctypes.c_int,
            ctypes.c_double, ctypes.POINTER(ctypes.c_double),
        ]
        mj.mj_geomDistance.restype = ctypes.c_double
        mj.mj_objectVelocity.argtypes = [
            ctypes.c_void_p, ctypes.c_void_p,
            ctypes.c_int, ctypes.c_int,
            ctypes.POINTER(ctypes.c_double), ctypes.c_int,
        ]

        err = ctypes.create_string_buffer(1024)
        self.m = mj.mj_loadXML(xml_path.encode("utf-8"), None, err, 1024)
        if not self.m:
            raise RuntimeError(f"mj_loadXML failed ({xml_path}): {err.value.decode()}")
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
        self.mocap = np.zeros(3, dtype=np.float64)
        self.vel6 = (ctypes.c_double * 6)()

    def reset_stand(self):
        self.mj.mj_resetData(self.m, self.d)
        self.mocap[:] = (3.0, 3.0, 0.10)
        self.mj.mj_setState(self.m, self.d, self.mocap.ctypes.data_as(ctypes.POINTER(ctypes.c_double)), mjSTATE_MOCAP_POS)
        for i in range(4):
            self.ctrl[2 * i] = math.radians(-18.0)
            self.ctrl[2 * i + 1] = math.radians(36.0)
        self.ctrl[8] = 0.0
        self.set_ctrl(self.ctrl)
        for _ in range(150):
            self.mj.mj_step(self.m, self.d)

    def set_ctrl(self, ctrl_arr):
        self.ctrl[:] = ctrl_arr
        self.mj.mj_setState(self.m, self.d, self.ctrl.ctypes.data_as(ctypes.POINTER(ctypes.c_double)), mjSTATE_CTRL)

    def step_25ms_slew(self, target_ctrl_rad, cur_ctrl_rad):
        """Buoc 25ms (12 substep x 2ms) voi gioi han toc do thuc MG90S (380°/s) & SG90 (330°/s)."""
        dt = 0.002
        max_step_mg90 = math.radians(380.0 * dt)
        max_step_sg90 = math.radians(330.0 * dt)
        for _ in range(12):
            for ch in range(8):
                lim = max_step_sg90 if ch in (3, 7) else max_step_mg90
                diff = target_ctrl_rad[ch] - cur_ctrl_rad[ch]
                if diff > lim:
                    cur_ctrl_rad[ch] += lim
                elif diff < -lim:
                    cur_ctrl_rad[ch] -= lim
                else:
                    cur_ctrl_rad[ch] = target_ctrl_rad[ch]
            cur_ctrl_rad[8] = 0.0
            self.set_ctrl(cur_ctrl_rad)
            self.mj.mj_step(self.m, self.d)
        return cur_ctrl_rad

    def get_pose_rpy(self):
        self.mj.mj_getState(self.m, self.d, self.qpos.ctypes.data_as(ctypes.POINTER(ctypes.c_double)), mjSTATE_QPOS)
        q = self.qpos
        x, y, z = float(q[0]), float(q[1]), float(q[2])
        w, qx, qy, qz = float(q[3]), float(q[4]), float(q[5]), float(q[6])
        roll = math.degrees(math.atan2(2 * (w * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy)))
        sinp = max(-1.0, min(1.0, 2 * (w * qy - qz * qx)))
        pitch = math.degrees(math.asin(sinp))
        yaw = math.degrees(math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))
        return x, y, z, roll, pitch, yaw

    def get_foot_clearances_mm_and_slip(self):
        clears = []
        slips = []
        for gid in self.foot_gids:
            dist_m = self.mj.mj_geomDistance(self.m, self.d, self.floor_gid, gid, 0.25, None)
            clears.append(max(0.0, float(dist_m) * 1000.0))
            self.mj.mj_objectVelocity(self.m, self.d, mjOBJ_GEOM, gid, self.vel6, 0)
            slips.append(math.hypot(float(self.vel6[3]), float(self.vel6[4])) * 100.0)
        return clears, slips

    def close(self):
        self.mj.mj_deleteData(self.d)
        self.mj.mj_deleteModel(self.m)


def make_surface_xml(base_xml_path, out_xml_path, mu_slide):
    with open(base_xml_path, "r", encoding="utf-8") as f:
        txt = f.read()
    txt = txt.replace('friction="0.90 0.025 0.01"', f'friction="{mu_slide:.2f} 0.020 0.01"')
    txt = txt.replace('friction="0.95 0.025 0.01"', f'friction="{mu_slide:.2f} 0.020 0.01"')
    os.makedirs(os.path.dirname(out_xml_path), exist_ok=True)
    with open(out_xml_path, "w", encoding="utf-8") as f:
        f.write(txt)
    return out_xml_path


# ========================== BO SINH SONG DONG HOC ============================
OLD_PARAMS = {
    "ampHipFront": 21.00,
    "ampHipRear": 18.02,
    "ampKneeFront": 29.08,
    "ampKneeRear": 29.08,
    "phaseSpeed": 0.211,
    "dutyFactor": 0.710,
    "stanceKneeComp": +1.41,
    "hipCenterBias": 0.00,
    "dirHipBias": 0.00,
    "rearBiasDeg": 0.64,
    "liftExp": 0.49,
    "bwdKneeBoost": 1.16,
    "dirPitchTrim": 2.05,
    "swingHipStart": 0.10,
    "swingHipEnd": 0.90,
    "liftSkew": 0.50,
    "maxHipSwing": 26.0,
    "maxKneeSwing": 26.0,
}


def compute_leg_cmd_deg(leg_phase, hip_amp, knee_amp, wdir, p, blend, is_front):
    u = (leg_phase % (2.0 * math.pi)) / (2.0 * math.pi)
    duty = p["dutyFactor"]
    sf = 1.0 - duty
    eff_k = knee_amp * p["bwdKneeBoost"] if wdir < 0 else knee_amp
    in_swing = (u < sf)

    if in_swing:
        s = u / sf
        hs = p["swingHipStart"]
        he = p["swingHipEnd"]
        sh = max(0.0, min(1.0, (s - hs) / max(0.25, he - hs)))
        hw = math.cos(math.pi * sh) * wdir

        skew = p["liftSkew"]
        if abs(skew - 0.50) < 1e-4:
            s_lift = s
        else:
            s_lift = s ** (math.log(0.5) / math.log(max(0.25, min(0.75, skew))))
        lw = max(0.0, math.sin(math.pi * s_lift)) ** p["liftExp"]
        sc = 0.0
    else:
        s = (u - sf) / duty
        hw = (-1.0 + 2.0 * s) * wdir
        lw = 0.0
        sc = p["stanceKneeComp"] * math.sin(math.pi * s)

    dir_trim = p["dirPitchTrim"] * wdir
    rb = p["rearBiasDeg"]
    # CoM-centering hip bias: + in MuJoCo shifts feet backward under rear-heavy CoM!
    # (On ESP32: -hipShift * forwardHipSign * sideHipSign)
    hip_shift = p["hipCenterBias"] + p["dirHipBias"] * wdir
    bias_h = (hip_shift + ((-rb + dir_trim) * 0.35 if is_front else (rb - dir_trim) * 0.35)) * blend
    bias_k = ((-rb + dir_trim) * 0.45 if is_front else (rb - dir_trim) * 0.45) * blend

    max_h = p["maxHipSwing"]
    max_k = p["maxKneeSwing"]
    hip_off = max(-max_h, min(max_h, hw * hip_amp * blend + bias_h))
    knee_raw = (lw * eff_k + sc) * blend + bias_k
    # Hardware safe clamp: extend max -7.0° (keeps RL_KNEE <= 162°), fold max +max_k (<= 58°)
    knee_off = max(-7.0, min(max_k, knee_raw))
    return -18.0 + hip_off, 36.0 + knee_off, in_swing, (u / sf if in_swing else (u - sf) / duty)


def eval_walk_single_surface(sim: MuJoCo4WalkEngine, p: dict, record_traj=False, ticks=160):
    res = {}
    dur_s = ticks * 0.025

    for mode, wdir in (("F", 1), ("B", -1)):
        sim.reset_stand()
        x0, y0, z0, _, _, yaw0 = sim.get_pose_rpy()
        cur_ctrl = np.array([math.radians(-18.0), math.radians(36.0)] * 4 + [0.0], dtype=np.float64)
        tgt_ctrl = cur_ctrl.copy()

        phase = 0.0
        blend = 0.0
        max_roll = 0.0
        max_pitch = 0.0
        max_yaw_err = 0.0
        min_z_cm = 99.0
        mean_z_list = []

        swing_mid_clears = []
        swing_drag_count = 0
        swing_hard_drag = 0
        swing_drag_slip_sum = 0.0
        swing_peaks = [[] for _ in range(4)]
        cur_cycle_peak = [0.0, 0.0, 0.0, 0.0]
        was_swing = [False, False, False, False]

        traj = {"t": [], "x": [], "y": [], "z": [], "roll": [], "pitch": [], "yaw": [],
                "c_rr": [], "c_fr": [], "c_rl": [], "c_fl": []}

        for k in range(ticks):
            blend = min(1.0, blend + 0.08)
            legs = [
                (0, phase + math.pi, p["ampHipRear"],  p["ampKneeRear"],  False),
                (1, phase,           p["ampHipFront"], p["ampKneeFront"], True),
                (2, phase,           p["ampHipRear"],  p["ampKneeRear"],  False),
                (3, phase + math.pi, p["ampHipFront"], p["ampKneeFront"], True),
            ]
            leg_swing = [False] * 4
            leg_s = [0.0] * 4
            for idx, ph, ha, ka, is_f in legs:
                h_deg, k_deg, in_sw, s_frac = compute_leg_cmd_deg(ph, ha, ka, wdir, p, blend, is_f)
                tgt_ctrl[2 * idx] = math.radians(h_deg)
                tgt_ctrl[2 * idx + 1] = math.radians(k_deg)
                leg_swing[idx] = in_sw
                leg_s[idx] = s_frac

            cur_ctrl = sim.step_25ms_slew(tgt_ctrl, cur_ctrl)
            phase = (phase + p["phaseSpeed"]) % (2.0 * math.pi)

            x, y, z, roll, pitch, yaw = sim.get_pose_rpy()
            clears, slips = sim.get_foot_clearances_mm_and_slip()
            dyaw = (yaw - yaw0 + 180.0) % 360.0 - 180.0

            if k >= 20:
                max_roll = max(max_roll, abs(roll))
                max_pitch = max(max_pitch, abs(pitch))
                max_yaw_err = max(max_yaw_err, abs(dyaw))
                min_z_cm = min(min_z_cm, z * 100.0)
                mean_z_list.append(z * 100.0)

                for i in range(4):
                    if leg_swing[i]:
                        cur_cycle_peak[i] = max(cur_cycle_peak[i], clears[i])
                        if 0.15 <= leg_s[i] <= 0.85:
                            swing_mid_clears.append(clears[i])
                            if clears[i] < 2.0:
                                swing_drag_count += 1
                                swing_drag_slip_sum += slips[i]
                            if clears[i] < 0.8:
                                swing_hard_drag += 1
                    else:
                        if was_swing[i] and cur_cycle_peak[i] > 0.0:
                            swing_peaks[i].append(cur_cycle_peak[i])
                        cur_cycle_peak[i] = 0.0
                    was_swing[i] = leg_swing[i]

            if record_traj:
                traj["t"].append(round((k + 1) * 0.025, 3))
                traj["x"].append(round((x - x0) * 100.0, 2))
                traj["y"].append(round((y - y0) * 100.0, 2))
                traj["z"].append(round(z * 100.0, 2))
                traj["roll"].append(round(roll, 2))
                traj["pitch"].append(round(pitch, 2))
                traj["yaw"].append(round(dyaw, 2))
                traj["c_rr"].append(round(clears[0], 2))
                traj["c_fr"].append(round(clears[1], 2))
                traj["c_rl"].append(round(clears[2], 2))
                traj["c_fl"].append(round(clears[3], 2))

        dx_cm = (x - x0) * 100.0 * wdir
        dy_cm = abs((y - y0) * 100.0)
        speed_cms = dx_cm / dur_s
        per_leg_peaks = [round(float(np.mean(lst)), 1) if lst else 0.0 for lst in swing_peaks]
        peak_clear_mm = float(np.mean(per_leg_peaks))
        min_leg_peak_mm = min(per_leg_peaks)
        mean_clear_mm = float(np.mean(swing_mid_clears)) if swing_mid_clears else 0.0
        n_sw = max(1, len(swing_mid_clears))
        drag_pct = 100.0 * swing_drag_count / n_sw
        hard_drag_pct = 100.0 * swing_hard_drag / n_sw
        drag_slip = swing_drag_slip_sum / n_sw

        res[mode] = {
            "dist_cm": round(dx_cm, 2),
            "speed_cms": round(speed_cms, 2),
            "lat_drift_cm": round(dy_cm, 2),
            "max_yaw_deg": round(max_yaw_err, 2),
            "per_leg_peaks": per_leg_peaks,
            "peak_clear_mm": round(peak_clear_mm, 2),
            "min_leg_peak_mm": round(min_leg_peak_mm, 2),
            "mean_clear_mm": round(mean_clear_mm, 2),
            "drag_pct": round(drag_pct, 1),
            "hard_drag_pct": round(hard_drag_pct, 1),
            "drag_slip_cms": round(drag_slip, 2),
            "max_roll": round(max_roll, 2),
            "max_pitch": round(max_pitch, 2),
            "min_z_cm": round(min_z_cm, 2),
            "mean_z_cm": round(float(np.mean(mean_z_list)) if mean_z_list else 0.0, 2),
        }
        if record_traj:
            res[mode]["traj"] = traj
    return res


def score_multi_surface(sim_tile, sim_mat, p, record_traj=False, ticks=160):
    r_tile = eval_walk_single_surface(sim_tile, p, record_traj=record_traj, ticks=ticks)
    r_mat = eval_walk_single_surface(sim_mat, p, record_traj=record_traj, ticks=ticks)

    total = 0.0
    for weight, r in ((0.55, r_tile), (0.45, r_mat)):
        for m_w, mode in ((0.60, "F"), (0.40, "B")):
            d = r[mode]
            w = weight * m_w
            s = 0.0
            # 1. Brisk real forward/backward speed (target 10..18 cm/s!)
            s += min(20.0, d["speed_cms"]) * 4.5
            if d["speed_cms"] < 8.5:
                s -= (8.5 - d["speed_cms"]) * 10.0

            # 2. High, symmetric foot clearance on ALL 4 legs (anti-drag!)
            s += min(18.0, d["peak_clear_mm"]) * 1.8
            s += min(16.0, d["min_leg_peak_mm"]) * 3.0
            s += min(12.0, d["mean_clear_mm"]) * 2.5

            # 3. Crush any floor dragging/scraping during mid-swing!
            s -= d["drag_pct"] * 1.6
            s -= d["hard_drag_pct"] * 2.4
            s -= d["drag_slip_cms"] * 1.8

            # 4. Stability, straightness, no tipping!
            s -= d["lat_drift_cm"] * 1.2
            s -= max(0.0, d["max_yaw_deg"] - 4.0) * 1.0
            s -= max(0.0, d["max_roll"] - 7.5) * 6.0
            s -= max(0.0, d["max_pitch"] - 7.5) * 6.0
            if d["max_roll"] > 14.0 or d["max_pitch"] > 14.0:
                s -= 150.0  # Reject anything near tipping
            if d["min_z_cm"] < 6.4:
                s -= (6.4 - d["min_z_cm"]) * 45.0
            total += w * s

    return round(total, 2), {"tile": r_tile, "mat": r_mat}


def vec_to_params(v):
    return {
        "ampHipFront": round(float(v[0]), 2),
        "ampHipRear": round(float(v[1]), 2),
        "ampKneeFront": round(float(v[2]), 2),
        "ampKneeRear": round(float(v[3]), 2),
        "phaseSpeed": round(float(v[4]), 3),
        "dutyFactor": round(float(v[5]), 3),
        "stanceKneeComp": round(float(v[6]), 2),
        "hipCenterBias": round(float(v[7]), 2),
        "dirHipBias": round(float(v[8]), 2),
        "rearBiasDeg": round(float(v[9]), 2),
        "liftExp": round(float(v[10]), 2),
        "bwdKneeBoost": round(float(v[11]), 2),
        "dirPitchTrim": round(float(v[12]), 2),
        "swingHipStart": round(float(v[13]), 2),
        "swingHipEnd": round(float(v[14]), 2),
        "liftSkew": round(float(v[15]), 2),
        "maxHipSwing": 28.0,
        "maxKneeSwing": 58.0,  # 100% an toan voi standAngles [40,38,155,95] -> luon trong [20°, 162°]!
    }


def print_summary(tag, sc, res):
    print(f"\n=== {tag} | SCORE = {sc:.2f} ===")
    for surf_name, surf_key in (("San gach men (mu=0.55)", "tile"), ("San nham/tham (mu=0.90)", "mat")):
        for mode in ("F", "B"):
            d = res[surf_key][mode]
            print(
                f"  [{surf_name} | '{mode}'] "
                f"v={d['speed_cms']:5.1f}cm/s ({d['dist_cm']:5.1f}cm) | "
                f"4chan={str(d['per_leg_peaks']):23s} tb={d['mean_clear_mm']:4.1f}mm | "
                f"LET={d['drag_pct']:4.1f}% (nang={d['hard_drag_pct']:4.1f}%) | "
                f"R={d['max_roll']:4.1f}° P={d['max_pitch']:4.1f}°"
            )


# ===================== VE BIEU DO SO SANH BANG PILLOW =======================
def load_font(size, bold=False):
    candidates = [
        r"C:\Windows\Fonts\segoeui.ttf" if not bold else r"C:\Windows\Fonts\segoeuib.ttf",
        r"C:\Windows\Fonts\arial.ttf" if not bold else r"C:\Windows\Fonts\arialbd.ttf",
    ]
    for p in candidates:
        if os.path.exists(p):
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def generate_comparison_chart_pil(old_res, new_res, history, old_p, new_p):
    W, H = 1600, 960
    img = Image.new("RGB", (W, H), (15, 23, 42))
    dr = ImageDraw.Draw(img)

    f_title = load_font(24, bold=True)
    f_sub = load_font(15, bold=True)
    f_lbl = load_font(12, bold=False)
    f_sm = load_font(11, bold=False)
    f_val = load_font(12, bold=True)

    # Header
    dr.text((32, 18), "HUAN LUYEN BUOC DI CHONG LET SAN ('F' & 'B') TREN MUJOCO 4.0.1 - QUADRUPED ROBOT", fill=(248, 250, 252), font=f_title)
    dr.text((32, 50), "Do truc tiep khoang cach ban chan - mat san (mj_geomDistance) tren san gach men (mu=0.55) & san nham (mu=0.90) | Gioi han toc do servo MG90S/SG90", fill=(148, 163, 184), font=f_lbl)

    def panel_box(x0, y0, x1, y1, title):
        dr.rounded_rectangle([x0, y0, x1, y1], radius=12, fill=(30, 41, 59), outline=(71, 85, 105), width=2)
        dr.text((x0 + 14, y0 + 10), title, fill=(241, 245, 249), font=f_sub)
        return (x0 + 54, y0 + 42, x1 - 18, y1 - 36)

    def draw_grid(px0, py0, px1, py1, x_min, x_max, y_min, y_max, nx=5, ny=4, x_fmt="{:.1f}", y_fmt="{:.0f}"):
        dr.rectangle([px0, py0, px1, py1], fill=(15, 23, 42), outline=(71, 85, 105), width=1)
        for i in range(ny + 1):
            yv = y_min + (y_max - y_min) * i / ny
            yy = py1 - (py1 - py0) * i / ny
            dr.line([px0, yy, px1, yy], fill=(51, 65, 85), width=1)
            dr.text((px0 - 46, yy - 7), y_fmt.format(yv), fill=(148, 163, 184), font=f_sm)
        for i in range(nx + 1):
            xv = x_min + (x_max - x_min) * i / nx
            xx = px0 + (px1 - px0) * i / nx
            dr.line([xx, py0, xx, py1], fill=(51, 65, 85), width=1)
            dr.text((xx - 12, py1 + 6), x_fmt.format(xv), fill=(148, 163, 184), font=f_sm)

    def plot_line(px0, py0, px1, py1, xs, ys, x_min, x_max, y_min, y_max, color, width=2, dashed=False):
        pts = []
        for xv, yv in zip(xs, ys):
            xx = px0 + (xv - x_min) / max(1e-9, x_max - x_min) * (px1 - px0)
            yy = py1 - (yv - y_min) / max(1e-9, y_max - y_min) * (py1 - py0)
            yy = max(py0, min(py1, yy))
            pts.append((xx, yy))
        if not dashed:
            if len(pts) >= 2:
                dr.line(pts, fill=color, width=width)
        else:
            for i in range(0, len(pts) - 1, 2):
                dr.line([pts[i], pts[i + 1]], fill=color, width=width)

    # ---- PANEL 1 (Top Left, wide): Foot Clearance mm (Tile Forward 'F') ----
    px0, py0, px1, py1 = panel_box(24, 82, 1040, 495, "1. Do cao NHAC BAN CHAN that (mm) - Di Tien 'F' tren san gach men (mu=0.55)")
    i0, i1 = 40, 128  # 1.0s .. 3.2s
    t_old = old_res["tile"]["F"]["traj"]["t"][i0:i1]
    t_new = new_res["tile"]["F"]["traj"]["t"][i0:i1]
    ymax1 = max(29.0, max(new_res["tile"]["F"]["traj"]["c_rr"][i0:i1] + new_res["tile"]["F"]["traj"]["c_fr"][i0:i1]) + 8.5)
    draw_grid(px0, py0, px1, py1, t_old[0], t_old[-1], 0.0, ymax1, nx=6, ny=5, x_fmt="{:.1f}s", y_fmt="{:.0f}mm")

    # Danger drag zone (< 2 mm)
    y_drag = py1 - (2.0 / ymax1) * (py1 - py0)
    dr.rectangle([px0 + 1, y_drag, px1 - 1, py1 - 1], fill=(127, 29, 29))
    dr.text((px0 + 8, y_drag + 2), "VUNG LET / QUET SAN (< 2 mm)", fill=(254, 202, 202), font=f_sm)

    plot_line(px0, py0, px1, py1, t_old, old_res["tile"]["F"]["traj"]["c_fr"][i0:i1], t_old[0], t_old[-1], 0, ymax1, (248, 113, 113), 2, dashed=True)
    plot_line(px0, py0, px1, py1, t_old, old_res["tile"]["F"]["traj"]["c_rr"][i0:i1], t_old[0], t_old[-1], 0, ymax1, (251, 146, 60), 2, dashed=True)
    plot_line(px0, py0, px1, py1, t_new, new_res["tile"]["F"]["traj"]["c_fr"][i0:i1], t_new[0], t_new[-1], 0, ymax1, (56, 189, 248), 3)
    plot_line(px0, py0, px1, py1, t_new, new_res["tile"]["F"]["traj"]["c_rr"][i0:i1], t_new[0], t_new[-1], 0, ymax1, (52, 211, 153), 3)

    # Legend P1
    lx, ly = px0 + 10, py0 + 8
    for col, txt in [
        ((248, 113, 113), f"Ban CU - Truoc FR (dinh {old_res['tile']['F']['per_leg_peaks'][1]}mm)"),
        ((251, 146, 60),  f"Ban CU - Sau RR (dinh {old_res['tile']['F']['per_leg_peaks'][0]}mm -> LET!)"),
        ((56, 189, 248),  f"Ban MOI MuJoCo - Truoc FR (dinh {new_res['tile']['F']['per_leg_peaks'][1]}mm)"),
        ((52, 211, 153),  f"Ban MOI MuJoCo - Sau RR (dinh {new_res['tile']['F']['per_leg_peaks'][0]}mm)"),
    ]:
        dr.rectangle([lx, ly + 3, lx + 14, ly + 11], fill=col)
        dr.text((lx + 20, ly), txt, fill=(241, 245, 249), font=f_sm)
        ly += 17

    # ---- PANEL 2 (Top Right): Convergence Curve ----
    px0, py0, px1, py1 = panel_box(1060, 82, 1576, 495, "2. Qua trinh hoi tu Huan luyen MuJoCo 4.0.1")
    iters = [h["iter"] for h in history]
    scores = [h["score"] for h in history]
    smin, smax = min(scores) - 10, max(scores) + 15
    draw_grid(px0, py0, px1, py1, 0, max(iters), smin, smax, nx=4, ny=5, x_fmt="{:.0f}", y_fmt="{:.0f}")
    plot_line(px0, py0, px1, py1, iters, scores, 0, max(iters), smin, smax, (56, 189, 248), 3)
    dr.text((px0 + 12, py0 + 12), f"Diem Ban CU: {scores[0]:.1f}", fill=(248, 113, 113), font=f_val)
    dr.text((px0 + 12, py0 + 30), f"Diem Ban MOI: {scores[-1]:.1f}", fill=(52, 211, 153), font=f_val)

    # ---- PANEL 3 (Bottom Left): Distance X vs Time ----
    px0, py0, px1, py1 = panel_box(24, 515, 535, 938, "3. Quang duong di duoc trong 4.0s (San gach men)")
    tf_o = old_res["tile"]["F"]["traj"]["t"]
    xf_o = old_res["tile"]["F"]["traj"]["x"]
    xb_o = [-v for v in old_res["tile"]["B"]["traj"]["x"]]
    tf_n = new_res["tile"]["F"]["traj"]["t"]
    xf_n = new_res["tile"]["F"]["traj"]["x"]
    xb_n = [-v for v in new_res["tile"]["B"]["traj"]["x"]]
    ymax3 = max(45.0, max(xf_n + xb_n + xf_o + xb_o) + 5.0)
    draw_grid(px0, py0, px1, py1, 0.0, 4.0, 0.0, ymax3, nx=4, ny=5, x_fmt="{:.1f}s", y_fmt="{:.0f}cm")
    plot_line(px0, py0, px1, py1, tf_o, xf_o, 0, 4.0, 0, ymax3, (248, 113, 113), 2, dashed=True)
    plot_line(px0, py0, px1, py1, tf_o, xb_o, 0, 4.0, 0, ymax3, (251, 146, 60), 2, dashed=True)
    plot_line(px0, py0, px1, py1, tf_n, xf_n, 0, 4.0, 0, ymax3, (56, 189, 248), 3)
    plot_line(px0, py0, px1, py1, tf_n, xb_n, 0, 4.0, 0, ymax3, (52, 211, 153), 3)
    lx, ly = px0 + 10, py0 + 10
    for col, txt in [
        ((56, 189, 248),  f"MOI Tien 'F': {new_res['tile']['F']['speed_cms']:.1f} cm/s ({new_res['tile']['F']['dist_cm']:.0f}cm)"),
        ((52, 211, 153),  f"MOI Lui  'B': {new_res['tile']['B']['speed_cms']:.1f} cm/s ({new_res['tile']['B']['dist_cm']:.0f}cm)"),
        ((248, 113, 113), f"CU  Tien 'F': {old_res['tile']['F']['speed_cms']:.1f} cm/s ({old_res['tile']['F']['dist_cm']:.0f}cm)"),
        ((251, 146, 60),  f"CU  Lui  'B': {old_res['tile']['B']['speed_cms']:.1f} cm/s ({old_res['tile']['B']['dist_cm']:.0f}cm)"),
    ]:
        dr.rectangle([lx, ly + 3, lx + 14, ly + 11], fill=col)
        dr.text((lx + 20, ly), txt, fill=(241, 245, 249), font=f_sm)
        ly += 17

    # ---- PANEL 4 (Bottom Middle): Bar Chart Comparison ----
    px0, py0, px1, py1 = panel_box(555, 515, 1135, 938, "4. So sanh Truoc & Sau (San gach men mu=0.55)")
    cats = [
        ("Let san 'F'\n(%)", old_res["tile"]["F"]["drag_pct"], new_res["tile"]["F"]["drag_pct"], 100.0),
        ("Let san 'B'\n(%)", old_res["tile"]["B"]["drag_pct"], new_res["tile"]["B"]["drag_pct"], 100.0),
        ("Nhac min4\n'F' (mm)", old_res["tile"]["F"]["min_leg_peak_mm"], new_res["tile"]["F"]["min_leg_peak_mm"], 25.0),
        ("Nhac min4\n'B' (mm)", old_res["tile"]["B"]["min_leg_peak_mm"], new_res["tile"]["B"]["min_leg_peak_mm"], 25.0),
        ("Toc do 'F'\n(cm/s)", old_res["tile"]["F"]["speed_cms"], new_res["tile"]["F"]["speed_cms"], 20.0),
    ]
    dr.rectangle([px0, py0, px1, py1], fill=(15, 23, 42), outline=(71, 85, 105), width=1)
    n_c = len(cats)
    slot_w = (px1 - px0) / n_c
    bar_w = slot_w * 0.30
    for idx, (label, ov, nv, vmax) in enumerate(cats):
        cx = px0 + slot_w * (idx + 0.5)
        oh = min(1.0, max(0.0, ov / vmax)) * (py1 - py0 - 38)
        nh = min(1.0, max(0.0, nv / vmax)) * (py1 - py0 - 38)
        dr.rectangle([cx - bar_w - 3, py1 - oh, cx - 3, py1 - 1], fill=(248, 113, 113))
        dr.rectangle([cx + 3, py1 - nh, cx + bar_w + 3, py1 - 1], fill=(52, 211, 153))
        dr.text((cx - bar_w - 2, py1 - oh - 16), f"{ov:.1f}", fill=(254, 202, 202), font=f_sm)
        dr.text((cx + 3, py1 - nh - 16), f"{nv:.1f}", fill=(167, 243, 208), font=f_sm)
        for li, line in enumerate(label.split("\n")):
            dr.text((cx - 32, py1 + 4 + li * 13), line, fill=(203, 213, 225), font=f_sm)
    dr.rectangle([px1 - 165, py0 + 8, px1 - 151, py0 + 18], fill=(248, 113, 113))
    dr.text((px1 - 146, py0 + 6), "Ban CU", fill=(241, 245, 249), font=f_sm)
    dr.rectangle([px1 - 92, py0 + 8, px1 - 78, py0 + 18], fill=(52, 211, 153))
    dr.text((px1 - 73, py0 + 6), "Ban MOI", fill=(241, 245, 249), font=f_sm)

    # ---- PANEL 5 (Bottom Right): Summary Parameter Card ----
    px0, py0, px1, py1 = panel_box(1155, 515, 1576, 938, "5. Bo thong so MuJoCo 4.0.1 moi")
    dr.rectangle([px0 - 38, py0, px1, py1 + 14], fill=(15, 23, 42), outline=(71, 85, 105), width=1)
    rows = [
        ("ampHipFront / Rear", f"{new_p['ampHipFront']}° / {new_p['ampHipRear']}°"),
        ("ampKneeFront / Rear", f"{new_p['ampKneeFront']}° / {new_p['ampKneeRear']}°"),
        ("dutyFactor (Trot)", f"{new_p['dutyFactor']} (cu: 0.71)"),
        ("phaseSpeed", f"{new_p['phaseSpeed']} rad/tick"),
        ("stanceKneeComp", f"{new_p['stanceKneeComp']:+.2f}° (Day than len!)"),
        ("hipCenterBias", f"{new_p['hipCenterBias']:+.2f}° (Can bang CoM)"),
        ("dirHipBias", f"{new_p['dirHipBias']:+.2f}°"),
        ("liftExp / liftSkew", f"{new_p['liftExp']} / {new_p['liftSkew']}"),
        ("swingHip [Start..End]", f"[{new_p['swingHipStart']}..{new_p['swingHipEnd']}]"),
        ("bwdKneeBoost", f"{new_p['bwdKneeBoost']}x"),
        ("Roll / Pitch max ('F')", f"{new_res['tile']['F']['max_roll']:.1f}° / {new_res['tile']['F']['max_pitch']:.1f}°"),
        ("San nham 'F' let san", f"{new_res['mat']['F']['drag_pct']:.1f}% (cu: {old_res['mat']['F']['drag_pct']:.1f}%)"),
        ("San nham 'F' toc do", f"{new_res['mat']['F']['speed_cms']:.1f} cm/s (cu: {old_res['mat']['F']['speed_cms']:.1f})"),
    ]
    yy = py0 + 10
    for k, v in rows:
        dr.text((px0 - 28, yy), k, fill=(148, 163, 184), font=f_lbl)
        dr.text((px0 + 132, yy), v, fill=(52, 211, 153), font=f_val)
        yy += 26

    img.save(OUT_PNG)
    print(f"\n[OK] Da luu bieu do so sanh: {OUT_PNG}")


def main():
    t0 = time.time()
    os.makedirs(SCRATCH_DIR, exist_ok=True)
    xml_tile = make_surface_xml(XML_PATH, os.path.join(SCRATCH_DIR, "quadruped_robot_tile.xml"), 0.55)
    xml_mat = make_surface_xml(XML_PATH, os.path.join(SCRATCH_DIR, "quadruped_robot_mat.xml"), 0.90)

    sim_tile = MuJoCo4WalkEngine(xml_tile)
    sim_mat = MuJoCo4WalkEngine(xml_mat)
    print(f"MuJoCo version: {sim_tile.mj.mj_version()} | Floor gid={sim_tile.floor_gid} | Feet gids={sim_tile.foot_gids}")

    old_score, old_res = score_multi_surface(sim_tile, sim_mat, OLD_PARAMS, record_traj=True, ticks=160)
    print_summary("BAN CU (Firmware hien tai)", old_score, old_res)

    # 16D search space (strictly within safe hardware servo limits!)
    bounds = [
        (17.0, 25.0),   # 0: ampHipFront
        (16.0, 24.0),   # 1: ampHipRear
        (40.0, 56.0),   # 2: ampKneeFront
        (42.0, 58.0),   # 3: ampKneeRear
        (0.160, 0.240), # 4: phaseSpeed
        (0.500, 0.620), # 5: dutyFactor
        (-7.0, -1.5),   # 6: stanceKneeComp (Active Stance Push-Up!)
        (6.0, 11.5),    # 7: hipCenterBias (CoM centering - keeps ALL 4 legs off floor!)
        (-2.5, 3.0),    # 8: dirHipBias
        (-1.5, 2.0),    # 9: rearBiasDeg
        (0.32, 0.62),   # 10: liftExp
        (0.95, 1.16),   # 11: bwdKneeBoost
        (-2.0, 2.5),    # 12: dirPitchTrim
        (0.08, 0.22),   # 13: swingHipStart
        (0.78, 0.94),   # 14: swingHipEnd
        (0.30, 0.54),   # 15: liftSkew (<0.50 = nhac nhanh & ha kip cham san dung luc bat dau stance!)
    ]

    seeds = [
        [22.0, 21.0, 50.0, 54.0, 0.190, 0.55, -5.0,  8.8,  0.5, 0.2, 0.42, 1.04, 0.5, 0.14, 0.86, 0.40],
        [23.5, 22.0, 52.0, 56.0, 0.205, 0.54, -5.5,  9.2,  1.0, 0.0, 0.45, 1.02, 0.0, 0.12, 0.88, 0.36],
        [21.0, 20.0, 48.0, 52.0, 0.180, 0.56, -4.5,  8.5,  0.0, 0.3, 0.38, 1.05, 0.8, 0.15, 0.85, 0.42],
        [24.0, 22.5, 54.0, 57.0, 0.215, 0.53, -6.0,  9.5,  1.2, 0.0, 0.48, 1.00, 0.2, 0.10, 0.90, 0.35],
        [22.5, 21.5, 46.0, 52.0, 0.200, 0.55, -5.0,  8.2,  0.8, 0.5, 0.44, 1.06, 0.4, 0.12, 0.88, 0.38],
        [23.0, 21.0, 51.0, 55.0, 0.220, 0.52, -5.5,  9.0,  1.5, 0.2, 0.46, 1.02, 0.0, 0.12, 0.90, 0.34],
        [21.5, 20.5, 53.0, 56.0, 0.195, 0.56, -4.8,  9.3,  0.6, 0.0, 0.40, 1.04, 0.5, 0.14, 0.88, 0.38],
        [24.0, 23.0, 49.0, 54.0, 0.210, 0.54, -6.2,  8.6,  1.0, 0.0, 0.50, 1.02, 0.0, 0.10, 0.92, 0.34],
    ]

    rng = np.random.default_rng(2026)
    candidates = list(seeds)
    for _ in range(72):
        candidates.append([float(rng.uniform(lo, hi)) for lo, hi in bounds])

    best_score = old_score
    best_vec = seeds[0]
    best_params = OLD_PARAMS
    history = [{"iter": 0, "score": old_score}]

    print("\n[STAGE 1] Kham pha 80 ung vien tren 2 be mat (Gach men mu=0.55 & San nham mu=0.90)...")
    for idx, cand in enumerate(candidates, 1):
        p = vec_to_params(cand)
        sc, res = score_multi_surface(sim_tile, sim_mat, p, record_traj=False, ticks=110)
        if sc > best_score:
            best_score = sc
            best_vec = list(cand)
            best_params = p
            ft = res["tile"]["F"]
            bt = res["tile"]["B"]
            print(
                f"  [Gen {idx:02d}] NEW BEST! score={sc:6.2f} | "
                f"F: {ft['speed_cms']:4.1f}cm/s 4c={ft['per_leg_peaks']} let={ft['drag_pct']:4.1f}% | "
                f"B: {bt['speed_cms']:4.1f}cm/s 4c={bt['per_leg_peaks']} let={bt['drag_pct']:4.1f}%"
            )
        history.append({"iter": idx, "score": best_score})

    print("\n[STAGE 2] Tinh chinh cuc bo 80 vong (danh gia day du 4.0s x 2 be mat)...")
    best_score, _ = score_multi_surface(sim_tile, sim_mat, best_params, record_traj=False, ticks=160)
    scales = [1.4, 1.4, 2.5, 2.5, 0.015, 0.022, 0.9, 0.9, 0.7, 0.5, 0.05, 0.04, 0.5, 0.03, 0.03, 0.04]
    for step in range(80):
        decay = 1.0 - 0.75 * (step / 80.0)
        cand = list(best_vec)
        n_mut = int(rng.integers(3, 7))
        dims = rng.choice(len(bounds), size=n_mut, replace=False)
        for i in dims:
            lo, hi = bounds[i]
            cand[i] = max(lo, min(hi, cand[i] + float(rng.normal(0.0, scales[i] * decay))))
        if cand[14] - cand[13] < 0.55:
            cand[14] = min(bounds[14][1], cand[13] + 0.55)

        p = vec_to_params(cand)
        sc, res = score_multi_surface(sim_tile, sim_mat, p, record_traj=False, ticks=160)
        if sc > best_score:
            best_score = sc
            best_vec = cand
            best_params = p
            ft = res["tile"]["F"]
            bt = res["tile"]["B"]
            print(
                f"  [Fine {step+1:02d}] NEW BEST! score={sc:6.2f} | "
                f"F: {ft['speed_cms']:4.1f}cm/s 4c={ft['per_leg_peaks']} let={ft['drag_pct']:4.1f}% | "
                f"B: {bt['speed_cms']:4.1f}cm/s 4c={bt['per_leg_peaks']} let={bt['drag_pct']:4.1f}%"
            )
        history.append({"iter": len(candidates) + step + 1, "score": best_score})

    final_score, final_res = score_multi_surface(sim_tile, sim_mat, best_params, record_traj=True, ticks=160)
    print_summary("BAN MOI TOI UU MUJOCO 4.0.1 (CHONG LET SAN)", final_score, final_res)
    print("\nTHONG SO TOI UU:")
    for k, v in best_params.items():
        print(f"  {k:16s} = {v}")
    print(f"\nTong thoi gian huan luyen: {time.time() - t0:.1f}s")

    with open(OUT_JSON, "w", encoding="utf-8") as f:
        json.dump({
            "old_params": OLD_PARAMS,
            "old_score": old_score,
            "old_res": old_res,
            "new_params": best_params,
            "new_score": final_score,
            "new_res": final_res,
            "history": history,
        }, f, indent=2)

    generate_comparison_chart_pil(old_res, final_res, history, OLD_PARAMS, best_params)
    sim_tile.close()
    sim_mat.close()


if __name__ == "__main__":
    main()
