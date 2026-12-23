import json
import math
import os
import time
import numpy as np

SCRATCH_JSON = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results", "gait_results.json")


def rot_matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr],
    ], dtype=np.float64)


class ThickFormexQuadrupedSim:
    """
    3D rigid-body + asymmetric thick-border Formex foot contact simulator.
    Models the user's hand-cut Formex frame WITH the thick black outline (+3.2 mm):
      - r_foot = 8.2 mm (vs 5.0 mm standard)
      - Asymmetric foot profile from PDF: square heel (-12mm, lower by 1.5mm) vs upturned toe (+17mm, raised +2.5mm)
      - Heel-snag penalty when moving backward while foot scrapes floor without sufficient lift clearance
    """

    HIP_ANCHORS = (
        (-0.046, -0.045, -0.004),  # 0: RR
        (+0.046, -0.045, -0.004),  # 1: FR
        (-0.046, +0.045, -0.004),  # 2: RL
        (+0.046, +0.045, -0.004),  # 3: FL
    )

    def __init__(self, rng=None, randomize=False):
        self.dt = 0.004
        self.substeps = 6

        self.L1 = [0.030, 0.030, 0.030, 0.030]
        self.L2 = [0.036, 0.036, 0.036, 0.036]
        self.r_foot = 0.0082  # 5.0 mm nominal + 3.2 mm thick black PDF border
        self.hip_bias_deg = [0.0, 0.0, 0.0, 0.0]
        self.knee_bias_deg = [0.0, 0.0, 0.0, 0.0]
        self.com_offset = np.array([-0.002, 0.0, 0.012], dtype=np.float64)
        self.mu = 0.72

        if randomize and rng is not None:
            for i in range(4):
                self.L1[i] += float(rng.uniform(-0.002, 0.002))
                self.L2[i] += float(rng.uniform(-0.002, 0.002))
                self.hip_bias_deg[i] = float(rng.uniform(-2.5, 2.5))
                self.knee_bias_deg[i] = float(rng.uniform(-2.5, 2.5))
            self.com_offset += rng.uniform([-0.004, -0.003, -0.002], [0.004, 0.003, 0.004])
            self.mu = float(rng.uniform(0.50, 0.85))

        self.mass = 0.375  # slightly heavier due to thicker Formex cutouts
        self.inertia = np.array([3.4e-4, 6.0e-4, 6.7e-4], dtype=np.float64)
        self.max_force_z = (3.8, 3.2, 3.8, 3.2)
        self.servo_tau = 0.035
        self.servo_max_deg_s = 360.0

        self.k_n = 1150.0
        self.c_n = 25.0
        self.c_t = 32.0

        self.base_hip = -20.0
        self.base_knee = 40.0
        self.reset()

    def reset(self):
        self.pos = np.array([0.0, 0.0, 0.070], dtype=np.float64)
        self.vel = np.zeros(3, dtype=np.float64)
        self.rpy = np.zeros(3, dtype=np.float64)
        self.omega = np.zeros(3, dtype=np.float64)
        self.q_hip = np.full(4, self.base_hip, dtype=np.float64)
        self.q_knee = np.full(4, self.base_knee, dtype=np.float64)
        self.prev_hip = self.q_hip.copy()
        self.prev_knee = self.q_knee.copy()
        self.last_foot_min_z = [0.0, 0.0, 0.0, 0.0]
        self.last_foot_vx = [0.0, 0.0, 0.0, 0.0]

    def step_control(self, cmd_hip_deg, cmd_knee_deg):
        max_step = self.servo_max_deg_s * self.dt
        gain = self.dt / self.servo_tau
        deg2rad = math.pi / 180.0
        inv_dt = 1.0 / self.dt

        for _ in range(self.substeps):
            self.prev_hip[:] = self.q_hip
            self.prev_knee[:] = self.q_knee

            for i in range(4):
                dh = max(-max_step, min(max_step, (cmd_hip_deg[i] - self.q_hip[i]) * gain))
                dk = max(-max_step, min(max_step, (cmd_knee_deg[i] - self.q_knee[i]) * gain))
                self.q_hip[i] = max(-65.0, min(55.0, self.q_hip[i] + dh))
                self.q_knee[i] = max(-10.0, min(105.0, self.q_knee[i] + dk))

            R = rot_matrix(self.rpy[0], self.rpy[1], self.rpy[2])
            cx, cy, cz = self.com_offset
            com_wx = self.pos[0] + R[0, 0]*cx + R[0, 1]*cy + R[0, 2]*cz
            com_wy = self.pos[1] + R[1, 0]*cx + R[1, 1]*cy + R[1, 2]*cz
            com_wz = self.pos[2] + R[2, 0]*cx + R[2, 1]*cy + R[2, 2]*cz

            fx_tot = 0.0
            fy_tot = 0.0
            fz_tot = -self.mass * 9.81
            tx_tot = 0.0
            ty_tot = 0.0
            tz_tot = 0.0

            ox, oy, oz = self.omega
            vx_cm, vy_cm, vz_cm = self.vel

            for leg in range(4):
                th = (self.q_hip[leg] + self.hip_bias_deg[leg]) * deg2rad
                tk = (self.q_knee[leg] + self.knee_bias_deg[leg]) * deg2rad
                dth = (self.q_hip[leg] - self.prev_hip[leg]) * inv_dt * deg2rad
                dtk = (self.q_knee[leg] - self.prev_knee[leg]) * inv_dt * deg2rad
                l1 = self.L1[leg]
                l2 = self.L2[leg]
                ang2 = th + tk
                s1, c1 = math.sin(th), math.cos(th)
                s2, c2 = math.sin(ang2), math.cos(ang2)

                ax, ay, az = self.HIP_ANCHORS[leg]
                kx = -l1 * s1
                kz = -l1 * c1
                vkx = -l1 * c1 * dth
                vkz = +l1 * s1 * dth
                d12 = dth + dtk

                leg_fz_sum = 0.0
                min_z_leg = 1.0
                avg_vx_leg = 0.0
                cf = []

                # Asymmetric PDF foot: square heel (-12mm, lower by 1.5mm), mid belly (0, -l2), upturned toe (+17mm, raised +2.5mm)
                contact_specs = (
                    (-0.012, -l2 - 0.0015, True),
                    (+0.002, -l2,          False),
                    (+0.017, -l2 + 0.0025, False),
                )
                for fx_off, fz_off, is_heel in contact_specs:
                    rx = fx_off * c2 + fz_off * s2
                    rz = -fx_off * s2 + fz_off * c2 - self.r_foot
                    pbx = ax + kx + rx
                    pby = ay
                    pbz = az + kz + rz

                    pwz = self.pos[2] + R[2, 0]*pbx + R[2, 1]*pby + R[2, 2]*pbz
                    if pwz < min_z_leg:
                        min_z_leg = pwz

                    drx = (-fx_off * s2 + fz_off * c2) * d12
                    drz = (-fx_off * c2 - fz_off * s2) * d12
                    vbx = vkx + drx
                    vbz = vkz + drz

                    pwx = self.pos[0] + R[0, 0]*pbx + R[0, 1]*pby + R[0, 2]*pbz
                    pwy = self.pos[1] + R[1, 0]*pbx + R[1, 1]*pby + R[1, 2]*pbz
                    rwx = pwx - com_wx
                    rwy = pwy - com_wy
                    rwz = pwz - com_wz

                    vwx = vx_cm + (oy*rwz - oz*rwy) + (R[0, 0]*vbx + R[0, 2]*vbz)
                    avg_vx_leg += vwx / 3.0

                    if pwz < 0.0:
                        vwy = vy_cm + (oz*rwx - ox*rwz) + (R[1, 0]*vbx + R[1, 2]*vbz)
                        vwz = vz_cm + (ox*rwy - oy*rwx) + (R[2, 0]*vbx + R[2, 2]*vbz)

                        fz = max(0.0, -self.k_n * pwz - self.c_n * vwz)
                        vt_norm = math.hypot(vwx, vwy)
                        # Square heel snags harder when dragging backward (vwx < 0) with thick border!
                        local_mu = self.mu * (1.85 if (is_heel and vwx < -0.02) else 1.0)
                        if vt_norm > 1e-6:
                            ft_mag = min(local_mu * fz, self.c_t * vt_norm)
                            fx = -ft_mag * (vwx / vt_norm)
                            fy = -ft_mag * (vwy / vt_norm)
                        else:
                            fx, fy = 0.0, 0.0

                        leg_fz_sum += fz
                        cf.append((fx, fy, fz, rwx, rwy, rwz))

                self.last_foot_min_z[leg] = min_z_leg
                self.last_foot_vx[leg] = avg_vx_leg

                if cf:
                    sc = (self.max_force_z[leg] / leg_fz_sum) if leg_fz_sum > self.max_force_z[leg] else 1.0
                    for fx, fy, fz, rwx, rwy, rwz in cf:
                        fx *= sc; fy *= sc; fz *= sc
                        fx_tot += fx; fy_tot += fy; fz_tot += fz
                        tx_tot += rwy * fz - rwz * fy
                        ty_tot += rwz * fx - rwx * fz
                        tz_tot += rwx * fy - rwy * fx

            tbx = R[0, 0]*tx_tot + R[1, 0]*ty_tot + R[2, 0]*tz_tot - 0.012 * ox
            tby = R[0, 1]*tx_tot + R[1, 1]*ty_tot + R[2, 1]*tz_tot - 0.014 * oy
            tbz = R[0, 2]*tx_tot + R[1, 2]*ty_tot + R[2, 2]*tz_tot - 0.010 * oz

            self.vel[0] += (fx_tot / self.mass) * self.dt
            self.vel[1] += (fy_tot / self.mass) * self.dt
            self.vel[2] += (fz_tot / self.mass) * self.dt
            self.pos += self.vel * self.dt

            abx = tbx / self.inertia[0]
            aby = tby / self.inertia[1]
            abz = tbz / self.inertia[2]
            self.omega[0] += (R[0, 0]*abx + R[0, 1]*aby + R[0, 2]*abz) * self.dt
            self.omega[1] += (R[1, 0]*abx + R[1, 1]*aby + R[1, 2]*abz) * self.dt
            self.omega[2] += (R[2, 0]*abx + R[2, 1]*aby + R[2, 2]*abz) * self.dt

            roll, pitch, _ = self.rpy
            wx, wy, wz = self.omega
            tp = math.tan(pitch)
            cp_safe = max(0.2, math.cos(pitch))
            self.rpy[0] += (wx + math.sin(roll) * tp * wy + math.cos(roll) * tp * wz) * self.dt
            self.rpy[1] += (math.cos(roll) * wy - math.sin(roll) * wz) * self.dt
            self.rpy[2] += ((math.sin(roll) * wy + math.cos(roll) * wz) / cp_safe) * self.dt

            if abs(self.rpy[0]) > 0.75 or abs(self.rpy[1]) > 0.75 or self.pos[2] < 0.018:
                return False
        return True


def compute_gait_angles(leg_idx, leg_phase, walk_blend, walk_dir, params, sim_rpy=(0.0, 0.0)):
    amp_hip = params["ampHipFront"] if leg_idx in (1, 3) else params["ampHipRear"]
    amp_knee = params["ampKnee"]
    if walk_dir < 0:
        amp_knee *= params.get("bwdKneeBoost", 1.0)
    rear_bias = params.get("rearBiasDeg", 0.0)
    is_front = leg_idx in (1, 3)
    is_right = leg_idx in (0, 1)

    if params.get("mode") in ("baseline", "prev_opt"):
        if params["mode"] == "baseline":
            hip_wave = math.cos(leg_phase) * walk_dir
            sin_w = math.sin(leg_phase)
            lift_wave = sin_w if sin_w > 0.0 else 0.0
            stance_comp = 0.0
            is_swing = sin_w > 0.1
        else:
            # Previous 5mm-foot optimized gait (to quantify scuffing on thick-border Formex!)
            duty = params["dutyFactor"]
            swing_frac = 1.0 - duty
            u = (leg_phase % (2.0 * math.pi)) / (2.0 * math.pi)
            if u < swing_frac:
                s = u / swing_frac
                hip_wave = math.cos(math.pi * s) * walk_dir
                lift_wave = math.sin(math.pi * s) ** 2
                stance_comp = 0.0
                is_swing = True
            else:
                s = (u - swing_frac) / duty
                hip_wave = (-1.0 + 2.0 * s) * walk_dir
                lift_wave = 0.0
                stance_comp = params["stanceKneeComp"] * math.sin(math.pi * s)
                is_swing = False
    else:
        # NEW Anti-Scuff Fast-Lift Gait for Thick Black-Border Formex:
        # 1. Knee lifts rapidly via sin^liftExp (liftExp ~ 0.50) at start of swing BEFORE hip drags!
        # 2. Hip uses delayed cosine push-off so foot clears floor cleanly on both Forward and Backward!
        duty = params["dutyFactor"]
        swing_frac = 1.0 - duty
        lift_exp = params["liftExp"]
        u = (leg_phase % (2.0 * math.pi)) / (2.0 * math.pi)
        if u < swing_frac:
            s = u / swing_frac
            # Delay horizontal swing slightly in first/last 12% so liftoff & touchdown are near-vertical
            s_hip = max(0.0, min(1.0, (s - 0.10) / 0.80))
            hip_wave = math.cos(math.pi * s_hip) * walk_dir
            lift_wave = math.sin(math.pi * s) ** lift_exp
            stance_comp = 0.0
            is_swing = (0.12 < s < 0.88)
        else:
            s = (u - swing_frac) / duty
            hip_wave = (-1.0 + 2.0 * s) * walk_dir
            lift_wave = 0.0
            stance_comp = params["stanceKneeComp"] * math.sin(math.pi * s)
            is_swing = False

    hip_delta = hip_wave * amp_hip * walk_blend
    knee_delta = (lift_wave * amp_knee + stance_comp) * walk_blend

    # Directional pitch trim: bias weight slightly opposite to heel-catch side when reversing
    dir_trim = params.get("dirPitchTrim", 0.0) * walk_dir
    bias_hip = ((-rear_bias + dir_trim) * 0.35) if is_front else ((rear_bias - dir_trim) * 0.35)
    bias_knee = ((-rear_bias + dir_trim) * 0.45) if is_front else ((rear_bias - dir_trim) * 0.45)

    imu_comp = 0.0
    if params.get("use_imu", False):
        roll_deg = math.degrees(sim_rpy[0])
        pitch_deg = math.degrees(sim_rpy[1])
        roll_sign = +1.0 if is_right else -1.0
        pitch_sign = -1.0 if is_front else +1.0
        imu_comp = -(params["kp_roll"] * roll_deg * roll_sign + params["kp_pitch"] * pitch_deg * pitch_sign)
        imu_comp = max(-12.0, min(12.0, imu_comp))

    return hip_delta + bias_hip, knee_delta + bias_knee + imu_comp, is_swing


def evaluate_direction(params, walk_dir=1, n_trials=15, steps=150, record_trace=False, seed=777):
    rng = np.random.default_rng(seed)
    scores, roll_list, pitch_list, z_list, vx_list = [], [], [], [], []
    clearance_list, scuff_list = [], []
    trace = None

    for tr in range(n_trials):
        sim = ThickFormexQuadrupedSim(rng=rng, randomize=(not record_trace or tr > 0))
        phase = 0.0
        walk_blend = 0.0
        rolls, pitches, zs = [], [], []
        swing_max_clear = []
        scuff_cm = 0.0
        ts, x_cm, foot_z_mm, knee_deg_tr = [], [], [], []
        survived = True

        for _ in range(12):
            sim.step_control([sim.base_hip]*4, [sim.base_knee]*4)

        start_x = sim.pos[0]
        for st in range(steps):
            walk_blend = min(1.0, walk_blend + 0.08)
            cmd_h, cmd_k, swings = [0.0]*4, [0.0]*4, [False]*4
            leg_phases = (phase + math.pi, phase, phase, phase + math.pi)
            for leg in range(4):
                dh, dk, sw = compute_gait_angles(leg, leg_phases[leg], walk_blend, walk_dir, params, sim.rpy)
                cmd_h[leg] = sim.base_hip + dh
                cmd_k[leg] = sim.base_knee + dk
                swings[leg] = sw

            ok = sim.step_control(cmd_h, cmd_k)
            phase = (phase + params["phaseSpeed"]) % (2.0 * math.pi)

            rolls.append(math.degrees(sim.rpy[0]))
            pitches.append(math.degrees(sim.rpy[1]))
            zs.append(sim.pos[2] * 1000.0)

            for leg in range(4):
                if swings[leg]:
                    fz_mm = sim.last_foot_min_z[leg] * 1000.0
                    swing_max_clear.append(fz_mm)
                    if fz_mm <= 0.1:
                        scuff_cm += abs(sim.last_foot_vx[leg]) * 0.024 * 100.0

            if record_trace and tr == 0:
                ts.append(st * 0.025)
                x_cm.append((sim.pos[0] - start_x) * 100.0)
                foot_z_mm.append(sim.last_foot_min_z[0] * 1000.0)
                knee_deg_tr.append(cmd_k[0] - sim.base_knee)

            if not ok:
                survived = False
                break

        dist_dir_m = (sim.pos[0] - start_x) * walk_dir
        vx_cm = (dist_dir_m / max(0.1, len(rolls) * 0.025)) * 100.0
        r_rms = float(np.sqrt(np.mean(np.square(rolls))))
        p_rms = float(np.sqrt(np.mean(np.square(pitches))))
        z_std = float(np.std(zs))
        peak_clear = float(np.percentile(swing_max_clear, 90)) if swing_max_clear else 0.0

        roll_list.append(r_rms)
        pitch_list.append(p_rms)
        z_list.append(z_std)
        vx_list.append(vx_cm)
        clearance_list.append(peak_clear)
        scuff_list.append(scuff_cm)

        if not survived:
            score = -80.0 + dist_dir_m * 20.0
        else:
            # Reward clean forward/backward speed >= 4 cm/s, high clearance >= 4mm, ZERO scuffing, low roll/pitch
            speed_reward = min(max(vx_cm, 0.0), 10.0) * 1.6 - (8.0 if vx_cm < 3.0 else 0.0)
            clear_reward = min(max(peak_clear, 0.0), 10.0) * 0.5
            scuff_pen = scuff_cm * 0.9
            wobble_pen = 2.0 * r_rms + 1.8 * p_rms + 1.0 * z_std
            score = speed_reward + clear_reward - scuff_pen - wobble_pen
        scores.append(score)

        if record_trace and tr == 0:
            trace = {
                "t": ts,
                "x_cm": x_cm,
                "roll_deg": rolls,
                "pitch_deg": pitches,
                "foot_z_mm": foot_z_mm,
                "knee_delta_deg": knee_deg_tr,
            }

    return {
        "score": float(np.mean(scores)),
        "speed_cm_s": float(np.mean(vx_list)),
        "roll_rms_deg": float(np.mean(roll_list)),
        "pitch_rms_deg": float(np.mean(pitch_list)),
        "z_bounce_mm": float(np.mean(z_list)),
        "clearance_mm": float(np.mean(clearance_list)),
        "scuff_cm": float(np.mean(scuff_list)),
        "trace": trace,
    }


def evaluate_bidirectional(params, n_trials=15, steps=150, record_trace=False, seed=777):
    fwd = evaluate_direction(params, walk_dir=+1, n_trials=n_trials, steps=steps, record_trace=record_trace, seed=seed)
    bwd = evaluate_direction(params, walk_dir=-1, n_trials=n_trials, steps=steps, record_trace=record_trace, seed=seed + 1)
    return {
        "score": 0.5 * (fwd["score"] + bwd["score"]),
        "fwd": fwd,
        "bwd": bwd,
    }


def optimize_bidirectional_cem():
    # Bounds for 9 anti-scuff bidirectional parameters:
    # [ampHipFront, ampHipRear, ampKnee, phaseSpeed, dutyFactor, stanceKneeComp, rearBiasDeg, liftExp, bwdKneeBoost, dirPitchTrim]
    bounds = np.array([
        [14.0, 24.0],   # ampHipFront
        [14.0, 24.0],   # ampHipRear
        [22.0, 34.0],   # ampKnee (HIGH lift to clear +3.2mm black border!)
        [0.14, 0.22],   # phaseSpeed
        [0.62, 0.74],   # dutyFactor
        [0.0,  5.0],    # stanceKneeComp
        [-1.0, 4.0],    # rearBiasDeg
        [0.40, 0.70],   # liftExp (sin^liftExp -> trapezoid fast lift)
        [1.00, 1.30],   # bwdKneeBoost (extra knee clearance on reverse 'B')
        [-3.0, 4.0],    # dirPitchTrim (trim pitch symmetry fwd vs bwd)
    ], dtype=np.float64)

    mean = np.array([18.5, 18.5, 27.5, 0.18, 0.68, 2.0, 1.5, 0.52, 1.15, 1.5], dtype=np.float64)
    std  = np.array([ 2.5,  2.5,  3.5, 0.025, 0.04, 1.5, 1.2, 0.08, 0.08, 1.5], dtype=np.float64)

    rng = np.random.default_rng(2026)
    pop_size = 16
    elite_k = 5
    generations = 8

    best_score = -1e9
    best_vec = mean.copy()
    t0 = time.time()

    print("=== HUAN LUYEN DANG DI CHONG LET CHAN & HO TRO DI LUI (KHUNG FORMEX VIEN DEN +3.2mm) ===")
    for gen in range(generations):
        candidates, cand_scores = [], []
        for _ in range(pop_size):
            vec = np.clip(mean + rng.normal(0, 1, size=len(mean)) * std, bounds[:, 0], bounds[:, 1])
            p = {
                "mode": "antiscuff",
                "ampHipFront": float(vec[0]),
                "ampHipRear": float(vec[1]),
                "ampKnee": float(vec[2]),
                "phaseSpeed": float(vec[3]),
                "dutyFactor": float(vec[4]),
                "stanceKneeComp": float(vec[5]),
                "rearBiasDeg": float(vec[6]),
                "liftExp": float(vec[7]),
                "bwdKneeBoost": float(vec[8]),
                "dirPitchTrim": float(vec[9]),
                "use_imu": False,
            }
            res = evaluate_bidirectional(p, n_trials=4, steps=110, seed=555)
            candidates.append(vec)
            cand_scores.append(res["score"])
            if res["score"] > best_score:
                best_score = res["score"]
                best_vec = vec.copy()

        order = np.argsort(cand_scores)[::-1]
        elites = np.array([candidates[i] for i in order[:elite_k]])
        mean = 0.7 * elites.mean(axis=0) + 0.3 * mean
        std = np.maximum(0.75 * elites.std(axis=0) + 0.25 * std,
                         np.array([0.4, 0.4, 0.6, 0.004, 0.008, 0.25, 0.25, 0.015, 0.02, 0.3]))
        print(f"The he {gen+1:2d}/{generations} | Best={best_score:6.2f} | Knee={best_vec[2]:.1f}° Duty={best_vec[4]:.2f} Exp={best_vec[7]:.2f} BwdBoost={best_vec[8]:.2f} ({time.time()-t0:.1f}s)")

    return {
        "mode": "antiscuff",
        "ampHipFront": round(float(best_vec[0]), 2),
        "ampHipRear": round(float(best_vec[1]), 2),
        "ampKnee": round(float(best_vec[2]), 2),
        "phaseSpeed": round(float(best_vec[3]), 3),
        "dutyFactor": round(float(best_vec[4]), 2),
        "stanceKneeComp": round(float(best_vec[5]), 2),
        "rearBiasDeg": round(float(best_vec[6]), 2),
        "liftExp": round(float(best_vec[7]), 2),
        "bwdKneeBoost": round(float(best_vec[8]), 2),
        "dirPitchTrim": round(float(best_vec[9]), 2),
        "use_imu": False,
    }


if __name__ == "__main__":
    prev_opt_params = {
        "mode": "prev_opt",
        "ampHipFront": 19.04,
        "ampHipRear": 11.15,
        "ampKnee": 15.70,
        "phaseSpeed": 0.218,
        "dutyFactor": 0.74,
        "stanceKneeComp": 1.87,
        "rearBiasDeg": 3.61,
        "use_imu": False,
    }
    baseline_params = {
        "mode": "baseline",
        "ampHipFront": 18.0,
        "ampHipRear": 23.08,
        "ampKnee": 23.08,
        "phaseSpeed": 0.18,
        "dutyFactor": 0.50,
        "stanceKneeComp": 0.0,
        "rearBiasDeg": 0.0,
        "use_imu": False,
    }

    base_bi = evaluate_bidirectional(baseline_params, n_trials=15, steps=150, record_trace=True, seed=777)
    prev_bi = evaluate_bidirectional(prev_opt_params, n_trials=15, steps=150, record_trace=True, seed=777)
    opt_params = optimize_bidirectional_cem()
    opt_bi  = evaluate_bidirectional(opt_params, n_trials=15, steps=150, record_trace=True, seed=777)

    imu_params = dict(opt_params)
    imu_params["use_imu"] = True
    imu_params["kp_roll"] = 0.80
    imu_params["kp_pitch"] = 0.70
    imu_bi  = evaluate_bidirectional(imu_params, n_trials=15, steps=150, record_trace=True, seed=777)

    print("\n=== SO SANH TREN KHUNG FORMEX CAT DAY GIU VIEN DEN (+3.2mm) ===")
    print(f"{'Che do':<28} | {'Tien F(cm/s)':>12} | {'Lui B(cm/s)':>11} | {'Nhac chan(mm)':>13} | {'Cha sat(cm)':>11} | {'Roll(deg)':>9} | {'Pitch(deg)':>10}")
    print("-" * 110)
    for label, ev in [
        ("1. Goc (Sin/Cos 50%)", base_bi),
        ("2. Ban cu (Knee 15.7°)", prev_bi),
        ("3. Chong let moi (No IMU)", opt_bi),
        ("4. Chong let + MPU6050", imu_bi),
    ]:
        avg_clr = 0.5 * (ev["fwd"]["clearance_mm"] + ev["bwd"]["clearance_mm"])
        avg_scf = 0.5 * (ev["fwd"]["scuff_cm"] + ev["bwd"]["scuff_cm"])
        avg_r   = 0.5 * (ev["fwd"]["roll_rms_deg"] + ev["bwd"]["roll_rms_deg"])
        avg_p   = 0.5 * (ev["fwd"]["pitch_rms_deg"] + ev["bwd"]["pitch_rms_deg"])
        print(f"{label:<28} | {ev['fwd']['speed_cm_s']:12.2f} | {ev['bwd']['speed_cm_s']:11.2f} | {avg_clr:13.2f} | {avg_scf:11.2f} | {avg_r:9.2f} | {avg_p:10.2f}")

    print("\n=== THONG SO TOI UU MOI (CHONG LET + DI LUI KHOE) ===")
    print(json.dumps(opt_params, indent=2))

    os.makedirs(os.path.dirname(SCRATCH_JSON), exist_ok=True)
    with open(SCRATCH_JSON, "w", encoding="utf-8") as f:
        json.dump({
            "baseline_params": baseline_params,
            "prev_opt_params": prev_opt_params,
            "optimized_params": opt_params,
            "imu_params": imu_params,
            "baseline_bi": base_bi,
            "prev_bi": prev_bi,
            "optimized_bi": opt_bi,
            "imu_bi": imu_bi,
        }, f, indent=2)
    print(f"Saved updated results to: {SCRATCH_JSON}")
