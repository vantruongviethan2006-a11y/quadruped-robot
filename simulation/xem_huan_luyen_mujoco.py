"""
Giao dien MuJoCo 4.0.1 3D truc tiep (OpenGL + GLFW + mujoco.dll) cho QUADRUPED ROBOT:
  [1] Che do BAN CU 40 Hz | [2] Che do HYBRID 50 Hz C2-Smooth (mac dinh)
      - 'F' (Tien)      : 4-nhip C2-Smooth Crawl (3 chan luon cham dat, rat muot)
      - 'B' (Lui)       : 2-nhip cheo C2-Smooth Trot (bam san, on dinh)
      - 'L'/'R' (Re)    : 2-nhip cheo Trot voi luc hong day du
  [F] Tien | [B] Lui | [L] Re Trai | [R] Re Phai | [S] Dung yen
  [C] Bat/Tat diem tiep xuc chan-san | [Space] Tam dung | [Backspace] Reset
"""

import ctypes
import math
import time
import numpy as np
import glfw

from train_sim2real_mujoco import (
    XML_PATH, MuJoCo4Sim, CUR_WALK, CUR_TURN, KP_YAW, KD_YAW, leg_cmd_walk, leg_cmd_turn,
)

HYBRID_FWD = {
    "ampHipFront": 20.78, "ampHipRear": 16.62, "ampKneeFront": 26.80, "ampKneeRear": 29.21, "ampKnee": 26.80,
    "phaseSpeed": 0.195, "dutyFactor": 0.735, "stanceKneeComp": -1.84,
    "hipCenterBias": 1.09, "rearBiasDeg": 0.67, "liftExp": 1.0,
    "bwdKneeBoost": 0.98, "dirPitchTrim": 0.17,
    "swingHipStart": 0.14, "swingHipEnd": 0.85,
    "maxHipSwing": 24.0, "maxKneeSwing": 35.0,
}

HYBRID_BWD = {
    "ampHipFront": 21.50, "ampHipRear": 21.02, "ampKneeFront": 31.13, "ampKneeRear": 28.28, "ampKnee": 31.13,
    "phaseSpeed": 0.173, "dutyFactor": 0.631, "stanceKneeComp": -0.93,
    "hipCenterBias": 0.08, "rearBiasDeg": 0.15, "liftExp": 1.0,
    "bwdKneeBoost": 0.99, "dirPitchTrim": 1.69,
    "swingHipStart": 0.14, "swingHipEnd": 0.85,
    "maxHipSwing": 24.0, "maxKneeSwing": 35.0,
}

HYBRID_TURN = {
    "turnInnerScale": 0.932, "turnOuterScale": 1.025, "turnRearRatio": 1.031,
    "turnInnerKnee": 26.27, "turnOuterKnee": 25.00, "turnKneeAmp": 25.00,
    "turnDutyFactor": 0.646, "turnPhaseSpeed": 0.180,
    "turnStanceComp": 0.18, "turnLiftExp": 1.0, "turnHipBias": 3.13,
    "swingHipStart": 0.14, "swingHipEnd": 0.85,
    "maxHipSwing": 25.0, "maxKneeSwing": 35.0,
}

mjCAT_ALL = 7
mjMOUSE_ROTATE_H = 2
mjMOUSE_MOVE_H = 4
mjMOUSE_ZOOM = 5
mjVIS_CONTACTPOINT = 14
mjGRID_TOPLEFT = 0
mjGRID_BOTTOMLEFT = 2
mjFONT_SHADOW = 1
mjFONTSCALE_150 = 150


class mjrRect(ctypes.Structure):
    _fields_ = [("left", ctypes.c_int), ("bottom", ctypes.c_int),
                ("width", ctypes.c_int), ("height", ctypes.c_int)]


class mjvCamera(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_int), ("fixedcamid", ctypes.c_int), ("trackbodyid", ctypes.c_int),
        ("lookat", ctypes.c_double * 3), ("distance", ctypes.c_double),
        ("azimuth", ctypes.c_double), ("elevation", ctypes.c_double), ("orthographic", ctypes.c_int),
    ]


class mjvOption(ctypes.Structure):
    _fields_ = [
        ("label", ctypes.c_int), ("frame", ctypes.c_int),
        ("geomgroup", ctypes.c_ubyte * 6), ("sitegroup", ctypes.c_ubyte * 6),
        ("jointgroup", ctypes.c_ubyte * 6), ("tendongroup", ctypes.c_ubyte * 6),
        ("actuatorgroup", ctypes.c_ubyte * 6), ("flexgroup", ctypes.c_ubyte * 6),
        ("skingroup", ctypes.c_ubyte * 6), ("flags", ctypes.c_ubyte * 31),
        ("bvh_depth", ctypes.c_int), ("flex_layer", ctypes.c_int),
    ]


def bind_vis(mj):
    mj.mjv_defaultCamera.argtypes = [ctypes.POINTER(mjvCamera)]
    mj.mjv_defaultOption.argtypes = [ctypes.POINTER(mjvOption)]
    mj.mjv_defaultScene.argtypes = [ctypes.c_void_p]
    mj.mjv_makeScene.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_int]
    mj.mjv_freeScene.argtypes = [ctypes.c_void_p]
    mj.mjv_updateScene.argtypes = [
        ctypes.c_void_p, ctypes.c_void_p, ctypes.POINTER(mjvOption),
        ctypes.c_void_p, ctypes.POINTER(mjvCamera), ctypes.c_int, ctypes.c_void_p,
    ]
    mj.mjv_moveCamera.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_double, ctypes.c_double, ctypes.POINTER(mjvCamera)]
    mj.mjr_defaultContext.argtypes = [ctypes.c_void_p]
    mj.mjr_makeContext.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_int]
    mj.mjr_freeContext.argtypes = [ctypes.c_void_p]
    mj.mjr_render.argtypes = [mjrRect, ctypes.c_void_p, ctypes.c_void_p]
    mj.mjr_overlay.argtypes = [ctypes.c_int, ctypes.c_int, mjrRect, ctypes.c_char_p, ctypes.c_char_p, ctypes.c_void_p]


class LiveViewer:
    def __init__(self):
        self.sim = MuJoCo4Sim(XML_PATH)
        bind_vis(self.sim.mj)
        self.torso_id = self.sim.mj.mj_name2id(self.sim.m, 1, b"torso")
        if not glfw.init():
            raise RuntimeError("Khong khoi tao duoc GLFW!")
        glfw.window_hint(glfw.SAMPLES, 4)
        self.win = glfw.create_window(1280, 760, "MuJoCo 4.0.1 LIVE - QUADRUPED ROBOT (HYBRID 50 Hz)", None, None)
        glfw.make_context_current(self.win)
        glfw.swap_interval(1)

        self.cam = mjvCamera()
        self.opt = mjvOption()
        self.scn = ctypes.create_string_buffer(262144)
        self.con = ctypes.create_string_buffer(262144)
        mj = self.sim.mj
        mj.mjv_defaultCamera(ctypes.byref(self.cam))
        mj.mjv_defaultOption(ctypes.byref(self.opt))
        mj.mjv_defaultScene(self.scn)
        mj.mjr_defaultContext(self.con)
        self.cam.type = 1
        self.cam.trackbodyid = self.torso_id
        self.cam.distance = 0.56
        self.cam.azimuth = 135.0
        self.cam.elevation = -22.0
        self.opt.flags[mjVIS_CONTACTPOINT] = 1
        mj.mjv_makeScene(self.sim.m, self.scn, 2000)
        mj.mjr_makeContext(self.sim.m, self.con, mjFONTSCALE_150)

        self.btn_l = self.btn_r = self.btn_m = False
        self.last_x = self.last_y = 0.0
        glfw.set_key_callback(self.win, self.on_key)
        glfw.set_mouse_button_callback(self.win, self.on_mouse)
        glfw.set_cursor_pos_callback(self.win, self.on_cursor)
        glfw.set_scroll_callback(self.win, self.on_scroll)

        self.paused = False
        self.use_new = True
        self.mode = "F"
        self.last_motion = "F"
        self.reset()

    def reset(self):
        self.sim.reset_stand()
        self.x0, self.y0, _, _, _, self.yaw0 = self.sim.get_pose_rpy()
        self.prev_yaw = self.yaw0
        self.cum_yaw = 0.0
        self.yaw_err = 0.0
        self.t = 0.0
        self.phase = 0.0
        self.blend = 0.0
        self.last_motion = "F"
        self.cur_ctrl = np.array([math.radians(-18.0), math.radians(36.0)] * 4, dtype=np.float64)
        self.tgt_ctrl = self.cur_ctrl.copy()

    def on_key(self, w, key, sc, act, mods):
        if act != glfw.PRESS:
            return
        if key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(w, True)
        elif key == glfw.KEY_SPACE:
            self.paused = not self.paused
        elif key == glfw.KEY_BACKSPACE:
            self.reset()
        elif key == glfw.KEY_1:
            self.use_new = False; self.reset()
        elif key == glfw.KEY_2:
            self.use_new = True; self.reset()
        elif key == glfw.KEY_C:
            self.opt.flags[mjVIS_CONTACTPOINT] = 1 - self.opt.flags[mjVIS_CONTACTPOINT]
        elif key in (glfw.KEY_F, glfw.KEY_B, glfw.KEY_L, glfw.KEY_R, glfw.KEY_S):
            nm = {glfw.KEY_F: "F", glfw.KEY_B: "B", glfw.KEY_L: "L", glfw.KEY_R: "R", glfw.KEY_S: "1"}[key]
            if nm in ("F", "B", "L", "R"):
                if (self.last_motion == "F") != (nm == "F") and self.blend > 0.25:
                    self.blend = 0.25
                self.last_motion = nm
            self.mode = nm
            self.x0, self.y0, _, _, _, self.yaw0 = self.sim.get_pose_rpy()
            self.prev_yaw = self.yaw0
            self.cum_yaw = 0.0
            self.yaw_err = 0.0
            self.t = 0.0

    def on_mouse(self, w, b, a, m):
        self.btn_l = glfw.get_mouse_button(w, glfw.MOUSE_BUTTON_LEFT) == glfw.PRESS
        self.btn_r = glfw.get_mouse_button(w, glfw.MOUSE_BUTTON_RIGHT) == glfw.PRESS
        self.btn_m = glfw.get_mouse_button(w, glfw.MOUSE_BUTTON_MIDDLE) == glfw.PRESS
        self.last_x, self.last_y = glfw.get_cursor_pos(w)

    def on_cursor(self, w, x, y):
        if not (self.btn_l or self.btn_r or self.btn_m):
            return
        dx, dy = x - self.last_x, y - self.last_y
        self.last_x, self.last_y = x, y
        _, h = glfw.get_window_size(w)
        if h > 0:
            act = mjMOUSE_MOVE_H if self.btn_r else (mjMOUSE_ROTATE_H if self.btn_l else mjMOUSE_ZOOM)
            self.sim.mj.mjv_moveCamera(self.sim.m, act, dx / h, dy / h, ctypes.byref(self.cam))

    def on_scroll(self, w, xo, yo):
        self.sim.mj.mjv_moveCamera(self.sim.m, mjMOUSE_ZOOM, 0.0, -0.05 * yo, ctypes.byref(self.cam))

    def tick(self):
        if self.paused:
            return
        dt = 0.020 if self.use_new else 0.025
        c2 = self.use_new
        active = self.mode in ("F", "B", "L", "R")
        if active:
            self.blend = min(1.0, self.blend + (0.064 if self.use_new else 0.08))
        elif self.blend > 0.0:
            self.blend = max(0.0, self.blend - 0.08)
        else:
            for i in range(4):
                self.tgt_ctrl[2 * i] = math.radians(-18.0)
                self.tgt_ctrl[2 * i + 1] = math.radians(36.0)
            self.cur_ctrl = self.sim.step_slew(self.tgt_ctrl, self.cur_ctrl, substeps=10 if self.use_new else 12)
            self.t += dt
            return

        eff = self.mode if active else self.last_motion
        tp = HYBRID_TURN if self.use_new else CUR_TURN

        if eff in ("L", "R"):
            wp = HYBRID_BWD if self.use_new else CUR_WALK
            tl = (eff == "L")
            ld, rd = (-1, 1) if tl else (1, -1)
            ls = tp["turnInnerScale"] if tl else tp["turnOuterScale"]
            rs = tp["turnOuterScale"] if tl else tp["turnInnerScale"]
            lk = tp["turnInnerKnee"] if tl else tp["turnOuterKnee"]
            rk = tp["turnOuterKnee"] if tl else tp["turnInnerKnee"]
            rr = tp["turnRearRatio"]
            legs = [
                (0, self.phase + math.pi, wp["ampHipRear"] * rr * rs, rk, rd),
                (1, self.phase,           wp["ampHipFront"] * rs,     rk, rd),
                (2, self.phase,           wp["ampHipRear"] * rr * ls, lk, ld),
                (3, self.phase + math.pi, wp["ampHipFront"] * ls,     lk, ld),
            ]
            for idx, ph, ha, ka, wd in legs:
                hd, kd = leg_cmd_turn(ph, ha, ka, wd, tp, self.blend, 0.0, c2)
                self.tgt_ctrl[2 * idx] = math.radians(hd)
                self.tgt_ctrl[2 * idx + 1] = math.radians(kd)
            if active:
                self.phase = (self.phase + tp["turnPhaseSpeed"]) % (2 * math.pi)
        elif eff == "F":
            wp = HYBRID_FWD if self.use_new else CUR_WALK
            left_s = right_s = 1.0
            if active and self.use_new:
                _, _, _, _, _, cur_y = self.sim.get_pose_rpy()
                yrate = ((cur_y - self.prev_yaw + 180.0) % 360.0 - 180.0) / dt
                self.yaw_err = max(-25.0, min(25.0, self.yaw_err + yrate * dt))
                uy = max(-0.22, min(0.22, KP_YAW * self.yaw_err + KD_YAW * yrate))
                left_s = max(0.78, min(1.22, 1.0 + uy))
                right_s = max(0.78, min(1.22, 1.0 - uy))
            kf = wp.get("ampKneeFront", wp["ampKnee"])
            kr = wp.get("ampKneeRear", wp["ampKnee"])
            ph_fr = (self.phase + 0.5 * math.pi) if self.use_new else self.phase
            ph_fl = (self.phase + 1.5 * math.pi) if self.use_new else (self.phase + math.pi)
            legs = [
                (0, self.phase + math.pi, wp["ampHipRear"]  * right_s, kr, False),
                (1, ph_fr,                wp["ampHipFront"] * right_s, kf, True),
                (2, self.phase,           wp["ampHipRear"]  * left_s,  kr, False),
                (3, ph_fl,                wp["ampHipFront"] * left_s,  kf, True),
            ]
            for idx, ph, ha, ka, is_f in legs:
                hd, kd, _, _ = leg_cmd_walk(ph, ha, ka, 1, wp, self.blend, is_f, 0.0, c2)
                self.tgt_ctrl[2 * idx] = math.radians(hd)
                self.tgt_ctrl[2 * idx + 1] = math.radians(kd)
            if active:
                self.phase = (self.phase + wp["phaseSpeed"]) % (2 * math.pi)
        else:
            wp = HYBRID_BWD if self.use_new else CUR_WALK
            left_s = right_s = 1.0
            if active and self.use_new:
                _, _, _, _, _, cur_y = self.sim.get_pose_rpy()
                yrate = ((cur_y - self.prev_yaw + 180.0) % 360.0 - 180.0) / dt
                self.yaw_err = max(-25.0, min(25.0, self.yaw_err + yrate * dt))
                uy = max(-0.22, min(0.22, KP_YAW * self.yaw_err + KD_YAW * yrate))
                left_s = max(0.78, min(1.22, 1.0 - uy))
                right_s = max(0.78, min(1.22, 1.0 + uy))
            kf = wp.get("ampKneeFront", wp["ampKnee"])
            kr = wp.get("ampKneeRear", wp["ampKnee"])
            legs = [
                (0, self.phase + math.pi, wp["ampHipRear"]  * right_s, kr, False),
                (1, self.phase,           wp["ampHipFront"] * right_s, kf, True),
                (2, self.phase,           wp["ampHipRear"]  * left_s,  kr, False),
                (3, self.phase + math.pi, wp["ampHipFront"] * left_s,  kf, True),
            ]
            for idx, ph, ha, ka, is_f in legs:
                hd, kd, _, _ = leg_cmd_walk(ph, ha, ka, -1, wp, self.blend, is_f, 0.0, c2)
                self.tgt_ctrl[2 * idx] = math.radians(hd)
                self.tgt_ctrl[2 * idx + 1] = math.radians(kd)
            if active:
                self.phase = (self.phase + wp["phaseSpeed"]) % (2 * math.pi)

        self.cur_ctrl = self.sim.step_slew(self.tgt_ctrl, self.cur_ctrl, substeps=10 if self.use_new else 12)
        self.t += dt
        _, _, _, _, _, yaw = self.sim.get_pose_rpy()
        self.cum_yaw += (yaw - self.prev_yaw + 180.0) % 360.0 - 180.0
        self.prev_yaw = yaw

    def run(self):
        mj = self.sim.mj
        last_w = time.perf_counter()
        while not glfw.window_should_close(self.win):
            dt = 0.020 if self.use_new else 0.025
            now = time.perf_counter()
            if now - last_w >= dt:
                self.tick()
                last_w = now
            w, h = glfw.get_framebuffer_size(self.win)
            vp = mjrRect(0, 0, w, h)
            mj.mjv_updateScene(self.sim.m, self.sim.d, ctypes.byref(self.opt), None, ctypes.byref(self.cam), mjCAT_ALL, self.scn)
            mj.mjr_render(vp, self.scn, self.con)

            rx, ry, rz, r, p, _ = self.sim.get_pose_rpy()
            spd = math.hypot((rx - self.x0) * 100, (ry - self.y0) * 100) / max(0.1, self.t)
            ydps = abs(self.cum_yaw) / max(0.1, self.t)
            cl = self.sim.get_foot_clears_mm()
            sub = "4-NHIP CRAWL" if (self.mode == "F" or (self.mode == "1" and self.last_motion == "F")) else "2-NHIP TROT"
            tag = f"HYBRID 50Hz ({sub})" if self.use_new else "BAN CU 40Hz"
            left = "QUADRUPED ROBOT - MUJOCO 4.0.1\nChe do\nToc do di / Xoay\nNhac 4 chan [RR,FR,RL,FL]\nRoll / Pitch / Cao Z"
            right = f"{tag}\nMODE '{self.mode}'\n{spd:.1f} cm/s  |  {self.cum_yaw:+.1f} deg ({ydps:.1f} deg/s)\n{cl[0]:.1f} / {cl[1]:.1f} / {cl[2]:.1f} / {cl[3]:.1f} mm\n{r:+.1f} / {p:+.1f} deg  |  {rz*100:.1f} cm"
            hlp = "[1] CU 40Hz | [2] HYBRID 50Hz | [F] Tien(4N) [B] Lui(Trot) [L/R] Re(Trot) [S] Dung | [C] Contact | [Backspace] Reset"
            mj.mjr_overlay(mjFONT_SHADOW, mjGRID_TOPLEFT, vp, left.encode(), right.encode(), self.con)
            mj.mjr_overlay(mjFONT_SHADOW, mjGRID_BOTTOMLEFT, vp, hlp.encode(), b"", self.con)
            glfw.swap_buffers(self.win)
            glfw.poll_events()

        mj.mjv_freeScene(self.scn)
        mj.mjr_freeContext(self.con)
        self.sim.close()
        glfw.terminate()


if __name__ == "__main__":
    LiveViewer().run()
