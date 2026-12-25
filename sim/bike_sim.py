#!/usr/bin/env python3
"""
Closed-loop nonlinear no-flywheel bicycle physics + SIL simulator for
21st Smart Car Competition (TC264 Outdoor Autonomous Bicycle).

Supports two interchangeable backends:
  --backend c   : Loads REAL compiled TC264 C firmware modules via ctypes (.so/.dll)
  --backend py  : 1:1 pure-Python mirror of Control.c, Map_Nav.c, Stanley.c,
                  Subject_Tasks.c, and cpu0_main.c ISRs (for local runs without gcc)
"""

import argparse
import ctypes
import math
import os
import sys
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches

# ==============================================================================
# Shared Constants (matching firmware headers)
# ==============================================================================
G = 9.80665
PI = 3.14159265
HALF_PI = 1.57079633
RAD2DEG = 57.2957795
DEG2RAD = 0.01745329

MAP_COUNTS_PER_CM = 285.0
MAP_SPEED_TO_MPS = 1.0 / MAP_COUNTS_PER_CM
MAP_MPS_TO_SPEED_REF = -MAP_COUNTS_PER_CM
MAP_WHEELBASE_L = 0.205
MAP_DT_FAST = 0.001
SERVO_ANGLE_MID = 92.5
SERVO_ANGLE_MIN = 37.5
SERVO_ANGLE_MAX = 147.5

FAILSAFE_LEAN_S12_DEG = 38.0
FAILSAFE_LEAN_S3_DEG = 42.0
FAILSAFE_LEAN_S12_TICKS = 50
FAILSAFE_LEAN_S3_TICKS = 80
FAILSAFE_YAW_ERR_DEG = 90.0
FAILSAFE_YAW_DEBOUNCE_TICKS = 30

PHASE_IDLE = 0
PHASE_OUT = 1
PHASE_TURN = 2
PHASE_BACK = 3
PHASE_BRAKING = 4
PHASE_DONE = 5
PHASE_FAULT = 6

# Subject geometry constants (matching Subject_Tasks.h)
S1_OUT_DIST_M = 15.0
S1_TURN_RADIUS_M = 0.90
S1_TURN_DIR = 1
S1_V_CRUISE_MPS = 2.00
S1_V_SPRINT_MPS = 2.60
S1_V_TURN_MPS = 1.25
S1_MAX_ACCEL_MPS2 = 2.20
S1_DECEL_LEAD_M = 3.50
S1_RETURN_FINISH_X_M = 0.50
S1_MAX_TOTAL_DIST_M = 40.0
S1_TURN_TIMEOUT_TICKS = 600
S1_LEAN_LIMIT_DEG = 16.0

S2_CONE_DIST_M = 2.00
S2_LOOP_R_M = 0.78
S2_LAUNCH_MODE = 1
S2_TARGET_SPEED_MPS = 1.15
S2_MAX_ACCEL_MPS2 = 1.20
S2_STANLEY_K = 0.45
S2_STANLEY_KS = 0.55
S2_STANLEY_KV = 0.50
S2_CORR_LIMIT_DEG = 22.0
S2_LEAN_FF_LIMIT_DEG = 14.0
S2_LEAN_FF_LPF_ALPHA = 0.88
S2_LEAN_LIMIT_DEG = 14.0
S2_SEARCH_WINDOW = 12

S3_COURSE_LEN_M = 25.0
S3_RAMP_START_M = 4.0
S3_RAMP_END_M = 11.0
S3_GRASS_START_M = 13.0
S3_GRASS_END_M = 21.0
S3_TURN_RADIUS_M = 1.00
S3_TURN_DIR = -1
S3_CONES_X = [18.0, 14.5, 11.0]
S3_CONE_SLALOM_AMP_M = 0.60
S3_V_FLAT_MPS = 1.50
S3_V_RAMP_UP_MPS = 1.80
S3_V_RAMP_DOWN_MPS = 1.25
S3_V_GRASS_MPS = 1.45
S3_V_TURN_MPS = 1.20
S3_V_SLALOM_MPS = 1.30
S3_MAX_ACCEL_MPS2 = 1.60
S3_LEAN_LIMIT_DEG = 15.0
S3_RAMP_UP_ENTER_DEG = 7.0
S3_RAMP_DOWN_ENTER_DEG = -6.0
S3_RAMP_EXIT_ABS_DEG = 4.0
S3_RAMP_ENTER_TICKS = 5
S3_RAMP_EXIT_TICKS = 10
S3_BUMP_ACC_TOL_G = 0.25
S3_MAX_TOTAL_DIST_M = 65.0

STANLEY_CT_SIGN = -1.0
LEAN_FF_SIGN = 1.0
STEER_FF_GAIN = 1.0
STEER_FF_LIMIT_DEG = 25.0
BALANCE_GAIN_MARGIN = 2.7
LAUNCH_MIN_SPEED_MPS = 0.60


def normalize_angle(a: float) -> float:
    while a >= 180.0:
        a -= 360.0
    while a < -180.0:
        a += 360.0
    return a


def clamp(x: float, lim: float) -> float:
    if x > lim:
        return lim
    if x < -lim:
        return -lim
    return x


def clamp_lohi(x: float, lo: float, hi: float) -> float:
    if x < lo:
        return lo
    if x > hi:
        return hi
    return x


# ==============================================================================
# C SIL Backend (calls REAL compiled TC264 C modules via ctypes)
# ==============================================================================
class CControllerBackend:
    def __init__(self, lib_path: str):
        self.lib = ctypes.CDLL(os.path.abspath(lib_path))
        self.lib.sil_init.argtypes = [ctypes.c_int]
        self.lib.sil_init.restype = None

        self.lib.sil_step_1ms.argtypes = [
            ctypes.c_float, ctypes.c_float, ctypes.c_float,
            ctypes.c_float, ctypes.c_float, ctypes.c_float,
            ctypes.c_int16,
            ctypes.POINTER(ctypes.c_float),
            ctypes.POINTER(ctypes.c_int16),
        ]
        self.lib.sil_step_1ms.restype = None

        self.lib.sil_get_telemetry.argtypes = [ctypes.POINTER(ctypes.c_float)]
        self.lib.sil_get_telemetry.restype = None

        self.lib.sil_get_gps_status.argtypes = [ctypes.POINTER(ctypes.c_float)]
        self.lib.sil_get_gps_status.restype = None

        self.lib.sil_inject_gps.argtypes = [
            ctypes.c_int32, ctypes.c_int32,
            ctypes.c_float, ctypes.c_float,
            ctypes.c_uint8, ctypes.c_uint8,
        ]
        self.lib.sil_inject_gps.restype = None

        self.lib.sil_get_lingdian.argtypes = []
        self.lib.sil_get_lingdian.restype = ctypes.c_float

        self._tel_buf = (ctypes.c_float * 14)()
        self._gps_buf = (ctypes.c_float * 6)()
        self._servo = ctypes.c_float(SERVO_ANGLE_MID)
        self._pwm = ctypes.c_int16(0)

    def init(self, subject_mode: int):
        self.lib.sil_init(subject_mode)

    def get_lingdian(self) -> float:
        return float(self.lib.sil_get_lingdian())

    def inject_gps(self, lat_csec: int, lon_csec: int, spd_kmh: float, dir_deg: float, sat: int = 10, state: int = 1):
        self.lib.sil_inject_gps(lat_csec, lon_csec, spd_kmh, dir_deg, sat, state)

    def step_1ms(self, pitch_deg, pitch_rate_dps, yaw_deg, yaw_rate_dps, balance_roll_deg, acc_norm_g, raw_motor_spd):
        self.lib.sil_step_1ms(
            float(pitch_deg), float(pitch_rate_dps), float(yaw_deg),
            float(yaw_rate_dps), float(balance_roll_deg), float(acc_norm_g),
            int(raw_motor_spd),
            ctypes.byref(self._servo), ctypes.byref(self._pwm),
        )
        return float(self._servo.value), int(self._pwm.value)

    def get_telemetry(self):
        self.lib.sil_get_telemetry(self._tel_buf)
        return [float(self._tel_buf[i]) for i in range(14)]

    def get_gps_status(self):
        self.lib.sil_get_gps_status(self._gps_buf)
        return [float(self._gps_buf[i]) for i in range(6)]


# ==============================================================================
# Pure-Python 1:1 Firmware Mirror Backend (for local Windows runs / cross-check)
# ==============================================================================
@dataclass
class PIDState:
    kp: float = 0.0
    ki: float = 0.0
    kd: float = 0.0
    target: float = 0.0
    measure: float = 0.0
    last_measure: float = 0.0
    meas_filtered: float = 0.0
    error: float = 0.0
    last_error: float = 0.0
    integral: float = 0.0
    output: float = 0.0
    integral_limit: float = 0.0
    output_limit: float = 0.0
    d_filtered: float = 0.0
    inited: bool = False

    def clear(self):
        self.integral = 0.0
        self.output = 0.0
        self.d_filtered = 0.0
        self.meas_filtered = 0.0
        self.last_measure = 0.0
        self.last_error = 0.0
        self.error = 0.0
        self.inited = False


class PyControllerBackend:
    def __init__(self, s2_target_speed_override: Optional[float] = None):
        self.s2_speed_override = s2_target_speed_override
        self.init(1)

    def init(self, subject_mode: int):
        self.mode = subject_mode
        self.now_ms = 0
        self.cnt_5ms = 0
        self.cnt_10ms = 0
        self.fall_cnt = 0
        self.yaw_fault_ticks = 0

        self.gyro_pid = PIDState(0.08, 0.0, 0.6, integral_limit=0.0, output_limit=30.0)
        self.angle_pid = PIDState(10.5, 0.0, 12.5, integral_limit=300.0, output_limit=3000.0)
        self.steer_pid = PIDState(0.45, 0.0, 0.0, integral_limit=0.0, output_limit=12.0)
        self.speed_pid = PIDState(5.5, 1.4, 5.0, integral_limit=8000.0, output_limit=6500.0)
        self.steer_init = False
        self.yaw_target_step = 0.0

        self.s2_v = self.s2_speed_override if self.s2_speed_override is not None else S2_TARGET_SPEED_MPS

        if subject_mode == 1:
            self.lingdian = 5.0
            self.steer_step = 2.5
            self.gyro_pid.kp, self.gyro_pid.kd, self.gyro_pid.output_limit = 0.08, 0.60, 30.0
            self.angle_pid.kp, self.angle_pid.kd, self.angle_pid.output_limit = 10.5, 12.5, 3000.0
            self.steer_pid.kp, self.steer_pid.output_limit = 0.60, S1_LEAN_LIMIT_DEG
            self.speed_pid.kp, self.speed_pid.ki, self.speed_pid.kd, self.speed_pid.output_limit = 5.5, 1.4, 5.0, 6500.0
        elif subject_mode == 2:
            self.lingdian = 4.5
            self.steer_step = 2.0
            self.gyro_pid.kp, self.gyro_pid.kd, self.gyro_pid.output_limit = 0.12, 0.60, 35.0
            self.angle_pid.kp, self.angle_pid.kd, self.angle_pid.output_limit = 12.0, 14.0, 2000.0
            self.steer_pid.kp, self.steer_pid.output_limit = 0.58, S2_LEAN_LIMIT_DEG
            self.speed_pid.kp, self.speed_pid.ki, self.speed_pid.kd, self.speed_pid.output_limit = 4.5, 1.2, 4.0, 5000.0
            self.s2_path = self._gen_s2()
        else:
            self.lingdian = 3.55
            self.steer_step = 2.2
            self.gyro_pid.kp, self.gyro_pid.kd, self.gyro_pid.output_limit = 0.12, 0.65, 35.0
            self.angle_pid.kp, self.angle_pid.kd, self.angle_pid.output_limit = 14.5, 12.0, 1500.0
            self.steer_pid.kp, self.steer_pid.output_limit = 0.55, S3_LEAN_LIMIT_DEG
            self.speed_pid.kp, self.speed_pid.ki, self.speed_pid.kd = 6.5, 1.85, 5.5
            self.speed_pid.integral_limit, self.speed_pid.output_limit = 8500.0, 6000.0
            self.s3_path = self._gen_s3()

        self.px = self.py = self.pyaw = self.pyaw_tot = self.pdist = self.pspd = 0.0
        self.px_f = MAP_WHEELBASE_L
        self.py_f = 0.0
        self.prev_yaw_rel = 0.0
        self.yaw0 = 0.0
        self.reset_pending = True
        self.spd_mps_fast = 0.0

        self.g_yaw_ref = 0.0
        self.steer_lean = 0.0
        self.g_lean_ff = 0.0
        self.g_steer_ff = 0.0
        self.g_cross_err = 0.0
        self.target_rate = 0.0
        self.angle_value = SERVO_ANGLE_MID
        self.speed_ref = 0
        self.s_speed_ref_mps = 0.0
        self.s_speed_inited = False
        self.pwm_speed = 0
        self.g_speed_meas = 0.0
        self.g_dist_meas = 0
        self.distance_cm = 0.0

        self.phase = PHASE_OUT
        self.phase_ticks = 0
        self.elapsed_ms = 0
        self.brake_start_ms = 0
        self.fault_flag = 0
        self.bal_en = 1
        self.mot_en = 1

        self.s_turn_cx = self.s_turn_cy = self.s_turn_ret_y = self.s_turn_yaw0 = 0.0
        self.s2_idx = 0
        self.s3_idx = 0
        self.ramp_state = 0
        self.ramp_cnt = 0
        self.st_lean_ff_filt = 0.0
        self.st_steer_ff_filt = 0.0
        self.st_ct_filt = 0.0
        self.st_filt_init = False

    def get_lingdian(self) -> float:
        return self.lingdian

    def inject_gps(self, *args, **kwargs):
        pass

    def _gen_s2(self):
        d = S2_CONE_DIST_M * 0.5
        r = min(S2_LOOP_R_M, d * 0.92)
        alpha = math.asin(r / d)
        sa, ca = math.sin(alpha), math.cos(alpha)
        sx, sy = -2.0 * d, 0.0
        t1 = (-d - r * sa, -r * ca)
        t2 = (-d + r * sa, -r * ca)
        t3 = ( d - r * sa,  r * ca)
        t4 = ( d - r * sa, -r * ca)
        t5 = (-d + r * sa,  r * ca)
        t6 = (-d - r * sa,  r * ca)
        rc, rs = (ca, sa) if S2_LAUNCH_MODE else (1.0, 0.0)
        rot_deg = math.atan2(rs, rc) * RAD2DEG
        pts = []
        def push(fx, fy, fhdg, k):
            dx, dy = fx - sx, fy - sy
            pts.append((dx * rc - dy * rs, dx * rs + dy * rc,
                        normalize_angle(fhdg * RAD2DEG + rot_deg), k, self.s2_v))
        def line(p0, p1, segs, skip):
            h = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
            for i in range(1 if skip else 0, segs + 1):
                t = i / segs
                push(p0[0] + t * (p1[0] - p0[0]), p0[1] + t * (p1[1] - p0[1]), h, 0.0)
        def arc(cx, th0, th1, ccw, segs, skip):
            dr = 1.0 if ccw >= 0 else -1.0
            for i in range(1 if skip else 0, segs + 1):
                t = i / segs
                th = th0 + t * (th1 - th0)
                push(cx + r * math.cos(th), r * math.sin(th), th + dr * HALF_PI, dr / r)
        line((sx, sy), t1, 7, False)
        arc(-d, -HALF_PI - alpha, -HALF_PI + alpha, 1, 18, True)
        line(t2, t3, 14, True)
        arc(d, HALF_PI + alpha, -HALF_PI - alpha, -1, 48, True)
        line(t4, t5, 14, True)
        arc(-d, HALF_PI - alpha, HALF_PI + alpha, 1, 18, True)
        line(t6, (sx, sy), 7, True)
        return pts

    def _gen_s3(self):
        lane_y = S3_TURN_DIR * 2.0 * S3_TURN_RADIUS_M
        sigma = 1.15
        pts = []
        for i in range(101):
            x = S3_COURSE_LEN_M * (1.0 - i / 100.0)
            y = lane_y
            dy_dx = d2y_dx2 = 0.0
            for c, cx in enumerate(S3_CONES_X):
                amp = (1.0 if c % 2 == 0 else -1.0) * S3_CONE_SLALOM_AMP_M
                u = (x - cx) / sigma
                g = math.exp(-0.5 * u * u)
                y += amp * g
                dy_dx += amp * g * (-u / sigma)
                d2y_dx2 += amp * g * ((u * u - 1.0) / (sigma * sigma))
            xp, yp = -1.0, -dy_dx
            v2 = xp * xp + yp * yp
            k = (xp * d2y_dx2) / max(1e-4, v2 * math.sqrt(v2))
            pts.append((x, y, normalize_angle(math.atan2(yp, xp) * RAD2DEG), k, S3_V_SLALOM_MPS))
        return pts

    def _gyro_ctrl(self, roll_rate, target_rate):
        p = self.gyro_pid
        if not p.inited:
            p.meas_filtered = roll_rate
            p.last_measure = roll_rate
            p.d_filtered = 0.0
            p.inited = True
        else:
            p.meas_filtered = 0.70 * p.meas_filtered + 0.30 * roll_rate
        p.target = target_rate
        p.measure = p.meas_filtered
        p.error = p.target - p.measure
        deriv = -(p.measure - p.last_measure)
        p.d_filtered = 0.75 * p.d_filtered + 0.25 * deriv
        p.output = clamp(p.kp * p.error + p.kd * p.d_filtered, p.output_limit)
        p.last_measure = p.measure
        p.last_error = p.error
        return -p.output

    def _angle_ctrl(self, roll_deg, target_lean):
        p = self.angle_pid
        corr = roll_deg - self.lingdian
        if not p.inited:
            p.last_measure = corr
            p.last_error = target_lean - corr
            p.d_filtered = 0.0
            p.inited = True
        p.target = target_lean
        p.measure = corr
        p.error = p.target - p.measure
        deriv = -(p.measure - p.last_measure)
        p.d_filtered = 0.30 * p.d_filtered + 0.70 * deriv
        p_t = p.kp * p.error
        d_t = p.kd * p.d_filtered
        i_t = p.ki * p.integral
        unsat = p_t + i_t + d_t
        if p.ki > 0 and p.integral_limit > 0:
            ea = abs(p.error)
            sat_hi = unsat >= p.output_limit and p.error > 0
            sat_lo = unsat <= -p.output_limit and p.error < 0
            if 0.15 <= ea <= 25.0 and not sat_hi and not sat_lo:
                p.integral = clamp(p.integral + p.error, p.integral_limit)
            i_t = p.ki * p.integral
        p.output = clamp(p_t + i_t + d_t, p.output_limit)
        p.last_measure = p.measure
        p.last_error = p.error
        return p.output

    def _steer_ctrl(self, yaw_ref, yaw, step):
        p = self.steer_pid
        if not self.steer_init:
            self.yaw_target_step = yaw
            self.steer_init = True
        es = normalize_angle(yaw_ref - self.yaw_target_step)
        if es >= 0:
            self.yaw_target_step = normalize_angle(self.yaw_target_step + step)
            if normalize_angle(yaw_ref - self.yaw_target_step) < 0:
                self.yaw_target_step = yaw_ref
        else:
            self.yaw_target_step = normalize_angle(self.yaw_target_step - step)
            if normalize_angle(yaw_ref - self.yaw_target_step) > 0:
                self.yaw_target_step = yaw_ref
        if not p.inited:
            p.last_measure = yaw
            p.d_filtered = 0.0
            p.inited = True
        p.target = self.yaw_target_step
        p.measure = yaw
        p.error = normalize_angle(p.target - p.measure)
        deriv = normalize_angle(p.measure - p.last_measure)
        p.d_filtered = deriv
        p.output = clamp(p.kp * p.error - p.kd * p.d_filtered, p.output_limit)
        p.last_measure = p.measure
        p.last_error = p.error
        return p.output

    def _speed_ctrl(self, sref, smeas):
        p = self.speed_pid
        if not p.inited:
            p.last_measure = smeas
            p.last_error = sref - smeas
            p.d_filtered = 0.0
            p.inited = True
        p.target = sref
        p.measure = smeas
        p.error = p.target - p.measure
        deriv = p.measure - p.last_measure
        p.d_filtered = 0.85 * p.d_filtered + 0.15 * deriv
        p_t = p.kp * p.error
        d_t = p.kd * p.d_filtered
        i_t = p.ki * p.integral
        unsat = p_t + i_t - d_t
        if p.ki > 0 and p.integral_limit > 0:
            sat_hi = unsat >= p.output_limit and p.error > 0
            sat_lo = unsat <= -p.output_limit and p.error < 0
            if abs(p.error) >= 2.0 and not sat_hi and not sat_lo:
                p.integral = clamp(p.integral + p.error, p.integral_limit)
            i_t = p.ki * p.integral
        p.output = clamp(p_t + i_t - d_t, p.output_limit)
        p.last_error = p.error
        p.last_measure = p.measure
        return int(-p.output)

    def _stanley_eval(self, xr, yr, hdg, kappa, yaw_rate, idx, finished, cfg):
        k, ks, kv, kyd, clim, csign, fsign, flim, fa, ca, vmin = cfg
        psi = hdg * DEG2RAD
        ce = -(self.px_f - xr) * math.sin(psi) + (self.py_f - yr) * math.cos(psi)
        if not self.st_filt_init:
            self.st_ct_filt = ce
            self.st_lean_ff_filt = 0.0
            self.st_steer_ff_filt = 0.0
            self.st_filt_init = True
        else:
            self.st_ct_filt = ca * self.st_ct_filt + (1.0 - ca) * ce
        vabs = abs(self.pspd)
        corr = 0.0
        if vabs >= vmin:
            corr = clamp(csign * math.atan((k * self.st_ct_filt) / max(0.1, ks + kv * vabs)) * RAD2DEG, clim)
        yref = normalize_angle(hdg + corr - kyd * yaw_rate)
        veff = max(vabs, vmin)
        lraw = clamp(fsign * math.atan((veff * veff * kappa) / G) * RAD2DEG, flim)
        self.st_lean_ff_filt = fa * self.st_lean_ff_filt + (1.0 - fa) * lraw
        sraw = clamp(fsign * STEER_FF_GAIN * math.atan(MAP_WHEELBASE_L * kappa) * RAD2DEG, STEER_FF_LIMIT_DEG)
        self.st_steer_ff_filt = fa * self.st_steer_ff_filt + (1.0 - fa) * sraw
        return yref, self.st_lean_ff_filt, self.st_steer_ff_filt, ce, idx, finished

    def _track_arc(self, cx, cy, r, ccw, yaw_rate, cfg):
        dr = 1.0 if ccw >= 0 else -1.0
        dx, dy = self.px_f - cx, self.py_f - cy
        phi = math.atan2(dy, dx) if math.hypot(dx, dy) > 1e-4 else (self.pyaw - dr * 90.0) * DEG2RAD
        return self._stanley_eval(cx + r * math.cos(phi), cy + r * math.sin(phi),
                                  normalize_angle(phi * RAD2DEG + dr * 90.0), dr / r, yaw_rate, 0, False, cfg)

    def _track_path(self, pts, cur_idx, window, yaw_rate, cfg):
        n = len(pts)
        start = min(cur_idx, n - 2)
        end = min(start + window, n - 1)
        best = start
        bd2 = 1e30
        for i in range(start, end + 1):
            dx, dy = self.px_f - pts[i][0], self.py_f - pts[i][1]
            d2 = dx * dx + dy * dy
            if d2 < bd2:
                bd2 = d2
                best = i
        seg = min(max(best, cur_idx), n - 2)
        p0, p1 = pts[seg], pts[seg + 1]
        sx, sy = p1[0] - p0[0], p1[1] - p0[1]
        l2 = sx * sx + sy * sy
        traw = ((self.px_f - p0[0]) * sx + (self.py_f - p0[1]) * sy) / l2 if l2 > 1e-8 else 0.0
        t = clamp_lohi(traw, 0.0, 1.0)
        xr, yr = p0[0] + t * sx, p0[1] + t * sy
        hdg = normalize_angle(p0[2] + t * normalize_angle(p1[2] - p0[2]))
        kap = p0[3] + t * (p1[3] - p0[3])
        fin = seg >= n - 2 and (traw >= 0.95 or math.hypot(self.px_f - pts[-1][0], self.py_f - pts[-1][1]) <= 0.30)
        return self._stanley_eval(xr, yr, hdg, kap, yaw_rate, seg, fin, cfg)

    def _slew(self, cur, tgt, step):
        d = tgt - cur
        if d > step:
            return cur + step
        if d < -step:
            return cur - step
        return tgt

    def _gain_sched(self):
        vs = clamp_lohi(abs(self.pspd), 0.70, 3.00)
        k_crit = (G * MAP_WHEELBASE_L) / (vs * vs)
        k_loop_target = BALANCE_GAIN_MARGIN * k_crit
        t = clamp_lohi((vs - 0.80) / 1.80, 0.0, 1.0)
        self.angle_pid.kp = 19.5 + t * (10.0 - 19.5)
        self.angle_pid.kd = 16.0 + t * (12.0 - 16.0)
        self.gyro_pid.kd = 0.55 + t * (0.40 - 0.55)
        self.gyro_pid.kp = clamp_lohi(k_loop_target / self.angle_pid.kp, 0.055, 0.36)
        if self.mode == 1:
            self.steer_pid.kp = 0.42 + t * (0.58 - 0.42)
            self.steer_pid.kd = 3.2
        elif self.mode == 2:
            self.steer_pid.kp = 0.40
            self.steer_pid.kd = 3.8
        else:
            self.steer_pid.kp = 0.42
            self.steer_pid.kd = 3.2

    def _enter_braking(self):
        if self.phase not in (PHASE_BRAKING, PHASE_DONE, PHASE_FAULT):
            self.phase = PHASE_BRAKING
            self.brake_start_ms = self.now_ms
            self.g_lean_ff = 0.0
            self.g_steer_ff = 0.0

    def _check_yaw_div(self, yref):
        if abs(normalize_angle(self.pyaw - yref)) > FAILSAFE_YAW_ERR_DEG:
            self.yaw_fault_ticks += 1
            if self.yaw_fault_ticks >= FAILSAFE_YAW_DEBOUNCE_TICKS:
                self.fault_flag = 2
                self.bal_en = 0
                self.mot_en = 0
                self.speed_ref = 0
                self.g_lean_ff = 0.0
                self.g_steer_ff = 0.0
                self.phase = PHASE_FAULT
                return True
        else:
            self.yaw_fault_ticks = 0
        return False

    def _subject_process(self, yaw_rate, balance_roll, acc_norm):
        if self.phase in (PHASE_OUT, PHASE_TURN, PHASE_BACK):
            if self.mot_en or abs(self.pspd) > 0.10:
                self.phase_ticks += 1
                self.elapsed_ms += 10
        if self.phase == PHASE_BRAKING:
            self.s_speed_ref_mps = self._slew(self.s_speed_ref_mps, 0.0, 2.5 * 0.01)
            self.speed_ref = int(self.s_speed_ref_mps * MAP_MPS_TO_SPEED_REF)
            self.g_yaw_ref = self.pyaw
            self.g_lean_ff = 0.0
            self.g_steer_ff = 0.0
            self.g_cross_err = 0.0
            if abs(self.pspd) < 0.20 or (self.now_ms - self.brake_start_ms) >= 2500:
                self.s_speed_ref_mps = 0.0
                self.speed_ref = 0
                self.mot_en = 0
                self.phase = PHASE_DONE
            return
        if self.phase in (PHASE_DONE, PHASE_FAULT):
            self.speed_ref = 0
            self.g_lean_ff = 0.0
            self.g_steer_ff = 0.0
            return

        if not self.s_speed_inited:
            v0 = abs(self.pspd)
            self.s_speed_ref_mps = v0 if v0 > LAUNCH_MIN_SPEED_MPS else LAUNCH_MIN_SPEED_MPS
            self.s_speed_inited = True

        if self.mode == 1:
            cfg = (0.65, 0.50, 1.20, 0.05, 25.0, STANLEY_CT_SIGN, LEAN_FF_SIGN, S1_LEAN_LIMIT_DEG, 0.70, 0.30, 0.35)
            tv = S1_V_CRUISE_MPS
            if self.phase == PHASE_OUT:
                self.g_yaw_ref, self.g_lean_ff, self.g_steer_ff, self.g_cross_err, _, _ = self._stanley_eval(0, 0, 0, 0, yaw_rate, 0, False, cfg)
                if self.px >= S1_OUT_DIST_M - S1_DECEL_LEAD_M:
                    tv = S1_V_TURN_MPS
                elif self.px >= 4.0:
                    tv = S1_V_SPRINT_MPS
                if self._check_yaw_div(self.g_yaw_ref):
                    return
                if self.px >= S1_OUT_DIST_M:
                    self.s_turn_cx = self.px
                    self.s_turn_cy = self.py + S1_TURN_DIR * S1_TURN_RADIUS_M
                    self.s_turn_ret_y = self.s_turn_cy + S1_TURN_DIR * S1_TURN_RADIUS_M
                    self.s_turn_yaw0 = self.pyaw_tot
                    self.phase_ticks = 0
                    self.phase = PHASE_TURN
            elif self.phase == PHASE_TURN:
                tcfg = (0.55, 0.50, 1.20, 0.02, 28.0, STANLEY_CT_SIGN, LEAN_FF_SIGN, S1_LEAN_LIMIT_DEG, 0.70, 0.30, 0.35)
                self.g_yaw_ref, self.g_lean_ff, self.g_steer_ff, self.g_cross_err, _, _ = self._track_arc(self.s_turn_cx, self.s_turn_cy, S1_TURN_RADIUS_M, S1_TURN_DIR, yaw_rate, tcfg)
                tv = S1_V_TURN_MPS
                if (abs(self.pyaw_tot - self.s_turn_yaw0) >= 155.0 and abs(normalize_angle(self.pyaw - 180.0)) <= 25.0) or self.phase_ticks >= S1_TURN_TIMEOUT_TICKS:
                    self.phase_ticks = 0
                    self.phase = PHASE_BACK
            elif self.phase == PHASE_BACK:
                self.g_yaw_ref, self.g_lean_ff, self.g_steer_ff, self.g_cross_err, _, _ = self._stanley_eval(self.s_turn_cx, self.s_turn_ret_y, 180.0, 0, yaw_rate, 0, False, cfg)
                tv = S1_V_CRUISE_MPS * 0.7 if self.px <= S1_RETURN_FINISH_X_M + S1_DECEL_LEAD_M else S1_V_SPRINT_MPS
                if self._check_yaw_div(self.g_yaw_ref):
                    return
                if self.px <= S1_RETURN_FINISH_X_M or self.pdist >= S1_MAX_TOTAL_DIST_M:
                    self._enter_braking()
                    return
            self.s_speed_ref_mps = self._slew(self.s_speed_ref_mps, tv, S1_MAX_ACCEL_MPS2 * 0.01)
        elif self.mode == 2:
            cfg = (S2_STANLEY_K, S2_STANLEY_KS, S2_STANLEY_KV, 0.02, S2_CORR_LIMIT_DEG, STANLEY_CT_SIGN, LEAN_FF_SIGN, S2_LEAN_FF_LIMIT_DEG, S2_LEAN_FF_LPF_ALPHA, 0.45, 0.30)
            self.g_yaw_ref, self.g_lean_ff, self.g_steer_ff, self.g_cross_err, self.s2_idx, fin = self._track_path(self.s2_path, self.s2_idx, S2_SEARCH_WINDOW, yaw_rate, cfg)
            tv = self.s2_path[self.s2_idx][4]
            self.s_speed_ref_mps = self._slew(self.s_speed_ref_mps, tv, S2_MAX_ACCEL_MPS2 * 0.01)
            if fin or self.pdist >= 16.0:
                self._enter_braking()
                self.speed_ref = int(self.s_speed_ref_mps * MAP_MPS_TO_SPEED_REF)
                self._gain_sched()
                return
        else:
            if self.ramp_state == 0:
                if balance_roll >= S3_RAMP_UP_ENTER_DEG:
                    self.ramp_cnt += 1
                    if self.ramp_cnt >= S3_RAMP_ENTER_TICKS:
                        self.ramp_state, self.ramp_cnt = 1, 0
                elif balance_roll <= S3_RAMP_DOWN_ENTER_DEG:
                    self.ramp_cnt += 1
                    if self.ramp_cnt >= S3_RAMP_ENTER_TICKS:
                        self.ramp_state, self.ramp_cnt = 2, 0
                else:
                    self.ramp_cnt = 0
            else:
                if abs(balance_roll) <= S3_RAMP_EXIT_ABS_DEG:
                    self.ramp_cnt += 1
                    if self.ramp_cnt >= S3_RAMP_EXIT_TICKS:
                        self.ramp_state, self.ramp_cnt = 0, 0
                else:
                    self.ramp_cnt = 0
            in_ramp = S3_RAMP_START_M <= self.px <= S3_RAMP_END_M
            in_grass = S3_GRASS_START_M <= self.px <= S3_GRASS_END_M
            bumpy = abs(acc_norm - 1.0) > S3_BUMP_ACC_TOL_G
            anti = in_ramp or in_grass or bumpy or self.ramp_state != 0
            cfg = (0.22 if anti else 0.55, 0.55, 0.80, 0.03, 14.0 if anti else 24.0, STANLEY_CT_SIGN, LEAN_FF_SIGN, S3_LEAN_LIMIT_DEG, 0.82, 0.72 if anti else 0.35, 0.35)
            tv = S3_V_FLAT_MPS
            if self.phase == PHASE_OUT:
                self.g_yaw_ref, self.g_lean_ff, self.g_steer_ff, self.g_cross_err, _, _ = self._stanley_eval(0, 0, 0, 0, yaw_rate, 0, False, cfg)
                if self.ramp_state == 1:
                    tv, self.speed_pid.output_limit = S3_V_RAMP_UP_MPS, 7500.0
                elif self.ramp_state == 2:
                    tv, self.speed_pid.output_limit = S3_V_RAMP_DOWN_MPS, 6000.0
                elif in_grass:
                    tv, self.speed_pid.output_limit = S3_V_GRASS_MPS, 7000.0
                else:
                    tv, self.speed_pid.output_limit = S3_V_FLAT_MPS, 6000.0
                if self._check_yaw_div(self.g_yaw_ref):
                    return
                if self.px >= S3_COURSE_LEN_M:
                    self.s_turn_cx = self.px
                    self.s_turn_cy = self.py + S3_TURN_DIR * S3_TURN_RADIUS_M
                    self.s_turn_yaw0 = self.pyaw_tot
                    self.phase_ticks = 0
                    self.phase = PHASE_TURN
            elif self.phase == PHASE_TURN:
                tcfg = (0.45, cfg[1], cfg[2], cfg[3], 25.0, cfg[5], cfg[6], cfg[7], cfg[8], cfg[9], cfg[10])
                self.g_yaw_ref, self.g_lean_ff, self.g_steer_ff, self.g_cross_err, _, _ = self._track_arc(self.s_turn_cx, self.s_turn_cy, S3_TURN_RADIUS_M, S3_TURN_DIR, yaw_rate, tcfg)
                tv = S3_V_TURN_MPS
                if (abs(self.pyaw_tot - self.s_turn_yaw0) >= 155.0 and abs(normalize_angle(self.pyaw - 180.0)) <= 25.0) or self.phase_ticks >= S1_TURN_TIMEOUT_TICKS:
                    self.s3_idx = 0
                    self.phase_ticks = 0
                    self.phase = PHASE_BACK
            elif self.phase == PHASE_BACK:
                bcfg = (0.30 if anti else 0.50, cfg[1], cfg[2], cfg[3], 24.0, cfg[5], cfg[6], cfg[7], cfg[8], cfg[9], cfg[10])
                self.g_yaw_ref, self.g_lean_ff, self.g_steer_ff, self.g_cross_err, self.s3_idx, fin = self._track_path(self.s3_path, self.s3_idx, 10, yaw_rate, bcfg)
                tv = S3_V_SLALOM_MPS
                if fin or self.px <= 0.5 or self.pdist >= S3_MAX_TOTAL_DIST_M:
                    self._enter_braking()
                    return
            self.s_speed_ref_mps = self._slew(self.s_speed_ref_mps, tv, S3_MAX_ACCEL_MPS2 * 0.01)

        self.speed_ref = int(self.s_speed_ref_mps * MAP_MPS_TO_SPEED_REF)
        self._gain_sched()

    def step_1ms(self, pitch_deg, pitch_rate_dps, yaw_deg, yaw_rate_dps, balance_roll_deg, acc_norm_g, raw_motor_spd):
        self.now_ms += 1
        if self.reset_pending:
            self.yaw0 = yaw_deg
            self.reset_pending = False
        else:
            self.spd_mps_fast = (-self.g_speed_meas) * MAP_SPEED_TO_MPS
            ds = self.spd_mps_fast * MAP_DT_FAST
            sa = abs(balance_roll_deg)
            ds_h = ds * math.cos(min(sa, 60.0) * DEG2RAD) if sa > 4.0 else ds
            yr = normalize_angle(yaw_deg - self.yaw0)
            yrad = yr * DEG2RAD
            c, s = math.cos(yrad), math.sin(yrad)
            self.px += ds_h * c
            self.py += ds_h * s
            self.pdist += ds
            self.pyaw = yr
            self.pyaw_tot += normalize_angle(yr - self.prev_yaw_rel)
            self.prev_yaw_rel = yr
            self.px_f = self.px + MAP_WHEELBASE_L * c
            self.py_f = self.py + MAP_WHEELBASE_L * s

        if self.bal_en and not self.fault_flag:
            lean_lim = S1_LEAN_LIMIT_DEG if self.mode == 1 else (S2_LEAN_LIMIT_DEG if self.mode == 2 else S3_LEAN_LIMIT_DEG)
            fall_lim = FAILSAFE_LEAN_S3_DEG if self.mode == 3 else FAILSAFE_LEAN_S12_DEG
            fall_thr = FAILSAFE_LEAN_S3_TICKS if self.mode == 3 else FAILSAFE_LEAN_S12_TICKS
            if abs(pitch_deg - self.lingdian) >= fall_lim:
                self.fall_cnt += 1
                if self.fall_cnt >= fall_thr:
                    self.fault_flag = 1
                    self.bal_en = 0
                    self.mot_en = 0
                    self.speed_ref = 0
                    self.g_lean_ff = 0.0
                    self.g_steer_ff = 0.0
                    self.angle_value = SERVO_ANGLE_MID
            else:
                self.fall_cnt = 0

            if self.bal_en and not self.fault_flag:
                self.angle_value = clamp_lohi(self._gyro_ctrl(pitch_rate_dps, self.target_rate) + self.g_steer_ff + SERVO_ANGLE_MID,
                                              SERVO_ANGLE_MIN, SERVO_ANGLE_MAX)
                self.cnt_5ms += 1
                if self.cnt_5ms >= 5:
                    self.cnt_5ms = 0
                    total_lean = clamp(self.steer_lean + self.g_lean_ff, lean_lim)
                    self.target_rate = self._angle_ctrl(pitch_deg, total_lean)
                self.cnt_10ms += 1
                if self.cnt_10ms >= 10:
                    self.cnt_10ms = 0
                    self.steer_lean = self._steer_ctrl(self.g_yaw_ref, self.pyaw, self.steer_step)
        else:
            self.fall_cnt = self.cnt_5ms = self.cnt_10ms = 0
            self.angle_value = SERVO_ANGLE_MID

        if (self.now_ms % 10) == 0:
            self.g_speed_meas = float(raw_motor_spd)
            self.g_dist_meas = max(0, self.g_dist_meas + (-raw_motor_spd))
            self.distance_cm = self.g_dist_meas / MAP_COUNTS_PER_CM
            self.pspd = self.spd_mps_fast
            if self.bal_en and not self.fault_flag:
                self._subject_process(yaw_rate_dps, balance_roll_deg, acc_norm_g)
            if self.mot_en and not self.fault_flag:
                self.pwm_speed = self._speed_ctrl(float(self.speed_ref), self.g_speed_meas)
            else:
                self.pwm_speed = 0

        return self.angle_value, self.pwm_speed

    def get_telemetry(self):
        return [self.px, self.py, self.pyaw, self.pspd, self.g_yaw_ref,
                self.g_lean_ff, self.steer_lean, self.g_cross_err,
                float(self.phase), float(self.fault_flag), float(self.elapsed_ms),
                float(self.mot_en), float(self.bal_en), self.distance_cm]

    def get_gps_status(self):
        return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]


# ==============================================================================
# Nonlinear No-Flywheel N1 Bicycle Physics Plant (1000Hz RK4)
# ==============================================================================
@dataclass
class BikePlant:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0          # rad
    v: float = 0.6            # m/s initial push launch
    phi: float = 0.0          # rad (positive = lean left, matching pitch_show - LingDian)
    dphi: float = 0.0         # rad/s
    delta: float = 0.0        # rad (positive = steer left)
    ddelta: float = 0.0       # rad/s

    L: float = 0.205
    b: float = 0.095
    h: float = 0.085
    m: float = 0.55
    c_phi: float = 0.010
    tau_s: float = 0.015
    max_steer_deg: float = 35.0
    max_steer_rate_dps: float = 450.0
    tau_m: float = 0.12
    v_per_duty: float = 4.2 / 10000.0
    dt: float = 0.001

    def step(self, servo_cmd_deg: float, motor_pwm: int, slope_deg: float = 0.0,
             grass_drag: float = 0.0, tau_dist: float = 0.0):
        # Steering servo first-order lag + rate limit + mechanical clamp
        delta_cmd = clamp(servo_cmd_deg - SERVO_ANGLE_MID, self.max_steer_deg) * DEG2RAD
        rate_cmd = (delta_cmd - self.delta) / self.tau_s
        max_r = self.max_steer_rate_dps * DEG2RAD
        self.ddelta = clamp(rate_cmd, max_r)
        self.delta = clamp(self.delta + self.ddelta * self.dt, self.max_steer_deg * DEG2RAD)

        # Longitudinal brushless motor + slope gravity + grass drag
        slope_rad = slope_deg * DEG2RAD
        v_ss = motor_pwm * self.v_per_duty
        a_long = (v_ss - self.v) / self.tau_m - G * math.sin(slope_rad) - grass_drag * self.v
        self.v = max(0.0, self.v + a_long * self.dt)

        # Roll dynamics (Astrom-Klein / Whipple moderate-angle model)
        I_eff = self.m * (self.h * self.h + 0.0025)
        cos_sl = math.cos(slope_rad)
        v = self.v
        tan_d = math.tan(self.delta)
        ddelta = self.ddelta

        def roll_acc(phi_s, dphi_s):
            grav = self.m * G * self.h * math.sin(phi_s)
            cent = self.m * self.h * ((v * v / self.L) * tan_d + (self.b / self.L) * v * ddelta) * math.cos(phi_s)
            return (grav - cent - self.c_phi * dphi_s + tau_dist) / I_eff

        # RK4 for roll state
        k1_p, k1_d = self.dphi, roll_acc(self.phi, self.dphi)
        k2_p, k2_d = self.dphi + 0.5 * self.dt * k1_d, roll_acc(self.phi + 0.5 * self.dt * k1_p, self.dphi + 0.5 * self.dt * k1_d)
        k3_p, k3_d = self.dphi + 0.5 * self.dt * k2_d, roll_acc(self.phi + 0.5 * self.dt * k2_p, self.dphi + 0.5 * self.dt * k2_d)
        k4_p, k4_d = self.dphi + self.dt * k3_d, roll_acc(self.phi + self.dt * k3_p, self.dphi + self.dt * k3_d)

        self.phi = clamp_lohi(self.phi + (self.dt / 6.0) * (k1_p + 2 * k2_p + 2 * k3_p + k4_p), -1.2, 1.2)
        self.dphi += (self.dt / 6.0) * (k1_d + 2 * k2_d + 2 * k3_d + k4_d)

        # Planar kinematics
        cos_phi = max(0.3, math.cos(self.phi))
        dyaw = (v / self.L) * tan_d / cos_phi
        self.yaw += dyaw * self.dt
        self.x += v * math.cos(self.yaw) * cos_sl * self.dt
        self.y += v * math.sin(self.yaw) * cos_sl * self.dt
        return dyaw * RAD2DEG


def run_subject(ctrl, subject_mode: int, max_s: float = 45.0,
                seed: int = 42, gps_drift_dps: float = 0.0,
                enable_gps_inject: bool = False):
    rng = np.random.default_rng(seed)
    ctrl.init(subject_mode)
    lingdian = ctrl.get_lingdian()

    if subject_mode == 1:
        plant = BikePlant(x=0.0, y=0.0, yaw=0.0, v=0.80)   # lateral wind push injected at t=1.5s
    elif subject_mode == 2:
        plant = BikePlant(x=0.0, y=0.0, yaw=0.0, v=0.75)
    else:
        plant = BikePlant(x=0.0, y=0.0, yaw=0.0, v=0.80)

    n_steps = int(max_s * 1000)
    log = {k: [] for k in ["t", "x", "y", "yaw", "v", "phi_deg", "yaw_ref", "lean_ff",
                           "steer_lean", "cross_err", "phase", "slope", "pwm", "gps_off"]}

    yaw_bias = 0.0
    orig_lat_csec = 30 * 360000 + 15 * 6000
    orig_lon_csec = 120 * 360000 + 10 * 6000
    cos_lat = math.cos(30.25 * DEG2RAD)

    servo_deg = SERVO_ANGLE_MID
    motor_pwm = 0
    done_hold = 0

    for k in range(n_steps):
        t = k * 0.001
        slope_deg = 0.0
        grass_drag = 0.0
        slip_factor = 1.0
        acc_norm = 1.0
        tau_dist = 0.0

        if subject_mode == 1 and 1.50 <= t < 1.65:
            # Crosswind/roll disturbance (~20-30cm lateral push observed by Map_Nav)
            tau_dist = -0.040
        if subject_mode == 3:
            if 4.0 <= plant.x <= 7.0 and abs(plant.y) < 1.2:
                slope_deg = 9.0
            elif 8.0 <= plant.x <= 11.0 and abs(plant.y) < 1.2:
                slope_deg = -8.0
            if 13.0 <= plant.x <= 21.0 and abs(plant.y) < 1.2:
                grass_drag = 0.90
                slip_factor = 1.12
                acc_norm = 1.0 + 0.30 * math.sin(2.0 * math.pi * 6.0 * t)
                tau_dist = 0.006 * math.sin(2.0 * math.pi * 3.5 * t)

        yaw_bias += (gps_drift_dps * 0.001)
        gyro_noise = float(rng.normal(0.0, 0.15))
        pitch_meas = plant.phi * RAD2DEG + lingdian + float(rng.normal(0.0, 0.05))
        pitch_rate_meas = plant.dphi * RAD2DEG + gyro_noise
        yaw_meas = normalize_angle(plant.yaw * RAD2DEG + yaw_bias + float(rng.normal(0.0, 0.03)))
        dyaw_true_dps = (plant.v / plant.L) * math.tan(plant.delta) / max(0.3, math.cos(plant.phi)) * RAD2DEG
        yaw_rate_meas = dyaw_true_dps + gyro_noise

        raw_spd = int(round(-plant.v * slip_factor * MAP_COUNTS_PER_CM))

        if enable_gps_inject and (k % 100 == 0) and k > 0:
            # Map +X = true north (dir=0), +Y = left/west (CW dir=-yaw)
            dlat_csec = int(round((plant.x / 111319.5) * 360000.0))
            dlon_csec = int(round((-plant.y / (111319.5 * cos_lat)) * 360000.0))
            noisy_dir = (-plant.yaw * RAD2DEG + float(rng.normal(0.0, 1.5))) % 360.0
            ctrl.inject_gps(orig_lat_csec + dlat_csec, orig_lon_csec + dlon_csec,
                            plant.v * 3.6, noisy_dir, 10, 1)

        servo_deg, motor_pwm = ctrl.step_1ms(pitch_meas, pitch_rate_meas, yaw_meas, yaw_rate_meas,
                                             slope_deg, acc_norm, raw_spd)
        # Update servo at 200Hz (matching real DBS300 5ms PWM period)
        if k % 5 == 0:
            servo_zoh = servo_deg
        plant.step(servo_zoh, motor_pwm, slope_deg=slope_deg, grass_drag=grass_drag, tau_dist=tau_dist)

        if k % 10 == 0:
            tel = ctrl.get_telemetry()
            gst = ctrl.get_gps_status()
            log["t"].append(t)
            log["x"].append(plant.x)
            log["y"].append(plant.y)
            log["yaw"].append(normalize_angle(plant.yaw * RAD2DEG))
            log["v"].append(plant.v)
            log["phi_deg"].append(plant.phi * RAD2DEG)
            log["yaw_ref"].append(tel[4])
            log["lean_ff"].append(tel[5])
            log["steer_lean"].append(tel[6])
            log["cross_err"].append(tel[7])
            log["phase"].append(int(tel[8]))
            log["slope"].append(slope_deg)
            log["pwm"].append(motor_pwm)
            log["gps_off"].append(gst[3])

            if int(tel[8]) in (PHASE_DONE, PHASE_FAULT):
                done_hold += 1
                if done_hold >= 30:
                    break

    tel = ctrl.get_telemetry()
    gst = ctrl.get_gps_status()
    return log, tel, gst


def s2_to_field(xs, ys):
    d = S2_CONE_DIST_M * 0.5
    r = S2_LOOP_R_M
    alpha = math.asin(r / d)
    ca, sa = math.cos(alpha), math.sin(alpha)
    fx, fy = [], []
    for x, y in zip(xs, ys):
        # Inverse rotation (-alpha) and translate back by S = (-2d, 0)
        rx = x * ca + y * sa
        ry = -x * sa + y * ca
        fx.append(rx - 2.0 * d)
        fy.append(ry)
    return np.array(fx), np.array(fy)


def run_fault_tests(ctrl) -> List[str]:
    msgs = []
    # 1. Transient 20ms roll impulse (45 deg) MUST NOT trigger failsafe
    ctrl.init(1)
    ld = ctrl.get_lingdian()
    for k in range(100):
        p = ld + (45.0 if 10 <= k < 30 else 0.0)
        ctrl.step_1ms(p, 0.0, 0.0, 0.0, 0.0, 1.0, -300)
    tel = ctrl.get_telemetry()
    assert int(tel[9]) == 0, f"Transient 20ms spike falsely triggered fault={tel[9]}"
    msgs.append("[PASS] Fault Test 1: 20ms transient 45deg roll spike ignored")

    # 2. Sustained 70ms roll collapse (45 deg) MUST trigger fault=1, cut motor, center servo
    ctrl.init(1)
    servo = 0.0
    pwm = 100
    for k in range(100):
        servo, pwm = ctrl.step_1ms(ld + 45.0, 0.0, 0.0, 0.0, 0.0, 1.0, -300)
    tel = ctrl.get_telemetry()
    assert int(tel[9]) == 1 and int(tel[11]) == 0 and abs(servo - SERVO_ANGLE_MID) < 1e-3 and pwm == 0, \
        f"Sustained fall failed: fault={tel[9]}, mot={tel[11]}, servo={servo}, pwm={pwm}"
    msgs.append("[PASS] Fault Test 2: 70ms collapse triggers fault=1, motor=0, servo=92.5deg")

    # 3. ±180deg yaw wraparound test: crossing +179 -> -179 is a +2deg step (NOT -358deg!)
    ctrl.init(1)
    max_jump = 0.0
    prev_sl = 0.0
    for k in range(200):
        yw = 179.0 if k < 100 else -179.0
        ctrl.step_1ms(ld, 0.0, yw, 0.0, 0.0, 1.0, -400)
        sl = ctrl.get_telemetry()[6]
        if k > 20:
            max_jump = max(max_jump, abs(sl - prev_sl))
        prev_sl = sl
    # With kd=3.2 and kp=0.45, a legitimate +2deg step changes steer_lean by ~7.3deg;
    # a broken wraparound (-358deg) would slam straight to ±output_limit (delta >= 16deg).
    assert max_jump < 10.0, f"Wraparound spike detected: max_jump={max_jump}"
    msgs.append(f"[PASS] Fault Test 3: +-180deg wraparound clean (delta steer_lean={max_jump:.2f}deg, no -358deg spike)")
    return msgs


def plot_s1(log, path):
    fig, axs = plt.subplots(2, 2, figsize=(11, 7.5))
    fig.suptitle("Subject 1: 15m Straight Sprint (Crosswind Disturbance) + U-Turn + Return", fontsize=12)

    axs[0, 0].plot(log["x"], log["y"], "b-", lw=1.8, label="Actual XY")
    axs[0, 0].plot([0, 15], [0, 0], "r--", lw=1.0, label="Ref Out (y=0)")
    axs[0, 0].plot([0, 15], [2 * S1_TURN_RADIUS_M, 2 * S1_TURN_RADIUS_M], "g--", lw=1.0, label="Ref Return")
    axs[0, 0].scatter([log["x"][0]], [log["y"][0]], c="k", s=40, zorder=5, label="Start (0,0)")
    axs[0, 0].set_aspect("equal", "datalim")
    axs[0, 0].set_xlabel("X (m)"); axs[0, 0].set_ylabel("Y (m)"); axs[0, 0].grid(True); axs[0, 0].legend(fontsize=8)

    axs[0, 1].plot(log["t"], log["v"], "b-", label="Speed (m/s)")
    axs[0, 1].set_xlabel("Time (s)"); axs[0, 1].set_ylabel("Speed (m/s)"); axs[0, 1].grid(True); axs[0, 1].legend(fontsize=8)

    axs[1, 0].plot(log["t"], log["phi_deg"], "b-", label="Actual Lean (deg)")
    axs[1, 0].plot(log["t"], log["lean_ff"], "r--", label="Lean FF (deg)")
    axs[1, 0].set_xlabel("Time (s)"); axs[1, 0].set_ylabel("Lean (deg)"); axs[1, 0].grid(True); axs[1, 0].legend(fontsize=8)

    axs[1, 1].plot(log["t"], log["yaw"], "b-", label="Yaw (deg)")
    axs[1, 1].plot(log["t"], log["yaw_ref"], "r--", label="Yaw Ref (deg)")
    axs[1, 1].set_xlabel("Time (s)"); axs[1, 1].set_ylabel("Yaw (deg)"); axs[1, 1].grid(True); axs[1, 1].legend(fontsize=8)

    plt.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_s2(log, sweep_logs, path):
    fig, axs = plt.subplots(1, 2, figsize=(12, 5.5))
    fig.suptitle("Subject 2: Figure-8 Slow Speed (R<=2m, 2m Cone Spacing, Augmented Stanley + Lean FF)", fontsize=11)

    ax = axs[0]
    fx, fy = s2_to_field(log["x"], log["y"])
    ax.plot(fx, fy, "b-", lw=2.0, label=f"Default {S2_TARGET_SPEED_MPS:.2f} m/s")
    for lbl, sl in sweep_logs:
        sfx, sfy = s2_to_field(sl["x"], sl["y"])
        ax.plot(sfx, sfy, "--", lw=1.2, alpha=0.85, label=lbl)

    ax.add_patch(plt.Circle((0, 0), 2.0, color="r", fill=False, ls="--", lw=1.5, label="2.0m Limit"))
    for cx in (-1.0, 1.0):
        ax.add_patch(patches.Rectangle((cx - 0.175, -0.175), 0.35, 0.35, fc="k", ec="k"))
        ax.add_patch(plt.Circle((cx, 0), math.sqrt(0.175**2 * 2) + 0.15, color="gray", fill=False, ls=":"))
    ax.set_aspect("equal")
    ax.set_xlim(-2.3, 2.3); ax.set_ylim(-2.2, 2.2)
    ax.set_xlabel("Field X (m)"); ax.set_ylabel("Field Y (m)"); ax.grid(True); ax.legend(fontsize=8)

    ax2 = axs[1]
    ax2.plot(log["t"], log["phi_deg"], "b-", lw=1.6, label="Actual Lean (deg)")
    ax2.plot(log["t"], log["lean_ff"], "r--", lw=1.4, label="Lean FF LPF (deg)")
    ax2.plot(log["t"], log["steer_lean"], "g:", lw=1.4, label="Stanley FB Lean (deg)")
    ax2.set_xlabel("Time (s)"); ax2.set_ylabel("Angle (deg)"); ax2.grid(True); ax2.legend(fontsize=8)
    ax2.set_title("Lean Tracking & Smooth M-Crossing Reversal")

    plt.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_s3(log, path):
    fig, axs = plt.subplots(2, 2, figsize=(11.5, 7.5))
    fig.suptitle("Subject 3: 25m Ramp + 12%-Slip Grass + Bumps + U-Turn + 3-Cone Slalom", fontsize=12)

    ax = axs[0, 0]
    ax.plot(log["x"], log["y"], "b-", lw=1.8, label="Actual XY")
    ax.axvspan(4.0, 11.0, color="orange", alpha=0.15, label="Ramp")
    ax.axvspan(13.0, 21.0, color="green", alpha=0.12, label="Grass (12% slip)")
    lane_y = S3_TURN_DIR * 2.0 * S3_TURN_RADIUS_M
    for cx in S3_CONES_X:
        ax.add_patch(plt.Circle((cx, lane_y), 0.175, color="red"))
    ax.set_xlabel("X (m)"); ax.set_ylabel("Y (m)"); ax.grid(True); ax.legend(fontsize=8)

    axs[0, 1].plot(log["t"], log["v"], "b-", label="True Ground Speed (m/s)")
    axs[0, 1].set_xlabel("Time (s)"); axs[0, 1].set_ylabel("Speed (m/s)"); axs[0, 1].grid(True); axs[0, 1].legend(fontsize=8)

    axs[1, 0].plot(log["t"], log["slope"], "r-", label="Slope (deg)")
    axs[1, 0].plot(log["t"], log["phi_deg"], "b-", alpha=0.8, label="Lean (deg)")
    axs[1, 0].set_xlabel("Time (s)"); axs[1, 0].set_ylabel("Angle (deg)"); axs[1, 0].grid(True); axs[1, 0].legend(fontsize=8)

    axs[1, 1].plot(log["t"], log["cross_err"], "m-", label="Front-Axle Cross Err (m)")
    axs[1, 1].set_xlabel("Time (s)"); axs[1, 1].set_ylabel("Error (m)"); axs[1, 1].grid(True); axs[1, 1].legend(fontsize=8)

    plt.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--backend", choices=["py", "c"], default="py")
    ap.add_argument("--lib", default="")
    ap.add_argument("--gps-lib", default="")
    ap.add_argument("--out", default="sim_results")
    args = ap.parse_args()

    os.makedirs(args.out, exist_ok=True)
    report: List[str] = []

    def emit(msg: str):
        print(msg)
        report.append(msg)

    if args.backend == "c":
        if not args.lib:
            sys.exit("--lib is required with --backend c")
        ctrl = CControllerBackend(args.lib)
        emit(f"=== TC264 Closed-Loop Nonlinear Bicycle SIL (backend=C, lib={args.lib}) ===")
    else:
        ctrl = PyControllerBackend()
        emit("=== TC264 Closed-Loop Nonlinear Bicycle SIL (backend=Python 1:1 mirror) ===")

    # ---- Subject 1 ----
    l1, t1, _ = run_subject(ctrl, 1, max_s=35.0)
    out_mask = [i for i, p in enumerate(l1["phase"]) if p == PHASE_OUT and l1["x"][i] >= 8.0 and l1["x"][i] <= 11.0]
    mid_out_y = max((abs(l1["y"][i]) for i in out_mask), default=9.9)
    max_lean_1 = max(abs(p) for p in l1["phi_deg"])
    max_x_1 = max(l1["x"])
    end_x_1 = l1["x"][-1]
    emit(f"[S1] phase={int(t1[8])}, fault={int(t1[9])}, elapsed={t1[10]/1000:.2f}s, "
         f"max_x={max_x_1:.2f}m, end_x={end_x_1:.2f}m, mid_out_|y|={mid_out_y:.3f}m, "
         f"max_|lean|={max_lean_1:.2f}deg, end_v={l1['v'][-1]:.2f}m/s")
    plot_s1(l1, os.path.join(args.out, "sim_subject1.png"))
    assert int(t1[9]) == 0, f"S1 fault={t1[9]}"
    assert int(t1[8]) == PHASE_DONE, f"S1 did not finish: phase={t1[8]}"
    assert max_x_1 >= 15.0 and end_x_1 <= 1.2
    assert mid_out_y <= 0.12, f"S1 lateral offset did not converge: {mid_out_y}"
    emit("[PASS] Subject 1 passed all assertions!")

    # ---- Subject 2 ----
    l2, t2, _ = run_subject(ctrl, 2, max_s=25.0)
    fx2, fy2 = s2_to_field(l2["x"], l2["y"])
    r2_arc = np.hypot(fx2[20:], fy2[20:])  # after launch gate
    max_r2 = float(np.max(r2_arc))
    c1_d = float(np.min(np.hypot(fx2 + 1.0, fy2)))
    c2_d = float(np.min(np.hypot(fx2 - 1.0, fy2)))
    min_c2 = min(c1_d, c2_d)
    run_leans_2 = [abs(l2["phi_deg"][i]) for i, p in enumerate(l2["phase"]) if p in (PHASE_OUT, PHASE_TURN, PHASE_BACK)]
    max_lean_2 = max(run_leans_2) if run_leans_2 else max(abs(p) for p in l2["phi_deg"])
    emit(f"[S2] phase={int(t2[8])}, fault={int(t2[9])}, elapsed={t2[10]/1000:.2f}s, "
         f"max_r_after_launch={max_r2:.3f}m, min_cone={min_c2:.3f}m, "
         f"max_|lean|_run={max_lean_2:.2f}deg, end_v={l2['v'][-1]:.2f}m/s")

    sweep_logs = []
    if args.backend == "py":
        for vs in (1.00, 0.90):
            sc = PyControllerBackend(s2_target_speed_override=vs)
            sl, st, _ = run_subject(sc, 2, max_s=28.0)
            sfx, sfy = s2_to_field(sl["x"], sl["y"])
            s_max_r = float(np.max(np.hypot(sfx[20:], sfy[20:])))
            s_min_c = min(float(np.min(np.hypot(sfx + 1.0, sfy))),
                          float(np.min(np.hypot(sfx - 1.0, sfy))))
            emit(f"[S2 sweep {vs:.2f}m/s] phase={int(st[8])}, fault={int(st[9])}, "
                 f"elapsed={st[10]/1000:.2f}s, max_r={s_max_r:.3f}m, min_cone={s_min_c:.3f}m")
            sweep_logs.append((f"Sweep {vs:.2f} m/s ({st[10]/1000:.1f}s)", sl))

    plot_s2(l2, sweep_logs, os.path.join(args.out, "sim_subject2.png"))
    assert int(t2[9]) == 0, f"S2 fault={t2[9]}"
    assert int(t2[8]) == PHASE_DONE, f"S2 did not finish: phase={t2[8]}"
    assert max_r2 <= 2.05, f"S2 exceeded 2m boundary: {max_r2}"
    assert min_c2 >= 0.42, f"S2 hit/too close to cone: {min_c2}"
    emit("[PASS] Subject 2 passed all assertions!")

    # ---- Subject 3 ----
    l3, t3, _ = run_subject(ctrl, 3, max_s=55.0)
    lane_y = S3_TURN_DIR * 2.0 * S3_TURN_RADIUS_M
    cone_dists = [min(math.hypot(x - cx, y - lane_y) for x, y in zip(l3["x"], l3["y"])) for cx in S3_CONES_X]
    max_lean_3 = max(abs(p) for p in l3["phi_deg"])
    emit(f"[S3] phase={int(t3[8])}, fault={int(t3[9])}, elapsed={t3[10]/1000:.2f}s, "
         f"max_x={max(l3['x']):.2f}m, end_x={l3['x'][-1]:.2f}m, "
         f"cone_min_dists={[round(d, 3) for d in cone_dists]}m, max_|lean|={max_lean_3:.2f}deg")
    plot_s3(l3, os.path.join(args.out, "sim_subject3.png"))
    assert int(t3[9]) == 0, f"S3 fault={t3[9]}"
    assert int(t3[8]) == PHASE_DONE, f"S3 did not finish: phase={t3[8]}"
    assert min(cone_dists) >= 0.25, f"S3 hit cone: {cone_dists}"
    emit("[PASS] Subject 3 passed all assertions!")

    # ---- Fault Injection Tests ----
    for msg in run_fault_tests(ctrl):
        emit(msg)

    # ---- Optional C GPS Fusion Test ----
    if args.gps_lib:
        gctrl = CControllerBackend(args.gps_lib)
        lg, tg, gst = run_subject(gctrl, 1, max_s=30.0, gps_drift_dps=0.6, enable_gps_inject=True)
        # Pure INS baseline with identical 0.6 dps yaw drift
        li, ti, _ = run_subject(ctrl, 1, max_s=30.0, gps_drift_dps=0.6, enable_gps_inject=False)
        err_ins = abs(li["y"][-1] - 2 * S1_TURN_RADIUS_M)
        err_gps = abs(lg["y"][-1] - 2 * S1_TURN_RADIUS_M)
        emit(f"[GPS] aligned={int(gst[2])}, yaw_off={gst[3]:.2f}deg, updates={int(gst[5])}, "
             f"return_y_err INS={err_ins:.3f}m vs GPS={err_gps:.3f}m")
        assert int(gst[2]) == 1 and int(gst[5]) >= 5, f"GPS fusion did not update: {gst}"
        assert abs(gst[3]) > 0.5, f"GPS yaw offset did not adapt to drift: {gst[3]}"
        emit("[PASS] GPS Fusion test passed!")

    emit("=== ALL SIL TESTS PASSED ===")
    with open(os.path.join(args.out, "report.txt"), "w", encoding="utf-8") as f:
        f.write("\n".join(report) + "\n")


if __name__ == "__main__":
    main()
