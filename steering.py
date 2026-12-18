# # # ---------- add to steering.py ----------
# # def lane_x_at(lane, y, image_shape):
# #     """
# #     Get the x-coordinate of a lane at a specified image row.

# #     Supports:
# #       - New quadratic representation: coef = [a, b, c]
# #       - Old representation: xb / xbR

# #     Quadratic model:
# #         x = a*t^2 + b*t + c
# #         t = y / (height - 1)
# #     """
# #     if lane is None:
# #         return None

# #     h, w = image_shape[:2]

# #     coef = lane.get("coef")

# #     if coef is not None:
# #         t = float(y) / max(h - 1, 1)
# #         return float(np.polyval(coef, t))

# #     # Backward compatibility with the old detector
# #     if "xbR" in lane:
# #         return float(lane["xbR"])

# #     if "xb" in lane:
# #         return float(lane["xb"])

# #     return None

# # def set_speed_schedule(speed):
# #     global K_ANG, W_FAR, W_HEAD, DEADBAND_DEG, SMOOTH_TAU, BOOST
# #     global BARRIER_GAIN, SAFE_GAP, MAX_RATE

# #     spd = max(20.0, min(80.0, float(speed)))
# #     t = max(0.0, min(1.0, (spd - 20.0) / 40.0))

# #     # ---- keep the anti-lag / look-ahead improvements (these do NOT over-steer)
# #     SMOOTH_TAU   = 0.12 - 0.06 * t       # 0.12 -> 0.06   less latency
# #     W_FAR        = 0.60 + 0.15 * t       # 0.60 -> 0.75   aim a bit further ahead
# #     W_HEAD = 0.40 + 0.15 * t  
# #     DEADBAND_DEG = 1.50 - 0.50 * t       # 1.50 -> 1.00
# #     SAFE_GAP     = 0.15 + 0.05 * t       # 0.15 -> 0.20

# #     # ---- REVERSE the aggressive gains (these are what caused "turns too much")
# #     K_ANG        = 0.80 - 0.30 * t       # 0.80 -> 0.50   LESS angular gain at speed
# #     BOOST        = 1.00 -  0.60  * t       # 1.00 -> 0.00   kill the large-angle boost
# #     BARRIER_GAIN = 60.0 - 20.0 * t       # 60   -> 40     softer push off the line
# #     MAX_RATE     = 250.0 + 100.0 * t     # 250  -> 350    moderate slew (was 750)

# #     # PID: keep D for damping, dial P back
# #     pid.kp       = 24.0 - 8.0 * t        # 24 -> 16
# #     pid.kd       = 25.0 + 20.0 * t       # 25 -> 45   more damping = less overshoot

# # def find_steer(r, image, side=None, speed=None):
# #     if speed is not None:
# #         set_speed_schedule(speed)
# #     side = SIDE if side is None else side
# #     # ---- rest of the original find_steer unchanged ----
# #     if side != _LAST_SIDE[0]:
# #         _LAST_SIDE[0] = side
# #         pid.reset()
# #     flip = -1.0 if side == "left" else 1.0
# #     r = _trusted(r)
# #     if side == "left":
# #         r = _mirror(r, image.shape[1])
# #     _VP_OFF[0] = flip * VP_X_OFFSET
# #     out = _find_steer_right(r, image)
# #     return flip * out

# # import time
# # import numpy as np

# # LANE_MEM = {"wb": None, "wr": None}
# # HORIZON_MEM = {"y": None}
# # DEF_WB, DEF_WR = 1.0, 0.6  # lane width (fraction of image width) before both lines were seen
# # VP_X_OFFSET = 0.0     # pixels: x of the vanishing point when the car drives straight (0 = image centre)


# # def lane_path(r, frame_shape, margin_frac=0.30, ref_frac=0.30):
# #     """Middle of the RIGHT lane at the bottom row (tb) and at the reference row (tr)."""
# #     # W = frame_shape[1]
# #     c, R, L = r["center"], r["right"], r["left"]
# #     # cb = None if c is None else c.get("xbR", c["xb"])
# #     # cb = lane_x_at(c, frame_shape[0] - 1, frame_shape)
# #     # cr = None if c is None else c.get("xrR", c["xr"])
# #     # Rb = None if R is None else R["xb"]; Rr = None if R is None else R["xr"]
# #     # Lb = None if L is None else L["xb"]; Lr = None if L is None else L["xr"]
# #     h, w = frame_shape[:2]
# #     W = w
# #     y_bot = h - 1
# #     y_ref = int(y_bot - ref_frac * h)

# #     c, R, L = r["center"], r["right"], r["left"]

# #     cb = lane_x_at(c, y_bot, frame_shape)
# #     cr = lane_x_at(c, y_ref, frame_shape)
# #     Rb = lane_x_at(R, y_bot, frame_shape)
# #     Rr = lane_x_at(R, y_ref, frame_shape)
# #     Lb = lane_x_at(L, y_bot, frame_shape)
# #     Lr = lane_x_at(L, y_ref, frame_shape)
# #     wb_new = wr_new = None
# #     if cb is not None and Rb is not None and Rb - cb > 0.10 * W:
# #         wb_new, wr_new = Rb - cb, Rr - cr
# #     elif Lb is not None and Rb is not None and Rb - Lb > 0.20 * W:
# #         wb_new, wr_new = (Rb - Lb) / 2, (Rr - Lr) / 2
# #     if wb_new is not None and wr_new > 0:
# #         for k, v in (("wb", wb_new), ("wr", wr_new)):
# #             LANE_MEM[k] = v if LANE_MEM[k] is None else 0.9 * LANE_MEM[k] + 0.1 * v
# #     wb = LANE_MEM["wb"] if LANE_MEM["wb"] is not None else DEF_WB * W
# #     wr = LANE_MEM["wr"] if LANE_MEM["wr"] is not None else DEF_WR * W
# #     if cb is not None and Rb is not None:
# #         tb, tr = (cb + Rb) / 2, (cr + Rr) / 2
# #     elif Lb is not None and Rb is not None:
# #         tb, tr = Rb - (Rb - Lb) / 4, Rr - (Rr - Lr) / 4
# #     elif Rb is not None:
# #         tb, tr = Rb - wb / 2, Rr - wr / 2
# #     elif cb is not None:
# #         tb, tr = cb + wb / 2, cr + wr / 2
# #     elif Lb is not None:
# #         tb, tr = Lb + 1.5 * wb, Lr + 1.5 * wr
# #     else:
# #         return None
# #     if Rb is not None:
# #         tb, tr = min(tb, Rb - margin_frac * wb), min(tr, Rr - margin_frac * wr)
# #     if cb is not None:
# #         tb, tr = max(tb, cb + margin_frac * wb), max(tr, cr + margin_frac * wr)
# #     return tb, tr


# # # def _slope(l, r):
# # #     """dx per row (rows grow downwards) of a line given by xb (bottom row) and xr (reference row)."""
# # #     return (l["xr"] - l["xb"]) / (r["y_ref"] - r["y_bot"])
# # def _slope(l, frame_shape, ref_frac=0.30):
# #     h = frame_shape[0]
# #     y_bot = h - 1
# #     y_ref = int(y_bot - ref_frac * h)
# #     xb = lane_x_at(l, y_bot, frame_shape)
# #     xr = lane_x_at(l, y_ref, frame_shape)
# #     return (xr - xb) / (y_ref - y_bot)

# # def lane_vanishing_point(r, frame_shape, horizon_default=0.5):
# #     h, W = frame_shape[:2]
# #     y_bot = h - 1
# #     y_ref = int(y_bot - 0.30 * h)
# #     lines = [(r[n], wt) for n, wt in
# #              (("right", 1.0), ("center", 1.0), ("left", 0.3))
# #              if r[n] is not None]
# #     if not lines:
# #         return None
# #     yb = y_bot

# #     # learn horizon from the intersection of two lines
# #     if len(lines) >= 2:
# #         a, b = lines[0][0], lines[1][0]
# #         xa_b = lane_x_at(a, y_bot, frame_shape)
# #         xb_b = lane_x_at(b, y_bot, frame_shape)
# #         sa = _slope(a, frame_shape)
# #         sb = _slope(b, frame_shape)
# #         if abs(sa - sb) > 1e-3:
# #             y = yb + (xb_b - xa_b) / (sa - sb)
# #             if 0.25 * h < y < 0.70 * h:
# #                 HORIZON_MEM["y"] = (y if HORIZON_MEM["y"] is None
# #                                     else 0.95 * HORIZON_MEM["y"] + 0.05 * y)

# #     yh = HORIZON_MEM["y"] if HORIZON_MEM["y"] is not None else horizon_default * h
# #     num = 0.0
# #     for l, wt in lines:
# #         xb = lane_x_at(l, y_bot, frame_shape)
# #         s = _slope(l, frame_shape)
# #         num += wt * (xb + s * (yh - yb))
# #     return num / sum(wt for _, wt in lines), yh
# # # def lane_vanishing_point(r, frame_shape, horizon_default=0.5):
# # #     """Where the lane lines meet on the horizon.
# # #     Lines parallel to the car's direction meet exactly at (W/2, horizon), so
# # #     (vp_x - W/2) is the heading error of the car relative to the lane.
# # #     Returns (vp_x, horizon_y) or None.  Uses right + centre mostly, left only a little."""
# # #     h, W = frame_shape[:2]
# # #     lines = [(r[n], wt) for n, wt in (("right", 1.0), ("center", 1.0), ("left", 0.3)) if r[n] is not None]
# # #     if not lines:
# # #         return None
# # #     yb = r["y_bot"]
# # #     # learn the horizon row from the intersection of two lines (slowly, plausible values only)
# # #     if len(lines) >= 2:
# # #         (a, _), (b, _) = lines[0], lines[1]
# # #         sa, sb = _slope(a, r), _slope(b, r)
# # #         if abs(sa - sb) > 1e-3:
# # #             y = yb + (b["xb"] - a["xb"]) / (sa - sb)
# # #             if 0.25 * h < y < 0.70 * h:
# # #                 HORIZON_MEM["y"] = y if HORIZON_MEM["y"] is None else 0.95 * HORIZON_MEM["y"] + 0.05 * y
# # #     yh = HORIZON_MEM["y"] if HORIZON_MEM["y"] is not None else horizon_default * h
# # #     num = sum(wt * (l["xb"] + _slope(l, r) * (yh - yb)) for l, wt in lines)
# # #     return num / sum(wt for _, wt in lines), yh


# # import math

# # HFOV_DEG = 90.0        # horizontal field of view of the car camera (set the real value!)
# # MAX_STEER_DEG = 30.0   # wheel angle that gives steer = 100 in your simulator
# # K_ANG = 0.8            # steering gain (raise it if the car under-steers in corners, lower it if it weaves)
# # W_FAR, W_HEAD = 0.6, 0.4   # mix: where the lane is going far ahead / how the lane is rotated now
# # BOOST = 1.0            # extra gain for big angles (1.0 = up to double gain at 30 deg)
# # DEADBAND_DEG = 1.5     # angles smaller than this are treated as noise
# # SMOOTH_TAU = 0.12      # s: low-pass filter on the measurements (more = calmer but slower)
# # MAX_RATE = 250.0       # steering units per second the wheel command may change

# # KP, KI, KD = 40, 0, 20   
# # I_MAX = 10
# # RIGHT_BIAS = 0.0
# # CT_DEADBAND = 0.07   # offset from lane middle (fraction of half image) that is ignored
# # CAR_HALF_W = 0.22    
# # SAFE_GAP = 0.15      # * lane width
# # BARRIER_GAIN = 60    # steering units of the push when the car is touching a line
# # SIGN = 1             # set to -1 if your simulator steers the other way
# # SIDE = "right"       
# # LANE_OFFSET = [0.0]   # set by the main loop: path shift in lane widths (-1 = the lane to the left)
# # PATH_ERR = [0.0]      # how far the car still is from that path, in lane widths
                     

# # V_MAX, V_MIN = 60, 25      
# # MAX_TRUST = 8              # a line that was not SEEN for more than this many frames is not used to steer
# # HOLD_FRAMES = 25           # no lines seen: keep steering like before for this many frames


# # class PID:
# #     def __init__(self, kp=KP, ki=KI, kd=KD, i_max=I_MAX):
# #         self.kp, self.ki, self.kd, self.i_max = kp, ki, kd, i_max
# #         self.reset()

# #     def reset(self):
# #         self.integral, self.prev_err, self.last_t = 0.0, 0.0, time.monotonic()
# #         self.first = True                  # no derivative on the very first step
# #         self.last_steer, self.lost = 0.0, 0
# #         self.f_angle = self.f_ct = None    # filtered measurements
# #         self.filter_t = self.last_t
# #         LANE_MEM["wb"] = LANE_MEM["wr"] = None
# #         HORIZON_MEM["y"] = None

# #     def smooth(self, angle, ct):
# #         """Low-pass the noisy line measurements. Returns (angle, ct, seconds since last call)."""
# #         now = time.monotonic()
# #         dt = min(max(now - self.filter_t, 0.01), 0.2)
# #         self.filter_t = now
# #         if self.f_angle is None:
# #             self.f_angle, self.f_ct = angle, ct
# #         else:
# #             a = dt / (SMOOTH_TAU + dt)
# #             self.f_angle += a * (angle - self.f_angle)
# #             self.f_ct += a * (ct - self.f_ct)
# #         return self.f_angle, self.f_ct, dt

# #     def step(self, err):
# #         now = time.monotonic()
# #         dt = max(now - self.last_t, 0.01)
# #         self.last_t = now
# #         k = dt / 0.033
# #         d_term = 0.0 if self.first else self.kd * (err - self.prev_err) / dt * 0.033
# #         self.first = False
# #         crossed = err * self.prev_err < 0
# #         self.prev_err = err
# #         i_lim = self.i_max / self.ki if self.ki else 0.0
# #         i_new = max(-i_lim, min(i_lim, self.integral + err * k))
# #         out = self.kp * err + self.ki * i_new + d_term
# #         if abs(out) < 100:                 # anti-windup
# #             self.integral = i_new
# #         if crossed:
# #             self.integral *= 0.5
# #         return out


# # pid = PID()


# # # def keep_right_push(r, image_shape):
# # #     W = image_shape[1]
# # #     wb = LANE_MEM["wb"] if LANE_MEM["wb"] is not None else DEF_WB * W
# # #     cw, safe = CAR_HALF_W * wb, SAFE_GAP * wb
# # #     c, R = r["center"], r["right"]
# # #     push = 0.0
# # #     if R is not None:
# # #         gap = R["xb"] - (W / 2 + cw)
# # #         if gap < safe:
# # #             push -= BARRIER_GAIN * min(1.0, (safe - gap) / safe) ** 2
# # #     if c is not None:
# # #         gap = (W / 2 - cw) - c.get("xbR", c["xb"])
# # #         if gap < safe:
# # #             push += BARRIER_GAIN * min(1.0, (safe - gap) / safe) ** 2
# # #     return push
# # def keep_right_push(r, image_shape):
# #     W = image_shape[1]
# #     y_bot = image_shape[0] - 1
# #     wb = LANE_MEM["wb"] if LANE_MEM["wb"] is not None else DEF_WB * W
# #     cw, safe = CAR_HALF_W * wb, SAFE_GAP * wb
# #     c, R = r["center"], r["right"]
# #     push = 0.0
# #     if R is not None:
# #         Rb = lane_x_at(R, y_bot, image_shape)
# #         gap = Rb - (W / 2 + cw)
# #         if gap < safe:
# #             push -= BARRIER_GAIN * min(1.0, (safe - gap) / safe) ** 2
# #     if c is not None:
# #         cb = lane_x_at(c, y_bot, image_shape)
# #         gap = (W / 2 - cw) - cb
# #         if gap < safe:
# #             push += BARRIER_GAIN * min(1.0, (safe - gap) / safe) ** 2
# #     return push

# # # def turn_angle_deg(r, image_shape):
# # #     W = image_shape[1]
# # #     path = lane_path(r, image_shape)
# # #     vp = lane_vanishing_point(r, image_shape)
# # #     if path is None or vp is None:
# # #         return None
# # #     F = (W / 2) / math.tan(math.radians(HFOV_DEG / 2))          # focal length in pixels
# # #     wb = LANE_MEM["wb"] if LANE_MEM["wb"] is not None else DEF_WB * W
# # #     tb, tr = path
# # #     tb, tr = tb + RIGHT_BIAS * wb, tr + RIGHT_BIAS * LANE_MEM["wr"] if LANE_MEM["wr"] else tr
# # #     if r["right"] is not None:                         # the bias must never push us onto the line
# # #         tb = min(tb, r["right"]["xb"] - (CAR_HALF_W + 0.5 * SAFE_GAP) * wb)
# # #     far = math.degrees(math.atan2(tr - W / 2, F))
# # #     head = math.degrees(math.atan2(vp[0] - (W / 2 + _VP_OFF[0]), F))
# # #     ct = (tb - W / 2) / (W / 2)
# # #     return W_FAR * far + W_HEAD * head, ct
# # def turn_angle_deg(r, image_shape):
# #     W = image_shape[1]
# #     y_bot = image_shape[0] - 1
# #     path = lane_path(r, image_shape)
# #     vp = lane_vanishing_point(r, image_shape)
# #     if path is None or vp is None:
# #         return None
# #     F = (W / 2) / math.tan(math.radians(HFOV_DEG / 2))
# #     wb = LANE_MEM["wb"] if LANE_MEM["wb"] is not None else DEF_WB * W
# #     tb, tr = path
# #     tb, tr = tb + RIGHT_BIAS * wb, tr + RIGHT_BIAS * LANE_MEM["wr"] if LANE_MEM["wr"] else tr
# #     if r["right"] is not None:
# #         Rb = lane_x_at(r["right"], y_bot, image_shape)
# #         tb = min(tb, Rb - (CAR_HALF_W + 0.5 * SAFE_GAP) * wb)
# #     wr = LANE_MEM["wr"] if LANE_MEM["wr"] is not None else DEF_WR * W
# #     tb, tr = tb + LANE_OFFSET[0] * wb, tr + LANE_OFFSET[0] * wr     # obstacle: move the whole path over
# #     PATH_ERR[0] = (tb - W / 2) / wb
# #     far = math.degrees(math.atan2(tr - W / 2, F))
# #     head = math.degrees(math.atan2(vp[0] - (W / 2 + _VP_OFF[0]), F))
# #     ct = (tb - W / 2) / (W / 2)
# #     return W_FAR * far + W_HEAD * head, ct

# # def angle_to_steer(angle_deg):
# #     """Degrees -> steering units: gentle near zero, stronger for big angles, no jumps."""
# #     a = math.copysign(max(0.0, abs(angle_deg) - DEADBAND_DEG), angle_deg)
# #     base = a / MAX_STEER_DEG * 100.0
# #     return K_ANG * base * (1.0 + BOOST * min(1.0, abs(a) / MAX_STEER_DEG))


# # _VP_OFF = [VP_X_OFFSET]     # (mirrored for the left side)
# # _LAST_SIDE = [SIDE]


# # # def _mirror(r, W):
# # #     """Mirror image of the lines: left <-> right, x -> W - x.  Driving on the LEFT side of the
# # #     road is driving on the right side of the mirrored road; the steering is mirrored back."""
# # #     def m(l):
# # #         if l is None:
# # #             return None
# # #         o = dict(l, xb=W - l["xb"], xr=W - l["xr"])
# # #         if "xbL" in l:
# # #             o["xbR"], o["xrR"] = W - l["xbL"], W - l["xrL"]
# # #         elif "xbR" in l:
# # #             o["xbR"], o["xrR"] = W - l["xb"], W - l["xr"]
# # #         return o
# # #     out = dict(r)
# # #     out["left"], out["right"], out["center"] = m(r["right"]), m(r["left"]), m(r["center"])
# # #     return out
# # def _mirror(r, W):
# #     def m(l):
# #         if l is None:
# #             return None
# #         coef = np.array(l["coef"], float)
# #         coef = -coef
# #         coef[-1] += W
# #         return dict(l, coef=coef)
# #     out = dict(r)
# #     out["left"], out["right"], out["center"] = m(r["right"]), m(r["left"]), m(r["center"])
# #     return out

# # def _trusted(r):
# #     """Remembered lines are only good for a short time: after MAX_TRUST frames without being seen
# #     a line is ignored (the lane width that was measured before replaces it)."""
# #     out = dict(r)
# #     for n in ("left", "center", "right"):
# #         if out.get(n) is not None and out[n].get("miss", 0) > MAX_TRUST:
# #             out[n] = None
# #     return out


# # def _find_steer_right(r, image):
# #     e = turn_angle_deg(r, image.shape)
# #     if e is None:                                      # lines lost: keep the last steering, fade out
# #         pid.lost += 1
# #         pid.integral = 0.0
# #         f = max(0.0, 1.0 - pid.lost / HOLD_FRAMES)
# #         return SIGN * pid.last_steer * f
# #     pid.lost = 0
# #     angle, ct, dt = pid.smooth(*e)
# #     ct = math.copysign(max(0.0, abs(ct) - CT_DEADBAND), ct)
# #     steer = angle_to_steer(angle) + pid.step(ct)
# #     step = MAX_RATE * dt
# #     steer = max(pid.last_steer - step, min(pid.last_steer + step, steer))
# #     steer = max(-100, min(100, steer))
# #     pid.last_steer = steer
# #     return SIGN * steer


# # def find_speed(steer):
# #     """Slow down while turning, otherwise the car can not make the turn."""
# #     return V_MAX - (V_MAX - V_MIN) * min(1.0, abs(steer) / 100.0)


# # ---------- add to steering.py ----------
# def lane_x_at(lane, y, image_shape):
#     """
#     Get the x-coordinate of a lane at a specified image row.

#     Supports:
#       - New quadratic representation: coef = [a, b, c]
#       - Old representation: xb / xbR

#     Quadratic model:
#         x = a*t^2 + b*t + c
#         t = y / (height - 1)
#     """
#     if lane is None:
#         return None

#     h, w = image_shape[:2]

#     coef = lane.get("coef")

#     if coef is not None:
#         t = float(y) / max(h - 1, 1)
#         return float(np.polyval(coef, t))

#     # Backward compatibility with the old detector
#     if "xbR" in lane:
#         return float(lane["xbR"])

#     if "xb" in lane:
#         return float(lane["xb"])

#     return None

# def set_speed_schedule(speed):
#     global K_ANG, W_FAR, W_HEAD, DEADBAND_DEG, SMOOTH_TAU, BOOST
#     global BARRIER_GAIN, SAFE_GAP, MAX_RATE

#     spd = max(20.0, min(80.0, float(speed)))
#     t = max(0.0, min(1.0, (spd - 20.0) / 40.0))

#     # ---- keep the anti-lag / look-ahead improvements (these do NOT over-steer)
#     SMOOTH_TAU   = 0.12 - 0.06 * t       # 0.12 -> 0.06   less latency
#     W_FAR        = 0.60 + 0.15 * t       # 0.60 -> 0.75   aim a bit further ahead
#     W_HEAD = 0.40 + 0.15 * t  
#     DEADBAND_DEG = 1.50 - 0.50 * t       # 1.50 -> 1.00
#     SAFE_GAP     = 0.15 + 0.05 * t       # 0.15 -> 0.20

#     # ---- REVERSE the aggressive gains (these are what caused "turns too much")
#     K_ANG        = 0.80 - 0.30 * t       # 0.80 -> 0.50   LESS angular gain at speed
#     BOOST        = 1.00 -  0.60  * t       # 1.00 -> 0.00   kill the large-angle boost
#     BARRIER_GAIN = 60.0 - 20.0 * t       # 60   -> 40     softer push off the line
#     MAX_RATE     = 250.0 + 100.0 * t     # 250  -> 350    moderate slew (was 750)

#     # PID: keep D for damping, dial P back
#     pid.kp       = 24.0 - 8.0 * t        # 24 -> 16
#     pid.kd       = 25.0 + 20.0 * t       # 25 -> 45   more damping = less overshoot

#     # ---- normal lane driving (no obstacle): react without delay and damp with the car's heading.
#     # This stops the ping-pong between the centre line and the right line.  While passing an
#     # obstacle (LANE_OFFSET != 0) the values above stay as they were.
#     if abs(LANE_OFFSET[0]) < 0.02:
#         W_FAR, W_HEAD = 0.40, 0.80       # less "aim far ahead", more "drive parallel to the lines"
#         SMOOTH_TAU    = 0.02             # s: almost no filter delay
#         MAX_RATE      = 600.0            # the wheel may follow quickly

# def find_steer(r, image, side=None, speed=None):
#     if speed is not None:
#         set_speed_schedule(speed)
#     side = SIDE if side is None else side
#     # ---- rest of the original find_steer unchanged ----
#     if side != _LAST_SIDE[0]:
#         _LAST_SIDE[0] = side
#         pid.reset()
#     flip = -1.0 if side == "left" else 1.0
#     r = _trusted(r)
#     if side == "left":
#         r = _mirror(r, image.shape[1])
#     _VP_OFF[0] = flip * VP_X_OFFSET
#     out = _find_steer_right(r, image)
#     return flip * out

# import time
# import numpy as np

# LANE_MEM = {"wb": None, "wr": None}
# HORIZON_MEM = {"y": None}
# DEF_WB, DEF_WR = 1.0, 0.6  # lane width (fraction of image width) before both lines were seen
# VP_X_OFFSET = 0.0     # pixels: x of the vanishing point when the car drives straight (0 = image centre)


# def lane_path(r, frame_shape, margin_frac=0.30, ref_frac=0.30):
#     """Middle of the RIGHT lane at the bottom row (tb) and at the reference row (tr)."""
#     # W = frame_shape[1]
#     c, R, L = r["center"], r["right"], r["left"]
#     # cb = None if c is None else c.get("xbR", c["xb"])
#     # cb = lane_x_at(c, frame_shape[0] - 1, frame_shape)
#     # cr = None if c is None else c.get("xrR", c["xr"])
#     # Rb = None if R is None else R["xb"]; Rr = None if R is None else R["xr"]
#     # Lb = None if L is None else L["xb"]; Lr = None if L is None else L["xr"]
#     h, w = frame_shape[:2]
#     W = w
#     y_bot = h - 1
#     y_ref = int(y_bot - ref_frac * h)

#     c, R, L = r["center"], r["right"], r["left"]

#     cb = lane_x_at(c, y_bot, frame_shape)
#     cr = lane_x_at(c, y_ref, frame_shape)
#     Rb = lane_x_at(R, y_bot, frame_shape)
#     Rr = lane_x_at(R, y_ref, frame_shape)
#     Lb = lane_x_at(L, y_bot, frame_shape)
#     Lr = lane_x_at(L, y_ref, frame_shape)
#     wb_new = wr_new = None
#     if cb is not None and Rb is not None and Rb - cb > 0.10 * W:
#         wb_new, wr_new = Rb - cb, Rr - cr
#     elif Lb is not None and Rb is not None and Rb - Lb > 0.20 * W:
#         wb_new, wr_new = (Rb - Lb) / 2, (Rr - Lr) / 2
#     if wb_new is not None and wr_new > 0:
#         for k, v in (("wb", wb_new), ("wr", wr_new)):
#             LANE_MEM[k] = v if LANE_MEM[k] is None else 0.9 * LANE_MEM[k] + 0.1 * v
#     wb = LANE_MEM["wb"] if LANE_MEM["wb"] is not None else DEF_WB * W
#     wr = LANE_MEM["wr"] if LANE_MEM["wr"] is not None else DEF_WR * W
#     if cb is not None and Rb is not None:
#         tb, tr = (cb + Rb) / 2, (cr + Rr) / 2
#     elif Lb is not None and Rb is not None:
#         tb, tr = Rb - (Rb - Lb) / 4, Rr - (Rr - Lr) / 4
#     elif Rb is not None:
#         tb, tr = Rb - wb / 2, Rr - wr / 2
#     elif cb is not None:
#         tb, tr = cb + wb / 2, cr + wr / 2
#     elif Lb is not None:
#         tb, tr = Lb + 1.5 * wb, Lr + 1.5 * wr
#     else:
#         return None
#     if Rb is not None:
#         tb, tr = min(tb, Rb - margin_frac * wb), min(tr, Rr - margin_frac * wr)
#     if cb is not None:
#         tb, tr = max(tb, cb + margin_frac * wb), max(tr, cr + margin_frac * wr)
#     return tb, tr


# # def _slope(l, r):
# #     """dx per row (rows grow downwards) of a line given by xb (bottom row) and xr (reference row)."""
# #     return (l["xr"] - l["xb"]) / (r["y_ref"] - r["y_bot"])
# def _slope(l, frame_shape, ref_frac=0.30):
#     h = frame_shape[0]
#     y_bot = h - 1
#     y_ref = int(y_bot - ref_frac * h)
#     xb = lane_x_at(l, y_bot, frame_shape)
#     xr = lane_x_at(l, y_ref, frame_shape)
#     return (xr - xb) / (y_ref - y_bot)

# def lane_vanishing_point(r, frame_shape, horizon_default=0.5):
#     h, W = frame_shape[:2]
#     y_bot = h - 1
#     y_ref = int(y_bot - 0.30 * h)
#     lines = [(r[n], wt) for n, wt in
#              (("right", 1.0), ("center", 1.0), ("left", 0.3))
#              if r[n] is not None]
#     if not lines:
#         return None
#     yb = y_bot

#     # learn horizon from the intersection of two lines
#     if len(lines) >= 2:
#         a, b = lines[0][0], lines[1][0]
#         xa_b = lane_x_at(a, y_bot, frame_shape)
#         xb_b = lane_x_at(b, y_bot, frame_shape)
#         sa = _slope(a, frame_shape)
#         sb = _slope(b, frame_shape)
#         if abs(sa - sb) > 1e-3:
#             y = yb + (xb_b - xa_b) / (sa - sb)
#             if 0.25 * h < y < 0.70 * h:
#                 HORIZON_MEM["y"] = (y if HORIZON_MEM["y"] is None
#                                     else 0.95 * HORIZON_MEM["y"] + 0.05 * y)

#     yh = HORIZON_MEM["y"] if HORIZON_MEM["y"] is not None else horizon_default * h
#     num = 0.0
#     for l, wt in lines:
#         xb = lane_x_at(l, y_bot, frame_shape)
#         s = _slope(l, frame_shape)
#         num += wt * (xb + s * (yh - yb))
#     return num / sum(wt for _, wt in lines), yh
# # def lane_vanishing_point(r, frame_shape, horizon_default=0.5):
# #     """Where the lane lines meet on the horizon.
# #     Lines parallel to the car's direction meet exactly at (W/2, horizon), so
# #     (vp_x - W/2) is the heading error of the car relative to the lane.
# #     Returns (vp_x, horizon_y) or None.  Uses right + centre mostly, left only a little."""
# #     h, W = frame_shape[:2]
# #     lines = [(r[n], wt) for n, wt in (("right", 1.0), ("center", 1.0), ("left", 0.3)) if r[n] is not None]
# #     if not lines:
# #         return None
# #     yb = r["y_bot"]
# #     # learn the horizon row from the intersection of two lines (slowly, plausible values only)
# #     if len(lines) >= 2:
# #         (a, _), (b, _) = lines[0], lines[1]
# #         sa, sb = _slope(a, r), _slope(b, r)
# #         if abs(sa - sb) > 1e-3:
# #             y = yb + (b["xb"] - a["xb"]) / (sa - sb)
# #             if 0.25 * h < y < 0.70 * h:
# #                 HORIZON_MEM["y"] = y if HORIZON_MEM["y"] is None else 0.95 * HORIZON_MEM["y"] + 0.05 * y
# #     yh = HORIZON_MEM["y"] if HORIZON_MEM["y"] is not None else horizon_default * h
# #     num = sum(wt * (l["xb"] + _slope(l, r) * (yh - yb)) for l, wt in lines)
# #     return num / sum(wt for _, wt in lines), yh


# import math

# HFOV_DEG = 90.0        # horizontal field of view of the car camera (set the real value!)
# MAX_STEER_DEG = 30.0   # wheel angle that gives steer = 100 in your simulator
# K_ANG = 0.8            # steering gain (raise it if the car under-steers in corners, lower it if it weaves)
# W_FAR, W_HEAD = 0.6, 0.4   # mix: where the lane is going far ahead / how the lane is rotated now
# BOOST = 1.0            # extra gain for big angles (1.0 = up to double gain at 30 deg)
# DEADBAND_DEG = 1.5     # angles smaller than this are treated as noise
# SMOOTH_TAU = 0.12      # s: low-pass filter on the measurements (more = calmer but slower)
# MAX_RATE = 250.0       # steering units per second the wheel command may change

# KP, KI, KD = 40, 0, 20   
# I_MAX = 10
# RIGHT_BIAS = 0.0
# CT_DEADBAND = 0.07   # offset from lane middle (fraction of half image) that is ignored
# CAR_HALF_W = 0.22    
# SAFE_GAP = 0.15      # * lane width
# BARRIER_GAIN = 60    # steering units of the push when the car is touching a line
# SIGN = 1             # set to -1 if your simulator steers the other way
# SIDE = "right"       
# LANE_OFFSET = [0.0]   # set by the main loop: path shift in lane widths (-1 = the lane to the left)
# PATH_ERR = [0.0]      # how far the car still is from that path, in lane widths
                     

# V_MAX, V_MIN = 60, 25      
# MAX_TRUST = 8              # a line that was not SEEN for more than this many frames is not used to steer
# HOLD_FRAMES = 25           # no lines seen: keep steering like before for this many frames


# class PID:
#     def __init__(self, kp=KP, ki=KI, kd=KD, i_max=I_MAX):
#         self.kp, self.ki, self.kd, self.i_max = kp, ki, kd, i_max
#         self.reset()

#     def reset(self):
#         self.integral, self.prev_err, self.last_t = 0.0, 0.0, time.monotonic()
#         self.first = True                  # no derivative on the very first step
#         self.last_steer, self.lost = 0.0, 0
#         self.f_angle = self.f_ct = None    # filtered measurements
#         self.filter_t = self.last_t
#         LANE_MEM["wb"] = LANE_MEM["wr"] = None
#         HORIZON_MEM["y"] = None

#     def smooth(self, angle, ct):
#         """Low-pass the noisy line measurements. Returns (angle, ct, seconds since last call)."""
#         now = time.monotonic()
#         dt = min(max(now - self.filter_t, 0.01), 0.2)
#         self.filter_t = now
#         if self.f_angle is None:
#             self.f_angle, self.f_ct = angle, ct
#         else:
#             a = dt / (SMOOTH_TAU + dt)
#             self.f_angle += a * (angle - self.f_angle)
#             self.f_ct += a * (ct - self.f_ct)
#         return self.f_angle, self.f_ct, dt

#     def step(self, err):
#         now = time.monotonic()
#         dt = max(now - self.last_t, 0.01)
#         self.last_t = now
#         k = dt / 0.033
#         d_term = 0.0 if self.first else self.kd * (err - self.prev_err) / dt * 0.033
#         self.first = False
#         crossed = err * self.prev_err < 0
#         self.prev_err = err
#         i_lim = self.i_max / self.ki if self.ki else 0.0
#         i_new = max(-i_lim, min(i_lim, self.integral + err * k))
#         out = self.kp * err + self.ki * i_new + d_term
#         if abs(out) < 100:                 # anti-windup
#             self.integral = i_new
#         if crossed:
#             self.integral *= 0.5
#         return out


# pid = PID()


# # def keep_right_push(r, image_shape):
# #     W = image_shape[1]
# #     wb = LANE_MEM["wb"] if LANE_MEM["wb"] is not None else DEF_WB * W
# #     cw, safe = CAR_HALF_W * wb, SAFE_GAP * wb
# #     c, R = r["center"], r["right"]
# #     push = 0.0
# #     if R is not None:
# #         gap = R["xb"] - (W / 2 + cw)
# #         if gap < safe:
# #             push -= BARRIER_GAIN * min(1.0, (safe - gap) / safe) ** 2
# #     if c is not None:
# #         gap = (W / 2 - cw) - c.get("xbR", c["xb"])
# #         if gap < safe:
# #             push += BARRIER_GAIN * min(1.0, (safe - gap) / safe) ** 2
# #     return push
# def keep_right_push(r, image_shape):
#     W = image_shape[1]
#     y_bot = image_shape[0] - 1
#     wb = LANE_MEM["wb"] if LANE_MEM["wb"] is not None else DEF_WB * W
#     cw, safe = CAR_HALF_W * wb, SAFE_GAP * wb
#     c, R = r["center"], r["right"]
#     push = 0.0
#     if R is not None:
#         Rb = lane_x_at(R, y_bot, image_shape)
#         gap = Rb - (W / 2 + cw)
#         if gap < safe:
#             push -= BARRIER_GAIN * min(1.0, (safe - gap) / safe) ** 2
#     if c is not None:
#         cb = lane_x_at(c, y_bot, image_shape)
#         gap = (W / 2 - cw) - cb
#         if gap < safe:
#             push += BARRIER_GAIN * min(1.0, (safe - gap) / safe) ** 2
#     return push

# # def turn_angle_deg(r, image_shape):
# #     W = image_shape[1]
# #     path = lane_path(r, image_shape)
# #     vp = lane_vanishing_point(r, image_shape)
# #     if path is None or vp is None:
# #         return None
# #     F = (W / 2) / math.tan(math.radians(HFOV_DEG / 2))          # focal length in pixels
# #     wb = LANE_MEM["wb"] if LANE_MEM["wb"] is not None else DEF_WB * W
# #     tb, tr = path
# #     tb, tr = tb + RIGHT_BIAS * wb, tr + RIGHT_BIAS * LANE_MEM["wr"] if LANE_MEM["wr"] else tr
# #     if r["right"] is not None:                         # the bias must never push us onto the line
# #         tb = min(tb, r["right"]["xb"] - (CAR_HALF_W + 0.5 * SAFE_GAP) * wb)
# #     far = math.degrees(math.atan2(tr - W / 2, F))
# #     head = math.degrees(math.atan2(vp[0] - (W / 2 + _VP_OFF[0]), F))
# #     ct = (tb - W / 2) / (W / 2)
# #     return W_FAR * far + W_HEAD * head, ct
# def turn_angle_deg(r, image_shape):
#     W = image_shape[1]
#     y_bot = image_shape[0] - 1
#     path = lane_path(r, image_shape)
#     vp = lane_vanishing_point(r, image_shape)
#     if path is None or vp is None:
#         return None
#     F = (W / 2) / math.tan(math.radians(HFOV_DEG / 2))
#     wb = LANE_MEM["wb"] if LANE_MEM["wb"] is not None else DEF_WB * W
#     tb, tr = path
#     tb, tr = tb + RIGHT_BIAS * wb, tr + RIGHT_BIAS * LANE_MEM["wr"] if LANE_MEM["wr"] else tr
#     if r["right"] is not None:
#         Rb = lane_x_at(r["right"], y_bot, image_shape)
#         tb = min(tb, Rb - (CAR_HALF_W + 0.5 * SAFE_GAP) * wb)
#     wr = LANE_MEM["wr"] if LANE_MEM["wr"] is not None else DEF_WR * W
#     tb, tr = tb + LANE_OFFSET[0] * wb, tr + LANE_OFFSET[0] * wr     # obstacle: move the whole path over
#     PATH_ERR[0] = (tb - W / 2) / wb
#     far = math.degrees(math.atan2(tr - W / 2, F))
#     head = math.degrees(math.atan2(vp[0] - (W / 2 + _VP_OFF[0]), F))
#     ct = (tb - W / 2) / (W / 2)
#     return W_FAR * far + W_HEAD * head, ct

# def angle_to_steer(angle_deg):
#     """Degrees -> steering units: gentle near zero, stronger for big angles, no jumps."""
#     a = math.copysign(max(0.0, abs(angle_deg) - DEADBAND_DEG), angle_deg)
#     base = a / MAX_STEER_DEG * 100.0
#     return K_ANG * base * (1.0 + BOOST * min(1.0, abs(a) / MAX_STEER_DEG))


# _VP_OFF = [VP_X_OFFSET]     # (mirrored for the left side)
# _LAST_SIDE = [SIDE]


# # def _mirror(r, W):
# #     """Mirror image of the lines: left <-> right, x -> W - x.  Driving on the LEFT side of the
# #     road is driving on the right side of the mirrored road; the steering is mirrored back."""
# #     def m(l):
# #         if l is None:
# #             return None
# #         o = dict(l, xb=W - l["xb"], xr=W - l["xr"])
# #         if "xbL" in l:
# #             o["xbR"], o["xrR"] = W - l["xbL"], W - l["xrL"]
# #         elif "xbR" in l:
# #             o["xbR"], o["xrR"] = W - l["xb"], W - l["xr"]
# #         return o
# #     out = dict(r)
# #     out["left"], out["right"], out["center"] = m(r["right"]), m(r["left"]), m(r["center"])
# #     return out
# def _mirror(r, W):
#     def m(l):
#         if l is None:
#             return None
#         coef = np.array(l["coef"], float)
#         coef = -coef
#         coef[-1] += W
#         return dict(l, coef=coef)
#     out = dict(r)
#     out["left"], out["right"], out["center"] = m(r["right"]), m(r["left"]), m(r["center"])
#     return out

# def _trusted(r):
#     """Remembered lines are only good for a short time: after MAX_TRUST frames without being seen
#     a line is ignored (the lane width that was measured before replaces it)."""
#     out = dict(r)
#     for n in ("left", "center", "right"):
#         if out.get(n) is not None and out[n].get("miss", 0) > MAX_TRUST:
#             out[n] = None
#     return out


# def _find_steer_right(r, image):
#     e = turn_angle_deg(r, image.shape)
#     if e is None:                                      # lines lost: keep the last steering, fade out
#         pid.lost += 1
#         pid.integral = 0.0
#         f = max(0.0, 1.0 - pid.lost / HOLD_FRAMES)
#         return SIGN * pid.last_steer * f
#     pid.lost = 0
#     angle, ct, dt = pid.smooth(*e)
#     ct = math.copysign(max(0.0, abs(ct) - CT_DEADBAND), ct)
#     steer = angle_to_steer(angle) + pid.step(ct)
#     step = MAX_RATE * dt
#     steer = max(pid.last_steer - step, min(pid.last_steer + step, steer))
#     steer = max(-100, min(100, steer))
#     pid.last_steer = steer
#     return SIGN * steer


# def find_speed(steer):
#     """Slow down while turning, otherwise the car can not make the turn."""
#     return V_MAX - (V_MAX - V_MIN) * min(1.0, abs(steer) / 100.0)

# ---------- add to steering.py ----------
def lane_x_at(lane, y, image_shape):
    """
    Get the x-coordinate of a lane at a specified image row.

    Supports:
      - New quadratic representation: coef = [a, b, c]
      - Old representation: xb / xbR

    Quadratic model:
        x = a*t^2 + b*t + c
        t = y / (height - 1)
    """
    if lane is None:
        return None

    h, w = image_shape[:2]

    coef = lane.get("coef")

    if coef is not None:
        t = float(y) / max(h - 1, 1)
        return float(np.polyval(coef, t))

    # Backward compatibility with the old detector
    if "xbR" in lane:
        return float(lane["xbR"])

    if "xb" in lane:
        return float(lane["xb"])

    return None

def set_speed_schedule(speed):
    global K_ANG, W_FAR, W_HEAD, DEADBAND_DEG, SMOOTH_TAU, BOOST
    global BARRIER_GAIN, SAFE_GAP, MAX_RATE

    spd = max(20.0, min(80.0, float(speed)))
    t = max(0.0, min(1.0, (spd - 20.0) / 40.0))

    # ---- keep the anti-lag / look-ahead improvements (these do NOT over-steer)
    SMOOTH_TAU   = 0.12 - 0.06 * t       # 0.12 -> 0.06   less latency
    W_FAR        = 0.60 + 0.15 * t       # 0.60 -> 0.75   aim a bit further ahead
    W_HEAD = 0.40 + 0.15 * t  
    DEADBAND_DEG = 1.50 - 0.50 * t       # 1.50 -> 1.00
    SAFE_GAP     = 0.15 + 0.05 * t       # 0.15 -> 0.20

    # ---- REVERSE the aggressive gains (these are what caused "turns too much")
    K_ANG        = 0.80 - 0.30 * t       # 0.80 -> 0.50   LESS angular gain at speed
    BOOST        = 1.00 -  0.60  * t       # 1.00 -> 0.00   kill the large-angle boost
    BARRIER_GAIN = 60.0 - 20.0 * t       # 60   -> 40     softer push off the line
    MAX_RATE     = 250.0 + 100.0 * t     # 250  -> 350    moderate slew (was 750)

    # PID: keep D for damping, dial P back
    pid.kp       = 24.0 - 8.0 * t        # 24 -> 16
    pid.kd       = 25.0 + 20.0 * t       # 25 -> 45   more damping = less overshoot

    # ---- normal lane driving (no obstacle): react without delay and damp with the car's heading.
    # This stops the ping-pong between the centre line and the right line.  While passing an
    # obstacle (LANE_OFFSET != 0) the values above stay as they were.
    if abs(LANE_OFFSET[0]) < 0.02:
        W_FAR, W_HEAD = 0.40, 0.80       # less "aim far ahead", more "drive parallel to the lines"
        SMOOTH_TAU    = 0.02             # s: almost no filter delay
        MAX_RATE      = 600.0            # the wheel may follow quickly

# ---------- normal lane driving: aim at ONE point in the middle of the lane ----------
USE_AIM = True        # False = go back to the previous steering method
AIM_ROW = 0.56        # image row aimed at (smaller = farther = calmer, but cuts curves more)
AIM_HORIZON = 0.33    # horizon row / image height
AIM_GAIN = 2.6        # steering units per degree (lower it if it still weaves)
AIM_BOOST = 0.06      # extra gain for big angles (sharp bends)
AIM_FREE = 0.8        # degrees that are ignored (no tiny corrections)
AIM_GAP = 1.4         # lane width / (row - horizon), used when one line is missing


def _aim(r, image):
    """Steer (-100..100) toward the lane middle far ahead, or None if no line is usable."""
    h, w = image.shape[:2]
    y = AIM_ROW * (h - 1)
    c, e = r.get("center"), r.get("right")
    c = None if c is None or c.get("miss", 0) > MAX_TRUST else lane_x_at(c, y, image.shape)
    e = None if e is None or e.get("miss", 0) > MAX_TRUST else lane_x_at(e, y, image.shape)
    width = AIM_GAP * (y - AIM_HORIZON * h)
    if c is not None and e is not None and 0.6 * width < e - c < 1.6 * width:
        x = (c + e) / 2
    elif c is not None:
        x = c + width / 2
    elif e is not None:
        x = e - width / 2
    else:
        return None
    angle = math.degrees(math.atan2(x - w / 2, w / 2))
    angle = math.copysign(max(0.0, abs(angle) - AIM_FREE), angle)
    return max(-100.0, min(100.0, AIM_GAIN * angle * (1.0 + AIM_BOOST * abs(angle))))


def find_steer(r, image, side=None, speed=None):
    if speed is not None:
        set_speed_schedule(speed)
    side = SIDE if side is None else side
    # ---- rest of the original find_steer unchanged ----
    if side != _LAST_SIDE[0]:
        _LAST_SIDE[0] = side
        pid.reset()
    flip = -1.0 if side == "left" else 1.0
    r = _trusted(r)
    if side == "left":
        r = _mirror(r, image.shape[1])
    _VP_OFF[0] = flip * VP_X_OFFSET
    if USE_AIM and side == "right" and abs(LANE_OFFSET[0]) < 0.02:     # normal driving (passing keeps the old way)
        out = _aim(r, image)
        if out is not None:
            pid.last_steer, pid.lost = out, 0
            pid.f_angle = pid.f_ct = None
            return SIGN * out
    out = _find_steer_right(r, image)
    return flip * out

import time
import numpy as np

LANE_MEM = {"wb": None, "wr": None}
HORIZON_MEM = {"y": None}
DEF_WB, DEF_WR = 1.0, 0.6  # lane width (fraction of image width) before both lines were seen
VP_X_OFFSET = 0.0     # pixels: x of the vanishing point when the car drives straight (0 = image centre)


def lane_path(r, frame_shape, margin_frac=0.30, ref_frac=0.30):
    """Middle of the RIGHT lane at the bottom row (tb) and at the reference row (tr)."""
    # W = frame_shape[1]
    c, R, L = r["center"], r["right"], r["left"]
    # cb = None if c is None else c.get("xbR", c["xb"])
    # cb = lane_x_at(c, frame_shape[0] - 1, frame_shape)
    # cr = None if c is None else c.get("xrR", c["xr"])
    # Rb = None if R is None else R["xb"]; Rr = None if R is None else R["xr"]
    # Lb = None if L is None else L["xb"]; Lr = None if L is None else L["xr"]
    h, w = frame_shape[:2]
    W = w
    y_bot = h - 1
    y_ref = int(y_bot - ref_frac * h)

    c, R, L = r["center"], r["right"], r["left"]

    cb = lane_x_at(c, y_bot, frame_shape)
    cr = lane_x_at(c, y_ref, frame_shape)
    Rb = lane_x_at(R, y_bot, frame_shape)
    Rr = lane_x_at(R, y_ref, frame_shape)
    Lb = lane_x_at(L, y_bot, frame_shape)
    Lr = lane_x_at(L, y_ref, frame_shape)
    wb_new = wr_new = None
    if cb is not None and Rb is not None and Rb - cb > 0.10 * W:
        wb_new, wr_new = Rb - cb, Rr - cr
    elif Lb is not None and Rb is not None and Rb - Lb > 0.20 * W:
        wb_new, wr_new = (Rb - Lb) / 2, (Rr - Lr) / 2
    if wb_new is not None and wr_new > 0:
        for k, v in (("wb", wb_new), ("wr", wr_new)):
            LANE_MEM[k] = v if LANE_MEM[k] is None else 0.9 * LANE_MEM[k] + 0.1 * v
    wb = LANE_MEM["wb"] if LANE_MEM["wb"] is not None else DEF_WB * W
    wr = LANE_MEM["wr"] if LANE_MEM["wr"] is not None else DEF_WR * W
    if cb is not None and Rb is not None:
        tb, tr = (cb + Rb) / 2, (cr + Rr) / 2
    elif Lb is not None and Rb is not None:
        tb, tr = Rb - (Rb - Lb) / 4, Rr - (Rr - Lr) / 4
    elif Rb is not None:
        tb, tr = Rb - wb / 2, Rr - wr / 2
    elif cb is not None:
        tb, tr = cb + wb / 2, cr + wr / 2
    elif Lb is not None:
        tb, tr = Lb + 1.5 * wb, Lr + 1.5 * wr
    else:
        return None
    if Rb is not None:
        tb, tr = min(tb, Rb - margin_frac * wb), min(tr, Rr - margin_frac * wr)
    if cb is not None:
        tb, tr = max(tb, cb + margin_frac * wb), max(tr, cr + margin_frac * wr)
    return tb, tr


# def _slope(l, r):
#     """dx per row (rows grow downwards) of a line given by xb (bottom row) and xr (reference row)."""
#     return (l["xr"] - l["xb"]) / (r["y_ref"] - r["y_bot"])
def _slope(l, frame_shape, ref_frac=0.30):
    h = frame_shape[0]
    y_bot = h - 1
    y_ref = int(y_bot - ref_frac * h)
    xb = lane_x_at(l, y_bot, frame_shape)
    xr = lane_x_at(l, y_ref, frame_shape)
    return (xr - xb) / (y_ref - y_bot)

def lane_vanishing_point(r, frame_shape, horizon_default=0.5):
    h, W = frame_shape[:2]
    y_bot = h - 1
    y_ref = int(y_bot - 0.30 * h)
    lines = [(r[n], wt) for n, wt in
             (("right", 1.0), ("center", 1.0), ("left", 0.3))
             if r[n] is not None]
    if not lines:
        return None
    yb = y_bot

    # learn horizon from the intersection of two lines
    if len(lines) >= 2:
        a, b = lines[0][0], lines[1][0]
        xa_b = lane_x_at(a, y_bot, frame_shape)
        xb_b = lane_x_at(b, y_bot, frame_shape)
        sa = _slope(a, frame_shape)
        sb = _slope(b, frame_shape)
        if abs(sa - sb) > 1e-3:
            y = yb + (xb_b - xa_b) / (sa - sb)
            if 0.25 * h < y < 0.70 * h:
                HORIZON_MEM["y"] = (y if HORIZON_MEM["y"] is None
                                    else 0.95 * HORIZON_MEM["y"] + 0.05 * y)

    yh = HORIZON_MEM["y"] if HORIZON_MEM["y"] is not None else horizon_default * h
    num = 0.0
    for l, wt in lines:
        xb = lane_x_at(l, y_bot, frame_shape)
        s = _slope(l, frame_shape)
        num += wt * (xb + s * (yh - yb))
    return num / sum(wt for _, wt in lines), yh
# def lane_vanishing_point(r, frame_shape, horizon_default=0.5):
#     """Where the lane lines meet on the horizon.
#     Lines parallel to the car's direction meet exactly at (W/2, horizon), so
#     (vp_x - W/2) is the heading error of the car relative to the lane.
#     Returns (vp_x, horizon_y) or None.  Uses right + centre mostly, left only a little."""
#     h, W = frame_shape[:2]
#     lines = [(r[n], wt) for n, wt in (("right", 1.0), ("center", 1.0), ("left", 0.3)) if r[n] is not None]
#     if not lines:
#         return None
#     yb = r["y_bot"]
#     # learn the horizon row from the intersection of two lines (slowly, plausible values only)
#     if len(lines) >= 2:
#         (a, _), (b, _) = lines[0], lines[1]
#         sa, sb = _slope(a, r), _slope(b, r)
#         if abs(sa - sb) > 1e-3:
#             y = yb + (b["xb"] - a["xb"]) / (sa - sb)
#             if 0.25 * h < y < 0.70 * h:
#                 HORIZON_MEM["y"] = y if HORIZON_MEM["y"] is None else 0.95 * HORIZON_MEM["y"] + 0.05 * y
#     yh = HORIZON_MEM["y"] if HORIZON_MEM["y"] is not None else horizon_default * h
#     num = sum(wt * (l["xb"] + _slope(l, r) * (yh - yb)) for l, wt in lines)
#     return num / sum(wt for _, wt in lines), yh


import math

HFOV_DEG = 90.0        # horizontal field of view of the car camera (set the real value!)
MAX_STEER_DEG = 30.0   # wheel angle that gives steer = 100 in your simulator
K_ANG = 0.8            # steering gain (raise it if the car under-steers in corners, lower it if it weaves)
W_FAR, W_HEAD = 0.6, 0.4   # mix: where the lane is going far ahead / how the lane is rotated now
BOOST = 1.0            # extra gain for big angles (1.0 = up to double gain at 30 deg)
DEADBAND_DEG = 1.5     # angles smaller than this are treated as noise
SMOOTH_TAU = 0.12      # s: low-pass filter on the measurements (more = calmer but slower)
MAX_RATE = 250.0       # steering units per second the wheel command may change

KP, KI, KD = 40, 0, 20   
I_MAX = 10
RIGHT_BIAS = 0.0
CT_DEADBAND = 0.07   # offset from lane middle (fraction of half image) that is ignored
CAR_HALF_W = 0.22    
SAFE_GAP = 0.15      # * lane width
BARRIER_GAIN = 60    # steering units of the push when the car is touching a line
SIGN = 1             # set to -1 if your simulator steers the other way
SIDE = "right"       
LANE_OFFSET = [0.0]   # set by the main loop: path shift in lane widths (-1 = the lane to the left)
PATH_ERR = [0.0]      # how far the car still is from that path, in lane widths
                     

V_MAX, V_MIN = 60, 25      
MAX_TRUST = 8              # a line that was not SEEN for more than this many frames is not used to steer
HOLD_FRAMES = 25           # no lines seen: keep steering like before for this many frames


class PID:
    def __init__(self, kp=KP, ki=KI, kd=KD, i_max=I_MAX):
        self.kp, self.ki, self.kd, self.i_max = kp, ki, kd, i_max
        self.reset()

    def reset(self):
        self.integral, self.prev_err, self.last_t = 0.0, 0.0, time.monotonic()
        self.first = True                  # no derivative on the very first step
        self.last_steer, self.lost = 0.0, 0
        self.f_angle = self.f_ct = None    # filtered measurements
        self.filter_t = self.last_t
        LANE_MEM["wb"] = LANE_MEM["wr"] = None
        HORIZON_MEM["y"] = None

    def smooth(self, angle, ct):
        """Low-pass the noisy line measurements. Returns (angle, ct, seconds since last call)."""
        now = time.monotonic()
        dt = min(max(now - self.filter_t, 0.01), 0.2)
        self.filter_t = now
        if self.f_angle is None:
            self.f_angle, self.f_ct = angle, ct
        else:
            a = dt / (SMOOTH_TAU + dt)
            self.f_angle += a * (angle - self.f_angle)
            self.f_ct += a * (ct - self.f_ct)
        return self.f_angle, self.f_ct, dt

    def step(self, err):
        now = time.monotonic()
        dt = max(now - self.last_t, 0.01)
        self.last_t = now
        k = dt / 0.033
        d_term = 0.0 if self.first else self.kd * (err - self.prev_err) / dt * 0.033
        self.first = False
        crossed = err * self.prev_err < 0
        self.prev_err = err
        i_lim = self.i_max / self.ki if self.ki else 0.0
        i_new = max(-i_lim, min(i_lim, self.integral + err * k))
        out = self.kp * err + self.ki * i_new + d_term
        if abs(out) < 100:                 # anti-windup
            self.integral = i_new
        if crossed:
            self.integral *= 0.5
        return out


pid = PID()


# def keep_right_push(r, image_shape):
#     W = image_shape[1]
#     wb = LANE_MEM["wb"] if LANE_MEM["wb"] is not None else DEF_WB * W
#     cw, safe = CAR_HALF_W * wb, SAFE_GAP * wb
#     c, R = r["center"], r["right"]
#     push = 0.0
#     if R is not None:
#         gap = R["xb"] - (W / 2 + cw)
#         if gap < safe:
#             push -= BARRIER_GAIN * min(1.0, (safe - gap) / safe) ** 2
#     if c is not None:
#         gap = (W / 2 - cw) - c.get("xbR", c["xb"])
#         if gap < safe:
#             push += BARRIER_GAIN * min(1.0, (safe - gap) / safe) ** 2
#     return push
def keep_right_push(r, image_shape):
    W = image_shape[1]
    y_bot = image_shape[0] - 1
    wb = LANE_MEM["wb"] if LANE_MEM["wb"] is not None else DEF_WB * W
    cw, safe = CAR_HALF_W * wb, SAFE_GAP * wb
    c, R = r["center"], r["right"]
    push = 0.0
    if R is not None:
        Rb = lane_x_at(R, y_bot, image_shape)
        gap = Rb - (W / 2 + cw)
        if gap < safe:
            push -= BARRIER_GAIN * min(1.0, (safe - gap) / safe) ** 2
    if c is not None:
        cb = lane_x_at(c, y_bot, image_shape)
        gap = (W / 2 - cw) - cb
        if gap < safe:
            push += BARRIER_GAIN * min(1.0, (safe - gap) / safe) ** 2
    return push

# def turn_angle_deg(r, image_shape):
#     W = image_shape[1]
#     path = lane_path(r, image_shape)
#     vp = lane_vanishing_point(r, image_shape)
#     if path is None or vp is None:
#         return None
#     F = (W / 2) / math.tan(math.radians(HFOV_DEG / 2))          # focal length in pixels
#     wb = LANE_MEM["wb"] if LANE_MEM["wb"] is not None else DEF_WB * W
#     tb, tr = path
#     tb, tr = tb + RIGHT_BIAS * wb, tr + RIGHT_BIAS * LANE_MEM["wr"] if LANE_MEM["wr"] else tr
#     if r["right"] is not None:                         # the bias must never push us onto the line
#         tb = min(tb, r["right"]["xb"] - (CAR_HALF_W + 0.5 * SAFE_GAP) * wb)
#     far = math.degrees(math.atan2(tr - W / 2, F))
#     head = math.degrees(math.atan2(vp[0] - (W / 2 + _VP_OFF[0]), F))
#     ct = (tb - W / 2) / (W / 2)
#     return W_FAR * far + W_HEAD * head, ct
def turn_angle_deg(r, image_shape):
    W = image_shape[1]
    y_bot = image_shape[0] - 1
    path = lane_path(r, image_shape)
    vp = lane_vanishing_point(r, image_shape)
    if path is None or vp is None:
        return None
    F = (W / 2) / math.tan(math.radians(HFOV_DEG / 2))
    wb = LANE_MEM["wb"] if LANE_MEM["wb"] is not None else DEF_WB * W
    tb, tr = path
    tb, tr = tb + RIGHT_BIAS * wb, tr + RIGHT_BIAS * LANE_MEM["wr"] if LANE_MEM["wr"] else tr
    if r["right"] is not None:
        Rb = lane_x_at(r["right"], y_bot, image_shape)
        tb = min(tb, Rb - (CAR_HALF_W + 0.5 * SAFE_GAP) * wb)
    wr = LANE_MEM["wr"] if LANE_MEM["wr"] is not None else DEF_WR * W
    tb, tr = tb + LANE_OFFSET[0] * wb, tr + LANE_OFFSET[0] * wr     # obstacle: move the whole path over
    PATH_ERR[0] = (tb - W / 2) / wb
    far = math.degrees(math.atan2(tr - W / 2, F))
    head = math.degrees(math.atan2(vp[0] - (W / 2 + _VP_OFF[0]), F))
    ct = (tb - W / 2) / (W / 2)
    return W_FAR * far + W_HEAD * head, ct

def angle_to_steer(angle_deg):
    """Degrees -> steering units: gentle near zero, stronger for big angles, no jumps."""
    a = math.copysign(max(0.0, abs(angle_deg) - DEADBAND_DEG), angle_deg)
    base = a / MAX_STEER_DEG * 100.0
    return K_ANG * base * (1.0 + BOOST * min(1.0, abs(a) / MAX_STEER_DEG))


_VP_OFF = [VP_X_OFFSET]     # (mirrored for the left side)
_LAST_SIDE = [SIDE]


# def _mirror(r, W):
#     """Mirror image of the lines: left <-> right, x -> W - x.  Driving on the LEFT side of the
#     road is driving on the right side of the mirrored road; the steering is mirrored back."""
#     def m(l):
#         if l is None:
#             return None
#         o = dict(l, xb=W - l["xb"], xr=W - l["xr"])
#         if "xbL" in l:
#             o["xbR"], o["xrR"] = W - l["xbL"], W - l["xrL"]
#         elif "xbR" in l:
#             o["xbR"], o["xrR"] = W - l["xb"], W - l["xr"]
#         return o
#     out = dict(r)
#     out["left"], out["right"], out["center"] = m(r["right"]), m(r["left"]), m(r["center"])
#     return out
def _mirror(r, W):
    def m(l):
        if l is None:
            return None
        coef = np.array(l["coef"], float)
        coef = -coef
        coef[-1] += W
        return dict(l, coef=coef)
    out = dict(r)
    out["left"], out["right"], out["center"] = m(r["right"]), m(r["left"]), m(r["center"])
    return out

def _trusted(r):
    """Remembered lines are only good for a short time: after MAX_TRUST frames without being seen
    a line is ignored (the lane width that was measured before replaces it)."""
    out = dict(r)
    for n in ("left", "center", "right"):
        if out.get(n) is not None and out[n].get("miss", 0) > MAX_TRUST:
            out[n] = None
    return out


def _find_steer_right(r, image):
    e = turn_angle_deg(r, image.shape)
    if e is None:                                      # lines lost: keep the last steering, fade out
        pid.lost += 1
        pid.integral = 0.0
        f = max(0.0, 1.0 - pid.lost / HOLD_FRAMES)
        return SIGN * pid.last_steer * f
    pid.lost = 0
    angle, ct, dt = pid.smooth(*e)
    ct = math.copysign(max(0.0, abs(ct) - CT_DEADBAND), ct)
    steer = angle_to_steer(angle) + pid.step(ct)
    step = MAX_RATE * dt
    steer = max(pid.last_steer - step, min(pid.last_steer + step, steer))
    steer = max(-100, min(100, steer))
    pid.last_steer = steer
    return SIGN * steer


def find_speed(steer):
    """Slow down while turning, otherwise the car can not make the turn."""
    return V_MAX - (V_MAX - V_MIN) * min(1.0, abs(steer) / 100.0)