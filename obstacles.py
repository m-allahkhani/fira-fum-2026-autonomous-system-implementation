"""Obstacle avoidance by SHIFTING THE LANE-FOLLOWING PATH (no open-loop steering, no timers for steering).

Your lane following already drives perfectly.  To pass an obstacle we do not steer by hand any more:
we only tell it to follow a path that is moved sideways, smoothly, by  offset * lane width
(steering.LANE_OFFSET).  The normal controller does the steering, in curves too, at any speed.

   FOLLOW : normal lane (offset 0).  Watches for an obstacle ahead.
   OUT    : offset ramps 0 -> -1   (one lane width to the LEFT, over the centre line)
   PASS   : offset stays -1, we drive in the left lane until the obstacle is behind the whole car
   BACK   : offset ramps -1 -> 0   (back to the right lane)

update() returns a dict:
   offset : value for  st.LANE_OFFSET[0]
   speed  : speed LIMIT (None = no limit),   stop : True = speed 0
   lane   : "home" (right lane, guard side=right) / "other" (left lane, guard side=left) /
            None (crossing the centre line: switch the guard OFF)
   state  : FOLLOW / OUT / PASS / BACK / WAIT
sensors = [left, middle, right] in cm, 1500 = nothing.
"""
import time
from collections import deque

HOME = "right"                     # lane we normally drive in
SIGN = -1.0 if HOME == "right" else 1.0      # offset direction towards the OTHER lane

# ---- when to react (cm).  PRINT the sensors once while driving normally and check these.
DETECT_CM = 1100         # camera confirms an obstacle AND the middle ray is closer than this
SENSOR_ONLY_CM = 900     # no camera confirmation: react only on a STRAIGHT road.  A lane change needs
                         # DISTANCE (about 2.5 lane widths), so this must be large
EMERGENCY_CM = 250       # closer than this the middle ray is trusted always (also in curves)
SLOW_CM = 1400           # start slowing down on a straight road below this
NEAR_BOTTOM = 0.62       # camera box reaches below this image row (fraction) = obstacle is close
STRAIGHT_STEER = 25      # |steer| below this and |curve| below the next one = straight road
STRAIGHT_CURVE = 0.08
CONFIRM = 2              # frames in a row
TRIGGER_BOTTOM = 0.44    # camera: change lane when the block's lower edge is below this image row
                         # (smaller = reacts from farther away)
STOP_BOTTOM = 0.68       # camera: no free lane and the block is this low = stop

# ---- is the other lane free?  (the side ray reads the obstacle itself when it is already close)
TARGET_FREE_CM = 300     # side ray on the OTHER lane side must read more than this
STOP_CM = 250            # no free lane and this close: stop (and wait until a lane is free)
FREE_RATIO = 1.3         # side ray must read more than this * the middle ray, else it sees the same obstacle

# ---- the lane change itself
OFFSET_LANES = 1.05       # 1.0 = middle of the other lane.  Smaller = stays closer to the centre line
T_OUT = 1.0              # s: the target moves over to the other lane at least this slowly ...
T_OUT_NEAR = 0.6         # ... or this when the obstacle is already close (NEAR_CM)
NEAR_CM = 450
T_BACK = 2.5             # s to move back
E_LEAD = 0.90            # the target may be at most this far (lane widths) ahead of the car: the ramp WAITS
                         # for the car (closed loop, so it works at any speed / steering authority)
E_DONE = 0.15            # OUT / BACK are finished when the car is this close to the target
MAX_OUT = 14.0           # s safety limit for OUT / BACK
V_TARGET = 120.0         # cm/s: closing speed wanted while an obstacle is near.  It is MEASURED with the middle ray
                         # and regulated, so it does not depend on what a speed number means in your simulator.
                         # Faster = riskier (the car needs about 8-9 m of road for a full lane change)
VCAP_MIN = 6             # the regulator never goes below this speed number
APPROACH_SPEED = 15      # speed limit while an obstacle is seen ahead
MANEUVER_SPEED = 12      # speed limit during OUT / BACK
PASS_SPEED = 18
NEAR_SPEED = 8          # speed limit when the lane change has to start close to the obstacle
CRAWL_STOP_CM = 70       # in OUT/PASS: obstacle this close straight ahead and still in front = stop

# ---- when is the obstacle behind us?
BESIDE_CM = 600          # the ray on the HOME side reads less than this = obstacle ahead/beside
CLEAR_DIST_CM = 600      # distance driven after the ray lost the obstacle (block depth + car length + margin): MORE = safer
CLEAR_HOLD_MIN = 2.0     # s, at least
MAX_PASS = 7.0           # s: go back even if the ray never saw the obstacle
HARD_PASS = 12.0         # s: go back after this time no matter what


def _smooth(p):
    p = max(0.0, min(1.0, p))
    return p * p * (3.0 - 2.0 * p)


class Avoider:
    def __init__(self):
        self.state = "FOLLOW"
        self._dt = 0.05
        self.off = 0.0
        self.hits = 0
        self.t0 = 0.0
        self.slow_until = 0.0
        self.p, self._p_to, self._p_rate, self.ramp_t0, self.lead = 0.0, 0.0, 0.4, 0.0, 0.0
        self.seen_beside = False
        self.last_beside = 0.0
        self.wait = 0.0
        self._near = False
        self.last_now = None
        self.dbg = ""
        self._last_print = 0.0
        self.mid_hist = deque(maxlen=60)
        self.v_est = None
        self.vcap = None

    # ------------------------------------------------------------------ helpers
    def _start_ramp(self, now, to, T):
        """Ramp progress p (0 = home lane, 1 = other lane) moves towards `to` (0 or 1)."""
        self._p_to, self._p_rate = to, 1.0 / max(T, 0.3)
        self.ramp_t0 = now

    def _ramp_step(self, dt, path_err):
        """Advance the ramp, but only while the car keeps up (closed loop).  True when finished."""
        lead = abs(path_err) if path_err is not None else 0.0
        if lead < E_LEAD:
            step = self._p_rate * dt
            self.p += max(-step, min(step, self._p_to - self.p))
        target = SIGN * OFFSET_LANES * _smooth(self.p)
        self.off += (target - self.off) * min(1.0, dt / 0.25)          # no jerks when the ramp stops / starts
        self.lead = lead
        return abs(self.p - self._p_to) < 1e-3 and lead < E_DONE

    def _closing_speed(self, now, mid):
        """cm/s at which the middle ray distance shrinks (None = unknown).  Only valid for a fixed obstacle."""
        if mid >= 1400:
            self.mid_hist.clear()
            return None
        self.mid_hist.append((now, mid))
        while self.mid_hist and now - self.mid_hist[0][0] > 0.8:
            self.mid_hist.popleft()
        t0, m0 = self.mid_hist[0]
        if now - t0 < 0.4:
            return None
        v = (m0 - mid) / (now - t0)
        return v if v > 0 else None

    def _regulate(self, dt, watching):
        """Speed limit that keeps the MEASURED closing speed near V_TARGET."""
        if not watching:
            self.vcap = None
            return None
        if self.vcap is None:
            self.vcap = float(APPROACH_SPEED)
        if self.v_est is not None and self.v_est > 20:
            self.vcap *= (V_TARGET / self.v_est) ** (min(dt, 0.1) * 2.0)
        elif self.v_est is None:
            pass
        else:
            self.vcap *= 1.0 + 0.3 * min(dt, 0.1)
        self.vcap = max(VCAP_MIN, min(float(APPROACH_SPEED), self.vcap))
        return self.vcap

    def _log(self, msg, now, every=0.5):
        if now - self._last_print > every:
            self._last_print = now
            print("[AVOID]", msg, flush=True)

    # ------------------------------------------------------------------ main
    def update(self, sensors, vis=None, steer=0.0, curve=0.0, now=None, path_err=None):
        out = self._update(sensors, vis, steer, curve, now, path_err)
        watching = out["state"] != "FOLLOW" or out["speed"] is not None
        cap = self._regulate(self._dt, watching)
        if cap is not None:
            out["speed"] = cap if out["speed"] is None else min(out["speed"], cap)
        out["v_est"] = self.v_est
        return out

    def _update(self, sensors, vis, steer, curve, now, path_err):
        now = time.monotonic() if now is None else now
        dt = 0.05 if self.last_now is None else min(max(now - self.last_now, 0.0), 0.3)
        self.last_now = now
        self._dt = dt
        left, mid, right = sensors
        self.v_est = self._closing_speed(now, mid)
        home_ray = right if HOME == "right" else left        # sees the obstacle while we pass it
        other_ray = left if HOME == "right" else right       # looks into the lane we want to use
        cam = bool(vis and vis.get("confirmed"))
        straight = abs(steer) < STRAIGHT_STEER and abs(curve) < STRAIGHT_CURVE
        out = dict(offset=self.off, speed=None, stop=False, lane=None, state=self.state)

        # ================================================================ FOLLOW
        if self.state in ("FOLLOW", "WAIT"):
            near_cam = cam and vis.get("bottom", 0.0) > NEAR_BOTTOM
            hit = ((cam and vis.get("bottom", 0.0) > TRIGGER_BOTTOM) or near_cam
                   or (straight and mid < SENSOR_ONLY_CM) or mid < EMERGENCY_CM)
            self.hits = self.hits + 1 if hit else max(0, self.hits - 1)
            out["lane"] = "home"
            if cam:
                self.slow_until = now + 1.0               # stay slow if the block flickers for a moment
            if cam or now < self.slow_until or (straight and mid < SLOW_CM):
                out["speed"] = APPROACH_SPEED                     # more time to react
            self.dbg = f"FOLLOW hits={self.hits} cam={cam} L{left} M{mid} R{right} straight={straight}"
            if cam or mid < SLOW_CM:
                self._log(self.dbg, now, 1.0)
            if self.hits >= CONFIRM:
                # the ray on the other side must see FAR: if it reads about the same as the middle ray it
                # is looking at the same obstacle (a block that fills the road)
                free = other_ray > TARGET_FREE_CM and (mid > NEAR_CM or other_ray > FREE_RATIO * mid)
                if free:
                    near = mid < NEAR_CM
                    print(f"[AVOID] obstacle ahead -> other lane  L{left} M{mid} R{right} cam={cam}", flush=True)
                    self.state, self.t0, self.hits, self.wait = "OUT", now, 0, 0.0
                    self.seen_beside = False
                    self._start_ramp(now, 1.0, T_OUT_NEAR if near else T_OUT)
                    self._near = near
                    out.update(speed=NEAR_SPEED if near else MANEUVER_SPEED, lane=None, state="OUT")
                    return out
                # lane not free (yet): slow down, stop if it is too close, keep looking
                self.state = "WAIT"
                out["state"] = "WAIT"
                out["speed"] = APPROACH_SPEED
                if mid < STOP_CM or (cam and vis.get("bottom", 0.0) > STOP_BOTTOM):
                    out["stop"] = True
                    self.wait += dt
                self._log(f"WAIT other lane not free: L{left} M{mid} stopped for {self.wait:.1f}s", now, 0.5)
            else:
                self.state = "FOLLOW"
                self.wait = 0.0
                out["state"] = "FOLLOW"
            out["offset"] = self.off
            return out

        # beside-detection is active from the start of the lane change
        beside = home_ray < BESIDE_CM
        if beside:
            self.seen_beside, self.last_beside = True, now

        # ================================================================ OUT
        if self.state == "OUT":
            done = self._ramp_step(dt, path_err) or now - self.ramp_t0 > MAX_OUT
            out.update(offset=self.off, speed=NEAR_SPEED if (self._near or mid < NEAR_CM) else MANEUVER_SPEED, state="OUT")
            if mid < CRAWL_STOP_CM:
                out["stop"] = True                                 # about to touch it: never drive into it
            if done:
                self.state, self.t0 = "PASS", now
                print("[AVOID] in the other lane -> PASS", flush=True)
            return out

        # ================================================================ PASS
        if self.state == "PASS":
            tp = now - self.t0
            hold = max(CLEAR_HOLD_MIN, CLEAR_DIST_CM / V_TARGET)
            passed = self.seen_beside and not beside and now - self.last_beside >= hold
            timeout = (not self.seen_beside) and tp >= MAX_PASS
            hard = tp >= HARD_PASS
            ahead_clear = not (cam and mid < DETECT_CM) and mid > EMERGENCY_CM
            self.dbg = (f"PASS t={tp:.1f} homeray={home_ray} beside={beside} seen={self.seen_beside} "
                        f"mid={mid} cam={cam}")
            self._log(self.dbg, now)
            out.update(offset=self.off, speed=PASS_SPEED, lane="other", state="PASS")
            if mid < STOP_CM and (cam or mid < CRAWL_STOP_CM):     # something ahead in THIS lane too
                out["stop"] = True
            if hard or ((passed or timeout) and ahead_clear):
                print(f"[AVOID] obstacle behind us ({'HARD' if hard else 'passed' if passed else 'timeout'})"
                      f" -> back to the home lane", flush=True)
                self.state, self.t0 = "BACK", now
                self._start_ramp(now, 0.0, T_BACK)
                out.update(lane=None, state="BACK")
            return out

        # ================================================================ BACK
        if self.state == "BACK":
            done = self._ramp_step(dt, path_err) or now - self.ramp_t0 > MAX_OUT
            out.update(offset=self.off, speed=MANEUVER_SPEED, state="BACK")
            if done:
                self.state, self.hits, self.wait = "FOLLOW", 0, 0.0
                self.off = 0.0
                out.update(offset=0.0, state="FOLLOW", lane="home", speed=None)
                print("[AVOID] back in the home lane -> FOLLOW", flush=True)
            return out

        return out