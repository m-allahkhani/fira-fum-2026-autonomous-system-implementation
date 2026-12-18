"""Right-lane mask + safety net. YOUR steering drives the car; this only steps in at the lane lines.

road_mask(): dark asphalt between the yellow centre line and the right white line (your lane only).
guard      : measures the clearance between the car footprint and the two lane edges in the rows
             just in front of the car.  Inside the safe zone -> steer is returned UNCHANGED.
             Near / over a line -> a PD correction (proportional + damping) is ADDED to your steer.
             The damping term is what stops the "bounce from one lane line to the other" problem.
             Speed is reduced smoothly (instantly down, slowly back up) and also in tight curves.
steer: + = right, -100..100.
"""
import time
import cv2
import numpy as np



CURVE_ALLOW_THRESH = 0.05   # curve below this is "straight"
TURN_ALLOW_GAIN   = 0.6     # how much to forgive the INSIDE edge per unit of curve
# ---- colours (check them with the debug view if your lighting differs)
ASPHALT_V_MAX = 95        # asphalt is darker than this
WHITE_V_MIN, WHITE_S_MAX = 110, 60
YELLOW_LO, YELLOW_HI = (15, 80, 80), (40, 255, 255)

# ---- simulator sensor rays drawn into the image
REMOVE_RAYS = True        # repair the thin sensor rays so they do not cut the road mask

# ---- MASK geometry (fractions of the image size)
FAR = 0.36                # top of the mask (just below the horizon). Raise it to see further
HOOD = [(0.28, 1.00), (0.31, 0.92), (0.35, 0.84), (0.42, 0.79), (0.58, 0.79),
        (0.65, 0.84), (0.69, 0.92), (0.72, 1.00)]   # polygon of the car's own body (cut out)
SEED_Y = (0.66, 0.77)     # rows used to decide which dark region is "your lane"
SEED_X = (0.25, 0.75)

# ---- GUARD geometry
HORIZON = 0.32            # horizon row / image height (only used to scale the car footprint)
CAR_X = 0.503             # image column of the middle of the car / width
CAR_HALF = 0.20           # half car width at row FOOT / image width
FOOT = 0.97
SAFETY = 0.0              # extra free space wanted / width
# measured rows, interpolated with the speed (t = 0 at speed 20, t = 1 at speed 60)
BAND_FAR = (0.64, 0.56)   # far row of the band   (low speed, high speed)
BAND_NEAR = (0.77, 0.72)  # near row of the band  (low speed, high speed)

# ---- reaction.  Free space wanted on each side of the car (fraction of image width)
MARGIN = (0.000, 0.015)   # (low speed, high speed): more room at speed, the car needs time to turn
DEADBAND = 0.040          # violations smaller than this are ignored
GUARD_STEERS = True       # False = never touch the steering (slowing down only)
KP = (160.0, 220.0)       # steering units per image width of violation (low speed, high speed)
KD = 60.0                 # damping: steering units per (image width / second) of closing speed
MAX_STEER = 30            # normal maximum correction
MAX_EMERG = 70            # maximum correction when the car is really OVER a line
SEVERE = 0.10             # violation beyond this = over the line: filters and slew limit are bypassed
SMOOTH_V = 0.6            # filter on the measured violation (1 = no filter)
PUSH_RISE = 900.0         # steering units / second the correction may grow
PUSH_FALL = 400.0         # steering units / second the correction may shrink (slower = no overshoot)

# ---- speed
SPEED_SEVERE = 12         # speed when the car is over a line
SPEED_LOST = 5            # speed when the lane is not seen
LOST_STOP = 30            # frames without any lane -> stop
RECOVER_RATE = 20.0       # speed units / second the guard slow-down is released (smooth, no surge)
CURVE_GAIN = 100.0        # slow down in curves: speed units per image width of lane shift (0 = off)
CURVE_MIN = 30            # the curve slow-down never goes below this speed
# ---- lane lost right after being over a line: keep steering back for a short time
RECOVER_FRAMES = 20
RECOVER_STEER = 50


# ---- last safety net: grass just ahead of the car means we are leaving the road
GRASS_LO, GRASS_HI = (31, 50, 80), (80, 255, 255)   # HSV (yellow paint is below hue 31)
GRASS_ON = 0.06            # share of grass in the watched area that starts the escape
GRASS_OFF = 0.02           # escape ends below this (the gap stops on/off flicker)
GRASS_ROWS = (0.52, 0.78)
GRASS_STEER = 80
GRASS_SPEED = 12


def _hood_mask(h, w):
    m = np.zeros((h, w), np.uint8)
    pts = np.array([(int(x * w), int(y * h)) for x, y in HOOD], np.int32)
    cv2.fillPoly(m, [pts], 255)
    return cv2.dilate(m, np.ones((9, 9), np.uint8))   # small margin: hood edge / reflections


def _rays(hsv):
    """The simulator paints the three sensor rays (setSensorAngle) INTO the camera image as thin
    pale-green (or red when they hit something) lines. Returns a mask of those thin lines."""
    H, S, V = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    green = (H >= 40) & (H <= 85) & (S >= 20) & (V >= 100)
    red = ((H <= 8) | (H >= 172)) & (S >= 120) & (V >= 150)
    cand = ((green | red).astype(np.uint8)) * 255
    thick = cv2.morphologyEx(cand, cv2.MORPH_OPEN, np.ones((9, 9), np.uint8))
    thin = cv2.bitwise_and(cand, cv2.bitwise_not(thick))     # only THIN lines are rays
    return cv2.dilate(thin, np.ones((3, 3), np.uint8))


def road_mask(image, side="right"):
    """Returns (road, yellow): uint8 masks, 255 = yes.
    side="right": the lane RIGHT of the yellow line (home lane);  side="left": the lane LEFT of it."""
    h, w = image.shape[:2]
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    ray = _rays(hsv) if REMOVE_RAYS else np.zeros((h, w), np.uint8)
    yellow = cv2.inRange(hsv, YELLOW_LO, YELLOW_HI)
    white = cv2.inRange(hsv, (0, 0, WHITE_V_MIN), (180, WHITE_S_MAX, 255))
    white[ray > 0] = 0                             # a ray is not a lane line
    # thicken the lines so small holes (and thin far-away lines) do not let the road "leak"
    k = max(3, int(w * 0.006)) | 1
    white = cv2.dilate(white, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))
    wall = cv2.dilate(yellow, np.ones((5, 5), np.uint8))
    free = (hsv[:, :, 2] < ASPHALT_V_MAX).astype(np.uint8) * 255
    if REMOVE_RAYS:                                # repair the road / lines under the rays
        k7 = np.ones((11, 11), np.uint8)
        wall_c = cv2.morphologyEx(cv2.bitwise_or(white, wall), cv2.MORPH_CLOSE, k7)
        free_c = cv2.morphologyEx(free, cv2.MORPH_CLOSE, np.ones((11, 11), np.uint8))
        white[(ray > 0) & (wall_c > 0)] = 255      # ray crossing a line: the line goes on
        free[(ray > 0) & (wall_c == 0) & (free_c > 0)] = 255   # ray on asphalt: asphalt
    free[(white > 0) | (wall > 0)] = 0
    free[:int(h * FAR)] = 0                        # sky, mountains, far field
    free[_hood_mask(h, w) > 0] = 0                 # the car's own body
    n, labels = cv2.connectedComponents(free, connectivity=4)
    y0, y1 = int(h * SEED_Y[0]), int(h * SEED_Y[1])
    x0, x1 = int(w * SEED_X[0]), int(w * SEED_X[1])
    seed = labels[y0:y1, x0:x1]
    count = np.bincount(seed.ravel(), minlength=n)
    count[0] = 0
    big = list(np.flatnonzero(count > 0.05 * seed.size))
    ys, xs = np.nonzero(yellow[y0:y1])
    if xs.size:                                    # your lane is the one RIGHT of the yellow line
        yx = np.median(xs)
        if side == "left":
            pick = [i for i in big if np.median(np.nonzero(labels[y0:y1] == i)[1]) < yx]
        else:
            pick = [i for i in big if np.median(np.nonzero(labels[y0:y1] == i)[1]) > yx]
        big = pick or big
    road = np.zeros((h, w), np.uint8)
    if big:
        road[labels == max(big, key=lambda i: count[i])] = 255
    return road, yellow


def _runs(row, max_gap):
    """[(first, last)] of the road pieces in one row; gaps up to max_gap are bridged."""
    xs = np.flatnonzero(row)
    if xs.size == 0:
        return []
    cut = np.flatnonzero(np.diff(xs) > max_gap)
    return list(zip(xs[np.r_[0, cut + 1]], xs[np.r_[cut, xs.size - 1]]))


def _t(speed):
    """0 at speed <= 20, 1 at speed >= 60."""
    spd = 30.0 if speed is None else float(speed)
    return max(0.0, min(1.0, (spd - 20.0) / 40.0))


def _lerp(pair, t):
    return pair[0] + (pair[1] - pair[0]) * t


class RoadGuard:

    def __init__(self):
        self.lost = 0
        self.vl = 0.0           # filtered violation, centre-line side
        self.vr = 0.0           # filtered violation, right-line side
        self.push = 0.0         # correction that is added to your steer
        self.road = None        # full road mask of the last frame
        self.info = {}
        self.t = time.monotonic()
        self.dir = 1            # direction of the last correction (+1 right, -1 left)
        self.dv = 0.0           # filtered closing speed of the violation
        self.prev_worst = 0.0
        self.last_dir = 0       # last real correction direction (used when the lane is lost)
        self.emerg = False      # the last valid frame was OVER a line
        self.pen = 0.0          # speed taken away by the guard (released slowly)
        self.escape = 0         # -1 / +1 while escaping from grass, else 0
        self.side = "right"     # lane the car is in: "right" (home) or "left" (passing an obstacle)

    def keep_on_road(self, image, steer, speed, road_side=None):
        """Call LAST, every frame. Overrides everything when grass is just ahead.
        The turn direction is chosen once and held until the grass is gone."""
        h, w = image.shape[:2]
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        grass = cv2.inRange(hsv, GRASS_LO, GRASS_HI)
        grass = cv2.morphologyEx(grass, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))  # drops sensor rays
        grass[_hood_mask(h, w) > 0] = 0
        area = grass[int(GRASS_ROWS[0] * h):int(GRASS_ROWS[1] * h), :]
        left = float((area[:, :w // 2] > 0).mean())
        right = float((area[:, w // 2:] > 0).mean())
        if max(left, right) < (GRASS_OFF if self.escape else GRASS_ON):
            self.escape = 0
            return steer, speed
        if not self.escape:
            if abs(left - right) > 0.03:
                self.escape = 1 if left > right else -1      # away from the grass
            elif road_side:
                self.escape = -1 if road_side == "left" else 1
            else:
                self.escape = -1 if steer > 0 else 1         # head on: undo the last turn
        self.info = dict(self.info, state="GRASS")
        return self.escape * GRASS_STEER, min(speed, GRASS_SPEED)

    # ------------------------------------------------------------------ measuring
    def measure(self, image, r=None, speed=None):
        """Clearances (fraction of the width, < 0 = car footprint is over the edge) or None."""
        h, w = image.shape[:2]
        t = _t(speed)
        far, near = _lerp(BAND_FAR, t), _lerp(BAND_NEAR, t)
        road, yellow = road_mask(image, self.side)
        self.road = road
        cx = CAR_X * w
        rows, cl, cr, ctr = [], [], [], []
        for y in np.linspace(far * h, near * h, 9).astype(int):
            runs = [p for p in _runs(road[y], 3) if p[1] - p[0] > 0.08 * w]
            if not runs:
                continue
            a, b = min(runs, key=lambda p: max(p[0] - cx, cx - p[1], 0))
            half = CAR_HALF * w * (y - HORIZON * h) / ((FOOT - HORIZON) * h) + SAFETY * w
            # a piece touching the image border continues outside the picture: no limit there
            L = -w if a <= 2 else a
            R = 2 * w if b >= w - 3 else b
            rows.append((y, a, b))
            cl.append(((cx - half) - L) / w)       # free space left of the car
            cr.append((R - (cx + half)) / w)       # free space right of the car
            if a > 2 and b < w - 3:
                ctr.append((a + b) / 2.0)
        if len(rows) < 4:
            return None
        shift = 0.0                                # lane centre far vs near = how sharp the curve is
        if len(ctr) >= 4:
            shift = abs(np.mean(ctr[:2]) - np.mean(ctr[-2:])) / w
        # 30th percentile of the clearance = 70th percentile of the violation:
        # a couple of bad rows do nothing, a real line contact shows on all rows
        return {"cl": float(np.percentile(cl, 30)), "cr": float(np.percentile(cr, 30)),
                "shift": float(shift), "rows": rows, "road": road}

    # ------------------------------------------------------------------ acting
    def apply(self, image, steer, speed, r=None, curve=0.0):
        """Returns (steer, speed). Steer is unchanged while the car is in the safe zone."""
        now = time.monotonic()
        dt = min(max(now - self.t, 0.01), 0.15)
        self.t = now
        speed = float(speed)
        t = _t(speed)

        m = self.measure(image, r, speed)
        if m is None:                                          # lane not seen
            self.lost += 1
            if self.emerg and self.last_dir and self.lost <= RECOVER_FRAMES:
                self.push = self.last_dir * RECOVER_STEER      # we were over a line: keep going back
                state = "RECOVER"
            else:
                self.push *= 0.8
                state = "NO LANE"
            self.pen = max(self.pen, max(0.0, speed - SPEED_SEVERE))   # restart slowly afterwards
            self.info = {"state": state, "road": self.road, "rows": []}
            steer = float(np.clip(steer + self.push, -100, 100))
            return steer, (0 if self.lost > LOST_STOP else min(speed, SPEED_LOST))
        self.lost = 0

        # violation = wanted free space - real free space.  In a lane too narrow for the wanted
        # margin the margin shrinks to "centred", so the guard centres the car instead of fighting.
        margin = _lerp(MARGIN, t)
        margin_eff = min(margin, 0.5 * (m["cl"] + m["cr"]))
        vl_raw, vr_raw = margin_eff - m["cl"], margin_eff - m["cr"]


        if curve > CURVE_ALLOW_THRESH:
            vr_raw -= (curve - CURVE_ALLOW_THRESH) * TURN_ALLOW_GAIN
        elif curve < -CURVE_ALLOW_THRESH:
            vl_raw -= (-curve - CURVE_ALLOW_THRESH) * TURN_ALLOW_GAIN

        raw = max(vl_raw, vr_raw)
        emerg = raw > SEVERE
        a = 1.0 if emerg else SMOOTH_V
        self.vl += a * (vl_raw - self.vl)
        self.vr += a * (vr_raw - self.vr)
        worst = max(self.vl, self.vr)
        direction = -1 if self.vr > self.vl else 1            # away from the line that is reached

        # closing speed of the violation (damping term); reset when the reached side changes
        if direction != self.dir and worst > DEADBAND:
            self.dir, self.dv, self.prev_worst = direction, 0.0, worst
        self.dv += 0.5 * ((worst - self.prev_worst) / dt - self.dv)
        self.prev_worst = worst

        target, state = 0.0, "ok"
        if worst > DEADBAND:
            excess = worst - DEADBAND
            kp = _lerp(KP, t)
            # P + D.  D adds push while the car is still closing in and takes it away while it is
            # already coming back: no overshoot to the other line.  Never below 30% of P.
            mag = max(0.3 * kp * excess, kp * excess + KD * self.dv)
            if GUARD_STEERS:
                target = direction * min(MAX_EMERG if emerg else MAX_STEER, mag)
            state = "OVER LINE" if emerg else ("RIGHT LINE" if direction < 0 else "CENTER LINE")
            self.last_dir = direction
        self.emerg = emerg

        if emerg:                                              # really over a line: no delay at all
            self.push = target
        else:                                                  # slew limit: no sudden jumps
            lim = (PUSH_RISE if abs(target) > abs(self.push) else PUSH_FALL) * dt
            self.push += float(np.clip(target - self.push, -lim, lim))
        if abs(self.push) < 1.0 and target == 0.0:
            self.push = 0.0
        steer = float(np.clip(steer + self.push, -100, 100))

        # ---- speed: smooth slow-down proportional to the violation + curve slow-down.
        # It drops at once but is released slowly, so the speed does not surge up and down.
        cap = speed
        if worst > DEADBAND and speed > SPEED_SEVERE:
            frac = min(1.0, (worst - DEADBAND) / (SEVERE - DEADBAND))
            cap = speed - (speed - SPEED_SEVERE) * frac
        if CURVE_GAIN > 0:
            cap = min(cap, max(CURVE_MIN, speed - CURVE_GAIN * m["shift"]))
        pen_now = max(0.0, speed - cap)
        self.pen = pen_now if pen_now > self.pen else max(pen_now, self.pen - RECOVER_RATE * dt)
        speed_out = max(min(speed, SPEED_SEVERE), speed - self.pen)

        self.info = dict(m, state=state)
        return steer, speed_out

    def draw(self, frame):
        """Your lane = green, checked rows = cyan, state written on top."""
        out = frame.copy()
        road = self.info.get("road")
        if road is not None:
            on = road > 0
            out[on] = (0.6 * out[on] + np.array([0, 100, 0])).astype(np.uint8)
            for y, a, b in self.info.get("rows", []):
                cv2.line(out, (int(a), int(y)), (int(b), int(y)), (255, 255, 0), 1)
        cv2.putText(out, "%s  push=%+.1f  pen=%.0f" % (self.info.get("state", ""), self.push, self.pen),
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        return out