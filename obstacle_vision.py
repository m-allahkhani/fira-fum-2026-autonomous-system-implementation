"""Camera obstacle detector: something that is NOT asphalt standing INSIDE my lane.

The lane is taken from the tracked centre and right line, so it works in curves and sees a block
long before it is close.  The camera never steers by itself: it reports to the Avoider.
"""
import cv2
import numpy as np
from road_guard import _hood_mask

ROWS = (0.40, 0.82)       # image rows that are searched (fraction of height)
HORIZON = 0.33
INSET = 0.08              # ignore this much of the lane next to each line (share of lane width)
V_ROWS = (0.40, 0.46, 0.56, 0.82)   # far asphalt looks hazy (bright), near asphalt is dark, so the
V_LIMITS = (90, 85, 65, 65)         # 'brighter than asphalt' limit depends on the image row
S_MAX = 85                          # block pixels are grey (not yellow paint / grass)
MIN_WIDTH = 0.35          # the block must cover this share of the lane width ...
MIN_ASPECT = 0.20         # ... be at least this tall compared with its width ...
MIN_FILL = 0.55           # ... and be compact
ROAD_BELOW = 0.5          # share of dark asphalt needed right under it (rejects sand off the road)
CONFIRM, MAX_COUNT = 2, 6
DEFAULT_GAP = 1.4         # lane width / (row - horizon row), used until both lines were seen


class ObstacleVision:
    def __init__(self):
        self.count = 0
        self.gap = DEFAULT_GAP

    def _lane(self, yellow, r, h, w):
        """Left and right edge of my lane per row, found by following the yellow line upward."""
        ys = np.arange(int(ROWS[0] * h), int(ROWS[1] * h))
        depth = ys - HORIZON * h
        c = None if r is None else r.get("center")
        x_prev = None if c is None else float(np.polyval(c["coef"], ys[-1] / (h - 1)))
        slope, y_prev, rows, xs = 0.0, ys[-1], [], []
        for y in ys[::-1]:
            px = np.flatnonzero(yellow[y])
            if px.size == 0:
                continue
            runs = np.split(px, np.flatnonzero(np.diff(px) > 0.035 * w) + 1)   # joins the double line
            ends = [float(p[-1]) for p in runs]                                # right edge of each
            if x_prev is None:
                x = max(ends, key=lambda v: -abs(v - 0.25 * w))
            else:
                guess = x_prev + slope * (y_prev - y)
                x = min(ends, key=lambda v: abs(v - guess))
                if abs(x - guess) > 0.05 * w + 1.5 * (y_prev - y):
                    continue
            if rows and y_prev - y >= 1:
                slope = 0.8 * slope + 0.2 * (x - x_prev) / (y_prev - y)
            x_prev, y_prev = x, y
            rows.append(y)
            xs.append(x)
        if len(rows) >= 0.15 * len(ys):
            left = np.interp(ys, rows[::-1], xs[::-1])
            seen = ys >= min(rows)                       # nothing above the last yellow pixel
        elif c is not None:
            left, seen = np.polyval(c["coef"], ys / (h - 1)), np.ones(len(ys), bool)
        else:
            return None
        e = None if r is None else r.get("right")
        if c is not None and e is not None and c.get("miss", 0) == 0 and e.get("miss", 0) == 0:
            near = ys > 0.65 * h
            g = float(np.median((np.polyval(e["coef"], ys / (h - 1))
                                 - np.polyval(c["coef"], ys / (h - 1)))[near] / depth[near]))
            if 0.9 < g < 2.2:
                self.gap = 0.9 * self.gap + 0.1 * g
        right = left + self.gap * depth
        return ys, left, np.where(seen, right, left)

    def analyse(self, image, r=None):
        h, w = image.shape[:2]
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        yellow = cv2.inRange(hsv, (15, 80, 80), (40, 255, 255))
        yellow[_hood_mask(h, w) > 0] = 0
        box, lane = None, self._lane(yellow, r, h, w)
        if lane is not None:
            v_min = np.interp(np.arange(h) / h, V_ROWS, V_LIMITS)[:, None]
            solid = ((hsv[:, :, 2] > v_min) & (hsv[:, :, 1] < S_MAX)).astype(np.uint8) * 255
            solid[_hood_mask(h, w) > 0] = 0
            # pale edges of the yellow line (far away it looks washed out) are not a block
            pale = cv2.inRange(hsv, (12, 35, 60), (45, 255, 255))
            solid[cv2.dilate(pale, np.ones((7, 7), np.uint8)) > 0] = 0
            corridor = np.zeros((h, w), np.uint8)
            ys, left, right = lane
            for y, a, b in zip(ys, left, right):
                m = INSET * (b - a)
                a, b = int(max(a + m, 0)), int(min(b - m, w))
                if b > a:
                    corridor[y, a:b] = 255
            found = cv2.morphologyEx(solid & corridor, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
            n, _, stats, _ = cv2.connectedComponentsWithStats(found)
            for x, y, bw, bh, area in stats[1:n]:
                bottom = y + bh - 1
                i = min(max(bottom - ys[0], 0), len(ys) - 1)
                width = right[i] - left[i]
                if (bw < MIN_WIDTH * width or bh < MIN_ASPECT * bw or area < MIN_FILL * bw * bh):
                    continue
                under = hsv[bottom + 3:bottom + max(6, bh // 6), x:x + bw, 2]
                if bottom < 0.72 * h and under.size and (under <= v_min[min(bottom + 3, h - 1), 0]).mean() < ROAD_BELOW:
                    continue
                if box is None or bottom > box[1] + box[3] - 1:      # the nearest one
                    box = (int(x), int(y), int(bw), int(bh))
        self.count = min(self.count + 1, MAX_COUNT) if box else max(self.count - 2, 0)
        bottom = (box[1] + box[3]) / h if box else 0.0               # 1 = very close
        return {"box": box, "confirmed": bool(box) and self.count >= CONFIRM, "bottom": bottom}

    @staticmethod
    def draw(view, vis):
        if vis and vis["box"]:
            x, y, bw, bh = vis["box"]
            cv2.rectangle(view, (x, y), (x + bw, y + bh), (0, 165, 255), 2)
            cv2.putText(view, "%s %.2f" % ("BLOCK" if vis["confirmed"] else "block?", vis["bottom"]),
                        (x, y - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 165, 255), 2)
        return view
