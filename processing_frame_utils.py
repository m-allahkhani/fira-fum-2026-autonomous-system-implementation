"""Robust curved lane-marking detector for the FIRA simulator.

This module replaces the old Hough-segment/extrapolation pipeline. It detects
marking pixels, groups them into connected components, robustly fits x(y)
quadratics, and optionally smooths the fits over time.

Public API:
    state = new_tracker()
    result = track_lanes(frame, state, side='right', center_color='yellow')
    overlay = draw_lanes(frame, result)

Coordinates are image pixels. Each fitted model is a polynomial x(t),
where t is normalized image row in [0, 1]. Use np.polyval(coef, t).
"""
from __future__ import annotations

from typing import Optional
import cv2
import numpy as np

SIDE = "right"  # 'right' or 'left'
CENTER_COLOR = "yellow"  # 'yellow', 'white', or 'unknown'

# Tunable detector settings. Start with defaults; inspect debug masks before tuning.
ROI_TOP = 0.43             # ignore sky / horizon area
MIN_COMPONENT_HEIGHT = 0.075
MIN_COMPONENT_PIXELS = 35
MAX_COMPONENT_WIDTH_FRAC = 0.30

# Protection against bad views (car turned too far, looking at grass, etc.)
MAX_HOLD = 90              # frames the history is kept while nothing trustworthy is seen
DARK_V = 85                # asphalt / road shoulder is darker than this (HSV value)
FLANK_FRAC = 0.10          # paint must have dark road within this distance on BOTH sides
MIN_ROAD_FRAC = 0.20       # less asphalt than this ahead of the car = "off road"
MAX_JUMP_FRAC = 0.22       # a line cannot move more than this (fraction of width) at once
CONFIRM_FRAMES = 8         # ... unless the new position is seen this many frames in a row

# Road-boundary (red line) settings.  "gap" = horizontal distance from the centre line.
# It is perspective-aware:  expected gap grows with (row - horizon).
HORIZON = 0.33             # image row of the horizon (fraction of height)
MIN_GAP_K = 0.75           # gap must be > MIN_GAP_K * (y - horizon_row)
MAX_GAP_K = 2.6            # gap must be < MAX_GAP_K * (y - horizon_row) + 0.10 * width
EGO_TOP = 0.76             # the own car is ignored below this row ...
EGO_X = (0.27, 0.77)       # ... between these columns (fractions of width)
MIN_BOUNDARY_SPAN = 0.12   # visible height needed to accept a boundary (fraction of height)


def _odd(v: int) -> int:
    return v if v % 2 else v + 1


def _make_masks(frame: np.ndarray):
    """Return yellow, white and pink marking masks, suppressing broad illumination."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    lab = cv2.cvtColor(frame, cv2.COLOR_BGR2LAB)
    h, w = frame.shape[:2]
    v = hsv[:, :, 2]
    sat = hsv[:, :, 1]
    hue = hsv[:, :, 0]

    # Yellow road paint. A wide hue interval accommodates simulator lighting.
    yellow = cv2.inRange(hsv, np.array([13, 65, 75], np.uint8),
                         np.array([43, 255, 255], np.uint8))

    # White paint: low saturation + bright, but also brighter than its local surround.
    # The local top-hat suppresses large bright regions such as sky and road glare.
    k = _odd(max(15, int(min(h, w) * 0.055)))
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
    local_white = cv2.morphologyEx(lab[:, :, 0], cv2.MORPH_TOPHAT, kernel)
    white_color = ((sat < 82) & (v > 145) & (lab[:, :, 0] > 145))
    white_contrast = local_white > 8
    white = (white_color & white_contrast).astype(np.uint8) * 255

    # Pink/red curb paint. Hue wraps around zero in OpenCV HSV.
    pink_hue = (hue <= 12) | (hue >= 165)
    pink = (pink_hue & (sat > 45) & (v > 90)).astype(np.uint8) * 255

    # Real paint lies on the road: dark pixels on its left AND on its right.
    # Grass, sand, snow and mountains fail this test.
    dark = (v < DARK_V).astype(np.uint8) * 255
    r = max(8, int(FLANK_FRAC * w))
    row_k = np.ones((1, r + 1), np.uint8)
    border = dict(borderType=cv2.BORDER_CONSTANT, borderValue=255)
    on_road = (cv2.dilate(dark, row_k, anchor=(r, 0), **border)
               & cv2.dilate(dark, row_k, anchor=(0, 0), **border))
    on_road[int(EGO_TOP * h):, int(EGO_X[0] * w):int(EGO_X[1] * w)] = 0   # own car
    yellow &= on_road
    white &= on_road
    pink &= on_road

    # Restrict to the visible road region. Keep the ROI generous; component geometry
    # and lane-side constraints perform the actual rejection.
    y0 = int(h * ROI_TOP)
    for m in (yellow, white, pink):
        m[:y0, :] = 0

    # Close small gaps along markings, without large dilation that joins nearby objects.
    close_k = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 7))
    yellow = cv2.morphologyEx(yellow, cv2.MORPH_CLOSE, close_k)
    white = cv2.morphologyEx(white, cv2.MORPH_CLOSE, close_k)
    pink = cv2.morphologyEx(pink, cv2.MORPH_CLOSE, close_k)
    return yellow, white, pink


def _component_candidates(mask: np.ndarray, min_height: int, max_width: int):
    """Extract pixel coordinates from plausible elongated connected components."""
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
    candidates = []
    for label in range(1, n):
        x, y, bw, bh, area = stats[label]
        if bh < min_height or area < MIN_COMPONENT_PIXELS:
            continue
        if bw > max_width:
            continue
        # Lane markings are elongated in image space. Reject compact blobs.
        if bh / max(bw, 1) < 1.15:
            continue
        yy, xx = np.where(labels[y:y + bh, x:x + bw] == label)
        if len(xx) < MIN_COMPONENT_PIXELS:
            continue
        candidates.append({
            "x": (xx + x).astype(np.float32),
            "y": (yy + y).astype(np.float32),
            "area": int(area), "bbox": (int(x), int(y), int(bw), int(bh)),
            "height": int(bh),
        })
    return candidates


def _robust_poly(points_x, points_y, h: int, degree: int = 2):
    """Fit x(t) robustly using iterative MAD rejection; return coeffs and inlier ratio."""
    if len(points_x) < 20:
        return None, 0.0
    t = np.asarray(points_y, np.float64) / max(h - 1, 1)
    x = np.asarray(points_x, np.float64)
    deg = min(degree, max(1, len(np.unique(np.round(t * 100))) - 1))
    keep = np.ones(len(x), dtype=bool)
    coef = None
    for _ in range(5):
        if keep.sum() < max(15, deg + 2):
            return None, 0.0
        coef = np.polyfit(t[keep], x[keep], deg)
        residual = np.abs(x - np.polyval(coef, t))
        med = np.median(residual[keep])
        mad = np.median(np.abs(residual[keep] - med)) + 1e-6
        limit = max(3.0, med + 3.5 * 1.4826 * mad)
        new_keep = residual <= limit
        if np.array_equal(new_keep, keep):
            break
        keep = new_keep
    if coef is None or keep.sum() < 20:
        return None, 0.0
    # Always return three coefficients (quadratic); linear fits have a=0.
    if len(coef) == 2:
        coef = np.array([0.0, coef[0], coef[1]])
    return coef.astype(np.float64), float(keep.mean())


def _fit_best_component(candidates, h, w):
    """Choose the best elongated component (used for a WHITE centre line)."""
    best = None
    for c in candidates:
        coef, inlier_ratio = _robust_poly(c["x"], c["y"], h)
        if coef is None:
            continue
        pred = np.polyval(coef, c["y"] / max(h - 1, 1))
        residual = float(np.median(np.abs(c["x"] - pred)))
        score = (c["height"] / h * np.sqrt(c["area"]) * max(inlier_ratio, 0.1)
                 / (1.0 + residual))
        if best is None or score > best[0]:
            best = (score, coef, c, inlier_ratio, residual)
    if best is None:
        return None
    _, coef, comp, inlier_ratio, residual = best
    return {"coef": coef, "confidence": float(np.clip(inlier_ratio * comp["height"] / h, 0, 1)),
            "miss": 0, "bbox": comp["bbox"], "residual": residual}


def _fit_boundary(mask: np.ndarray, center_coef, side: str):
    """Trace the road edge row by row, starting from the centre line.

    1. In every row take the FIRST marking on the requested side whose distance from
       the centre line is plausible for that row (the car itself is ignored).
    2. Link these points into continuous chains, so isolated blobs drop out.
    3. Fit the best chain. Above and below the seen part the curve continues as a
       straight line, so it can never bend away into the road.
    """
    h, w = mask.shape
    s = 1 if side == "right" else -1
    horizon = HORIZON * h
    max_run = 0.12 * w

    road = mask.copy()
    road[int(EGO_TOP * h):, int(EGO_X[0] * w):int(EGO_X[1] * w)] = 0

    chains = []
    for y in range(h - 1, int(h * ROI_TOP) - 1, -2):
        edges = np.diff(np.r_[False, road[y] > 0, False].astype(np.int8))
        starts, ends = np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)
        cx = np.polyval(center_coef, y / (h - 1))
        lo = MIN_GAP_K * (y - horizon)
        hi = MAX_GAP_K * (y - horizon) + 0.10 * w
        hits = []
        for a, b in zip(starts, ends):
            x = 0.5 * (a + b - 1)
            if 3 <= b - a <= max_run and lo < s * (x - cx) < hi:
                hits.append(x)
        if not hits:
            continue
        x = min(hits, key=lambda v: s * (v - cx))          # nearest to the centre line

        best, best_err = None, None
        for c in chains:
            x_last, y_last = c[-1]
            dy = y_last - y
            if dy > 0.08 * h:
                continue
            slope = 0.0
            if len(c) >= 6:
                slope = (c[-1][0] - c[-6][0]) / max(c[-6][1] - c[-1][1], 1)
            err = abs(x - (x_last + slope * dy))
            if err < 0.015 * w + 1.5 * dy and (best_err is None or err < best_err):
                best, best_err = c, err
        if best is None:
            chains.append([(x, y)])
        else:
            best.append((x, y))

    def span(c):
        return c[0][1] - c[-1][1]

    chains = [c for c in chains if len(c) >= 10 and span(c) >= MIN_BOUNDARY_SPAN * h]
    if not chains:
        return None
    # long chains win; chains that reach close to the car count more
    chain = max(chains, key=lambda c: span(c) * (0.5 + c[0][1] / h))

    pts = np.array(chain, dtype=np.float64)
    x, t = pts[:, 0], pts[:, 1] / (h - 1)
    t_low, t_high = t.max(), t.min()
    local = np.polyfit(t, x, 4)

    # extend both ends with straight lines, then fit one polynomial over the whole ROI
    ts = np.linspace(ROI_TOP, 1.0, 80)
    inside = np.clip(ts, t_high, t_low)
    xs = np.polyval(local, inside)
    for end, sel, nb in ((t_low, ts > t_low, t > t_low - 0.12),
                         (t_high, ts < t_high, t < t_high + 0.08)):
        slope = np.polyfit(t[nb], x[nb], 1)[0]
        xs[sel] = np.polyval(local, end) + slope * (ts[sel] - end)
    coef = np.polyfit(ts, xs, 4)

    residual = float(np.median(np.abs(x - np.polyval(coef, t))))
    return {"coef": coef, "confidence": float(np.clip(span(chain) / (0.35 * h), 0, 1)),
            "miss": 0, "bbox": None, "residual": residual,
            "t_top": float(max(ROI_TOP, t_high - 0.02))}


def _fit_row_centres(mask: np.ndarray, h: int, w: int):
    """Build one centre sample per image row from thin marking runs.

    For a double-yellow centreline, the median of the two strokes estimates the
    logical centre and prevents either stripe from being treated as a boundary.
    """
    xs, ys = [], []
    y_start = int(h * ROI_TOP)
    max_run = max(8, int(0.075 * w))
    for y in range(y_start, h):
        row = mask[y] > 0
        edges = np.diff(np.r_[False, row, False].astype(np.int8))
        starts = np.flatnonzero(edges == 1)
        ends = np.flatnonzero(edges == -1)
        samples = []
        for a, b in zip(starts, ends):
            if 1 <= b - a <= max_run:
                samples.extend(range(int(a), int(b)))
        if samples:
            xs.append(float(np.median(samples)))
            ys.append(float(y))
    coef, ratio = _robust_poly(xs, ys, h)
    if coef is None:
        return None
    coverage = (max(ys) - min(ys)) / max(h, 1) if ys else 0.0
    if coverage < 0.18:
        return None
    return {"coef": coef, "confidence": float(np.clip(ratio * coverage, 0, 1)),
            "miss": 0, "bbox": None, "residual": 0.0}


def _combine_yellow_components(candidates, h, w):
    """Fit the logical centre of a double-yellow marking from its two paint strokes.

    The two yellow strokes are combined by selecting the strongest nearby components
    and fitting their union. This avoids treating the second stripe as a road boundary.
    """
    valid = [c for c in candidates if c["height"] >= max(8, int(0.055 * h))]
    if not valid:
        return None
    # Retain a few strongest elongated yellow components. The double stripe is usually
    # represented by two components; using their union estimates the centre of the pair.
    valid.sort(key=lambda c: c["height"] * np.sqrt(c["area"]), reverse=True)
    chosen = valid[:4]
    xs = np.concatenate([c["x"] for c in chosen])
    ys = np.concatenate([c["y"] for c in chosen])
    coef, ratio = _robust_poly(xs, ys, h)
    if coef is None:
        return None
    return {"coef": coef, "confidence": float(np.clip(ratio * min(1.0, np.ptp(ys) / (0.45 * h)), 0, 1)),
            "miss": 0, "bbox": None, "residual": 0.0}


def _road_view(frame: np.ndarray):
    """(off_road, side_with_more_asphalt) measured in the area in front of the car."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    h, w = hsv.shape[:2]
    dark = hsv[:, :, 2] < DARK_V
    ahead = dark[int(0.50 * h):int(EGO_TOP * h), int(0.20 * w):int(0.80 * w)]
    low = dark[int(0.50 * h):, :]
    left, right = low[:, :w // 2].mean(), low[:, w // 2:].mean()
    return bool(ahead.mean() < MIN_ROAD_FRAC), ("left" if left >= right else "right")


def _distance(a, b, w):
    """Mean horizontal distance between two curves near the car, as a fraction of width."""
    t = np.array([0.65, 0.75, 0.85])
    return float(np.mean(np.abs(np.polyval(a["coef"], t) - np.polyval(b["coef"], t))) / w)


def _gate(state, name, new, w):
    """Reject a detection that jumps away from the history, until it proves stable."""
    old = state.get(name)
    pending = state["pending"]
    if old is None or new is None or _distance(old, new, w) <= MAX_JUMP_FRAC:
        pending.pop(name, None)
        return new
    last, count = pending.get(name, (None, 0))
    count = count + 1 if last is not None and _distance(last, new, w) < 0.08 else 1
    if count >= CONFIRM_FRAMES:
        pending.pop(name, None)
        state[name] = None          # accept the new position without blending
        return new
    pending[name] = (new, count)
    return None


def _smooth_track(old, new, alpha=0.68):
    if new is None:
        if old is None:
            return None
        missed = dict(old)
        missed["miss"] = old.get("miss", 0) + 1
        missed["confidence"] = old.get("confidence", 0.0) * 0.97
        return None if missed["miss"] > MAX_HOLD else missed
    if old is None or old.get("miss", 0) > 2:
        return new
    a = alpha * (0.45 + 0.55 * new.get("confidence", 0.5))
    out = dict(new)
    out["coef"] = a * new["coef"] + (1.0 - a) * old["coef"]
    out["confidence"] = min(1.0, 0.65 * new["confidence"] + 0.35 * old.get("confidence", 0.0))
    out["miss"] = 0
    return out


def new_tracker():
    """Create once before the video loop."""
    return {"center": None, "left": None, "right": None, "shape": None, "pending": {}}


def detect_lanes(frame: np.ndarray, side: Optional[str] = None,
                 center_color: Optional[str] = None, debug: bool = False,
                 prior_center: Optional[dict] = None):
    """Detect curved centre and one road boundary from a single BGR frame.

    Returns a dictionary with curve models, masks (if debug=True), and image geometry.
    A curve model contains "coef" for x = np.polyval(coef, t), t = y/(h-1).
    The centre has 3 coefficients, the boundary has 5.
    """
    if frame is None or frame.ndim != 3 or frame.shape[2] != 3:
        raise ValueError("frame must be a non-empty BGR image with shape (H,W,3)")
    side = SIDE if side is None else side.lower()
    if side not in ("left", "right"):
        raise ValueError("side must be 'left' or 'right'")
    center_color = CENTER_COLOR if center_color is None else center_color.lower()
    if center_color not in ("yellow", "white", "unknown"):
        raise ValueError("center_color must be yellow, white, or unknown")
    h, w = frame.shape[:2]
    yellow, white, pink = _make_masks(frame)
    min_h = max(10, int(MIN_COMPONENT_HEIGHT * h))
    max_w = max(18, int(MAX_COMPONENT_WIDTH_FRAC * w))
    yc = _component_candidates(yellow, min_h, max(w, 1))
    wc = _component_candidates(cv2.bitwise_or(white, pink), min_h, max_w)

    center = None
    if center_color in ("yellow", "unknown"):
        # Row-wise sampling is more reliable than connected-component fitting here:
        # the two yellow strokes may touch near the horizon or be split by shadows.
        center = _fit_row_centres(yellow, h, w)
        if center is None:
            center = _combine_yellow_components(yc, h, w)
    if center is None and center_color in ("white", "unknown"):
        # For white-centre tasks, use the strongest white component.
        center = _fit_best_component(_component_candidates(white, min_h, max_w), h, w)

    boundary = None
    reference = center if center is not None else prior_center
    if reference is not None:
        boundary = _fit_boundary(cv2.bitwise_or(white, pink), reference["coef"], side)
    result = {"center": center, "left": None, "right": None,
              "height": h, "width": w, "side": side}
    result[side] = boundary
    if debug:
        result["debug_masks"] = {"yellow": yellow, "white": white, "pink": pink,
                                 "boundary": cv2.bitwise_or(white, pink)}
    return result


def track_lanes(frame: np.ndarray, state: dict, side: Optional[str] = None,
                center_color: Optional[str] = None, debug: bool = False):
    """Detect and temporally smooth lane curves. `state` comes from new_tracker().

    Extra keys in the result:
        lost         True when the current view cannot be trusted (lines come from history)
        lost_frames  number of such frames in a row
        recover_side "left"/"right": where the road is, frozen when the car got lost
    """
    result = detect_lanes(frame, side=side, center_color=center_color, debug=debug,
                          prior_center=state.get("center"))
    active_side = result["side"]
    other_side = "left" if active_side == "right" else "right"
    state[other_side] = None
    off_road, road_side = _road_view(frame)
    width = frame.shape[1]

    if off_road:
        state["pending"].clear()
        center, boundary = None, None          # learn nothing from this frame
    else:
        center = _gate(state, "center", result["center"], width)
        boundary = _gate(state, active_side, result[active_side], width)
        if center is None and result["center"] is not None:
            boundary = None                    # it was measured from a rejected centre

    state["center"] = _smooth_track(state.get("center"), center)
    state[active_side] = _smooth_track(state.get(active_side), boundary)
    state["shape"] = frame.shape[:2]

    lost = off_road or (center is None and boundary is None)
    state["lost_frames"] = state.get("lost_frames", 0) + 1 if lost else 0
    if state["lost_frames"] <= 1:
        state["recover_side"] = road_side
    result.update(center=state["center"], lost=lost, lost_frames=state["lost_frames"],
                  recover_side=state["recover_side"] if lost else None)
    result[active_side] = state[active_side]
    return result


def draw_lanes(frame: np.ndarray, result: dict, thickness: int = 4,
               show_debug: bool = False):
    """Draw fitted curved lines. Fresh detections are solid; remembered lines are thin."""
    overlay = frame.copy()
    h, w = frame.shape[:2]
    colors = {"center": (0, 255, 0), "left": (255, 80, 0), "right": (0, 0, 255)}
    for name in ("center", "left", "right"):
        model = result.get(name)
        if model is None:
            continue
        coef = model["coef"]
        t0 = model.get("t_top", ROI_TOP)
        ts = np.linspace(t0, 0.995, 160)
        ys = np.clip(np.round(ts * (h - 1)).astype(int), 0, h - 1)
        xs = np.round(np.polyval(coef, ts)).astype(int)
        valid = (xs >= 0) & (xs < w)
        pts = np.column_stack((xs[valid], ys[valid])).reshape(-1, 1, 2)
        if len(pts) >= 2:
            thick = thickness if model.get("miss", 0) == 0 else max(1, thickness // 2)
            cv2.polylines(overlay, [pts], False, colors[name], thick, cv2.LINE_AA)
    if show_debug and "debug_masks" in result:
        masks = result["debug_masks"]
        panel = np.zeros_like(frame)
        panel[:, :, 2] = masks["yellow"]
        panel[:, :, 1] = masks["white"]
        panel[:, :, 0] = masks["pink"]
        overlay = cv2.addWeighted(overlay, 0.82, panel, 0.55, 0)
    return overlay


# Backwards-compatible aliases for code that used the old naming convention.
def draw_three_lines(frame, result, thickness=4):
    return draw_lanes(frame, result, thickness=thickness)


def track_lines(frame, frame_shape=None, state=None, center_color=None, side=None, **kwargs):
    """Compatibility wrapper for the new API.

    IMPORTANT: first argument is now the BGR frame, not HoughLinesP output.
    Use: result = track_lines(frame, state=tracker, side='right').
    """
    if state is None:
        raise ValueError("Pass state=new_tracker(); track_lines now expects the BGR frame")
    return track_lanes(frame, state, side=side, center_color=center_color)