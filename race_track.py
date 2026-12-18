import time

import cv2
import numpy as np

import avisengine
import config
import processing_frame_utils as fu
import steering as st
from obstacles import Avoider
from obstacle_vision import ObstacleVision
from road_guard import RoadGuard

CENTER_COLOR = "yellow"       # "yellow" (race), "white" (urban) or "unknown"
SIDE = "right"                # the lane we normally drive in (also set HOME in obstacles.py)
RECOVER_STEER = 70
SLOW_SPEED = 15
MAX_SPEED = 50                # speed on a free road (lowered automatically near an obstacle)
MIN_SPEED = 18
USE_ROAD_GUARD = True
debug_mode = True
# forced dodge: while passing, turn left as long as the block is still in front of the car's right side
CLEAR_X = 0.80                # the block's left edge must be right of this (share of image width)
DODGE_NEAR = 0.52             # only when the block's lower edge is below this image row
DODGE_MIN, DODGE_GAIN, DODGE_MAX = 45, 200, 85
DODGE_SPEED = 10

car = avisengine.Car()
car.connect(config.SIMULATOR_IP, config.SIMULATOR_PORT)
time.sleep(3)

tracker = fu.new_tracker()
avoider = Avoider()
vision = ObstacleVision()
guard = RoadGuard()
fu.SIDE = st.SIDE = SIDE                  # the tracker ALWAYS stays on the home side: passing is done with
                                          # st.LANE_OFFSET (a shifted path), so the lines are never re-learned
r = None
steer_avg = 0.0
log = open("drive_log.csv", "w", buffering=1)
log.write("frame,time,state,steer_path,steer_sent,speed,guard,push,center_x,right_x,curve\n")
steer, speed, prev_speed, curve, counter = 0.0, 20.0, 20.0, 0.0, 0

try:
    car.setSensorAngle(30)
    while True:
        counter += 1
        car.getData()
        if counter <= 4:
            continue
        sensors = car.getSensors()            # [left, middle, right] in cm, 1500 = nothing
        image = car.getImage()

        # ---- 1) lines (always the same side, the offset only moves the target path)
        r = fu.track_lanes(image, tracker, side=SIDE, center_color=CENTER_COLOR)

        # ---- 2) obstacle logic -> how far the path is shifted sideways (0 = home lane, -1 = other lane)
        vis = vision.analyse(image, r)        # needs the lines: is the object inside MY lane?
        av = avoider.update(sensors, vis, steer, curve, path_err=st.PATH_ERR[0])
        st.LANE_OFFSET[0] = av["offset"]
        obstacle_busy = av["state"] != "FOLLOW" or vis["box"] is not None

        curve = 0.0
        slopes = []
        for key in ("center", "right"):
            l = r.get(key)
            if l is None or l.get("miss", 0) > 3:
                continue
            slopes.append((np.polyval(l["coef"], 0.70) - np.polyval(l["coef"], 0.995)) / image.shape[1])
        if slopes:
            curve = float(np.mean(slopes))

        # ---- 3) steering and speed
        if r["lost"] and not obstacle_busy:
            # first 3 bad frames: keep the last command; after that, turn back to the road
            if r["lost_frames"] > 3:
                steer = -RECOVER_STEER if r["recover_side"] == "left" else RECOVER_STEER
                speed = SLOW_SPEED
            else:
                speed = prev_speed
        else:
            # (an obstacle filling the view makes the tracker think "off road": do NOT run the
            #  recovery turn then, keep following the remembered lines)
            steer = st.find_steer(r, image, side=SIDE, speed=prev_speed)
            # speed follows the AVERAGE turn: quick left-right corrections cancel out and no longer slow the car
            steer_avg += 0.2 * (steer - steer_avg)
            turn_demand = max(max(0.0, abs(steer_avg) - 10) / 40.0, abs(curve) * 6.0)
            speed = max(MIN_SPEED, int(MAX_SPEED - (MAX_SPEED - MIN_SPEED) * min(1.0, turn_demand)))

        if av["speed"] is not None:
            speed = min(speed, av["speed"])       # slow down near an obstacle
        if av["stop"]:
            speed = 0

        steer_path = steer                    # before the guard changes it (for the log)

        # ---- 4) road guard: it only knows the RIGHT lane. Off while passing on the left, and off in the
        #         home lane while an obstacle is in view (the obstacle cuts the road mask).
        guard_on = USE_ROAD_GUARD and not r["lost"] and av["lane"] == "home"
        if vis["box"] is not None:
            guard_on = False
        if guard_on:
            steer, speed = guard.apply(image, steer, speed, r, curve)
        else:
            guard.push = 0.0
            guard.info = {"state": av["state"]}

        # never onto the grass (last word)
        if USE_ROAD_GUARD:
            steer, speed = guard.keep_on_road(image, steer, speed, r.get("recover_side"))

        # ---- 5) forced dodge (the path controller alone can be too slow)
        if av["state"] in ("OUT", "PASS") and vis["box"] and vis["bottom"] > DODGE_NEAR:
            overlap = CLEAR_X - vis["box"][0] / image.shape[1]
            if overlap > 0:
                speed = min(speed, DODGE_SPEED)
                if guard.escape <= 0:        # never override an escape from grass on the left
                    steer = min(steer, -min(DODGE_MAX, DODGE_MIN + DODGE_GAIN * overlap))

        car.setSteering(int(steer))
        car.setSpeed(int(speed))
        prev_speed = speed
        xs = ["" if r.get(k) is None else "%.3f" % (np.polyval(r[k]["coef"], 0.8) / image.shape[1])
              for k in ("center", "right")]
        log.write("%d,%.3f,%s,%.0f,%.0f,%.0f,%s,%.1f,%s,%s,%.3f\n" % (counter, time.monotonic(), av["state"],
                  steer_path, steer, speed, guard.info.get("state", ""), guard.push, xs[0], xs[1], curve))

        if counter % 5 == 0:
            print("%s off=%+.2f L%d M%d R%d steer=%+.0f speed=%d v=%s guard=%s" % (
                av["state"], av["offset"], *sensors, steer, speed,
                "-" if av.get("v_est") is None else "%.0f" % av["v_est"], guard.info.get("state", "")))

        if debug_mode:
            view = guard.draw(fu.draw_lanes(image, r))
            vision.draw(view, vis)
            cv2.putText(view, "%s off=%+.2f L%d M%d R%d" % (av["state"], av["offset"], *sensors),
                        (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            cv2.imshow("frames", view)
        if cv2.waitKey(1) == ord("q"):
            break
finally:
    car.stop()