import avisengine
import config
import time
import cv2

import processing_frame_utils as fu
import steering as st                     # steering.py can drive on BOTH sides
from obstacles import Avoider
from obstacle_vision import ObstacleVision
from road_guard import RoadGuard
import numpy as np
car = avisengine.Car()
car.connect(config.SIMULATOR_IP, config.SIMULATOR_PORT)
USE_AVOID_OBSTACLE = False
counter = 0
debug_mode = True
time.sleep(3)                             # wait for connection
track_state = fu.new_tracker()
avoider = Avoider()
CENTER_COLOR = "yellow"  
RECOVER_STEER = 70
SLOW_SPEED = 15
# MAX_SPEED = 35                            # raise only after it drives stably
# MIN_SPEED = 18
MAX_SPEED = 50                            # raise only after it drives stably
MIN_SPEED = 18
SIDE = "right"
ROI_TOP = 0.43
MAX_MISSES = 8               # "yellow" (race), "white" (urban) or "unknown"
vision = ObstacleVision(center_color=CENTER_COLOR)
vis = None                                # camera obstacle result of the previous frame
USE_ROAD_GUARD = True                     # settings are at the top of road_guard.py
guard = RoadGuard()
steer = 0.0
r = None
prev_speed = 20.0  
tracker = fu.new_tracker()

fu.SIDE = "right"
try:
    car.setSensorAngle(30)
    while True:
        counter += 1
        car.getData()                     # needed every loop for image and sensors
        if counter <= 4:
            continue

        sensors = car.getSensors()        # [left, middle, right]
        image = car.getImage()

        
        cx = None
        vp_err = None
        edge_x = None

        if r is not None:
            H_img, W_img = image.shape[:2]

            center_x = st.lane_x_at(
                r.get("center"), H_img - 1, image.shape
            )

            if center_x is not None and r["center"].get("miss", 0) <= 2:
                cx = center_x / W_img

            right_x = st.lane_x_at(
                r.get("right"), H_img - 1, image.shape
            )

            if right_x is not None and r["right"].get("miss", 0) <= 2:
                edge_x = right_x / W_img

            try:
                vp = st.lane_vanishing_point(r, image.shape)
                if vp is not None:
                    vp_err = (vp[0] - W_img / 2) / W_img
            except (KeyError, TypeError, ValueError):
                vp_err = None

        # fu.SIDE = "right"
        

        
        # r = fu.track_lanes(
        #     image,
        #     tracker,
        #     side="right",
        #     center_color="yellow"
        # )
        r = fu.track_lanes(image, tracker, side=fu.SIDE)

        curve = 0.0
        if r["lost"]:
            # first 3 bad frames: keep the last command; after that, turn back to the road
            if r["lost_frames"] > 3:
                steer = -RECOVER_STEER if r["recover_side"] == "left" else RECOVER_STEER
                speed = SLOW_SPEED
            else:
                speed = prev_speed
        else:
            W_img = image.shape[1]
            slopes = []
            for key in ("center", "right"):
                l = r.get(key)
                if l is None or l.get("miss", 0) > 3:
                    continue
                slopes.append((np.polyval(l["coef"], 0.70) - np.polyval(l["coef"], 0.995)) / W_img)
            if slopes:
                curve = float(np.mean(slopes))

            steer = st.find_steer(r, image, side=fu.SIDE, speed=prev_speed)
            turn_demand = max(abs(steer) / 40.0, abs(curve) * 6.0)
            speed = max(MIN_SPEED, int(MAX_SPEED - (MAX_SPEED - MIN_SPEED) * min(1.0, turn_demand)))

            if USE_ROAD_GUARD:                          # only acts when the car reaches a lane line
                steer, speed = guard.apply(image, steer, speed, r, curve)

        if USE_ROAD_GUARD:                              # always last: never drive onto the grass
            steer, speed = guard.keep_on_road(image, steer, speed, r.get("recover_side"))

        car.setSteering(int(steer))
        car.setSpeed(int(speed))
        prev_speed = speed

        print("curve=%+.2f steer=%+.0f speed=%d guard=%s" % (curve, steer, speed, guard.info.get("state", "")))
        if debug_mode:
            # view = fu.draw_three_lines(image, r)
                        
            view = fu.draw_lanes(image, r)
            if USE_ROAD_GUARD:
                view = guard.draw(view)
            cv2.imshow('frames', view)
        if cv2.waitKey(1) == ord('q'):                  # was 10 → saves ~9 ms / frame
            break
finally:
    car.stop()