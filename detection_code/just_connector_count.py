import os
os.environ["QT_QPA_PLATFORM"] = "wayland"

import cv2 as cv2
import numpy as np
import time
import board
import neopixel

# ----------------------------------------------------------------------------
# Settings
# ----------------------------------------------------------------------------
PIXEL_PIN = board.D18        # pin that the NeoPixel ring is connected to
NUM_PIXELS = 24              # your ring has 24 LEDs
ORDER = neopixel.GRBW        # RGBW ring
BRIGHTNESS = 0.5             # 1 = full brightness

# The MATLAB calibration is only valid at exactly this resolution / sensor mode
IMG_W, IMG_H = 3280, 2464

EXPECTED_PARTS = 24          # number of connectors that should be found

# Size filter on the contour area (cv2.contourArea, in px^2 at 3280x2464).
# This is the area of the part itself, so it does not depend on how the part is rotated.
# It is smaller than the old bounding-rectangle area, so tune it (see the commented print in the filter loop).
MIN_AREA = 2000
MAX_AREA = 8000

Z = 450                      # camera -> pick plane distance in mm (must match the setup!)

# Black tray (outer size). A part only counts if its contour lies inside the tray contour in the tree.
TRAY_LONG_MM, TRAY_SHORT_MM = 185.6, 146.6
TRAY_AREA_TOL = 0.20         # allowed relative deviation of the measured tray area (rim height, rounded corners)

# Speed options
WARMUP_S = 2                 # time for auto exposure / white balance to settle after camera start
UNDISTORT = True            # lens correction is not needed just to count parts; True costs extra time at 8 MP
DEBUG_IMAGE = False          # True = draw the result and save "rect-fil-contours.png" (slow at 8 MP)

# ----------------------------------------------------------------------------
# Camera calibration parameters, obtained from MATLAB (only used if UNDISTORT = True)
# ----------------------------------------------------------------------------
fx = 2562.10035596914
fy = 2562.15173894501
cx = 1649.95172923836
cy = 1228.53049286571

k1 = 0.192807898722954
k2 = -0.373987768898079
p1 = 0.000666675204719012
p2 = -0.00118704988531241

K = np.array([[fx, 0, cx - 1],           # MATLAB counts pixels from 1, OpenCV from 0
              [0, fy, cy - 1],
              [0,  0,  1]])
dist = np.array([k1, k2, p1, p2, 0.0])   # OpenCV order: k1, k2, p1, p2, k3

# Pixels per mm on the pick plane (pinhole model): fx / Z
PX_PER_MM = fx / Z
# print(f"Scale: {PX_PER_MM:.3f} px/mm  ({1 / PX_PER_MM:.4f} mm/px) at Z = {Z} mm")

# Expected tray contour area in pixels (outer size of the tray)
TRAY_AREA_PX = TRAY_LONG_MM * TRAY_SHORT_MM * PX_PER_MM ** 2


# ----------------------------------------------------------------------------
# Helper functions
# ----------------------------------------------------------------------------
def find_tray(cnts):
    """Index of the contour whose area is closest to the expected tray area, if it is within
    TRAY_AREA_TOL of it. Returns None if nothing matches."""
    best_idx, best_err = None, TRAY_AREA_TOL
    for i, c in enumerate(cnts):
        err = abs(cv2.contourArea(c) - TRAY_AREA_PX) / TRAY_AREA_PX
        if err < best_err:
            best_idx, best_err = i, err
    return best_idx


def tree_depth_below(idx, root_idx, hier):
    """How many levels below root_idx the contour idx sits in the contour tree
    (1 = direct child, 2 = grandchild, ...). None if idx is not inside root_idx."""
    depth = 0
    parent = hier[idx][3]                  # hierarchy row = [next, previous, first child, parent]
    while parent != -1:
        depth += 1
        if parent == root_idx:
            return depth
        parent = hier[parent][3]
    return None


# ----------------------------------------------------------------------------
# Hardware (full-resolution still configuration, same mode as the calibration images)
# ----------------------------------------------------------------------------
pixels = neopixel.NeoPixel(PIXEL_PIN, NUM_PIXELS, brightness=BRIGHTNESS, pixel_order=ORDER)

from picamera2 import Picamera2
picam2 = Picamera2()

config = picam2.create_still_configuration(
    main={"size": (IMG_W, IMG_H), "format": "RGB888"},
    raw={"size": (IMG_W, IMG_H)},
)
picam2.configure(config)

try:
    pixels.fill((0, 0, 0, 255))   # R, G, B, W
    pixels.show()

    picam2.start()
    time.sleep(WARMUP_S)
    img = picam2.capture_array("main")   # straight into memory, BGR order for OpenCV (no PNG write/read)

finally:
    picam2.stop()
    pixels.fill((0, 0, 0, 0))     # all channels off
    pixels.show()

if img.shape[1] != IMG_W or img.shape[0] != IMG_H:
    raise RuntimeError(f"Image is {img.shape[1]}x{img.shape[0]}, the calibration is for {IMG_W}x{IMG_H}")

if UNDISTORT:
    # Passing K as the new camera matrix keeps the scale (px/mm) unchanged.
    img = cv2.undistort(img, K, dist, None, K)

# ----------------------------------------------------------------------------
# Threshold and contours
# ----------------------------------------------------------------------------
gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

# Inverted Otsu: the tray is white, the connectors are holes inside it
ret, thresh = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)

kernel = np.ones((5, 5), np.uint8)  # square kernel for morphology operations
closing = cv2.morphologyEx(thresh, cv2.MORPH_CLOSE, kernel)

cnts, hierarchy = cv2.findContours(closing, cv2.RETR_TREE, cv2.CHAIN_APPROX_TC89_L1)
hier = hierarchy[0] if hierarchy is not None else []

# ----------------------------------------------------------------------------
# Tray + size filter
# ----------------------------------------------------------------------------
# Tray: the contour that matches the tray size. Parts must be inside it in the tree.
tray_idx = find_tray(cnts)

part_cnts = []
for i, c in enumerate(cnts):
    area = cv2.contourArea(c)
    # print(f"contour area={area:.0f}")
    if not (MIN_AREA < area < MAX_AREA):
        continue

    depth = tree_depth_below(i, tray_idx, hier) if tray_idx is not None else None
    if depth is None:
        # print(f"  -> rejected: not inside the tray (contour area {area:.0f})")
        continue
    part_cnts.append(c)

# ----------------------------------------------------------------------------
# Result
# ----------------------------------------------------------------------------
count = len(part_cnts)

if count == EXPECTED_PARTS:
    count_OK = True
else:
    count_OK = False

if tray_idx is not None:
    tray_OK = True
else:
    tray_OK = False

count_state = f"count_OK = {count_OK} ({count}/{EXPECTED_PARTS} connectors), tray_OK = {tray_OK}"
print(count_state)

# ----------------------------------------------------------------------------
# Optional debug image (slow at 8 MP, leave DEBUG_IMAGE = False in normal use)
# ----------------------------------------------------------------------------
if DEBUG_IMAGE:
    debug = img.copy()
    cv2.drawContours(debug, part_cnts, -1, (0, 255, 0), 2)
    if tray_idx is not None:
        cv2.drawContours(debug, cnts, tray_idx, (255, 0, 0), 3)     # tray outline, blue

    for c in part_cnts:
        (x, y, w, h) = cv2.boundingRect(c)
        cv2.circle(debug, (x + w // 2, y + h // 2), 5, (0, 0, 255), -1)
        box = np.int32(cv2.boxPoints(cv2.minAreaRect(c)))
        cv2.drawContours(debug, [box], 0, (0, 0, 255), 2)

    cv2.putText(debug, count_state, (40, 80), cv2.FONT_HERSHEY_SIMPLEX, 1.5,
                (0, 255, 0) if (count_OK and tray_OK) else (0, 0, 255), 3, cv2.LINE_AA)
    cv2.imwrite("rect-fil-contours.png", debug)