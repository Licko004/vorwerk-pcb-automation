import os
os.environ["QT_QPA_PLATFORM"] = "wayland"

import math
import time

import cv2 as cv2
import numpy as np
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

Z = 450                      # camera -> pick plane distance in mm (must match the setup!)

# Speed options (camera setup unchanged)
WARMUP_S = 2                 # time for auto exposure / white balance to settle after camera start
UNDISTORT = True            # True = apply the MATLAB lens correction before detection

# Black tray (outer size), used to find the tray contour by its area
TRAY_LONG_MM, TRAY_SHORT_MM = 185.6, 146.6
TRAY_AREA_TOL = 0.20         # allowed relative deviation of the measured tray area

# Connector and strip settings
CONN_LONG_MM = 16.03         # long side of the connector
CONN_SHORT_MM = 7.62         # short side of the connector
ANGLE_TOL_DEG = 3.0          # allowed rotation of a connector            -> strip thickness
POS_TOL_MM = 3.0            # allowed offset away from the pocket wall   -> strip thickness
EDGE_MARGIN_MM = 1.0         # strip also reaches this far OUTSIDE the pocket edge (absorbs tray-frame error)
MIN_INSIDE_FRACTION = 1.0    # share of a connector that must lie inside its strip (not used yet)

# Tray layout from the DXF. Tray centre = origin, u along the long axis (to the right in the image),
# v along the short axis (downward in the image), all in mm.
ROW_U_MIN_MM, ROW_U_MAX_MM = -81.84, 81.83        # outer edge of the first / last column
ROW_EDGE_V_MM = [-63.97, -2.50, 2.50, 63.97]      # pocket edge on the connector side, rows 1..4 (top to bottom)
ROW_INWARD = [1, -1, 1, -1]                       # direction the strip extends from that edge (+1 = down, -1 = up)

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

# Expected tray contour area in pixels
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


def tray_frame(tray_cnt):
    """Tray centre and unit axes in image coordinates.
    eu: along the long side (pointing to the right), ev: perpendicular (pointing down)."""
    rect = cv2.minAreaRect(tray_cnt)
    box = cv2.boxPoints(rect)
    e1, e2 = box[1] - box[0], box[2] - box[1]
    long_edge = e1 if np.linalg.norm(e1) >= np.linalg.norm(e2) else e2
    eu = long_edge / np.linalg.norm(long_edge)
    if eu[0] < 0:
        eu = -eu
    ev = np.array([-eu[1], eu[0]])
    return np.array(rect[0], dtype=float), eu, ev


def strip_thickness_mm():
    """Thickness of a strip: a connector rotated by ANGLE_TOL_DEG and shifted by POS_TOL_MM still fits."""
    a = math.radians(ANGLE_TOL_DEG)
    return CONN_SHORT_MM * math.cos(a) + CONN_LONG_MM * math.sin(a) + POS_TOL_MM


def build_strips(centre, eu, ev, px_per_mm):
    """Four strip polygons (4 x 2 int arrays, image pixels), one per row.
    The long side of each strip lies on the connector-side pocket edge of its row."""
    t = strip_thickness_mm()
    strips = []
    for edge_v, inward in zip(ROW_EDGE_V_MM, ROW_INWARD):
        v_outer = edge_v - inward * EDGE_MARGIN_MM
        v_inner = edge_v + inward * t
        corners_mm = [(ROW_U_MIN_MM, v_outer), (ROW_U_MAX_MM, v_outer),
                      (ROW_U_MAX_MM, v_inner), (ROW_U_MIN_MM, v_inner)]
        pts = [centre + (u * eu + v * ev) * px_per_mm for u, v in corners_mm]
        strips.append(np.int32(np.round(pts)))
    return strips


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
    img = picam2.capture_array("main")   # straight into memory, BGR order for OpenCV

finally:
    picam2.stop()
    pixels.fill((0, 0, 0, 0))     # all channels off
    pixels.show()

if img.shape[1] != IMG_W or img.shape[0] != IMG_H:
    raise RuntimeError(f"Image is {img.shape[1]}x{img.shape[0]}, the calibration is for {IMG_W}x{IMG_H}")

if UNDISTORT:
    img = cv2.undistort(img, K, dist, None, K)

# ----------------------------------------------------------------------------
# Find the tray
# ----------------------------------------------------------------------------
gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

# Inverted Otsu: the tray is the white region
ret, thresh = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
closing = cv2.morphologyEx(thresh, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))

# The tray outline is an outer contour, so RETR_EXTERNAL is enough here
cnts, _ = cv2.findContours(closing, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_TC89_L1)
tray_idx = find_tray(cnts)

# ----------------------------------------------------------------------------
# Draw the strips
# ----------------------------------------------------------------------------
if tray_idx is None:
    print("Tray not found, no strips drawn")
else:
    centre, eu, ev = tray_frame(cnts[tray_idx])
    strips = build_strips(centre, eu, ev, PX_PER_MM)

    cv2.drawContours(img, cnts, tray_idx, (255, 0, 0), 3)                 # tray outline, blue

    colours = [(0, 0, 255), (0, 255, 0), (0, 165, 255), (255, 0, 255)]    # rows 1..4
    for r, (poly, colour) in enumerate(zip(strips, colours), start=1):
        cv2.polylines(img, [poly], True, colour, 3)
        label_pos = (int(poly[:, 0].min()) + 10, int(poly[:, 1].min()) - 10)
        cv2.putText(img, f"R{r}", label_pos, cv2.FONT_HERSHEY_SIMPLEX, 1.5, colour, 3, cv2.LINE_AA)

    # Tray frame: centre and axes
    c_int = (int(centre[0]), int(centre[1]))
    cv2.circle(img, c_int, 8, (255, 255, 255), -1)
    cv2.line(img, c_int, (int(centre[0] + 150 * eu[0]), int(centre[1] + 150 * eu[1])), (255, 255, 255), 3)
    cv2.line(img, c_int, (int(centre[0] + 150 * ev[0]), int(centre[1] + 150 * ev[1])), (200, 200, 200), 3)

    print(f"Tray angle {math.degrees(math.atan2(eu[1], eu[0])):.2f} deg, "
          f"strip thickness {strip_thickness_mm():.2f} mm, row length {ROW_U_MAX_MM - ROW_U_MIN_MM:.2f} mm")

cv2.imwrite("tray-strips.png", img)