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
PIXEL_PIN = board.D18
NUM_PIXELS = 24
ORDER = neopixel.GRBW
BRIGHTNESS = 0.5

IMG_W, IMG_H = 3280, 2464

EXPECTED_PARTS = 24          # number of connectors that should be found
PARTS_PER_ROW = 6            # number of connectors that should be in each row

MIN_AREA = 2000
MAX_AREA = 8000

Z = 450

TRAY_LONG_MM, TRAY_SHORT_MM = 185.6, 146.6
TRAY_AREA_TOL = 0.20

WARMUP_S = 2
UNDISTORT = True
DEBUG_IMAGE = True          # True = print row-by-row status and save "rect-fil-contours.png"

# Connector and strip settings
CONN_LONG_MM = 16.03
CONN_SHORT_MM = 7.62
ANGLE_TOL_DEG = 3.0
POS_TOL_MM = 3.0
EDGE_MARGIN_MM = 1.0
MIN_INSIDE_FRACTION = 1.0    # share of a connector rectangle that must lie inside its strip
FRACTION_EPS = 1e-3          # float tolerance so that exactly 100 % is not missed by rounding noise

# Tray layout from the DXF
ROW_U_MIN_MM, ROW_U_MAX_MM = -81.84, 81.83
ROW_EDGE_V_MM = [-63.97, -2.50, 2.50, 63.97]
ROW_INWARD = [1, -1, 1, -1]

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

K = np.array([[fx, 0, cx - 1],
              [0, fy, cy - 1],
              [0,  0,  1]])
dist = np.array([k1, k2, p1, p2, 0.0])

PX_PER_MM = fx / Z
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
    """How many levels below root_idx the contour idx sits in the contour tree.
    None if idx is not inside root_idx."""
    depth = 0
    parent = hier[idx][3]
    while parent != -1:
        depth += 1
        if parent == root_idx:
            return depth
        parent = hier[parent][3]
    return None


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
    a = math.radians(ANGLE_TOL_DEG)
    return CONN_SHORT_MM * math.cos(a) + CONN_LONG_MM * math.sin(a) + POS_TOL_MM


def build_strips(centre, eu, ev, px_per_mm):
    """Four strip polygons (4 x 2 int arrays, image pixels), one per row."""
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


def inside_fraction(part_cnt, strip_poly):
    """Share of the part's minAreaRect that lies inside the strip (0..1).
    Uses cv2.intersectConvexConvex on the two convex polygons."""
    box = cv2.boxPoints(cv2.minAreaRect(part_cnt)).astype(np.float32)
    strip = strip_poly.astype(np.float32)
    box_area = cv2.contourArea(box)
    if box_area <= 0:
        return 0.0
    inter_area, _ = cv2.intersectConvexConvex(box, strip)
    return float(inter_area) / box_area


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
    img = picam2.capture_array("main")

finally:
    picam2.stop()
    pixels.fill((0, 0, 0, 0))
    pixels.show()

if img.shape[1] != IMG_W or img.shape[0] != IMG_H:
    raise RuntimeError(f"Image is {img.shape[1]}x{img.shape[0]}, the calibration is for {IMG_W}x{IMG_H}")

if UNDISTORT:
    img = cv2.undistort(img, K, dist, None, K)

# ----------------------------------------------------------------------------
# Threshold and contours
# ----------------------------------------------------------------------------
gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
ret, thresh = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
closing = cv2.morphologyEx(thresh, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))

cnts, hierarchy = cv2.findContours(closing, cv2.RETR_TREE, cv2.CHAIN_APPROX_TC89_L1)
hier = hierarchy[0] if hierarchy is not None else []

# ----------------------------------------------------------------------------
# Tray + size filter
# ----------------------------------------------------------------------------
tray_idx = find_tray(cnts)
tray_OK = tray_idx is not None

part_cnts = []
for i, c in enumerate(cnts):
    area = cv2.contourArea(c)
    if not (MIN_AREA < area < MAX_AREA):
        continue
    depth = tree_depth_below(i, tray_idx, hier) if tray_OK else None
    if depth is None:
        continue
    part_cnts.append(c)

count = len(part_cnts)
count_OK = (count == EXPECTED_PARTS)

# ----------------------------------------------------------------------------
# Row check (only if tray found and 24 connectors counted)
# ----------------------------------------------------------------------------
strips = []
part_row = [None] * count       # row index (0..3) each part lies in, None = in no strip
row_counts = [0] * len(ROW_EDGE_V_MM)
fail_reason = None

if not tray_OK:
    fail_reason = "tray not found"
elif not count_OK:
    fail_reason = f"count is {count}, expected {EXPECTED_PARTS}"
else:
    centre, eu, ev = tray_frame(cnts[tray_idx])
    strips = build_strips(centre, eu, ev, PX_PER_MM)

    for p, c in enumerate(part_cnts):
        fractions = [inside_fraction(c, s) for s in strips]
        best = int(np.argmax(fractions))
        if fractions[best] >= MIN_INSIDE_FRACTION - FRACTION_EPS:
            part_row[p] = best
            row_counts[best] += 1

    n_outside = sum(1 for r in part_row if r is None)
    rows_OK = [n == PARTS_PER_ROW for n in row_counts]

    if n_outside > 0:
        fail_reason = f"{n_outside} connector(s) not inside a row strip"
    elif not all(rows_OK):
        fail_reason = "wrong number of connectors in a row"

overall_OK = fail_reason is None

# ----------------------------------------------------------------------------
# Result
# ----------------------------------------------------------------------------
if DEBUG_IMAGE:
    print(f"count_OK = {count_OK} ({count}/{EXPECTED_PARTS} connectors), tray_OK = {tray_OK}")
    if strips:
        for r, n in enumerate(row_counts, start=1):
            print(f"Row {r}: {n}/{PARTS_PER_ROW} connectors inside strip -> {'OK' if n == PARTS_PER_ROW else 'NOT OK'}")
        print(f"Outside all strips: {sum(1 for r in part_row if r is None)}")
    if fail_reason:
        print(f"Reason: {fail_reason}")
print("OK" if overall_OK else "NOT OK")

# ----------------------------------------------------------------------------
# Optional debug image
# ----------------------------------------------------------------------------
if DEBUG_IMAGE:
    debug = img.copy()
    if tray_OK:
        cv2.drawContours(debug, cnts, tray_idx, (255, 0, 0), 3)     # tray outline, blue

    row_colours = [(0, 0, 255), (0, 255, 0), (0, 165, 255), (255, 0, 255)]
    for r, poly in enumerate(strips):
        cv2.polylines(debug, [poly], True, row_colours[r], 3)
        cv2.putText(debug, f"R{r + 1}: {row_counts[r]}/{PARTS_PER_ROW}",
                    (int(poly[:, 0].min()) + 10, int(poly[:, 1].min()) - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.5, row_colours[r], 3, cv2.LINE_AA)

    for p, c in enumerate(part_cnts):
        box = np.int32(cv2.boxPoints(cv2.minAreaRect(c)))
        if strips:
            colour = (0, 255, 0) if part_row[p] is not None else (0, 0, 255)   # green = in strip, red = outside
        else:
            colour = (0, 255, 255)                                             # no check done
        cv2.drawContours(debug, [box], 0, colour, 2)

    status = "OK" if overall_OK else f"NOT OK: {fail_reason}"
    cv2.putText(debug, status, (40, 80), cv2.FONT_HERSHEY_SIMPLEX, 1.5,
                (0, 255, 0) if overall_OK else (0, 0, 255), 3, cv2.LINE_AA)
    cv2.imwrite("rect-fil-contours.png", debug)