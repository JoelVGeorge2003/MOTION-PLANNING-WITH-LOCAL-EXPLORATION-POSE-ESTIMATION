#!/usr/bin/env python3
"""j_all_test_16.py - ONE file: local exploration + car search + rear approach + number plate identification for the Clearpath Jackal j100 (ROS 2 Jazzy, Gazebo).

    source /opt/ros/jazzy/setup.bash && source ~/jackal_sim/smolvlm_venv/bin/activate
    pip install open-image-models onnxruntime fast-plate-ocr                 # the plate packages (small, CPU only)

THE LOCAL EXPLORATION (the Jackal drives itself; the plate OCR switches on the moment a car of the asked colour is recognised, the plate text is drawn with a
bounding box in the camera picture and the robot STOPS once the number is identified - outcome PLATE_READ):
    python3 j_all_test_16.py --explore --colour yellow --show                        # grid search of the area, stops at the car whose plate it has read
    python3 j_all_test_16.py --explore --colour red --type car --area-radius 12 --show
    python3 j_all_test_16.py --explore --colour yellow --go-rear --show              # full run: explore -> the car -> its rear -> plate reading from behind
    python3 j_all_test_16.py --explore --colour yellow --no-plate-stop --show        # keep locating, only report the plate in the FOUND line
    python3 j_all_test_16.py --explore --colour yellow --no-move --show              # dry run: the robot is never commanded
YOU DRIVE (teleop): the same picture with vehicle type + colour and the plates, the robot is never commanded:
    python3 j_all_test_16.py --ns /j100_0000 --show [--colour yellow --type car]     # live; /yolo/annotated_image;  --no-plate = without plates
    python3 j_all_test_16.py --source photo.jpg                                      # no ROS: one picture / video / camera index
THE ENGINE CLI (every option of the former j_rear_test_16.py, e.g. the colour + CLIP car type + CFV + A* run):
    python3 j_all_test_16.py rear --colour yellow --car-type sedan --execute --show
    python3 j_all_test_16.py --selftest | --plate-selftest

Parts, in this order: (1) the engine (former j_rear_test_16.py: vision, CFV, CLIP type, frontier / grid exploration, A*, rear approach, plate engine + plate
viewer, ROS node); (2) the viewer + --explore front end (former j_yolo_test_16.py).  The two parts that used to import each other are now one module.

================================  PART 1 - THE ENGINE (former j_rear_test_16.py)  ================================
j_all_test_16 rear - ONE file: find the described car, read its orientation with CFV, A* to its rear and align there.

    source /opt/ros/jazzy/setup.bash && source ~/jackal_sim/smolvlm_venv/bin/activate
    pip install openvino                                                 # once (ultralytics, open_clip, torch, CFV are already in the venv)
    python3 j_all_test_16 rear --selftest                               # no robot: OpenVINO decode, colour, A*
    python3 j_all_test_16 rear --ns /j100_0000 --colour yellow --car-type sedan --show                 # PREVIEW: never moves the robot
    python3 j_all_test_16 rear --ns /j100_0000 --colour yellow --car-type sedan --execute --show       # the real run
    python3 j_all_test_16 rear --colour red --car-type suv --ov-device GPU --scout-speed 0.35 --move-m 6 --execute --show
    python3 j_all_test_16 rear --plate-selftest                         # no robot: plate detector + OCR on a synthetic plate

Structure (one pass through the state machine):
  explore -> identify -> orientation -> plan -> (next best view when the picture is not good enough)

Version 16 (live number identification): the same live plate reader as the teleop viewer (PlateViewer) now runs in the mission too.  Every plate in the camera picture is detected
about every --plate-live-period 0.25 s and read all the time in a background thread; /live/annotated_image (and /yolo/annotated_image, --show) shows each plate box with the number
read so far ("ABC123D ?" while unsure, green when --plate-live-confirm 2 reads agree), the crop the OCR reads in the top right corner and a bottom bar; the terminal prints
"[plate] read ..." and "*** PLATE IDENTIFIED" lines and saves the picture to ~/jackal_sim/plates.  It only DISPLAYS: the mission keeps its own plate rules (--plate-stop, --plate-scope,
final check, v15 fallback).  --no-plate-live switches it off (saves CPU on a small machine).
Version 15 (plate fallback; built on v12): when the number plate cannot be read at the rear (plate_status not seen / unreadable / timeout) the robot no longer just reports
ARRIVED.  At the end it arrived at it first tries the other views of --plate-first-views (default only 'here' = the arrival view; 'here,back,close' adds a small extra
reverse of --plate-alt-back 0.6 m and a close-up to --plate-alt-close 0.85 m from the bumper).  If the number is still not read, that end is treated as the FRONT: the robot
drives round the car along its side (A* round the car block), turns to face the opposite end, reverses the usual --backup-distance and reads the plate there with the views of
--plate-views (default 'here,back,close').  The end where the number is read is the rear (ARRIVED: plate_end first / other, rear_flipped_by_plate, plate_tries); when no end gives
a number the run still ends ARRIVED with plate_both_ends_failed.  --no-plate-fallback = the v12 ending, --no-plate-other-end = other views only, never the opposite end.
Needs the run to reach the rear: with v12 use --go-rear --no-plate-stop --plate-scope car.

Version 12: the plate OCR is ALWAYS ON and ANY plate counts (--plate-scope any, default).  From the first camera frame every plate in the picture is boxed; the moment a
readable plate is in the picture (any car, or none in view of the colour test) the robot STOPS and reads the number for up to --plate-try-s 5 s; identified -> the run ends
PLATE_READ with the number; not readable in 5 s -> it goes on with the rest of the path and stops again for the next NEW readable plate once it has moved
--plate-rehold-m 1.5 m (at most --plate-holds 3 stops per run).  --plate-scope car = v11 behaviour (only a plate on a car of the asked colour AND type is read).

Version 11: the plate identification (fast-plate-ocr, a 3 MB plate-only OCR, with contrast enhancement of every crop) is part of the LOCAL EXPLORATION too:
while the robot searches (j_all_test_16.py --explore, = --find-only here) the OCR is switched on the moment a car of the asked colour (and type) is recognised, the plate
text and its bounding box appear in the camera picture and the moment the text is identified the robot STOPS and the run ends PLATE_READ (with the car position
car_xy when known).  --no-plate-stop = keep exploring / locating and report the plate in the FOUND line.  Default OCR is now fast-plate-ocr (--plate-ocr fast; PaddleOCR-VL
is --plate-ocr paddle), crops are contrast-enhanced (--plate-enhance on), the plate models are prepared BEFORE the robot moves, headless OpenCV does not crash the window.

Version 10: the plate TEXT identification (OCR) is switched on the moment OpenVINO has recognised a car of the asked COLOUR and TYPE (--plate-start colour, default):
the models load in the background, the plate detector looks inside the boxes of such cars (at most one detection per --plate-period s) and the best crops are read
while the robot drives.  The moment the text is identified (--plate-confirm reads, default 1) it is drawn with its bounding box in the camera picture and the ROBOT
STOPS (outcome PLATE_READ; --no-plate-stop = keep driving to the rear, where a final check follows).  --plate-start rear restores v9 (nothing before the rear).
Find-only (FOUND) reports the plate reads so far.

Version 9 (number plate): the number check comes LAST: first the car is identified (colour / type) and CFV has given its orientation, then the robot drives to the
rear; once it is there (and has reversed) it does just the number plate check, locally: the detector
(open-image-models yolo-v9-t-384-license-plate-end2end, ONNX, CPU) looks at --plate-frames frames, the best crops go to PaddleOCR-VL-1.5 (transformers), two
agreeing reads stop the OCR.  Nothing of it runs while searching or driving (the models are only LOADED in the background while the robot drives the last
part, --plate-preload nav|now|arrival).  The result adds plate, plate_status (read / unreadable / not seen / timeout / unavailable), plate_conf, plate_reads,
plate_box to the ARRIVED line.  If the packages are missing the plate step is skipped and the run ends as before.  --no-plate switches it off;
--plate-selftest checks the detector and the OCR on a synthetic plate (no robot).  Edge: --plate-dtype bf16|fp16, --plate-device, --plate-threads,
--plate-providers CUDAExecutionProvider, --plate-offline (after one online run the models are cached).

Version 8: after the robot has reached the rear and is aligned it reverses --backup-distance 0.5 m straight back (away from the car, heading held), then the run is DONE
(ARRIVED reports the distance behind the bumper after the reverse).

Version 7 (car box in RViz): once CFV (which end is the rear) and depth (where the block is) have fixed the car, the car block is drawn in RViz and kept
there: topic /explore/markers, namespaces car_box (translucent box), car_box_outline (floor outline), car_box_keepout (the A* keep-out round it), car_rear_edge +
car_rear_arrow (the rear end, red), car_rear_goal (final goal behind the bumper), car_box_label. These markers have no lifetime, so the box is still on screen at
the rear. The block is NOT re-estimated while driving (--no-keep-box lets the closer views move it again); only a rear check that says "front" swaps the rear end.

Version 6 (rear check): the robot first goes to a look-from point --check-dist 3.0 m behind the chosen end, reads that end with CFV (front/rear probability mass,
--check-frames 3, --check-margin 0.2) and only then drives the last metres. If CFV says that end is the FRONT the rear is the opposite end of the SAME block
(one flip, then it goes). A blocked look-from point is shortened by 1 m steps, then skipped. --no-rear-check switches the check off.

Search: the default is a basic grid search (--explore grid: 5 m cells in a 30 x 30 m square, lawnmower order, each visited cell is looked round once);
frontier exploration is --explore frontier.
  1 EXPLORE  grid search by default (see Search above); with --explore frontier: the robot picks a FRONTIER (known free floor next to unknown space,
             about --explore-step 4 m away, not near a place it has already been), plans A* to it and follows that path until the car shows up.  The camera looks all the time, also while driving.
             Between legs it turns 360 deg once (SCOUT, --scout-speed); --no-scout-turn drops the turn and goes from leg to leg without stopping.
             No frontier reachable -> a random known-free spot (--explore random uses only that); nothing at all -> --move-m straight on
             (--explore linear --max-scouts 2 is the old scout / 6 m / scout).  A blocked drive is given up (the obstacle is marked) and the
             robot looks round from where it stands.  --max-scouts (8, or 30 with --no-scout-turn) or --max-explore-s (1800 s) -> NOT_FOUND.
  2 IDENTIFY the OpenVINO detector (YOLO11) finds car boxes; the body of a box must be the asked COLOUR (CIELAB blob test) and its CLIP type the
             asked TYPE.  ONE matching frame is enough to stop (the frame is kept: ONESHOT).  Colour goes first and is cheap: the moment a fresh
             track matches it the robot is held (--hold-s) while CLIP judges the type of that same frame, then CFV runs on it.  The CFV network is
             loaded in a background thread at start (--cfv-preload), so the first match never waits for it.  A colour match that is too small for
             CLIP (< --type-min-px) becomes a lead: the next exploration drive heads that way until the car is big enough to be typed.
  3 ORIENT   the colour + type lock STOPS the robot.  CFV (cv_detection's test: original + mirror image, score >= --cfv-confidence) runs on that
             frame; if it cannot name the rear side the robot stays stopped and the next matching frame gets its own CFV try (--orient-tries 4).
             The FIRST frame that names the side is the one used: the depth of that same frame + the odometry of that instant give the car pose.
  4 PLAN     A* around the (inflated) car and every obstacle the depth camera has seen, first to a look-from point --check-dist (3 m) behind the chosen end
             (CHECK: CFV must call that end the rear, else the opposite end of the same block), then to a goal --rear-clearance (1 m) behind the rear
             bumper, turn to face the rear, reverse --backup-distance (0.5 m), then 6 PLATE: detect and read the number plate (v9), DONE.
             The car box stays fixed (and is drawn in RViz) while driving.
  5 NBV      next best view.  The frame is not enough when the car is cut by the picture edge, or the orientation is still not locked after the
             --orient-tries frames (head-on / tail-on, low score), or the depth cannot give the car pose.  The car has matched in each of those
             frames (or VERIFY agreed on a cut car), so a false alarm does not cost a drive.  The robot then looks for the viewpoint that shows the whole car from its side: candidates on rings round the car (radius so that the
             whole car fits the picture, at least --look-dist), scored by how broadside they see it (the CFV view label says where the axis is),
             how new the angle is, how short the A* path is and whether the place is known free floor; the best one is driven to, the robot faces
             the car and colour, type and orientation are read again.  Up to --max-views (3) viewpoints, then the car is rejected.  --no-nbv = the
             old blind side-step (--max-repos).
The older staged flow (when the one-frame plan is not possible) is: CENTER / APPROACH (face the car, drive to --look-dist, back off if the box does
not fit) -> VERIFY (the next frames must agree, a false alarm is dropped and the search goes on) -> CFV (several frames agree on the side) -> DEPTH
(3 frames, median, RANSAC side face: position, length, which end is the rear) -> A*.  Without --execute the plan is only printed and drawn (PREVIEW).
No Gazebo ground truth is used.  The robot only moves with --execute; q in the window or Ctrl+C stops it.
Topics: /live/annotated_image (what you see in --show).

================================  PART 2 - VIEWER AND --explore FRONT END (former j_yolo_test_16.py)  ================================
j_all_test_16.py - YOLO11n alone names every vehicle in the camera picture: its TYPE and its COLOUR.  You drive the Jackal (teleop),
this file never commands the robot.

    source /opt/ros/jazzy/setup.bash && source ~/jackal_sim/smolvlm_venv/bin/activate
    python3 j_all_test_16.py --ns /j100_0000 --show                       # live: window + /yolo/annotated_image
    python3 j_all_test_16.py --ns /j100_0000 --show --colour yellow --type car     # ... and mark the matches in green
    python3 j_all_test_16.py --source some_photo.jpg                      # no robot / no ROS: one image, result saved next to it
    python3 j_all_test_16.py --source 0                                   # a webcam;  --source clip.mp4 for a video

On a box:   yellow car 87%          type = the YOLO11n class (car / truck / bus / motorcycle) and its score
            colour 62%              colour = CIELAB share of the vehicle body (j_all_test_16 rear's name_colour)
YOLO11n is trained on COCO, so its "type" is the COCO vehicle class.  It cannot tell a sedan from an SUV or a sports car - for that use
jackal_car_identify.py (CLIP type).  The model runs on OpenVINO: --weights yolo11n.pt is exported once next to itself (needs ultralytics).

v11 PLATES (teleop / --source mode): number plates are found (open-image-models detector) and read (fast-plate-ocr, 3 MB, contrast-enhanced crops) in the same picture:
a yellow box with the text so far ('NYC1898 ?') and, when --plate-confirm (2) reads agree, a thick green box with the identified number; the number is also added to the
label of the vehicle it sits on ('gray car 87% | plate NYC1898'), printed in the terminal and saved as a picture in ~/jackal_sim/plates.  The plate models are prepared before the
viewer starts (the first run downloads the small OCR model).  --no-plate switches it off; the plate options of j_all_test_16 rear (--plate-ocr paddle, --plate-conf 0.4,
--plate-enhance off ...) are accepted.  Window keys: q quit.  Without the plate packages (pip install open-image-models onnxruntime fast-plate-ocr) the viewer runs as before.

EXPLORE AND LOCATE (the Jackal drives itself - no teleop).  v11: the number plate identification is part of it: the moment a car of the asked colour is
recognised the plate OCR switches on, the text with its bounding box is drawn in the camera picture and, once the text is identified, the robot STOPS
(outcome PLATE_READ; --no-plate-stop = keep locating and only report the plate in the FOUND line).  Plate options (--plate-confirm 2, --plate-ocr paddle, ...)
are passed on to j_all_test_16 rear:
    python3 j_all_test_16.py --ns /j100_0000 --explore --colour yellow --show                 # frontier exploration until a yellow car is found
    python3 j_all_test_16.py --explore --colour red --type car --area-radius 12 --show        # only look within 12 m of where it starts
    python3 j_all_test_16.py --explore --colour yellow --no-move --show                       # dry run: the plan is shown, the robot stays
The default search is a basic GRID SEARCH (--search grid): a 30 x 30 m square round the start (--grid-half 15, or --area-radius for a circle) is cut into
5 m cells (--grid-cell), and the robot visits the cell centres in lawnmower order (A* on the depth-camera obstacle map, depth steering round new
obstacles), turning 360 deg to look round in each cell; a cell it cannot reach is skipped; when every cell is done: NOT_FOUND.  The search is published
for MATLAB (CSV files in --search-out, read by view_search.m; ROS 2 topics /search/grid /search/trace /search/route, read by view_search_ros.m) and for
RViz.  --search frontier is the earlier method: the robot picks a FRONTIER (known free floor next to unknown space), plans A* to it, drives there, turns 360 deg
to look round (--no-scout-turn: goes leg to leg without turning) and repeats - the camera runs YOLO11n + the colour test all the time, also while
driving.  The moment the same vehicle matches the colour in --find-frames (3) consecutive frames the robot stops and scores the picture (whole car in
frame, seen from the side = good).  A poor view starts NEXT BEST VIEW: the robot drives to a viewpoint on a ring round the car (the car's axis comes from
the depth side face), looks again, and repeats up to --max-views (3) times or until a view reaches --view-gain (0.75).  Then it prints
    *** FOUND colour=yellow range_m=4.3 bearing_deg=-12.0 car_xy=(7.2, -1.9) car_axis_deg=91.3 view_quality=0.88 whole_car=True views=2 robot_xy=(...)
(odom frame, metres), saves the best picture (--best-view-image, default ~/jackal_sim/best_view.jpg) and the run ends (RESULT: ...).  --no-best-view
reports the first sighting as before.
CFV (the car-orientation network, loaded in the background at start) reads the FRAME THAT COMPLETES THE COLOUR LOCK at once (the first
frame with --find-frames 1) and, after the best view, the best picture again: car_view (which side of the car
is seen: front / left side / rear-left ...), rear_side_image (left / right) and, with the depth of that frame, facing_deg (the way the car faces, odom
frame) and rear_xy (the rear bumper).  --no-side skips it.  The result also has yolo_class (car / bus / truck / motorcycle: all YOLO11n knows) and body_style_guess (sedan / SUV / hatchback / van / ... guessed from
the depth-measured length and height of the whole car, length_m / height_m).  Depth also steers the drive round new obstacles (--avoid-dist).
Covered ground is not gone over again: goals only go to frontiers with unseen floor behind them, a second look-round beside an earlier one is skipped, and
when no uncovered frontier is left the run ends with NOT_FOUND (--allow-revisit keeps wandering).  RViz: rviz2 -d jackal_explore.rviz  (topics /explore/map
= explored map, /explore/markers = frontiers, goal, path, where the robot has looked round, the car; /explore/path; --no-rviz turns it off).  NOT_FOUND = the area (--area-radius) or the time (--max-explore-s) is used up.  The engine is j_all_test_16 rear
(its --find-only mode), so obstacle handling, speed limits and the slow-Gazebo timing fixes are the same.  Odometry + depth + cmd_vel only: no Nav2.

"""
import argparse
import heapq
import math
import os
import random
import re
import sys
import threading
import time
import warnings
from collections import Counter, deque, namedtuple
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np

try:
    import rclpy
    from geometry_msgs.msg import Point, PoseStamped, TwistStamped
    from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import CameraInfo, Image
    from visualization_msgs.msg import Marker, MarkerArray
except ImportError:                                       # --selftest and the simulator run without ROS
    rclpy = None
    Node = object

COCO = {'car': 2, 'bus': 5, 'truck': 7, 'motorcycle': 3}
COCO_NAMES = {v: k for k, v in COCO.items()}


def size_class(length, height, yolo='car'):
    """A rough body style from the measured size (m).  YOLO11n only knows car / bus / truck / motorcycle (COCO), so sedan / SUV / ... is a GUESS from the
    depth-measured length and the box height, valid for a whole car seen from the side.  None = not enough to say."""
    if yolo in ('bus', 'motorcycle'):
        return yolo
    if yolo == 'truck':
        return 'pickup / van' if length is not None and height is not None and length < 6.2 and height < 2.2 else 'truck'
    if length is None or height is None:
        return None
    if height > 1.85:
        return 'van / minivan'
    if height >= 1.58:
        return 'SUV'
    if height < 1.30:
        return 'sports car / coupe'
    return 'hatchback' if length < 4.25 else 'sedan'
SIBLINGS = {('red', 'maroon'), ('blue', 'navy'), ('green', 'darkgreen'), ('orange', 'brown'), ('white', 'silver'), ('silver', 'gray'),
            ('yellow', 'beige')}
PALETTE = [(60, 180, 75), (25, 25, 230), (200, 130, 0), (0, 130, 245), (180, 30, 145), (190, 190, 70), (240, 50, 230), (30, 190, 245)]
TAU = 2.0 * math.pi


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


normalize_angle = wrap


def clamp(value, limit):
    return max(-limit, min(limit, value))


# =====================================================================================================================
# the words: colour and car type
# =====================================================================================================================
COLOR_ALIASES = {
    'yellow': 'yellow',
    'gold': 'yellow',
    'golden': 'yellow',
    'amber': 'yellow|orange',
    'lime': 'lime',
    'lime green': 'lime',
    'orange': 'orange',
    'red': 'red',
    'crimson': 'red',
    'scarlet': 'red',
    'maroon': 'maroon',
    'burgundy': 'maroon',
    'wine': 'maroon',
    'dark red': 'maroon',
    'pink': 'pink',
    'magenta': 'pink',
    'purple': 'purple',
    'violet': 'purple',
    'lavender': 'purple',
    'blue': 'blue',
    'navy': 'navy',
    'navy blue': 'navy',
    'dark blue': 'navy',
    'cyan': 'cyan',
    'teal': 'cyan',
    'turquoise': 'cyan',
    'aqua': 'cyan',
    'light blue': 'cyan',
    'sky blue': 'cyan',
    'green': 'green',
    'dark green': 'darkgreen',
    'forest green': 'darkgreen',
    'olive': 'darkgreen',
    'brown': 'brown',
    'chocolate': 'brown',
    'bronze': 'brown',
    'copper': 'brown',
    'beige': 'beige',
    'tan': 'beige',
    'cream': 'beige',
    'champagne': 'beige',
    'white': 'white',
    'ivory': 'white',
    'black': 'black',
    'gray': 'gray',
    'grey': 'gray',
    'silver': 'silver',
}

STYLES = {
    'sports car': dict(aliases=['sports car', 'sport car', 'sportscar', 'supercar', 'race car', 'racecar', 'sporty'], phrases=['sports car', 'low-slung two-door sports coupe', 'supercar']),
    'sedan': dict(aliases=['sedan', 'saloon', 'four-door'], phrases=['sedan', 'four-door passenger sedan']),
    'coupe': dict(aliases=['coupe', 'coupé', 'two-door', 'muscle car'], phrases=['coupe', 'two-door coupe']),
    'hatchback': dict(aliases=['hatchback', 'hatch', 'compact car', 'city car'], phrases=['hatchback', 'small compact hatchback']),
    'wagon': dict(aliases=['station wagon', 'estate car', 'estate', 'wagon', 'shooting brake'], phrases=['station wagon', 'estate car with a long roof']),
    'suv': dict(aliases=['suv', 'crossover', '4x4', 'sport utility'], phrases=['SUV', 'tall crossover SUV']),
    'jeep': dict(aliases=['jeep', 'off-road', 'offroad', 'off road', 'land rover'], phrases=['jeep', 'boxy off-road 4x4 jeep']),
    'pickup truck': dict(aliases=['pickup truck', 'pick-up truck', 'pickup', 'pick-up'], phrases=['pickup truck', 'truck with an open cargo bed']),
    'truck': dict(aliases=['box truck', 'lorry', 'delivery truck', 'truck'], phrases=['box truck', 'delivery truck', 'lorry']),
    'van': dict(aliases=['cargo van', 'van', 'minibus', 'panel van'], phrases=['van', 'cargo van']),
    'minivan': dict(aliases=['minivan', 'mini van', 'people carrier', 'mpv'], phrases=['minivan', 'family minivan']),
    'convertible': dict(aliases=['convertible', 'cabriolet', 'roadster', 'soft top'], phrases=['convertible', 'open-top roadster']),
    'limousine': dict(aliases=['limousine', 'limo', 'stretch limo'], phrases=['limousine', 'long stretch limousine']),
    'taxi': dict(aliases=['taxi', 'cab', 'taxicab'], phrases=['taxi', 'taxi cab with a roof sign']),
    'police car': dict(aliases=['police car', 'police', 'cop car', 'cruiser', 'patrol car'], phrases=['police car', 'police cruiser with a light bar']),
    'bus': dict(aliases=['bus', 'coach', 'school bus'], phrases=['bus', 'large passenger bus']),
    'ambulance': dict(aliases=['ambulance'], phrases=['ambulance', 'emergency ambulance van']),
    'electric car': dict(aliases=['electric car', 'ev', 'tesla'], phrases=['electric car', 'modern electric sedan']),
}

def resolve_type(text):
    """'SUV' / 'saloon' / 'sports car' -> the key of STYLES ('' = any type)."""
    t = (text or '').strip().lower()
    if not t:
        return ''
    for name, s in STYLES.items():
        if t == name.lower() or t in [x.lower() for x in s['aliases']]:
            return name
    for name, s in STYLES.items():
        if any(t in x.lower() or x.lower() in t for x in s['aliases'] + [name]):
            return name
    raise ValueError(f"unknown car type '{text}'. Known: {', '.join(STYLES)}")


# CIELAB colour bands (from colour_id.py).  hue h* = atan2(b*, a*) in deg, rc = C* / (L* + 16) relative chroma, l = lightness L*.
LAB_BANDS = {
    'yellow':    dict(h=(82, 108), rc=(0.45, 3.0), l=(26, 98)),
    'lime':      dict(h=(108, 136), rc=(0.50, 3.0), l=(28, 96)),
    'orange':    dict(h=(50, 82), rc=(0.74, 3.0), l=(34, 90)),
    'red':       dict(h=(18, 50), rc=(0.90, 3.0), l=(26, 72)),
    'maroon':    dict(h=(10, 50), rc=(0.60, 3.0), l=(6, 32)),
    'pink':      dict(h=(338, 16), rc=(0.20, 0.85), l=(55, 96)),
    'purple':    dict(h=(303, 342), rc=(0.50, 3.0), l=(12, 58)),
    'blue':      dict(h=(248, 303), rc=(0.60, 3.0), l=(20, 66)),
    'navy':      dict(h=(248, 306), rc=(0.60, 3.0), l=(4, 26)),
    'cyan':      dict(h=(186, 246), rc=(0.22, 3.0), l=(40, 92)),
    'green':     dict(h=(128, 176), rc=(0.40, 3.0), l=(30, 72)),
    'darkgreen': dict(h=(124, 178), rc=(0.30, 3.0), l=(6, 34)),
    'brown':     dict(h=(40, 82), rc=(0.30, 0.76), l=(10, 50)),
    'beige':     dict(h=(66, 102), rc=(0.12, 0.38), l=(60, 96)),
    'white':     dict(h=None, c=(0, 11), l=(78, 100)),
    'black':     dict(h=None, c=(0, 40), l=(0, 22)),
    'gray':      dict(h=None, c=(0, 9), l=(30, 70)),
    'silver':    dict(h=None, c=(0, 9), l=(60, 88)),
}
HUE_RAMP, RC_RAMP, L_RAMP, C_RAMP = 6.0, 0.10, 8.0, 8.0
C_FLOOR, GLARE_L, DARK_L = 6.0, 94.0, 8.0
SENS = {                                       # blob share of the car, blob px, mean membership, solidity
    'strict': dict(frac=0.10, px=60, mu=0.70, sol=0.0),
    'normal': dict(frac=0.03, px=40, mu=0.60, sol=0.0),
    'any':    dict(frac=0.004, px=15, mu=0.55, sol=0.35),
}
NEUTRAL_SENS = dict(frac=0.30, px=100, mu=0.70, sol=0.0)      # tyres and windows are black / grey: a neutral colour needs a big share
WORK = 160


def resolve_colour(text):
    """'yellow' / 'gold' / 'amber' / 'yellow,orange' -> ['yellow'] / ['yellow', 'orange'] (a list of LAB_BANDS names; '' = any colour)."""
    out = []
    for tok in re.split(r'[,+/|]|\band\b|\bor\b', (text or '').lower()):
        tok = tok.strip()
        if not tok:
            continue
        if tok not in COLOR_ALIASES:
            raise ValueError(f"unknown colour '{tok}'. Known: {sorted(set(COLOR_ALIASES.values()))}")
        out += COLOR_ALIASES[tok].split('|')
    return list(dict.fromkeys(out))


def _shrink(img, long_side):
    h, w = img.shape[:2]
    s = min(1.0, long_side / max(h, w))
    return (cv2.resize(img, (max(1, int(w * s)), max(1, int(h * s))), interpolation=cv2.INTER_AREA) if s < 1.0 else img), s


def lab_planes(bgr):
    """float32 L*, a*, b*, C*, h* (deg) of a BGR uint8 image."""
    lab = cv2.cvtColor(bgr.astype(np.float32) / 255.0, cv2.COLOR_BGR2Lab)
    L, a, b = lab[..., 0], lab[..., 1], lab[..., 2]
    return L, a, b, np.hypot(a, b), (np.degrees(np.arctan2(b, a)) + 360.0) % 360.0


def _trap(x, lo, hi, ramp):
    below = (lo - x) / ramp if ramp > 0 else (x < lo).astype(np.float32)
    above = (x - hi) / ramp if ramp > 0 else (x > hi).astype(np.float32)
    return np.clip(1.0 - np.maximum(below, above), 0.0, 1.0)


def _hue_mu(h, lo, hi, ramp):
    width = (hi - lo) % 360.0
    centre = (lo + width / 2.0) % 360.0
    d = np.abs((h - centre + 180.0) % 360.0 - 180.0)
    return np.clip(1.0 - (d - width / 2.0) / ramp, 0.0, 1.0) if ramp > 0 else (d <= width / 2.0).astype(np.float32)


def band_mu(bd, L, C, H, tol=1.0):
    """Fuzzy membership (0..1) of every pixel in one colour band."""
    m = _trap(L, bd['l'][0], bd['l'][1], L_RAMP * tol)
    if bd['h'] is None:
        return m * _trap(C, bd['c'][0], bd['c'][1], C_RAMP * tol)
    m = m * _trap(C / (L + 16.0), bd['rc'][0], bd['rc'][1], RC_RAMP * tol) * _hue_mu(H, bd['h'][0], bd['h'][1], HUE_RAMP * tol)
    return m * _trap(C, C_FLOOR, 1e3, 3.0) * ((L < GLARE_L) & (L > DARK_L))


def name_colour(crop, valid=None, min_share=0.12):
    """Which preset colour is this car? [(name, share of the car's pixels)] best first (the car's pixels = `valid`)."""
    if crop is None or crop.size == 0 or min(crop.shape[:2]) < 4:
        return []
    small, _ = _shrink(crop, WORK)
    small = cv2.GaussianBlur(small, (0, 0), 0.9)
    L, a, b, C, H = lab_planes(small)
    h_, w_ = L.shape
    if valid is None:
        ok = np.zeros(L.shape, bool)
        ok[int(h_ * .15):int(h_ * .85) + 1, int(w_ * .05):int(w_ * .95) + 1] = True
    else:
        ok = cv2.resize(valid.astype(np.uint8), (w_, h_), interpolation=cv2.INTER_NEAREST) > 0
    n = max(1, int(ok.sum()))
    shares = [(name, float(((band_mu(bd, L, C, H) > 0.5) & ok).sum()) / n * (0.6 if name == 'black' else 1.0)) for name, bd in LAB_BANDS.items()]
    return sorted([x for x in shares if x[1] >= min_share], key=lambda x: -x[1])


class ColourSpec:
    """The asked colour as one number per car crop: ratio() >= 1.0 means 'this car has that colour' (a blob of it that is big, solid and
    certain enough for the sensitivity: strict / normal / any = a little patch is enough)."""

    def __init__(self, text, sensitivity='normal', tol=1.0):
        if sensitivity not in SENS:
            raise ValueError(f'sensitivity must be one of {sorted(SENS)}')
        self.names = resolve_colour(text)
        self.bands = [LAB_BANDS[n] for n in self.names]
        self.neutral = bool(self.bands) and all(b['h'] is None for b in self.bands)
        self.sv = NEUTRAL_SENS if self.neutral else SENS[sensitivity]
        self.tol = float(tol)

    def __bool__(self):
        return bool(self.bands)

    def ratio(self, crop, valid=None):
        if not self.bands or crop is None or crop.size == 0 or min(crop.shape[:2]) < 4:
            return 0.0
        small, _ = _shrink(crop, WORK)
        small = cv2.GaussianBlur(small, (0, 0), 0.9)
        L, a, b, C, H = lab_planes(small)
        mu = np.zeros(L.shape, np.float32)
        for bd in self.bands:
            mu = np.maximum(mu, band_mu(bd, L, C, H, self.tol))
        h_, w_ = mu.shape
        if valid is None:
            ok = np.zeros(mu.shape, bool)
            ok[int(h_ * .15):int(h_ * .85) + 1, int(w_ * .05):int(w_ * .95) + 1] = True
        else:
            ok = cv2.resize(valid.astype(np.uint8), (w_, h_), interpolation=cv2.INTER_NEAREST) > 0
        mu = mu * ok
        n = max(1, int(ok.sum()))
        on = (mu > 0.5).astype(np.uint8)
        if on.sum() == 0:
            return 0.0
        clean = (cv2.medianBlur(on * 255, 3) > 127).astype(np.uint8) if min(small.shape[:2]) >= 12 else on
        cnt, lab, stats, _ = cv2.connectedComponentsWithStats(clean, connectivity=8)
        if cnt <= 1:
            return 0.0
        areas = stats[1:, cv2.CC_STAT_AREA]
        i = 1 + int(np.argmax(areas * np.array([mu[lab == j].mean() for j in range(1, cnt)])))      # biggest AND most certain blob
        sel = lab == i
        px = int(sel.sum())
        w, h = int(stats[i, cv2.CC_STAT_WIDTH]), int(stats[i, cv2.CC_STAT_HEIGHT])
        sv = self.sv
        q = min(px / n / sv['frac'], px / sv['px'], float(mu[sel].mean()) / sv['mu'])
        if px / float(max(1, w * h)) < sv['sol']:
            q = min(q, 0.49)
        return float(min(q, 5.0))


# =====================================================================================================================
# detector: YOLO11 on OpenVINO (live_car_view.py)
# =====================================================================================================================
def parse_size(v):
    """'640' -> (640, 640); '480x640' -> (480, 640) (height x width, multiples of 32)."""
    h, _, w = str(v).lower().partition('x')
    h, w = int(h), int(w or h)
    return (max(32, round(h / 32) * 32), max(32, round(w / 32) * 32))


def ensure_ir(weights, imgsz, log=print):
    """Path of the OpenVINO .xml for `weights` (a .pt is exported once with ultralytics next to itself)."""
    w = Path(weights)
    if w.suffix == '.xml':
        return str(w)
    if w.is_dir():
        xmls = list(w.glob('*.xml'))
        if xmls:
            return str(xmls[0])
    hh, ww = parse_size(imgsz)
    d = w.with_name(f'{w.stem}_{hh}x{ww}_openvino_model')        # one folder per input size
    xml = d / (w.stem + '.xml')
    if xml.exists():
        return str(xml)
    if not w.exists() and w.suffix != '.pt':
        raise FileNotFoundError(f'{weights} not found')
    log(f'[yolo] exporting {w.name} to OpenVINO at {hh}x{ww} (one time, needs ultralytics) ...')
    import shutil
    from ultralytics import YOLO
    out = Path(YOLO(str(w)).export(format='openvino', imgsz=[hh, ww], half=False, dynamic=False, verbose=False))
    if out.is_dir():
        if d.exists():
            shutil.rmtree(d)
        shutil.move(str(out), str(d))
    xmls = list(d.glob('*.xml'))
    if not xmls:
        raise RuntimeError(f'the export produced no .xml in {out}')
    return str(xmls[0])


class OVYolo:
    def __init__(self, xml, device='AUTO', classes=('car',), conf=0.35, iou=0.5, log=print, compiled=None, threads=0, precision=''):
        import openvino as ov
        self.core = ov.Core()
        if compiled is None:
            model = self.core.read_model(xml)
            cfg = {'PERFORMANCE_HINT': 'LATENCY'}
            if threads > 0:
                cfg['INFERENCE_NUM_THREADS'] = threads
            if precision:
                cfg['INFERENCE_PRECISION_HINT'] = precision
            compiled = self.core.compile_model(model, device, cfg)
        self.cm = compiled
        shp = list(self.cm.input(0).shape)
        self.H, self.W = int(shp[2]), int(shp[3])
        self.cls = [COCO[c] for c in classes]
        self.conf, self.iou = conf, iou
        try:
            self.device_name = str(self.cm.get_property('EXECUTION_DEVICES'))
        except Exception:                                  # noqa: BLE001
            self.device_name = device
        log(f'[yolo] OpenVINO {ov.__version__} on {device} ({self.device_name}), input {self.W}x{self.H}, classes {list(classes)}')

    def preprocess(self, bgr):
        h, w = bgr.shape[:2]
        r = min(self.H / h, self.W / w)
        nh, nw = int(round(h * r)), int(round(w * r))
        padx, pady = (self.W - nw) / 2.0, (self.H - nh) / 2.0
        img = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR) if (nw, nh) != (w, h) else bgr
        canvas = np.full((self.H, self.W, 3), 114, np.uint8)
        x0, y0 = int(round(padx - 0.1)), int(round(pady - 0.1))
        canvas[y0:y0 + nh, x0:x0 + nw] = img
        blob = canvas[..., ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0
        return np.ascontiguousarray(blob), r, (x0, y0)

    def postprocess(self, raw, r, pad, shape):
        """raw: (1, 4+nc, N) or (1, N, 4+nc) YOLOv8/11 output -> [(x1, y1, x2, y2, conf, cls)] in image pixels."""
        out = np.asarray(raw)[0]
        if out.shape[0] < out.shape[1]:
            out = out.T                                    # (N, 4+nc)
        boxes, scores = out[:, :4], out[:, 4:]
        sub = scores[:, self.cls]
        best = sub.max(axis=1)
        cid = np.array(self.cls)[sub.argmax(axis=1)]
        keep = best >= self.conf
        if not keep.any():
            return []
        boxes, best, cid = boxes[keep], best[keep], cid[keep]
        x1, y1 = boxes[:, 0] - boxes[:, 2] / 2, boxes[:, 1] - boxes[:, 3] / 2
        xywh = np.column_stack((x1, y1, boxes[:, 2], boxes[:, 3]))
        idx = cv2.dnn.NMSBoxes(xywh.tolist(), best.tolist(), self.conf, self.iou)
        idx = np.array(idx).reshape(-1)
        h, w = shape[:2]
        res = []
        for i in idx:
            bx1 = float(np.clip((xywh[i, 0] - pad[0]) / r, 0, w - 1))
            by1 = float(np.clip((xywh[i, 1] - pad[1]) / r, 0, h - 1))
            bx2 = float(np.clip((xywh[i, 0] + xywh[i, 2] - pad[0]) / r, 0, w - 1))
            by2 = float(np.clip((xywh[i, 1] + xywh[i, 3] - pad[1]) / r, 0, h - 1))
            if bx2 - bx1 >= 2 and by2 - by1 >= 2:
                res.append((bx1, by1, bx2, by2, float(best[i]), int(cid[i])))
        return res

    def detect(self, bgr):
        blob, r, pad = self.preprocess(bgr)
        raw = self.cm(blob)[self.cm.output(0)]
        return self.postprocess(raw, r, pad, bgr.shape)


# =====================================================================================================================
# car type: CLIP zero-shot, image encoder on OpenVINO (live_car_view.py)
# =====================================================================================================================
class CarType:
    FALLBACKS = [('MobileCLIP-S1', 'datacompdr'), ('ViT-B-32', 'laion2b_s34b_b79k')]

    def _text_cache_path(self):
        import hashlib
        key = hashlib.md5((self.name + repr([(n, STYLES[n]['phrases']) for n in STYLES])).encode()).hexdigest()[:12]
        return Path('~/.cache/jackal_rear').expanduser() / f'clip_text_{key}.pt'

    def __init__(self, device='AUTO', model_name='MobileCLIP2-S0', pretrained='dfndr2b', log=print):
        log(f'[type] loading the CLIP car-type model {model_name} (first run downloads it) ...')
        import open_clip
        import torch
        self.torch = torch
        self.model = None
        tried = []
        for name, pre in [(model_name, pretrained)] + self.FALLBACKS:
            if (name, pre) in tried:
                continue
            tried.append((name, pre))
            try:
                m, _, preprocess = open_clip.create_model_and_transforms(name, pretrained=pre)
                self.tok = open_clip.get_tokenizer(name)
                self.model, self.preprocess, self.name = m, preprocess, f'{name}/{pre}'
                break
            except Exception as exc:                          # noqa: BLE001
                log(f'[type] could not load {name}/{pre}: {exc}')
        if self.model is None:
            raise RuntimeError('no CLIP model could be loaded (pip install open_clip_torch timm)')
        self.model.eval()
        try:
            from timm.utils import reparameterize_model
            self.model = reparameterize_model(self.model)
        except Exception:                                      # noqa: BLE001
            pass
        self.names = list(STYLES)
        feats = []
        t0 = time.monotonic()
        with torch.inference_mode():
            cache = self._text_cache_path()
            cached = None
            try:
                if cache.exists():
                    cached = torch.load(cache, map_location='cpu')
                    if tuple(cached.shape[:1]) != (len(self.names),):
                        cached = None
            except Exception:                                  # noqa: BLE001
                cached = None
            if cached is not None:
                feats = list(cached)
                log(f'[type] car-type text features loaded from {cache} ({time.monotonic() - t0:.1f} s)')
            else:
                log(f'[type] building the car-type text features for {len(self.names)} types (first run only, saved afterwards) ...')
                for k, n in enumerate(self.names, 1):
                    prompts = []
                    for ph in STYLES[n]['phrases']:
                        prompts += [f'a photo of a {ph}', f'a {ph} parked in a parking lot', f'a rendering of a {ph}']
                    f = self.model.encode_text(self.tok(prompts))
                    f = f / f.norm(dim=-1, keepdim=True)
                    mean = f.mean(dim=0)
                    feats.append(mean / mean.norm())
                    if k % 6 == 0 or k == len(self.names):
                        log(f'[type]   text features {k}/{len(self.names)} ({time.monotonic() - t0:.0f} s)')
                try:
                    cache.parent.mkdir(parents=True, exist_ok=True)
                    torch.save(torch.stack(feats), cache)
                except Exception:                              # noqa: BLE001
                    pass
            self.text = torch.stack(feats)
            self.scale = min(100.0, float(self.model.logit_scale.exp())) if hasattr(self.model, 'logit_scale') else 100.0
            size = getattr(self.model.visual, 'image_size', 224)
            size = size[0] if isinstance(size, (tuple, list)) else int(size)
            self.ov = None
            try:
                import openvino as ov
                core = ov.Core()
                conv = ov.convert_model(self.model.visual, example_input=torch.zeros(1, 3, size, size))
                self.ov = core.compile_model(conv, device, {'PERFORMANCE_HINT': 'LATENCY'})
                log(f'[type] CLIP {self.name}: image encoder on OpenVINO ({device}), {len(self.names)} car types')
            except Exception as exc:                          # noqa: BLE001
                log(f'[type] CLIP {self.name}: OpenVINO conversion failed ({exc!r}); using PyTorch on CPU')

    def probs(self, crop_bgr):
        """Probability vector over self.names for one car crop."""
        from PIL import Image
        h, w = crop_bgr.shape[:2]
        s = max(h, w)
        sq = np.full((s, s, 3), 114, np.uint8)                   # pad to a square: the centre crop of CLIP must not cut the car
        sq[(s - h) // 2:(s - h) // 2 + h, (s - w) // 2:(s - w) // 2 + w] = crop_bgr
        x = self.preprocess(Image.fromarray(cv2.cvtColor(sq, cv2.COLOR_BGR2RGB)))[None]
        torch = self.torch
        with torch.inference_mode():
            if self.ov is not None:
                f = torch.from_numpy(np.asarray(self.ov(x.numpy())[self.ov.output(0)]))
            else:
                f = self.model.encode_image(x)
            f = f / f.norm(dim=-1, keepdim=True)
            p = (self.scale * f @ self.text.T).softmax(dim=-1)[0]
        return p.numpy()


# =====================================================================================================================
# tracking (live_car_view.py): ids + light box smoothing; `fresh` = detected in THIS frame
# =====================================================================================================================
def iou(a, b):
    x1, y1, x2, y2 = max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / u if u > 0 else 0.0


class Track:
    def __init__(self, tid, box):
        self.id, self.box, self.t_seen, self.hits = tid, tuple(box), time.monotonic(), 1
        self.conf = self.peak = 0.0
        self.confirmed = self.fresh = False
        self.type_p = None                  # smoothed, for the label
        self.type_now = None                # this frame's CLIP probabilities (the decision)
        self.n_type = 0
        self.t_type = self.t_col = 0.0
        self.colour = []                    # [(name, share)] best first
        self.range = self.bearing = None    # m (depth) and deg (+ = left of the robot)
        self.colour_ok = self.type_ok = self.full = False
        self.too_small = False              # colour matches but the crop is too small for CLIP: a lead, not yet a match
        self.col_ratio = 0.0
        self.cid = None                     # the detector's COCO class id (car / bus / truck / motorcycle)


class Tracker:
    """IoU tracker with two thresholds: a track may be kept alive by weak detections (>= the detector's --conf) but only becomes
    visible once it has `confirm` hits and one detection >= conf_new.  confirm=1: one frame is enough."""

    def __init__(self, iou_min=0.3, max_age=1.0, conf_new=0.0, confirm=1, coast=0.0, smooth=1.0):
        self.tracks, self.next, self.iou_min, self.max_age = [], 1, iou_min, max_age
        self.conf_new, self.confirm, self.coast, self.smooth = conf_new, confirm, coast, smooth

    def update(self, dets):
        now = time.monotonic()
        used = set()
        for d in sorted(dets, key=lambda d: -d[4]):
            best, bi = None, self.iou_min
            for t in self.tracks:
                if t.id in used:
                    continue
                v = iou(t.box, d[:4])
                if v > bi:
                    best, bi = t, v
            if best is None:
                best = Track(self.next, d[:4])
                self.next += 1
                self.tracks.append(best)
            else:
                k = self.smooth
                best.box = tuple(k * n + (1 - k) * o for n, o in zip(d[:4], best.box))
                best.hits += 1
            best.t_seen, best.conf = now, d[4]
            if len(d) > 5:
                best.cid = int(d[5])
            best.peak = max(best.peak, d[4])
            if best.hits >= self.confirm and best.peak >= self.conf_new:
                best.confirmed = True
            used.add(best.id)
        self.tracks = [t for t in self.tracks if now - t.t_seen < (self.max_age if t.confirmed else 0.5)]
        for t in self.tracks:
            t.fresh = t.id in used
        return [t for t in self.tracks if t.confirmed and (t.fresh or now - t.t_seen <= self.coast)]


# =====================================================================================================================
# images and depth
# =====================================================================================================================
def decode_image(msg):
    enc = msg.encoding
    ch = 3 if enc in ('rgb8', 'bgr8') else 4 if enc in ('rgba8', 'bgra8') else 1
    arr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch].reshape(msg.height, msg.width, ch)
    if enc == 'rgb8':
        return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
    if enc == 'rgba8':
        return cv2.cvtColor(arr, cv2.COLOR_RGBA2BGR)
    if enc == 'bgra8':
        return cv2.cvtColor(arr, cv2.COLOR_BGRA2BGR)
    return arr[..., :3].copy() if ch >= 3 else cv2.cvtColor(arr, cv2.COLOR_GRAY2BGR)


def decode_depth(msg):
    """32FC1 (m) or 16UC1 (mm) -> float32 metres, invalid -> NaN."""
    if msg.encoding == '32FC1':
        d = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.step // 4)[:, :msg.width].copy()
    elif msg.encoding == '16UC1':
        d = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width].astype(np.float32) / 1000.0
    else:
        return None
    d[~np.isfinite(d) | (d <= 0)] = np.nan
    return d


def box_depth(depth, box, wh):
    """(median range m over the middle 40 % of the box or None, bool mask of the box's pixels within 1.2 m of it or None)."""
    if depth is None:
        return None, None
    W, H = wh
    dh, dw = depth.shape
    x1, y1, x2, y2 = box
    cx, cy, w, h = (x1 + x2) / 2, (y1 + y2) / 2, x2 - x1, y2 - y1
    u1, u2 = int((cx - .2 * w) * dw / W), int((cx + .2 * w) * dw / W) + 1
    v1, v2 = int((cy - .2 * h) * dh / H), int((cy + .2 * h) * dh / H) + 1
    p = depth[max(0, v1):min(dh, v2), max(0, u1):min(dw, u2)]
    p = p[np.isfinite(p) & (p > 0.2)]
    if p.size < 4:
        return None, None
    med = float(np.median(p))
    bu1, bu2 = max(0, int(x1 * dw / W)), min(dw, int(x2 * dw / W) + 1)
    bv1, bv2 = max(0, int(y1 * dh / H)), min(dh, int(y2 * dh / H) + 1)
    sub = depth[bv1:bv2, bu1:bu2]
    mask = np.isfinite(sub) & (np.abs(sub - med) < 1.2)
    if mask.size == 0:
        return med, None
    return med, mask


def full_box(box, width, height, margin):
    x1, y1, x2, y2 = box
    return x2 > x1 and y2 > y1 and x1 >= margin and y1 >= margin and x2 <= width - margin and y2 <= height - margin


def scale_box(box, src_wh, dst_wh):
    sx, sy = dst_wh[0] / src_wh[0], dst_wh[1] / src_wh[1]
    x1, y1, x2, y2 = box
    return (x1 * sx, y1 * sy, x2 * sx, y2 * sy)


def intrinsics_for(info, hfov_deg, dw, dh):
    """(fx, fy, cx, cy) at depth-image size, from CameraInfo (.k, .width, .height) or a horizontal FOV."""
    if info is not None and info.k[0] > 0 and info.width > 0 and info.height > 0:
        sx, sy = dw / info.width, dh / info.height
        return (info.k[0] * sx, info.k[4] * sy, info.k[2] * sx, info.k[5] * sy)
    if hfov_deg:
        fx = (dw / 2.) / math.tan(math.radians(hfov_deg) / 2.)
        return (fx, fx, dw / 2., dh / 2.)
    return None


# =====================================================================================================================
# CFV orientation (cv_detection.py): the IMAGE side the car's rear is on
# =====================================================================================================================
VIEWS = ['front', 'front-left', 'left side', 'rear-left', 'rear', 'rear-right', 'right side', 'front-right']
FLIP_INDEX = [0, 7, 6, 5, 4, 3, 2, 1]


class OVCFV:
    """The CFV network compiled by OpenVINO (same device family as the YOLO detector).  Called like the torch model: x (2,3,224,224) -> (logits, None).
    The output that matches the torch logits is found and checked at load time; any mismatch raises, and load_cfv then keeps torch."""
    BATCH = 2

    def __init__(self, torch_model, device='CPU', log=print):
        import torch
        import openvino as ov
        torch.manual_seed(0)
        xs = [torch.rand(self.BATCH, 3, 224, 224) for _ in range(3)]
        with torch.inference_mode():
            refs = []
            for x in xs:
                r = torch_model(x)
                refs.append((r[0] if isinstance(r, (tuple, list)) else r).float().numpy())
        core = ov.Core()
        self.compiled = core.compile_model(ov.convert_model(torch_model, example_input=xs[0]), device, {'PERFORMANCE_HINT': 'LATENCY'})
        self.index, report = None, []
        for k in range(len(self.compiled.outputs)):
            diffs, same = [], True
            for x, ref in zip(xs, refs):
                got = np.asarray(self.compiled(x.numpy())[self.compiled.output(k)])
                if got.shape != ref.shape:
                    same = False
                    break
                diffs.append(float(np.abs(got - ref).max()) / (1.0 + float(np.abs(ref).max())))      # relative to the logit scale
                same = same and bool((got.argmax(1) == ref.argmax(1)).all())
            report.append(f'output {k}: ' + (f'max rel diff {max(diffs):.4f}, same argmax {same}' if diffs else 'other shape'))
            if diffs and same and max(diffs) < 2e-2:
                self.index = k
                break
        if self.index is None:
            raise RuntimeError('OpenVINO CFV output does not match the torch logits (' + '; '.join(report) + ')')
        log(f'[cfv] OpenVINO {ov.__version__} on {device}: {report[-1]} -> used')

    def __call__(self, x):
        import torch
        out = self.compiled(x.numpy().astype(np.float32))
        return torch.from_numpy(np.asarray(out[self.compiled.output(self.index)]).copy()), None


def load_cfv(log=print, backend='openvino', device='CPU'):
    """ConvNeXt-small multi-task CFV model (same loading as cv_detection.py), run by OpenVINO next to the YOLO detector (torch is the fallback)."""
    import torch
    from huggingface_hub import hf_hub_download
    sys.path.insert(0, str(Path.home() / 'jackal_sim/cfv/car-orientation'))
    from models.multitask_models import ConvNextSmallMultiModel
    log('[cfv] loading ...')
    torch.set_num_threads(min(4, os.cpu_count() or 1))
    checkpoint = hf_hub_download(repo_id='fort-cyber/Car-orientation-image', filename='convnext-multi-weak.pth')
    cfv = ConvNextSmallMultiModel(SimpleNamespace(pretrained=False))
    cfv.load_state_dict(torch.load(checkpoint, map_location='cpu', weights_only=True), strict=True)
    cfv.eval()
    if backend == 'openvino':
        try:
            return OVCFV(cfv, device, log)
        except Exception as exc:                          # noqa: BLE001 - never lose the CFV over the accelerator
            log(f'[cfv] OpenVINO CFV unavailable ({exc!r}): using torch on the CPU')
    return cfv


def interpret_view(i, j, score, mirror_score, threshold):
    """-> (status, explanation, rear_side).  User calibration: the MIRROR class maps to the ORIGINAL camera image direction
    (mirror right -> rear on image LEFT, mirror left -> rear on image RIGHT); this is deliberately not a generic conversion."""
    if not all(math.isfinite(v) for v in (score, mirror_score)):
        return 'UNCERTAIN', 'Invalid model scores', None
    if min(score, mirror_score) < threshold:
        return 'UNCERTAIN', 'Low model score', None
    if j != FLIP_INDEX[i]:
        return 'UNCERTAIN', 'Original and mirror labels disagree', None
    if j in (5, 6, 7):
        side = 'left'
    elif j in (1, 2, 3):
        side = 'right'
    else:
        return 'FRONT/REAR UNVERIFIED', 'Need a side or diagonal side label', None
    return f'Rear likely IMAGE {side.upper()} - USER MAPPING', 'CFV selects the end; the depth camera supplies the geometry.', side


def side_from_probs(p0, p1, threshold, margin):
    """Soft CFV decision.  Original and mirror class probabilities are merged (class i of the original = class FLIP_INDEX[i] of the mirror),
    then summed per rear side with the same mapping as interpret_view: the side needs `threshold` of the probability mass and must lead the
    other side by `margin`.  No single view has to be confident, and the original and mirror need not pick the same class.
    -> (status, explanation, side)."""
    comb = [0.5 * (float(p0[i]) + float(p1[FLIP_INDEX[i]])) for i in range(len(VIEWS))]
    left = sum(comb[i] for i in range(len(VIEWS)) if FLIP_INDEX[i] in (5, 6, 7))
    right = sum(comb[i] for i in range(len(VIEWS)) if FLIP_INDEX[i] in (1, 2, 3))
    side, mass, other = ('left', left, right) if left >= right else ('right', right, left)
    text = f'side mass: rear LEFT {left:.2f} | rear RIGHT {right:.2f} | front/rear-on {max(0.0, 1.0 - left - right):.2f}'
    if mass < threshold:
        return 'UNCERTAIN', text + f' (leader below {threshold:.2f})', None
    if mass - other < margin:
        return 'UNCERTAIN', text + f' (lead under {margin:.2f})', None
    return f'Rear likely IMAGE {side.upper()} - USER MAPPING', text, side


def cfv_info(cfv, frame, bbox, threshold, margin=0.15):
    """CFV on the YOLO box of ONE frame -> dict(view, score, mirror_view, mirror_score, left, right, side, status, text) or None for a bad crop.
    Works on a partly visible car too (the crop is what YOLO boxed)."""
    import torch
    height, width = frame.shape[:2]
    x1, y1, x2, y2 = map(int, bbox)
    x1, y1, x2, y2 = max(0, x1), max(0, y1), min(width, x2), min(height, y2)
    crop = frame[y1:y2, x1:x2]
    if crop.size == 0:
        return None
    rgb = cv2.cvtColor(cv2.resize(crop, (224, 224)), cv2.COLOR_BGR2RGB)
    original = torch.from_numpy(rgb.copy()).permute(2, 0, 1).float() / 255.
    with torch.inference_mode():
        logits, _ = cfv(torch.stack([original, original.flip(-1)]))
        probs = torch.softmax(logits, dim=1).cpu().numpy()
    i, j = int(probs[0].argmax()), int(probs[1].argmax())
    status, text, side = side_from_probs(probs[0], probs[1], threshold, margin)
    comb = [0.5 * (float(probs[0][k]) + float(probs[1][FLIP_INDEX[k]])) for k in range(len(VIEWS))]
    left = sum(comb[k] for k in range(len(VIEWS)) if FLIP_INDEX[k] in (5, 6, 7))
    right = sum(comb[k] for k in range(len(VIEWS)) if FLIP_INDEX[k] in (1, 2, 3))
    front, rear = comb[0] + comb[1] + comb[7], comb[3] + comb[4] + comb[5]            # probability mass on the front-ish / rear-ish views (original + mirror merged)
    return dict(view=VIEWS[i], score=float(probs[0, i]), mirror_view=VIEWS[j], mirror_score=float(probs[1, j]), consistent=(j == FLIP_INDEX[i]),
                left=left, right=right, front=front, rear=rear, side=side, side_conf=max(left, right), status=status, text=text)


def classify_car(cfv, frame, bbox, threshold, margin=0.15):
    """-> (lines for the screen / log, rear_side 'left' | 'right' | None, info dict | None)."""
    info = cfv_info(cfv, frame, bbox, threshold, margin)
    if info is None:
        return ['Invalid car crop'], None, None
    return [info['status'], f"Raw CFV: {info['view']} {info['score']:.3f} | mirror: {info['mirror_view']} {info['mirror_score']:.3f} | "
            f"consistent: {info['consistent']}", info['text']], info['side'], info


def orient_label(info):
    """One line for the picture: how the car is facing and where its rear is, with scores."""
    if info is None:
        return None
    rear = f"rear: image {info['side'].upper()} {info['side_conf'] * 100:.0f}%" if info['side'] else f"rear: ? ({info['side_conf'] * 100:.0f}%)"
    return f"facing {info['view']} {info['score'] * 100:.0f}% | {rear}"


# =====================================================================================================================
# depth-camera car localisation + A* rear approach (cv_detection.py; no Gazebo ground truth)
#   the depth image inside the YOLO box -> top-down points -> RANSAC line = the car's long side -> position, orientation, length;
#   the end of that side on the CFV image side is the rear; A* plans around the inflated car box to REAR_CLEARANCE behind the bumper.
# =====================================================================================================================
CAMERA_X = .2106           # camera mount in base_link, forward (m)
CAMERA_Y = .0175           # camera mount in base_link, left (m)
CAR_LENGTH = 4.5           # nominal; used for plausibility bounds only
CAR_WIDTH = 1.8            # used to push the visible side face back to the centreline
MIN_DEPTH = 0.3
MAX_DEPTH = 12.0
UPPER_FRACTION = 0.70      # top 70 % of the box: body panels, not wheels / floor
MIN_CAR_PIXELS = 150
MIN_PARTIAL = 2.2          # shortest visible side face (m) accepted when the car is cut by the picture edge
LINE_TOL = 0.08            # RANSAC inlier distance in the ground plane (m)
MAX_ANGULAR = 0.60
CORRIDOR = 0.38            # half width (m) of the strip ahead that the hard stop watches: Jackal half width 0.215 + margin
YAW_TOL = 0.06
NAV_TIMEOUT = 900.0
GRID_RESOLUTION = 0.15
MAP_MARGIN = 5.0
INFLATION = 0.65           # planning margin around the car box (m)
TRACK_INFLATION = 0.40     # hard-stop margin while driving; > Jackal radius, < planning margin

Car = namedtuple('Car', 'x y rear_yaw length')           # in the ODOM frame; rear_yaw = direction from the car centre towards its rear


def robot_to_world(p, pose):
    rx, ry, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return (rx + c * p[0] - s * p[1], ry + s * p[0] + c * p[1])


def smooth_core(Z, rel=.08, absolute=.10):
    """Valid pixels whose right and lower neighbours have a similar depth, so a connected component is one continuous surface."""
    h, w = Z.shape
    thr = rel * Z + absolute
    right = np.ones((h, w), bool)
    down = np.ones((h, w), bool)
    with np.errstate(invalid='ignore'):
        right[:, :-1] = np.abs(Z[:, 1:] - Z[:, :-1]) < thr[:, :-1]
        down[:-1, :] = np.abs(Z[1:, :] - Z[:-1, :]) < thr[:-1, :]
    return np.isfinite(Z) & right & down


def ransac_line(pts, rng, iters=250, tol=LINE_TOL):
    n = len(pts)
    if n < 20:
        return None
    best, best_n = None, 0
    for _ in range(iters):
        i, j = rng.choice(n, 2, replace=False)
        d = pts[j] - pts[i]
        norm = float(np.hypot(d[0], d[1]))
        if norm < .5:
            continue
        normal = np.array([-d[1], d[0]]) / norm
        inl = np.abs((pts - pts[i]) @ normal) < tol
        count = int(inl.sum())
        if count > best_n:
            best, best_n = inl, count
    return best


def fit_line(pts):
    c = pts.mean(axis=0)
    _, _, vt = np.linalg.svd(pts - c, full_matrices=False)
    return c, vt[0] / np.linalg.norm(vt[0])


def estimate_car_from_depth(depth, box, intr, rear_image_side, truncated=(False, False), rear_hint=None):
    """depth: HxW metres (NaN = invalid). box: car bbox in DEPTH pixel coords. intr: (fx, fy, cx, cy). rear_image_side: 'left' | 'right'
    from CFV.  truncated = (image-left end, image-right end) of the box is cut off by the picture edge (a partly visible car): the visible
    rear_hint = a known rear direction (robot-frame angle, rad) used INSTEAD of the image side (a re-estimate while driving: the image side changes with the view); the visible side face may then be short, and the cut end is extended to the nominal car length.  Returns a dict; everything is in base_link (x forward, y left) at the moment the depth frame was taken."""
    fx, fy, cx, cy = intr
    h, w = depth.shape
    x1, y1 = max(0, int(box[0])), max(0, int(box[1]))
    x2, y2 = min(w, int(math.ceil(box[2]))), min(h, int(math.ceil(box[3])))
    y2 = y1 + int((y2 - y1) * UPPER_FRACTION)
    if x2 - x1 < 8 or y2 - y1 < 8:
        raise RuntimeError('Car box too small in the depth image')
    Z = depth[y1:y2, x1:x2]
    with np.errstate(invalid='ignore'):
        core = smooth_core(Z) & (Z > MIN_DEPTH) & (Z < MAX_DEPTH)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(core.astype(np.uint8), connectivity=4)
    if count < 2:
        raise RuntimeError('No valid depth inside the car box (check depth topic / max range)')
    label = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    if stats[label, cv2.CC_STAT_AREA] < MIN_CAR_PIXELS:
        raise RuntimeError('Largest depth surface in the car box is too small')
    vs, us = np.nonzero(labels == label)
    z = Z[vs, us].astype(np.float64)
    xo = (us + x1 - cx) * z / fx                      # optical X (right)
    pts = np.column_stack((CAMERA_X + z, CAMERA_Y - xo))   # base_link ground plane
    planar = np.hypot(xo, z)                      # horizontal range from the camera

    rng = np.random.RandomState(0)
    remaining, line = pts, None
    for _ in range(3):
        sample = remaining if len(remaining) <= 4000 else remaining[rng.choice(len(remaining), 4000, replace=False)]
        inl = ransac_line(sample, rng)
        if inl is None:
            break
        c, u = fit_line(sample[inl])
        dist = np.abs((remaining - c) @ np.array([-u[1], u[0]]))
        members = remaining[dist < LINE_TOL * 1.5]
        c, u = fit_line(members)
        t = (members - c) @ u
        t_lo, t_hi = np.percentile(t, [0.5, 99.5])
        if (MIN_PARTIAL if any(truncated) else .6 * CAR_LENGTH) <= t_hi - t_lo <= 1.4 * CAR_LENGTH:
            line = (c, u, float(t_lo), float(t_hi))
            break
        remaining = remaining[dist >= LINE_TOL * 1.5]     # probably the end face; try the next line
        if len(remaining) < 20:
            break
    if line is None:
        raise RuntimeError('No car-length side face found in depth (car partly hidden or too far?)')
    c, u, t_lo, t_hi = line
    length = t_hi - t_lo
    if any(truncated) and length < 0.9 * CAR_LENGTH:                # partly visible: extend the end that the picture edge cut off
        def img_right(t_end):                                        # image-right per metre forward at that end
            q = c + u * t_end
            return -(q[1] - CAMERA_Y) / max(q[0] - CAMERA_X, 0.1)
        sgn = 1.0 if img_right(t_hi) >= img_right(t_lo) else -1.0     # direction of increasing t that points to the image right
        t_left, t_right = (t_lo, t_hi) if sgn > 0 else (t_hi, t_lo)
        if truncated[1] and not truncated[0]:
            t_right = t_left + sgn * CAR_LENGTH
        elif truncated[0] and not truncated[1]:
            t_left = t_right - sgn * CAR_LENGTH
        else:
            mid = 0.5 * (t_lo + t_hi)
            t_left, t_right = mid - sgn * CAR_LENGTH / 2., mid + sgn * CAR_LENGTH / 2.
        t_lo, t_hi = min(t_left, t_right), max(t_left, t_right)
        length = t_hi - t_lo

    cam = np.array([CAMERA_X, CAMERA_Y])
    n = np.array([-u[1], u[0]])
    if float(n @ (c - cam)) < 0:
        n = -n                                         # normal pointing away from the camera
    center = c + u * (t_lo + t_hi) / 2. + n * CAR_WIDTH / 2.   # visible face lies W/2 in front of the centreline

    ratios = {}                                        # image-right per metre forward, per visible end
    for sign, t_end in ((-1, t_lo), (1, t_hi)):
        p = c + u * t_end
        forward = p[0] - CAMERA_X
        if forward <= .1:
            raise RuntimeError('Car end is behind the camera; cannot pick the rear from the image side')
        ratios[sign] = -(p[1] - CAMERA_Y) / forward
    if abs(ratios[1] - ratios[-1]) < .10:
        raise RuntimeError('End-on view: both car ends project to the same image column')
    if rear_hint is not None:
        rear_sign = 1 if float(u @ np.array([math.cos(rear_hint), math.sin(rear_hint)])) >= 0 else -1
    else:
        rear_sign = (min if rear_image_side == 'left' else max)(ratios, key=ratios.get)
    rear_vec = rear_sign * u
    return {'car': Car(float(center[0]), float(center[1]), math.atan2(rear_vec[1], rear_vec[0]), float(length)),
            'range_near': float(np.percentile(planar, 5)), 'range_median': float(np.median(planar)),
            'ratios': ratios, 'points': pts}


def rear_goal(car, clearance):
    """Robot-centre goal `clearance` behind the rear bumper, facing the car."""
    ux, uy = math.cos(car.rear_yaw), math.sin(car.rear_yaw)
    bumper = (car.x + ux * car.length / 2., car.y + uy * car.length / 2.)
    goal = (bumper[0] + ux * clearance, bumper[1] + uy * clearance, normalize_angle(car.rear_yaw + math.pi))
    return goal, bumper


def inside_inflated_car(x, y, car, inflation=INFLATION):
    if car is None:
        return False
    dx, dy = x - car.x, y - car.y
    c, s = math.cos(car.rear_yaw), math.sin(car.rear_yaw)
    local_x = c * dx + s * dy
    local_y = -s * dx + c * dy
    return abs(local_x) <= car.length / 2. + inflation and abs(local_y) <= CAR_WIDTH / 2. + inflation


def straight_path_clear(start, goal, car, inflation=INFLATION, extra=None):
    sx, sy = start
    gx, gy = goal
    steps = max(1, math.ceil(math.hypot(gx - sx, gy - sy) / 0.1))
    for i in range(steps + 1):
        t = i / steps
        x, y = sx + t * (gx - sx), sy + t * (gy - sy)
        if inside_inflated_car(x, y, car, inflation) or (extra is not None and extra(x, y)):
            return False
    return True


def plan_astar(start, goal, car, extra=None):
    """A* on a 0.15 m grid around the inflated car box; `extra(x, y) -> bool` marks other blocked places (the depth-camera obstacle map)."""
    resolution = GRID_RESOLUTION
    sx, sy = start
    gx, gy = goal
    cx_, cy_ = (car.x, car.y) if car is not None else (sx, sy)
    xmin = min(sx, gx, cx_) - MAP_MARGIN
    ymin = min(sy, gy, cy_) - MAP_MARGIN
    xmax = max(sx, gx, cx_) + MAP_MARGIN
    ymax = max(sy, gy, cy_) + MAP_MARGIN

    def ex(x, y):                                           # the start and the goal are never blocked by the obstacle map
        return extra is not None and math.hypot(x - sx, y - sy) > 0.8 and math.hypot(x - gx, y - gy) > 0.8 and extra(x, y)

    def to_grid(x, y):
        return (round((x - xmin) / resolution), round((y - ymin) / resolution))

    def to_world(cell):
        return (xmin + cell[0] * resolution, ymin + cell[1] * resolution)

    def blocked(cell):
        x, y = to_world(cell)
        return x < xmin or x > xmax or y < ymin or y > ymax or inside_inflated_car(x, y, car) or ex(x, y)

    start_node = to_grid(sx, sy)
    goal_node = to_grid(gx, gy)
    if inside_inflated_car(*to_world(start_node), car):
        raise RuntimeError('A* start is inside an obstacle')
    if inside_inflated_car(*to_world(goal_node), car):
        raise RuntimeError('A* goal is inside an obstacle')

    moves = [(-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)]
    queue = [(0, start_node)]
    costs = {start_node: 0.0}
    parents = {}
    visited = set()
    while queue:
        _, current = heapq.heappop(queue)
        if current in visited:
            continue
        visited.add(current)
        if current == goal_node:
            break
        for dx, dy in moves:
            nxt = (current[0] + dx, current[1] + dy)
            if blocked(nxt) or not straight_path_clear(to_world(current), to_world(nxt), car):
                continue
            if dx != 0 and dy != 0:
                if blocked((current[0] + dx, current[1])) or blocked((current[0], current[1] + dy)):
                    continue
            new_cost = costs[current] + math.hypot(dx, dy)
            if new_cost < costs.get(nxt, float('inf')):
                costs[nxt] = new_cost
                parents[nxt] = current
                heapq.heappush(queue, (new_cost + math.hypot(nxt[0] - goal_node[0], nxt[1] - goal_node[1]), nxt))
    if goal_node not in costs:
        raise RuntimeError('A* could not find a path')
    cells = []
    node = goal_node
    while node != start_node:
        cells.append(node)
        node = parents[node]
    cells.reverse()
    raw_path = [start] + [to_world(c) for c in cells] + [goal]
    path = []
    current = 0
    while current < len(raw_path) - 1:                     # string-pulling: keep only the corners
        furthest = current + 1
        for j in range(len(raw_path) - 1, current, -1):
            if straight_path_clear(raw_path[current], raw_path[j], car, extra=ex):
                furthest = j
                break
        path.append(raw_path[furthest])
        current = furthest
    return path


class ObstacleGrid:
    """What the depth camera has seen at robot height (a band of rows just above the horizon: no floor), kept in the odom frame.  A cell is an
    obstacle after `min_hits` hits; it is inflated by the robot radius.  Used by A* so the way to the car avoids walls and other cars."""

    def __init__(self, res=0.15, size=100.0, radius=0.45, min_hits=2, max_range=7.0):
        self.res, self.n, self.half = res, int(size / res), size / 2.0
        self.hits = np.zeros((self.n, self.n), np.uint8)
        self.seen = np.zeros((self.n, self.n), np.uint8)             # 1 = the camera has looked at this cell (free or hit); 0 = unknown
        self.radius, self.min_hits, self.max_range = radius, min_hits, max_range
        self.dil, self.dirty = None, True

    def _cell(self, x, y):
        return int((x + self.half) / self.res), int((y + self.half) / self.res)

    def add(self, depth, intr, pose, skip_cols=None):
        """depth HxW metres (NaN invalid); skip_cols: list of (u1, u2) depth-image column ranges to ignore (the car we are after)."""
        fx, fy, cx, cy = intr
        h, w = depth.shape
        band = depth[max(0, int(cy - 0.16 * h)):max(1, int(cy - 0.02 * h) + 1), :]         # at / above the horizon: never the floor
        with warnings.catch_warnings():
            warnings.simplefilter('ignore', RuntimeWarning)
            z = np.nanmin(np.where(np.isfinite(band) & (band > MIN_DEPTH), band, np.nan), axis=0)       # nearest return per column
        us = np.arange(w)
        ok = np.isfinite(z) & (z < self.max_range)
        for u1, u2 in (skip_cols or []):
            ok &= ~((us >= u1) & (us <= u2))
        if not ok.any():
            return
        z, u = z[ok].astype(np.float64), us[ok]
        xo = (u - cx) * z / fx
        rx, ry, yaw = pose
        bx, by = CAMERA_X + z, CAMERA_Y - xo
        wx = rx + math.cos(yaw) * bx - math.sin(yaw) * by
        wy = ry + math.sin(yaw) * bx + math.cos(yaw) * by
        i = ((wx + self.half) / self.res).astype(int)
        j = ((wy + self.half) / self.res).astype(int)
        good = (i >= 0) & (i < self.n) & (j >= 0) & (j < self.n)
        np.add.at(self.hits, (j[good], i[good]), 1)
        self.hits = np.minimum(self.hits, 250)
        self.dirty = True

    def see(self, depth, intr, pose, free_nohit=4.0, max_range=6.0, step=4):
        """Coverage: mark the cells along every `step`-th image column as looked-at, up to the nearest return (or `free_nohit` m when the column
        has no return at all).  Same band of rows as `add`.  The result is what `frontiers` needs: known free space next to unknown space."""
        fx, fy, cx, cy = intr
        h, w = depth.shape
        band = depth[max(0, int(cy - 0.16 * h)):max(1, int(cy - 0.02 * h) + 1), :]
        with warnings.catch_warnings():
            warnings.simplefilter('ignore', RuntimeWarning)
            z = np.nanmin(np.where(np.isfinite(band) & (band > MIN_DEPTH), band, np.nan), axis=0)
        rx, ry, yaw = pose
        cs, sn = math.cos(yaw), math.sin(yaw)
        pts = []
        for u in range(0, w, step):
            b = math.atan2(-(u - cx), fx)                           # bearing, left positive (as in `add`)
            zu = z[u]
            if np.isfinite(zu) and zu < max_range:
                reach = float(zu) / max(math.cos(b), 0.2)           # ray length to the return
                hit = True
            elif free_nohit > 0 and not np.isfinite(zu):
                reach, hit = free_nohit, False
            else:
                continue
            ss = np.arange(MIN_DEPTH, reach + (0.0 if hit else 1e-6), self.res * 0.8)
            if hit:
                ss = np.append(ss, reach)                           # the return itself is known (occupied)
            if len(ss):
                pts.append(np.stack([CAMERA_X + ss * math.cos(b), CAMERA_Y + ss * math.sin(b)], axis=1))
        if not pts:
            return
        q = np.concatenate(pts)
        wx = rx + cs * q[:, 0] - sn * q[:, 1]
        wy = ry + sn * q[:, 0] + cs * q[:, 1]
        i = ((wx + self.half) / self.res).astype(int)
        j = ((wy + self.half) / self.res).astype(int)
        good = (i >= 0) & (i < self.n) & (j >= 0) & (j < self.n)
        self.seen[j[good], i[good]] = 1

    def is_seen(self, x, y):
        i, j = self._cell(x, y)
        return bool(0 <= i < self.n and 0 <= j < self.n and self.seen[j, i])

    def frontiers(self, x, y, window=15.0, min_cells=4, near=1.2):
        """Frontier clusters around (x, y): known free cells (looked at, no hit, outside the inflated obstacles) with an unknown 4-neighbour.
        Returns [(fx, fy, n_cells)] with the cell nearest each cluster's centre as the representative point; clusters closer than `near` m are dropped."""
        self.blocked(x, y)                                           # refresh the inflated map
        ci, cj = self._cell(x, y)
        r = int(window / self.res)
        i0, i1, j0, j1 = max(0, ci - r), min(self.n, ci + r + 1), max(0, cj - r), min(self.n, cj + r + 1)
        seen = self.seen[j0:j1, i0:i1] > 0
        free = seen & (self.hits[j0:j1, i0:i1] == 0) & ~self.dil[j0:j1, i0:i1]
        unknown = (~seen).astype(np.uint8)
        cross = cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3))
        edge = free & (cv2.dilate(unknown, cross) > 0)
        jj, ii = np.mgrid[j0:j1, i0:i1]
        wx = (ii + 0.5) * self.res - self.half
        wy = (jj + 0.5) * self.res - self.half
        edge &= np.hypot(wx - x, wy - y) > near
        if not edge.any():
            return []
        k8 = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        n, lab = cv2.connectedComponents(cv2.dilate(edge.astype(np.uint8), k8), connectivity=8)
        out = []
        for c in range(1, n):
            m = (lab == c) & edge
            cnt = int(m.sum())
            if cnt < min_cells:
                continue
            ys, xs = np.nonzero(m)
            mx, my = xs.mean(), ys.mean()
            k = int(np.argmin((xs - mx) ** 2 + (ys - my) ** 2))
            out.append((float(wx[ys[k], xs[k]]), float(wy[ys[k], xs[k]]), cnt))
        return out

    def unknown_near(self, x, y, r=3.0):
        """How many cells within r m of (x, y) the camera has not looked at yet (what a visit there could still uncover)."""
        ci, cj = self._cell(x, y)
        k = int(r / self.res)
        i0, i1, j0, j1 = max(0, ci - k), min(self.n, ci + k + 1), max(0, cj - k), min(self.n, cj + k + 1)
        if i1 <= i0 or j1 <= j0:
            return 0
        jj, ii = np.mgrid[j0:j1, i0:i1]
        inside = (ii - ci) ** 2 + (jj - cj) ** 2 <= k * k
        return int(((self.seen[j0:j1, i0:i1] == 0) & inside).sum())

    def occupancy(self, pad=2.0):
        """The explored map for RViz: -1 unknown, 0 looked at and free, 100 obstacle, cropped to what is known (+pad m).  None while nothing is known."""
        known = (self.seen > 0) | (self.hits > 0)
        ys, xs = np.nonzero(known)
        if not len(xs):
            return None
        p = int(pad / self.res)
        i0, i1, j0, j1 = max(0, xs.min() - p), min(self.n, xs.max() + 1 + p), max(0, ys.min() - p), min(self.n, ys.max() + 1 + p)
        data = np.full((j1 - j0, i1 - i0), -1, np.int8)
        data[self.seen[j0:j1, i0:i1] > 0] = 0
        data[self.hits[j0:j1, i0:i1] >= self.min_hits] = 100
        return dict(data=data, ox=i0 * self.res - self.half, oy=j0 * self.res - self.half, res=self.res)

    def mark(self, x, y, r=0.3):
        """Something the camera could not see (too close, too low) is there: make a blocked disc of radius r."""
        steps = int(r / self.res) + 1
        for a in range(-steps, steps + 1):
            for b in range(-steps, steps + 1):
                if math.hypot(a, b) * self.res <= r:
                    i, j = self._cell(x + a * self.res, y + b * self.res)
                    if 0 <= i < self.n and 0 <= j < self.n:
                        self.hits[j, i] = 250
        self.dirty = True

    def _refresh(self):
        if self.dirty:
            hit = (self.hits >= self.min_hits).astype(np.uint8)
            r = max(1, int(round(self.radius / self.res)))
            self.dil = cv2.dilate(hit, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))) > 0
            r2 = max(1, int(round((self.radius + 0.4) / self.res)))                      # a search drive keeps a wider berth than the final approach
            self.dil_wide = cv2.dilate(hit, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r2 + 1, 2 * r2 + 1))) > 0
            self.dirty = False

    def blocked(self, x, y):
        self._refresh()
        i, j = self._cell(x, y)
        return bool(0 <= i < self.n and 0 <= j < self.n and self.dil[j, i])

    def blocked_wide(self, x, y):
        self._refresh()
        i, j = self._cell(x, y)
        return bool(0 <= i < self.n and 0 <= j < self.n and self.dil_wide[j, i])


class GridSearch:
    """A basic grid search: a square (or circular, --area-radius) area round the start is cut into square cells of `cell` m, and the robot visits the
    cell centres in lawnmower (boustrophedon) order, one look-round per cell, starting at the corner nearest to it.  ROS-free.
    State of a cell (the numbers are what the CSV files / the /search/grid topic carry): 0 not visited yet, 1 current target, 2 visited,
    3 blocked / unreachable, 4 outside the search circle."""
    FREE, TARGET, VISITED, BLOCKED, OUTSIDE = 0, 1, 2, 3, 4

    def __init__(self, cx, cy, half, cell, radius=0.0, start=None):
        self.cell = float(cell)
        self.n = max(1, int(math.ceil(2.0 * half / self.cell)))
        self.x0, self.y0 = cx - self.n * self.cell / 2.0, cy - self.n * self.cell / 2.0
        self.state = np.zeros((self.n, self.n), np.uint8)             # [row j (y), column i (x)]
        if radius > 0:
            for j in range(self.n):
                for i in range(self.n):
                    x, y = self.centre(i, j)
                    if math.hypot(x - cx, y - cy) > radius:
                        self.state[j, i] = self.OUTSIDE
        self.tries, self.target = {}, None
        sx, sy = start if start is not None else (cx, cy)
        up = (sy - self.y0) > (self.y0 + self.n * self.cell - sy)        # robot nearer the top row: sweep from the top
        right = (sx - self.x0) > (self.x0 + self.n * self.cell - sx)     # robot nearer the right column: first row runs right to left
        order = []
        for k, j in enumerate(reversed(range(self.n)) if up else range(self.n)):
            ltr = ((k % 2) == 0) != right
            order += [(i, j) for i in (range(self.n) if ltr else reversed(range(self.n)))]
        self.order = [(i, j) for i, j in order if self.state[j, i] != self.OUTSIDE]

    def centre(self, i, j):
        return self.x0 + (i + 0.5) * self.cell, self.y0 + (j + 0.5) * self.cell

    def cell_of(self, x, y):
        i, j = int(math.floor((x - self.x0) / self.cell)), int(math.floor((y - self.y0) / self.cell))
        return (i, j) if 0 <= i < self.n and 0 <= j < self.n else None

    def visit_near(self, x, y, r):
        """The robot looked round at (x, y): every cell whose centre is within r is visited.  A target that was not reached goes back to 'not visited'."""
        k = 0
        for j in range(self.n):
            for i in range(self.n):
                if self.state[j, i] in (self.FREE, self.TARGET):
                    cx, cy = self.centre(i, j)
                    if math.hypot(cx - x, cy - y) <= r:
                        self.state[j, i] = self.VISITED
                        k += 1
        if self.target is not None and self.state[self.target[1], self.target[0]] == self.TARGET:
            self.state[self.target[1], self.target[0]] = self.FREE
        self.target = None
        return k

    def pending(self):
        return [(i, j) for i, j in self.order if self.state[j, i] in (self.FREE, self.TARGET)]

    def route(self, k=None):
        """Centres of the cells still to visit, in visiting order (the current target first)."""
        p = self.pending()
        return [self.centre(i, j) for i, j in (p if k is None else p[:k])]

    def counts(self):
        return dict(total=len(self.order), visited=int((self.state == self.VISITED).sum()), blocked=int((self.state == self.BLOCKED).sum()),
                    pending=len(self.pending()))


def search_files(snap, folder):
    """Write what MATLAB reads (plain CSV, atomically, so a reader never sees half a file):
    grid.csv  matrix of cell states, row 1 = lowest y (use  imagesc(x, y, G); axis xy)   axes.csv  row 1 = x of the cell columns, row 2 = y of the cell rows
    trace.csv t,x,y,yaw of the robot   route.csv  x,y of the cells still to visit, in order   status.csv  one row (see its header)   state.txt  the mission state"""
    d = Path(folder)
    d.mkdir(parents=True, exist_ok=True)

    def put(name, text):
        tmp = d / (name + '.tmp')
        tmp.write_text(text)
        os.replace(tmp, d / name)
    n, cell = snap['n'], snap['cell']
    xs = [snap['x0'] + (i + 0.5) * cell for i in range(n)]
    ys = [snap['y0'] + (j + 0.5) * cell for j in range(n)]
    put('grid.csv', '\n'.join(','.join(str(int(v)) for v in row) for row in snap['state']) + '\n')
    put('axes.csv', ','.join(f'{v:.3f}' for v in xs) + '\n' + ','.join(f'{v:.3f}' for v in ys) + '\n')
    put('trace.csv', 't,x,y,yaw\n' + ''.join(f'{t:.2f},{x:.3f},{y:.3f},{yw:.3f}\n' for t, x, y, yw in snap['trace']))
    put('route.csv', ''.join(f'{x:.3f},{y:.3f}\n' for x, y in snap['route']))
    car = snap['car_xy']
    c = snap['counts']
    nan = 'NaN'
    put('status.csv', 't,x,y,yaw,found,car_x,car_y,facing_deg,visited,blocked,total,cell\n'
        f"{snap['t']:.2f},{snap['pose'][0]:.3f},{snap['pose'][1]:.3f},{snap['pose'][2]:.3f},{int(bool(snap['found']))},"
        f"{car[0] if car else nan},{car[1] if car else nan},{snap['facing_deg'] if snap['facing_deg'] is not None else nan},"
        f"{c['visited']},{c['blocked']},{c['total']},{cell}\n")
    put('state.txt', snap['mission_state'] + '\n')


def car_box_items(b):
    """RViz items for the fixed car block: the body box (translucent), its floor outline, the planner's keep-out outline, the REAR end in red with an arrow and a
    label, and the final goal behind the rear bumper.  `keep` items live until replaced (one per namespace)."""
    c, s_ = math.cos(b['yaw']), math.sin(b['yaw'])
    hl, hw = b['length'] / 2.0, b['width'] / 2.0
    box = lambda l, w: [(b['x'] + c * a - s_ * q, b['y'] + s_ * a + c * q) for a, q in ((l, w), (l, -w), (-l, -w), (-l, w))]      # noqa: E731  +l is the REAR end
    body = box(hl, hw)
    keep_out = box(hl + b['inflation'], hw + b['inflation'])
    rear = (b['bumper'][0], b['bumper'][1])
    gx, gy = b['goal'][0], b['goal'][1]
    text = 'CAR BOX' + (f"  {b['label']}" if b.get('label') else '') + f"  rear on image {str(b['rear_side']).upper()}" + (f"  check: {b['check']}" if b.get('check') not in (None, 'off') else '')
    return [
        dict(kind='cube', ns='car_box', keep=True, points=[(b['x'], b['y'])], yaw=b['yaw'], rgba=(0.2, 0.6, 1.0, 0.35), scale=(b['length'], b['width'], 1.4), z=0.7),
        dict(kind='line', ns='car_box_outline', keep=True, points=body + [body[0]], rgba=(0.2, 1.0, 0.3, 1.0), scale=(0.08, 0.0, 0.0), z=0.05),
        dict(kind='line', ns='car_box_keepout', keep=True, points=keep_out + [keep_out[0]], rgba=(1.0, 0.9, 0.2, 0.8), scale=(0.04, 0.0, 0.0), z=0.04),
        dict(kind='line', ns='car_rear_edge', keep=True, points=[body[0], body[1]], rgba=(1.0, 0.1, 0.1, 1.0), scale=(0.18, 0.0, 0.0), z=0.1),
        dict(kind='arrow', ns='car_rear_arrow', keep=True, points=[(b['x'], b['y']), rear], rgba=(1.0, 0.1, 0.1, 1.0), scale=(0.12, 0.3, 0.35), z=1.5),
        dict(kind='sphere', ns='car_rear_goal', keep=True, points=[(gx, gy)], rgba=(1.0, 0.2, 0.8, 1.0), scale=(0.45, 0.45, 0.45), z=0.25),
        dict(kind='text', ns='car_box_label', keep=True, points=[(b['x'], b['y'])], text=text, rgba=(1.0, 1.0, 1.0, 1.0), scale=(0.0, 0.0, 0.35), z=2.0),
    ]


def viz_items(v, scout_r=1.5):
    """RViz markers for a Mission.viz_snapshot(), as plain dicts (kind, ns, points, colour, scale, ...): the node turns them into ROS markers."""
    items = []
    x, y, yaw = v['pose']
    if v['frontiers']:
        items.append(dict(kind='points', ns='frontiers', points=[(fx, fy) for fx, fy, _ in v['frontiers']], rgba=(0.1, 0.9, 0.2, 1.0), scale=(0.25, 0.25, 0.0)))
    if v['visited']:
        items.append(dict(kind='spheres', ns='visited', points=v['visited'], rgba=(0.6, 0.6, 0.6, 0.8), scale=(0.2, 0.2, 0.2)))
    if v['scouted']:
        seg = []
        for sx, sy in v['scouted']:
            pts = [(sx + scout_r * math.cos(a * math.pi / 12), sy + scout_r * math.sin(a * math.pi / 12)) for a in range(25)]
            seg += [q for a, b in zip(pts[:-1], pts[1:]) for q in (a, b)]
        items.append(dict(kind='lines', ns='looked_round', points=seg, rgba=(0.2, 0.5, 1.0, 1.0), scale=(0.05, 0.0, 0.0)))
        items.append(dict(kind='spheres', ns='looked_round_centre', points=v['scouted'], rgba=(0.2, 0.5, 1.0, 1.0), scale=(0.3, 0.3, 0.3)))
    if v['path']:
        items.append(dict(kind='line', ns='path', points=[(x, y)] + list(v['path']), rgba=(0.0, 0.9, 0.9, 1.0), scale=(0.07, 0.0, 0.0)))
    if v['goal'] is not None:
        items.append(dict(kind='sphere', ns='goal', points=[tuple(v['goal'])], rgba=(1.0, 0.6, 0.0, 1.0), scale=(0.5, 0.5, 0.5)))
    b = v.get('car_box')
    if b is not None:
        items += car_box_items(b)
    if v['car_xy'] is not None and b is None:
        cx, cy = v['car_xy']
        face = math.radians(v['facing_deg']) if v.get('facing_deg') is not None else None
        items.append(dict(kind='cube', ns='car', points=[(cx, cy)], yaw=face if face is not None else 0.0, rgba=(1.0, 0.1, 0.1, 0.55 if v.get('found') else 0.35),
                          scale=(CAR_LENGTH, CAR_WIDTH, 1.4), z=0.7))
        if face is not None:
            items.append(dict(kind='arrow', ns='car_facing', points=[(cx, cy), (cx + 3.0 * math.cos(face), cy + 3.0 * math.sin(face))], rgba=(1.0, 0.2, 0.2, 1.0),
                              scale=(0.15, 0.35, 0.4), z=1.5))
    items.append(dict(kind='text', ns='status', points=[(x, y)], text=f"{v['state']}  looked at {v['covered_m2']:.0f} m2", rgba=(1.0, 1.0, 1.0, 1.0),
                      scale=(0.0, 0.0, 0.4), z=1.2))
    return items


def box_corners(car, half_l, half_w):
    c, s = math.cos(car.rear_yaw), math.sin(car.rear_yaw)
    return [(car.x + c * a - s * b, car.y + s * a + c * b) for a, b in ((half_l, half_w), (half_l, -half_w), (-half_l, -half_w), (-half_l, half_w))]


def save_debug_plot(filename, robot_pose, car, goal, bumper, path, points_robot, log=print):
    """Top-down PNG in the odom frame so the depth estimate can be checked by eye."""
    pts = [robot_to_world(p, robot_pose) for p in points_robot[::4]]
    inflated = box_corners(car, car.length / 2. + INFLATION, CAR_WIDTH / 2. + INFLATION)
    body = box_corners(car, car.length / 2., CAR_WIDTH / 2.)
    allp = pts + inflated + path + [robot_pose[:2], goal[:2]]
    xmin, xmax = min(p[0] for p in allp) - 1., max(p[0] for p in allp) + 1.
    ymin, ymax = min(p[1] for p in allp) - 1., max(p[1] for p in allp) + 1.
    scale = min(80., 1600. / max(xmax - xmin, ymax - ymin))
    img = np.full((int((ymax - ymin) * scale), int((xmax - xmin) * scale), 3), 255, np.uint8)

    def px(p):
        return (int((p[0] - xmin) * scale), int((ymax - p[1]) * scale))

    def poly(points):
        return np.array([px(p) for p in points], np.int32)

    cv2.fillPoly(img, [poly(inflated)], (225, 225, 225))
    cv2.fillPoly(img, [poly(body)], (150, 150, 150))
    for p in pts:
        cv2.circle(img, px(p), 1, (200, 100, 0), -1)            # depth points (blue)
    cv2.circle(img, px(bumper), 6, (0, 0, 255), -1)            # rear bumper (red)
    chain = [robot_pose[:2]] + list(path)
    for a, b in zip(chain[:-1], chain[1:]):
        cv2.line(img, px(a), px(b), (0, 160, 0), 2)            # A* path (green)
    for pose, colour in ((robot_pose, (200, 0, 200)), (goal, (0, 140, 255))):
        tip = (pose[0] + .6 * math.cos(pose[2]), pose[1] + .6 * math.sin(pose[2]))
        cv2.arrowedLine(img, px(pose[:2]), px(tip), colour, 3, tipLength=.3)   # robot / goal heading
    Path(filename).parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(filename), img)
    log(f'Debug top-down plot written to {filename}')


# =====================================================================================================================
# vision: detector + tracker + colour + type (+ CFV) -> the tracks the mission reads
# =====================================================================================================================
# =====================================================================================================================
# number plate: detector (open-image-models, ONNX) + OCR (PaddleOCR-VL-1.5, transformers) - camera.py / benchmark.py of the user.
# Loaded lazily and only used AFTER the rear has been reached.  Everything runs locally (CPU, or CUDA / MPS when there is one).
# =====================================================================================================================
_PLATE_JUNK = re.compile(r'[^A-Z0-9]')


def clean_plate(text):
    """'abc 1234' / 'ABC-1234\n' -> 'ABC1234'."""
    return _PLATE_JUNK.sub('', str(text or '').upper())


def vote_plate(reads, min_chars=4, max_chars=10):
    """Raw OCR strings (best crop first) -> (plate text or None, share of the reads that agree 0..1, the cleaned reads)."""
    cleaned = [clean_plate(r) for r in reads]
    good = [r for r in cleaned if min_chars <= len(r) <= max_chars]
    if not good:
        return None, 0.0, cleaned
    text, n = Counter(good).most_common(1)[0]                  # a tie goes to the read that came first (the best crop)
    return text, n / float(len(cleaned)), cleaned


def enhance_plate(bgr):
    """A washed-out / hazy / dim plate crop -> readable: each colour channel is stretched between its 1st and 99th percentile, then CLAHE (local contrast) on the lightness.
    Tested on a grey, low-contrast Gazebo plate: raw 'LLC1898' -> 'NYC1898' with four different OCR models."""
    if bgr is None or bgr.size == 0 or bgr.ndim != 3:
        return bgr
    c = bgr.astype(np.float32)
    out = c.copy()
    for k in range(3):
        lo, hi = np.percentile(c[..., k], (1, 99))
        if hi - lo >= 8:
            out[..., k] = np.clip((c[..., k] - lo) / (hi - lo) * 255.0, 0, 255)
    lab = cv2.cvtColor(out.astype(np.uint8), cv2.COLOR_BGR2LAB)
    lab[..., 0] = cv2.createCLAHE(2.0, (4, 4)).apply(lab[..., 0])
    return cv2.cvtColor(lab, cv2.COLOR_LAB2BGR)


def plate_score(conf, crop):
    """Which crop is read first: confident, large and sharp."""
    h, w = crop.shape[:2]
    lap = cv2.Laplacian(cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY), cv2.CV_64F).var() if crop.size else 0.0
    return float(conf) * math.sqrt(max(1, w * h)) * (0.5 + 0.5 * min(1.0, lap / 150.0))


def mem_available_gb():
    """Free memory in GB (Linux /proc/meminfo, MemAvailable); None when unknown."""
    try:
        for line in open('/proc/meminfo'):
            if line.startswith('MemAvailable:'):
                return int(line.split()[1]) / 1048576.0
    except Exception:                                          # noqa: BLE001
        pass
    return None


def numpy2_compat():
    """Old libraries (an old scipy, ...) still do `from numpy import Inf`; numpy 2 removed those names.  Put them back before they are imported."""
    for old, val in (('Inf', np.inf), ('PINF', np.inf), ('NINF', -np.inf), ('Infinity', np.inf), ('infty', np.inf), ('NaN', np.nan)):
        if not hasattr(np, old):
            try:
                setattr(np, old, val)
            except Exception:                                  # noqa: BLE001
                pass


class PlateEngine:
    """The detector is small (7 MB, ~30 fps on two CPU cores); the OCR model is the big one (about 0.9 B parameters: ~3.6 GB in fp32, half in fp16).
    ensure_det() / ensure_ocr() are thread safe and load once; a failure is kept as text in det_failed / ocr_failed (the mission then just reports it)."""

    def __init__(self, a, log=print):
        self.a, self.log = a, log
        self.det = self.proc = self.model = None
        self.fast = False
        self.det_failed = self.ocr_failed = ''
        self.device = ''
        self._lock_det, self._lock_ocr, self._lock_read = threading.Lock(), threading.Lock(), threading.Lock()

    def det_ready(self):
        return self.det is not None

    def ocr_ready(self):
        return self.model is not None

    def _offline(self):
        if self.a.plate_offline:
            os.environ['HF_HUB_OFFLINE'] = os.environ['TRANSFORMERS_OFFLINE'] = '1'

    def ensure_det(self):
        if self.det is None and not self.det_failed:
            with self._lock_det:
                if self.det is None and not self.det_failed:
                    t0 = time.monotonic()
                    try:
                        from open_image_models import create_detector
                        providers = [x.strip() for x in self.a.plate_providers.split(',') if x.strip()]
                        self.det = create_detector(self.a.plate_det_model, providers=providers)
                        self.log(f'[plate] detector {self.a.plate_det_model} ready in {time.monotonic() - t0:.1f} s')
                    except Exception as exc:                  # noqa: BLE001
                        self.det_failed = repr(exc)
                        self.log(f'[plate] detector could not be loaded: {exc!r}')
        return self.det is not None

    def ocr_source(self):
        """Where the OCR model is loaded from: the local folder --plate-ocr-dir (downloaded there once, then used offline), or the hub name when no folder is given."""
        a = self.a
        if not a.plate_ocr_dir:
            return a.plate_ocr_model
        d = Path(a.plate_ocr_dir).expanduser()
        if (d / 'config.json').exists() and any(d.glob('*.safetensors')):
            return str(d)
        if a.plate_offline:
            raise RuntimeError(f'--plate-offline but the OCR model is not in {d}: run once without --plate-offline (it is downloaded there)')
        self.log(f'[plate] the OCR model {a.plate_ocr_model} is not on this computer: downloading it to {d} (about 2 GB, once) ...')
        from huggingface_hub import snapshot_download
        t0 = time.monotonic()
        snapshot_download(repo_id=a.plate_ocr_model, local_dir=str(d))
        self.log(f'[plate] downloaded in {time.monotonic() - t0:.0f} s: {d}')
        return str(d)

    def _ensure_fast(self):
        """fast-plate-ocr (ankandrew, the author of the detector): a 3 MB ONNX model made for plates, about 3 ms per read on a CPU, ~100 MB of memory."""
        a, t0 = self.a, time.monotonic()
        from fast_plate_ocr import LicensePlateRecognizer
        self.log(f'[plate] loading the plate OCR {a.plate_fast_model} (small, a few MB; the first run downloads it) ...')
        dev = 'cpu' if a.plate_device in ('cpu', 'mps') else ('cuda' if a.plate_device == 'cuda' else 'auto')
        self.model = LicensePlateRecognizer(a.plate_fast_model, device=dev)
        self.fast, self.device = True, dev
        self.log(f'[plate] OCR ready in {time.monotonic() - t0:.1f} s ({a.plate_fast_model})')

    def ensure_ocr(self):
        if self.model is None and not self.ocr_failed:
            with self._lock_ocr:
                if self.model is None and not self.ocr_failed:
                    t0 = time.monotonic()
                    try:
                        if self.a.plate_ocr == 'fast':
                            self._ensure_fast()
                            return True
                        self._offline()
                        numpy2_compat()
                        import torch
                        from transformers import AutoModelForImageTextToText, AutoProcessor
                        a = self.a
                        dev = a.plate_device
                        if dev == 'auto':
                            dev = 'cuda' if torch.cuda.is_available() else ('mps' if getattr(torch.backends, 'mps', None) and torch.backends.mps.is_available() else 'cpu')
                        dtype = {'fp32': torch.float32, 'fp16': torch.float16, 'bf16': torch.bfloat16}.get(a.plate_dtype)
                        free = mem_available_gb()
                        if dtype is None:
                            # fp32 needs about 3.6 GB (+ Python / torch): on a computer that also runs Gazebo the system kills the process ("Killed")
                            dtype = torch.float16 if dev in ('cuda', 'mps') else (torch.float32 if (free is None or free >= 8.0) else torch.bfloat16)
                        elif dtype == torch.float32 and dev == 'cpu' and free is not None and free < 5.5:
                            self.log(f'[plate] WARNING: only {free:.1f} GB of memory is free and fp32 needs about 4 GB: the system may kill the process; use --plate-dtype bf16')
                        if a.plate_threads > 0:
                            torch.set_num_threads(a.plate_threads)
                        src = self.ocr_source()
                        self.log(f'[plate] loading the OCR model from {src} on {dev} ({str(dtype).replace("torch.", "")}, {"%.1f GB free" % free if free is not None else "memory unknown"}) ...')
                        proc = AutoProcessor.from_pretrained(src)
                        model = AutoModelForImageTextToText.from_pretrained(src, dtype=dtype, attn_implementation='eager', low_cpu_mem_usage=True).to(dev).eval()
                        self.proc, self.model, self.device = proc, model, dev
                        self.log(f'[plate] OCR ready in {time.monotonic() - t0:.1f} s')
                    except Exception as exc:                  # noqa: BLE001
                        import traceback
                        self.ocr_failed = repr(exc)
                        where = [l.strip() for l in traceback.format_exc().splitlines() if l.strip().startswith('File ')][-3:]
                        self.log(f'[plate] OCR model could not be loaded: {exc!r}\n[plate]   raised in: ' + ' <- '.join(reversed(where)))
                        if 'numpy' in repr(exc) or 'scipy' in repr(exc):
                            self.log('[plate]   numpy and an older scipy / library do not fit together: pip install -U scipy   (inside this venv, so it hides the system scipy)')
        return self.model is not None

    def preload(self, ocr=True, background=True):
        def run():
            self.ensure_det()
            if ocr:
                self.ensure_ocr()
        if background:
            threading.Thread(target=run, daemon=True).start()
        else:
            run()

    def detect(self, bgr):
        """-> [(confidence, (x1, y1, x2, y2))], best first, confidence >= --plate-conf."""
        H, W = bgr.shape[:2]
        out = []
        for d in self.det.predict(bgr):
            if d.confidence < self.a.plate_conf:
                continue
            b = d.bounding_box
            x1, y1, x2, y2 = max(0, int(b.x1)), max(0, int(b.y1)), min(W, int(b.x2)), min(H, int(b.y2))
            if x2 - x1 >= 8 and y2 - y1 >= 4:
                out.append((float(d.confidence), (x1, y1, x2, y2)))
        return sorted(out, reverse=True)

    def read(self, crop):
        """OCR of one plate crop (camera.read_plate): the raw text.  The crop is contrast-enhanced first (--plate-enhance)."""
        if getattr(self.a, 'plate_enhance', 'on') == 'on':
            crop = enhance_plate(crop)
        if self.fast:
            with self._lock_read:
                preds = self.model.run(crop)
            return ' '.join(str(getattr(q, 'plate', q)) for q in preds[:1]) if preds else ''
        import torch
        from PIL import Image
        with self._lock_read:                                  # one read at a time (a read while driving and the final one at the rear)
            return self._read(torch, Image, crop)

    def _read(self, torch, Image, crop):
        image = Image.fromarray(cv2.cvtColor(crop, cv2.COLOR_BGR2RGB))
        messages = [{"role": "user", "content": [{"type": "image", "image": image}, {"type": "text", "text": "OCR:"}]}]
        inputs = self.proc.apply_chat_template(messages, tokenize=True, add_generation_prompt=True, return_dict=True, return_tensors="pt").to(self.model.device)
        with torch.inference_mode():
            output = self.model.generate(**inputs, max_new_tokens=16, do_sample=False)
        tokens = output[0, inputs["input_ids"].shape[-1]:]
        return self.proc.decode(tokens, skip_special_tokens=True).strip()


def plate_packages_missing(a=None):
    import importlib.util
    fast = a is None or getattr(a, 'plate_ocr', 'fast') == 'fast'
    need = ('open_image_models', 'onnxruntime', 'fast_plate_ocr') if fast else ('open_image_models', 'onnxruntime', 'torch', 'transformers', 'huggingface_hub', 'PIL')
    return [m for m in need if importlib.util.find_spec(m) is None]


def plate_selftest(a):
    """No robot, no ROS: benchmark.py + test_plate.py of the user.  The detector must find a synthetic plate (and nothing in an empty frame), then the OCR must read it."""
    print('[plate selftest] detector ...', flush=True)
    eng = PlateEngine(a, log=lambda m: print(m, flush=True))
    if not eng.ensure_det():
        print('FAILED: ' + eng.det_failed)
        return 1
    plate = np.full((160, 600, 3), 255, dtype=np.uint8)
    cv2.putText(plate, 'ABC1234', (25, 119), cv2.FONT_HERSHEY_SIMPLEX, 4, (0, 0, 0), 8, cv2.LINE_AA)
    frame = np.full((720, 1280, 3), 60, dtype=np.uint8)
    assert not eng.detect(frame), 'a plate was found in an empty frame'
    frame[300:460, 300:900] = plate
    dets = eng.detect(frame)
    assert dets, 'the synthetic plate was not found'
    t0 = time.monotonic()
    for _ in range(10):
        eng.detect(frame)
    print(f'[plate selftest] detector OK: box {dets[0][1]} conf {dets[0][0]:.2f}, {10 / (time.monotonic() - t0):.1f} fps', flush=True)
    if a.plate_no_ocr:
        return 0
    print('[plate selftest] OCR (the first run downloads the model) ...', flush=True)
    if not eng.ensure_ocr():
        print('OCR unavailable: ' + eng.ocr_failed)
        return 2
    x1, y1, x2, y2 = dets[0][1]
    for k in range(3):
        t0 = time.monotonic()
        txt = eng.read(frame[y1:y2, x1:x2])
        print(f'[plate selftest] OCR read {txt!r} in {time.monotonic() - t0:.2f} s', flush=True)
    ok = clean_plate(txt) == 'ABC1234'
    print('[plate selftest] ' + ('PASSED' if ok else f'FAILED: expected ABC1234, got {txt!r}'))
    return 0 if ok else 1



# =====================================================================================================================
# v11: the plate VIEWER (used by j_plate_view_1.py and by the teleop mode of j_yolo_test_16.py): plate boxes + text in a picture, nothing drives
# =====================================================================================================================
def _box_iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


class PTrack:
    _n = 0

    def __init__(self, box, conf, now):
        PTrack._n += 1
        self.id = PTrack._n
        self.box, self.conf, self.seen = box, conf, now
        self.crop, self.score, self.fresh_crop = None, 0.0, False
        self.reads = deque(maxlen=6)
        self.text, self.count, self.locked = '', 0, False


class PlateViewer:
    """feed(frame) -> annotated frame.  Detection runs in the caller's thread (about 30 fps on a laptop CPU); the OCR runs in a background thread
    (one crop at a time), so the picture never waits for it."""

    def __init__(self, eng, confirm=2, min_px=40, period=0.1, min_chars=4, pad=0.05, save_dir='', log=print, threaded=True):
        self.eng, self.confirm, self.min_px, self.period = eng, max(1, confirm), min_px, period
        self.min_chars, self.pad, self.log = min_chars, pad, log
        self.save_dir = Path(save_dir).expanduser() if save_dir else None
        self.tracks, self.found = [], []                       # found: [(text, time)] identified plates, newest last
        self.t_det, self.ocr_error, self.n_reads = -1e9, '', 0
        self.snap_req = ''
        self.lock = threading.Lock()
        self.running = True
        self.ocr_on = True
        self.t_ocr = 0.0
        if threaded:
            threading.Thread(target=self._worker, daemon=True).start()

    # ---------------------------------------------------------------- detection (caller thread)
    def update(self, bgr, now=None):
        """Detect (at most once per --period s) and forget plates that left the picture.  No drawing.  Returns the time used."""
        now = time.monotonic() if now is None else now
        if now - self.t_det >= self.period:
            self.t_det = now
            self._detect(bgr, now)
        with self.lock:
            self.tracks = [t for t in self.tracks if now - t.seen < 1.0]
        return now

    def overlay(self, out, now=None):
        """Draw the plate boxes, texts, the inset and the bottom bar on an already drawn picture (in place)."""
        return self._draw(out, time.monotonic() if now is None else now)

    def feed(self, bgr, now=None):
        """update() + a drawn copy of the picture."""
        now = self.update(bgr, now)
        return self._draw(bgr.copy(), now)

    def plate_for(self, box):
        """(text, identified) of the plate that sits inside a vehicle box (its centre inside), or (None, False)."""
        x1, y1, x2, y2 = box
        with self.lock:
            for t in self.tracks:
                cx, cy = (t.box[0] + t.box[2]) / 2.0, (t.box[1] + t.box[3]) / 2.0
                if x1 <= cx <= x2 and y1 <= cy <= y2 and t.text:
                    return t.text, t.locked
        return None, False

    def _detect(self, bgr, now):
        H, W = bgr.shape[:2]
        dets = self.eng.detect(bgr)
        with self.lock:
            used = set()
            for conf, box in dets:
                best, bi = None, 0.2
                for t in self.tracks:
                    if t.id not in used and _box_iou(t.box, box) > bi:
                        best, bi = t, _box_iou(t.box, box)
                if best is None:
                    best = PTrack(box, conf, now)
                    self.tracks.append(best)
                used.add(best.id)
                best.box, best.conf, best.seen = box, conf, now
                x1, y1, x2, y2 = box
                px, py = int((x2 - x1) * self.pad), int((y2 - y1) * self.pad)
                crop = bgr[max(0, y1 - py):min(H, y2 + py), max(0, x1 - px):min(W, x2 + px)]
                if crop.shape[1] >= self.min_px:
                    sc = plate_score(conf, crop)
                    if best.crop is None or sc >= 0.7 * best.score:        # a sharper / larger crop replaces the old one
                        best.crop, best.score, best.fresh_crop = crop.copy(), max(sc, 0.9 * best.score), True

    # ---------------------------------------------------------------- OCR (background thread)
    def _worker(self):
        while self.running:
            if not (self.ocr_on and self.step_ocr()):
                time.sleep(0.02)

    def step_ocr(self):
        """Reads the best waiting crop; True when a read was done."""
        with self.lock:
            cand = [t for t in self.tracks if t.crop is not None and t.fresh_crop and not t.locked]
            if not cand:
                return False
            t = max(cand, key=lambda x: x.score)
            crop, t.fresh_crop = t.crop, False
        t0 = time.monotonic()
        try:
            raw = self.eng.read(crop)
        except Exception as exc:                                   # noqa: BLE001
            if str(exc) != self.ocr_error:
                self.log(f'[plate] OCR failed: {exc!r}')
            self.ocr_error = str(exc)
            time.sleep(0.5)
            return True
        self.t_ocr, self.n_reads = time.monotonic() - t0, self.n_reads + 1
        txt = clean_plate(raw)
        with self.lock:
            t.reads.append(txt)
            good = [r for r in t.reads if self.min_chars <= len(r) <= 10]
            if good:
                t.text, t.count = Counter(good).most_common(1)[0]
            self.log(f'[plate] read {txt!r} (raw {str(raw)!r}, {self.t_ocr:.1f} s)' + (f' -> best {t.text} x{t.count}' if t.text else ''))
            if t.text and t.count >= self.confirm and not t.locked:
                t.locked = True
                self.found.append((t.text, time.time()))
                self.snap_req = t.text
                self.log(f'*** PLATE IDENTIFIED: {t.text}   ({t.count} read{"s" if t.count > 1 else ""} agree, detector {t.conf:.2f})')
        return True

    # ---------------------------------------------------------------- drawing
    def _draw(self, out, now):
        h, w = out.shape[:2]
        snap, self.snap_req = self.snap_req, ''                  # read BEFORE the tracks: the picture that is saved shows the green, identified state
        with self.lock:
            tracks = list(self.tracks)
        for t in tracks:
            x1, y1, x2, y2 = t.box
            if t.locked:
                col, th, text, fs = (0, 255, 0), 3, t.text, 0.9
            else:
                col, th, fs = (0, 255, 255), 2, 0.6
                text = (t.text + ' ?') if t.text else f'plate {t.conf * 100:.0f}%'
            cv2.rectangle(out, (x1, y1), (x2, y2), col, th)
            (tw, tth), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, fs, 2)
            ty = y1 - 8 if y1 - tth - 14 > 0 else y2 + tth + 10
            if ty + 8 > h - 34:                                       # a plate that fills the picture: write inside the box
                ty = min(h - 44, y1 + tth + 14)
            cv2.rectangle(out, (x1, ty - tth - 6), (x1 + tw + 8, ty + 6), (0, 0, 0), -1)
            cv2.putText(out, text, (x1 + 4, ty), cv2.FONT_HERSHEY_SIMPLEX, fs, col, 2, cv2.LINE_AA)
        shown = [t for t in tracks if t.crop is not None]
        if shown:                                                   # inset: the crop the OCR is reading (after the contrast enhancement)
            best = max(shown, key=lambda t: t.score)
            ins = enhance_plate(best.crop) if getattr(getattr(self.eng, 'a', None), 'plate_enhance', 'on') == 'on' else best.crop
            iw = min(220, max(60, w // 3))
            ih = max(1, int(ins.shape[0] * iw / ins.shape[1]))
            if ih < h // 2:
                out[4:4 + ih + 4, w - iw - 8:w - 4] = (20, 20, 20)
                out[6:6 + ih, w - iw - 6:w - 6] = cv2.resize(ins, (iw - 0, ih), interpolation=cv2.INTER_AREA)[:, :iw - 0]
        if self.found:
            bar = f'PLATE: {self.found[-1][0]}' + (f'   ({len(self.found)} identified)' if len(self.found) > 1 else '')
        elif not self.ocr_on:
            bar = 'PLATE: OCR OFF (detector only)'
        else:
            bar = f'PLATE: looking ... ({len(tracks)} in view, {self.n_reads} reads)'
        if self.ocr_error:
            bar = 'OCR ERROR: ' + self.ocr_error[:60]
        cv2.rectangle(out, (0, h - 34), (w, h), (20, 20, 20), -1)
        cv2.putText(out, bar, (10, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2, cv2.LINE_AA)
        if snap:
            self.save(out, snap)
        return out

    def save(self, img, tag='manual'):
        if self.save_dir is None:
            return ''
        try:
            self.save_dir.mkdir(parents=True, exist_ok=True)
            p = self.save_dir / f'plate_{tag}_{time.strftime("%H%M%S")}.jpg'
            cv2.imwrite(str(p), img)
            self.log(f'[plate] picture saved: {p}')
            return str(p)
        except Exception as exc:                                   # noqa: BLE001
            self.log(f'[plate] could not save the picture: {exc!r}')
            return ''

    def forget(self):
        with self.lock:
            self.found, self.tracks = [], []

    def stop(self):
        self.running = False


# =====================================================================================================================


def load_plate_engine(extras, no_ocr=False, exit_on_fail=True, log=print):
    """The plate engine with the --plate-* flags of `extras` (a list of command-line words), prepared BEFORE the viewer starts: detector + OCR.
    exit_on_fail: a missing package / failed detector ends the program (the plate viewer); otherwise the caller gets None and goes on without plates."""
    pa = build_parser().parse_args(list(extras))
    pa.plate_preload = 'now'
    missing = [m for m in plate_packages_missing(pa) if not (no_ocr and m in ('torch', 'transformers', 'huggingface_hub', 'fast_plate_ocr', 'PIL'))]
    if missing:
        log(f'[plate] NOT INSTALLED: {", ".join(missing)}\n[plate] pip install open-image-models==0.6.0 onnxruntime fast-plate-ocr')
        if exit_on_fail:
            sys.exit(2)
        return None, pa
    eng = PlateEngine(pa, log=log)
    log('[plate] preparing the plate detector and the OCR model (the first run downloads the small OCR model) ...')
    t0 = time.monotonic()
    eng.preload(ocr=not no_ocr, background=False)
    if eng.det_failed:
        log(f'[plate] detector FAILED: {eng.det_failed}')
        if exit_on_fail:
            sys.exit(2)
        return None, pa
    if not no_ocr and eng.ocr_failed:
        log(f'[plate] ############ OCR FAILED: {eng.ocr_failed}\n[plate] only the detector boxes will be shown.')
        no_ocr = True
    log(f'[plate] ready in {time.monotonic() - t0:.0f} s' + (' (detector only)' if no_ocr else ': detector + OCR loaded'))
    eng.detector_only = no_ocr
    return eng, pa


class Vision:
    def __init__(self, a, det, typer, cfv, spec, car_type, log=print):
        self.a, self.det, self.typer, self.cfv, self.spec, self.log = a, det, typer, cfv, spec, log
        self.want = None if not car_type else (typer.names.index(car_type) if typer else None)
        if car_type and typer is None:
            log(f"[type] CLIP is not available: the car type '{car_type}' is NOT checked (colour only)")
        self.tracker = Tracker(conf_new=a.conf_new, confirm=a.confirm, coast=a.coast, smooth=a.smooth)
        self.k = self.info_wh = None
        self.last_cfv_info = None
        self.cfv_failed = False
        self.on_colour = None                              # called (once per frame) the moment a fresh track matches the colour - before CLIP runs
        self._cfv_lock = threading.Lock()
        self.infer_ms, self.fps, self.t_last = 0.0, 0.0, time.monotonic()
        self.types = list(typer.names) if typer else []

    def set_info(self, k, wh):
        self.k, self.info_wh = list(k), tuple(wh)

    def bearing(self, cx, W):
        """degrees, + = left of the robot."""
        if self.k is not None and self.info_wh:
            fx, cu = self.k[0] * W / self.info_wh[0], self.k[2] * W / self.info_wh[0]
        elif self.a.hfov_deg > 0:
            fx, cu = (W / 2) / math.tan(math.radians(self.a.hfov_deg) / 2), W / 2
        else:
            return None
        return math.degrees(math.atan2(-(cx - cu), fx))

    def process(self, bgr, depth, match=True):
        """One frame -> the visible tracks, each with: box, conf, range (m), bearing (deg), full, fresh, colour_ok, type_ok, colour, type_p."""
        a = self.a
        t0 = time.monotonic()
        H, W = bgr.shape[:2]
        dets = self.det.detect(bgr)
        self.infer_ms = 0.8 * self.infer_ms + 0.2 * (time.monotonic() - t0) * 1000.0
        tracks = self.tracker.update([d for d in dets if min(d[2] - d[0], d[3] - d[1]) >= a.min_box])
        now = time.monotonic()
        hinted = False
        for t in tracks:
            rng, mask = box_depth(depth, t.box, (W, H))
            t.range = rng if rng is None or rng <= a.max_range else None
            t.bearing = self.bearing((t.box[0] + t.box[2]) / 2, W)
            t.full = full_box(t.box, W, H, a.margin)
            x1, y1, x2, y2 = (int(v) for v in t.box)
            crop = bgr[y1:y2, x1:x2]
            t.colour_ok = t.type_ok = False
            if crop.size == 0:
                continue
            sc = min(1.0, a.colour_px / max(crop.shape[:2]))              # naming a <=96 px copy is as accurate and ~10x cheaper
            small = cv2.resize(crop, None, fx=sc, fy=sc, interpolation=cv2.INTER_AREA) if sc < 1.0 else crop
            valid = None
            if mask is not None:
                valid = cv2.resize(mask.astype(np.uint8), (small.shape[1], small.shape[0]), interpolation=cv2.INTER_NEAREST) > 0
                if valid.mean() < 0.08:
                    valid = None
            if t.fresh and match and self.spec:
                t.col_ratio = self.spec.ratio(small, valid)
            t.colour_ok = (not self.spec) or (t.fresh and t.col_ratio >= 1.0)
            if t.colour_ok and t.fresh and self.spec and not hinted and self.on_colour is not None:
                hinted = True
                self.on_colour()                                       # colour first: the robot stops now, CLIP (and CFV) then look at this same frame
            if t.t_col <= now - a.colour_period or not t.colour:
                t.t_col = now
                t.colour = name_colour(small, valid)[:2]
            t.too_small = bool(self.typer is not None and self.want is not None and min(crop.shape[:2]) < a.type_min_px)
            if self.typer is not None and min(crop.shape[:2]) >= a.type_min_px:
                need = t.fresh and match and self.want is not None and t.colour_ok
                if (need and now - t.t_type > a.type_cache) or now - t.t_type > a.type_period:
                    t.t_type = now
                    try:
                        p = self.typer.probs(crop)
                        t.type_now = p
                        t.type_p = p if t.type_p is None else 0.6 * t.type_p + 0.4 * p
                        t.n_type += 1
                    except Exception as exc:                  # noqa: BLE001
                        self.log(f'[type] failed ({exc!r}); the car type is no longer checked')
                        self.typer, self.want = None, None
            if self.want is None or self.typer is None:
                t.type_ok = True
            else:
                p = t.type_now
                t.type_ok = bool(p is not None and now - t.t_type < 1.5 and (int(np.argmax(p)) == self.want or p[self.want] >= a.type_min))
        dt = time.monotonic() - self.t_last
        self.t_last = time.monotonic()
        self.fps = 0.9 * self.fps + 0.1 / max(dt, 1e-3)
        return tracks

    cfv_loader = None

    def ensure_cfv(self):
        """The CFV network is loaded when the first car matches (YOLO + CLIP alone are enough to search): a smaller start-up memory peak."""
        if self.cfv is None and self.cfv_loader is not None and not self.cfv_failed:
            with self._cfv_lock:                                       # a match that arrives while the background load runs waits for that same load
                if self.cfv is None and not self.cfv_failed:
                    self.log('[cfv] loading the CFV network ...')
                    t0 = time.monotonic()
                    try:
                        self.cfv = self.cfv_loader()
                        self.log(f'[cfv] ready in {time.monotonic() - t0:.1f} s')
                    except Exception as exc:                  # noqa: BLE001
                        self.cfv_failed = True
                        self.log(f'[cfv] could not be loaded: {exc!r}')
        return self.cfv is not None

    def preload_cfv(self, background=True):
        """Load CFV before the first match, so the lock-in never waits for it.  In the background the robot can start exploring at once."""
        if background:
            threading.Thread(target=self.ensure_cfv, daemon=True).start()
        else:
            self.ensure_cfv()

    def release_cfv(self):
        """The rear is reached: CFV is not needed any more (memory on a small computer)."""
        if getattr(self, 'cfv', None) is not None:
            self.cfv, self.cfv_failed = None, True
            import gc
            gc.collect()
            self.log('[cfv] released')

    def cfv_side(self, bgr, box):
        """-> (lines, rear side); the full result (view, scores) is kept in self.last_cfv_info for the picture."""
        self.last_cfv_info = None
        if not self.ensure_cfv():
            return ['CFV unavailable'], None
        lines, side, self.last_cfv_info = classify_car(self.cfv, bgr, box, self.a.cfv_confidence, self.a.cfv_margin)
        return lines, side


# =====================================================================================================================
# the mission: SCOUT 360 -> (6 m straight -> SCOUT 360) -> CENTER / APPROACH -> VERIFY -> CFV -> DEPTH -> PLAN -> NAV
# ROS-free: a ROS node (below) or the simulator feeds on_odom / on_depth / on_info / on_frame and calls tick() for the velocity.
# =====================================================================================================================
def resolve_search_defaults(cfg):
    """--max-scouts default depends on the mode (idempotent): 8 look-rounds, or 30 legs when the robot does not turn on the spot."""
    if getattr(cfg, 'max_scouts', None) is None:
        cfg.max_scouts = 8 if getattr(cfg, 'scout_turn', True) else 30
        if getattr(cfg, 'explore', '') == 'grid':                          # one look-round per cell: the budget is the cell count
            half = cfg.area_radius if getattr(cfg, 'area_radius', 0.0) > 0 else cfg.grid_half
            cfg.max_scouts = int(math.ceil(2.0 * half / cfg.grid_cell)) ** 2 + 6
    return cfg


def plate_view_queue(text):
    """'here,back,close' -> ['back', 'close']: the views tried AFTER the one where the robot arrives ('here'); unknown names are ignored."""
    out = []
    for w in str(text).replace(';', ',').split(','):
        w = w.strip().lower()
        if w in ('back', 'close') and w not in out:
            out.append(w)
    return out


class Mission:
    SEARCH = ('SCOUT', 'LINEAR', 'EXPLORE')
    MATCHING = ('SCOUT', 'LINEAR', 'EXPLORE', 'CENTER', 'APPROACH', 'BACKOFF', 'VERIFY', 'ONESHOT', 'LOOK', 'SIDE', 'CHECK')
    WATCHING = ('CENTER', 'BACKOFF', 'VERIFY', 'CFV')                      # a target must stay in view
    TRACKING = WATCHING + ('APPROACH',)
    NEEDS_FRAMES = ('SCOUT', 'LINEAR', 'EXPLORE', 'CENTER', 'APPROACH', 'BACKOFF')

    def __init__(self, cfg, P, log=print):
        resolve_search_defaults(cfg)
        self.c, self.P, self._log = cfg, P, log
        self.lock = threading.RLock()
        self.state, self.state_t, self.t = 'WAIT', 0.0, 0.0
        self.pose, self.pose_t, self.last_motion_t = None, -1e9, 0.0
        self.depth, self.depth_t, self.info = None, -1e9, None
        self.frame_t, self.frame_wh = -1e9, None
        self.grid = None if cfg.no_grid else ObstacleGrid()
        self.grid_t = -1e9
        self.finished, self.result = False, None
        self.lines = []                                   # shown under the picture
        # search
        self.scout_no, self.rot, self.last_yaw, self.scout_xy = 1, 0.0, None, None
        self.lin_dist, self.lin_last, self.lin_turn, self.lin_t0, self.lin_sign = 0.0, None, None, 0.0, 1
        self.search_state = 'SCOUT'
        self.explore, self.visited, self.search_t0 = None, [], None
        self.find_hits = {}
        self.side_n, self.side_src, self.side_info = 0, None, None
        self.side_phase, self.side_job, self.first, self.cfv_dead = 'final', None, None, False
        self.cfv_ok, self.corr, self.standoff_d = True, False, None
        self.pv, self.pm, self.plate_flips = None, None, 0                  # v15: plate fallback (views at an end, the other end), the small plate move
        self.flips, self.checked, self.rear_check, self.check, self.plan_standoff, self.check_masses = 0, False, 'off', None, False, []
        self.scouted = []                                 # where a 360 deg look-round was done (a second one nearby is skipped)
        self.gs, self.trace = None, []                    # the grid search (explore == 'grid') and the robot's trace (t, x, y, yaw)
        self.skipped_scouts = 0
        self.avoid_on, self.avoid_t, self.avoid_dir, self.avoid_n, self.avoid_log = False, -1e9, 0.0, 0, -1e9
        self.last_bgr, self.find_axis, self.find_best, self.look_n, self.best_bgr = None, None, None, 0, None
        self.area_c = None                                # centre of the --area-radius search area (where the search started)
        self.orient_n = 0                                 # CFV tries made while the robot stands still after the colour / type lock
        self.hold_t = -1e9                                # colour matched in a frame: motion is held until CLIP has answered for that frame
        self.small_lead_scout = None
        self.lead_hold = None
        self.car_seen_t = -1e9
        self.frame_dt, self.depth_dt = 0.1, 0.1               # measured gaps between camera / depth messages (robot clock): ~0.7 s in Gazebo at RTF 0.34
        self.pose_hist = deque(maxlen=300)
        self.nbv, self.nbv_tried, self.view_info = None, [], None     # next-best-view: the drive, the angles around the car already looked from, the last CFV result
        self.lost_total = 0                               # times the same search lost the car again without ever making a plan
        self.cfv_busy = False                             # the vision thread is inside a CFV call (the first one loads the network: tens of seconds)
        self.lead = None                                  # (world bearing, scout number): a matching car was seen there but lost / out of range
        self.rng = random.Random(getattr(cfg, 'explore_seed', None))
        self.zones, self.rejects = [], 0
        self.last_clear, self.clear_why, self.last_w = None, '', 0.0
        self.refine_t, self.refines, self.unblock = -1e9, 0, None
        # target
        self.obs, self.obs_t = None, -1e9
        self.target_wb, self.target_xy = None, None
        self.lost_since, self.lost_count, self.center_ok = None, 0, 0
        self.votes, self.allow_partial, self.back_start = [], False, None
        self.cfv_n, self.streak, self.prev_side, self.last_cfv, self.cfv_box, self.rear_side = 0, 0, None, -1e9, None, None
        self.dframes, self.dpose = [], None
        self.repos, self.repo = 0, None
        self.car = self.goal = self.bumper = self.path = None
        self.nav, self.replans = None, 0
        self.est_points, self.est_pose = None, None
        self.appr, self.appr_n, self.stuck = None, 0, None
        self.repo_sign, self.repo_moved, self.target_id = 1, 1.0, None
        self.lin_turn_t = -1e9
        self.nav_watch, self.nav_votes = False, []        # one-frame mode: keep checking colour / type on the way to the rear
        self.snap = None                                  # depth + pose of the frame that matched (one-frame mode)
        self.orient = None                                # CFV result shown on the car: dict(id, t, label)
        self.pl = None                                    # v9: the plate stage after the rear (None until it starts)
        self.check_hist = []                              # rear check: what each end looked like (end 0 = the first one chosen), to choose between two doubtful ends

    # ------------------------------------------------------------------------------------------------ helpers
    def log(self, s):
        self._log(f'[{self.t:7.1f}s {self.state}] {s}')

    def set_state(self, s):
        self.log(f'-> {s}')
        self.state, self.state_t = s, self.t

    @property
    def want_match(self):
        return (self.state in self.MATCHING or (self.state == 'NAV' and self.nav_watch)) and not self.finished

    def status(self):
        s = f'{self.state}'
        if self.state in self.SEARCH or self.state == 'WAIT':
            s += f' | scout {self.scout_no}/{self.c.max_scouts}'
            if self.state == 'SCOUT':
                s += f' {math.degrees(self.rot):.0f}/360 deg'
            if self.state == 'LINEAR':
                s += f' {self.lin_dist:.1f}/{self.c.move_m:.0f} m'
            if self.gs is not None:
                cnt = self.gs.counts()
                s += f' | grid {cnt["visited"]}/{cnt["total"]} cells'
            if self.state == 'EXPLORE' and self.explore is not None:
                s += f' -> ({self.explore.goal[0]:.1f}, {self.explore.goal[1]:.1f}) {self.explore.why}'
        if self.state == 'NBV' and self.nbv is not None:
            s += f' -> ({self.nbv.goal[0]:.1f}, {self.nbv.goal[1]:.1f}) view {self.repos}/{self.c.max_views}'
        if self.pl is not None and not self.finished:
            s += f' | plate {self.pl.phase}: {len(self.pl.cands)} seen, {len(self.pl.reads)} read'
        if self.result:
            s += f' | {self.result["outcome"]}' + (f' plate {self.result["plate"]}' if self.result.get('plate') else '')
        return s + ('' if self.c.execute else ' | PREVIEW (no --execute)')

    def finish(self, outcome, **kw):
        self.result = dict(outcome=outcome, scouts=self.scout_no, rejects=self.rejects, **kw)
        self.finished = True
        self.log(f'*** {outcome} ' + ' '.join(f'{k}={v}' for k, v in kw.items() if not isinstance(v, (list, dict, np.ndarray))))
        self.state = 'DONE'

    def stationary(self):
        return self.t - self.last_motion_t > 1.0

    def xy_of(self, t):
        """odom (x, y) of the car's centre, from a track's range and bearing (None without depth)."""
        if self.pose is None or t.range is None or t.bearing is None:
            return None
        x, y, yaw = self.pose
        r = t.range / max(0.3, math.cos(math.radians(t.bearing))) + CAR_WIDTH / 2.0
        wb = yaw + math.radians(t.bearing)
        return (x + CAMERA_X * math.cos(yaw) + r * math.cos(wb), y + CAMERA_X * math.sin(yaw) + r * math.sin(wb))

    def rejected(self, t):
        if not self.zones or self.pose is None:
            return False
        xy = self.xy_of(t)
        wb = self.pose[2] + math.radians(t.bearing)
        for z in self.zones:
            if xy is not None and z['xy'] is not None:
                if math.hypot(xy[0] - z['xy'][0], xy[1] - z['xy'][1]) < self.c.zone_r:
                    return True
            elif math.hypot(self.pose[0] - z['robot'][0], self.pose[1] - z['robot'][1]) < 1.5 and abs(wrap(wb - z['wb'])) < math.radians(10):
                return True
        return False

    def front_clear(self):
        """Nearest return (m) in a band straight ahead of the camera; None = no data."""
        d = self.depth
        if d is None or self.t - self.depth_t > self.age(1.0, 1.1 * self.depth_dt):
            return None
        h, w = d.shape
        band = d[int(.34 * h):int(.49 * h) + 1, int(.35 * w):int(.65 * w) + 1]                 # above the horizon: never the floor
        intr = intrinsics_for(self.info, self.c.hfov_deg, w, h) if (self.info is not None and self.corr) else None
        if intr is not None:                                             # search drives only: the corridor the robot sweeps: everything within +-CORRIDOR m of its line, not a fixed picture strip
            full = d[int(.34 * h):int(.49 * h) + 1, :]
            lateral = np.abs((np.arange(w)[None, :] - intr[2]) / intr[0] * full)
            band = np.where(lateral < CORRIDOR, full, np.nan)
        v = band[np.isfinite(band) & (band > 0.15)]
        if v.size < 0.02 * band.size and intr is not None and v.size == 0 and np.isfinite(full).sum() >= 0.1 * full.size:
            self.clear_why = 'nearest return'
            self.last_clear = float(np.percentile(full[np.isfinite(full) & (full > 0.15)], 5)) if (np.isfinite(full) & (full > 0.15)).any() else 9.0
            return 9.0                                                   # something valid beside the corridor, nothing in it: free
        if v.size < 0.02 * band.size:                                    # nothing valid: a wall closer than the sensor minimum?
            self.clear_why = 'no valid depth ahead (something closer than the sensor minimum?)'
            return 0.0 if (self.last_clear is not None and self.last_clear < 1.2) else None
        self.clear_why = 'nearest return'
        self.last_clear = float(np.percentile(v, 5))
        return self.last_clear

    def _avoid(self):
        """Reactive avoidance from the depth image, for the search drives: (speed scale 0.3..1, steering bias rad/s).  Something new closer than
        --avoid-dist straight ahead slows the robot down and turns it towards the more open side (kept for 1.5 s so it does not flip-flop);
        the hard stop in _safe() still applies underneath."""
        ad = self.c.avoid_dist
        d = self.depth
        if ad <= 0 or d is None or self.t - self.depth_t > self.age(1.0, 1.1 * self.depth_dt):
            self.avoid_on = False
            return 1.0, 0.0
        h, w = d.shape
        rows = d[int(.34 * h):int(.49 * h) + 1]

        def clear(a, b):
            v = rows[:, int(a * w):int(b * w) + 1]
            v = v[np.isfinite(v) & (v > 0.15)]
            return float(np.percentile(v, 10)) if v.size > 0.02 * rows[:, int(a * w):int(b * w) + 1].size else None
        c0 = clear(.35, .65)
        if c0 is None or c0 >= ad:
            if self.t - self.avoid_t > 1.5:
                self.avoid_on = False
            return 1.0, 0.0
        left, right = clear(0.0, .40), clear(.60, 1.0)
        left, right = (left if left is not None else 0.0), (right if right is not None else 0.0)
        if self.t - self.avoid_t > 1.5 or self.avoid_dir == 0:
            self.avoid_dir = 1.0 if left >= right else -1.0                    # image left = robot left = positive yaw rate
        self.avoid_t, self.avoid_on = self.t, True
        frac = float(np.clip((ad - c0) / max(0.2, ad - self.c.stop_dist), 0.0, 1.0))
        if self.avoid_n == 0 or self.t - self.avoid_log > 4.0:
            self.log(f'depth: obstacle {c0:.2f} m ahead, steering {"left" if self.avoid_dir > 0 else "right"} (left {left:.1f} m, right {right:.1f} m)')
            self.avoid_log = self.t
        self.avoid_n += 1
        return 1.0 - 0.7 * frac, self.avoid_dir * 0.6 * frac

    def side_clear(self):
        """(left, right) 20th-percentile range (m) of the two halves of the depth image."""
        d = self.depth
        if d is None:
            return 0.0, 0.0
        h, w = d.shape
        out = []
        for part in (d[int(.34 * h):int(.49 * h) + 1, :w // 2], d[int(.34 * h):int(.49 * h) + 1, w // 2:]):
            v = part[np.isfinite(part) & (part > 0.15)]
            out.append(float(np.percentile(v, 20)) if v.size > 0.02 * part.size else 0.0)
        return out[0], out[1]                                            # image left half = robot left

    # ------------------------------------------------------------------------------------------------ inputs
    def age(self, base, dt):
        """An age limit in robot seconds that still works when the camera only delivers every `dt` s (a slow simulator)."""
        return max(base, 2.2 * dt)

    def pose_at(self, t):
        """The odometry pose at robot time t (interpolated; the newest pose when t is not covered)."""
        h = self.pose_hist
        if not h or t >= h[-1][0]:
            return self.pose
        prev = None
        for ts, p in h:
            if ts >= t:
                if prev is None or ts == prev[0]:
                    return p
                f = (t - prev[0]) / (ts - prev[0])
                q = prev[1]
                return (q[0] + f * (p[0] - q[0]), q[1] + f * (p[1] - q[1]), wrap(q[2] + f * wrap(p[2] - q[2])))
            prev = (ts, p)
        return self.pose

    def on_odom(self, t, x, y, yaw, v=0.0, w=0.0):
        with self.lock:
            self.t = max(self.t, t)
            self.last_w = w
            self.pose, self.pose_t = (x, y, yaw), t
            self.pose_hist.append((t, self.pose))
            if not self.trace or math.hypot(x - self.trace[-1][1], y - self.trace[-1][2]) > 0.15 or abs(wrap(yaw - self.trace[-1][3])) > 0.3:
                self.trace.append((t, x, y, yaw))
                if len(self.trace) > 20000:
                    del self.trace[::2]
            if abs(v) > 0.02 or abs(w) > 0.025:
                self.last_motion_t = t

    def on_info(self, k, width, height):
        with self.lock:
            self.info = SimpleNamespace(k=list(k), width=width, height=height)
            self.P.set_info(k, (width, height))

    def on_depth(self, t, depth):
        with self.lock:
            self.t = max(self.t, t)
            if 0.0 < t - self.depth_t < 3.0:
                self.depth_dt = 0.8 * self.depth_dt + 0.2 * (t - self.depth_t)
            self.depth, self.depth_t = depth, t
            if self.state == 'DEPTH' and self.stationary() and self.pose is not None:
                if not self.dframes:
                    self.dpose = self.pose
                if len(self.dframes) < self.c.depth_frames:
                    self.dframes.append(depth.copy())
            if self.grid is not None and self.pose is not None and t - self.grid_t > 0.4 and self.state not in ('DEPTH', 'PLAN'):
                self.grid_t = t
                dh, dw = depth.shape
                intr = intrinsics_for(self.info, self.c.hfov_deg, dw, dh)
                if intr is not None:
                    skip = []
                    if self.obs is not None and self.frame_wh and t - self.obs_t < 1.0:       # the car we are after is not an obstacle
                        s = dw / self.frame_wh[0]
                        skip.append((int(self.obs.box[0] * s) - 3, int(self.obs.box[2] * s) + 3))
                    self.grid.add(depth, intr, self.pose, skip)
                    if self.c.explore != 'linear':
                        self.grid.see(depth, intr, self.pose)

    def on_frame(self, t, bgr, tracks):
        """Vision thread: one processed colour frame.  Heavy CFV runs outside the lock."""
        job = None
        with self.lock:
            self.t = max(self.t, t)
            if 0.0 < t - self.frame_t < 3.0:
                self.frame_dt = 0.8 * self.frame_dt + 0.2 * (t - self.frame_t)
            self.frame_t, self.frame_wh, self.last_bgr = t, (bgr.shape[1], bgr.shape[0]), bgr
            self._plate_feed(t, bgr, tracks)
            if not self.finished and self.pose is not None:
                job = self._frame_logic(t, bgr, tracks)
            if job is not None:
                self.cfv_busy = True                          # set before the lock is released: tick() must not time the answer out
        if job is not None:
            try:
                lines, side = self.P.cfv_side(job[0], job[1])
                info = getattr(self.P, 'last_cfv_info', None)
            except Exception as exc:                          # noqa: BLE001
                lines, side, info = [f'CFV failed: {exc!r}'], None, None
            with self.lock:
                self.cfv_busy = False
                if self.state in self.WATCHING and self.obs is not None:
                    self.obs_t = max(self.obs_t, self.t)      # the target was not 'lost': the vision thread was busy, not blind
                self.state_t = max(self.state_t, self.t) if self.state == 'CFV' else self.state_t
                self._cfv_result(lines, side, info)

    # ------------------------------------------------------------------------------------------------ frame logic
    def _frame_logic(self, t, bgr, tracks):
        st = self.state
        if st in self.SEARCH:
            if st == 'SCOUT' or self.c.detect_moving:
                self._search_frame(tracks)
            if self.state == 'ONESHOT' and self.obs is not None:       # matched in THIS frame: the orientation comes from this same frame
                self.cfv_box = tuple(self.obs.box)
                return (bgr, self.cfv_box)
            if self.state == 'SIDE' and self.side_job is not None:     # --find-only: CFV on the frame that completed the colour lock
                job, self.side_job = self.side_job, None
                return job
            return None
        if st == 'NAV' and self.nav_watch:
            self._nav_watch_frame(t, tracks)
            return None
        if st == 'ONESHOT':
            return self._oneshot_frame(t, bgr, tracks)
        if st == 'CHECK':
            return self._check_frame(t, bgr, tracks)
        if st == 'PLATE':
            return self._plate_frame(t, bgr)
        if st == 'LOOK':
            return self._look_frame(t, bgr, tracks)
        if st == 'SIDE':
            return self._side_frame(t, bgr, tracks)
        if st not in self.TRACKING:
            return None
        self._track_target(tracks)
        if st == 'VERIFY':
            self._verify_frame(t)
        elif st == 'CFV':
            o = self.obs
            if self.stationary() and o is not None and t - self.obs_t < self.age(0.5, self.frame_dt) and o.fresh and t - self.last_cfv >= 1.0:
                self.last_cfv, self.cfv_box = t, tuple(o.box)
                return (bgr, tuple(o.box))
            if not self.stationary():
                self.streak, self.prev_side = 0, None
        return None

    def _oneshot_frame(self, t, bgr, tracks):
        """The robot stands still on the colour + type lock.  Every further frame that still matches gets its own CFV try; the first one that names
        the rear side is the frame the pose is taken from (depth + odometry of that same instant)."""
        self._track_target(tracks)
        o = self.obs
        if self.snap is not None or self.cfv_busy or o is None or t - self.obs_t > self.age(0.5, self.frame_dt) or not o.fresh:
            return None
        if not (o.colour_ok and o.type_ok) or o.range is None or o.range > self.c.oneshot_range:
            return None
        if self.depth is None or self.info is None or self.t - self.depth_t > self.age(0.5, self.depth_dt):
            return None
        self.snap = (self.depth.copy(), self.pose_at(self.depth_t), self.depth_t)
        self.cfv_box = tuple(o.box)
        return (bgr, self.cfv_box)

    def _orient_retry(self, why):
        """That frame gave no usable orientation / pose.  Stay stopped and try the next matching frame; when the tries are used up take a new
        viewpoint (next best view) - the car has matched in every one of those frames - or fall back to the staged flow."""
        c = self.c
        self.snap = None
        self.orient_n += 1
        if self.orient_n < c.orient_tries:
            self.state_t = self.t                                        # the 5 s no-answer limit counts from the last try
            self.log(f'{why}: staying stopped, CFV try {self.orient_n + 1}/{c.orient_tries} on the next matching frame')
            return
        cut = ' (the car is cut by the picture edge)' if self.obs is not None and not self.obs.full else ''
        if c.nbv and c.execute and self.target_xy is not None and self.orient_n >= 3:
            return self._reposition(f'{why} in {self.orient_n} matching frames{cut}')
        self.log(f'{why} in {self.orient_n} frame(s): centring on the car and checking the match first')
        self.set_state('CENTER' if c.execute else 'VERIFY')

    def colour_hint(self):
        """Vision thread, the first moment a fresh track matches the colour: hold the robot (the next velocity command is zero)."""
        if self.c.hold_s > 0 and self.state in self.SEARCH and (self.state == 'SCOUT' or self.c.detect_moving):
            self.hold_t = self.t

    def _search_frame(self, tracks):
        if any(t.fresh for t in tracks):
            self.car_seen_t = self.t
        cand = [t for t in tracks if t.fresh and t.colour_ok and t.type_ok and t.bearing is not None and not self.rejected(t)
                and not (t.range is None and self.lead_hold == self.scout_no)            # a far car already noted as a lead: not again in this scout
                and not (self.c.find_only and t.range is None)]                      # locating needs a distance: a car without range is a lead first
        if cand:
            best = max(cand, key=lambda t: t.conf * (t.box[2] - t.box[0]))
            if self.c.find_only and self.c.find_frames > 1:              # locating has no later check: the same car must match in --find-frames frames
                prev = self.find_hits.get(best.id, [])
                hits = (prev if prev and self.t - prev[-1] <= self.age(0.5, self.frame_dt) else []) + [self.t]       # consecutive frames only
                self.find_hits = {best.id: hits}
                if len(hits) < self.c.find_frames:
                    self.hold_t = self.t                                 # stand still for the confirming frame
                    return
            self.hold_t = -1e9
            self._trigger(best)
            return
        self.hold_t = -1e9                                                           # CLIP has answered for this frame: no car, drive on
        for t in tracks:                                                             # colour matches but the car is too small to type: go that way
            if t.fresh and t.colour_ok and (getattr(t, 'too_small', False) or (self.c.find_only and t.range is None)) and t.bearing is not None and self.small_lead_scout != self.scout_no and not self.rejected(t):
                self.small_lead_scout = self.scout_no
                self.lead, self.lead_hold = (self.pose[2] + math.radians(t.bearing), self.scout_no), self.scout_no
                self.log(f'colour matches a car too small to type or too far to range (box {min(t.box[2] - t.box[0], t.box[3] - t.box[1]):.0f} px, bearing {t.bearing:+.0f} deg): '
                         'the next exploration drive heads that way')
                break

    def _trigger(self, t):
        self.search_state = self.state
        self.obs, self.obs_t, self.target_id = t, self.t, t.id
        self.target_wb = self.pose[2] + math.radians(t.bearing)
        self.target_xy = self.xy_of(t)
        top = ''
        if t.type_now is not None and self.P.typer is not None:
            i = int(np.argmax(t.type_now))
            top = f', type {self.P.typer.names[i]} {t.type_now[i] * 100:.0f}%'
        self.log(f'MATCH in one frame: car #{t.id} conf {t.conf:.2f}, colour ratio {t.col_ratio:.1f}{top}, '
                 f'{"%.1f m" % t.range if t.range is not None else "-- m"}, bearing {t.bearing:+.0f} deg')
        if self.c.find_only:                                             # locate only: stop here, report where the car is (after a better look)
            self.repos, self.nbv_tried, self.view_info, self.find_best, self.first = 0, [], None, None, None
            return self._find_start(t)
        self.votes, self.allow_partial, self.back_start = [], False, None
        self.cfv_n, self.streak, self.prev_side, self.last_cfv = 0, 0, None, -1e9
        self.lost_since, self.lost_count, self.center_ok, self.repos, self.appr_n, self.appr = None, 0, 0, 0, 0, None
        self.nbv, self.nbv_tried, self.view_info = None, [], None
        self.orient_n = 0
        o = self.c.oneshot_range
        depth_age = self.t - self.depth_t
        depth_ok = self.depth is not None and depth_age < self.age(0.5, self.depth_dt) and self.info is not None
        if self.c.oneshot and depth_ok and t.range is not None and t.range <= o:
            self.snap = (self.depth.copy(), self.pose_at(self.depth_t), self.depth_t)       # depth + the pose it was taken from
            return self.set_state('ONESHOT')
        if self.c.oneshot:
            why = (f'no fresh depth: the newest is {depth_age:.1f} s old' if self.depth is not None else 'no depth image yet') if not depth_ok else ('no range' if t.range is None else f'car at {t.range:.1f} m is beyond {o:.1f} m')
            self.log(f'one-frame orientation skipped ({why}): approaching first')
        self.set_state('CENTER' if self.c.execute else 'VERIFY')

    def _track_target(self, tracks):
        """The track at the target's world bearing (within 12 deg) is the target; update its bearing / position."""
        if self.target_wb is None:
            return
        best = next((t for t in tracks if t.id == self.target_id and t.fresh and t.bearing is not None), None)      # same tracker id: the same car
        if best is None and self.t - self.obs_t > 1.5:                   # lost for 1.5 s: a car that MATCHES at the target's world bearing (12 deg)
            cand = [(abs(wrap(self.pose[2] + math.radians(t.bearing) - self.target_wb)), t.id, t) for t in tracks
                    if t.fresh and t.bearing is not None and t.colour_ok and t.type_ok
                    and abs(wrap(self.pose[2] + math.radians(t.bearing) - self.target_wb)) < math.radians(12)]
            best = min(cand, key=lambda c: c[:2])[2] if cand else None
        if best is not None:
            self.obs, self.obs_t, self.target_id = best, self.t, best.id
            self.target_wb = wrap(self.target_wb + 0.5 * wrap(self.pose[2] + math.radians(best.bearing) - self.target_wb))
            xy = self.xy_of(best)
            if xy is not None:
                self.target_xy = xy if self.target_xy is None else (0.6 * self.target_xy[0] + 0.4 * xy[0], 0.6 * self.target_xy[1] + 0.4 * xy[1])

    def _verify_frame(self, t):
        o = self.obs
        if not self.stationary():
            self.votes = []
            return
        if o is None or t - self.obs_t > self.age(0.5, self.frame_dt) or not o.fresh:
            return
        if self.c.require_full and not (o.full or self.allow_partial or t - self.state_t > 8.0):
            return                                                  # wait for a frame where the whole car is inside the picture
        if (self.c.require_full and not o.full and not self.allow_partial and self.c.nbv and self.c.execute and self.target_xy is not None
                and self.repos < self.c.max_views):
            return self._reposition('the whole car does not fit in the picture from here (cut by the picture edge)')
        self.votes.append(bool(o.colour_ok and o.type_ok))
        if len(self.votes) < self.c.verify_frames:
            return
        frac = sum(self.votes) / len(self.votes)
        if frac >= self.c.verify_frac:
            self.log(f'verified: {sum(self.votes)}/{len(self.votes)} frames agree (colour + type)')
            self.cfv_n, self.streak, self.prev_side, self.last_cfv = 0, 0, None, -1e9
            self.set_state('CFV')
        else:
            self._reject(f'verification failed: only {sum(self.votes)}/{len(self.votes)} frames match the colour / type')

    def _cfv_result(self, lines, side, info=None):
        if self.state == 'ONESHOT':
            return self._oneshot_result(lines, side, info)
        if self.state == 'SIDE':
            return self._side_result(lines, side, info)
        if self.state == 'CHECK':
            return self._check_result(lines, info)
        if self.state != 'CFV':
            return
        self._show_orientation(info)
        self.lines = lines
        self.log(' | '.join(lines))
        if side is not None:
            self.streak = self.streak + 1 if side == self.prev_side else 1
            self.prev_side = side
        else:
            self.streak, self.prev_side = 0, None
        self.log(f'Side confirmation: {self.streak}/{self.c.confirm_frames}')
        if self.streak >= self.c.confirm_frames:
            self.rear_side = side
            self.log(f'IDENTIFIED: the rear is on the image {side.upper()} -> depth estimate')
            self.dframes, self.dpose = [], None
            self.set_state('DEPTH')
            return
        self.cfv_n += 1
        if self.cfv_n >= self.c.cfv_tries:
            self._reposition('CFV cannot tell the rear side from here (head-on / tail-on or low score)')

    def _nav_watch_frame(self, t, tracks):
        """A plan made from ONE frame is only as good as that frame: while driving, the car must keep matching the colour and type."""
        self._track_target(tracks)
        o = self.obs
        if o is None or t - self.obs_t > self.age(0.3, self.frame_dt) or not o.fresh:
            return
        self._refine(t, o)
        if self.state != 'NAV':
            return
        self.nav_votes = (self.nav_votes + [bool(o.colour_ok and o.type_ok)])[-10:]
        if len(self.nav_votes) >= 8 and sum(self.nav_votes) / len(self.nav_votes) < 0.35:
            n, k = sum(self.nav_votes), len(self.nav_votes)
            self.nav_watch = False
            self._reject(f'on the way the car matched the colour / type in only {n}/{k} frames: the one-frame match was wrong')

    def _refine(self, t, o):
        """The plan came from ONE (maybe partial, maybe far) frame.  While driving straight, the depth of the closer view re-estimates the car
        (the rear END is kept by direction, not by image side) and the path is re-planned when the car is not where the plan thought."""
        c, n = self.c, self.nav
        if not c.refine or c.keep_box or n is None or n.st != 'DRIVE' or self.refines >= 4 or t - self.refine_t < 1.5 or self.car is None:
            return
        if self.depth is None or self.info is None or self.frame_wh is None or t - self.depth_t > self.age(0.3, self.depth_dt) or abs(self.last_w) > 0.15:
            return
        self.refine_t = t
        dh, dw = self.depth.shape
        intr = intrinsics_for(self.info, c.hfov_deg, dw, dh)
        if intr is None:
            return
        trunc = (o.box[0] <= c.margin, o.box[2] >= self.frame_wh[0] - c.margin)
        hint = normalize_angle(self.car.rear_yaw - self.pose[2])
        try:
            est = estimate_car_from_depth(self.depth, scale_box(o.box, self.frame_wh, (dw, dh)), intr, None, trunc, rear_hint=hint)
        except RuntimeError as exc:
            self.log(f'refine: {exc}')
            return
        cr = est['car']
        if cr.length < 3.4:                                              # only part of the side was seen (not cut by the picture edge): worse than the plan
            self.log(f'refine: only {cr.length:.1f} m of the car seen: keeping the plan')
            return
        cw = robot_to_world((cr.x, cr.y), self.pose)
        new = Car(cw[0], cw[1], normalize_angle(cr.rear_yaw + self.pose[2]), cr.length)
        shift, dang = math.hypot(new.x - self.car.x, new.y - self.car.y), abs(wrap(new.rear_yaw - self.car.rear_yaw))
        if dang > 0.9 or shift > 4.0:
            self.log(f'refine: new estimate disagrees too much ({shift:.1f} m, {math.degrees(dang):.0f} deg): keeping the first one')
            return
        if shift > 0.35 or dang > 0.12:
            self.refines += 1
            self.log(f'refine: closer view moves the car by {shift:.2f} m / {math.degrees(dang):.0f} deg: re-planning ({self.refines}/4)')
            self.car = new
            self.est_points, self.est_pose = est['points'], self.pose
            self.set_state('PLAN')

    def _show_orientation(self, info):
        self.view_info = info
        label = orient_label(info)
        if label is not None and self.target_id is not None:
            self.orient = dict(id=self.target_id, t=self.t, label=label)

    def _oneshot_result(self, lines, side, info):
        """CFV on the frame that matched: if it names the rear, the depth of the same frame gives the car pose and A* starts at once."""
        self._show_orientation(info)
        self.lines = lines
        self.log('ONE FRAME: ' + ' | '.join(lines))
        if side is None:
            return self._orient_retry('the rear side is not clear in this frame')
        self.rear_side = side
        self.nav_watch, self.nav_votes, self.refines = True, [], 0
        self.log(f'IDENTIFIED from the matching frame: the rear is on the image {side.upper()} -> depth of the same frame')
        depth, pose, _ = self.snap
        self.dframes, self.dpose = [depth], pose
        self.snap = None
        if not self._estimate(oneshot=True) and not self.finished:
            self.dframes, self.dpose, self.nav_watch = [], None, False
            self._orient_retry('the depth of that frame cannot give the car pose')

    # ------------------------------------------------------------------------------------------------ rejects, lost, side-step
    def _reject(self, why):
        self.nav_watch, self.nav = False, None
        xy, wb = self.target_xy, self.target_wb
        self.zones.append(dict(xy=xy, wb=wb if wb is not None else 0.0, robot=self.pose[:2]))
        self.rejects += 1
        self.log(f'REJECT: {why} - searching on')
        self._resume_search()

    def _lost(self):
        self.lost_count += 1
        self.lost_total += 1
        if self.lost_count >= 2 or self.lost_total >= 3:
            return self._reject('the car was lost twice' if self.lost_count >= 2 else f'the car was found and lost {self.lost_total} times without a plan')
        self.log('target lost - searching on')
        if self.target_wb is not None and self.c.explore != 'linear':
            self.lead, self.lead_hold = (self.target_wb, self.scout_no), self.scout_no
            self.log(f'lead: the matching car was last seen towards {math.degrees(self.target_wb):.0f} deg - the next exploration drive heads that way')
        self._resume_search()

    def _resume_search(self):
        self.obs, self.target_wb, self.target_xy, self.nav = None, None, None, None
        self.state_t = self.t
        if self.search_state == 'EXPLORE':                                # the drive is given up: look round from here, then choose again
            self.search_state = 'SCOUT'
            self.scout_no += 1
            self.rot, self.scout_xy = 0.0, self.pose[:2]
            self.explore = None
        self.state = self.search_state
        if self.search_state == 'SCOUT' and self.scout_xy is not None and math.hypot(self.pose[0] - self.scout_xy[0], self.pose[1] - self.scout_xy[1]) > 1.5:
            self.rot, self.scout_xy = 0.0, self.pose[:2]                  # we are somewhere else now: the 360 starts again
        self.last_yaw = None
        self.lin_last = None
        self.log(f'-> {self.state} (resumed)')

    def _reposition(self, why):
        c = self.c
        if not c.execute:
            return self.finish('ABORTED', reason=why + ' (preview does not move: put the robot where the car is seen from the SIDE)')
        limit = c.max_views if c.nbv else c.max_repos
        if self.repos >= limit or self.target_xy is None:
            return self._reject(why + f' - after {self.repos} new viewpoints')
        self.repos += 1
        if c.nbv and self._begin_nbv(why):
            return
        x, y, yaw = self.pose
        to_car = math.atan2(self.target_xy[1] - y, self.target_xy[0] - x)
        rng = math.hypot(self.target_xy[0] - x, self.target_xy[1] - y)
        def free(sg):
            a = to_car + sg * math.pi / 2
            return self.grid is None or not any(self.grid.blocked(x + k * math.cos(a), y + k * math.sin(a)) for k in (0.8, 1.6))
        if not free(self.repo_sign):                                     # same side as last time (the view keeps turning round the car),
            self.repo_sign = -self.repo_sign                             # unless the obstacle map says it is blocked
            if not free(self.repo_sign):
                return self._reject(why + ' - no room to side-step')
        sign = self.repo_sign                                            # same side again otherwise: the view keeps turning round the car
        self.repo = dict(yaw_t=wrap(to_car + sign * math.pi / 2), dist=max(c.sidestep, 0.4 * rng) * (1.0 if self.repos == 1 else 1.6),
                         start=(x, y), t0=self.t)
        self.log(f'{why}: side-step {self.repo["dist"]:.1f} m to the {"left" if sign > 0 else "right"} ({self.repos}/{c.max_repos}) and look again')
        self.set_state('REPO_TURN')

    # ------------------------------------------------------------------------------------------------ tick -> (v, w)
    def tick(self, t):
        with self.lock:
            self.t = max(self.t, t)
            if self.finished:
                return 0.0, 0.0
            if self.pl is not None and self.pl.stop_req:
                self._plate_stop()
                return 0.0, 0.0
            if self._plate_hold():
                return 0.0, 0.0
            try:
                v, w = self._step()
                if self.finished:
                    return 0.0, 0.0
                self._watch_stuck(v)
            except RuntimeError as exc:
                if self.state == 'NAV' and self.plan_standoff and self.pose is not None and str(exc).startswith(('Blocked by an obstacle', 'Tracking departed')):
                    sd = (self.standoff_d or self.c.check_dist) - 1.0         # the look-from point has no room (wall, other car): look from nearer, or skip the look
                    self.standoff_d = sd
                    if sd < 1.6:
                        self.checked, self.rear_check = True, 'skipped (no room)'
                        self.log(f'{exc}; no room for a look-from point: going straight to the rear without the check')
                    else:
                        self.log(f'{exc}; the look-from point is too tight, trying {sd:.1f} m behind the rear')
                    self.unblock = self.pose[:2]
                    self.set_state('NAV_BACK' if str(exc).startswith('Blocked') else 'PLAN')
                    return 0.0, 0.0
                if self.state == 'NAV' and str(exc).startswith('Blocked by an obstacle') and self.replans < 2 and self.pose is not None:
                    self.replans += 1
                    x, y, yaw = self.pose
                    if self.grid is not None:
                        self.grid.mark(x + 0.5 * math.cos(yaw), y + 0.5 * math.sin(yaw))
                    self.unblock = self.pose[:2]
                    self.log(f'{exc} (backing off and re-planning around it, {self.replans}/2)')
                    self.set_state('NAV_BACK')
                    return 0.0, 0.0
                if self.state == 'NAV' and str(exc).startswith('Tracking departed') and self.replans < 2 and self.car is not None:
                    self.replans += 1
                    self.log(f'{exc} (re-planning {self.replans}/2)')
                    self.set_state('PLAN')
                    return 0.0, 0.0
                self.finish('ABORTED', reason=str(exc))
                return 0.0, 0.0
            return float(v), float(w)

    def _watch_stuck(self, v):
        """Driving for 6 s without getting anywhere (pinned by something the depth camera did not see): give that motion up."""
        st = self.state
        if abs(v) < 0.05 or self.pose is None or st not in ('LINEAR', 'EXPLORE', 'NBV', 'APPROACH', 'BACKOFF', 'REPO_DRIVE', 'NAV_BACK'):
            self.stuck = None
            return
        if self.stuck is None or self.stuck[2] != st or math.hypot(self.pose[0] - self.stuck[1][0], self.pose[1] - self.stuck[1][1]) > 0.15:
            self.stuck = (self.t, self.pose[:2], st)
            return
        if self.t - self.stuck[0] > (1.5 if st == 'BACKOFF' else 6.0):
            self.stuck = None
            self.log('driving but not moving: stuck, giving this motion up')
            if st == 'LINEAR':
                self.lin_dist = self.c.move_m
            elif st == 'EXPLORE':
                if self.grid is not None:
                    x, y, yaw = self.pose
                    self.grid.mark(x + 0.5 * math.cos(yaw), y + 0.5 * math.sin(yaw))
                self._start_scout()
            elif st == 'APPROACH':
                self._approach_end()
            elif st == 'BACKOFF':
                self.allow_partial = True
                self.set_state('VERIFY')
            elif st == 'NAV_BACK':
                self.set_state('PLAN')
            else:
                self.set_state('REPO_FACE')

    def _step(self):
        c, t, st = self.c, self.t, self.state
        if st == 'WAIT':
            if self.pose is not None and t - self.pose_t < 0.5 and t - self.frame_t < c.stale_seconds and t > 0:
                self.scout_xy, self.last_yaw, self.search_t0 = self.pose[:2], self.pose[2], t
                self.area_c = self.pose[:2]
                if c.explore == 'grid':
                    half = c.area_radius if c.area_radius > 0 else c.grid_half
                    self.gs = GridSearch(self.pose[0], self.pose[1], half, c.grid_cell, c.area_radius, self.pose[:2])
                    self.log(f'grid search: {self.gs.n} x {self.gs.n} cells of {c.grid_cell:.1f} m ({self.gs.counts()["total"]} to visit), lawnmower order')
                self.visited.append(self.pose[:2])
                if c.scout_turn:
                    self.scouted.append(self.pose[:2])
                self.log(f'ready: {"EXECUTING" if c.execute else "PREVIEW only - add --execute to move"}')
                if not c.scout_turn:
                    self.rot = TAU                                       # no look-round: the first SCOUT step goes straight to the first leg
                self.set_state('SCOUT')
            return 0.0, 0.0
        if self.pose is None or t - self.pose_t > 0.5:
            if st == 'NAV' and t - self.pose_t > 2.0:
                raise RuntimeError('Odometry stale for 2 s; stopped')
            return 0.0, 0.0
        if st in self.NEEDS_FRAMES and t - self.frame_t > c.stale_seconds:
            return 0.0, 0.0                                              # only fresh camera data permits motion
        x, y, yaw = self.pose
        if self.last_yaw is None:
            self.last_yaw = yaw
        dyaw, self.last_yaw = wrap(yaw - self.last_yaw), yaw

        if st in self.SEARCH and t - self.hold_t < self.c.hold_s:
            return 0.0, 0.0                                              # colour matched: stand still until CLIP / CFV have looked at that frame
        if st == 'LOOK':
            if t - self.state_t > 4.0:
                self._look_done(False)
            return 0.0, 0.0
        if st == 'SIDE':
            if not self.cfv_busy and t - self.state_t > 12.0:
                if self.side_phase == 'first':
                    self.log('no CFV answer on the first frame in time: going on without it')
                    self._first_done()
                else:
                    self.log('no CFV answer in time: reporting without the side')
                    self._find_emit(*self._fallback_first())
            return 0.0, 0.0
        if st == 'ONESHOT' and not self.cfv_busy and t - self.state_t > 5.0:
            self.log('no CFV answer for 5 s: approaching instead')
            self.set_state('CENTER' if c.execute else 'VERIFY')
            return 0.0, 0.0
        if st in self.WATCHING and not self.cfv_busy and t - max(self.obs_t, self.state_t) > c.lost_s:          # the target has been out of sight too long
            self._lost()
            return 0.0, 0.0

        if st == 'SCOUT':
            return self._scout(dyaw)
        if st == 'LINEAR':
            return self._linear()
        if st == 'EXPLORE':
            return self._explore()
        if st == 'CENTER':
            return self._center()
        if st == 'APPROACH':
            return self._approach()
        if st == 'BACKOFF':
            return self._backoff()
        if st in ('VERIFY', 'CFV', 'ONESHOT'):
            return 0.0, 0.0
        if st == 'PLATE':
            return self._plate_step()
        if st == 'PMOVE':
            return self._plate_move_step()
        if st == 'CHECK':
            if not self.cfv_busy and t - self.state_t > 10.0:
                self.log('rear check: no more answers in time: deciding with what there is')
                self._check_decide()
            return 0.0, 0.0
        if st == 'DEPTH':
            if len(self.dframes) >= c.depth_frames:
                self._estimate()
            elif t - self.state_t > c.depth_timeout:
                self.finish('ABORTED', reason=f'No fresh depth frames (waited {c.depth_timeout:.0f} s): check --depth-topic')
            return 0.0, 0.0
        if st == 'NAV_BACK':
            x0, y0 = self.unblock
            moved = math.hypot(x - x0, y - y0)
            behind = self.grid is not None and any(self.grid.blocked(x - k * math.cos(yaw), y - k * math.sin(yaw)) for k in (0.5, 0.8))
            if moved >= 0.6 or behind or t - self.state_t > 6.0:
                self.set_state('PLAN')
                return 0.0, 0.0
            return -0.15, 0.0
        if st == 'PLAN':
            self._plan()
            return 0.0, 0.0
        if st == 'NAV':
            return self._nav_step()
        if st == 'NBV':
            return self._nbv_step()
        if st.startswith('REPO_'):
            return self._repo_step()
        return 0.0, 0.0

    # ------------------------------------------------------------------------------------------------ search motions
    def _scout(self, dyaw):
        c = self.c
        if not c.execute:
            return 0.0, 0.0
        if dyaw < 0:
            self.rot += -dyaw                                            # clockwise, like cv_detection's scan
        remaining = TAU - self.rot
        if remaining <= 0.03:
            if c.scout_turn:
                self.log(f'scout {self.scout_no}/{c.max_scouts} done: no matching car')
            if self.scout_no >= c.max_scouts:
                self.finish('NOT_FOUND', colour=c.colour, car_type=c.car_type)
                return 0.0, 0.0
            self._next_leg()
            return 0.0, 0.0
        slow = 0.5 if self.t - self.car_seen_t < self.age(0.8, self.frame_dt) else 1.0            # a car box is in view: turn at half speed so colour + type get several frames
        return 0.0, -min(c.scout_speed * slow, max(0.08, 0.8 * remaining))

    def _linear(self):
        c, x, y, yaw = self.c, *self.pose
        if self.lin_last is None:
            self.lin_last = (x, y)
        if self.lin_turn is None:                                        # odometry path length, forward moves only
            self.lin_dist += math.hypot(x - self.lin_last[0], y - self.lin_last[1])
        self.lin_last = (x, y)
        if self.lin_dist >= c.move_m - 0.05 or self.t - self.lin_t0 > 40.0 + 6.0 * c.move_m:
            self.log(f'{self.lin_dist:.1f} m driven -> scout {self.scout_no + 1}/{c.max_scouts}'
                     + (f' (the {len(self.zones)} rejected car(s) get a second look from here)' if self.zones else ''))
            self._start_scout()
            return 0.0, 0.0
        if self.lin_turn is not None:
            err = wrap(self.lin_turn - yaw)
            if abs(err) < 0.08:
                self.lin_turn = None
                return 0.0, 0.0
            return 0.0, clamp(1.5 * err, 0.6) if abs(err) > 0.1 else 0.1 * (1 if err > 0 else -1)
        clear = self.front_clear()
        if (clear is not None and clear < c.stop_dist + 0.6) or self.ahead_blocked(0.6):
            left, right = self.side_clear()
            sign = self.lin_sign if self.t - self.lin_turn_t < 5.0 else (1 if left >= right else -1)       # keep turning the same way
            self.lin_sign, self.lin_turn_t = sign, self.t
            self.lin_turn = wrap(yaw + sign * math.radians(55))
            self.log(f'something ahead ({"%.1f m" % clear if clear is not None else "map"}): turning {"left" if sign > 0 else "right"} 55 deg and going on')
            return 0.0, 0.0
        return min(c.speed, 0.5 * (c.move_m - self.lin_dist) + 0.1), 0.0

    # ------------------------------------------------------------------------------------------------ exploration
    def _start_scout(self):
        """Begin the next 360 deg look-round where the robot is now."""
        self.zones = []                                                  # rejected cars get a second look from the new place
        self.scout_no += 1
        self.scout_xy, self.last_yaw = self.pose[:2], None
        self.visited.append(self.pose[:2])
        self.explore = None
        r = self.c.scout_skip_r
        if self.gs is not None:
            k = self.gs.visit_near(self.pose[0], self.pose[1], self.c.cover_r if self.c.cover_r > 0 else 0.75 * self.gs.cell)
            cnt = self.gs.counts()
            self.log(f'grid search: {k} cell(s) visited here, {cnt["visited"]}/{cnt["total"]} done, {cnt["blocked"]} blocked')
            r = 0.0                                                      # every new cell gets its look-round
        if (self.c.scout_turn and r > 0 and self.scout_no > 1 and any(math.hypot(self.pose[0] - sx, self.pose[1] - sy) < r for sx, sy in self.scouted)
                and (self.grid is None or self.grid.unknown_near(self.pose[0], self.pose[1], 5.0) * self.grid.res ** 2 < 4.0)):      # ... and nothing new to see from here
            self.skipped_scouts += 1
            self.log(f'already looked round within {r:.1f} m of here and almost everything round it is seen: no second look-round, next leg')
            self.rot, self.search_state = 0.0, 'EXPLORE'
            return self._next_leg()
        if self.c.scout_turn:
            self.scouted.append(self.pose[:2])
        if not self.c.scout_turn:                                        # continuous frontier exploration: no 360 deg turn, the next leg starts at once
            self.rot, self.search_state = 0.0, 'EXPLORE'
            return self._next_leg()
        self.rot, self.search_state = 0.0, 'SCOUT'
        self.set_state('SCOUT')

    def _begin_linear(self):
        self.lin_dist, self.lin_last, self.lin_turn, self.lin_t0 = 0.0, self.pose[:2], None, self.t
        self.search_state = 'LINEAR'
        self.set_state('LINEAR')

    def _near_visited(self, x, y, r):
        return any(math.hypot(x - vx, y - vy) < r for vx, vy in self.visited)

    def _explore_candidates(self, mode):
        """Goals to try, best first: [(x, y, why)]."""
        c, g = self.c, self.grid
        x, y, yaw = self.pose
        out = []
        lead = self.lead if (self.lead is not None and self.scout_no - self.lead[1] <= 2) else None
        if lead is None:
            self.lead = None
        else:                                                            # a car that matched was seen that way: go towards it first
            for d in (c.explore_step, 0.7 * c.explore_step, 1.4 * c.explore_step):
                for da in (0.0, 0.26, -0.26):
                    gx, gy = x + d * math.cos(lead[0] + da), y + d * math.sin(lead[0] + da)
                    if g.is_seen(gx, gy) and not g.blocked(gx, gy) and not self._near_visited(gx, gy, 1.0):
                        out.append((-2.0 - 0.1 * len(out), gx, gy, f'towards the lead ({math.degrees(lead[0]):.0f} deg), {d:.1f} m'))
        if mode == 'lead':
            pass                                                         # only the goals towards a lead (above)
        elif mode == 'frontier':
            for fx, fy, size in g.frontiers(x, y):
                d = math.hypot(fx - x, fy - y)
                if d < c.explore_min or self._near_visited(fx, fy, 1.5):
                    continue
                gain = g.unknown_near(fx, fy, 3.0) * g.res * g.res               # m2 of still-unseen floor round the frontier
                if c.min_gain > 0 and gain < c.min_gain:                       # a pocket the camera could not see into (behind a pillar ...): not worth a drive
                    continue
                score = (abs(d - c.explore_step) / c.explore_step - 0.25 * math.log1p(size / 10.0) - 0.15 * math.log1p(gain / 5.0)
                         + self.rng.uniform(0.0, 0.15))
                if lead is not None:
                    score -= 0.6 * math.cos(wrap(math.atan2(fy - y, fx - x) - lead[0]))
                out.append((score, fx, fy, f'frontier {size} cells, {d:.1f} m'))
        else:
            for _ in range(60):
                d = self.rng.uniform(0.6, 1.0) * c.explore_step
                a = self.rng.uniform(-math.pi, math.pi)
                gx, gy = x + d * math.cos(a), y + d * math.sin(a)
                if d < c.explore_min or not g.is_seen(gx, gy) or g.blocked(gx, gy) or self._near_visited(gx, gy, 1.5):
                    continue
                out.append((self.rng.random(), gx, gy, f'random, {d:.1f} m'))
        if c.area_radius > 0 and self.area_c is not None:               # local search: only goals inside the circle round the start
            out = [o for o in out if math.hypot(o[1] - self.area_c[0], o[2] - self.area_c[1]) <= c.area_radius]
        out.sort(key=lambda o: o[0])
        return [(gx, gy, why) for _, gx, gy, why in out[:10]]

    def covered_m2(self):
        """Area (m2) the camera has looked at so far."""
        return float((self.grid.seen > 0).sum()) * self.grid.res ** 2 if self.grid is not None else 0.0

    def viz_snapshot(self):
        """Everything RViz shows, as plain data (thread-safe): the explored map, the frontiers, the goal and path, where the robot has been and looked
        round, and the car.  None until there is a map."""
        with self.lock:
            if self.grid is None or self.pose is None:
                return None
            x, y, yaw = self.pose
            occ = self.grid.occupancy()
            if occ is None:
                return None
            n = self.explore or (self.nbv if self.state == 'NBV' else None) or (self.nav if self.state == 'NAV' else None)
            path = [tuple(p) for p in (n.path[n.i:] if n is not None and getattr(n, 'path', None) else [])]
            goal = tuple(n.goal) if n is not None and getattr(n, 'goal', None) else None
            fr = [] if self.finished else [(fx, fy, k) for fx, fy, k in self.grid.frontiers(x, y, window=40.0)]
            res = self.result or {}
            return dict(occ=occ, frontiers=fr, goal=goal, path=path, pose=(x, y, yaw), visited=[tuple(v) for v in self.visited], scouted=[tuple(v) for v in self.scouted],
                        scout_r=self.c.scout_skip_r, state=self.state, car_xy=self.target_xy if self.state != 'DONE' or res.get('car_xy') is None else res['car_xy'],
                        facing_deg=res.get('facing_deg'), found=bool(res.get('outcome') == 'FOUND'), covered_m2=self.covered_m2(), car_box=self.car_box_snapshot())

    def car_box_snapshot(self):
        """The car block fixed by CFV (which end is the rear) + depth (where the block is), as plain data for RViz; None until that fix exists.  It stays after the
        run ends, so the box is still on the screen at the rear."""
        car = self.car
        if car is None:
            return None
        goal, bumper = rear_goal(car, self.c.rear_clearance)
        o = self.orient['label'] if self.orient else ''
        return dict(x=car.x, y=car.y, yaw=car.rear_yaw, length=car.length, width=CAR_WIDTH, bumper=bumper, goal=goal, inflation=INFLATION,
                    rear_side=self.rear_side, label=o, check=self.rear_check, flips=self.flips, kept=bool(self.c.keep_box))

    def _go_to(self, cands, prefix):
        """Plan A* to the first reachable goal of [(x, y, why)] (a wide berth round obstacles first, then the plain map) and start driving there."""
        px, py = self.pose[:2]
        wide = lambda x, y: self.grid.blocked(x, y) or (self.grid.blocked_wide(x, y) and math.hypot(x - px, y - py) > 1.0)      # noqa: E731
        for strict, gx, gy, why in [(True, *cd) for cd in cands] + [(False, *cd) for cd in cands]:
            try:
                path = plan_astar(self.pose[:2], (gx, gy), None, wide if strict else self.grid.blocked)
            except RuntimeError:
                continue
            n = SimpleNamespace(path=path, i=0, st='TURN', block_t=None, t0=self.t, start=self.pose[:2], goal=(gx, gy), why=why, abort=False, soft=True,
                                limit=25.0 + 6.0 * math.hypot(gx - px, gy - py))
            self.explore = n
            self.visited.append((gx, gy))
            self.search_state = 'EXPLORE'
            self.log(f'{prefix}{why}, goal ({gx:.1f}, {gy:.1f}), {len(path)} waypoints')
            self.last_yaw, self.lin_last = None, None
            self.set_state('EXPLORE')
            return True
        return False

    def _grid_next(self):
        """Grid search: a lead (a colour match that was too small / far) first, else the next cell centre of the lawnmower order that is not visited, not
        blocked and reachable.  A cell that cannot be reached (A* fails, an obstacle on its centre, two drives given up) is marked blocked."""
        gs, c = self.gs, self.c
        if self._go_to(self._explore_candidates('lead'), 'explore: no car yet -> '):
            return
        px, py = self.pose[:2]
        total = gs.counts()['total']
        for i, j in gs.pending():
            gx, gy = gs.centre(i, j)
            gs.tries[(i, j)] = gs.tries.get((i, j), 0) + 1
            if gs.tries[(i, j)] > 2 or (self.grid is not None and self.grid.blocked(gx, gy)):
                gs.state[j, i] = GridSearch.BLOCKED
                self.log(f'grid search: cell ({i}, {j}) blocked / not reachable: skipped')
                continue
            if math.hypot(gx - px, gy - py) < 0.8:
                gs.state[j, i] = GridSearch.VISITED
                continue
            done = total - gs.counts()['pending']
            if self._go_to([(gx, gy, f'grid cell ({i}, {j}), {done + 1}/{total}')], 'explore: no car yet -> '):
                gs.target = (i, j)
                gs.state[j, i] = GridSearch.TARGET
                return
            gs.state[j, i] = GridSearch.BLOCKED
            self.log(f'grid search: no path to cell ({i}, {j}): skipped')
        cnt = gs.counts()
        self.log(f'grid search: all {cnt["total"]} cells done ({cnt["visited"]} visited, {cnt["blocked"]} blocked): not found')
        self.finish('NOT_FOUND', colour=c.colour, car_type=c.car_type, cells=cnt['total'], visited=cnt['visited'], blocked=cnt['blocked'],
                    covered_m2=round(self.covered_m2(), 1))

    def search_snapshot(self):
        """The grid search as plain data (thread-safe), for the CSV files and the ROS topics; None unless the grid search is running."""
        with self.lock:
            gs = self.gs
            if gs is None or self.pose is None:
                return None
            res = self.result or {}
            return dict(t=self.t, pose=self.pose, cell=gs.cell, n=gs.n, x0=gs.x0, y0=gs.y0, state=gs.state.copy(), route=gs.route(), counts=gs.counts(),
                        target=gs.centre(*gs.target) if gs.target else None, trace=list(self.trace), mission_state=self.state, found=res.get('outcome') == 'FOUND',
                        car_xy=res.get('car_xy') or None, facing_deg=res.get('facing_deg'))

    def _next_leg(self):
        """A 360 deg scout found nothing: choose where to look next (frontier, else random, else straight on) or give up."""
        c = self.c
        used = self.scout_no - self.skipped_scouts                       # a skipped look-round is not a look-round
        if used >= c.max_scouts or self.scout_no >= 3 * c.max_scouts or (self.search_t0 is not None and self.t - self.search_t0 > c.max_explore_s):
            if used < c.max_scouts and self.scout_no < 3 * c.max_scouts:
                self.log(f'search time budget ({c.max_explore_s:.0f} s) used up')
            self.finish('NOT_FOUND', colour=c.colour, car_type=c.car_type)
            return
        if c.explore == 'linear' or self.grid is None:
            return self._begin_linear()
        if c.explore == 'grid' and self.gs is not None:
            return self._grid_next()
        for mode in (['frontier', 'random'] if c.explore == 'frontier' else ['random']):
            if self._go_to(self._explore_candidates(mode), f'explore: no car yet -> '):
                return
            self.log(f'explore: no {mode} goal that A* can reach')
            if mode == 'frontier' and not c.revisit and self.scout_no > 1:
                self.log('explore: every reachable frontier has been covered: not going over the same places again')
                self.finish('NOT_FOUND', colour=c.colour, car_type=c.car_type, covered_m2=round(self.covered_m2(), 1), scouts_skipped=self.skipped_scouts)
                return
        if c.area_radius > 0 and self.scout_no > 2:                      # nothing left to look at inside the area
            self.log(f'explore: the {c.area_radius:.0f} m search area is explored')
            self.finish('NOT_FOUND', colour=c.colour, car_type=c.car_type, area_radius=c.area_radius)
            return
        self._begin_linear()

    def _explore(self):
        n = self.explore
        if n is None:
            self._start_scout()
            return 0.0, 0.0
        if n.abort:
            self.log('explore: something in the way, looking round from here instead')
            self._start_scout()
            return 0.0, 0.0
        if self.t - n.t0 > n.limit:
            self.log('explore: this drive takes too long, looking round from here')
            self._start_scout()
            return 0.0, 0.0
        r = self._follow(n, 0.3)
        if r is None:
            self.log('explore: goal reached, looking round')
            self._start_scout()
            return 0.0, 0.0
        return r

    def _fresh_obs(self, age=0.6):
        return self.obs if (self.obs is not None and self.t - self.obs_t < self.age(age, self.frame_dt)) else None

    def _center(self):
        yaw = self.pose[2]
        o = self._fresh_obs()
        if o is None:                                                    # not in view: turn towards where it was
            self.center_ok = 0
            return 0.0, clamp(1.5 * wrap(self.target_wb - yaw), 0.4)
        b = wrap(self.target_wb - yaw) if self.target_wb is not None else math.radians(o.bearing)   # world bearing minus the CURRENT yaw: a camera frame can be 0.7 s old
        if abs(b) < math.radians(2.5):
            self.center_ok += 1
            if self.center_ok >= 3:
                self.center_ok = 0
                self._after_center(o)
            return 0.0, 0.0
        self.center_ok = 0
        return 0.0, clamp(1.6 * b, 0.5) if abs(b) > 0.06 else 0.06 * (1 if b > 0 else -1)

    def _after_center(self, o):
        c = self.c
        r = o.range
        h = self.frame_wh[1] if self.frame_wh else 480
        if r is None:
            if (o.box[3] - o.box[1]) < 0.30 * h and self.appr_n < 4:
                self.log('no range from the depth camera and the car looks small: approaching blind')
                self.appr = None
                return self.set_state('APPROACH')
            self.log('no range from the depth camera: verifying from here')
            return self.set_state('VERIFY')
        if r > c.look_dist + 0.5 and self.appr_n < 4:
            self.log(f'car at {r:.1f} m: approaching to {c.look_dist:.1f} m')
            self.appr = None
            return self.set_state('APPROACH')
        if c.require_full and not o.full and r < c.look_dist - 0.7:
            self.back_start = self.pose[:2]
            self.log(f'car at {r:.1f} m does not fit the picture: backing off up to {c.back_max:.1f} m')
            return self.set_state('BACKOFF')
        self.set_state('VERIFY')

    def _approach_begin(self):
        """Plan (A* over the depth-camera obstacle map) to a point look_dist from the car; drive it; then CENTER decides again."""
        c = self.c
        x, y, yaw = self.pose
        self.appr_n += 1
        n = SimpleNamespace(path=None, i=0, st='TURN', block_t=None, t0=self.t, start=(x, y), abort=False, soft=True)
        if self.target_xy is not None and self.grid is not None and self.appr_n <= 4:
            tx, ty = self.target_xy
            d = math.hypot(tx - x, ty - y)
            gd = max(0.0, d - (c.look_dist + CAR_WIDTH / 2.0 + 0.3))
            goal = (x + (tx - x) / d * gd, y + (ty - y) / d * gd)
            try:
                n.path = plan_astar((x, y), goal, None, self.grid.blocked)
                self.log('approach path: ' + ' -> '.join(f'({px:.1f}, {py:.1f})' for px, py in n.path))
            except RuntimeError as exc:
                self.log(f'no A* path to the car ({exc}): straight approach')
        self.appr = n

    def _approach(self):
        c = self.c
        o = self._fresh_obs()
        if self.appr is None:
            self._approach_begin()
        n = self.appr
        if n.abort:
            self.log('approach: blocked on the way')
            return self._approach_end()
        if o is not None and o.range is not None and o.range <= c.look_dist:
            self.set_state('VERIFY')
            return 0.0, 0.0
        if self.t - n.t0 > 25.0 + 5.0 * (math.hypot(self.target_xy[0] - n.start[0], self.target_xy[1] - n.start[1]) if self.target_xy else 8.0):
            self.log('approach is taking too long')
            return self._approach_end()
        if n.path is not None:
            r = self._follow(n, 0.3)
            if r is None:
                self.set_state('CENTER')                                 # arrived: face the car and judge again
                return 0.0, 0.0
            return r
        if o is None:                                                    # straight servo on the bearing (no map / no range)
            return 0.0, 0.0
        b = wrap(self.target_wb - self.pose[2]) if self.target_wb is not None else math.radians(o.bearing)
        h = self.frame_wh[1] if self.frame_wh else 480
        if o.range is None and (o.box[3] - o.box[1]) > 0.30 * h:
            self.log('close enough by the size of the box')
            return self._approach_end()
        v = 0.3 if o.range is None else clamp(0.4 * (o.range - c.look_dist) + 0.1, c.speed)
        if abs(b) > math.radians(20) or self.ahead_blocked(1.0):
            v = 0.0
        return self._safe_straight(v, n), clamp(1.6 * b, 0.5)

    def _approach_end(self):
        o = self._fresh_obs(1.5)
        if o is not None and (o.range is None or o.range < self.c.look_dist + 3.0):
            self.log('verifying from here')
            self.set_state('VERIFY')
        else:
            self._reject('could not get close enough to the car')
        return 0.0, 0.0

    def _safe_straight(self, v, n):
        """Straight approach: stop for anything ahead; give up after 4 s."""
        clear = self.front_clear()
        if v > 0 and clear is not None and clear < self.c.stop_dist + 0.25:
            if n.block_t is None:
                n.block_t = self.t
            elif self.t - n.block_t > 4.0:
                n.block_t = None
                self.log('blocked on the way')
                self._approach_end()
            return 0.0
        n.block_t = None
        return v

    def _follow(self, n, tol):
        """Waypoint follower (TURN in place, then DRIVE) for `n.path`; None when the last waypoint is reached."""
        c = self.c
        x, y, yaw = self.pose
        if n.i >= len(n.path):
            return None
        tx, ty = n.path[n.i]
        dist = math.hypot(tx - x, ty - y)
        if dist < tol:
            n.i, n.st = n.i + 1, 'TURN'
            return 0.0, 0.0
        err = wrap(math.atan2(ty - y, tx - x) - yaw)
        if n.st == 'TURN':
            if abs(err) < 0.12:
                n.st = 'DRIVE'
                return 0.0, 0.0
            return 0.0, clamp(1.8 * err, MAX_ANGULAR)
        sc, bias = self._avoid() if getattr(n, 'soft', False) else (1.0, 0.0)
        if abs(err) > (0.9 if self.avoid_on else 0.45):
            n.st = 'TURN'
            return 0.0, 0.0
        lin = min(c.speed, 0.8 * dist) * max(0.2, math.cos(err)) * sc
        return self._safe(lin, n), clamp(1.5 * err + bias, MAX_ANGULAR)

    def ahead_blocked(self, dist):
        """Is the obstacle map (inflated by the robot radius) blocked straight ahead within `dist` m?"""
        if self.grid is None or self.pose is None:
            return False
        x, y, yaw = self.pose
        return any(self.grid.blocked(x + k * math.cos(yaw), y + k * math.sin(yaw)) for k in (0.5, 0.8, 1.1, 1.4) if k <= dist + 0.45)

    def _backoff(self):
        c = self.c
        o = self._fresh_obs()
        moved = math.hypot(self.pose[0] - self.back_start[0], self.pose[1] - self.back_start[1])
        x, y, yaw = self.pose
        behind = self.grid is not None and any(self.grid.blocked(x - k * math.cos(yaw), y - k * math.sin(yaw)) for k in (0.5, 0.8))
        if behind:
            self.log('something behind the robot: not backing further')
        if behind or o is not None and (o.full or (o.range is not None and o.range >= c.look_dist)) or moved >= c.back_max:
            self.allow_partial = not (o is not None and o.full)
            self.set_state('VERIFY')
            return 0.0, 0.0
        return -0.15, 0.0

    # ------------------------------------------------------------------------------------------------ next best view
    def _hfov(self):
        i = self.info
        if i is not None and i.k[0] > 0 and i.width > 0:
            return 2.0 * math.atan(i.width / (2.0 * i.k[0]))
        return math.radians(self.c.hfov_deg or 87.0)

    def _axis_hints(self, info, phi):
        """World angles the car's long axis may have (mod pi), from the CFV view label and the line of sight phi.  [] = unknown."""
        if info is None or info.get('view') not in VIEWS:
            return []
        alpha = (0.0, math.pi / 4, math.pi / 2, math.pi / 4, 0.0, math.pi / 4, math.pi / 2, math.pi / 4)[VIEWS.index(info['view'])]
        return [phi] if alpha < 0.01 else [wrap(phi + alpha), wrap(phi - alpha)]

    def _nbv_candidates(self, info, n_angles=16, top=6):
        """Viewpoints on rings around the car, best first: [(score, (x, y), angle_from_car, radius, A* path)].
        A good view shows the WHOLE car (radius from the field of view), from the SIDE (broadside to the long axis: the only view in which CFV and the
        depth side face are reliable), from an angle not yet used, and is free, near and reachable."""
        c, g = self.c, self.grid
        cx, cy = self.target_xy
        x, y, _ = self.pose
        phi = math.atan2(cy - y, cx - x)
        th0 = wrap(phi + math.pi)                                        # where we are now, seen from the car
        axes = [self.find_axis] if self.find_axis is not None else self._axis_hints(info, phi)    # the depth side face gives the axis directly
        tan_half = math.tan(self._hfov() / 2.0)
        tried = [th0] + list(self.nbv_tried)
        cand = []
        for k in range(n_angles):
            th = wrap(-math.pi + (k + 0.5) * TAU / n_angles)
            if axes:
                gain = max(abs(math.sin(th - a)) for a in axes)
                a_best = max(axes, key=lambda a: abs(math.sin(th - a)))
                extent = CAR_LENGTH * abs(math.sin(th - a_best)) + CAR_WIDTH * abs(math.cos(th - a_best))
            else:
                gain, extent = 0.5, CAR_LENGTH
            fit = 1.25 * (extent / 2.0) / tan_half                       # the whole car inside the picture
            div = min(abs(wrap(th - t)) for t in tried) / math.pi
            for r in (max(c.look_dist, fit), max(c.look_dist, fit) + 1.5):
                px, py = cx + r * math.cos(th), cy + r * math.sin(th)
                if g is not None and g.blocked(px, py):
                    continue
                dist = math.hypot(px - x, py - y)
                score = gain + 0.6 * min(1.0, 2.0 * div) - 0.05 * dist - (0.3 if (g is not None and not g.is_seen(px, py)) else 0.0) - (0.1 if r > max(c.look_dist, fit) else 0.0)
                cand.append((score, (px, py), th, r))
        cand.sort(key=lambda q: -q[0])
        out = []
        for score, pt, th, r in cand[:top]:
            if g is None:
                out.append((score, pt, th, r, [pt]))
                continue
            try:
                out.append((score, pt, th, r, plan_astar(self.pose[:2], pt, None, g.blocked)))
            except RuntimeError:
                continue
        out.sort(key=lambda q: -q[0])
        return out

    # ------------------------------------------------------------------------------------------------ locate only: the best view of the car
    def _view_quality(self, t):
        """How good is this picture of the car?  The box shape tells the side-on-ness (a broadside car is about 3 times wider than high, a head-on one
        hardly wider than high), and a car cut by the picture edge counts half.  Returns (quality 0..1, aspect gain 0..1)."""
        w, h = max(1.0, t.box[2] - t.box[0]), max(1.0, t.box[3] - t.box[1])
        asp = float(np.clip((w / h - 1.2) / 1.6, 0.0, 1.0))
        return (asp if t.full else 0.5 * asp), asp

    def _find_pose(self, t):
        """Car centre + long axis (world) from the depth of the newest frame: the visible side face.  None when the depth cannot give it."""
        if self.depth is None or self.info is None or self.t - self.depth_t > self.age(0.5, self.depth_dt):
            return None
        dh, dw = self.depth.shape
        intr = intrinsics_for(self.info, self.c.hfov_deg, dw, dh)
        if intr is None:
            return None
        try:
            fw = self.frame_wh[0]
            est = estimate_car_from_depth(self.depth, scale_box(t.box, self.frame_wh, (dw, dh)), intr, 'left', (t.box[0] <= self.c.margin, t.box[2] >= fw - self.c.margin))
        except RuntimeError:
            return None
        pose = self.pose_at(self.depth_t)
        cr = est['car']
        cw = robot_to_world((cr.x, cr.y), pose)
        x1, y1, x2, y2 = (int(v) for v in scale_box(t.box, self.frame_wh, (dw, dh)))
        zc = self.depth[max(0, y1):y2 + 1, max(0, x1):x2 + 1]
        zc = zc[np.isfinite(zc) & (zc > 0.15)]
        height = (t.box[3] - t.box[1]) * float(np.median(zc)) / self.info.k[4] if zc.size and self.info.k[4] > 0 else None   # box height in px -> m at the car's depth
        return cw[0], cw[1], wrap(cr.rear_yaw + pose[2]), cr.length, height

    def _find_record(self, t):
        q, asp = self._view_quality(t)
        est = self._find_pose(t) if t.full else None            # a car cut by the picture edge gives a skewed depth estimate: keep the plain one
        xy = (est[0], est[1]) if est else self.xy_of(t)
        if xy is not None and self.target_xy is not None and math.hypot(xy[0] - self.target_xy[0], xy[1] - self.target_xy[1]) > 3.0:
            return q, asp                                      # not the car being looked at
        if est:
            self.find_axis = est[2]
        if xy is not None:
            self.target_xy = xy
        if self.find_best is None or q > self.find_best['q'] + 1e-6:
            self.find_best = dict(q=q, asp=asp, full=bool(t.full), cid=getattr(t, 'cid', None),
                                  length=est[3] if est else None, height=est[4] if est else None, wh=self.frame_wh,
                                  snap=(self.depth.copy(), self.pose_at(self.depth_t)) if self.depth is not None and self.t - self.depth_t <= self.age(0.5, self.depth_dt) else None, range=t.range, bearing=t.bearing, xy=xy, box=tuple(t.box), robot=self.pose[:2],
                                  axis=est[2] if est else None, bgr=None if self.last_bgr is None else self.last_bgr.copy(), colour=t.colour if hasattr(t, 'colour') else None)
        return q, asp

    def _find_start(self, t):
        q, asp = self._find_record(t)
        b = self.find_best
        if b is not None:
            b['is_first'] = True
        self.log(f'first sighting: view quality {q:.2f} (box {asp * 1.6 + 1.2:.1f}x wider than high, {"whole car" if t.full else "car cut by the picture edge"})')
        if self.c.side and self.c.side_first and b is not None and b.get('bgr') is not None:
            self.side_phase, self.side_n, self.side_info = 'first', 0, None        # CFV on THIS frame, at once: the robot is standing still on the lock
            self.side_src, self.side_job = (b['snap'], b['box'], b['wh']), (b['bgr'], b['box'])
            self.set_state('SIDE')
            return
        return self._first_done()

    def _first_done(self):
        """The first-frame orientation (if any) is in; now decide: good enough, or a better viewpoint (NBV)."""
        self.side_phase = 'final'
        b = self.find_best
        q = b['q'] if b else 0.0
        if not self.c.best_view or (q >= self.c.view_gain) or self.target_xy is None or not self.c.execute:
            return self._find_finish('this view is good enough' if q >= self.c.view_gain else 'best view off')
        self.repos += 1
        if not self._begin_nbv('the first view is not the best one'):
            return self._find_finish('no reachable viewpoint around the car')

    def _look_frame(self, t, bgr, tracks):
        """At a new viewpoint: the car must match again; its picture is scored."""
        x, y, yaw = self.pose
        wb = math.atan2(self.target_xy[1] - y, self.target_xy[0] - x)
        cand = [k for k in tracks if k.fresh and k.colour_ok and k.type_ok and k.bearing is not None
                and abs(wrap(yaw + math.radians(k.bearing) - wb)) < math.radians(25)]
        if not cand:
            return None
        near = []
        for k in cand:
            xy = self.xy_of(k)
            if xy is None or math.hypot(xy[0] - self.target_xy[0], xy[1] - self.target_xy[1]) < 3.0:
                near.append(k)
        if not near:
            return None
        k = max(near, key=lambda q_: (q_.box[2] - q_.box[0]) * (q_.box[3] - q_.box[1]))
        q, asp = self._find_record(k)
        self.look_n += 1
        self.log(f'view {self.repos}/{self.c.max_views}: quality {q:.2f} ({"whole car" if k.full else "cut by the edge"}, box {asp * 1.6 + 1.2:.1f}x wider than high), '
                 f'{"%.1f m" % k.range if k.range is not None else "-- m"}')
        if self.look_n >= self.c.look_frames:
            self._look_done(True)
        return None

    def _look_done(self, seen):
        b = self.find_best
        if not seen:
            self.log('the car is not visible from this viewpoint')
        if b is not None and b['q'] >= self.c.view_gain:
            return self._find_finish('good view')
        if self.repos < self.c.max_views and self.target_xy is not None:
            self.repos += 1
            if self._begin_nbv('this view is not the best one' if seen else 'no view of the car from there'):
                return
        return self._find_finish('best of the views tried')

    def _find_finish(self, why):
        """The best view is chosen.  Now CFV on that picture says which way the car faces / where its rear is (SIDE), then the result is reported."""
        self.find_why = why
        b = self.find_best
        self.log(f'best view: {why}')
        self.side_phase = 'final'
        if self.c.side and not self.cfv_dead and b is not None and b.get('bgr') is not None:
            f = self.first
            if f is not None and b.get('is_first') and f['side'] is not None:
                return self._find_emit(f['side'], f['pose'], 'first frame')          # the first picture IS the best one: its CFV answer stands
            self.side_n, self.side_src = (1 if f is not None and b.get('is_first') else 0), None     # same frame, no side: a repeat would say the same
            if f is not None and self.side_info is None:
                self.side_info = f['info']
            self.set_state('SIDE')
            return
        return self._find_emit()

    def _side_frame(self, t, bgr, tracks):
        """First try: the stored best frame.  When CFV cannot name the side there (end-on, low score), the next fresh frames of the same car from where
        the robot now stands get their own try (up to --side-tries)."""
        b = self.find_best
        if self.cfv_busy or b is None or self.side_phase == 'first':
            return None
        if self.side_n == 0:
            self.side_src = (b['snap'], b['box'], b['wh'])
            return (b['bgr'], b['box'])
        if self.depth is None or self.t - self.depth_t > self.age(0.5, self.depth_dt) or self.target_xy is None:
            return None
        for k in tracks:
            if k.fresh and k.colour_ok and k.type_ok and k.full and k.range is not None:
                xy = self.xy_of(k)
                if xy is not None and math.hypot(xy[0] - self.target_xy[0], xy[1] - self.target_xy[1]) < 3.0:
                    self.side_src = ((self.depth.copy(), self.pose_at(self.depth_t)), tuple(k.box), self.frame_wh)
                    return (bgr, tuple(k.box))
        return None

    def _fallback_first(self):
        """When the best view gave no side: the first-frame orientation (the car does not move, so it is valid in the odom frame)."""
        f = self.first
        if f is not None and f['side'] is not None:
            self.log('the best view gave no side: using the first-frame orientation')
            return f['side'], f['pose'], 'first frame'
        return (None, None, None)

    def _side_result(self, lines, side, info):
        self.side_n += 1
        self.state_t = self.t                                              # the time limit counts from the last try
        if info is not None:
            self.side_info = info
        self.lines = lines
        first = self.side_phase == 'first'
        self.log(('FIRST FRAME: ' if first else 'SIDE: ') + ' | '.join(lines))
        if first:
            self.cfv_dead = self.cfv_dead or bool(lines and lines[0] == 'CFV unavailable')
            pose = self._side_pose(side) if side else None
            self.first = dict(side=side, info=info, pose=pose)
            b = self.find_best
            if pose is not None and b is not None and b['full']:
                self.find_axis, self.target_xy = pose[2], (pose[0], pose[1])         # the real axis for the viewpoint ring (full car only)
            if side:
                self.log(f'first-frame orientation: seen from the {info["view"] if info else "?"}, the rear is on the image {side.upper()}'
                         + (f', the car faces {math.degrees(wrap(pose[2] + math.pi)):.0f} deg (odom)' if pose is not None else ' (the depth could not place it)'))
            else:
                self.log('first-frame orientation: CFV cannot tell the side in this frame (the best view will be read again)')
            return self._first_done()
        if lines and lines[0] == 'CFV unavailable':
            return self._find_emit(*self._fallback_first())
        if side is None and self.side_n < self.c.side_tries:
            self.log(f'the side is not clear in this frame: CFV try {self.side_n + 1}/{self.c.side_tries} on the next frame')
            return
        if side is None:
            return self._find_emit(*self._fallback_first())
        pose = self._side_pose(side)
        f = self.first
        if f is not None and f['side'] is not None and pose is not None and f['pose'] is not None \
                and abs(wrap(pose[2] - f['pose'][2])) > math.pi / 2:
            fc = f['info']['side_conf'] if f.get('info') else 0.0
            bc = info['side_conf'] if info else 0.0
            self.log(f'first-frame and best-view CFV disagree on which end is the rear (first frame: rear on image {f["side"].upper()}, {fc * 100:.0f}% | best view: rear on image {side.upper()}, {bc * 100:.0f}%): '
                     'the best view is used' + ('' if bc >= fc else ' (it is the LESS sure one: treat the facing with care, --go-rear checks it from 3 m)'))
        return self._find_emit(side, pose, 'best view')

    def _side_pose(self, side):
        """Car centre / facing from the depth of the CFV frame once the rear's image side is known: (x, y, rear_yaw world, length) or None."""
        snap, box, wh = self.side_src
        if snap is None or self.info is None:
            return None
        depth, pose = snap
        dh, dw = depth.shape
        intr = intrinsics_for(self.info, self.c.hfov_deg, dw, dh)
        if intr is None:
            return None
        try:
            est = estimate_car_from_depth(depth, scale_box(box, wh, (dw, dh)), intr, side, (box[0] <= self.c.margin, box[2] >= wh[0] - self.c.margin))
        except RuntimeError as exc:
            self.log(f'the depth of that frame cannot place the rear: {exc}')
            return None
        cr = est['car']
        cw = robot_to_world((cr.x, cr.y), pose)
        return cw[0], cw[1], wrap(cr.rear_yaw + pose[2]), cr.length

    def _find_emit(self, side=None, pose=None, source=None):
        b = self.find_best
        info = self.side_info
        self.best_bgr = b['bgr'] if b else None
        yolo = COCO_NAMES.get(b['cid']) if b and b.get('cid') is not None else None
        sc = size_class(b['length'], b['height'], yolo or 'car') if b and (b['full'] or yolo in ('bus', 'truck', 'motorcycle')) else None
        if sc:
            self.log(f'vehicle: YOLO class {yolo or "car"}; size {"%.1f x %.1f m" % (b["length"], b["height"]) if b["length"] and b["height"] else "-"}'
                     f' -> {sc} (a size-based guess: YOLO11n has no sedan / SUV classes)')
        view = info['view'] if info else None
        if pose is not None:
            front = wrap(pose[2] + math.pi)
            rear_xy = (pose[0] + 0.5 * pose[3] * math.cos(pose[2]), pose[1] + 0.5 * pose[3] * math.sin(pose[2]))
            self.log(f'side: seen from the {view or "?"}; the rear is on the image {side.upper()}; the car faces {math.degrees(front):.0f} deg (odom), rear bumper at '
                     f'({rear_xy[0]:.1f}, {rear_xy[1]:.1f})')
        elif side:
            self.log(f'side: seen from the {view or "?"}; the rear is on the image {side.upper()} (the depth could not place it)')
        else:
            self.log(f'side: {"seen from the " + view + ", " if view else ""}CFV could not tell the rear side')
        if self.best_bgr is not None and b:
            x1, y1, x2, y2 = (int(v) for v in b['box'])
            cv2.rectangle(self.best_bgr, (x1, y1), (x2, y2), (60, 200, 60), 3)
            label = orient_label(info) if info else None
            if label:
                cv2.putText(self.best_bgr, label, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
                cv2.putText(self.best_bgr, label, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        return self.finish('FOUND', colour=self.c.colour, car_type=self.c.car_type or 'any', yolo_class=yolo, body_style_guess=sc,
                           car_view=view, rear_side_image=side, rear_conf=round(info['side_conf'], 2) if info and side else None, orientation_from=source if side else None,
                           first_frame_side=self.first['side'] if self.first else None,
                           first_frame_conf=round(self.first['info']['side_conf'], 2) if self.first and self.first.get('info') and self.first['side'] else None,
                           facing_deg=round(math.degrees(wrap(pose[2] + math.pi)), 1) if pose is not None else None,
                           rear_xy=(round(rear_xy[0], 2), round(rear_xy[1], 2)) if pose is not None else None,
                           length_m=round(b['length'], 1) if b and b['length'] else None, height_m=round(b['height'], 2) if b and b['height'] else None,
                           range_m=round(b['range'], 2) if b and b['range'] is not None else None, bearing_deg=round(b['bearing'], 1) if b else None,
                           car_xy=(round(b['xy'][0], 2), round(b['xy'][1], 2)) if b and b['xy'] else None,
                           car_axis_deg=round(math.degrees(b['axis']) % 180.0, 1) if b and b['axis'] is not None else None,
                           view_quality=round(b['q'], 2) if b else None, whole_car=bool(b and b['full']), views=self.repos,
                           robot_xy=(round(self.pose[0], 2), round(self.pose[1], 2)), **self._plate_summary())

    def _begin_nbv(self, why):
        """Choose and start the next best view.  False = no viewpoint is reachable (the caller falls back to a plain side-step)."""
        if self.target_xy is None or self.pose is None:
            return False
        cands = self._nbv_candidates(self.view_info)
        if not cands:
            self.log(f'{why}: no reachable viewpoint around the car')
            return False
        score, pt, th, r, path = cands[0]
        self.nbv_tried.append(th)
        d = math.hypot(pt[0] - self.pose[0], pt[1] - self.pose[1])
        self.nbv = SimpleNamespace(path=path, i=0, st='TURN', block_t=None, t0=self.t, start=self.pose[:2], goal=pt, abort=False, soft=True,
                                   limit=25.0 + 6.0 * d)
        hint = f", CFV says '{self.view_info['view']}'" if self.view_info else ''
        self.log(f'{why}: next best view {self.repos}/{self.c.max_views}: {r:.1f} m from the car at {math.degrees(th):.0f} deg round it '
                 f'(score {score:.2f}{hint}), {d:.1f} m away, {len(path)} waypoints')
        self.set_state('NBV')
        return True

    def _nbv_step(self):
        n = self.nbv
        if n is None or n.abort or self.t - n.t0 > n.limit:
            self.log('next best view: could not drive all the way; looking from here')
            self.set_state('REPO_FACE')
            return 0.0, 0.0
        r = self._follow(n, 0.3)
        if r is None:
            self.log('next best view reached: facing the car')
            self.set_state('REPO_FACE')
            return 0.0, 0.0
        return r

    def _repo_step(self):
        c, st = self.c, self.state
        x, y, yaw = self.pose
        r = self.repo
        if st == 'REPO_TURN':
            err = wrap(r['yaw_t'] - yaw)
            if abs(err) < 0.08:
                r['start'] = (x, y)
                self.set_state('REPO_DRIVE')
                return 0.0, 0.0
            return 0.0, clamp(1.5 * err, 0.6) if abs(err) > 0.1 else 0.1 * (1 if err > 0 else -1)
        if st == 'REPO_DRIVE':
            moved = math.hypot(x - r['start'][0], y - r['start'][1])
            clear = self.front_clear()
            if moved >= r['dist'] - 0.05 or (clear is not None and clear < c.stop_dist + 0.5) or self.ahead_blocked(0.9) or self.t - self.state_t > 30.0:
                self.repo_moved = moved
                self.set_state('REPO_FACE')
                return 0.0, 0.0
            return min(0.3, c.speed, 0.5 * (r['dist'] - moved) + 0.08), 0.0
        # REPO_FACE: turn to the car, then look for it again
        err = wrap(math.atan2(self.target_xy[1] - y, self.target_xy[0] - x) - yaw)
        if abs(err) < 0.1:
            self.votes, self.allow_partial, self.back_start = [], False, None
            self.cfv_n, self.streak, self.prev_side, self.last_cfv = 0, 0, None, -1e9
            self.obs, self.obs_t, self.lost_since, self.center_ok, self.target_id = None, -1e9, None, 0, None
            self.target_wb = math.atan2(self.target_xy[1] - y, self.target_xy[0] - x)
            if c.find_only:
                self.look_n = 0
                return self.set_state('LOOK') or (0.0, 0.0)
            self.set_state('CENTER')
            return 0.0, 0.0
        return 0.0, clamp(1.5 * err, 0.6) if abs(err) > 0.12 else 0.12 * (1 if err > 0 else -1)

    # ------------------------------------------------------------------------------------------------ depth estimate, plan, drive
    def _estimate(self, oneshot=False):
        c = self.c
        frames = self.dframes
        if len(frames) > 1:
            with warnings.catch_warnings():
                warnings.simplefilter('ignore', RuntimeWarning)
                depth = np.nanmedian(np.stack(frames), axis=0)
        else:
            depth = frames[0]
        dh, dw = depth.shape
        intr = intrinsics_for(self.info, c.hfov_deg, dw, dh)
        if intr is None:
            self.finish('ABORTED', reason='No camera intrinsics: nothing on the camera_info topic. Pass --info-topic or --hfov-deg.')
            return False
        try:
            bx = self.cfv_box
            fw = self.frame_wh[0]
            trunc = (bx[0] <= c.margin, bx[2] >= fw - c.margin)
            if any(trunc):
                self.log(f'car only partly in the picture (cut on the image {"left" if trunc[0] else ""}{" and " if all(trunc) else ""}{"right" if trunc[1] else ""}): '
                         'using the visible part, the cut end is extended to the nominal car length')
            est = estimate_car_from_depth(depth, scale_box(bx, self.frame_wh, (dw, dh)), intr, self.rear_side, trunc)
        except RuntimeError as exc:
            self.log(f'DEPTH ESTIMATE FAILED: {exc}')
            if oneshot:
                return False
            return self._reposition(f'depth estimate failed ({exc})')
        pose = self.dpose or self.pose
        cr = est['car']
        cw = robot_to_world((cr.x, cr.y), pose)
        self.car = Car(cw[0], cw[1], normalize_angle(cr.rear_yaw + pose[2]), cr.length)
        self.log(f'DEPTH: {len(frames)} frame(s), {dw}x{dh}, fx={intr[0]:.1f}; CAR DISTANCE FROM CAMERA: nearest {est["range_near"]:.2f} m, '
                 f'median {est["range_median"]:.2f} m')
        self.log(f'Car in robot frame: centre=({cr.x:.2f} fwd, {cr.y:+.2f} left) m, length={cr.length:.2f} m, '
                 f'rear direction={math.degrees(cr.rear_yaw):.1f} deg; CFV rear = image {self.rear_side}; end slopes {est["ratios"]}')
        self.est_points, self.est_pose = est['points'], pose
        self.replans = 0
        self.lost_total = 0
        self.set_state('PLAN')
        return True

    def _plan(self):
        c = self.c
        car, pose = self.car, self.pose
        self.plan_standoff = bool(c.rear_check and c.execute and not self.checked and self.cfv_ok)
        sd = self.standoff_d or c.check_dist
        if not self.plan_standoff:
            self._plate_preload('nav')
        goal, bumper = rear_goal(car, sd if self.plan_standoff else c.rear_clearance)
        if self.plan_standoff:
            self.log(f'the car block is fixed: centre ({car.x:.2f}, {car.y:.2f}), {car.length:.1f} m long; first a look at the chosen end from {sd:.1f} m '
                     f'behind it, then the last metres' + (' (other end: the first one looked like the front)' if self.flips else ''))
        gl = -math.sin(pose[2]) * (goal[0] - pose[0]) + math.cos(pose[2]) * (goal[1] - pose[1])
        gf = math.cos(pose[2]) * (goal[0] - pose[0]) + math.sin(pose[2]) * (goal[1] - pose[1])
        self.log(f"CFV rear on image {self.rear_side.upper()} -> goal is {abs(gl):.2f} m to the robot's {'LEFT' if gl > 0 else 'RIGHT'} and {gf:.2f} m ahead")
        self.log('Car (odom): centre=({:.3f}, {:.3f}) length={:.2f} rear_dir={:.1f} deg; rear bumper ({:.2f}, {:.2f}); goal ({:.2f}, {:.2f}, {:.2f})'.format(
            car.x, car.y, car.length, math.degrees(car.rear_yaw), *bumper, *goal))
        extra = self.grid.blocked if self.grid is not None else None
        try:
            path = plan_astar(pose[:2], goal[:2], car, extra)
        except RuntimeError as exc:
            if extra is None:
                if self.plan_standoff:
                    self.checked, self.rear_check = True, 'skipped (no room)'
                    return self._plan()
                return self.finish('ABORTED', reason=str(exc))
            self.log(f'A* with the obstacle map failed ({exc}); planning around the car only')
            try:
                path = plan_astar(pose[:2], goal[:2], car, None)
            except RuntimeError as exc2:
                if self.plan_standoff:                                   # no room to look from that far: go straight to the final goal
                    self.log(f'no way to the look-from point ({exc2}): going straight to the rear without the check')
                    self.checked, self.rear_check = True, 'skipped (no room)'
                    return self._plan()
                return self.finish('ABORTED', reason=str(exc2))
        self.log('Waypoints: ' + ' -> '.join(f'({px:.2f}, {py:.2f})' for px, py in path))
        if c.debug_image and getattr(self, 'est_points', None) is not None:
            try:
                save_debug_plot(c.debug_image, getattr(self, 'est_pose', pose), car, goal, bumper, path, self.est_points, self.log)
            except Exception as exc:                          # noqa: BLE001
                self.log(f'debug plot failed: {exc!r}')
        self.goal, self.bumper, self.path = goal, bumper, path
        if not c.execute:
            return self.finish('PREVIEW', goal=tuple(round(v, 2) for v in goal), path=[tuple(round(v, 2) for v in p) for p in path])
        self.nav = SimpleNamespace(i=0, st='TURN', t0=self.t, last_pose=None, last_motion=self.t, bstart=None, bt0=0.0, log_t=0.0, block_t=None)
        self.set_state('NAV')

    def _safe(self, lin, n=None):
        """Hard stop for anything the depth camera sees right in front (A* only knows the car and the map)."""
        n = n or self.nav
        if lin <= 0 or self.c.stop_dist <= 0:
            n.block_t = None
            return lin
        self.corr = bool(getattr(n, 'soft', False))                      # the wide corridor is for the search drives; round the car the narrow strip stays
        try:
            clear = self.front_clear()
        finally:
            self.corr = False
        lim = self.c.stop_dist + (0.3 if getattr(n, 'soft', False) else 0.0)          # a search drive keeps a little more distance than the final approach
        if clear is not None and clear < lim:
            if n.block_t is None:
                n.block_t = self.t
                self.log(f'obstacle {clear:.2f} m ahead ({self.clear_why}): stopped')
            if self.t - n.block_t > 2.5 and getattr(n, 'soft', False):
                x, y, yaw = self.pose
                if self.grid is not None:
                    self.grid.mark(x + 0.5 * math.cos(yaw), y + 0.5 * math.sin(yaw))
                n.abort, n.block_t = True, None
                self.log(f'blocked {clear:.2f} m ahead ({self.clear_why}): giving this drive up')
                return 0.0
            if self.t - n.block_t > 2.5:
                raise RuntimeError(f'Blocked by an obstacle {clear:.2f} m ahead for 2.5 s; stopped')
            return 0.0
        n.block_t = None
        return lin

    def _nav_step(self):
        c, n, t = self.c, self.nav, self.t
        car, path = self.car, self.path
        x, y, yaw = self.pose
        if t - n.t0 > NAV_TIMEOUT:
            raise RuntimeError('Navigation timed out')
        if n.last_pose is None:
            n.last_pose = self.pose
        if math.hypot(x - n.last_pose[0], y - n.last_pose[1]) > 0.03 or abs(wrap(yaw - n.last_pose[2])) > 0.04:
            n.last_pose, n.last_motion = self.pose, t
        if t - n.last_motion > 20.0:
            raise RuntimeError('No Jackal movement detected for 20 seconds')
        if n.i < len(path):
            tx, ty = path[n.i]
            dx, dy = tx - x, ty - y
            distance = math.hypot(dx, dy)
            if not straight_path_clear((x, y), (tx, ty), car, TRACK_INFLATION):
                raise RuntimeError('Tracking departed from clear route; stopped. Replan from current pose.')
            yaw_error = wrap(math.atan2(dy, dx) - yaw)
            if distance < 0.08:
                self.log(f'Waypoint {n.i + 1}/{len(path)} reached')
                n.i, n.st, n.last_motion = n.i + 1, 'TURN', t
                return 0.0, 0.0
            if n.st == 'TURN':
                if abs(yaw_error) < 0.12:
                    n.st = 'DRIVE'
                    return 0.0, 0.0
                lin, ang = 0.0, clamp(1.8 * yaw_error, MAX_ANGULAR)
            else:
                if abs(yaw_error) > 0.45:
                    n.st = 'TURN'
                    return 0.0, 0.0
                lin = min(c.speed, 0.8 * distance) * max(0.2, math.cos(yaw_error))
                ang = clamp(1.5 * yaw_error, MAX_ANGULAR)
            lin = self._safe(lin)
        else:
            yaw_error = wrap(self.goal[2] - yaw)
            if n.bstart is None:
                n.st = 'FINAL_ALIGN'
                if abs(yaw_error) < YAW_TOL:
                    if self.plan_standoff:
                        return self._begin_check()
                    if c.backup_distance <= 0.0:
                        return self._arrived(yaw_error)
                    n.back = self._reverse_room(c.backup_distance)
                    if n.back < 0.1:
                        self.log('Aligned with the car rear; no room behind the robot on the map: not reversing.')
                        return self._arrived(yaw_error)
                    n.bstart, n.bt0 = (x, y), t
                    self.log(f'Aligned with the car rear; reversing {n.back:.2f} m, then done.')
                    return 0.0, 0.0
                lin, ang = 0.0, clamp(1.5 * yaw_error, MAX_ANGULAR)
            else:
                n.st = 'BACKUP'
                remaining = n.back - math.hypot(x - n.bstart[0], y - n.bstart[1])
                if remaining <= 0.02:
                    return self._arrived(yaw_error)
                if t - max(n.last_motion, n.bt0) > 1.5:                                      # nothing moves any more: something is behind the robot (the camera cannot see it)
                    self.log(f'reverse stopped after {n.back - remaining:.2f} m: the robot does not move (something behind it?); done here')
                    return self._arrived(yaw_error)
                lin, ang = -max(0.05, min(0.20, 0.8 * remaining)), clamp(1.5 * yaw_error, MAX_ANGULAR)
        if t - n.log_t > 1.5:
            self.log(f'[{n.st}] Jackal=({x:.2f},{y:.2f}), yaw={yaw:.2f}, waypoint={min(n.i + 1, len(path))}/{len(path)}')
            n.log_t = t
        return lin, ang

    def _reverse_room(self, want):
        """How far straight back the robot may reverse: the camera looks forward, so the obstacle map (what the depth camera saw on the way) is all there is.
        Stops 0.35 m short of the first blocked cell."""
        if self.grid is None or self.pose is None:
            return want
        x, y, yaw = self.pose
        ux, uy = -math.cos(yaw), -math.sin(yaw)
        d = 0.0
        while d < want:
            if self.grid.blocked(x + ux * (d + 0.35 + 0.05), y + uy * (d + 0.35 + 0.05)):
                break
            d += 0.05
        return min(want, d)

    def _begin_check(self):
        """At the look-from point, facing the chosen end of the fixed car block, from a distance where all of that end is in the picture."""
        self.check, self.check_masses = dict(t0=self.t, n=0), []
        self.log('rear check: reading the end in front of the robot (CFV: front or rear?)')
        self.set_state('CHECK')
        return 0.0, 0.0

    def _check_frame(self, t, bgr, tracks):
        if self.cfv_busy or self.car is None or len(self.check_masses) >= self.c.check_frames + 3:
            return None
        x, y, yaw = self.pose
        wb = math.atan2(self.car.y - y, self.car.x - x)
        cand = [k for k in tracks if k.fresh and k.colour_ok and k.bearing is not None and abs(wrap(yaw + math.radians(k.bearing) - wb)) < math.radians(25)]
        if not cand:
            return None
        k = max(cand, key=lambda q: (q.box[2] - q.box[0]) * (q.box[3] - q.box[1]))
        self._check_plate_cue(bgr, k)
        return (bgr, tuple(k.box))

    def _check_plate_cue(self, bgr, k):
        """A number plate on the end the robot is looking at is a second, independent sign that this end is the REAR (most plates are rear plates; --no-plate-cue
        switches it off).  Uses the plate detector that is already loaded; at most one detection per 0.4 s."""
        eng = self._plate_engine()
        if eng is None or not self.c.plate_cue or self.check is None or not eng.det_ready() or self.t - self.check.get('t_plate', -1e9) < 0.4:
            return
        self.check['t_plate'] = self.t
        try:
            dets = eng.detect(bgr)
        except Exception:                                                  # noqa: BLE001
            return
        x1, y1, x2, y2 = k.box
        mx, my = 0.05 * (x2 - x1), 0.05 * (y2 - y1)
        on_car = [d for d in dets if x1 - mx <= (d[1][0] + d[1][2]) / 2 <= x2 + mx and y1 - my <= (d[1][1] + d[1][3]) / 2 <= y2 + my]
        if on_car:
            self.check['plate_hits'] = self.check.get('plate_hits', 0) + 1

    def _check_result(self, lines, info):
        self.state_t = self.t
        if lines and lines[0] == 'CFV unavailable':
            self.log('rear check: CFV unavailable: no check')
            self.check_masses = []
            return self._check_decide()
        if info is None or 'front' not in info:
            self.log('rear check: no answer for that frame')
            self.check['n'] += 1
            if self.check['n'] >= self.c.check_frames + 3:
                self._check_decide()
            return
        self.check_masses.append((info['front'], info['rear']))
        self.check['n'] += 1
        self.log(f'rear check {len(self.check_masses)}/{self.c.check_frames}: this end looks like the {info["view"]} (front {info["front"]:.2f}, rear {info["rear"]:.2f})')
        if len(self.check_masses) >= self.c.check_frames:
            if self._check_verdict()[0] != 'uncertain' or len(self.check_masses) >= self.c.check_frames + 3:
                self._check_decide()
            else:
                self.log(f'rear check: not clear yet ({self._check_verdict()[1]:.2f} front vs {self._check_verdict()[2]:.2f} rear): looking at more frames')

    def _check_verdict(self):
        """(verdict, mean front mass, mean rear mass) of the check frames so far: confirmed / front / uncertain."""
        if not self.check_masses:
            return 'uncertain', 0.0, 0.0
        f = sum(m[0] for m in self.check_masses) / len(self.check_masses)
        r = sum(m[1] for m in self.check_masses) / len(self.check_masses)
        if r >= f + self.c.check_margin:
            return 'confirmed', f, r
        if f >= r + self.c.check_margin:
            return 'front', f, r
        return 'uncertain', f, r

    def _check_decide(self):
        """The end in front of the robot is the rear when CFV puts clearly more on the rear views than on the front views.  The other way round:
        that end is the front - the one-frame answer was wrong - so the block's rear is the opposite end and the robot goes round the car to it."""
        c, car = self.c, self.car
        verdict, f, r = self._check_verdict()
        hits = (self.check or {}).get('plate_hits', 0)
        note = ''
        if verdict == 'uncertain' and hits >= 2 and c.plate_cue:
            verdict, note = 'confirmed', f' (CFV is unsure, but a number plate is on this end: seen {hits} times)'
        self.log(f'rear check: front {f:.2f} vs rear {r:.2f} over {len(self.check_masses)} frame(s) -> {verdict}{note}')
        first = next((h for h in reversed(self.check_hist) if h['end'] == 0), None)
        self.check_hist.append(dict(end=self.flips % 2, f=f, r=r, verdict=verdict))
        if verdict == 'uncertain':
            self.log('rear check: ############ THE REAR IS NOT VERIFIED (CFV cannot tell front from rear at this end, no plate seen) ############')
        if verdict == 'front' and self.flips < 1:
            self.flips += 1
            self.standoff_d = None
            self.car = Car(car.x, car.y, normalize_angle(car.rear_yaw + math.pi), car.length)
            self.rear_side = 'right' if self.rear_side == 'left' else 'left'
            self.log('that end is the FRONT: the rear is the opposite end of the same car block: re-planning round the car to it')
            self.checked = False
        elif verdict != 'confirmed' and self.flips == 1 and first is not None and (first['r'] - first['f']) > (r - f) + 0.05:
            self.flips += 1                                              # both ends are doubtful: the one that looked MORE like a rear wins, and that was the first
            self.car = Car(car.x, car.y, normalize_angle(car.rear_yaw + math.pi), car.length)
            self.rear_side = 'right' if self.rear_side == 'left' else 'left'
            self.log(f'neither end is clearly the rear, but the first end looked more like it (rear - front {first["r"] - first["f"]:+.2f} against {r - f:+.2f}): going back to it')
            self.checked = True
            self.rear_check = f'flipped back (both ends doubtful; first end {first["r"] - first["f"]:+.2f} vs {r - f:+.2f})'
        else:
            self.checked = True
            self.rear_check = ('flipped, ' if self.flips else '') + ('confirmed' if verdict == 'confirmed' else ('NOT confirmed (looks like the front)' if verdict == 'front' else 'uncertain'))
        self.check = None
        self.set_state('PLAN')

    def _arrived(self, yaw_error):
        x, y, yaw = self.pose
        car = self.car
        ux, uy = math.cos(car.rear_yaw), math.sin(car.rear_yaw)
        behind = ux * (x - car.x) + uy * (y - car.y) - car.length / 2.
        lateral = -uy * (x - car.x) + ux * (y - car.y)
        self.log(f'Final odom pose: x={x:.3f} y={y:.3f} yaw={yaw:.3f}')
        self.log(f'Jackal is {behind:.2f} m behind the rear bumper, {lateral:+.2f} m off the car centreline, '
                 f'heading error {math.degrees(yaw_error):+.1f} deg - facing the car rear.')
        fin = dict(behind_m=round(behind, 2), lateral_m=round(lateral, 2), heading_err_deg=round(math.degrees(yaw_error), 1),
                   rear_check=self.rear_check, flips=self.flips)
        if self._plate_begin(fin):
            return 0.0, 0.0
        self.finish('ARRIVED', **fin)
        return 0.0, 0.0

    # ------------------------------------------------------------------------------------------------ v10: the number plate
    # --plate-start colour (default): the plate is looked for from the moment a car of the asked colour is recognised (on the car of that colour only),
    # read in the background while the robot drives, and checked once more at the rear.  --plate-start rear: only at the rear (v9).
    def _plate_engine(self):
        return getattr(self.P, 'plate', None) if self.c.plate else None

    def _plate_preload(self, when):
        eng = self._plate_engine()
        if eng is not None and self.c.plate_start == 'rear' and self.c.plate_preload == when:
            eng.preload(ocr=True, background=True)

    def _plate_ensure(self):
        if self.pl is None:
            self.pl = SimpleNamespace(fin=None, t0=None, t_look=None, phase='watch', cands=[], n=0, busy=False, errors=0, reads=[], read_s=[], t_ok=-1e9,
                                      view=None, ocr_started=False, ocr_busy=False, last_det=-1e9, error='', t_start=self.t, stop_req=False)
        return self.pl

    def _plate_agreed(self):
        """The plate text is identified: --plate-confirm reads (default 1: the first valid read) give the same text."""
        if self.pl is None:
            return False
        text, agree, cleaned = vote_plate(self.pl.reads, self.c.plate_min_chars)
        return text is not None and sum(1 for r in cleaned if r == text) >= max(1, self.c.plate_confirm)

    def _plate_feed(self, t, bgr, tracks):
        """Every frame, lock held: turn the plate identification on when a car of the asked colour is recognised, then (at most one detection per
        --plate-period s) look for plates inside the boxes of cars of that colour."""
        c = self.c
        eng = self._plate_engine()
        if eng is None or c.plate_start not in ('colour', 'always') or self.state in ('PLATE', 'DONE') or self.finished:
            return
        always = c.plate_start == 'always'
        good = [tr for tr in tracks if getattr(tr, 'colour_ok', False) and getattr(tr, 'type_ok', True)]          # OpenVINO YOLO + CLIP: the asked colour AND type
        owners = [tuple(float(v) for v in tr.box) for tr in good]
        if self.pl is None:
            if always:
                self._plate_ensure()
                eng.preload(ocr=True, background=True)                                   # idempotent: normally loaded before the robot starts
                self.log('plate view is ON from the start: every plate in the picture is boxed; the text is read only on a car of the asked colour and type')
            else:
                if not any(getattr(tr, 'fresh', False) for tr in good):
                    return
                self._plate_ensure()
                eng.preload(ocr=True, background=True)                                   # the models load now, in the background
                self.log('car colour and type recognised: the plate text identification (OCR) is on')
        p = self.pl
        if p.phase != 'watch':
            return
        self._plate_kick_read()
        if p.busy or (not owners and not always and c.plate_scope == 'car') or not eng.det_ready() or t - p.last_det < c.plate_period or (self._plate_agreed() and not always):
            return
        p.busy, p.last_det = True, t
        threading.Thread(target=self._plate_detect, args=(bgr.copy(), t, owners if c.plate_scope == 'car' else None, always), daemon=True).start()

    # A readable plate is in the picture (--plate-scope any: any plate; car: a plate on the asked car): the robot stands still for up to --plate-try-s (5 s) and tries to
    # read the number; when the text is not identified in that time it gives up and goes on with the rest of the path (the background reads go on while it drives).
    HOLD_SKIP = ('WAIT', 'CFV', 'DEPTH', 'PLAN', 'CHECK', 'SIDE', 'LOOK', 'ONESHOT', 'PLATE', 'PMOVE', 'DONE')

    def _plate_hold(self):
        """tick(), lock held: True while the robot must stand still to read the plate.  A hold starts for a NEW readable plate (confidence >= 0.5, at least
        --plate-min-px wide); after a hold that could not read it the next one needs --plate-rehold-m of driving, at most --plate-holds per run."""
        p, c = self.pl, self.c
        if p is None or c.plate_try_s <= 0 or p.phase != 'watch' or self.state in self.HOLD_SKIP:
            return False
        if getattr(p, 'hold_t0', None) is None:
            if getattr(p, 'hold_n', 0) >= c.plate_holds or self._plate_agreed():
                return False
            fresh = [d for d in p.cands[getattr(p, 'hold_seen', 0):] if d['conf'] >= 0.5 and d['crop'].shape[1] >= c.plate_min_px]
            if not fresh:
                return False
            end = getattr(p, 'hold_end_xy', None)
            if end is not None and self.pose is not None and math.hypot(self.pose[0] - end[0], self.pose[1] - end[1]) < c.plate_rehold_m:
                return False
            p.hold_t0 = self.t
            self.log(f'a plate is in the picture: standing still for up to {c.plate_try_s:.0f} s to read the number')
        held = self.t - p.hold_t0
        done = self._plate_agreed() or held >= c.plate_try_s or len(p.reads) >= c.plate_reads and not p.ocr_busy
        if not done:
            self.stuck = None
            return True
        p.hold_n = getattr(p, 'hold_n', 0) + 1
        p.hold_last_t0, p.hold_t0 = p.hold_t0, None
        p.hold_seen = len(p.cands)
        p.hold_end_xy = tuple(self.pose[:2]) if self.pose is not None else None
        p.hold_used = p.hold_n >= c.plate_holds
        self.state_t += held                                  # the state's own time limit does not run while the robot stood
        if self._plate_agreed():
            self.log(f'plate number identified after {held:.1f} s of standing still')
        else:
            self.log(f'the plate number could not be read in {held:.1f} s: giving it up and going on with the rest of the path')
        return False

    def _plate_kick_read(self):
        """Lock held: read the best crop that has not been read yet, in the background (one at a time), up to --plate-reads reads while driving."""
        p, c, eng = self.pl, self.c, self.P.plate
        if p is not None and p.phase == 'watch' and p.cands and not eng.ocr_ready() and self.t - getattr(p, 'wait_log', -1e9) > 5.0:
            p.wait_log = self.t
            self.log('plate seen but NO TEXT CAN BE READ: ' + (f'the OCR model failed to load ({eng.ocr_failed})' if eng.ocr_failed else 'the OCR model is still loading'))
        if p is None or p.phase != 'watch' or p.ocr_busy or not eng.ocr_ready() or len(p.reads) >= c.plate_reads or self._plate_agreed():
            return
        unread = [d for d in p.cands if not d['read'] and d['conf'] >= 0.5 and d['crop'].shape[1] >= c.plate_min_px]
        if not unread:
            return
        best = max(unread, key=lambda d: d['score'])
        best['read'], p.ocr_busy = True, True
        threading.Thread(target=self._plate_read_one, args=(best,), daemon=True).start()

    def _plate_read_one(self, cand):
        t0 = time.monotonic()
        try:
            txt, err = self.P.plate.read(cand['crop']), ''
        except Exception as exc:                              # noqa: BLE001
            txt, err = '', repr(exc)
        with self.lock:
            p = self.pl
            p.ocr_busy = False
            if err:
                self.log(f'plate OCR failed: {err}')
                return
            cand['text'] = txt
            p.reads.append(txt)
            p.read_s.append(round(time.monotonic() - t0, 2))
            self.log(f'plate read while driving: {txt!r} -> {clean_plate(txt)!r} ({time.monotonic() - t0:.1f} s)')
            if self.c.plate_stop and not p.stop_req and self._plate_agreed():
                p.stop_req = True                                 # tick() stops the robot and ends the run with the plate

    def _plate_summary(self):
        """What is known now (for a result that does not wait for the plate, like FOUND)."""
        p = self.pl
        if p is None:
            return {}
        text, agree, cleaned = vote_plate(p.reads, self.c.plate_min_chars)
        status = 'read' if text else ('unreadable' if p.reads else ('seen, not read yet' if p.cands else 'not seen yet'))
        return dict(plate=text, plate_status=status, plate_conf=round(agree, 2), plate_reads=cleaned)

    def _plate_begin(self, fin):
        """At the rear (CFV has given the orientation, the reverse is done): the final plate check.  Two agreeing reads from the drive are enough."""
        eng = self._plate_engine()
        if eng is None or self.car is None or self.rear_side is None:
            return False
        c = self.c
        p = self._plate_ensure()
        p.fin, p.t0, p.t_look, p.phase, p.n, p.errors, p.t_ok = fin, self.t, None, 'look', 0, 0, self.t + 0.6
        if self.pv is None:
            self.pv = dict(end=0, queue=plate_view_queue(c.plate_first_views), hist=[])
        if not c.plate_keep_cfv and hasattr(self.P, 'release_cfv'):
            self.P.release_cfv()
        eng.preload(ocr=(c.plate_preload != 'arrival' or c.plate_start in ('colour', 'always')), background=True)       # idempotent: a running load is only waited for
        if self._plate_agreed():
            self.log('CFV orientation done, rear reached: the plate text was already identified on the drive')
            self.set_state('PLATE')
            self._plate_end(None)
            return True
        self.log(f'CFV orientation done and the rear is reached: the final number plate check ({c.plate_frames} frames, up to {c.plate_reads} OCR reads in all)')
        self.set_state('PLATE')
        return True

    # v15: the plate could not be read at the end the robot went to (CFV / depth chose it as the rear).  At each end the robot may first try other views
    # (--plate-first-views / --plate-views: here = where it stands, back = a small reverse, close = a close-up), then that end is treated as the FRONT: the robot
    # drives round the car along its side (A* round the car block) to the opposite end, turns to face it, reverses a little (the usual --backup-distance) and reads
    # the plate there with the same views.  The end where the number is read is the rear.
    def _plate_reset_evidence(self, phase):
        p = self.pl
        p.reads, p.read_s, p.cands, p.busy = [], [], [], False
        p.phase, p.n, p.errors, p.t_look, p.error = phase, 0, 0, None, ''
        p.hold_t0, p.hold_n, p.hold_seen, p.hold_end_xy, p.stop_req = None, 0, 0, None, False

    def _plate_retry(self, status):
        c, pv, p = self.c, self.pv, self.pl
        if not c.plate_fallback or pv is None or p is None or not c.execute or self.car is None or self.pose is None:
            return False
        kind = pv.get('view', 'here')
        pv['hist'].append((pv['end'], kind, status))
        self.log(f'plate: {"the first end" if pv["end"] == 0 else "the other end"}, view {kind!r}: {status}')
        while pv['queue']:
            nxt = pv['queue'].pop(0)
            if self._plate_move_start(nxt):
                return True
        if pv['end'] == 0 and c.plate_other_end:
            self._plate_go_other_end(status)
            return True
        return False

    def _plate_move_start(self, kind):
        c, car = self.c, self.car
        x, y, yaw = self.pose
        ux, uy = math.cos(car.rear_yaw), math.sin(car.rear_yaw)
        behind = ux * (x - car.x) + uy * (y - car.y) - car.length / 2.0
        if kind == 'back':
            room = self._reverse_room(c.plate_alt_back)
            if room < 0.15:
                self.log(f'plate view {kind!r}: no room behind the robot on the map: skipped')
                return False
            dist, sign = room, -1.0
        else:
            dist, sign = min(1.5, behind - c.plate_alt_close), 1.0
            if dist < 0.1:
                self.log(f'plate view {kind!r}: the robot is already {behind:.2f} m from the bumper: skipped')
                return False
        self.pm = SimpleNamespace(kind=kind, dist=dist, sign=sign, xy0=(x, y), last_xy=(x, y), t0=self.t, last_move=self.t, yaw_goal=wrap(car.rear_yaw + math.pi))
        self.log(f'plate view {kind!r}: the number could not be read from {behind:.2f} m: ' + (f'a small reverse of {dist:.2f} m' if sign < 0 else f'a close-up, {dist:.2f} m closer') + ' and a new look')
        self.set_state('PMOVE')
        return True

    def _plate_move_step(self):
        c, pm, t = self.c, self.pm, self.t
        x, y, yaw = self.pose
        moved = math.hypot(x - pm.xy0[0], y - pm.xy0[1])
        if math.hypot(x - pm.last_xy[0], y - pm.last_xy[1]) > 0.01:
            pm.last_xy, pm.last_move = (x, y), t
        why = None
        if moved >= pm.dist - 0.02:
            why = f'moved {moved:.2f} m'
        elif t - pm.t0 > 30.0:
            why = 'time is over'
        elif t - pm.last_move > 2.0:
            why = 'the robot does not move (something in the way?)'
        elif pm.sign > 0:
            clear = self.front_clear()
            if clear is not None and clear < max(c.stop_dist, 0.4):
                why = f'something {clear:.2f} m ahead'
        if why:
            self.log(f'plate view {pm.kind!r}: {why}: looking at the plate from here')
            self._plate_look_again(pm.kind)
            return 0.0, 0.0
        rem = pm.dist - moved
        return pm.sign * max(0.05, min(0.15, 0.8 * rem)), clamp(1.5 * wrap(pm.yaw_goal - yaw), MAX_ANGULAR)

    def _plate_look_again(self, kind):
        p = self.pl
        self._plate_reset_evidence('look')
        p.t0, p.t_ok = self.t, self.t + 0.6
        self.pv['view'] = kind
        self.set_state('PLATE')

    def _plate_go_other_end(self, status):
        c, car, p = self.c, self.car, self.pl
        self.log(f'############ no number plate could be read at this end ({status}): it is treated as the FRONT - going round the car along its side to the opposite end, '
                 f'which is the rear ############')
        self.plate_flips += 1
        self.car = Car(car.x, car.y, normalize_angle(car.rear_yaw + math.pi), car.length)
        self.rear_side = 'right' if self.rear_side == 'left' else 'left'
        self.standoff_d, self.checked = None, True                 # no CFV rear check at the other end: the missing plate is the evidence
        self.rear_check = f'{self.rear_check} | plate fallback: no readable plate at the first end'
        self.pv = dict(end=1, queue=plate_view_queue(c.plate_views), hist=self.pv['hist'])
        self._plate_reset_evidence('watch')                        # the drive round the car reads plates on the way again
        p.fin = None
        self.set_state('PLAN')

    def _plate_frame(self, t, bgr):
        p = self.pl
        if p is None or p.phase != 'look' or p.busy or t < p.t_ok or not self.P.plate.det_ready():
            return None
        p.busy = True
        threading.Thread(target=self._plate_detect, args=(bgr.copy(), t, None), daemon=True).start()          # the detector must not hold the lock
        return None

    def _plate_crop(self, bgr, box):
        H, W = bgr.shape[:2]
        x1, y1, x2, y2 = box
        px, py = int(round((x2 - x1) * self.c.plate_pad)), int(round((y2 - y1) * self.c.plate_pad))
        return bgr[max(0, y1 - py):min(H, y2 + py), max(0, x1 - px):min(W, x2 + px)].copy()

    def _plate_detect(self, bgr, t, owners, show_all=False):
        shown = []
        try:
            dets, err = self.P.plate.detect(bgr), ''
            shown = list(dets)                                # the view shows every plate (--plate-start always); only plates on the asked car are read
            if owners is not None:                            # while driving: only a plate on a car of the asked colour counts
                def inside(b):
                    cx, cy = (b[0] + b[2]) / 2.0, (b[1] + b[3]) / 2.0
                    return any(o[0] - 0.05 * (o[2] - o[0]) <= cx <= o[2] + 0.05 * (o[2] - o[0]) and o[1] - 0.05 * (o[3] - o[1]) <= cy <= o[3] + 0.05 * (o[3] - o[1])
                               for o in owners)
                dets = [(cf, b) for cf, b in dets if inside(b)]
        except Exception as exc:                              # noqa: BLE001
            dets, err = [], repr(exc)
        with self.lock:
            p = self.pl
            if p is None:
                return
            p.busy = False
            if err:
                p.errors += 1
                self.log(f'plate detector failed: {err}')
                return
            p.n += 1
            p.view = dict(t=t, boxes=[(b, cf) for cf, b in (shown if show_all else dets)])
            if dets:
                cf, box = dets[0]
                crop = self._plate_crop(bgr, box)
                if crop.size:
                    p.cands.append(dict(score=plate_score(cf, crop), conf=cf, box=box, crop=crop, t=t, read=False))
                    self.log(f'plate seen: box {box} conf {cf:.2f} ({crop.shape[1]}x{crop.shape[0]} px)')
            if p.cands and not p.ocr_started:                 # the big model is only loaded once there is something to read
                p.ocr_started = True
                threading.Thread(target=self.P.plate.ensure_ocr, daemon=True).start()
            self._plate_kick_read()

    def _plate_read(self, cands):
        eng, p, c = self.P.plate, self.pl, self.c
        if not eng.ensure_ocr():
            with self.lock:
                p.error, p.phase = eng.ocr_failed, 'done'
            return
        for k, cand in enumerate(cands):
            cand['read'] = True
            t0 = time.monotonic()
            try:
                txt = eng.read(cand['crop'])
                cand['text'] = txt
            except Exception as exc:                          # noqa: BLE001
                self.log(f'plate OCR failed: {exc!r}')
                continue
            dt = time.monotonic() - t0
            with self.lock:
                p.reads.append(txt)
                p.read_s.append(round(dt, 2))
                text, agree, cleaned = vote_plate(p.reads, c.plate_min_chars)
                self.log(f'plate read {len(p.reads)}: {txt!r} -> {cleaned[-1]!r} ({dt:.1f} s)')
                if text is not None and sum(1 for r in cleaned if r == text) >= max(1, c.plate_confirm):         # identified: enough
                    break
        with self.lock:
            p.phase = 'done'

    def _plate_step(self):
        p, c, eng, t = self.pl, self.c, self.P.plate, self.t
        if t - p.t0 > c.plate_timeout:
            self.log(f'plate stage: {c.plate_timeout:.0f} s are over: reporting what there is')
            return self._plate_end('timeout')
        if p.phase == 'look':
            if eng.det_failed:
                return self._plate_end('unavailable', error=eng.det_failed)
            if p.errors >= 3:
                return self._plate_end('unavailable', error='the plate detector failed 3 times')
            if p.t_look is None and eng.det_ready():
                p.t_look = t                                   # the look timer starts when the detector is loaded
                p.t_ok = max(p.t_ok, t + 0.3)
            if p.t_look is not None and not p.busy and (p.n >= c.plate_frames or t - p.t_look > c.plate_look_s):
                if not p.cands:
                    return self._plate_end('not seen')
                allowed = max(1, c.plate_reads - len(p.reads))
                top = [d for d in sorted(p.cands, key=lambda d: d['score'], reverse=True) if not d['read']][:allowed]
                if not top:
                    return self._plate_end(None)               # everything seen was read already
                p.phase = 'read'
                self.log(f'plate seen {len(p.cands)} times: reading the best {len(top)} not read yet')
                threading.Thread(target=self._plate_read, args=(top,), daemon=True).start()
        elif p.phase == 'done':
            return self._plate_end(None, error=p.error)
        return 0.0, 0.0

    def _plate_best(self, text):
        """The crop whose read gave the plate text (the box shown in the camera picture), else the best crop."""
        p = self.pl
        own = [d for d in p.cands if text and clean_plate(d.get('text')) == text]
        pool = own or p.cands
        return max(pool, key=lambda d: d['score']) if pool else None

    def _plate_image(self, best, fin):
        if self.c.plate_image and best is not None:
            try:
                Path(self.c.plate_image).parent.mkdir(parents=True, exist_ok=True)
                cv2.imwrite(self.c.plate_image, best['crop'])
                fin.update(plate_image=self.c.plate_image)
            except Exception as exc:                          # noqa: BLE001
                self.log(f'plate image not written: {exc!r}')

    def _plate_stop(self):
        """The plate text is identified while the robot is still on its way: stop where it stands (the text and its box stay in the camera picture)."""
        p = self.pl
        text, agree, cleaned = vote_plate(p.reads, self.c.plate_min_chars)
        best = self._plate_best(text)
        fin = dict(plate=text, plate_status='read', plate_conf=round(agree, 2), plate_reads=cleaned, plate_s=round(self.t - p.t_start, 1), rear_reached=False,
                   stopped_in=self.state)
        if best is not None:
            fin.update(plate_det_conf=round(best['conf'], 2), plate_box=list(best['box']), plate_frames_seen=len(p.cands))
        if self.pose is not None:
            fin.update(robot_xy=(round(self.pose[0], 2), round(self.pose[1], 2)))
            if self.car is not None:
                ux, uy = math.cos(self.car.rear_yaw), math.sin(self.car.rear_yaw)
                x, y = self.pose[:2]
                fin.update(behind_m=round(ux * (x - self.car.x) + uy * (y - self.car.y) - self.car.length / 2.0, 2),
                           lateral_m=round(-uy * (x - self.car.x) + ux * (y - self.car.y), 2))
        if self.car is None and self.target_xy is not None:      # exploration (--find-only): the car is only a point so far
            fin.update(car_xy=(round(self.target_xy[0], 2), round(self.target_xy[1], 2)))
        self._plate_image(best, fin)
        self.log(f'*** PLATE TEXT IDENTIFIED: {text!r} (reads {cleaned}): the robot is stopped')
        p.phase = 'end'
        self.finish('PLATE_READ', **fin)

    def _plate_end(self, status, error=''):
        p, c = self.pl, self.c
        text, agree, cleaned = vote_plate(p.reads, c.plate_min_chars)
        best = self._plate_best(text)
        if status is None:
            status = 'unavailable' if error else ('read' if text else ('unreadable' if p.reads else 'not seen'))
        if not text and not error and status in ('not seen', 'unreadable', 'timeout') and self._plate_retry(status):
            return 0.0, 0.0                                   # v15: another look at this end, or the other end of the car
        fin = dict(p.fin)
        if self.pm is not None and self.car is not None and self.pose is not None:           # the robot moved for another view: report where it ENDED
            x, y, yaw = self.pose
            ux, uy = math.cos(self.car.rear_yaw), math.sin(self.car.rear_yaw)
            fin.update(behind_m=round(ux * (x - self.car.x) + uy * (y - self.car.y) - self.car.length / 2.0, 2),
                       lateral_m=round(-uy * (x - self.car.x) + ux * (y - self.car.y), 2),
                       heading_err_deg=round(math.degrees(wrap(yaw - normalize_angle(self.car.rear_yaw + math.pi))), 1))
        if self.pv is not None:
            fin.update(plate_end=('first' if self.pv['end'] == 0 else 'other'), plate_tries=[f'{"first" if e == 0 else "other"} end: {k}: {st}' for e, k, st in self.pv['hist']],
                       rear_flipped_by_plate=bool(self.plate_flips))
            if self.plate_flips:
                fin['rear_check'] = f"{fin.get('rear_check', '')} | the plate settled the rear end" if text else f"{fin.get('rear_check', '')} | no plate at either end: the rear is NOT settled"
                if not text:
                    fin['plate_both_ends_failed'] = True
        fin.update(plate=text, plate_status=status, plate_conf=round(agree, 2), plate_reads=cleaned, plate_s=round(self.t - p.t0, 1))
        if best is not None:
            fin.update(plate_det_conf=round(best['conf'], 2), plate_box=list(best['box']), plate_frames_seen=len(p.cands))
        if error:
            fin.update(plate_error=str(error)[:200])
        self._plate_image(self._plate_best(text) or best, fin)
        self.log(f'*** PLATE {status}: {text!r} (reads {cleaned}, agreement {agree:.0%})')
        p.phase = 'end'
        self.finish('ARRIVED', **fin)
        return 0.0, 0.0


# =====================================================================================================================
# drawing (live_car_view.py)
# =====================================================================================================================
def label_lines(t, types, orient=None):
    l1 = f'#{t.id}'
    if t.type_p is not None and t.n_type >= 1 and types:
        i = int(np.argmax(t.type_p))
        l1 += f' {types[i]} {t.type_p[i] * 100:.0f}%'
    l2 = []
    if t.colour:
        name, share = t.colour[0]
        amb = len(t.colour) > 1 and (name, t.colour[1][0]) in SIBLINGS | {(b, a) for a, b in SIBLINGS} and t.colour[1][1] >= 0.8 * share
        l2.append(f'{name}{"?" if amb else ""} {share * 100:.0f}%')
    l2.append(f'{t.range:.1f} m' if t.range is not None else '-- m')
    return (l1, ' | '.join(l2), orient) if orient else (l1, ' | '.join(l2))


def draw_plate(out, ms, live=False):
    """v10: the plate box(es) of the last frame with the text read so far; when the text is identified (and the robot has stopped) the box of that plate is
    drawn thick green with the text above it, and the text stays in the bottom bar."""
    p = getattr(ms, 'pl', None)
    if p is None:
        return out
    text = vote_plate(p.reads, ms.c.plate_min_chars)[0] if p.reads else None
    h, w = out.shape[:2]
    if text and ms.finished and ms.result and ms.result.get('plate') == text:
        best = ms._plate_best(text)
        if best is not None:
            x1, y1, x2, y2 = best['box']
            cv2.rectangle(out, (x1, y1), (x2, y2), (0, 255, 0), 3)
            (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.9, 2)
            ty = y1 - 8 if y1 - th - 14 > 0 else y2 + th + 10
            cv2.rectangle(out, (x1, ty - th - 6), (x1 + tw + 8, ty + 6), (0, 0, 0), -1)
            cv2.putText(out, text, (x1 + 4, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2, cv2.LINE_AA)
    elif p.view is not None and not ms.finished and not live and ms.t - p.view['t'] < 1.5:
        for (x1, y1, x2, y2), cf in p.view['boxes']:
            cv2.rectangle(out, (x1, y1), (x2, y2), (0, 255, 255), 2)
            cv2.putText(out, (text or f'plate {cf * 100:.0f}%'), (x1, max(14, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2, cv2.LINE_AA)
    if ms.result and ms.result.get('plate_status') is not None:
        bar = f"PLATE: {ms.result.get('plate') or ms.result['plate_status']}" + ('   (robot stopped)' if ms.result.get('outcome') == 'PLATE_READ' else '')
    elif live:
        return out                                                      # v16: the live plate viewer has drawn its own bottom bar (texts read live)
    else:
        bar = f'PLATE: {p.phase} ({len(p.cands)} seen, {len(p.reads)} read)' + (f' {text}' if text else '')
    cv2.rectangle(out, (0, h - 34), (w, h), (20, 20, 20), -1)
    cv2.putText(out, bar, (10, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2, cv2.LINE_AA)
    return out


def draw(img, tracks, types, status, lines=(), target_id=None, orient=None):
    vis = img.copy()
    for t in tracks:
        x1, y1, x2, y2 = (int(v) for v in t.box)
        col = PALETTE[t.id % len(PALETTE)]
        cv2.rectangle(vis, (x1, y1), (x2, y2), col, 2)
        if t.id == target_id:
            cv2.rectangle(vis, (x1 - 3, y1 - 3), (x2 + 3, y2 + 3), (255, 255, 255), 2)
        ol = orient['label'] if (orient is not None and orient['id'] == t.id) else None
        rows = list(label_lines(t, types, ol))
        if t.colour_ok and t.type_ok and t.fresh:
            rows[0] += ' MATCH'
        sizes = [cv2.getTextSize(r, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)[0] for r in rows]
        bw, bh = max(w for w, _ in sizes) + 8, sum(h + 6 for _, h in sizes) + 4
        ty = y1 - bh if y1 - bh >= 0 else y1
        cv2.rectangle(vis, (x1, ty), (x1 + bw, ty + bh), col, -1)
        yy = ty + 2
        for r, (_, h) in zip(rows, sizes):
            yy += h + 6
            cv2.putText(vis, r, (x1 + 4, yy - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.rectangle(vis, (0, 0), (vis.shape[1], 20), (0, 0, 0), -1)
    cv2.putText(vis, status, (6, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1, cv2.LINE_AA)
    if lines:
        vis = cv2.copyMakeBorder(vis, 0, 18 * len(lines) + 6, 0, 0, cv2.BORDER_CONSTANT, value=(25, 25, 25))
        for i, ln in enumerate(lines):
            cv2.putText(vis, ln[:150], (6, img.shape[0] + 16 + 18 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 255, 255), 1, cv2.LINE_AA)
    return vis


# =====================================================================================================================
# ROS 2 node
# =====================================================================================================================
def status_text(clock, rtf, rates, yolo_ms, cars, cfv_state, pose, mission):
    """The health line: '!!' marks a stream that delivered nothing in the last interval."""
    def flag(k):
        return ' !!' if rates[k] <= 0 else ''
    parts = [f'sim RTF {rtf:.2f}' + (' (world paused?)' if rates['clock'] > 0 and rtf < 0.01 else '') + (' !!' if rates['clock'] <= 0 else ''),
             f'camera {rates["frame"]:.1f} Hz{flag("frame")}', f'depth {rates["depth"]:.1f} Hz{flag("depth")}',
             f'odom {rates["odom"]:.0f} Hz{flag("odom")}', f'yolo {yolo_ms:.0f} ms', f'cars {cars}', f'CFV {cfv_state}', mission]
    if pose is not None:
        parts.append(f'pose x={pose[0]:.2f} y={pose[1]:.2f} yaw={math.degrees(pose[2]):.0f}deg')
    return f'[{clock}] ' + ' | '.join(parts)


def default_show():
    """A window is the default when the session has a display."""
    return bool(os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY'))


class FindRearNode(Node):
    live = None                                                   # v16: PlateViewer (live number identification), set by main()

    def __init__(self, a, mission, P):
        super().__init__('j_rear_test_16')
        if a.sim_time:
            self.set_parameters([Parameter('use_sim_time', value=True)])
        self.a, self.mission, self.P = a, mission, P
        ns = a.ns.rstrip('/')
        self.pub_img = self.create_publisher(Image, '/live/annotated_image', 1)
        self.pub_img2 = self.create_publisher(Image, '/yolo/annotated_image', 1)           # the same picture under the name the yolo viewer uses: either one works in rqt_image_view
        self.pub_cmd = self.create_publisher(TwistStamped, ns + '/platform/cmd_vel', 1)
        self.create_subscription(Image, a.color_topic or ns + '/sensors/camera_0/color/image', self.on_color, qos_profile_sensor_data)
        self.create_subscription(Image, a.depth_topic or ns + '/sensors/camera_0/depth/image', self.on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, a.info_topic or ns + '/sensors/camera_0/color/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Odometry, a.odom_topic or ns + '/platform/odom', self.on_odom, 10)
        self.create_subscription(Clock, '/clock', self.on_clock, 10)
        self.pending, self.depth, self.depth_wall, self.latest = None, None, 0.0, None
        self.cnt = dict(frame=0, depth=0, clock=0, odom=0)
        self.sim_t, self.pose, self.snap_t = None, None, 0.0
        self.prev = (time.monotonic(), dict(self.cnt), None)
        self.stop = threading.Event()
        self.t_warn = time.monotonic()
        self.create_timer(0.05, self.control)
        self.create_timer(max(1.0, a.status_every), self.status)
        if a.explore == 'grid':
            latched_g = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.pub_sgrid = self.create_publisher(OccupancyGrid, '/search/grid', latched_g)
            self.pub_strace = self.create_publisher(RosPath, '/search/trace', 1)
            self.pub_sroute = self.create_publisher(RosPath, '/search/route', 1)
            self.create_timer(1.0, self.publish_search)
        if a.rviz:
            latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)        # RViz may start later
            self.pub_map = self.create_publisher(OccupancyGrid, '/explore/map', latched)
            self.pub_mark = self.create_publisher(MarkerArray, '/explore/markers', 1)
            self.pub_path = self.create_publisher(RosPath, '/explore/path', 1)
            self.viz_n = 0
            self.create_timer(1.0, self.publish_viz)
        threading.Thread(target=self.loop, daemon=True).start()

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def publish_search(self):
        """The grid search for MATLAB / RViz.  Topics: /search/grid (OccupancyGrid, one cell = one grid cell: 0 not visited, 40 current target, 70 visited,
        100 blocked / unreachable, -1 outside the search circle), /search/trace (nav_msgs/Path: where the robot drove), /search/route (Path: the cell centres
        still to visit, in order).  Files for MATLAB (--search-out): grid.csv axes.csv trace.csv route.csv status.csv state.txt.  Once a second."""
        v = self.mission.search_snapshot()
        if v is None:
            return
        if self.a.search_out:
            try:
                search_files(v, self.a.search_out)
            except OSError as exc:
                print(f'could not write the search files to {self.a.search_out}: {exc!r}', flush=True)
                self.a.search_out = ''
        stamp, fid = self.get_clock().now().to_msg(), self.a.map_frame
        g = OccupancyGrid()
        g.header.stamp, g.header.frame_id = stamp, fid
        g.info.resolution, g.info.width, g.info.height = float(v['cell']), int(v['n']), int(v['n'])
        g.info.origin.position.x, g.info.origin.position.y, g.info.origin.orientation.w = float(v['x0']), float(v['y0']), 1.0
        lut = np.array([0, 40, 70, 100, -1], np.int8)                    # GridSearch states -> occupancy values
        g.data = lut[v['state']].ravel().tolist()
        self.pub_sgrid.publish(g)

        def path(points, limit=2000):
            pm = RosPath()
            pm.header.stamp, pm.header.frame_id = stamp, fid
            step = max(1, len(points) // limit)
            for px, py in points[::step]:
                ps = PoseStamped()
                ps.header = pm.header
                ps.pose.position.x, ps.pose.position.y, ps.pose.orientation.w = float(px), float(py), 1.0
                pm.poses.append(ps)
            return pm
        self.pub_strace.publish(path([(x, y) for _, x, y, _ in v['trace']]))
        self.pub_sroute.publish(path(v['route']))

    def publish_viz(self):
        """RViz: /explore/map (explored map: unknown / looked-at free / obstacle), /explore/markers (frontiers, goal, path, where the robot has been and
        looked round, the car), /explore/path.  Once a second; the map every second time."""
        v = self.mission.viz_snapshot()
        if v is None:
            return
        stamp, fid = self.get_clock().now().to_msg(), self.a.map_frame
        self.viz_n += 1
        if self.viz_n % 2 == 1 or self.mission.finished:
            o = v['occ']
            m = OccupancyGrid()
            m.header.stamp, m.header.frame_id = stamp, fid
            m.info.resolution, m.info.height, m.info.width = float(o['res']), int(o['data'].shape[0]), int(o['data'].shape[1])
            m.info.origin.position.x, m.info.origin.position.y, m.info.origin.orientation.w = float(o['ox']), float(o['oy']), 1.0
            m.data = o['data'].ravel().tolist()
            self.pub_map.publish(m)
        kinds = dict(points=Marker.POINTS, spheres=Marker.SPHERE_LIST, line=Marker.LINE_STRIP, lines=Marker.LINE_LIST, sphere=Marker.SPHERE, cube=Marker.CUBE,
                     arrow=Marker.ARROW, text=Marker.TEXT_VIEW_FACING)
        arr = MarkerArray()
        for k, it in enumerate(viz_items(v, self.a.scout_skip_r if self.a.scout_skip_r > 0 else 1.5)):
            mk = Marker()
            mk.header.stamp, mk.header.frame_id = stamp, fid
            keep = bool(it.get('keep'))
            mk.ns, mk.id, mk.type, mk.action = it['ns'], 0 if keep else k, kinds[it['kind']], Marker.ADD
            if not keep:
                mk.lifetime.sec = 3                                      # a marker that is no longer published disappears by itself; the car box (keep) stays
            mk.pose.orientation.w = 1.0
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = (float(c) for c in it['rgba'])
            mk.scale.x, mk.scale.y, mk.scale.z = (float(c) for c in it['scale'])
            z = float(it.get('z', 0.05))
            if it['kind'] in ('sphere', 'cube', 'text'):
                mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = float(it['points'][0][0]), float(it['points'][0][1]), z
                if it['kind'] == 'cube':
                    mk.pose.orientation.z, mk.pose.orientation.w = math.sin(it['yaw'] / 2.0), math.cos(it['yaw'] / 2.0)
                if it['kind'] == 'text':
                    mk.text = it['text']
            else:
                mk.points = [Point(x=float(px), y=float(py), z=z) for px, py in it['points']]
            arr.markers.append(mk)
        self.pub_mark.publish(arr)
        if v['path']:
            pm = RosPath()
            pm.header.stamp, pm.header.frame_id = stamp, fid
            for px, py in [v['pose'][:2]] + list(v['path']):
                ps = PoseStamped()
                ps.header = pm.header
                ps.pose.position.x, ps.pose.position.y, ps.pose.orientation.w = float(px), float(py), 1.0
                pm.poses.append(ps)
            self.pub_path.publish(pm)

    def on_info(self, m):
        self.mission.on_info(m.k, m.width, m.height)

    def on_clock(self, m):
        self.cnt['clock'] += 1
        self.sim_t = m.clock.sec + m.clock.nanosec * 1e-9

    def status(self):
        """The health line (read-only): stream rates, sim speed, vision, the mission state and the pose."""
        now = time.monotonic()
        t0, c0, s0 = self.prev
        dt = max(1e-3, now - t0)
        rates = {k: (self.cnt[k] - c0[k]) / dt for k in self.cnt}
        rtf = ((self.sim_t - s0) / dt) if (s0 is not None and self.sim_t is not None) else 0.0
        self.prev = (now, dict(self.cnt), self.sim_t)
        cfv = 'on' if getattr(self.P, 'cfv', None) is not None else ('loads on the first match' if getattr(self.P, 'cfv_loader', None) is not None else 'off')
        print(status_text(time.strftime('%H:%M:%S'), rtf, rates, self.P.infer_ms, len(self.P.tracker.tracks), cfv, self.pose, self.mission.status()), flush=True)

    def on_odom(self, m):
        self.cnt['odom'] += 1
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)
        self.mission.on_odom(self.now(), m.pose.pose.position.x, m.pose.pose.position.y, yaw, m.twist.twist.linear.x, m.twist.twist.angular.z)

    def on_depth(self, m):
        d = decode_depth(m)
        if d is not None:
            self.depth, self.depth_wall = d, time.monotonic()
            self.cnt['depth'] += 1
            self.mission.on_depth(self.now(), d)

    def on_color(self, m):
        self.pending = m                         # only the newest frame is kept: the worker never falls behind

    def send(self, v, w):
        if not rclpy.ok():
            return
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = float(v) if self.a.execute else 0.0
        msg.twist.angular.z = float(w) if self.a.execute else 0.0
        try:
            self.pub_cmd.publish(msg)
        except Exception:                        # noqa: BLE001
            if rclpy.ok():
                raise

    def control(self):
        t = self.now()
        if t <= 0.0:                             # no /clock yet
            self.send(0.0, 0.0)
            return
        try:
            v, w = self.mission.tick(t)
        except Exception as exc:                 # noqa: BLE001 - never leave the robot driving
            print(f'[mission] error {exc!r}: stopped')
            self.mission.finish('ERROR', reason=repr(exc))
            v = w = 0.0
        self.send(v, w)

    def loop(self):
        while not self.stop.is_set():
            m, self.pending = self.pending, None
            if m is None:
                time.sleep(0.005)
                continue
            try:
                self.process(m)
            except Exception as exc:             # noqa: BLE001 - keep the node alive
                import traceback
                print(f'[frame] error: {exc!r}')
                traceback.print_exc()

    def process(self, m):
        a, ms = self.a, self.mission
        bgr = decode_image(m)
        self.cnt['frame'] += 1
        depth = self.depth if (self.depth is not None and time.monotonic() - self.depth_wall < a.depth_age) else None
        tracks = self.P.process(bgr, depth, ms.want_match)
        ms.on_frame(self.now(), bgr, tracks)
        if self.live is not None and self.P.plate is not None and self.P.plate.det_ready():          # never wait for the model load in the frame thread
            self.live.ocr_on = self.P.plate.ocr_ready()
            self.live.update(bgr)                                   # v16: live plate detection (the OCR runs in its own thread)
        if self.n_warn(depth):
            print('[live] no (fresh) depth image: distances show "-- m". Check --depth-topic.')
        if not (a.show or a.snapshot or self.n_viewers() > 0):
            return
        tid = ms.obs.id if (ms.obs is not None and ms.state in Mission.WATCHING + ('ONESHOT', 'DEPTH', 'PLAN', 'NAV', 'CHECK')) else None
        status = f'{ms.status()} | OpenVINO {self.P.det.device_name} yolo {self.P.infer_ms:.0f} ms {self.P.fps:.1f} fps | cars {len(tracks)}' \
                 + ('' if depth is not None else ' | NO DEPTH')
        out = draw(bgr, tracks, self.P.types, status, ms.lines[:3], tid, ms.orient)
        if self.live is not None:
            self.live.overlay(out)                                  # v16: every plate in the picture with the number read so far, the crop inset, the bar
        draw_plate(out, ms, live=self.live is not None)
        self.latest = out
        if a.snapshot and time.monotonic() - self.snap_t >= 1.0:
            self.snap_t = time.monotonic()
            try:
                Path(a.snapshot).parent.mkdir(parents=True, exist_ok=True)
                cv2.imwrite(a.snapshot, out)
            except Exception as exc:                          # noqa: BLE001
                print(f'[view] could not write {a.snapshot}: {exc!r}')
                a.snapshot = ''
        msg = Image()
        msg.header = m.header
        msg.height, msg.width, msg.encoding, msg.is_bigendian = out.shape[0], out.shape[1], 'bgr8', 0
        msg.step = out.shape[1] * 3
        msg.data = out.tobytes()
        self.pub_img.publish(msg)
        self.pub_img2.publish(msg)

    def n_viewers(self):
        """How many subscribers (rqt_image_view ...) watch the annotated picture."""
        return self.pub_img.get_subscription_count() + self.pub_img2.get_subscription_count()

    def n_warn(self, depth):
        if depth is None and time.monotonic() - self.t_warn > 10:
            self.t_warn = time.monotonic()
            return True
        return False


def view_hold_s(a, mission, viewers):
    """How long the node stays up after the run has ended, so the last picture (the plate text in its green box, the best view) can still be looked at:
    a window or an rqt_image_view that is watching keeps it up (plate: --plate-show-s, else 10 s); nobody watching: 3 s."""
    watching = bool(a.show or viewers > 0)
    if watching and mission.result and mission.result.get('plate'):
        return a.plate_show_s
    return 10.0 if viewers > 0 else 3.0


def run_ros(a):
    if rclpy is None:
        sys.exit('rclpy not found: source /opt/ros/jazzy/setup.bash first (or use --selftest)')
    try:
        import openvino  # noqa: F401
    except ImportError:
        sys.exit('openvino is not installed: pip install openvino')
    spec = ColourSpec(a.colour, a.colour_sens, a.colour_tol)
    car_type = resolve_type(a.car_type)
    a.colour_names = spec.names
    a.car_type = car_type
    print(f'target: colour {"/".join(spec.names) or "any"} | car type {car_type or "any"} | '
          f'{"EXECUTE" if a.execute else "PREVIEW (the robot will not move)"}', flush=True)
    xml = ensure_ir(a.weights, a.imgsz)
    det = OVYolo(xml, a.device, [c.strip() for c in a.classes.split(',') if c.strip()], a.conf, a.iou, threads=a.threads, precision=a.precision)
    typer = None
    if not a.no_type:
        try:
            typer = CarType(a.device, a.clip_model, a.clip_pretrained)
        except Exception as exc:                 # noqa: BLE001
            print(f'[type] car types DISABLED: {exc}')
    P = Vision(a, det, typer, None, spec, car_type)
    P.cfv_loader = lambda: load_cfv(backend=a.cfv_backend)
    if a.cfv_preload == 'now':
        P.preload_cfv(background=False)
    elif a.cfv_preload == 'background':
        P.preload_cfv(background=True)
    if a.plate:
        missing = plate_packages_missing(a)
        if missing:
            print(f'[plate] ############ THE PLATE STEP IS OFF: {", ".join(missing)} not installed ############\n'
                  + ('[plate] pip install open-image-models==0.6.0 onnxruntime fast-plate-ocr   (then run again)' if a.plate_ocr == 'fast' else '[plate] pip install open-image-models==0.6.0 onnxruntime "transformers>=5.4,<6" huggingface_hub   (then run again)'), flush=True)
            a.plate = False
        else:
            P.plate = PlateEngine(a, log=lambda s: print(s, flush=True))
            print(f'[plate] number plate: detector {a.plate_det_model} + OCR {a.plate_fast_model if a.plate_ocr == "fast" else a.plate_ocr_model} (start: {a.plate_start}, models: {a.plate_preload}'
                  + (', offline' if a.plate_offline else '') + ')', flush=True)
            if a.plate_preload == 'now':
                print('[plate] preparing the plate models BEFORE the robot starts (the first run downloads the OCR model, about 2 GB) ...', flush=True)
                P.plate.preload(ocr=True, background=False)
                if P.plate.det_failed or P.plate.ocr_failed:
                    print('[plate] ############ THE PLATE STEP IS OFF ############\n'
                          f'[plate] detector: {P.plate.det_failed or "ok"}\n[plate] OCR: {P.plate.ocr_failed or "ok"}\n'
                          '[plate] fix it (pip install -r requirements.txt, internet for the first download, enough memory) and run again; the robot runs WITHOUT reading plates.', flush=True)
                    a.plate, P.plate = False, None
                else:
                    print('[plate] plate detector and OCR model are loaded and ready.', flush=True)
    mission = Mission(a, P, log=lambda s: print(s, flush=True))
    P.on_colour = mission.colour_hint
    rclpy.init()
    node = FindRearNode(a, mission, P)
    node.live = None
    if a.plate and a.plate_live and P.plate is not None:
        node.live = PlateViewer(P.plate, confirm=a.plate_live_confirm, min_px=a.plate_min_px, period=a.plate_live_period, min_chars=a.plate_min_chars, pad=a.plate_pad,
                                save_dir=a.plate_live_dir, log=lambda s: print(s, flush=True))
        node.live.ocr_on = False                                     # switched on by the frame loop as soon as the OCR model is loaded
        P.plate.preload(ocr=True, background=True)                  # the models load in the background (idempotent)
        print(f'[plate] LIVE number identification is ON: every plate in the picture is read all the time (boxes, number and crop in the camera picture); '
              f'--no-plate-live switches it off', flush=True)
    if a.rviz:
        if a.explore == 'grid':
            print(f'grid search: topics /search/grid /search/trace /search/route' + (f' | files for MATLAB in {a.search_out} (view_search.m)' if a.search_out else ''), flush=True)
        print(f'RViz: rviz2 -d {Path(__file__).resolve().with_name("jackal_explore.rviz")}   (topics /explore/map, /explore/markers, /explore/path in frame {a.map_frame})', flush=True)
    print('running - Ctrl+C' + (' or q in the window' if a.show else '') + ' stops.  View: ' + ('window | ' if a.show else '') + 'topics /live/annotated_image and /yolo/annotated_image (rqt_image_view)'
          + (f' | file {a.snapshot} (rewritten every second)' if a.snapshot else ''), flush=True)
    try:
        while rclpy.ok() and not (mission.finished and time.monotonic() - getattr(mission, 'done_wall', time.monotonic())
                              > view_hold_s(a, mission, node.n_viewers())):
            if mission.finished and not hasattr(mission, 'done_wall'):
                mission.done_wall = time.monotonic()
            rclpy.spin_once(node, timeout_sec=0.02)
            if a.show and node.latest is not None:
                try:
                    cv2.imshow('j_rear_test_16', node.latest)
                    if cv2.waitKey(1) & 0xFF == ord('q'):
                        break
                except cv2.error as exc:                      # an OpenCV build without GUI support, or no display
                    a.show = False
                    print(f'[view] the window cannot open here ({str(exc).strip().splitlines()[-1][:120]}).  Use: ros2 run rqt_image_view '
                          f'rqt_image_view /live/annotated_image' + (f'  or open {a.snapshot}' if a.snapshot else ''), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop.set()
        if getattr(node, 'live', None) is not None:
            node.live.stop()
        for _ in range(5):
            node.send(0.0, 0.0)
            time.sleep(0.05)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if a.show:
            try:
                cv2.destroyAllWindows()
            except cv2.error:
                pass
    if getattr(mission, 'best_bgr', None) is not None and getattr(a, 'best_view_image', ''):
        try:
            Path(a.best_view_image).parent.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(a.best_view_image, mission.best_bgr)
            print(f'best view saved: {a.best_view_image}', flush=True)
        except Exception as exc:                          # noqa: BLE001
            print(f'could not write {a.best_view_image}: {exc!r}')
    print('RESULT:', mission.result or 'stopped before a result', flush=True)


# =====================================================================================================================
# self test (no ROS, no weights, no robot)
# =====================================================================================================================
def selftest():
    assert clean_plate(' abc-12 34\n') == 'ABC1234' and vote_plate(['ABC1234', 'ABC 1234', 'A8C1234'])[:2] == ('ABC1234', 2 / 3) and vote_plate(['x', ''])[0] is None
    import openvino as ov
    from openvino import opset13 as ops
    # 1. YOLO letterbox / decode / NMS on a fake OpenVINO model
    H, W, N, NC = 480, 640, 6300, 80
    raw = np.zeros((1, 4 + NC, N), np.float32)
    for i, (cx, cy, w, h, cls, sc) in enumerate([(320, 240, 100, 60, 2, 0.9), (322, 242, 104, 62, 2, 0.8), (100, 100, 50, 40, 7, 0.6),
                                                  (500, 400, 50, 50, 0, 0.95), (400, 150, 40, 40, 2, 0.1)]):
        raw[0, :4, i] = (cx, cy, w, h)
        raw[0, 4 + cls, i] = sc
    inp = ops.parameter([1, 3, H, W], np.float32, name='images')
    zero = ops.multiply(ops.reduce_sum(inp, ops.constant(np.array([0, 1, 2, 3], np.int64)), False), ops.constant(np.float32(0.0)))
    cm = ov.Core().compile_model(ov.Model([ops.add(ops.constant(raw), zero)], [inp], 'fake_yolo'), 'CPU')
    det = OVYolo(None, 'CPU', ['car', 'truck'], 0.35, compiled=cm)
    res = det.detect(np.zeros((480, 640, 3), np.uint8))
    assert len(res) == 2, res
    car = next(r for r in res if r[5] == 2)
    assert abs(car[0] - 270) < 2 and abs(car[1] - 210) < 2 and abs(car[2] - 370) < 2 and abs(car[3] - 270) < 2, car
    res = det.detect(np.zeros((720, 1280, 3), np.uint8))                                  # a 16:9 camera: scale 0.5, pad y 60
    assert len(res) == 2 and abs(next(r for r in res if r[5] == 2)[0] - 540) < 3
    assert parse_size('640') == (640, 640) and parse_size('480x640') == (480, 640)
    # 2. colour: a yellow car on a grey wall, red must not match
    frame = np.full((240, 320, 3), 120, np.uint8)
    frame[85:135, 110:210] = (0, 214, 255)
    frame[120:135, 120:140] = (20, 20, 20)
    crop = frame[85:135, 110:210]
    assert ColourSpec('yellow').ratio(crop) >= 1.0 and ColourSpec('gold').ratio(crop) >= 1.0
    assert ColourSpec('red').ratio(crop) < 1.0 and ColourSpec('blue').ratio(crop) < 1.0 and ColourSpec('').ratio(crop) == 0.0
    assert name_colour(crop)[0][0] == 'yellow'
    assert resolve_colour('amber') == ['yellow', 'orange'] and resolve_type('SUV') == 'suv' and resolve_type('saloon') == 'sedan'
    # 3. tracker: one frame is enough, ids stay
    tk = Tracker(conf_new=0.4, confirm=1)
    v = tk.update([(10, 10, 90, 60, .55, 2)])
    assert len(v) == 1 and v[0].fresh and tk.update([(12, 11, 92, 61, .50, 2)])[0].id == v[0].id
    assert tk.update([(300, 10, 380, 60, .30, 2)]) == []                                  # weak and new: never shown
    # 4. CFV mapping (user calibration): mirror right -> rear on image LEFT, mirror left -> RIGHT
    assert interpret_view(1, FLIP_INDEX[1], .9, .9, .7)[2] == 'left' and interpret_view(7, FLIP_INDEX[7], .9, .9, .7)[2] == 'right'
    assert interpret_view(0, 0, .9, .9, .7)[2] is None and interpret_view(1, 3, .9, .9, .7)[2] is None and interpret_view(1, 7, .5, .9, .7)[2] is None
    # 5. A*: around the car to a goal 1 m behind its rear, never through the inflated box, and around a wall seen by the depth camera
    car_ = Car(5.0, 0.0, math.pi, 4.5)                                                    # rear points to -x
    goal, bumper = rear_goal(car_, 1.0)
    start = (5.0, -4.0)
    path = plan_astar(start, goal[:2], car_)
    chain = [start] + path
    for p, q in zip(chain[:-1], chain[1:]):
        assert straight_path_clear(p, q, car_), (p, q)
    assert math.hypot(path[-1][0] - goal[0], path[-1][1] - goal[1]) < 1e-6
    grid = ObstacleGrid()
    depth = np.full((120, 160), np.nan, np.float32)
    depth[:, 60:100] = 3.0                                                                # a wall 3 m ahead
    for _ in range(3):
        grid.add(depth, (84., 84., 80., 60.), (0.0, 0.0, 0.0))
    assert grid.blocked(3.2, 0.0) and not grid.blocked(1.0, 0.0) and not grid.blocked(3.2, 6.0)
    print('selftest PASSED (OpenVINO %s): YOLO letterbox/decode/NMS, colour, tracker, CFV mapping, A*, obstacle map' % ov.__version__)


def build_parser():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = p.add_argument_group('what to find')
    g.add_argument('--colour', '--color', dest='colour', default='yellow', help="the car's colour: yellow, red, 'dark blue', gold, amber, 'yellow,orange' ... ('' = any)")
    g.add_argument('--car-type', default='', help="sedan, suv, coupe, hatchback, 'pickup truck', van, taxi ... ('' = any)")
    g.add_argument('--colour-sens', default='normal', choices=sorted(SENS), help='strict / normal / any (a little patch of the colour is enough)')
    g.add_argument('--colour-tol', type=float, default=1.0, help='widens (>1) or narrows (<1) every colour band')
    g.add_argument('--type-min', type=float, default=0.25, help='the car type matches if it is the best CLIP guess OR its probability is at least this')
    g = p.add_argument_group('robot / topics')
    g.add_argument('--ns', default='/j100_0000')
    g.add_argument('--execute', action='store_true', help='MOVE the robot (without it: preview only, nothing is published)')
    g.add_argument('--speed', type=float, default=0.5, help='max forward speed, m/s')
    g.add_argument('--scout-speed', type=float, default=0.25, help='360 deg turn speed, rad/s (halved while a car box is in view)')
    g.add_argument('--color-topic', default='')
    g.add_argument('--depth-topic', default='')
    g.add_argument('--info-topic', default='')
    g.add_argument('--odom-topic', default='')
    g.add_argument('--hfov-deg', type=float, default=0.0, help='camera horizontal FOV if no CameraInfo arrives (Jackal sim: 87)')
    g.add_argument('--no-sim-time', dest='sim_time', action='store_false')
    g = p.add_argument_group('search')
    g.add_argument('--move-m', type=float, default=6.0, help='straight drive between the two scouts')
    g.add_argument('--find-only', action='store_true',
                   help='locate only: stop at the first matching frame and report the car (range, bearing, odom x y); no orientation, no path to the rear')
    g.add_argument('--no-side', dest='side', action='store_false',
                   help='with --find-only: skip the CFV step (which side the car faces / where its rear is)')
    g.add_argument('--no-side-first', dest='side_first', action='store_false',
                   help='with --find-only: do not run CFV on the frame that completes the colour lock (only on the best view at the end)')
    g.add_argument('--side-tries', type=int, default=3, help='with --find-only: frames CFV may use to name the rear side before reporting without it')
    g.add_argument('--avoid-dist', type=float, default=1.4,
                   help='depth-camera obstacle avoidance on search drives: slow down and steer round anything closer than this straight ahead (m, 0 = off; '
                        'the hard stop at --stop-dist stays)')
    g.add_argument('--no-best-view', dest='best_view', action='store_false',
                   help='with --find-only: report the first sighting, do not drive to a better viewpoint')
    g.add_argument('--view-gain', type=float, default=0.75,
                   help='with --find-only: a view this good (0..1: the whole car in the picture and seen from the side) is accepted at once; '
                        'otherwise next best view moves the robot to a better one (up to --max-views)')
    g.add_argument('--look-frames', type=int, default=2, help='with --find-only: frames scored at each viewpoint')
    g.add_argument('--best-view-image', default=str(Path.home() / 'jackal_sim/best_view.jpg'), help="JPEG of the best view ('' = off)")
    g.add_argument('--find-frames', type=int, default=3,
                   help='with --find-only: the same car must match the colour in this many frames (the robot stands still for them); 1 = a single frame')
    g.add_argument('--area-radius', type=float, default=0.0,
                   help='local search: explore frontiers only within this many metres of where the search started (0 = no limit); '
                        'NOT_FOUND when the area is explored')
    g.add_argument('--max-scouts', type=int, default=None,
                   help='scouts (exploration legs) before giving up; default 8 with the 360 deg look-round, 30 with --no-scout-turn')
    g.add_argument('--no-scout-turn', dest='scout_turn', action='store_false',
                   help='continuous frontier exploration: pick a frontier, drive there, pick the next one - no 360 deg turn between legs '
                        '(the camera still looks for the car all the time and the car is handled as soon as it shows up)')
    g.add_argument('--explore', choices=('grid', 'frontier', 'random', 'linear'), default='grid',
                   help='where to go after a scout that found no matching car: grid = a basic grid search (lawnmower over --grid-half / --grid-cell, '
                        'one look-round per cell); frontier = edge of the known map (falls back to random, then straight); '
                        'random = a random reachable spot in the known map; linear = --move-m straight ahead (the old behaviour; use with --max-scouts 2)')
    g.add_argument('--explore-step', type=float, default=4.0, help='preferred length of one exploration drive (m)')
    g.add_argument('--grid-cell', type=float, default=5.0, help='grid search: cell size (m); about the distance the camera recognises a car from')
    g.add_argument('--grid-half', type=float, default=15.0, help='grid search: half side of the square searched round the start (m); --area-radius (circle) overrides it')
    g.add_argument('--cover-r', type=float, default=0.0, help='grid search: a look-round marks the cells whose centre is within this many m (0 = 0.75 cell: its own cell)')
    g.add_argument('--search-out', default=str(Path.home() / 'jackal_sim/search'),
                   help="grid search: folder for the CSV files MATLAB reads (grid, axes, trace, route, status; rewritten every second) ('' = off)")
    g.add_argument('--allow-revisit', dest='revisit', action='store_true',
                   help='when no uncovered frontier is left, wander on (random goals / straight legs) instead of ending with NOT_FOUND; default: never go over covered ground again')
    g.add_argument('--scout-skip-r', type=float, default=1.5,
                   help='no second 360 deg look-round within this many metres of an earlier one, when under 4 m2 of floor within 5 m is still unseen (0 = always look round)')
    g.add_argument('--min-gain', type=float, default=1.5,
                   help='a frontier is only worth a drive when at least this many m2 of floor within 3 m of it is still unseen (0 = any frontier)')
    g.add_argument('--no-rviz', dest='rviz', action='store_false', help='do not publish the exploration map / frontiers / path for RViz')
    g.add_argument('--map-frame', default='odom', help='frame_id of the RViz topics (the odom frame the robot works in)')
    g.add_argument('--explore-min', type=float, default=2.0, help='no exploration goal closer than this (m)')
    g.add_argument('--max-explore-s', type=float, default=1800.0, help='give up (NOT_FOUND) after this many seconds of searching (robot clock)')
    g.add_argument('--explore-seed', type=int, default=None, help='seed for the random choices (default: different every run)')
    g.add_argument('--no-detect-moving', dest='detect_moving', action='store_false', help='look for the car only during the 360 deg turns')
    g.add_argument('--stop-dist', type=float, default=0.40, help='stop when the depth camera sees something closer than this straight ahead (0 = off)')
    g = p.add_argument_group('reaching the car')
    g.add_argument('--no-oneshot', dest='oneshot', action='store_false', help='old flow: centre, approach and verify BEFORE the CFV test (default: CFV + depth on the frame that matched)')
    g.add_argument('--no-keep-box', dest='keep_box', action='store_false', help='v7: the car box is kept where the CFV + depth fix put it (RViz /car/box, no re-estimate while driving); this lets the closer views move it again')
    g.add_argument('--no-refine', dest='refine', action='store_false', help='keep the first one-frame car pose (default: re-estimate it from the closer views while driving)')
    g.add_argument('--depth-age', type=float, default=1.0, help='a depth image older than this (s) is not used for ranges')
    g.add_argument('--oneshot-range', type=float, default=9.0, help='one-frame mode only when the matching car is at most this far (m); farther cars are approached first')
    g.add_argument('--look-dist', type=float, default=5.0, help='drive up to this distance from the car before the CFV test')
    g.add_argument('--back-max', type=float, default=2.0, help='reverse at most this far if the car does not fit the picture')
    g.add_argument('--verify-frames', type=int, default=5, help='still frames that must agree on colour + type')
    g.add_argument('--verify-frac', type=float, default=0.6)
    g.add_argument('--cfv-confidence', type=float, default=0.40, help='share of the CFV probability the leading rear side needs (a single view need not be confident)')
    g.add_argument('--cfv-backend', choices=('openvino', 'torch'), default='torch', help='torch (default, least memory) or openvino (converted at load and checked against torch; needs ~2 GB extra while converting)')
    g.add_argument('--cfv-preload', choices=['background', 'now', 'off'], default='background',
                   help='when the CFV network is loaded: in a background thread right after start (default, the lock-in never waits for it), '
                        'before the robot starts (now), or only when the first car matches (off)')
    g.add_argument('--hold-s', type=float, default=1.0,
                   help='the robot stops the moment a car matches the COLOUR (before CLIP / CFV have looked at the frame) and waits at most this long '
                        'for the type answer; 0 = off')
    g.add_argument('--cfv-margin', type=float, default=0.15, help='the leading rear side must beat the other side by this much')
    g.add_argument('--require-full', action='store_true', help='old behaviour: wait for / back off until the whole car is inside the picture (default: a partly visible car is used)')
    g.add_argument('--confirm-frames', type=int, default=2, help='consecutive CFV tests that must give the same rear side')
    g.add_argument('--orient-tries', type=int, default=4,
                   help='after the colour + type lock the robot STOPS and runs CFV on up to this many matching frames; the first frame that names the rear '
                        'side is used for the pose and the plan (then next best view, or the staged approach with --no-nbv)')
    g.add_argument('--cfv-tries', type=int, default=5, help='CFV tests before a side-step')
    g.add_argument('--no-nbv', dest='nbv', action='store_false', help='old behaviour: blind side-steps instead of the next best view')
    g.add_argument('--max-views', type=int, default=3, help='new viewpoints (next best view) tried when the car is cut by the picture edge, head-on / tail-on, or CFV is unsure')
    g.add_argument('--max-repos', type=int, default=2, help='side-steps when the car is seen head-on / tail-on (only with --no-nbv)')
    g.add_argument('--sidestep', type=float, default=2.0, help='side-step length (at least 0.4 x the distance to the car)')
    g.add_argument('--depth-frames', type=int, default=3)
    g.add_argument('--depth-timeout', type=float, default=6.0)
    g.add_argument('--rear-clearance', type=float, default=1.0, help='rear bumper -> robot centre at the goal (m)')
    g.add_argument('--no-rear-check', dest='rear_check', action='store_false',
                   help='go straight to the rear point from the first CFV answer (default: first to --check-dist behind the chosen end, where CFV must say REAR, not FRONT)')
    g.add_argument('--check-dist', type=float, default=3.0, help='rear check: distance behind the chosen end (m) the robot looks at it from; the whole end is in the picture')
    g.add_argument('--check-frames', type=int, default=5, help='rear check: CFV frames averaged (up to 3 more while the answer is still unclear)')
    g.add_argument('--no-plate-cue', dest='plate_cue', action='store_false', help='rear check: do not use a number plate seen on the end as a sign that it is the rear')
    g.add_argument('--check-margin', type=float, default=0.2, help='rear check: rear (or front) probability must lead the other by this much')
    g.add_argument('--no-plate', dest='plate', action='store_false', help='v9: skip the number plate check (default: once CFV has given the orientation and the rear is reached, '
                   'the plate is detected and read, locally)')
    g.add_argument('--plate-start', choices=['always', 'colour', 'rear'], default='always',
                   help='v11: always (default) = the plate view is on from the first frame (every plate is boxed in the annotated picture); the text is read only on a car of the asked '
                        'colour AND type, as with colour; v10: colour = the plate text identification (OCR) is switched on the moment OpenVINO has recognised a car of the asked colour AND type (read in the background '
                        'while the robot drives, plates on that car only); rear = only at the rear (v9)')
    g.add_argument('--no-plate-stop', dest='plate_stop', action='store_false',
                   help='v10: do NOT stop when the plate text is identified on the way (default: the robot stops the moment the text is identified, the run ends as PLATE_READ and '
                        'the text with its box stays in the camera picture)')
    g.add_argument('--plate-confirm', type=int, default=1, help='plate: how many reads must give the same text before it counts as identified (1 = the first valid read; 2 is safer)')
    g.add_argument('--plate-show-s', type=float, default=30.0, help='plate with --show: keep the window (robot stopped) this long after the text is identified (s)')
    g.add_argument('--plate-period', type=float, default=0.5, help='plate while driving: at most one detection per this many seconds')
    g.add_argument('--plate-min-px', type=int, default=40, help='plate while driving: a crop narrower than this is not read')
    g.add_argument('--plate-frames', type=int, default=6, help='plate: frames the detector looks at before the best crops are read')
    g.add_argument('--plate-look-s', type=float, default=15.0, help='plate: longest time of the look (s), counted from the moment the detector is loaded')
    g.add_argument('--plate-reads', type=int, default=3, help='plate: OCR reads of the best crops (it stops as soon as two reads agree)')
    g.add_argument('--plate-scope', choices=['any', 'car'], default='any',
                   help='v12: any (default) = ANY plate in the picture is boxed, stops the robot and is read; car = only a plate on a car of the asked colour AND type (v11)')
    g.add_argument('--plate-holds', type=int, default=3, help='plate: at most this many stops per run for a plate that could not be read in --plate-try-s')
    g.add_argument('--plate-rehold-m', type=float, default=1.5, help='plate: after a stop that could not read the plate, drive this far before stopping for another one')
    g.add_argument('--plate-try-s', type=float, default=5.0, help='plate: when a plate of the asked car is in the picture the robot stands still for up to this many s to read the '
                   'number; if it cannot, it goes on with the rest of the path (0 = never stop for it, read while driving only)')
    g.add_argument('--no-plate-live', dest='plate_live', action='store_false',
                   help='v16: switch the LIVE number identification off (default on: every plate in the camera picture is detected and read all the time, the number is written on its box '
                        'and the crop the OCR reads is shown in the corner, whatever the mission is doing; it never moves the robot)')
    g.add_argument('--plate-live-period', type=float, default=0.25, help='v16: live plate detection at most every this many s (the OCR runs in its own thread)')
    g.add_argument('--plate-live-confirm', type=int, default=2, help='v16: live: reads that must agree before the plate on the screen turns green (identified)')
    g.add_argument('--plate-live-dir', default=str(Path.home() / 'jackal_sim/plates'), help="v16: live: where the picture is saved when a plate is identified ('' = do not save)")
    g.add_argument('--no-plate-fallback', dest='plate_fallback', action='store_false',
                   help='v15: do NOT try other views / the other end of the car when the plate cannot be read at the rear (v12 behaviour: ARRIVED with plate_status unreadable / not seen)')
    g.add_argument('--no-plate-other-end', dest='plate_other_end', action='store_false',
                   help='v15: try the other views at the rear, but never drive round the car to the opposite end')
    g.add_argument('--plate-first-views', default='here', help="v15: views tried at the FIRST end (where the robot arrives), in order: here (the arrival view), back (a small reverse), close (a close-up); e.g. 'here,back,close'")
    g.add_argument('--plate-views', default='here,back,close', help='v15: the same for the OPPOSITE end the robot goes to when no plate could be read at the first end')
    g.add_argument('--plate-alt-back', type=float, default=0.6, help='v15: the small extra reverse (m) of the view back')
    g.add_argument('--plate-alt-close', type=float, default=0.85, help='v15: the close-up view: rear bumper -> robot centre (m); must stay outside the 0.65 m keep-out of the car')
    g.add_argument('--plate-timeout', type=float, default=240.0, help='plate: whole stage, model loading included (s)')
    g.add_argument('--plate-conf', type=float, default=0.45, help='plate: detector confidence threshold')
    g.add_argument('--plate-pad', type=float, default=0.05, help='plate: margin added round the detected box before the OCR (fraction)')
    g.add_argument('--plate-min-chars', type=int, default=4, help='plate: a read shorter than this is not a plate')
    g.add_argument('--plate-preload', choices=['nav', 'now', 'arrival'], default='now',
                   help='plate: when the models are loaded: now = BEFORE the robot starts (default; the first run downloads the OCR model, the robot waits for it and any load error is shown at once), '
                        'nav = in the background while it drives the last part to the rear (--plate-start rear), arrival = only at the rear (least memory, the robot waits at the rear)')
    g.add_argument('--plate-device', choices=['auto', 'cpu', 'cuda', 'mps'], default='auto', help='plate OCR device (auto: cuda, mps, else cpu)')
    g.add_argument('--plate-dtype', choices=['auto', 'fp32', 'fp16', 'bf16'], default='auto', help='plate OCR weights (auto: fp16 on cuda / mps; on cpu fp32 when 8 GB or more are free, else bf16; bf16 / fp16 halve the memory: about 1.9 GB instead of 3.6 GB)')
    g.add_argument('--plate-threads', type=int, default=0, help='plate OCR: torch CPU threads (0 = torch default)')
    g.add_argument('--plate-providers', default='CPUExecutionProvider', help='plate detector: onnxruntime providers, comma separated (CUDAExecutionProvider on a Jetson / GPU)')
    g.add_argument('--plate-det-model', default='yolo-v9-t-384-license-plate-end2end')
    g.add_argument('--plate-ocr', choices=['fast', 'paddle'], default='fast',
                   help='plate OCR engine: fast = fast-plate-ocr, a 3 MB plate-only ONNX model (default; ~3 ms per read, runs next to Gazebo on a small computer); paddle = PaddleOCR-VL-1.5, a 0.9 B vision-language model (needs about 2-4 GB of free memory)')
    g.add_argument('--plate-enhance', choices=['on', 'off'], default='on', help='plate: stretch the contrast of every crop before the OCR (washed-out / dim plates in the simulator or in poor light)')
    g.add_argument('--plate-fast-model', default='cct-xs-v2-global-model', help='plate: model of --plate-ocr fast (cct-s-v2-global-model is a little bigger / more accurate)')
    g.add_argument('--plate-ocr-model', default='PaddlePaddle/PaddleOCR-VL-1.5')
    g.add_argument('--plate-ocr-dir', default='~/jackal_sim/models/PaddleOCR-VL-1.5',
                   help='plate: the OCR model is kept in this folder: downloaded there the first time (about 2 GB), then loaded from it, offline (empty = use the hub cache)')
    g.add_argument('--plate-offline', action='store_true', help='plate: never contact the internet (the models must be cached by an earlier run)')
    g.add_argument('--plate-image', default='', help='plate: write the best plate crop here')
    g.add_argument('--plate-keep-cfv', action='store_true', help='plate: keep the CFV network in memory at the rear (default: it is released)')
    g.add_argument('--plate-selftest', action='store_true', help='no robot: detector benchmark + OCR smoke test on a synthetic plate (downloads the models on the first run)')
    g.add_argument('--plate-no-ocr', action='store_true', help='--plate-selftest: detector only')
    g.add_argument('--backup-distance', type=float, default=0.5, help='v8: after reaching the rear and aligning, reverse this far (m), then done; 0 = stay where the plan ended')
    g.add_argument('--no-grid', action='store_true', help='plan around the car only (like cv_detection), not around the depth-camera obstacle map')
    g.add_argument('--debug-image', default=str(Path.home() / 'jackal_sim/rear_plan_debug.png'), help="top-down PNG of the plan ('' = off)")
    g.add_argument('--lost-s', type=float, default=3.0)
    g.add_argument('--zone-r', type=float, default=2.5, help='a rejected car blocks this radius (m) from triggering again')
    g.add_argument('--stale-seconds', type=float, default=2.0)
    g = p.add_argument_group('detector (live_car_view.py)')
    g.add_argument('--weights', default=str(Path.home() / 'jackal_sim/yolo11n.pt'), help='.pt (exported to OpenVINO once), an OpenVINO .xml, or its folder')
    g.add_argument('--imgsz', '--ov-imgsz', default='480x640', help='model input HxW for the one-time export (480x640 fits a 4:3 camera; 736x960 sees farther)')
    g.add_argument('--device', '--ov-device', default='AUTO', help='OpenVINO device: AUTO, CPU, GPU, NPU')
    g.add_argument('--classes', default='car', help='comma list from: car, truck, bus, motorcycle')
    g.add_argument('--conf', type=float, default=0.25, help='weakest detection that may continue an existing track')
    g.add_argument('--conf-new', type=float, default=0.40, help='a car is shown once one detection reaches this')
    g.add_argument('--confirm', type=int, default=1, help='... and it has been seen in this many frames (1 = one frame is enough)')
    g.add_argument('--coast', type=float, default=0.3)
    g.add_argument('--smooth', type=float, default=0.7)
    g.add_argument('--colour-period', type=float, default=0.25)
    g.add_argument('--colour-px', type=int, default=96)
    g.add_argument('--precision', default='')
    g.add_argument('--iou', type=float, default=0.5)
    g.add_argument('--threads', type=int, default=0)
    g.add_argument('--min-box', type=float, default=24.0)
    g.add_argument('--margin', type=int, default=2, help='a box is "full" when it is this far from the picture edges (px)')
    g.add_argument('--max-range', type=float, default=15.0)
    g.add_argument('--no-type', action='store_true', help='skip CLIP (colour only)')
    g.add_argument('--type-period', type=float, default=1.0)
    g.add_argument('--type-cache', type=float, default=0.25, help='a CLIP result this young counts for the current frame')
    g.add_argument('--type-min-px', type=int, default=48)
    g.add_argument('--clip-model', default='MobileCLIP2-S0')
    g.add_argument('--clip-pretrained', default='dfndr2b')
    g.add_argument('--show', dest='show', action='store_true', default=default_show(), help='open a window (default: yes when a display is available)')
    g.add_argument('--no-show', dest='show', action='store_false', help='no window (the topic and the snapshot file stay)')
    g.add_argument('--snapshot', default=str(Path.home() / 'jackal_sim/live_annotated.jpg'), help="JPEG of the annotated view, rewritten every second ('' = off)")
    g.add_argument('--status-every', type=float, default=5.0, help='seconds between the health lines')
    g.add_argument('--selftest', action='store_true')
    return p


def rear_main():
    p = build_parser()
    a = p.parse_args()
    if a.plate_selftest:
        sys.exit(plate_selftest(a))
    if a.selftest:
        return selftest()
    bad = [c for c in a.classes.split(',') if c.strip() and c.strip() not in COCO]
    if bad:
        p.error(f'unknown class {bad}: use car, truck, bus, motorcycle')
    try:
        ColourSpec(a.colour, a.colour_sens)
        resolve_type(a.car_type)
    except ValueError as exc:
        p.error(str(exc))
    if not 0 <= a.cfv_confidence <= 1 or a.move_m <= 0 or (a.max_scouts is not None and a.max_scouts < 1):
        p.error('need 0 <= cfv-confidence <= 1, move-m > 0, max-scouts >= 1')
    run_ros(a)



# =====================================================================================================================================================
# PART 2 - the camera viewer (teleop / --source) and the --explore front end (former j_yolo_test_16.py)
# =====================================================================================================================================================
CLASSES = {2: 'car', 3: 'motorcycle', 5: 'bus', 7: 'truck'}
GREEN, ORANGE, WHITE, BLACK = (60, 200, 60), (0, 150, 255), (255, 255, 255), (0, 0, 0)


NEUTRAL = {'white', 'black', 'gray', 'silver', 'beige'}


def pick_colour(shares, floor=0.10, ratio=0.35):
    """[(name, share)] of a box -> (name, share).  A box also holds road, wall and sky, which are grey / white: a real colour that covers
    a fair part of the box beats them (blue bus in front of a grey street), otherwise the biggest share wins.  Blue / navy etc. are merged."""
    if not shares:
        return 'unknown', 0.0
    merged = dict(shares)
    for a_, b_ in SIBLINGS:
        if a_ in merged and b_ in merged:
            hi, lo = (a_, b_) if merged[a_] >= merged[b_] else (b_, a_)
            merged[hi] = min(1.0, merged[hi] + merged.pop(lo))       # the bands overlap: never more than the whole box
    order = sorted(merged.items(), key=lambda x: -x[1])
    top_neutral = next((v for k, v in order if k in NEUTRAL), 0.0)
    for k, v in order:
        if k not in NEUTRAL and v >= floor and v >= ratio * top_neutral:
            return k, v
    return order[0]


def identify(detector, frame, min_px=12):
    """One frame -> [dict(box, type, conf, colour, share)] for every vehicle YOLO11n finds (largest first)."""
    out = []
    for x1, y1, x2, y2, conf, cid in detector.detect(frame):
        if x2 - x1 < min_px or y2 - y1 < min_px:
            continue
        crop = frame[int(y1):int(y2) + 1, int(x1):int(x2) + 1]
        colour, share = pick_colour(name_colour(crop, min_share=0.03))
        out.append(dict(box=(x1, y1, x2, y2), type=CLASSES.get(cid, str(cid)), conf=conf, colour=colour, share=share))
    return sorted(out, key=lambda d: -(d['box'][2] - d['box'][0]) * (d['box'][3] - d['box'][1]))


def is_match(d, colour, kind):
    return bool(colour or kind) and (not colour or d['colour'] == colour) and (not kind or d['type'] == kind)


def yolo_draw(frame, dets, colour='', kind='', status='', plates=None):
    out = frame.copy()
    for d in dets:
        x1, y1, x2, y2 = (int(v) for v in d['box'])
        hit = is_match(d, colour, kind)
        ink = GREEN if hit else ORANGE
        cv2.rectangle(out, (x1, y1), (x2, y2), ink, 3 if hit else 2)
        rows = [f"{d['colour']} {d['type']} {d['conf'] * 100:.0f}%", f"colour {d['share'] * 100:.0f}%" + ('  MATCH' if hit else '')]
        if plates is not None:
            ptxt, pok = plates.plate_for(d['box'])
            if ptxt:
                rows.append(f"plate {ptxt}" + ('' if pok else ' ?'))
        y = max(0, y1 - 4 - 18 * len(rows))
        for r in rows:
            (tw, th), _ = cv2.getTextSize(r, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 1)
            cv2.rectangle(out, (x1, y), (x1 + tw + 6, y + th + 8), ink, -1)
            cv2.putText(out, r, (x1 + 3, y + th + 3), cv2.FONT_HERSHEY_SIMPLEX, 0.55, BLACK, 1, cv2.LINE_AA)
            y += th + 10
    if status:
        cv2.putText(out, status, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, BLACK, 3, cv2.LINE_AA)
        cv2.putText(out, status, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, WHITE, 1, cv2.LINE_AA)
    if plates is not None:
        plates.overlay(out)
    return out


class Reporter:
    """Prints one console line when what is seen changes, and a summary every `every` seconds."""

    def __init__(self, every=5.0):
        self.every, self.last_key, self.last_t, self.n, self.ms = every, None, 0.0, 0, 0.0

    def update(self, dets, ms):
        self.n += 1
        self.ms += (ms - self.ms) * (1.0 if self.n == 1 else 0.1)
        key = tuple(sorted((d['colour'], d['type']) for d in dets))
        now = time.monotonic()
        if key != self.last_key or now - self.last_t > self.every:
            seen = ', '.join(f"{d['colour']} {d['type']} {d['conf'] * 100:.0f}%" for d in dets) or 'no vehicle'
            print(f'[yolo] {seen}   ({self.ms:.0f} ms/frame)', flush=True)
            self.last_key, self.last_t = key, now


class IdentifyNode(Node):
    plates = None                                              # the plate viewer (v11), None = off

    def __init__(self, a, detector, plates=None):
        super().__init__('j_yolo_viewer', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, bool(a.sim_time))])
        self.a, self.det, self.rep, self.plates = a, detector, Reporter(), plates
        self.msg, self.last_seq, self.seq, self.last_snap, self.t_prev, self.fps = None, 0, 0, 0.0, None, 0.0
        topic = a.image_topic or a.ns.rstrip('/') + '/sensors/camera_0/color/image'
        self.create_subscription(Image, topic, self.on_image, qos_profile_sensor_data)
        self.pub = self.create_publisher(Image, '/yolo/annotated_image', 1)
        self.pub2 = self.create_publisher(Image, '/live/annotated_image', 1)        # the engine's name for the same picture: either one works in rqt_image_view
        self.create_timer(0.01, self.step)
        print(f'[yolo] camera {topic}; annotated picture on /yolo/annotated_image (also /live/annotated_image)'
              + (f'; window' if a.show else '') + (f'; snapshot {a.snapshot}' if a.snapshot else ''), flush=True)

    def on_image(self, msg):
        self.msg, self.seq = msg, self.seq + 1                 # only the newest frame is kept: the detector never builds a backlog

    def step(self):
        if self.msg is None or self.seq == self.last_seq:
            return
        msg, self.last_seq = self.msg, self.seq
        frame = decode_image(msg)
        t0 = time.monotonic()
        dets = identify(self.det, frame)
        ms = (time.monotonic() - t0) * 1000.0
        if self.plates is not None:
            self.plates.update(frame)                          # plate detector (rate limited) - the OCR runs in its own thread
        now = time.monotonic()
        if self.t_prev is not None:
            self.fps += (1.0 / max(1e-3, now - self.t_prev) - self.fps) * 0.15
        self.t_prev = now
        self.rep.update(dets, ms)
        out = yolo_draw(frame, dets, self.a.colour, self.a.type, f'YOLO11n {ms:.0f} ms  {self.fps:.1f} fps  vehicles {len(dets)}', self.plates)
        if self.a.show:
            try:
                cv2.imshow('j_yolo_viewer', out)
                if cv2.waitKey(1) & 0xFF in (ord('q'), 27):
                    raise KeyboardInterrupt
            except cv2.error:                                  # OpenCV without GUI support (opencv-python-headless)
                self.a.show = False
                print('[yolo] this OpenCV has no window support: watch /yolo/annotated_image  (ros2 run rqt_image_view rqt_image_view /yolo/annotated_image)', flush=True)
        if self.a.snapshot and now - self.last_snap > 1.0:
            self.last_snap = now
            try:
                Path(self.a.snapshot).parent.mkdir(parents=True, exist_ok=True)
                cv2.imwrite(self.a.snapshot, out)
            except Exception as exc:                          # noqa: BLE001
                print(f'[yolo] could not write {self.a.snapshot}: {exc!r}')
                self.a.snapshot = ''
        m = Image()
        m.header = msg.header
        m.height, m.width, m.encoding, m.is_bigendian, m.step = out.shape[0], out.shape[1], 'bgr8', 0, out.shape[1] * 3
        m.data = out.tobytes()
        self.pub.publish(m)
        self.pub2.publish(m)


def make_detector(a):
    xml = ensure_ir(os.path.expanduser(a.weights), a.imgsz or '640', log=lambda s: print(s, flush=True))
    return OVYolo(xml, device=a.device, classes=tuple(CLASSES.values()), conf=a.conf, log=lambda s: print(s, flush=True))


def run_source(a, det, plates=None):
    """No ROS: an image file, a video file or a camera index."""
    src = a.source
    rep = Reporter(every=1e9)
    if src.isdigit() or Path(src).suffix.lower() in ('.mp4', '.avi', '.mkv', '.mov', '.webm'):
        cap = cv2.VideoCapture(int(src) if src.isdigit() else src)
        if not cap.isOpened():
            raise SystemExit(f'cannot open {src}')
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            t0 = time.monotonic()
            dets = identify(det, frame)
            ms = (time.monotonic() - t0) * 1000
            rep.update(dets, ms)
            if plates is not None:
                plates.update(frame)
            out = yolo_draw(frame, dets, a.colour, a.type, f'YOLO11n {ms:.0f} ms', plates)
            if a.show:
                try:
                    cv2.imshow('j_yolo_viewer', out)
                    if cv2.waitKey(1) & 0xFF in (ord('q'), 27):
                        break
                except cv2.error:
                    a.show = False
        return
    frame = cv2.imread(src)
    if frame is None:
        raise SystemExit(f'cannot read {src}')
    t0 = time.monotonic()
    dets = identify(det, frame)
    ms = (time.monotonic() - t0) * 1000
    if plates is not None:                                      # one picture: detect, then read until the reads agree (or 8 tries)
        plates.update(frame, 0.0)
        for k in range(8):
            if not plates.step_ocr() or plates.found:
                break
            plates.update(frame, 0.2 * (k + 1))
    for d in dets:
        ptxt = plates.plate_for(d['box'])[0] if plates is not None else None
        print(f"  {d['colour']:>9s} ({d['share'] * 100:3.0f}%)  {d['type']:<10s} {d['conf'] * 100:3.0f}%   box {[int(v) for v in d['box']]}" + (f'   plate {ptxt}' if ptxt else ''))
    if plates is not None:
        print('  plates: ' + (', '.join(t for t, _ in plates.found) or ('none identified' if plates.tracks else 'none seen')))
    if not dets:
        print('  no vehicle found')
    out_path = str(Path(src).with_name(Path(src).stem + '_yolo.jpg'))
    cv2.imwrite(out_path, yolo_draw(frame, dets, a.colour, a.type, f'YOLO11n {ms:.0f} ms', plates))
    print(f'saved {out_path}')


def make_plates(a, extras, threaded=True):
    """The plate viewer for the teleop / --source mode, or None (switched off, packages missing, models failed: the viewer then runs without plates)."""
    if not a.plate:
        return None
    words = extras[:extras.index('--ros-args')] if '--ros-args' in extras else list(extras)
    eng, pa = load_plate_engine(words, no_ocr=False, exit_on_fail=False, log=lambda s: print(s, flush=True))
    if eng is None:
        print('[plate] the viewer runs WITHOUT plate identification.', flush=True)
        return None
    confirm = pa.plate_confirm if '--plate-confirm' in words else 2
    v = PlateViewer(eng, confirm=confirm, min_px=pa.plate_min_px, period=0.1, min_chars=pa.plate_min_chars, pad=pa.plate_pad,
                        save_dir=str(Path.home() / 'jackal_sim/plates'), log=lambda s: print(s, flush=True), threaded=threaded)
    v.ocr_on = not getattr(eng, 'detector_only', False)
    return v


def explore_argv(a, extra):
    """The j_rear_test_16.py command line that realises --explore (locate only, colour + YOLO class, no CLIP, no CFV, no path to the rear)."""
    argv = ['j_all_test_16.py', '--ns', a.ns, '--colour', a.colour, *([] if a.go_rear else ['--find-only']), '--no-type', '--weights', a.weights, '--conf', str(a.conf),
            '--device', a.device, '--classes', a.type or 'car', '--find-frames', str(a.find_frames), '--area-radius', str(a.area_radius),
            '--speed', str(a.speed), '--explore-step', str(a.explore_step), '--max-explore-s', str(a.max_explore_s)]
    if not a.no_move:
        argv.append('--execute')
    if a.imgsz:
        argv += ['--imgsz', a.imgsz]
    if a.image_topic:
        argv += ['--color-topic', a.image_topic]
    if a.no_scout_turn:
        argv.append('--no-scout-turn')
    if a.no_best_view:
        argv.append('--no-best-view')
    if a.no_side:
        argv += ['--no-side', '--cfv-preload', 'off']
    if a.no_side_first:
        argv.append('--no-side-first')
    argv += ['--explore', a.search, '--grid-cell', str(a.grid_cell), '--grid-half', str(a.grid_half), '--search-out', a.search_out]
    if a.allow_revisit:
        argv.append('--allow-revisit')
    if not a.rviz:
        argv.append('--no-rviz')
    argv += ['--scout-skip-r', str(a.scout_skip_r), '--min-gain', str(a.min_gain), '--map-frame', a.map_frame]
    argv += ['--side-tries', str(a.side_tries)]
    if a.go_rear and a.no_rear_check:
        argv.append('--no-rear-check')
    argv += ['--avoid-dist', str(a.avoid_dist), '--view-gain', str(a.view_gain), '--max-views', str(a.max_views), '--best-view-image', a.best_view_image]
    if not a.sim_time:
        argv.append('--no-sim-time')
    if not getattr(a, 'plate', True):
        argv.append('--no-plate')
    argv.append('--show' if a.show else '--no-show')
    if a.snapshot:
        argv += ['--snapshot', a.snapshot]
    return argv + list(extra)


def yolo_selftest(a):
    """No robot, no network: synthetic scene through the real detector (needs the weights)."""
    det = make_detector(a)
    # colour naming on flat patches
    for name, bgr in [('yellow', (0, 214, 255)), ('red', (30, 30, 200)), ('blue', (200, 80, 20)), ('white', (235, 235, 235)), ('black', (20, 20, 20))]:
        got = name_colour(np.full((80, 140, 3), bgr, np.uint8))
        assert got and got[0][0] == name, (name, got)
    street = np.full((100, 160, 3), (128, 128, 128), np.uint8)               # grey street round a blue body: blue wins
    street[20:80, 30:130] = (200, 80, 20)
    assert pick_colour(name_colour(street, min_share=0.03))[0] == 'blue'
    black = np.full((100, 160, 3), (20, 20, 20), np.uint8)                   # a black car with a little green behind it: black
    black[:, :10] = (40, 160, 40)
    assert pick_colour(name_colour(black, min_share=0.03))[0] == 'black'
    assert identify(det, np.zeros((480, 640, 3), np.uint8)) == []
    assert is_match(dict(colour='yellow', type='car'), 'yellow', 'car') and not is_match(dict(colour='red', type='car'), 'yellow', '')
    ea = argparse.Namespace(ns='/j100_0000', colour='red', weights='w.pt', conf=0.35, device='AUTO', type='', find_frames=3, area_radius=10.0, speed=0.5,
                            explore_step=4.0, max_explore_s=600.0, no_move=False, imgsz='', image_topic='', no_scout_turn=True, sim_time=True, show=False,
                            snapshot='', no_side=False, no_side_first=False, allow_revisit=False, search='grid', grid_cell=5.0, grid_half=15.0, search_out='', rviz=True, scout_skip_r=1.5, min_gain=1.5, map_frame='odom', side_tries=3, go_rear=False, no_rear_check=False, avoid_dist=1.4, no_best_view=False, view_gain=0.75, max_views=3, best_view_image='')
    cfg = build_parser().parse_args(explore_argv(ea, [])[1:])            # every forwarded flag exists in the engine
    assert cfg.find_only and cfg.no_type and cfg.execute and cfg.area_radius == 10.0 and cfg.find_frames == 3 and not cfg.scout_turn and cfg.colour == 'red' and cfg.best_view and cfg.max_views == 3
    print('selftest PASSED: colour naming, detector on a blank frame, match rule, explore command line')


def viewer_main():
    ap = argparse.ArgumentParser(description='YOLO11n names the type and colour of every vehicle in the Jackal camera picture (read-only).',
                                 formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument('--ns', default='/j100_0000', help='robot namespace')
    ap.add_argument('--image-topic', default='', help='default: <ns>/sensors/camera_0/color/image')
    ap.add_argument('--weights', default=str(Path.home() / 'jackal_sim/yolo11n.pt'), help='.pt (exported to OpenVINO once), an OpenVINO .xml or its folder')
    ap.add_argument('--imgsz', default='', help="detector input, '640' or 'HxW' (multiples of 32); smaller = faster (default 640; 480x640 with --explore)")
    ap.add_argument('--conf', type=float, default=0.35, help='YOLO confidence threshold')
    ap.add_argument('--device', default='AUTO', help='OpenVINO device: AUTO, CPU, GPU')
    ap.add_argument('--colour', '--color', dest='colour', default='', help='mark vehicles of this colour in green (yellow, red, ...)')
    ap.add_argument('--type', default='', choices=['', 'car', 'truck', 'bus', 'motorcycle'], help='... and of this YOLO class')
    ap.add_argument('--show', dest='show', action='store_true', default=bool(os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')),
                    help='show a window (default: when the session has a display)')
    ap.add_argument('--no-show', dest='show', action='store_false')
    ap.add_argument('--snapshot', default=None, help="JPEG rewritten every second, default ~/jackal_sim/yolo_annotated.jpg ('' = off)")
    ap.add_argument('--no-sim-time', dest='sim_time', action='store_false', help='real robot: do not use /clock')
    ap.add_argument('--explore', action='store_true', help='the Jackal drives itself: frontier exploration until a vehicle of --colour is found (needs --colour)')
    ap.add_argument('--area-radius', type=float, default=0.0, help='--explore: stay within this many metres of the start (0 = no limit)')
    ap.add_argument('--find-frames', type=int, default=3, help='--explore: consecutive frames that must match the colour (1 = a single frame)')
    ap.add_argument('--speed', type=float, default=0.5, help='--explore: max forward speed, m/s')
    ap.add_argument('--explore-step', type=float, default=4.0, help='--explore: preferred length of one drive, m')
    ap.add_argument('--max-explore-s', type=float, default=1800.0, help='--explore: time budget, s')
    ap.add_argument('--no-scout-turn', action='store_true', help='--explore: no 360 deg look-round between drives')
    ap.add_argument('--no-side', action='store_true', help='--explore: skip CFV (which side the car faces / where its rear is)')
    ap.add_argument('--search', choices=('grid', 'frontier', 'random'), default='grid',
                    help="--explore: how the area is searched: grid = a basic grid search (lawnmower over cells, one look-round each; default), frontier = edge of the known map")
    ap.add_argument('--grid-cell', type=float, default=5.0, help='--explore --search grid: cell size, m')
    ap.add_argument('--grid-half', type=float, default=15.0, help='--explore --search grid: half side of the square searched round the start, m (--area-radius = a circle instead)')
    ap.add_argument('--search-out', default=str(Path.home() / 'jackal_sim/search'), help="--explore --search grid: folder of the CSV files MATLAB reads (view_search.m) ('' = off)")
    ap.add_argument('--allow-revisit', action='store_true', help='--explore: when no uncovered frontier is left keep wandering instead of ending with NOT_FOUND')
    ap.add_argument('--no-rviz', dest='rviz', action='store_false', help='--explore: do not publish the exploration map for RViz')
    ap.add_argument('--map-frame', default='odom', help='--explore: frame_id of the RViz topics')
    ap.add_argument('--scout-skip-r', type=float, default=1.5, help='--explore: no second look-round within this many m of an earlier one when little is unseen there (0 = off)')
    ap.add_argument('--min-gain', type=float, default=1.5, help='--explore: a frontier needs at least this many m2 of unseen floor round it to be worth a drive (0 = any)')
    ap.add_argument('--no-side-first', action='store_true', help='--explore: CFV only on the best view, not on the frame that completes the colour lock')
    ap.add_argument('--go-rear', action='store_true', help='--explore: after the car is found, fix its block from depth and drive to its rear (v6 rear check at --check-dist before the last metres; other check flags pass through)')
    ap.add_argument('--no-rear-check', action='store_true', help='--go-rear: skip the look-from-3-m front/rear check')
    ap.add_argument('--side-tries', type=int, default=3, help='--explore: frames CFV may use to name the rear side')
    ap.add_argument('--avoid-dist', type=float, default=1.4, help='--explore: slow down and steer round anything the depth camera sees closer than this ahead (m, 0 = off)')
    ap.add_argument('--no-best-view', action='store_true', help='--explore: report the first sighting, do not drive to a better viewpoint')
    ap.add_argument('--view-gain', type=float, default=0.75, help='--explore: a view this good (0..1, whole car seen from the side) is accepted at once')
    ap.add_argument('--max-views', type=int, default=3, help='--explore: at most this many new viewpoints (next best view) after the first sighting')
    ap.add_argument('--best-view-image', default=str(Path.home() / 'jackal_sim/best_view.jpg'), help="--explore: JPEG of the best view ('' = off)")
    ap.add_argument('--no-move', action='store_true', help='--explore: dry run, the robot is never commanded')
    ap.add_argument('--source', default='', help='image file, video file or camera index: run without ROS')
    ap.add_argument('--no-plate', dest='plate', action='store_false', help='teleop / --source mode: no number plate identification (default: on when the plate packages are installed)')
    ap.add_argument('--selftest', action='store_true')
    a, ros_args = ap.parse_known_args()
    a.colour = a.colour.lower()
    if a.snapshot is None:
        a.snapshot = str(Path.home() / 'jackal_sim/yolo_annotated.jpg')
    if a.selftest:
        yolo_selftest(a)
        return selftest()                                   # and the engine self-test
    if a.explore:
        if not a.colour:
            ap.error('--explore needs --colour (red, yellow, blue, ...)')
        if a.snapshot == str(Path.home() / 'jackal_sim/yolo_annotated.jpg'):
            a.snapshot = ''                                   # the engine's own default snapshot file is used
        sys.argv = explore_argv(a, ros_args)
        return rear_main()
    det = make_detector(a)
    is_image = bool(a.source) and not (a.source.isdigit() or Path(a.source).suffix.lower() in ('.mp4', '.avi', '.mkv', '.mov', '.webm'))
    plates = make_plates(a, ros_args, threaded=not is_image)
    if a.source:
        return run_source(a, det, plates)
    if rclpy is None:
        raise SystemExit('rclpy not found: source /opt/ros/jazzy/setup.bash first (or use --source for an image / video / camera)')
    rclpy.init(args=sys.argv[:1] + ros_args)
    node = IdentifyNode(a, det, plates)
    print('running - Ctrl+C' + (' or q in the window' if a.show else '') + ' stops.  The robot is never commanded.', flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if plates is not None:
            plates.stop()
        if rclpy.ok():
            rclpy.shutdown()
        try:
            cv2.destroyAllWindows()
        except cv2.error:
            pass


def main():
    """One command line: --explore (the Jackal drives itself), the teleop / --source viewer (default) or the engine CLI (first word 'rear')."""
    if len(sys.argv) > 1 and sys.argv[1] == 'rear':                 # the full engine command line, unchanged
        sys.argv = [sys.argv[0]] + sys.argv[2:]
        return rear_main()
    if '--plate-selftest' in sys.argv[1:]:
        return rear_main()
    return viewer_main()


if __name__ == '__main__':
    main()
