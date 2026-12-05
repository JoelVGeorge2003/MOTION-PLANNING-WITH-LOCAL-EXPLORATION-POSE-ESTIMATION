#!/usr/bin/env python3
"""j_yolo_test_8.py - YOLO11n alone names every vehicle in the camera picture: its TYPE and its COLOUR.  You drive the Jackal (teleop),
this file never commands the robot.

    source /opt/ros/jazzy/setup.bash && source ~/jackal_sim/smolvlm_venv/bin/activate
    python3 j_yolo_test_8.py --ns /j100_0000 --show                       # live: window + /yolo/annotated_image
    python3 j_yolo_test_8.py --ns /j100_0000 --show --colour yellow --type car     # ... and mark the matches in green
    python3 j_yolo_test_8.py --source some_photo.jpg                      # no robot / no ROS: one image, result saved next to it
    python3 j_yolo_test_8.py --source 0                                   # a webcam;  --source clip.mp4 for a video

On a box:   yellow car 87%          type = the YOLO11n class (car / truck / bus / motorcycle) and its score
            colour 62%              colour = CIELAB share of the vehicle body (j_rear_test_8.py's name_colour)
YOLO11n is trained on COCO, so its "type" is the COCO vehicle class.  It cannot tell a sedan from an SUV or a sports car - for that use
jackal_car_identify.py (CLIP type).  The model runs on OpenVINO: --weights yolo11n.pt is exported once next to itself (needs ultralytics).
Needs j_rear_test_8.py in the same folder (detector wrapper and colour naming are taken from it).

EXPLORE AND LOCATE (the Jackal drives itself - no teleop):
    python3 j_yolo_test_8.py --ns /j100_0000 --explore --colour yellow --show                 # frontier exploration until a yellow car is found
    python3 j_yolo_test_8.py --explore --colour red --type car --area-radius 12 --show        # only look within 12 m of where it starts
    python3 j_yolo_test_8.py --explore --colour yellow --no-move --show                       # dry run: the plan is shown, the robot stays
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
= explored map, /explore/markers = frontiers, goal, path, where the robot has looked round, the car; /explore/path; --no-rviz turns it off).  NOT_FOUND = the area (--area-radius) or the time (--max-explore-s) is used up.  The engine is j_rear_test_8.py
(its --find-only mode), so obstacle handling, speed limits and the slow-Gazebo timing fixes are the same.  Odometry + depth + cmd_vel only: no Nav2.
"""
import argparse
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
try:
    import j_rear_test_8 as jfr
except ImportError as exc:                                   # noqa: BLE001
    raise SystemExit(f'j_rear_test_8.py must be in the same folder as this file ({exc})')

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
except ImportError:                                          # --source mode and the selftest run without ROS
    rclpy = None
    Node = object

CLASSES = {2: 'car', 3: 'motorcycle', 5: 'bus', 7: 'truck'}
GREEN, ORANGE, WHITE, BLACK = (60, 200, 60), (0, 150, 255), (255, 255, 255), (0, 0, 0)


NEUTRAL = {'white', 'black', 'gray', 'silver', 'beige'}


def pick_colour(shares, floor=0.10, ratio=0.35):
    """[(name, share)] of a box -> (name, share).  A box also holds road, wall and sky, which are grey / white: a real colour that covers
    a fair part of the box beats them (blue bus in front of a grey street), otherwise the biggest share wins.  Blue / navy etc. are merged."""
    if not shares:
        return 'unknown', 0.0
    merged = dict(shares)
    for a_, b_ in jfr.SIBLINGS:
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
        colour, share = pick_colour(jfr.name_colour(crop, min_share=0.03))
        out.append(dict(box=(x1, y1, x2, y2), type=CLASSES.get(cid, str(cid)), conf=conf, colour=colour, share=share))
    return sorted(out, key=lambda d: -(d['box'][2] - d['box'][0]) * (d['box'][3] - d['box'][1]))


def is_match(d, colour, kind):
    return bool(colour or kind) and (not colour or d['colour'] == colour) and (not kind or d['type'] == kind)


def draw(frame, dets, colour='', kind='', status=''):
    out = frame.copy()
    for d in dets:
        x1, y1, x2, y2 = (int(v) for v in d['box'])
        hit = is_match(d, colour, kind)
        ink = GREEN if hit else ORANGE
        cv2.rectangle(out, (x1, y1), (x2, y2), ink, 3 if hit else 2)
        rows = [f"{d['colour']} {d['type']} {d['conf'] * 100:.0f}%", f"colour {d['share'] * 100:.0f}%" + ('  MATCH' if hit else '')]
        y = max(0, y1 - 4 - 18 * len(rows))
        for r in rows:
            (tw, th), _ = cv2.getTextSize(r, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 1)
            cv2.rectangle(out, (x1, y), (x1 + tw + 6, y + th + 8), ink, -1)
            cv2.putText(out, r, (x1 + 3, y + th + 3), cv2.FONT_HERSHEY_SIMPLEX, 0.55, BLACK, 1, cv2.LINE_AA)
            y += th + 10
    if status:
        cv2.putText(out, status, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, BLACK, 3, cv2.LINE_AA)
        cv2.putText(out, status, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, WHITE, 1, cv2.LINE_AA)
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
    def __init__(self, a, detector):
        super().__init__('j_yolo_test_8', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, bool(a.sim_time))])
        self.a, self.det, self.rep = a, detector, Reporter()
        self.msg, self.last_seq, self.seq, self.last_snap, self.t_prev, self.fps = None, 0, 0, 0.0, None, 0.0
        topic = a.image_topic or a.ns.rstrip('/') + '/sensors/camera_0/color/image'
        self.create_subscription(Image, topic, self.on_image, qos_profile_sensor_data)
        self.pub = self.create_publisher(Image, '/yolo/annotated_image', 1)
        self.create_timer(0.01, self.step)
        print(f'[yolo] camera {topic}; annotated picture on /yolo/annotated_image'
              + (f'; window' if a.show else '') + (f'; snapshot {a.snapshot}' if a.snapshot else ''), flush=True)

    def on_image(self, msg):
        self.msg, self.seq = msg, self.seq + 1                 # only the newest frame is kept: the detector never builds a backlog

    def step(self):
        if self.msg is None or self.seq == self.last_seq:
            return
        msg, self.last_seq = self.msg, self.seq
        frame = jfr.decode_image(msg)
        t0 = time.monotonic()
        dets = identify(self.det, frame)
        ms = (time.monotonic() - t0) * 1000.0
        now = time.monotonic()
        if self.t_prev is not None:
            self.fps += (1.0 / max(1e-3, now - self.t_prev) - self.fps) * 0.15
        self.t_prev = now
        self.rep.update(dets, ms)
        out = draw(frame, dets, self.a.colour, self.a.type, f'YOLO11n {ms:.0f} ms  {self.fps:.1f} fps  vehicles {len(dets)}')
        if self.a.show:
            cv2.imshow('j_yolo_test_8', out)
            if cv2.waitKey(1) & 0xFF in (ord('q'), 27):
                raise KeyboardInterrupt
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


def make_detector(a):
    xml = jfr.ensure_ir(os.path.expanduser(a.weights), a.imgsz or '640', log=lambda s: print(s, flush=True))
    return jfr.OVYolo(xml, device=a.device, classes=tuple(CLASSES.values()), conf=a.conf, log=lambda s: print(s, flush=True))


def run_source(a, det):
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
            out = draw(frame, dets, a.colour, a.type, f'YOLO11n {ms:.0f} ms')
            if a.show:
                cv2.imshow('j_yolo_test_8', out)
                if cv2.waitKey(1) & 0xFF in (ord('q'), 27):
                    break
        return
    frame = cv2.imread(src)
    if frame is None:
        raise SystemExit(f'cannot read {src}')
    t0 = time.monotonic()
    dets = identify(det, frame)
    ms = (time.monotonic() - t0) * 1000
    for d in dets:
        print(f"  {d['colour']:>9s} ({d['share'] * 100:3.0f}%)  {d['type']:<10s} {d['conf'] * 100:3.0f}%   box {[int(v) for v in d['box']]}")
    if not dets:
        print('  no vehicle found')
    out_path = str(Path(src).with_name(Path(src).stem + '_yolo.jpg'))
    cv2.imwrite(out_path, draw(frame, dets, a.colour, a.type, f'YOLO11n {ms:.0f} ms'))
    print(f'saved {out_path}')


def explore_argv(a, extra):
    """The j_rear_test_8.py command line that realises --explore (locate only, colour + YOLO class, no CLIP, no CFV, no path to the rear)."""
    argv = ['j_rear_test_8.py', '--ns', a.ns, '--colour', a.colour, *([] if a.go_rear else ['--find-only']), '--no-type', '--weights', a.weights, '--conf', str(a.conf),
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
    argv.append('--show' if a.show else '--no-show')
    if a.snapshot:
        argv += ['--snapshot', a.snapshot]
    return argv + list(extra)


def selftest(a):
    """No robot, no network: synthetic scene through the real detector (needs the weights)."""
    det = make_detector(a)
    # colour naming on flat patches
    for name, bgr in [('yellow', (0, 214, 255)), ('red', (30, 30, 200)), ('blue', (200, 80, 20)), ('white', (235, 235, 235)), ('black', (20, 20, 20))]:
        got = jfr.name_colour(np.full((80, 140, 3), bgr, np.uint8))
        assert got and got[0][0] == name, (name, got)
    street = np.full((100, 160, 3), (128, 128, 128), np.uint8)               # grey street round a blue body: blue wins
    street[20:80, 30:130] = (200, 80, 20)
    assert pick_colour(jfr.name_colour(street, min_share=0.03))[0] == 'blue'
    black = np.full((100, 160, 3), (20, 20, 20), np.uint8)                   # a black car with a little green behind it: black
    black[:, :10] = (40, 160, 40)
    assert pick_colour(jfr.name_colour(black, min_share=0.03))[0] == 'black'
    assert identify(det, np.zeros((480, 640, 3), np.uint8)) == []
    assert is_match(dict(colour='yellow', type='car'), 'yellow', 'car') and not is_match(dict(colour='red', type='car'), 'yellow', '')
    ea = argparse.Namespace(ns='/j100_0000', colour='red', weights='w.pt', conf=0.35, device='AUTO', type='', find_frames=3, area_radius=10.0, speed=0.5,
                            explore_step=4.0, max_explore_s=600.0, no_move=False, imgsz='', image_topic='', no_scout_turn=True, sim_time=True, show=False,
                            snapshot='', no_side=False, no_side_first=False, allow_revisit=False, search='grid', grid_cell=5.0, grid_half=15.0, search_out='', rviz=True, scout_skip_r=1.5, min_gain=1.5, map_frame='odom', side_tries=3, go_rear=False, no_rear_check=False, avoid_dist=1.4, no_best_view=False, view_gain=0.75, max_views=3, best_view_image='')
    cfg = jfr.build_parser().parse_args(explore_argv(ea, [])[1:])            # every forwarded flag exists in the engine
    assert cfg.find_only and cfg.no_type and cfg.execute and cfg.area_radius == 10.0 and cfg.find_frames == 3 and not cfg.scout_turn and cfg.colour == 'red' and cfg.best_view and cfg.max_views == 3
    print('selftest PASSED: colour naming, detector on a blank frame, match rule, explore command line')


def main():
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
    ap.add_argument('--selftest', action='store_true')
    a, ros_args = ap.parse_known_args()
    a.colour = a.colour.lower()
    if a.snapshot is None:
        a.snapshot = str(Path.home() / 'jackal_sim/yolo_annotated.jpg')
    if a.selftest:
        return selftest(a)
    if a.explore:
        if not a.colour:
            ap.error('--explore needs --colour (red, yellow, blue, ...)')
        if a.snapshot == str(Path.home() / 'jackal_sim/yolo_annotated.jpg'):
            a.snapshot = ''                                   # the engine's own default snapshot file is used
        sys.argv = explore_argv(a, ros_args)
        return jfr.main()
    det = make_detector(a)
    if a.source:
        return run_source(a, det)
    if rclpy is None:
        raise SystemExit('rclpy not found: source /opt/ros/jazzy/setup.bash first (or use --source for an image / video / camera)')
    rclpy.init(args=sys.argv[:1] + ros_args)
    node = IdentifyNode(a, det)
    print('running - Ctrl+C' + (' or q in the window' if a.show else '') + ' stops.  The robot is never commanded.', flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
