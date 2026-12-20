# Jackal text-guided car search (ROS 2 Jazzy + Gazebo)

Demo video:  https://youtu.be/Yq24T909zCo

Say `--target "yellow sports car"`. The Jackal spins, explores frontier by frontier using depth + camera, finds a
car that looks like the description, verifies which end is the rear (CFV), estimates the car pose from depth
(RANSAC on the side face), plans an A* path to a point behind the rear bumper, drives there, aligns and stops.

## Models (all lightweight, CPU-friendly)
| Job | Model |
|---|---|
| Find cars | YOLO11n (COCO `car`), 416 px |
| Colour word | HSV test inside the box (no model) |
| Style word ("sports car", "suv"...) | MobileCLIP2-S0 zero-shot via open_clip (fallbacks: MobileCLIP-S1, ViT-B-32) |
| Which end is the rear | your CFV ConvNeXt (`fort-cyber/Car-orientation-image`), flip-consistency check; labels 5/6/7 = rear on image LEFT, 1/2/3 = rear on image RIGHT |

## Install
    python3 -m venv --system-site-packages ~/jackal_sim/venv && source ~/jackal_sim/venv/bin/activate
    pip install -r requirements.txt
    source /opt/ros/jazzy/setup.bash

## Run
Preview (never publishes cmd_vel; maps, detects, plans, saves a debug plot):

    python3 text_car_search.py --target "yellow sports car"

Drive (keep your hand on the Ctrl+C / e-stop):

    python3 text_car_search.py --target "yellow sports car" --execute --ns /j100_0000

Useful flags: `--hfov-deg 87` (if CameraInfo is missing), `--cam-z`, `--cam-pitch-deg`, `--rear-side left|right`
(force, debug only), `--rear-clearance 1.0`, `--backup-distance 0.5`, `--max-linear 0.35`, `--show`,
`--debug-dir`, `--no-sim-time`. Every field of `Config` in `mission.py` is a flag (`--help`).

RViz: `/map` (frame odom), `/search/path`, `/search/frontiers`, `/search/annotated_image`, `/search/status`.

## State machine
WAIT_SENSORS → SPIN → EXPLORE ⇄ LOOKAROUND → CONFIRM ⇄ REPOSITION → PLAN_REAR → APPROACH → ALIGN → BACKUP → DONE.
Results: ARRIVED, NOT_FOUND (search exhausted / timeout), FAILED (e.g. no rear path), PREVIEW.

## Tests (no ROS, no models needed)
    python3 tests/test_core.py
    python3 tests/run_sim_mission.py --scenario 0   # also 1, 2; --seed N --noise 0.02
The simulator is a ray-cast room with a kinematic robot and ground-truth stand-ins for YOLO/CLIP/CFV. Scenarios:
target behind a partition (0), target in the start room seen from the side (1), target out of sight with a
distractor car (2). All pass with 0 collisions across seeds 0-3 and depth noise 0.5-2 cm
(final rear pose ~0.1 m lateral, <1 deg heading error).

## Bugs fixed vs. the earlier script
- cv_bridge removed (it crashes with numpy 2.x); images converted manually.
- Depth is matched to the odom pose at its own timestamp (interpolated), not "latest pose".
- CameraInfo intrinsics rescaled to the depth image size; mounting pitch/roll/yaw handled.
- Dead-man 0.5 s timer; preview mode never publishes velocity; zero velocity on exit.
- Unknown space is blocked for exploration, only cost-penalised for the rear plan.
- Rear goal backed off if inside an obstacle; the car box is stamped as an obstacle.
- Reverse only as far as the map says is free; 3 s progress watchdog.
- End-on views and low-confidence CFV are rejected instead of guessed; flipped-image consistency is required.
- A far match is not "confirmed": the robot explores towards it and verifies from <= 7 m.
- Failed verifications use a cooldown (3 strikes) instead of rejecting a real target forever.
- Validity check during APPROACH used the wrong returned mask (replan storm) - fixed.

## Calibrate before trusting it in Gazebo
1. `cam_x/cam_y/cam_z`, pitch: compare with the camera joint in the Jackal URDF. Wrong height skews the ground/obstacle split.
2. `--hfov-deg` only matters if `camera_info` is not published.
3. Check CFV mapping once: put the car rear on the left of the image and confirm the log says `rear is on the image LEFT`.
4. `style_threshold` / `color_min_fraction`: look at `/search/annotated_image` and tune on your model's textures.
5. `car_length/car_width` should match the Gazebo car model.

## Honest limits
Not run in Gazebo/ROS or with the real YOLO/CLIP/CFV weights in this build environment; geometry, mapping, planning
and the whole state machine are tested in the simulator. Expect to tune thresholds on first contact.

## Exploration behaviour (flags)
- `--spin-deg 360` initial sweep; `--lookaround-deg 360` full sweep at every frontier (was 120).
- `--explore-min-dist 2.5`: after a sweep the robot prefers frontiers at least this far away.
- `--hint-standoff 3.5`: when a matching car is seen but is too far to verify (> `--max-estimate-range`), the robot
  drives through known free space to about this distance from it, then sweeps again before verifying.

## Car registry (never go back to a wrong car)
- Every car is judged by colour (HSV fraction), style (CLIP) and a depth plausibility check (apparent height 0.7-2.6 m,
  width <= 7.5 m; `--car-max-w`, `--car-min-h`, `--car-max-h`).
- First sight of a new non-matching car in EXPLORE: the robot stops and sweeps 360 deg to scan the surroundings.
- Wrong colour/style/size, seen 3 times from <= 7 m: rejected for good; frontiers within `--avoid-radius` (3 m) of it
  are heavily discouraged.
- Borderline colour (between 50% and 100% of `--color-min-fraction`) from > 4 m: the robot drives closer for a second
  look before deciding. Cars farther than `--max-estimate-range` are never rejected (colour is unreliable at range).

## End-on cars (front/back seen)
If CFV cannot say which end is the rear, the robot moves `--nudge-step` (1.0 m) closer and 25 deg to the side, scans again
(colour + orientation), tries the other side, and only then goes to the wider viewpoints (+-90, +-45, ...).

## Orientation-led local exploration
1. First 360 deg scout: every car gets colour, style, depth size and (for non-targets) a front direction
   (CFV rear side + depth side face).
2. If nothing matches, the robot heads for the point `--front-clear` (1.5 m) in front of the nearest rejected car,
   advancing `--front-step` (2 m) at a time through known free space, and does a 360 deg scout after every leg,
   until it has crossed the front of that car. Then it continues with normal frontier exploration.

## Identification ladder (stop first, then 1 colour -> 2 type -> 3 orientation)
Whenever a car within `--max-estimate-range` is in the frame and has not been judged yet, the robot stops (even in the
middle of a sweep or a drive leg) and judges it:
1. colour: any shade of the requested colour (wide HSV window, `--color-min-fraction`);
2. type: CLIP style match (`--style-threshold`) plus a depth plausibility check;
3. orientation (CFV rear side + depth pose): only for cars that passed 1 and 2.
Cars that fail are remembered and ignored; their facing direction is measured afterwards only to steer local exploration.
`/search/annotated_image` draws each car's box (red = wrong colour, orange = colour ok / type no, green = colour + type
ok, cyan = orientation known) with the three stage results under it.

## Scout workflow: find the car, find its orientation, drive to its REAR (`scout_car_search.py`)
This is the real-robot port of the 2-D rear-approach simulation. It reuses the same perception node, map, planners and
dead-man timer as `text_car_search.py`; only the mission (`scout_mission.py`) and the depth pose (`rear_pose.py`) are new.

Preview first (never publishes cmd_vel), then drive:

    source ~/jackal_sim/smolvlm_venv/bin/activate && source /opt/ros/jazzy/setup.bash
    python3 scout_car_search.py --colour yellow --car-type sedan --region 0,-2,24,14 --speed 0.8 --ns /j100_0000
    python3 scout_car_search.py --colour yellow --car-type sedan --region 0,-2,24,14 --speed 0.8 --ns /j100_0000 --execute

### What you define on the command line
| flag | meaning |
|---|---|
| `--colour yellow` | the colour, or a **range** of colours: `--colour yellow,orange` (any of them counts). 18 presets: yellow, lime, orange, red, maroon, pink, purple, blue, navy, cyan, green, darkgreen, brown, beige, white, black, gray, silver, plus aliases (gold, amber = yellow/orange, teal/turquoise/aqua/light blue = cyan, burgundy/wine = maroon, tan/cream/champagne = beige, bronze/chocolate = brown, olive/forest green = darkgreen, ...) |
| `--colour-tolerance 1.0` | width of the colour gradient (see below): 0 = hard HSV edges, 2 = twice as forgiving (poor light) |
| `--hsv-range 18-38,60,80` | your own colour window (OpenCV hue 0-179, optional min saturation / value; `170-5` wraps through red). Added to `--colour` if both are given |
| `--car-type sedan` | sedan, coupe, hatchback, wagon, suv, jeep, pickup truck, truck, van, minivan, convertible, sports car, limousine, taxi, police car, bus, ambulance, electric car, `any` (skip the type test), or any other phrase (goes to CLIP as written, e.g. `"golf cart"`). Visually close types share probability (sedan/coupe/taxi, SUV/jeep, ...): `--style-near-weight 0.5`, set 0 for a strict type |
| `--region xmin,ymin,xmax,ymax` | the search area in the **odom** frame (metres). A polygon works too: `--region "0,0;12,0;12,8;0,10"`. `--region-relative` measures it from where the robot starts (x forward, y left) |
| `--speed 0.8` | maximum driving speed in m/s (default 0.6, limit 2.0). The braking distance in front of obstacles grows with it. `--max-angular` sets the turn rate (default 1.0 rad/s) |
| `--target "yellow sedan"` | the old free-text form still works instead of `--colour` + `--car-type` |

The robot never plans, explores or random-scouts outside the region (it keeps one robot radius away from the border), cars
detected outside it are ignored, and the robot must start inside it. If the point 1 m behind the car would lie outside the
region, the run stops with a message saying so (enlarge the region or allow some room with `--region-margin 1.0`).
The search runs **until the car is reached** (`--search-timeout-s 0`, the default; give a number of seconds to stop earlier).

### How the colour is found (the gradient range)
Every colour is a band of numbers in OpenCV HSV (hue 0-179, saturation and value 0-255), e.g. yellow = H 15-40, S >= 55,
V >= 70. A pixel is not just in or out: its membership is 1 inside the band and **falls linearly to 0 over a ramp outside it**
(5 hue units, 30 saturation/value units, times `--colour-tolerance`). The car's score is the mean membership over its body
(middle band of the YOLO box), so shade, glare and slightly different paint still count while clearly different colours
score ~0. The log shows the numbers behind the decision, e.g.
`[ident] colour yellow OK: graded 0.55 (min 0.12), strict 0.41, median H27 S190 V205` (the same H/S/V is printed on the box
in `/search/annotated_image`), so you can read the car's real HSV and set `--hsv-range` / `--colour-tolerance` from it.

### What it does
1. **Scout** - slow 360 deg spin with YOLO.
2. **Colour first, on the move** - every car's colour is measured over 3 frames *while the robot keeps going*. A clearly
   wrong colour gets a spatial box and is never stopped for or looked at again; only colour matches stop the robot
   (`--no-colour-gate` restores the old stop-at-every-car behaviour). At the stop: colour once more, then the type
   (5 CLIP frames, median - one bad frame cannot decide). Type rejects get a second look with 7 frames when the search runs dry.
3. **Explore** - after each scout it drives to a frontier at least `--explore-min-travel` (3 m) away when one exists, then
   scouts again. After 30 s without a new car (and no new map) it goes to a random free cell bordering unknown space.
4. **Orient** - from <= 6.8 m (it moves to a 3.5-5.8 m viewpoint first): 3 CFV votes plus a depth "laser scan" of the car at
   body height. RANSAC fits one or two perpendicular faces; the corner and the side/end lengths give the centre and axis;
   when two faces are of similar length both readings are tried and the one that matches the image, the known-free floor
   and the CFV obliqueness is kept. Two independent views must agree (< 50 deg, < 1.2 m), otherwise it picks another viewpoint.
5. **Approach** - A* (unknown space has a cost) to 1.0 m behind the rear bumper, re-estimates the pose once from <= 4.5 m,
   then a **depth-face servo** squares up on the rear face and holds 1.0 m.

Calibrate before trusting it: camera mount (`--cam-x/--cam-y/--cam-z`, pitch) - the pose scan uses the depth band in metres
above the ground; check the CFV view mapping once (rear on the image left = REAR_LEFT); `--car-length/--car-width` must match
the Gazebo car; `--color-min-fraction` / `--style-threshold` on your textures. To find a colour window for `--hsv-range`, look at
the car in `/search/annotated_image` (the colour fraction is printed on each box). Raise `--speed` in steps (0.6, 0.8, 1.0) and watch
that the robot stops short of obstacles.

Tests (no ROS, no models):

    python3 tests/test_core.py
    python3 tests/test_rear_pose.py
    python3 tests/test_scout_config.py        # colours, gradient, car types, region, speed
    python3 tests/run_scout_sim.py --seed 0 --shuffle --random-start --speed 0.8
    python3 tests/run_scout_sim.py --stats 8 --first 0 --speed 0.8 --region 9,-2,27,17

`run_scout_sim.py` ray-casts a parking lot (3 cars side by side, 2 behind them; layout mirrored/shuffled, random robot
start) with a kinematic Jackal, simulated depth (160x120), and stand-ins for YOLO/colour/CLIP/CFV that are driven by
ground truth with noise. Success = 0.6-1.6 m behind the true rear bumper, < 0.35 m lateral, < 8 deg heading, no collision;
with `--region` it also reports how far the robot ever left the region (`out=`).

## Colour-first mode: find the colour, drive up close to it (`colour_search.py`)
No car type, no orientation, no rear approach: the robot finds the colour on a car and drives to a spot `--standoff` m from it.
If it cannot see the colour from where it starts, it scouts a rectangle (default **6 m x 6 m**) with a **360 deg scout at each of
the 4 corners**, treating cars as obstacles.

    source ~/jackal_sim/smolvlm_venv/bin/activate && source /opt/ros/jazzy/setup.bash
    python3 colour_search.py --colour yellow --ns /j100_0000                       # preview: never publishes cmd_vel
    python3 colour_search.py --colour yellow --ns /j100_0000 --execute
    python3 colour_search.py --colour yellow,orange --rect-size 6x6 --standoff 1.5 --speed 0.6 --execute --ns /j100_0000

Sequence (`colour_mission.py`):
1. **360 deg scout at the start pose** (`--no-initial-scout` skips it).
2. **Colour on a car in `--colour-frames` (3) frames** (graded HSV score >= `--color-min-fraction`, same gradient colour model as
   above; cars up to `--hit-range` 12 m away) -> **GOTO**. The point on the car that is aimed for is taken from the depth *at the
   coloured pixels only*, so a coloured car that is partly hidden behind another car is not confused with the car in front.
3. **GOTO** - Dijkstra over the occupancy map (cars inflated by robot radius + margin, unknown space allowed at a cost) to a free cell
   `--standoff` m (default 1.5, minimum 0.9) from the coloured surface; follows it, replans when the map or the colour estimate changes
   or the way is blocked, turns to face the colour and must **see it again in 3 frames** before it reports ARRIVED. If the
   colour disappears when it gets close (a decoy: glare, a shop sign), that hit is blacklisted and the scouting goes on. If the
   standoff spot cannot be reached (boxed in by other cars) it stops at the closest free spot and says so in the result.
4. **Not found yet -> rectangle tour.** Centred on the start pose (`--rect-center x,y` in the odom frame to put it elsewhere),
   `--rect-size 6x6` (width x height along odom x / y; `8x5`, or `6` for a square). The 4 corner spots are `--rect-inset` (0.7 m)
   inside the corners, visited nearest first and round the shorter way; a 360 deg scout (`--corner-scout-speed` 0.6 rad/s) at each.
   While touring, the robot **never leaves the rectangle** (same mechanism as `--region`: everything outside is blocked); a corner that
   lies on a car is moved to the nearest free spot inside the rectangle. The colour is looked for the whole time, also while driving.
5. **All 4 corners done, no colour** -> `NOT_FOUND`. `--rect-passes 2 --rect-grow 2` repeats the tour on a rectangle that is 2 m bigger per side.
   `--search-timeout-s N` stops earlier.

Result lines (also in the log): `ARRIVED: stopped 1.62 m from the yellow car (surface point ...); robot at (...)` or
`NOT_FOUND: no yellow car found: scouted the 6 x 6 m rectangle from its 4 corners (5 x 360 deg in total)`.
`--hsv-range`, `--colour-tolerance`, `--speed`, `--max-angular` work as in the scout mode. `--car-type` is ignored here (CLIP and the CFV
orientation model are not loaded, so it starts faster).

Tests (no ROS, no models):

    python3 tests/test_colour_config.py                       # rectangle / corner geometry, validation, colour pixels
    python3 tests/run_colour_sim.py --kind visible --seed 3 -v   # yellow car in view from the start
    python3 tests/run_colour_sim.py --kind hidden  --stats 20    # yellow car hidden behind another car -> found from a corner
    python3 tests/run_colour_sim.py --kind none    --stats 20    # no yellow car -> 5 scouts, NOT_FOUND
    python3 tests/run_colour_sim.py --kind decoy   --stats 20    # a car that looks yellow only from far away
    python3 tests/run_colour_sim.py --kind hidden --stats 10 --speed 1.0 --png /tmp/run.png

`run_colour_sim.py` uses the same ray-cast simulator as the scout test (4-6 random cars, random colours / poses, random start heading,
noisy colour scores, missed frames, one-frame false positives). Checks: stops within 0.7 m of the standoff from the *yellow* car, facing
it (< 70 deg to its centre), no collision, never outside the 6x6 rectangle while touring, and `NOT_FOUND` only when there is no yellow car.

## Colour identification, fresh method (`colour_id.py`) - standalone for now
A new colour identifier, separate from the old HSV score, so the colour decision can be checked on its own before it is wired
into the missions (`colour_search.py` / `scout_car_search.py` still use the old HSV score).

How it works
1. **CIELAB, not HSV.** Each pixel becomes hue h* (degrees), relative chroma rc = C*/(L*+16) and lightness L*. When the light dims
   (shade) L*+16, a* and b* shrink by the same factor, so **h* and rc do not change** (checked by a unit test): a yellow car in shade
   is still hue ~91, rc ~0.8, only L* drops. Bright colours are therefore decided by hue + rc with a wide L*; L* only separates
   the dark siblings (red/maroon, blue/navy, green/darkgreen, orange/brown) and the neutrals. rc also separates yellow from beige.
2. **Fuzzy bands** (the gradient): 1 inside the band, falling linearly to 0 over 6 deg of hue / 0.10 rc / 8 L* outside it (`tol` scales it).
   Glare (L* > 94), near-black and chroma < 6 pixels are not chromatic colours and are ignored.
3. **Blob evidence, not a share of the box.** Median-filter the membership, take the best connected blob: its area in px, share of
   the box, mean membership, solidity. One decision per sensitivity: `strict` (blob >= 10 % of the box), `normal` (>= 3 %),
   **`any` (>= 0.4 % of the box, >= 15 px, solid)** = a little patch of the colour is enough, isolated speckle is not.
4. **Only the car's pixels.** `analyse(crop, valid=mask)`: on the robot the mask is "depth within ~1.2 m of the car", which removes a
   coloured wall or grass behind it. Without a mask the middle band of the box is used.
5. **Neutral colours** (white, black, gray, silver) need >= 30 % of the box whatever the sensitivity: tyres and windows are always black.
6. Optional light-cast removal from near-neutral pixels (`white_balance=True`, `--wb`), off by default (it did not help in the benchmark).

Use it on a real frame (this is how to calibrate it on your Gazebo cars):

    python3 colour_id.py frame.png --probe 120,80,160,110                  # L*, a*, b*, hue, chroma of a patch and the presets it matches
    python3 colour_id.py frame.png --colour yellow --sensitivity any --out out.png    # blobs of the colour anywhere in the frame
    python3 colour_id.py frame.png --colour yellow --box 60,100,200,170    # judge one car box
    python3 colour_id.py frame.png --colour "custom:85-105,0.5,30-95"      # your own band: hue0-hue1[,min rc[,L0-L1]]

    from colour_id import ColourID
    cid = ColourID('yellow,orange', sensitivity='any'); cid.set_frame(frame)
    r = cid.analyse(car_crop, valid=depth_mask)     # r.hit, r.level, r.frac, r.blob_px, r.lab, r.hue, r.box, r.px (pixels for depth)

Tests and benchmark:

    python3 tests/test_colour_id.py        # 12 unit tests
    python3 tests/eval_colour_id.py        # new vs old HSV on synthetic cars: exposure 0.3-1.3, warm/cool light, shadow, glare, noise, JPEG
    python3 tests/eval_colour_id.py yellow red

Benchmark (synthetic cars, bright colours = yellow lime orange red pink purple blue cyan green beige; recall by share of the body
painted in the colour, then false positives on full bodies of every other colour / on neutral cars with a patch of another colour):

| method | 3 % | 8 % | 20 % | 60 % | 100 % | FP full-body | FP neutral+patch |
|---|---|---|---|---|---|---|---|
| new `any` + depth mask | 89 % | 90 % | 92 % | 95 % | 98 % | 2.9 % | 3.1 % |
| new `any` (box only) | 89 % | 90 % | 92 % | 95 % | 98 % | 5.1 % | 4.2 % |
| new `normal` | 2 % | 86 % | 90 % | 93 % | 97 % | 2.2 % | 3.1 % |
| old HSV >= 0.12 (default) | 14 % | 23 % | 89 % | 97 % | 100 % | 17.6 % | 18.8 % |
| old HSV >= 0.03 (sensitive) | 31 % | 97 % | 99 % | 100 % | 100 % | 27.1 % | 26.9 % |

Reading it: to catch a small patch the old score has to be lowered to 0.03, and then it is wrong on about a quarter of the other
cars; the new `any` catches the same small patches with about 3-5 % false positives. Limits (also in the benchmark): the dark colours
(maroon, navy, darkgreen, brown) and the neutrals are ambiguous in deep shade (a shaded red *is* maroon; a dim white is grey; a navy in
shade is black), so ask for those with care; neutrals score worse than the old method at full-body recall (70 % vs 91 %) but with far fewer
false positives. All numbers come from synthetic crops - the paints and the lighting model are mine, not your Gazebo textures - so
treat them as a relative comparison and calibrate on real frames with `--probe`.

## Live viewer for manual teleop (`live_car_view.py`)

Drive the Jackal with your own teleop; this node only watches. It never publishes a velocity.

```bash
source /opt/ros/jazzy/setup.bash && source ~/jackal_sim/smolvlm_venv/bin/activate
pip install openvino                      # once
python3 live_car_view.py --ns /j100_0000 --show --depth-panel
rqt_image_view /live/annotated_image      # alternative to --show
python3 live_car_view.py --selftest       # checks the OpenVINO pre/post-processing without ROS or weights
```

Each car gets a box labelled `#id type %` and `colour % | range m`.
* YOLO11 runs on the OpenVINO runtime (`--device AUTO|CPU|GPU|NPU`). The first start exports `yolo11n.pt` to
  `yolo11n_openvino_model/` (needs `ultralytics` once); later starts need only `openvino`. Use `--imgsz 960` to see smaller or farther cars.
* Range is the median depth in the middle of the box (depth camera); `-- m` means no valid depth.
* Colour is `colour_id.name_colour` on the car's own pixels (depth within 1.2 m of the car). `red?` marks an ambiguous dark sibling.
* Car type is CLIP zero-shot (19 types), image encoder converted to OpenVINO, falling back to PyTorch. `--no-type` skips it.
* `--classes car,truck,bus`, `--publish-json` (topic `/live/detections`), `--depth-topic/--color-topic/--info-topic` to override topics.

### Speed / accuracy settings of `live_car_view.py`
* `--imgsz 480x640` (default) is the model input HxW, exported once per size; it fits a 4:3 camera with no padding (about 25 % less compute than 640x640). Use `736x960` for far cars.
* Detection keeps weak hits (`--conf 0.25`) only to continue an existing car; a car is shown after `--confirm 2` frames with one hit >= `--conf-new 0.40`. Boxes are smoothed (`--smooth`) and survive a missed frame for `--coast` s.
* Colour is named about 4 times a second per car on a shrunk crop (`--colour-period`, `--colour-px`); the image is only drawn when `--show` is on or something subscribes to `/live/annotated_image`.
* `--device GPU`, `--precision f16|bf16`, `--threads N` for the OpenVINO side.

## Leg search: random 6 m legs, scouts at both ends, one frame is enough (`leg_search.py`)

```bash
source /opt/ros/jazzy/setup.bash && source ~/jackal_sim/smolvlm_venv/bin/activate
pip install openvino                                           # once
# preview first (never publishes a velocity): boxes + colour/type verdicts on /text_car_search image topics
python3 leg_search.py --ns /j100_0000 --colour yellow --car-type sedan --show
# drive
python3 leg_search.py --ns /j100_0000 --colour yellow --car-type sedan --speed 0.5 --scout-speed 0.6 \
    --ov-device GPU --cfv-confidence 0.70 --execute --show
python3 tests/run_leg_sim.py --stats 20          # closed-loop check in the ray-cast simulator (no ROS needed)
```

1. 360 deg scout at the start. 2. A random path of `--leg-len` m (6) over floor the depth camera has seen free; 360 deg scout at its
end; next leg starts there (so every leg has a scout at both ends). 3. ONE frame in which a car passes the colour test starts a
drive toward it (`GOCAR`, replanned every second as the map grows) until `--look-dist` m (3.6), the robot faces it and confirms colour
(`--ident-samples`) and type (`--type-votes`); a wrong car is boxed off (never scanned twice), a fresh 360 scout is done where the
robot stands, and the legs go on. 4. The right car: your CFV model + the depth faces find its rear, A* to `--rear-clearance` m behind
it, align and face it. `--max-legs N` stops with NOT_FOUND after N legs. `--no-leg-spread` = purely uniform random leg ends.

Detection is the live viewer's: OpenVINO YOLO (`--ov-device`, `--ov-imgsz`, exported on first start), CLIP type on OpenVINO (falls back
to PyTorch), colour from `colour_id.py` (`--colour-sens strict|normal|any`). `--detector ultralytics --colour-method hsv` restores the
older PyTorch / HSV versions. Simulator results (ground-truth perception with noise, 2 % one-frame colour false alarms, a yellow SUV
decoy, target hidden from the start pose): 30/30 parked 0.96-1.04 m behind the rear, no collisions, mean 3.9 legs (175 s sim time).

## One file: `jackal_car_finder.py` (360 -> forward -> random A* 5 s -> 360 ...)

Everything in a single file (built from the modules by `python3 tools/make_single_file.py --here`; the simulators run against it with
`python3 tests/run_bundle_sim.py --stats 20`). Search: one 360 deg turn, `--forward-m` (2) straight ahead, then repeat: random goal, A*
path around obstacles driven for `--random-time` (5) s, 360 deg scout. One matching frame -> drive to the car (`--look-dist`), confirm
colour + type (OpenVINO YOLO, CIELAB colour, CLIP on OpenVINO), CFV for the orientation only, depth faces for the pose, A* to
`--rear-clearance` m behind the rear, align on the rear face, stop. Cars rejected on type get one second look every `--recheck-cycles` (6).

## j_rear_test_5.py - one file: find the car, CFV orientation, A* to its rear

Built from `live_car_view.py` (OpenVINO YOLO, colour, CLIP type, tracker, depth) and `cv_detection.py` (CFV mirror orientation, depth car pose, A*).

1. 360 deg scout; the first frame that matches the colour and type is enough.
2. Nothing found: drive 6 m straight (obstacle-checked), then one more 360 deg scout.
3. Centre on the match, approach to the viewing distance, CFV decides which end is the rear, the depth camera gives the car's pose, A* to 1 m behind the rear, and align.

    python3 j_rear_test_5.py --selftest
    python3 j_rear_test_5.py --ns /j100_0000 --colour yellow --car-type sedan            # preview, never moves
    python3 j_rear_test_5.py --ns /j100_0000 --colour yellow --car-type sedan --execute --show

Tests: `python3 -m pytest tests/test_find_rear.py -q`; closed-loop sim: `python3 tests/run_rear_sim.py --stats 16 --first 100 --visible-ok --res 2`.

Update: the CFV rear side is decided from summed class probability (original + mirror merged; `--cfv-confidence 0.40`, `--cfv-margin 0.15`), so no single view has to be confident. A partly visible car is used as it is (verify, depth, A*); the end cut off by the picture edge is extended to the nominal car length. `--require-full` restores the old wait-for-the-whole-car behaviour.

Update 2: one-frame mode (default). The frame that matches the colour and type is also the frame CFV reads the orientation from, and the depth image of that same instant gives the car pose: scout -> match -> CFV + depth -> A* with no centring / approach / verification in between. If that frame cannot give the rear side, or the car is farther than `--oneshot-range` (9 m), the old staged flow is used (`--no-oneshot` forces it). While driving to the rear the car must keep matching the colour and type; if it does not, the plan is dropped and the search resumes. The CFV network runs on OpenVINO (`--cfv-backend openvino`, checked against torch at load, torch is the fallback). The car box shows colour %, type % and the facing / rear side with its score.

Update 3 (from a real Gazebo run): the OpenVINO CFV check compares relative to the logit scale and reports the diffs; `--depth-age` (default 1 s) for the depth freshness; while driving after a one-frame plan the car is re-estimated from the closer views (rear kept by direction) and the path re-planned when it moved (`--no-refine` turns it off); an obstacle ahead for 2.5 s makes the robot back off 0.6 m, mark it on the obstacle map and re-plan (twice) instead of aborting.

Update 4: the CFV network is loaded when the first car matches (`--cfv-preload` for start-up), and runs on torch by default (`--cfv-backend openvino` converts it, which needs ~2 GB extra while converting). A start-up "Killed" was the out-of-memory killer during that conversion.

## jackal_car_identify.py - identification only (no search, no A*, the robot is never commanded)
OpenVINO YOLO + CLIP + CFV in one file: colour, type and orientation, each with a score, on every car's box. `python3 jackal_car_identify.py --ns /j100_0000 --show`; add `--colour black --car-type sedan` to also draw MATCH. Tests: `python3 -m pytest tests/test_identify.py -q`.

Update 5: jackal_car_identify.py is the one file to run next to teleop: OpenVINO YOLO + CLIP (type, colour) + CFV (orientation) on every car, a health line every 5 s (sim RTF, camera / depth / odom rates, pose), and the view three ways: window (default when a display exists), /live/annotated_image, and ~/jackal_sim/live_annotated.jpg. It never publishes a velocity.

Update 6: local exploration. When a 360 deg scout finds no matching car the robot no longer just drives 6 m: the depth camera also builds a coverage map (cells looked at, free or hit), the robot picks a FRONTIER (known free floor with unknown space next to it, about `--explore-step` 4 m away, not within 1.5 m of a place it has already been, `--explore-min` 2 m), plans A* to it over the obstacle map, drives there and scouts 360 deg again. This repeats until the colour + type match appears in a frame; that frame then goes through the one-frame CFV + depth + A* flow as before. `--explore random` uses a random reachable known-free spot instead; no frontier or random goal reachable falls back to 6 m straight. A drive blocked for 2.5 s is given up (the obstacle is marked on the map) and the robot scouts from where it is, instead of aborting. A rejected match during an exploration drive starts a fresh scout. Limits: `--max-scouts 8` and `--max-explore-s 900` (robot clock) end with NOT_FOUND. `--explore linear --max-scouts 2` restores the old behaviour. The live view, the health line every `--status-every` s (sim RTF, camera / depth / odom rates, mission state, pose), `--snapshot` JPEG and `--no-show` are the same as in jackal_car_identify.py.

Update 6 simulator results (ground-truth perception with noise, 320x240 depth, 2 % one-frame colour false alarms, `--max-scouts 8`): target visible from the start 16/16 parked 0.83-1.10 m behind the rear, 0 collisions; target absent 8/8 NOT_FOUND, 0 collisions; target hidden 12/16 (4 misses are final-approach problems with a short / oblique depth estimate of the car, not search failures). A match that has no depth range (car beyond the depth camera) is remembered as a lead: the next exploration drive heads that way, and the same far match is not chased again inside the same scout. Not tested on Gazebo / ROS 2 here.

Update 7 (real Gazebo: "identifies the car but never locks in to plan"): (1) The CFV network loads on the first match (tens of seconds) while the robot clock keeps running; the 5 s one-frame limit and the 3 s lost-target limit fired during that load and the CFV answer was thrown away, so the robot went back to scouting and found the car again later. Both limits now wait while a CFV call is running (`cfv_busy`). (2) All age limits (fresh target 0.6 s, depth 0.5 s, verify 0.5 s, ...) are now at least 2.2 x the measured frame / depth period, because Gazebo at RTF 0.34 delivers a frame only every ~0.7 robot seconds. (3) The one-frame pose is the pose at the depth image's time, not the newest one. (4) Centring steers on the world bearing minus the current yaw (a frame can be 0.7 s old). (5) A car that is found and lost 3 times without a plan is rejected for this scout instead of looping. `python3 tests/run_rear_sim.py --frame-period 0.7` simulates the slow camera. Tip: `--cfv-preload` loads the (torch) CFV network at start-up so the first match does not wait.

Update 8: structure explore -> identify -> orientation -> plan, plus next best view.
- **Frontier exploration with detection while driving** (as in update 6). New `--no-scout-turn`: no 360 deg turn between legs; the robot picks a frontier, follows the A* path there, and picks the next one at once (`--max-scouts` then defaults to 30 legs instead of 8; `--max-explore-s 1800` is the time limit either way). A car that shows up at any time stops the leg and goes through identify -> CFV -> plan.
- **Identify** with OpenVINO (colour + type) in one frame; CFV reads the orientation on that same frame and the depth of that frame gives the car pose, then A* to 1 m behind the rear (unchanged).
- **Next best view (NBV)**, new. It is used when one frame is not enough: the car is cut by the picture edge and no whole-car frame arrives within 8 s, or CFV cannot tell the rear side after `--cfv-tries` frames (head-on / tail-on, low score), or the depth estimate fails. A single-frame match is checked first (centre, approach, VERIFY), so a false alarm costs a few frames, not a drive. The robot then scores viewpoints on rings round the car centre (radius large enough for the whole car to fit the horizontal FOV, at least `--look-dist`, plus a ring 1.5 m farther): broadside gain (the CFV view label says where the car axis is; with no label, any angle not tried yet), angular distance from the angles already tried, A* path length, a penalty for unseen floor. It drives the best reachable one with the soft stop distance, faces the car, and reads colour, type and orientation again. `--max-views 3` viewpoints, then the car is rejected and the search goes on. `--no-nbv` restores the old blind side-step (`--max-repos`).
- Simulator (ground-truth perception with noise, 320x240 depth, CFV stub that answers nothing for end-on views, 8 % wrong CFV answers, 2 % colour false alarms, `--max-scouts 8`): see the delivery message for the latest numbers. Not run on Gazebo / ROS 2 here.

Update 9: stop on the colour / type lock, orientation on that frame, one frame is enough.
- The lock stops the robot (ONESHOT). CFV runs on the locking frame. If it names the rear side, the depth image and odometry of that same frame give the car pose and A* to 1 m behind the rear starts at once (cv_detection's CFV test, depth side-face RANSAC and A* rear goal, as before).
- New: if CFV cannot name the side in that frame (end-on view, low score, car cut by the edge), the robot STAYS stopped and the next frame that still matches colour and type gets its own CFV try, up to `--orient-tries 4`. The first frame that names the side is used for pose and plan; no repeated agreement is needed. A frame that stops matching colour / type is not used.
- After the 4 tries (the car matched in all of them): next best view (a new viewpoint), or with `--no-nbv` the old centre / approach / verify flow.
- Exploration drives now keep a wider berth (0.85 m instead of 0.45 m) round obstacles on the map where a path exists, after a simulator run where a search drive scraped a car end.
- Simulator, 320x240 depth, CFV stub with 8 % wrong answers and no answer for end-on views, 2 % colour false alarms: target visible 12/12, hidden 12/12 (normal camera rate) and 15/16 (camera frame every 0.7 s; the miss is a wrong CFV answer from the stub that was used as the first named side), absent 3/3 NOT_FOUND, no collisions. Not run on Gazebo / ROS 2 here. cv_detection.py itself was not available in this session; the CFV / depth / A* code in this file is the earlier port of it.

Update 10: colour first, the lock-in does not wait.
- `Vision.process` calls a hook the moment a fresh track matches the colour (cheap CIELAB test), before CLIP runs. The mission holds the search motion (`--hold-s 1.0`, 0 = off) so the robot stands still while CLIP judges the type of that same frame; a type miss or no car releases it at once, a type match goes straight to the lock (ONESHOT, CFV on that frame, plan). Before, the robot kept driving through CLIP and the first CFV call.
- The CFV network now loads in a background thread right after start (`--cfv-preload background`, default; `now` = block before the robot starts, `off` = on first match as before). A match that arrives while it is still loading waits for that one load instead of starting a second.
- A colour match that is too small to type (crop under `--type-min-px 48`) is no longer ignored: it becomes a lead and the next exploration drive heads towards it.
- Simulator numbers unchanged (visible 12/12, hidden 12/12 normal rate, 15/16 at one frame per 0.7 s); the stub types instantly, so it shows no regression but not the real-time gain either. Not run on Gazebo / ROS 2 here.

Update 11: `j_yolo_test_5.py` - YOLO11n only, read-only viewer (you drive by teleop).
    python3 j_yolo_test_5.py --ns /j100_0000 --show                      # live: window + /yolo/annotated_image + ~/jackal_sim/yolo_annotated.jpg
    python3 j_yolo_test_5.py --ns /j100_0000 --show --colour yellow --type car   # matches in green
    python3 j_yolo_test_5.py --source photo.jpg                          # no ROS: one image / video / camera index
Type = the YOLO11n COCO class (car / truck / bus / motorcycle); colour = CIELAB body share (`name_colour` of j_rear_test_5.py, which must be in the same folder), with a real colour beating the grey street / wall in the box. YOLO11n cannot split sedan / SUV / sports car - `jackal_car_identify.py` (CLIP) does that. Checked on the ultralytics bus photo (blue bus) and a driveway photo (white truck), plus unit tests; not run against Gazebo here.

Update 12: `j_yolo_test_5.py --explore` - frontier exploration until a car of the asked colour is found.
    python3 j_yolo_test_5.py --ns /j100_0000 --explore --colour yellow --show
    python3 j_yolo_test_5.py --explore --colour red --type car --area-radius 12 --show     # local search: within 12 m of the start
    python3 j_yolo_test_5.py --explore --colour yellow --no-move --show                    # dry run
- The drive is the `j_rear_test_5.py` engine in a new `--find-only` mode (odom + depth + cmd_vel, no Nav2): frontier goal -> A* -> follow -> look round (`--no-scout-turn` skips the turn) -> next frontier. Detection is YOLO11n + the colour test on every frame, also while driving; the robot stops while the same car matches in `--find-frames` (3) consecutive frames, then prints `*** FOUND colour=.. range_m=.. bearing_deg=.. car_xy=(x, y) robot_xy=(x, y)` (odom frame) and the run ends. A colour match with no depth range yet becomes a lead (the next drive heads that way) instead of an answer.
- `--area-radius R` keeps every exploration goal within R m of where the search started; when the area is explored: `NOT_FOUND`.
- Simulator (low-res, 2 % per-frame colour false alarms, much harsher than a real colour test): find-only 6/6 within 2.1 m of a yellow car, normal pipeline visible 4/4 unchanged. Fewer test runs were done on purpose; not run on Gazebo / ROS 2 here.

Update 13: best view of the car after it is found (`--explore` / `--find-only`).
    python3 j_yolo_test_5.py --ns /j100_0000 --explore --colour yellow --show                    # best view on (default)
    python3 j_yolo_test_5.py --explore --colour yellow --view-gain 0.85 --max-views 4            # pickier, more tries
    python3 j_yolo_test_5.py --explore --colour yellow --no-best-view                            # stop at the first sighting
- After the confirming frames the picture is scored from the YOLO box: how much wider than high (a broadside car is about 3 : 1, end-on about 1 : 1) and whether the whole car is inside the frame (a car cut by the edge counts half). A score >= `--view-gain 0.75` is accepted at once.
- Otherwise next best view: the car centre and its long axis come from the depth side face (only for a whole car; a cut car uses the plain range / bearing centre), viewpoints on a ring round the car are scored by broadside gain, difference from the views already tried, path length and unseen floor, and the best reachable one is driven to with A*. New state `LOOK`: at the viewpoint the robot faces the car, scores `--look-frames 2` frames of the same car (tracks more than 3 m from the known car position are ignored), and either accepts, goes on to the next viewpoint (up to `--max-views 3`) or, if the car is not visible from there, tries another.
- Result line adds `car_axis_deg`, `view_quality`, `whole_car`, `views`; `car_xy` is that of the best view; the best frame (box drawn) is saved to `--best-view-image` (default `~/jackal_sim/best_view.jpg`).
- Simulator (low-res, `--find-only`, 8 seeds, ground-truth broadside = |sin| of the angle between line of sight and car axis at the end): found 8/8, no collisions. True broadside before / after best view on seeds 0-5: 0.33, 0.19, 0.30, 0.42, 0.60, 0.94 -> 0.92-1.00 on five of the six; seed 1 only reached 0.29 after 3 tries and seed 5 never got a good view, so it reported its first sighting. A run takes 20-120 s of sim time longer. The view score is from the box shape only (no CFV), so it cannot tell the front from the back. Not run on Gazebo / ROS 2 here.

Update 14: depth-camera avoidance on search drives, and a car-type guess.
- Avoidance: the depth image was already used for the obstacle map (A*) and a hard stop at `--stop-dist`. New: `--avoid-dist 1.4` (0 = off) - for the search / NBV drives, anything closer than that straight ahead (10th percentile of the band above the floor) slows the robot (down to 30 %) and turns it towards the more open image half, kept for 1.5 s against flip-flop. Log line `depth: obstacle .. m ahead, steering left/right`. The hard stop and the give-up logic are unchanged underneath. Simulator, 6 seeds of a full exploration with the car absent, 420 s: 0 collisions with and without; the steering fired 9 times, so it is a safety net, not a big change (the map-based A* already avoids most of what the camera sees).
- Car type: YOLO11n is a COCO model, its only vehicle classes are car, bus, truck, motorcycle - there is no sedan / SUV class. So the result now reports `yolo_class` and `body_style_guess`: for a whole car, the length from the depth side face and the height from the box (px -> m at the car's depth) go through `size_class()` (height > 1.85 m van, >= 1.58 SUV, < 1.30 sports car / coupe, else hatchback below 4.25 m long and sedan above; truck class under 6.2 x 2.2 m = pickup / van; bus and motorcycle as detected). It is a size rule, not a classifier: a crossover vs an estate, or a lowered SUV, can be wrong, and a car seen end-on or cut by the edge gets no guess. The best-view step is what gives it a whole, side-on car to measure. For a real sedan / SUV classifier use the CLIP script (`jackal_car_identify.py`) or a model trained on car body styles.

Update 15: CFV in `--explore` / `--find-only` - which way the car faces and where its rear is.
- After the best view is chosen (state `SIDE`), the CFV network (the same `fort-cyber/Car-orientation-image` ConvNeXt as the rear-approach flow, preloaded in the background at start) runs on the best picture. It gives `car_view` (the side of the car that is seen: front, front-left, left side, rear-left, rear ... ) and `rear_side_image` (`left` / `right`: on which end of the car in the image the rear is).
- With the side known, the depth of the same frame (side face RANSAC, as in the rear approach) gives the car centre, `facing_deg` (direction the car faces, odom frame, degrees, 0 = +x, counter-clockwise) and `rear_xy` (the rear bumper). The best-view picture is saved with the CFV label drawn on it.
- If CFV cannot name the side in the stored best frame (end-on, low score) the next fresh frames of the same car get a try (`--side-tries 3`), then the result is reported without the side (`rear_side_image=None`). No CFV answer within 12 s, or CFV not loadable: reported without the side. `--no-side` skips the step (and the CFV preload).
- One CFV answer decides, no repeated agreement (the rear-approach flow, which drives to the rear, still confirms). A wrong answer flips `facing_deg` by 180 degrees.
- Simulator (low-res, 8 seeds; the CFV stub is wrong 8 % of the time and says nothing for end-on views): found 8/8; facing error 0 deg on the 7 seeds where the depth could place the car, on the 8th (the best frame was a cut car) no facing was reported. Real CFV weights not run here, nor Gazebo / ROS 2.

Update 16 (version 3: `j_rear_test_5.py`, `j_yolo_test_5.py`): CFV on the frame that completes the colour lock.
- In `--explore` / `--find-only` the robot is standing still when the colour lock completes (`--find-frames` consecutive frames; the very first frame with `--find-frames 1`). CFV now runs on that frame at once, before anything else: `first-frame orientation: seen from the <view>, the rear is on the image LEFT/RIGHT, the car faces .. deg (odom)`. Depth + odometry of that frame place the car (whole car only).
- The first-frame answer is then used: for a whole car it replaces the guessed car axis, so the best-view ring is built round the car's real axis; if that first picture is already good enough (`--view-gain`) its CFV answer is the result (`orientation_from=first frame`, no second CFV); otherwise the robot drives the next best view and CFV reads the best picture again (`orientation_from=best view`; the best view wins if the two disagree by more than 90 degrees, and the log says so). If the best view gives no side, the first-frame orientation is used. `first_frame_side` is in the result either way.
- No side on the first frame: no retry there (the best view is read later, with `--side-tries` retries on fresh frames). CFV not loadable: no more tries at all. `--no-side-first` = CFV only at the end; `--no-side` = no CFV.
- Simulator, 8 seeds, same as Update 15: 8/8 found, facing error 0 deg on the 7 where the depth could place the car; 2 CFV calls per run (first frame + best view). Not run with the real CFV weights, Gazebo or ROS 2 here. CFV on a real CPU takes a while per call (torch, ConvNeXt-small): the robot stands still for it.

Update 17 (version 4: `j_rear_test_5.py`, `j_yolo_test_5.py`, `jackal_explore.rviz`): the exploration map in RViz, and no going over covered ground again.
- RViz: the node publishes (frame `--map-frame odom`, `--no-rviz` turns it off) `/explore/map` (OccupancyGrid, latched: -1 not seen yet, 0 looked at and free, 100 obstacle, cropped to what is known), `/explore/markers` (green = frontiers, orange sphere = current goal, cyan line = the path being driven, grey dots = where the robot has been, blue circles = places where it looked round, red box + arrow = the car and the way it faces once known, text = state and the area looked at) and `/explore/path` (nav_msgs/Path). Open the ready-made config with `rviz2 -d jackal_explore.rviz` (fixed frame `odom`, top-down view, map + markers + path + Jackal odometry + the annotated camera image). The engine prints the exact command at start. Checked here with stand-in ROS messages and a YAML parse of the config; not opened in a real RViz.
- Covered ground is not visited again: (1) a frontier is only a goal when at least `--min-gain 1.5` m2 of floor within 3 m of it is still unseen (pockets behind a pillar are not worth a drive) and its score now favours more unseen floor; (2) no second 360 deg look-round within `--scout-skip-r 1.5` m of an earlier one when under 4 m2 of floor within 5 m is still unseen (a skipped round does not use up `--max-scouts`); (3) when no uncovered frontier is left the search ends with `NOT_FOUND` (+ `covered_m2`, `scouts_skipped`) instead of random goals / straight legs; `--allow-revisit` brings the old wandering back. Goals within 1.5 m of an earlier goal or stop were already skipped.
- Simulator, low-res: find-only hidden-car seeds 10-17 8/8, rear approach hidden seeds 0-5 6/6, no collisions. A first try with a 3 m skip radius lost one seed (the look-round it skipped was the one that saw the car, in a sim where only look-rounds detect), so the default is 1.5 m plus the unseen-floor condition. The absent-car runs at this low resolution do not finish within 900 s with or without these changes (false-alarm rejects), so that case was not re-checked.

Update 18 (version 5: `j_rear_test_5.py`, `j_yolo_test_5.py`, `view_search.m`, `view_search_ros.m`, `jackal_explore.rviz`): a basic grid search replaces frontier exploration as the default, and it is published for MATLAB.
- Grid search (`--explore grid`, now the default; `--search grid` in the yolo script; `--explore frontier` is the old method): a square of `--grid-half 15` m round the start (or a circle, `--area-radius`) is cut into `--grid-cell 5` m cells. The robot visits the cell centres in lawnmower order, starting at the corner nearest to it: A* on the depth obstacle map to the centre (wide berth first), depth steering round new obstacles, one 360 deg look-round per cell (`--no-scout-turn` passes through the centres instead). A look-round marks the cell it is in as visited. A cell is skipped as blocked when an obstacle is on its centre, A* finds no way, or two drives to it were given up. A colour match too small / far to range is still a lead and is chased first. When every cell is done the result is `NOT_FOUND` with `cells`, `visited`, `blocked`, `covered_m2`. `--max-scouts` defaults to the cell count + 6 in this mode.
- For MATLAB (the engine writes them once a second to `--search-out`, default `~/jackal_sim/search`, `''` = off): `grid.csv` (cell states, row 1 = lowest y: 0 not visited, 1 current target, 2 visited, 3 blocked, 4 outside the circle), `axes.csv` (row 1 x of the columns, row 2 y of the rows), `trace.csv` (t,x,y,yaw of the robot), `route.csv` (x,y of the cells still to visit, in order), `status.csv` (one row: t,x,y,yaw,found,car_x,car_y,facing_deg,visited,blocked,total,cell), `state.txt`. Files are replaced atomically. `view_search.m` (MATLAB R2019b or later: readmatrix, xline) redraws them every second: coloured cells, the robot's trace, the cells still to visit, the robot, and the car with its facing arrow once found. `view_search('C:\path')` for a copied / shared folder. Not run in MATLAB here; the CSV files were read back with numpy in the tests.
- ROS 2 topics (grid mode, frame `--map-frame odom`): `/search/grid` (OccupancyGrid, latched, one cell = one search cell: 0 not visited, 40 target, 70 visited, 100 blocked, -1 outside), `/search/trace` and `/search/route` (nav_msgs/Path). `view_search_ros.m` reads them with the ROS Toolbox (same ROS_DOMAIN_ID as the robot); written from the toolbox's message layout, not tested. `jackal_explore.rviz` now also shows the grid, the trace and the route.
- Side fix found by this mode: the hard stop looked at a fixed strip in the middle of the picture, so a car corner just beside the line was not seen and the robot pushed against it for 6 s (119 collision steps in one sim run). It now watches a corridor of +-0.38 m round the robot's line (`CORRIDOR`), wide when close, narrow when far.
- Simulator (low-res): find-only hidden seeds 10-17 8/8 and rear approach seeds 0-5 6/6, 0 collisions (the lead rule dominated these runs: the grid order mattered little). Full sweeps with no yellow car in the world (seeds 0, 5, 12): `NOT_FOUND` after 640-955 s of sim time, 0 collisions, 10-13 of 36 cells visited, the rest blocked / unreachable because the 30 m square is bigger than the sim world. Real driving time is about 20 s per cell (drive + look-round): 36 cells is roughly 12 minutes. Not run on Gazebo / ROS 2.

Update 19 (version 6: `j_rear_test_6.py`, `j_yolo_test_6.py`): the car block is fixed once, the rear end is checked before the last metres.
- Problem: the robot sometimes arrived at the car FRONT, because one early CFV answer chose the end and nothing checked it again.
- Now: depth fixes the car block once (centre, length, axis). The robot drives to a look-from point `--check-dist 3.0` m behind the chosen end, reads that end with CFV (summed probability of the front views vs the rear views over `--check-frames 5` frames (up to 3 more while unclear), `--check-margin 0.2`), then drives the last metres. If the end reads as the FRONT, the rear is the opposite end of the same block (one flip only), and the robot goes round the car to it (A* keeps its berth round the block). An unclear answer or no CFV keeps the end. `--no-rear-check` turns it off. The final line reports `rear_check` (confirmed / flipped / uncertain / skipped) and `flips`.
- A look-from point with no room (wall, another car) is shortened by 1 m steps and skipped below 1.6 m.
- `j_yolo_test_6.py --explore ... --go-rear` now drives to the rear after the find (v5 stopped at FOUND); `--no-rear-check` is forwarded.
- Search drives use the wide obstacle corridor, the drive round the car keeps the narrow strip, so a parked car beside the path no longer blocks the final approach.
- Simulator (12 seeds, CFV stub: per-frame answers wrong at the given rate, independently): wrong 8 %: no check 11/12, check 12/12. Wrong 25 %: 8/12 without, 10/12 with. A noisy check can also flip a correct end (seed 2 at 25 %): real CFV masses are steadier than the stub's coin flips, but this was not tested with the real weights. Nothing was run on Gazebo / ROS 2.

Update 20 (version 7: `j_rear_test_7.py`, `j_yolo_test_7.py`): the CFV car box in RViz, kept, then the planner to the rear.
- As soon as CFV (rear on the image left / right) and the depth of the same frame fix the car, the robot publishes the car block in `--map-frame` on `/explore/markers`: `car_box` (translucent blue box, real length x 1.8 m), `car_box_outline` (green floor outline), `car_box_keepout` (yellow: the A* keep-out round the car), `car_rear_edge` + `car_rear_arrow` (red: the rear end), `car_rear_goal` (pink: where the robot ends up), `car_box_label` (CFV view, image side, rear-check result). The cyan path and the orange waypoint are the planner's route to that rear.
- These markers have no lifetime, so the box stays in RViz after the run. If the rear check flips the end, only the red end / goal move; the block stays.
- The block is kept as first fixed: the closer-view re-estimate while driving is off by default (`--no-keep-box` brings it back). The rear check at 3 m is what corrects an end or position error now.
- RViz: add a MarkerArray on `/explore/markers` (the supplied `jackal_explore.rviz` already has it).

Update 21 (version 8: `j_rear_test_8.py`, `j_yolo_test_8.py`): after the robot reaches the rear and is aligned, it reverses `--backup-distance 0.5` m (slow, heading held). The camera looks forward, so the reverse is shortened to stop 0.35 m before a blocked cell of the obstacle map, and it ends (still ARRIVED) if the robot stops moving for 1.5 s and the run is DONE. `--backup-distance 0` stays at the end of the plan. `behind_m` in the ARRIVED line is measured after the reverse (about 1.5 m with the default 1.0 m clearance).

Update 22 (version 9: `j_rear_test_9.py`, `j_yolo_test_9.py`): number plate at the rear, locally.
- ONLY after the robot has reached the rear and finished the 0.5 m reverse: the plate detector (`open-image-models` yolo-v9-t-384, ONNX, CPU) looks at `--plate-frames 6` frames, the best crops go to PaddleOCR-VL-1.5; two agreeing reads stop the OCR (`--plate-reads 3` at most). Nothing runs while searching or driving. The run still ends as `ARRIVED`, now with `plate`, `plate_status`, `plate_conf`, `plate_reads`, `plate_box`.
- The models are only LOADED earlier, in a background thread while the robot drives the last part (`--plate-preload nav`); `arrival` loads them only at the rear (least memory, the robot waits); `now` at start.
- Edge: `--plate-dtype bf16|fp16`, `--plate-device`, `--plate-threads`, `--plate-providers CUDAExecutionProvider`, `--plate-offline`; the CFV network is released at the rear (`--plate-keep-cfv` keeps it). `--no-plate` switches the stage off; missing packages skip it.
- `python3 j_rear_test_9.py --plate-selftest` = your benchmark.py + test_plate.py (detector, FPS, OCR of a synthetic plate); `--plate-image plate.jpg` saves the best crop.
- Tests: 10 new unit tests (stub detector / OCR); the simulator run (8 seeds) arrives with the plate text 8/8. The real detector was run (found the synthetic plate, 0.87, about 29 fps on two CPU cores); the OCR model could not be downloaded in the test sandbox, so the OCR path ran only with a stub.

Update 23 (version 10: `j_rear_test_10.py`, `j_yolo_test_10.py`): plate text identification starts when OpenVINO has recognised the car colour AND type; text identified = box + stop.
- `--plate-start colour` (default): the moment the OpenVINO detector (+ CLIP) has recognised a car of the asked colour and type, the plate OCR is switched on: the models load in the background, the plate detector looks inside the boxes of such cars (at most one detection per `--plate-period 0.5` s) and the best crops (at least `--plate-min-px 40` wide) are read in the background, one OCR at a time.
- The moment the text is identified (`--plate-confirm 1`: the first valid read; 2 is safer) it is drawn with its bounding box in the camera picture (`/live/annotated_image` and the `--show` window: green box, text above it, text in the bottom bar) and the ROBOT STOPS. The run ends as `PLATE_READ` with `plate`, `plate_conf`, `plate_reads`, `plate_box`, `behind_m` / `lateral_m` (when the car block is known), `rear_reached=False`. With `--show` the window stays `--plate-show-s 30` s so the picture can be read.
- `--no-plate-stop` keeps driving to the rear instead (final check there, `ARRIVED` with the plate). Find-only (`FOUND`) never stops on the plate; it reports the reads so far. `--plate-start rear` = v9 (nothing before the rear).
- Cost: the detector is cheap (about 30 fps on two CPU cores), the OCR model is not (about 3.6 GB in fp32 on CPU, loaded as soon as colour and type match). On a small computer use `--plate-dtype bf16` or `--plate-start rear`.
- Tests: 190 pass (new: colour AND type needed, stop on the text, box and text drawn, no-stop and find-only). Simulator 6/6 (stops on the text 2-3 m behind the car) and 4/4 with `--no-plate-stop`. OCR itself only tested with a stub.
(Update 23, continued) The plate models are now prepared BEFORE the robot starts (`--plate-preload now`, default): the OCR model is downloaded once into `~/jackal_sim/models/PaddleOCR-VL-1.5` (`--plate-ocr-dir`, about 2 GB) and then loaded from that folder, offline. The detector and the OCR model are loaded and tested at start; if a package or a model is missing or fails, a loud `THE PLATE STEP IS OFF` block with the reason is printed and the robot runs without plates. While plates are seen but the OCR cannot read, the mission says why (`NO TEXT CAN BE READ: ...`). Tests: 192 pass (download once / offline / hub name, OCR-missing warning).
(Update 24) Plate OCR engine: default `--plate-ocr fast` = fast-plate-ocr `cct-xs-v2-global-model` (3 MB ONNX, about 3 ms per read, ~100 MB RAM; read both test plates NYC1898 and ABC0123 correctly). PaddleOCR-VL-1.5 stays as `--plate-ocr paddle` (about 2-4 GB free memory; it was killed by the out-of-memory killer on a 3.8 GB computer; auto bf16 when less than 8 GB is free). New `j_plate_view_1.py`: plate reader for manual (teleop) driving, never commands the robot. Headless OpenCV no longer crashes the viewer; numpy-2 compatibility shim before the OCR libraries are imported.
(Update 25) `--plate-enhance on` (default): contrast stretch + CLAHE on every plate crop before the OCR. A grey, washed-out Gazebo plate read as `1LC1898` raw and `NYC1898` enhanced. The viewer shows the enhanced crop as a small inset (top right).
(Update 26, version 11: `j_rear_test_11.py`, `j_yolo_test_11.py`) The plate identification (fast-plate-ocr + contrast enhancement) is part of the local exploration (`j_yolo_test_11.py --explore`, find-only): colour recognised -> OCR on -> text and box in the camera picture -> the robot stops (PLATE_READ, car_xy when known); `--no-plate-stop` = report it in FOUND. v10 files removed; `j_plate_view_1.py` imports v11. 208 tests pass; simulator: rear 4/4, `--no-plate-stop` 3/3, find-only 4/4.
(Update 27) The plate identification is also in the teleop viewer `j_yolo_test_11.py` (no `--explore`): plate boxes + text in the picture, the identified number in the label of the vehicle it sits on, `--no-plate` to switch it off; `--source image / video` works too. The viewer code (`PlateViewer`, `load_plate_engine`) moved into `j_rear_test_11.py` and is shared with `j_plate_view_1.py`. Uploaded `j_rear_test_8.py` / `j_yolo_test_8.py` checked against v11: v11 is v8 plus the later versions, nothing of v8 is lost. 212 tests pass.
(Update 28) New single file `j_all_test_11.py` = `j_rear_test_11.py` (engine) + `j_yolo_test_11.py` (viewer and --explore front end): local exploration, rear approach, plate identification and the teleop viewer in one module, no cross-file import; `rear` as first word gives the engine command line. Bug fix (in `j_rear_test_11.py` too): with the plate packages missing the start-up crashed with a TypeError (missing `+` between two strings) instead of printing the 'plate step is off' notice; tests now compile every source with SyntaxWarning as error and run that path. The 214 tests pass on both layouts.

(Update 29) Two fixes in `j_rear_test_11.py` / `j_yolo_test_11.py` / `j_all_test_11.py`. (a) rqt_image_view: the annotated picture is published on both `/live/annotated_image` and `/yolo/annotated_image` by every mode, and a headless run keeps the node up for 10 s after the end while somebody is subscribed (the plate-read hold applies too). (b) "Front taken for the rear": the rear check now (1) averages `--check-frames` 5 (was 3) frames and keeps looking, up to 3 more, while front and rear are within `--check-margin` of each other; (2) uses a number plate detected inside the car box on that end (2 detections) as a second sign that the end is the rear when CFV stays unsure (`--no-plate-cue` switches it off; a car with a front plate can fool it, so it is only a tie-break); (3) if the other end after a flip also looks like a front, goes back to the end that looked more like a rear; (4) prints a loud `THE REAR IS NOT VERIFIED` line when nothing settles it; (5) the disagreement line (first frame / best view) now shows both CFV percentages, and the FOUND result has `rear_conf` and `first_frame_conf`. Find-only (explore) still reads the orientation from CFV alone: only `--go-rear` runs the 3 m check. 224 tests pass.

(Update 30) `--plate-start always` is the new default: the plate view is on from the first frame. Models are loaded before the robot starts (as before); from the first camera frame the plate detector runs every `--plate-period` s on the whole picture and every plate gets a yellow box in `/live/annotated_image` and `/yolo/annotated_image`, with the "PLATE: watch (n seen, m read)" bar at the bottom, also while the robot is still searching. The text is read (and the robot stops on `PLATE_READ`) only for a plate that lies on a car of the asked colour AND type, so a plate of another car is shown but never read. `--plate-start colour` (v10: on only after the car is recognised) and `--plate-start rear` (v9) still work. 226 tests pass.

(Update 31) Plate hold: when a plate on the asked car (colour AND type) is in the picture, the robot stands still for up to `--plate-try-s` 5 s and reads the number (OCR in the background, up to `--plate-reads` reads). If the text is identified it carries on as before (stop on `PLATE_READ`, or on with the path with `--no-plate-stop`); if it is not identified in 5 s (or all reads are used up), the log says `the plate number could not be read in N s: giving it up and going on with the rest of the path` and the path goes on (the state's time limit does not run while it stood; the background reads continue while it drives). Once per run; `--plate-try-s 0` = never stop for it (v11 behaviour). Not in the states where the robot already stands (WAIT, CFV, DEPTH, PLAN, CHECK, SIDE, LOOK, ONESHOT, PLATE). 230 tests pass.

(Update 32) v12 = new files `j_rear_test_12.py`, `j_yolo_test_12.py`, `j_all_test_12.py` (v11 stays as it was; `j_plate_view_1.py` now takes the newest of v12 / v11 it finds). The v8 behaviour (grid search, colour + type lock, CFV orientation, A* to the rear, reverse) is all still there; what is new on top of v11 is that the plate OCR is ALWAYS on and ANY plate counts: `--plate-scope any` (default). From the first frame every plate is boxed; the moment a readable plate (detector confidence >= 0.5, >= `--plate-min-px` 40 px wide) is in the picture the robot stands still for up to `--plate-try-s` 5 s and reads the number; identified -> the run ends `PLATE_READ` with the number; not readable in 5 s -> it goes on with the rest of the path and stops again for the next new readable plate after `--plate-rehold-m` 1.5 m of driving, at most `--plate-holds` 3 stops per run. `--plate-scope car` = v11 (only a plate on a car of the asked colour AND type). 234 tests pass.

(Update 33) v13 = `j_rear_test_13.py`, `j_yolo_test_13.py`, `j_all_test_13.py` (v11 and v12 stay as they were): NO next best view. The run is local exploration (grid search) -> colour + type lock -> CFV on the very frame that completed the lock (rear side, facing_deg, rear_xy) -> FOUND, with the plate detection and OCR on from the first camera frame (v12 rules: a readable plate stops the robot for up to `--plate-try-s` 5 s and the number is read; the run then ends `PLATE_READ`). The robot never drives to a better viewpoint: `--best-view` (find-only best view) and `--nbv` (next best view) are OFF by default and bring the old behaviour back; `--no-best-view` / `--no-nbv` still work. When CFV cannot name the side in the first frame the same car gets `--side-tries` more frames from where the robot stands; after that FOUND is reported without the side. `--go-rear` without `--nbv` falls back to the old blind side-steps. 237 tests pass.

(Update 34) v14 = `j_rear_test_14.py`, `j_yolo_test_14.py`, `j_all_test_14.py` (v11-v13 stay as they were): fixes "the robot does not reach the rear". Cause: from v12 on the plate view was always on and `--plate-scope any` + `--plate-stop` made the first readable plate (even on another car) end the run as `PLATE_READ` while the robot was still in NAV. Now `--plate-stop` and `--plate-scope` default to `auto` (`resolve_plate_defaults`): locating only (`--find-only`) = stop on any plate (v12 rule); going to the rear = no stop on the way and only plates on the target car count. The front end `--explore` goes to the rear by default (`--find-only` = locate only, `--go-rear` still accepted). Closed-loop simulator, 12 seeds: ARRIVED 1.5 m behind the bumper with 0 deg heading error (v13: 2.9 m short, 15 deg), same 9/12 success rate. 241 tests pass (151 on the merged `j_all_test_14.py`).

(Update 35) v15 = `j_rear_test_15.py`, `j_yolo_test_15.py`, `j_all_test_15.py`, built on v12 (not on v13/v14): PLATE FALLBACK. When the plate cannot be read at the rear, the robot tries other views at that end (`--plate-first-views`, default `here`; `here,back,close` adds a small extra reverse `--plate-alt-back 0.6` and a close-up `--plate-alt-close 0.85`), then treats that end as the FRONT, drives round the car along its side to the opposite end (A* round the car block, `PLAN -> NAV`), turns to face it, reverses the usual 0.5 m and reads the plate there with `--plate-views` (default `here,back,close`). New state `PMOVE` for the small straight moves; new result keys `plate_end`, `plate_tries`, `rear_flipped_by_plate`, `plate_both_ends_failed`. `--no-plate-fallback` / `--no-plate-other-end` switch it off. Simulator: robot sent to the wrong end -> no plate -> round the car -> plate read at the true rear, 0 collisions; 245 tests (155 on the merged `j_all_test_15.py`); standard 12-seed simulation 10/12.

(Update 36) v16 = `j_rear_test_16.py`, `j_yolo_test_16.py`, `j_all_test_16.py` (v15 + live number identification): the live plate reader of the teleop viewer (`PlateViewer`) now also runs in the mission (`--explore`, `rear`). Every plate in the camera picture is detected about every `--plate-live-period 0.25` s and read all the time in a background thread; the annotated picture (`/live/annotated_image`, `/yolo/annotated_image`, `--show`) shows each plate box with the number read so far (`ABC123D ?` while unsure, green after `--plate-live-confirm 2` agreeing reads), the crop the OCR reads in the top right corner and a bottom bar; the terminal prints `[plate] read ...` and `*** PLATE IDENTIFIED` and the picture is saved to `~/jackal_sim/plates` (`--plate-live-dir`). It only displays: the mission keeps its own plate rules. `--no-plate-live` switches it off. 247 tests pass (157 on the merged file).
