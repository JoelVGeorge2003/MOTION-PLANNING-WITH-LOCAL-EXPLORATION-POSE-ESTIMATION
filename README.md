# Jackal car search and rear approach

A Clearpath Jackal (j100) finds a car by **colour and type**, works out which way the car faces, and drives to the **rear** of the car. It uses YOLO11n, a CLIP type check, a car-orientation network (CFV) and a depth camera. It runs on ROS 2 Jazzy and was written for Gazebo.

```
search the area  ->  find the described car  ->  read its orientation (CFV)
      ->  fix the car block from depth  ->  draw the box in RViz
      ->  A* to a look-from point, check the rear end  ->  A* to the rear
      ->  align  ->  reverse a little  ->  DONE
```

> **Status.** The logic is tested with unit tests and a 2-D simulator stub (no ROS, no Gazebo). It has **not yet been run on Gazebo or on a real Jackal**, and the real CFV weights were not part of the simulator tests. Treat the first runs as preview runs (see [Safety](#safety)).

## Files

| File | What it is |
|---|---|
| `j_rear_test_8.py` | The whole mission in one file: detector, colour and type check, CFV, depth car pose, grid search, A*, rear check, RViz and MATLAB publishers, ROS 2 node. |
| `j_yolo_test_8.py` | Thin front end: YOLO11n viewer (type and colour of every vehicle) and `--explore` find-only search. With `--go-rear` it hands over to the full rear approach. Needs `j_rear_test_8.py` in the same folder. |
| `view_search.m`, `view_search_ros.m` | MATLAB viewers for the grid search (from CSV files, or live from ROS 2 topics). |
| `jackal_explore.rviz` | RViz layout: search grid, trace, route, car box, path. |
| `tests/` | Unit tests and the simulator. |

## Setup

```bash
source /opt/ros/jazzy/setup.bash
source ~/jackal_sim/smolvlm_venv/bin/activate     # your venv
pip install numpy opencv-python ultralytics open_clip_torch timm torch torchvision pillow openvino huggingface_hub
```

ROS 2 Jazzy (`rclpy`, `sensor_msgs`, `nav_msgs`, `geometry_msgs`, `visualization_msgs`) comes from the system install, not pip.

Models:

* **YOLO11n** at `~/jackal_sim/yolo11n.pt` (or `--weights`). It is exported to OpenVINO once, next to the file.
* **MobileCLIP / CLIP** for the car type (downloaded by `open_clip` on first use).
* **CFV** `fort-cyber/Car-orientation-image` (`convnext-multi-weak.pth`), downloaded from Hugging Face on first use and loaded in a background thread at start.

Check the install without a robot:

```bash
python3 j_rear_test_8.py --selftest
python3 j_yolo_test_8.py --selftest
```

## Run

Start the Jackal in Gazebo first (namespace `/j100_0000`). Topics used: colour image, depth image, camera info and odometry under that namespace (change with `--color-topic`, `--depth-topic`, `--info-topic`, `--odom-topic`).

```bash
# 1. Preview: finds the car and PRINTS / DRAWS the plan. The robot never moves.
python3 j_rear_test_8.py --ns /j100_0000 --colour yellow --car-type sedan --show

# 2. The real run: search, find, check, drive to the rear, reverse, done.
python3 j_rear_test_8.py --ns /j100_0000 --colour yellow --car-type sedan --execute --show

# 3. Find only (stops at the first confirmed car, prints type, colour, orientation, rear position)
python3 j_yolo_test_8.py --ns /j100_0000 --explore --colour yellow --show

# 4. The same search, then the rear approach
python3 j_yolo_test_8.py --ns /j100_0000 --explore --go-rear --colour yellow --show

# 5. YOLO viewer only, you drive with teleop
python3 j_yolo_test_8.py --ns /j100_0000 --show --colour yellow --type car
```

`--car-type` (rear script) takes `sedan`, `suv`, `coupe`, `hatchback`, `pickup truck`, `van`. YOLO11n only knows the COCO classes (`car`, `truck`, `bus`, `motorcycle`), so the `--type` flag of `j_yolo_test_8.py` takes those only.

Common switches:

| Flag | Default | Meaning |
|---|---|---|
| `--execute` | off | Move the robot. Without it nothing is commanded. |
| `--speed` | 0.5 | Maximum forward speed (m/s). |
| `--explore` | `grid` | `grid`, `frontier`, `random`, `linear`. |
| `--grid-cell`, `--grid-half` | 5, 15 | Cell size and half side of the search square (m). |
| `--rear-clearance` | 1.0 | Final distance behind the rear bumper (m). |
| `--check-dist`, `--check-frames`, `--check-margin` | 3.0, 3, 0.2 | The front/rear check before the final approach. |
| `--no-rear-check` | check on | Skip that check. |
| `--backup-distance` | 0.5 | Reverse after reaching the rear (m). `0` = stay. |
| `--no-keep-box` | box kept | Let closer views move the car box again. |
| `--avoid-dist` | 1.4 | Depth obstacle avoidance distance (m). |
| `--no-rviz` | publish | Do not publish the RViz topics. |

`python3 j_rear_test_8.py --help` lists everything.

## How it works, step by step

1. **Search.** A basic grid search cuts a square round the start into 5 m cells and visits the cell centres in lawnmower order (A* on the depth obstacle map, depth steering round new obstacles). The robot turns 360 degrees in each cell. Cells already looked at are never revisited; unreachable cells are skipped. Frontier exploration is available with `--explore frontier`.
2. **Identify.** YOLO11n (OpenVINO) finds vehicles. A box matches when its body colour (CIELAB blob test) is the asked colour and its CLIP type is the asked type. Colour is checked first because it is cheap. A small match becomes a lead that the next drive heads towards, until the car is big enough to type.
3. **Orient.** The robot stops on the matching frame. CFV looks at the picture and its mirror image and names the view (front, front-left, side, rear-left, rear, ...). From the view it knows on which side of the picture the rear is.
4. **Fix the car block.** The depth of that same frame, with the odometry of that instant, gives the car's centre, length and axis. CFV tells which end of the block is the rear. If the picture is not good enough (car cut by the edge, orientation unclear) the robot first drives to a next best view.
5. **Draw the box in RViz.** The block is published on `/explore/markers` and kept: translucent box, floor outline, the A* keep-out outline, the rear end in red with an arrow, the final goal, and a label.
6. **Rear check.** A* goes to a look-from point 3 m behind the chosen end. CFV reads that end over three frames (summed front-view and rear-view probability). If it reads as the front, the rear is the opposite end of the same block (one flip only). If it is unclear, the end is kept. A look-from point with no room is moved 1 m closer, then skipped.
7. **Reach the rear.** A* goes round the inflated car box to a point 1 m behind the rear bumper, turns to face the car and aligns.
8. **Reverse and finish.** The robot reverses 0.5 m, stopping early at a blocked map cell or if it stops moving, then reports `ARRIVED`.

Obstacle avoidance runs on the depth image throughout. The robot stops when something is in a narrow strip in front of it, and gives up a path when it has been pinned for 6 s.

## Outputs

Final line, one of `ARRIVED`, `NOT_FOUND`, `PREVIEW`, `ABORTED`, `ERROR` (and `FOUND` in find-only mode), with the car's colour, type, view, rear side, facing angle, `rear_check`, `flips` and the distance behind the bumper. Find-only mode also prints a body-style guess (size class from the box, since YOLO11n has no sedan/SUV classes).

ROS 2 topics:

| Topic | Content |
|---|---|
| `/live/annotated_image` | What `--show` displays. |
| `/explore/markers` | Search cells, car box, rear goal, labels (MarkerArray). |
| `/explore/map`, `/explore/path` | Obstacle map and the planned path. |
| `/search/grid`, `/search/trace`, `/search/route` | Grid search state, for MATLAB. |

RViz: `rviz2 -d jackal_explore.rviz` (fixed frame `odom`, or your `--map-frame`).

MATLAB: the search is written as CSV files into `--search-out`. `view_search.m` plots them; `view_search_ros.m` follows the ROS 2 topics live.

## Tests

```bash
python3 -m pytest -q tests
python3 tests/run_rear_sim.py --stats 12 --first 0 --visible-ok --res 1 --wrong-cfv 0.08
```

The simulator is a 2-D parking lot with a depth stub and a CFV stub. `--wrong-cfv P` makes a fraction `P` of the CFV answers wrong, to measure the rear check. With the default 8 % error the rear approach reached 12 of 12 runs. With 25 % wrong answers, 10 of 12 with the check against 8 of 12 without it.

## Safety

* Run **without `--execute` first**. It prints and draws the plan and moves nothing.
* Keep the emergency stop (or teleop override) in reach for the first real runs. `q` in the window or Ctrl+C stops the mission.
* The camera looks forward, so the final reverse only knows what the depth camera saw on the way in.

## Known limits

* Not yet run on Gazebo or hardware.
* YOLO11n has no sedan/SUV classes. The type comes from CLIP; the body-style guess in find-only mode is only a size class.
* The car box is fixed from one frame and is corrected only by the rear check (and by `--no-keep-box`).
* One car is handled at a time; the first confirmed match is used.
