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

## Simulation workflow (Gazebo)

Each block below is its own terminal. Every terminal starts with `source /opt/ros/jazzy/setup.bash`.

**1. Launch the world**

```bash
source /opt/ros/jazzy/setup.bash
export GZ_SIM_RESOURCE_PATH="$HOME/jackal_sim/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
gz sim -r ~/jackal_sim/worlds/jackal_lab_new.sdf
```

**2. Spawn the Jackal and its camera**

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch clearpath_gz robot_spawn.launch.py \
  world:=jackal_lab_new \
  setup_path:="$HOME/clearpath" \
  x:=0.0 y:=-5.0 z:=0.3 yaw:=0.0
```

To take the Jackal out of the world again (for example to respawn it):

```bash
gz service -s /world/jackal_lab/remove \
  --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 3000 \
  --req 'name: "j100_0000/robot" type: MODEL'
```

**3. Spawn the cars**

A Prius:

```bash
ros2 launch ros_gz_sim gz_spawn_model.launch.py \
  world:=jackal_lab \
  file:="$HOME/jackal_sim/models/prius_hybrid/prius_static.sdf" \
  entity_name:=prius_01 \
  x:=5.0 y:=2.0 z:=0.1 yaw:=0.0
```

The other cars are static models with one mesh each. This is `model4.sdf`; the `<pose>` in the visual puts the car at x = -4, y = 8:

```xml
<?xml version="1.0"?>
<sdf version="1.9">
  <model name="car_04">
    <static>true</static>
    <link name="body">
      <visual name="car_visual">
        <pose>-4 8 0 1.5708 0 1.5708</pose>
        <geometry>
          <mesh>
            <uri>model://car_01/meshes/lambo.glb</uri>
            <scale>1.3 1.3 1.3</scale>
          </mesh>
        </geometry>
      </visual>
    </link>
  </model>
</sdf>
```

Save each car as `~/jackal_sim/models/car_01/model.sdf`, `model2.sdf` ... `model5.sdf`, then spawn them:

```bash
ros2 launch ros_gz_sim gz_spawn_model.launch.py world:=jackal_lab_new \
  file:="$HOME/jackal_sim/models/car_01/model.sdf"  entity_name:=car
ros2 launch ros_gz_sim gz_spawn_model.launch.py world:=jackal_lab_new \
  file:="$HOME/jackal_sim/models/car_01/model2.sdf" entity_name:=car_02
ros2 launch ros_gz_sim gz_spawn_model.launch.py world:=jackal_lab_new \
  file:="$HOME/jackal_sim/models/car_01/model3.sdf" entity_name:=car_03
ros2 launch ros_gz_sim gz_spawn_model.launch.py world:=jackal_lab_new \
  file:="$HOME/jackal_sim/models/car_01/model4.sdf" entity_name:=car_04
ros2 launch ros_gz_sim gz_spawn_model.launch.py world:=jackal_lab_new \
  file:="$HOME/jackal_sim/models/car_01/model5.sdf" entity_name:=car_05
```

Remove a car (change the name):

```bash
gz service -s /world/jackal_lab/remove \
  --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 5000 \
  --req 'name: "car_04", type: MODEL'
```

**4. Clock bridge** (the scripts use simulation time)

```bash
ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
```

**5. Check the odometry**

```bash
ros2 topic echo /j100_0000/platform/odom --once \
  --qos-reliability reliable --qos-durability transient_local
```

**6. Optional helpers**

```bash
# keyboard teleop
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p stamped:=true -p frame_id:=base_link -p speed:=0.2 -p turn:=0.4 \
  -r cmd_vel:=/j100_0000/platform/cmd_vel

# camera viewer
ros2 run rqt_image_view rqt_image_view
```

## Run

Run the mission from the folder that holds the scripts:

```bash
cd ~/jackal_sim/scripts
source /opt/ros/jazzy/setup.bash && source ~/jackal_sim/smolvlm_venv/bin/activate

# Preview: finds the car and PRINTS / DRAWS the plan. The robot never moves.
python3 j_rear_test_8.py --ns /j100_0000 --colour gray --show

# The real run: search, find, check, drive to the rear, reverse, done.
python3 j_rear_test_8.py --ns /j100_0000 --colour gray --execute --show --speed 1

# With a car type as well (sedan, suv, coupe, hatchback, 'pickup truck', van)
python3 j_rear_test_8.py --ns /j100_0000 --colour yellow --car-type sedan --execute --show

# Find only: stops at the first confirmed car and prints type, colour, orientation, rear position
python3 j_yolo_test_8.py --ns /j100_0000 --explore --colour gray --show

# The same search, then the rear approach
python3 j_yolo_test_8.py --ns /j100_0000 --explore --go-rear --colour gray --show

# YOLO viewer only, you drive with teleop
python3 j_yolo_test_8.py --ns /j100_0000 --show --colour gray --type car
```

Earlier baselines from this project, run the same way:

```bash
python -u ~/Downloads/cv_detection.py --execute --speed 0.05 --cfv-confidence 0.70 --confirm-frames 1 --front-axis-deg -90
python3 test1.py --target "blue sedan" --ns /j100_0000 --execute --max-linear 0.3 --cfv-confidence 0.70
```

`--car-type` (rear script) takes `sedan`, `suv`, `coupe`, `hatchback`, `pickup truck`, `van`. YOLO11n only knows the COCO classes (`car`, `truck`, `bus`, `motorcycle`), so the `--type` flag of `j_yolo_test_8.py` takes those only.

Common switches:

| Flag | Default | Meaning |
|---|---|---|
| `--execute` | off | Move the robot. Without it nothing is commanded. |
| `--speed` | 0.5 | Maximum forward speed (m/s). Start low (0.3 to 0.5) on the first runs. |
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
