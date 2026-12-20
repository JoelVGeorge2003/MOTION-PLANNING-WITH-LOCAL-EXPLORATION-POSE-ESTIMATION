# Jackal text-guided car search (ROS 2 Jazzy + Gazebo)

Demo video:  https://youtu.be/Yq24T909zCo
# j_all_test_16.py

One file for the Clearpath Jackal j100 (ROS 2 Jazzy, Gazebo, namespace `/j100_0000`):
explore the area, find a car by colour (and type), drive to its **rear**, and read its **number plate**, live.

Version 16 = v12 + the plate fallback (v15) + live number identification (v16).

## What it does

1. **Explore.** Grid search of the area with local exploration until a car of the asked colour is seen.
2. **Orientation.** CFV and depth fix which end of the car is the rear and where the car block is.
3. **Rear check.** The robot looks at the chosen end from 3 m away (`--check-dist`) and flips it once if it looks like the front.
4. **Go to the rear.** A* round the car, align with it, reverse a little (`--backup-distance`).
5. **Read the plate.** If the number cannot be read at that end, it tries a small reverse and a close-up, then treats that end as the front and goes round the car along its side to the other end.
6. **Live plate reading, the whole time.** Every plate in the camera picture gets a box with the number read so far (`ABC123D ?` while unsure, green once 2 reads agree), and the crop the OCR reads is shown in the top right corner.

## Setup

```bash
source /opt/ros/jazzy/setup.bash
source ~/jackal_sim/smolvlm_venv/bin/activate
pip install open-image-models onnxruntime fast-plate-ocr      # the plate packages, once
python3 j_all_test_16.py --selftest                           # no robot needed; prints "selftest PASSED"
```

## Run

Full run: explore, car, rear, plate.
```bash
python3 j_all_test_16.py --ns /j100_0000 --explore --go-rear --colour yellow --show --no-plate-stop --plate-scope car --plate-first-views here,back,close
```
`--no-plate-stop --plate-scope car` is needed for the rear drive. Without them, the first readable plate, even on another car, ends the run as `PLATE_READ` before the rear.

Only locate the car and read the first plate, then stop:
```bash
python3 j_all_test_16.py --ns /j100_0000 --explore --colour yellow --show
```

Other modes:
```bash
python3 j_all_test_16.py --ns /j100_0000 --explore --colour yellow --no-move --show   # dry run, the robot is never commanded
python3 j_all_test_16.py --ns /j100_0000 --show --colour yellow --type car            # teleop viewer: you drive, the robot is never commanded
python3 j_all_test_16.py --source photo.jpg                                           # no ROS: one picture, video or camera index
python3 j_all_test_16.py rear --colour yellow --car-type sedan --execute --show --no-plate-stop --plate-scope car   # engine command line
```

## Watching it

`--show` opens a window if OpenCV has GUI support. With the headless build, use:

```bash
ros2 run rqt_image_view rqt_image_view /live/annotated_image    # camera picture with car, plate boxes, numbers
ros2 run rqt_image_view rqt_image_view /yolo/annotated_image    # the same picture under the viewer's name
```
The terminal prints `ready: EXECUTING` once odometry and camera frames arrive, then the state changes, `[plate] read ...` lines, and `*** PLATE IDENTIFIED`. Plate pictures are saved to `~/jackal_sim/plates`.

## Useful flags

| Flag | Meaning | Default |
|---|---|---|
| `--colour` | colour of the car to find | required |
| `--go-rear` | after finding the car, drive to its rear | off (locate only) |
| `--no-move` | dry run | off |
| `--speed` | maximum speed, m/s | 0.5 |
| `--no-plate-stop` | do not end the run when a plate is read on the way | stops |
| `--plate-scope any/car` | which plates count: any plate, or only plates on the asked car | any |
| `--plate-try-s` | seconds the robot stands still to read a plate that is in view | 5 |
| `--plate-first-views` | views tried at the first end: `here`, `back` (small reverse), `close` (close-up) | `here` |
| `--plate-views` | the same at the other end of the car | `here,back,close` |
| `--plate-alt-back` / `--plate-alt-close` | extra reverse (m) / close-up distance from the bumper (m) | 0.6 / 0.85 |
| `--no-plate-fallback` | never try other views or the other end | fallback on |
| `--no-plate-other-end` | try other views but never drive round the car | other end on |
| `--no-plate-live` | switch the live number reading off (saves CPU) | live on |
| `--plate-live-period` | seconds between live plate detections | 0.25 |
| `--check-dist` | distance of the rear check from the chosen end, m | 3 |
| `--no-best-view`, `--no-nbv` | switch off the best-view and next-best-view steps | on |

`python3 j_all_test_16.py --help` lists every flag.

## Result

The run ends with one of these:

- `ARRIVED`: the robot is at the rear. The result gives `plate`, `plate_status`, `plate_end` (first or other end), `rear_flipped_by_plate` and `plate_tries`.
- `PLATE_READ`: a plate was read on the way and `--plate-stop` ended the run. The robot is not at the rear.
- `FOUND`: the car was located (`--find-only` runs).
- `NOT_FOUND`, `ABORTED` or `ERROR`: the log line above the result says why.

If the plate is unreadable at both ends, the run still ends `ARRIVED` with `plate_both_ends_failed`.

## If the robot does not move

Look for `ready: EXECUTING` in the first lines of the output.

- No `ready:` line: the mission is still waiting for odometry or a camera frame. Check the topics with `ros2 topic hz`.
- `ready: PREVIEW only`: you passed `--no-move`.
- `Odometry stale` or `ABORTED`: the log line gives the reason.

## Notes

- Tested with the offline simulator and unit tests only. It has not been run in Gazebo or ROS 2 from here.
- `j_plate_view_1.py` is a separate plate viewer for a single picture or a live camera. It uses the newest engine file in its folder.
- On a 3.8 GB machine, `--no-plate-live` is the first thing to try if it runs slowly.
