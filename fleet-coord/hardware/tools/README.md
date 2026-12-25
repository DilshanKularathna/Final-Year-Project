# Camera localization and go-to-point (2 robots, phone, laptop)

Goal of this stage: **click a point on the map and a robot drives there, guided by the phone camera.** Every later stage (dispatch, people, the proposed method) sits on top of this.

Do the robot bring-up in `../README.md` first (firmware flashed, `motion_test.py` working).

## 0. Setup (once)
```
pip install -r requirements.txt          # from the repo root
cd hardware/tools
cp arena.example.json arena.json
```
Edit `arena.json`: phone stream URL (step 1), robot IPs, arena size in metres.

**Floor coordinates:** stand at the edge of the arena, facing it. Origin = the near-left corner, **x to the right, y away from you**, metres. Angles are counter-clockwise from +x. Write the arena size into `arena.x_max` / `arena.y_max`.

## 1. Phone as the overhead camera
- **Android:** the "IP Webcam" app → *Start server* → URL `http://<phone-ip>:8080/video`.
- **iPhone or Android:** "DroidCam" also works (Wi-Fi URL typically `http://<phone-ip>:4747/video`).
- Phone and laptop on the **same network as the robots**.
- In the app: **turn off video stabilization** (it shifts the image and breaks the calibration), lock focus and exposure if the app allows, landscape, 1280×720 (higher resolution lowers the frame rate and adds latency).
- Mount it high, looking down at an angle over the whole arena. A temporary mount is fine. **If the phone moves, redo step 4.** Keep it on a charger.

## 2. Tags
- Black square **10–12 cm** (tested: below 8 cm, tags at the far side of the arena stop being detected), with a white border at least 1.5 cm wide. Matte paper; gloss reflects the lights.
- Stick each tag **flat and centred** on the robot's top. Its rotation doesn't matter (step 6 measures it).

Check the stream and find your tags' dictionary and IDs:
```
python find_tags.py --source http://<phone-ip>:8080/video
```
Press `d` to scan, `s` to save the dictionary. Put each robot's tag ID into `arena.json` (`robots.1.tag_id`, `robots.2.tag_id`).

## 3. Floor grid (ground truth)
Tape 6–9 crosses on the floor at measured positions, spread over the **whole** arena including near the corners (e.g. a 3 × 3 grid). Measure them carefully: these points are the ground truth for camera accuracy in the thesis. Around each cross, tape a robot-sized square (~17 × 17 cm) so a robot can be placed centred on it.

## 4. Calibrate the tag plane
```
python calibrate_tag_plane.py --tag <robot 1 tag id>
```
Place the robot on a cross, press SPACE, type the cross coordinates (`x y`). Repeat for every cross. Press `f` to see the fit error, `s` to save. **Target: under 2 cm rms.** If one point is much worse than the others, it's usually a typo or the robot was off-centre: `u` undoes the last point.

(This calibrates the plane at tag height. Mapping tags through a floor calibration instead would put robots 11–20 cm off with an angled camera — measured in `tests/test_localization.py`.)

## 5. Check it
```
python live_view.py
```
Put a robot on a spot you measured but **didn't** use for calibration and compare. Print poses with `p`. Record a few of these checks — that's your camera-accuracy table for the thesis.

## 6. Heading offset (each robot)
Needs ~30 cm of clear floor in front of the robot.
```
python calib_heading.py --robot 1
python calib_heading.py --robot 2
```
The robot drives forward and back; the offset is saved. Afterwards, in `live_view.py` the heading arrow should point where the robot's front points.

## 7. Go to point
```
python go_to_point.py --robots 1 --speed 0.10     # first runs: one robot, slow
python go_to_point.py --speed 0.15                # both robots
```
Left-click on the map = drive there (keeps heading); right-click = turn to face the click; `1`/`2` select the robot; SPACE stops all; `e` e-stop, `r` release; `q` quit.

Safety built in: a robot stops if its tag isn't seen for 0.4 s, if it leaves the arena, or if it is about to drive into the other robot (within 30 cm). The firmware also stops it if this program stops sending.

**If both robots show "blocked by …":** their paths cross. Click one of them to a point away from the other. The simple guard prevents collisions but doesn't plan around them; that's the job of the planner in the next stage.

Every run writes `logs/go_to_point_<time>.csv` (pose, target, command, status at 20 Hz).

## Expected numbers (from tests with a simulated camera and robots)
| | Simulated | Real (expect worse) |
|---|---|---|
| Tag-plane position error | 0.1 cm mean, 0.2 cm max | 1–2 cm (placement, lens distortion) |
| Heading error | 0.6° mean, 2.8° max | a few degrees |
| Go-to-point final error | 2.2 cm (with 150 ms camera latency, 20 % slow motors, dead zone) | 3–5 cm |

## Troubleshooting
- **Robot oscillates around the target:** camera latency too high. Lower `--speed`, lower the phone resolution, or reduce `kp_lin` in `core/control/go_to_point.py`.
- **Robot stops short and won't finish:** the motor dead zone. Raise `v_min` (default 0.04 m/s) a little.
- **"LOST" flickers:** tag too small or blurred; better light, larger tag, lower robot speed.
- **Robot drives sideways when told to go forward:** heading offset not calibrated (step 6), or the phone moved (redo step 4).
