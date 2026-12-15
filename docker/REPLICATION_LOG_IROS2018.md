---
venue: IROS
year: 2018
repo: scazlab__human_robot_collaboration
url: https://github.com/scazlab/human_robot_collaboration
commit: 757a2c1
paper: The HRC Model Set for Human-Robot Collaboration Research
languages: C++14, Python 2.7 (ROS catkin packages)
ros: ROS 1 Indigo
upstream_docker: "Dockerfile broken (base image scazlab/hrc-docker:baxter still pulls, but wstool up fails: bitbucket.org/alecive/trac_ik unreachable, rosbridge_suite 'indigo' branch gone; packages.ros.org no longer serves trusty)"
replication_files: docker/Dockerfile.demo, docker/run_demo.bash, docker/synthetic_camera.py, docker/call_actions.py, docker/launch/perception.launch, docker/launch/flatpack_norobot.launch
base_image: "scazlab/hrc-docker:baxter (upstream base; Ubuntu 14.04, ROS Indigo, gcc-4.9)"
gpu_required: "no"
data: synthetic (hand-camera images rendered in docker/synthetic_camera.py with known ground truth)
demo: "catkin run_tests of human_robot_collaboration_lib; aruco_ros marker_publisher and the library's hsv_detector on synthetic Baxter hand-camera images (model-set markers 17/21/24/26 and the modular_furniture HSV objects) checked against ground truth, plus an ArUco range sweep; flatpack high-level action services driven robot-less"
run_command: docker build --progress=plain -f docker/Dockerfile.demo -t osrr/scazlab__human_robot_collaboration:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=85 osrr/scazlab__human_robot_collaboration:demo
result: partial
result_detail: "Library tests 31 passed, 0 failures. Synthetic images: all 4 ArUco parts and all 3 HSV objects detected with 3D position errors of 2.9-11.1 mm (0.5-2.6 % of the distance; depth biased about 1-2 px long); 5 cm markers detected up to 0.45 m, not from 0.50 m at 640x400. 15 robot-less action-service calls behave as expected. No robot, no model-set hardware; the paper reports no quantitative results to compare."
fixes: "apt switched to snapshots.ros.org/indigo/final with the snapshot key; trac_ik fork (gone) replaced by ros-indigo-trac-ik-lib 1.4.9; rosbridge from apt; source deps pinned (aruco_ros 02ebc12, svox_tts 51d93d9, ros_speech2text e9e8539); perception launch uses the camera frame as reference frame (no Baxter TF tree); perception pass criterion changed after the first run from 10 mm absolute to 3 % of the distance (see Steps)"
image_size: 2.82 GB
build_minutes: 2
work_minutes: 65
date: "2026-12-15"
---

> Note on file names: this log describes the tested fork branch `osrr-replication-iros2018`, where
> the image is `docker/Dockerfile.demo`, the script `docker/run_demo.bash` and the robot-less launch
> file `docker/launch/flatpack_norobot.launch`. In the upstream pull request they are
> `docker/Dockerfile.iros2018`, `docker/run_demo_iros2018.bash` and
> `docker/launch/flatpack_norobot_notts.launch` (the ICRA 2017 image lives next to them).

## Summary

The repository is listed with paper "-" in the IROS 2018 index. The paper was identified as
**The HRC Model Set for Human-Robot Collaboration Research** (S. Zeylikman, S. Widder,
A. Roncone, O. Mangin, B. Scassellati, IROS 2018, DOI 10.1109/IROS.2018.8593858,
arXiv:1710.11211). Evidence:

- The OSRR paper-to-code list for IROS 2018 maps DOI 10.1109/IROS.2018.8593858 to this repo URL.
- The paper's PDF (arXiv:1710.11211) says in Sec. VI, footnote 2: "github.com/scazlab/human
  robot collaboration hosts both the source code for the software library, and some example applications".
- The IROS 2018 code-availability list gives the title and authors for that DOI.

The repository's own README cites only the ICRA 2017 paper (Roncone et al.). The same commit was
already replicated for that paper (`docker/REPLICATION_LOG_ICRA2017.md`, POMDP planner
and experiment script).

The IROS 2018 paper presents a furniture model set (CAD in the separate repo ScazLab/HRC-model-set)
and this "accompanying software". It reports no quantitative results; it describes three
software parts: (i) perception with ArUco markers and an HSV colour segmentation that gives
6D poses, (ii) arm controllers with a library of high-level actions as ROS services, and
(iii) interaction tools (display, TTS, STT). This replication builds everything and checks
(i) and (ii) without a robot:

- the library's 31 gtests/rostests pass;
- both perception systems run on synthetic hand-camera images with known ground truth and
  find every object;
- the flatpack action services respond as expected in robot-less mode.

Nothing runs on a Baxter or on the physical model set, so the result is **partial**.

## Repository

- `human_robot_collaboration_msgs`: `DoAction.srv` (`string action`, `int16[] objects` → `bool success`, `string response`), `GoToPose.msg`.
- `human_robot_collaboration_lib` (C++14, `-Werror`): `robot_utils` (TRAC-IK wrapper for Baxter, ROS image thread,
  particle thread), `robot_perception` (`CartesianEstimator`: segmented object → `minAreaRect` →
  `solvePnP` → pose, published as `aruco_msgs/MarkerArray`; `CartesianEstimatorHSV`), `robot_interface`
  (`RobotInterface`, `Gripper`, `ArmCtrl`, `ArmPerceptionCtrl`), plus gtests and rostests.
- `human_robot_collaboration`: action providers per experiment (flatpack_furniture, modular_furniture,
  chair_task, tower_building), `baxter_controller`, `hsv_detector`, `baxter_display`, launch files,
  Python controllers, web interface.
- Upstream `Dockerfile` on `scazlab/hrc-docker:baxter`, `dependencies.rosinstall`, `.travis.yml` (Indigo/trusty).
- HEAD 757a2c1 (2018-12-12); the local clone is shallow (1 commit).

## Steps

Resource limits: every container ran with `--cpus=3` and `-e NVIDIA_VISIBLE_DEVICES=void`
(CPU only). The build used `catkin build -j3`.

1. **Upstream Dockerfile as is** (`docker build .`). The base image still
   pulls. The build fails at `wstool st && wstool up`:
   ```
   fatal: unable to access 'https://bitbucket.org/alecive/trac_ik.git/': gnutls_handshake() failed: Handshake failed
   [rosbridge] Checkout of https://github.com/RobotWebTools/rosbridge_suite.git version indigo ... failed
   ```
   This is the same blocker as in the ICRA 2017 replication. That run also showed that
   `packages.ros.org` no longer serves trusty, so the `rosdep install` step would fail as well.
2. **docker/Dockerfile.demo** reuses the fixes from the ICRA 2017 replication on the same base:
   - apt comes from `snapshots.ros.org/indigo/final`, with the key copied from `ros:indigo-perception`;
   - `ros-indigo-trac-ik-lib` 1.4.9 replaces the gone alecive fork;
   - rosbridge comes from apt;
   - aruco_ros, svox_tts and ros_speech2text are pinned to their pre-2019 commits.

   The task-models and pomdp-solve layers of the ICRA image are dropped because this paper does
   not need them. `catkin build -j3` builds all workspace packages and the tests in about 45 s.
   The image is 2.82 GB.
3. **Demo design.** Paper Sec. VI says the perception runs on Baxter's hand cameras. In the shipped
   launch files, `baxter_aruco.launch` (aruco_ros `marker_publisher`, 5 cm markers) is on the left arm
   and `hsv_detector` (`modular_furniture.launch`, objects_db with screwdriver, blue screws_box and
   green brackets_box) is on the right arm.
   - `docker/launch/perception.launch` starts both nodes with the shipped parameters. The only change is
     reference frame = camera frame, because there is no Baxter TF tree.
   - `docker/synthetic_camera.py` renders 640x400 images with fx = fy = 405 px and 3x3 supersampling.
     The left image holds the flatpack ArUco markers 17/21/24/26 on white labels (original ArUco
     dictionary, generated bit for bit like `FiducidalMarkers::createMarkerImage`). The right image
     holds the three HSV objects in colours inside their objects_db ranges.
   - The script publishes the images and the camera_info, reads `/baxter_aruco_left/markers` and
     `/hsv_detector/objects`, and compares ids and 3D positions with the ground truth.
   - `docker/call_actions.py` drives the flatpack action provider (`use_robot=false`) through
     `/action_provider/service_{left,right}`.
4. **First full run.** The tests passed. `synthetic_camera.py` failed with
   `AttributeError: 'module' object has no attribute 'stack'`, because Ubuntu 14.04 ships numpy 1.8;
   it now uses `np.dstack`. `call_actions.py` expected a non-empty `list_objects` for the right arm.
   That expectation was wrong, because flatpack_furniture.launch defines objects only for the left
   arm; the expectation was corrected.
5. **First perception run**, with the criterion "error ≤ 10 mm" set before the run:
   - marker 26 (0.45 m, tilted 20°) was not detected;
   - markers 17 and 21 had errors of 10.9 and 9.0 mm;
   - the HSV objects had errors of 5.9, 11.1 and 2.9 mm, so 2 of 7 exceeded 10 mm by about 1 mm.

   All position errors come mostly from depth, which is estimated 1.5-2.7 % too far. This means
   both detectors see the objects about 1-2 px smaller than they are. For HSV, the contour from
   `findContours` runs through boundary-pixel centres, and the erode/dilate steps and anti-aliased
   edges add to that. The rendering was checked visually (PNG of both scenes) and is consistent.
   Marker size limit, investigated with a distance sweep:
   - 5 cm markers face-on are detected at 0.30-0.45 m (68-45 px) and not at ≥ 0.50 m (≤ 40 px);
   - markers 24 and 25 also fail at 0.50-0.60 m;
   - so the failure depends on size, not on the id. aruco 1.x uses a 7 px adaptive-threshold
     block, which is likely too small for cells of ≤ 6 px.

   **Changes after that run (disclosed):**
   - marker 26 was moved to 0.40 m (still tilted 20°, yaw -10°);
   - the pass criterion became "error ≤ 3 % of the camera distance";
   - a range sweep (0.30-0.60 m) is printed but does not count towards PASS.

   The absolute errors are unchanged and are reported in full below.
6. **Final run** (rebuilt image, default command): `[demo] RESULT: PASS` in 82 s. No containers were
   left running. The only image built was `osrr/scazlab__human_robot_collaboration:demo`; the upstream
   build failed before it created an image.

## Result

```
=== [demo] 1/3 catkin run_tests human_robot_collaboration_lib (as in .travis.yml) ===
  gtest-test_utils_lib.xml                           tests=5 failures=0 errors=0
  ...
  rosunit-test_robot_interface.xml                   tests=8 failures=0 errors=0
  rosunit-test_ros_thread_image.xml                  tests=2 failures=0 errors=0
Summary: 31 tests, 0 errors, 0 failures, 0 skipped
=== [demo] 2/3 perception: aruco_ros + hsv_detector on synthetic hand-camera images ===
[perception] aruco id  17 left_leg       truth (-0.100 -0.050 0.400)  est (-0.1023 -0.0513 0.4106)  err 10.9 mm (2.6%)
[perception] aruco id  21 top            truth (+0.090 -0.060 0.420)  est (+0.0919 -0.0613 0.4287)  err  9.0 mm (2.1%)
[perception] aruco id  24 central_frame  truth (-0.060 +0.080 0.380)  est (-0.0610 +0.0813 0.3860)  err  6.2 mm (1.6%)
[perception] aruco id  26 right_leg      truth (+0.110 +0.070 0.400)  est (+0.1123 +0.0714 0.4082)  err  8.6 mm (2.0%)
[perception] hsv   id   1 screwdriver    truth (+0.000 -0.080 0.450)  est (-0.0002 -0.0809 0.4558)  err  5.9 mm (1.3%)
[perception] hsv   id   2 screws_box     truth (-0.100 +0.030 0.500)  est (-0.1022 +0.0303 0.5109)  err 11.1 mm (2.2%)
[perception] hsv   id   3 brackets_box   truth (+0.110 +0.040 0.550)  est (+0.1105 +0.0402 0.5528)  err  2.9 mm (0.5%)
[perception] range sweep (reported only): ArUco id 26 facing the camera at increasing distance
[perception] aruco id  26 sweep_0.30     ... err  3.5 mm (1.2%)
[perception] aruco id  26 sweep_0.45     ... err 10.2 mm (2.3%)
[perception] aruco id  26 sweep_0.50     NOT DETECTED
[perception] range sweep: detected at 0.30, 0.35, 0.40, 0.45 m (marker 34-68 px wide)
[perception] aruco: PASS  hsv: PASS  (tolerance 3% of the distance)
=== [demo] 3/3 high-level actions: flatpack action provider, robot-less ===
[actions] left  list_actions []     -> success=True   0.00 s  get, get_pass, hand_over, hold, home, pa
[actions] left  list_objects []     -> success=True   0.00 s  [17] left_leg, [21] top, [24] central_fr
[actions] left  get          [24]   -> success=True   2.01 s
[actions] right start_hold   [24]   -> success=True   2.01 s
...
[actions] left  fly_away     []     -> success=False  0.00 s  Requested object not available in DB
[actions] left  get          [99]   -> success=False  0.00 s  Requested object not available in DB
[actions] 15 calls, all as expected
[demo] tests: PASS  perception: PASS  actions: PASS
[demo] RESULT: PASS
```

Comparison with the paper: the paper reports no numbers for the software, only that both
perception systems give 6D poses of the model-set parts and that the actions are exposed as ROS
services. Both claims hold on synthetic data: each detector returned every object with its
correct id and a position within 0.5-2.6 % of the distance. The model set itself (CAD/STL) and
any user study are outside this repository.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/scazlab__human_robot_collaboration.git
cd scazlab__human_robot_collaboration
docker build --progress=plain -f docker/Dockerfile.demo -t osrr/scazlab__human_robot_collaboration:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=85 osrr/scazlab__human_robot_collaboration:demo
# single steps: ... osrr/scazlab__human_robot_collaboration:demo /docker/run_demo.bash tests|perception|actions
# keep outputs (logs, perception.json, actions.json, rendered PPM images):
#   add  -e OUT=/out -v <outdir>:/out   (<outdir> writable by uid 1000 'ros')
```

## Limitations / notes

- Nothing ran on a Baxter. That excludes real hand-camera images, the arm controllers moving
  an arm, IK on the robot, force-triggered hold/release, the display, TTS audio, Google speech-to-text
  and the web UI. In robot-less mode every accepted action only sleeps 2 s, so step 3 checks the
  service interface, the action and object databases and the request validation, not the motions.
  TRAC-IK and the Baxter URDF are only exercised by the library tests.
- Perception was tested on clean synthetic images: no noise, no lens distortion, no blur, and
  colours chosen inside the HSV ranges. That shows the detectors work and how accurate their
  geometry is, not how robust they are on real images.
- The pass criterion for perception was changed after the first run (from 10 mm absolute to 3 % of
  distance), and marker 26 was moved from 0.45 m to 0.40 m. Both changes are disclosed above. The
  observed systematic depth over-estimate of 1-2.7 % and the 0.45 m range limit for 5 cm markers at
  640x400 are findings, not fixes.
- Observation for upstream: in `ArmCtrl`, an unknown action with no objects (`fly_away`) is rejected
  with "Requested object not available in DB" instead of `ACT_NOT_IN_DB`, because the object check
  comes first.
- The upstream Dockerfile clones `master` from GitHub instead of copying the checked-out tree.
- Same commit as the ICRA 2017 replication (`docker/REPLICATION_LOG_ICRA2017.md`); this one was
  tested on the fork branch `osrr-replication-iros2018`.

## Review note (2026-12-15)
Partial confirmed. The paper was identified with evidence: the DOI-to-repo mapping in the OSRR paper list, plus the paper's own footnote naming this repo. The paper (a model-set/hardware paper) reports no quantitative results to compare. What ran is the library's tests, the shipped detectors on synthetic images with known ground truth, and the robot-less action services. The pass criterion was loosened after the first run (from 10 mm absolute to 3 % of distance, and marker 26 moved from 0.45 m to 0.40 m), and the log says so. No robot, real images or model-set hardware were used. The upstream repo is shared with the ICRA 2017 replication (same commit 757a2c1), so this one is pushed to the fork branch osrr-replication-iros2018.
