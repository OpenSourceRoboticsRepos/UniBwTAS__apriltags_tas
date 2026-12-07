# CLAUDE.md

## What this is

`apriltags_tas` (UniBw TAS, ICRA 2020: "Determining and Improving the Localization Accuracy of AprilTag
Detection", Kallwies, Forkel, Wuensche). A ROS 1 catkin workspace with three packages:

- `apriltags/` - the Humhu / Kaess C++ AprilTags detector (OpenCV + Eigen), built as a library.
- `apriltags_msgs/` - `AprilTag` (id, 4 corner pixels, pose, pose_valid) and `AprilTagDetections` messages.
- `apriltags_tas/` - the ROS node `apriltag_detector` with the paper's contributions:
  - **direct edge refinement** (`refine_corners`): each tag edge is re-fitted by Ceres, minimising the
    difference between the image pixels in a 5-px band along the edge and an ideal 0->255 one-pixel ramp
    (`include/apriltags_tas/edge_cost_functor.h`); corners = intersections of the refined lines.
  - **cross-corner filter** (`filter_cross_corners`): keeps only tags whose four corners are clean X-junctions
    (tags arranged in a checkerboard grid, as in `example_images/0001.png`).
  - pose from `config/tags.yaml` (apriltag_ros style standalone tags / bundles) and tf publication.

## Build

ROS Noetic (also Kinetic/Melodic), Ceres 1.x (uses `SetParameterization` / `HomogeneousVectorParameterization`,
removed in Ceres 2.2), `catkin_simple` (not released for Noetic; build from source), OpenCV with `viz` types.

    catkin build    # in a workspace containing this repo and catkin_simple

## Run

    roslaunch apriltags_tas apriltag_detection.launch   # test image mode (example_images/0001.png)

Live mode: `use_test_input_image:=false`, subscribes to `image_topic` (+ waits for `camera_info_topic`).
Publishes `~detections` (apriltags_msgs/AprilTagDetections), `~image` (annotated), tf. Parameters are
dynamic_reconfigure (`cfg/AprilTagDetector.cfg`): tag_family, only_known_tags, refine_corners,
filter_cross_corners, publish_tf, draw_image. Note: in test-image mode the detections are published once at
startup (not latched); a dynamic_reconfigure update re-processes the stored image and republishes.

The example images are Git-LFS objects: a plain clone only contains pointer files.

## Docker (replication)

Files added for the replication (upstream files untouched): `Dockerfile`, `.dockerignore`, `docker/`.

    docker build -t osrr/unibwtas__apriltags_tas:demo .
    docker run --rm --cpus=3 -e ROS_DOMAIN_ID=400 osrr/unibwtas__apriltags_tas:demo

- Base `osrf/ros:noetic-desktop-focal`; libceres-dev 1.14, catkin_simple from git, rosdep for the rest;
  example PNGs fetched from GitHub LFS (media.githubusercontent.com) at build time.
- `docker/run_demo.sh [all|example|bench|paper]` (default `all`), headless, prints `[demo] RESULT: PASS|FAIL`:
  1. upstream launch file on `example_images/0001.png`, counts the tags on `/apriltag_detector/detections`;
  2. synthetic corner-accuracy benchmark: `docker/synth_tags.py` renders 36h11 tag boards with exactly known
     corners (perspective warp, 8x supersampled area integration, optional blur/noise/contrast);
     `docker/eval_ros.py` streams them through the node for refine off / on / on+filter;
     `docker/score.py` runs baselines (AprilTag 3 via pupil-apriltags, OpenCV ArUco APRILTAG and SUBPIX
     refinement) and prints recall and corner-error statistics per detector.
  3. if the paper's dataset is mounted at `/data` (`docker/fetch_paper_data.sh <dir> [forward]`, 157 MB,
     Hugging Face mirror of the authors' SharePoint release): `docker/paper_gt.py` converts `tags.csv`
     (pixel-corner convention, shifted by -0.5 to pixel centres) and the same node configurations and
     baselines are scored on `pure_tags_images` and `checkerboard_corners_images`.
  Scenarios (`SCENARIOS` env): ideal_grid, blur_grid, contrast_grid, camera_grid, ideal_isolated,
  camera_isolated. PASS requires refinement to reduce corner RMSE in `ideal_grid` and >= 50 tags on the
  example image. Env: `N_IMAGES` (30), `ROS_MASTER_PORT` (11700), `OUT_DIR` (/tmp/tas_demo).
- `docker/empty_edge_mask.patch` (applied to the image copy only, `--build-arg PATCH=0` to skip): the
  refinement crashes the node (Ceres `Check failed: num_row_a > 0`) when a tiny tag's edge mask is empty;
  the patch keeps the unrefined corners for such tags.
- Known quirks: `pupil-apriltags` 1.0.4.post11 segfaults in `Detector.__del__` (score.py keeps a reference
  and exits with `os._exit`); it needs numpy >= 1.21 (pinned 1.24.4).
- CPU only.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/unibwtas__apriltags_tas:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/unibwtas__apriltags_tas:demo osrr/unibwtas__apriltags_tas:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
