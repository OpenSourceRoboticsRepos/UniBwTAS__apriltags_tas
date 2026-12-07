---
venue: ICRA
year: 2020
repo: UniBwTAS__apriltags_tas
url: https://github.com/UniBwTAS/apriltags_tas
commit: 7239eb7
paper: Determining and Improving the Localization Accuracy of AprilTag Detection
languages: C++, Python (replication scripts)
ros: ROS 1 Noetic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, .dockerignore, docker/run_demo.sh, docker/synth_tags.py, docker/eval_ros.py, docker/score.py, docker/listen_once.py, docker/corner_consistency.py, docker/paper_gt.py, docker/fetch_paper_data.sh, docker/empty_edge_mask.patch
base_image: osrf/ros:noetic-desktop-focal
gpu_required: "no"
data: "bundled example image (Git LFS, fetched at build); synthetic renders; downloaded paper dataset 'forward' scenario (157 MB, Hugging Face mirror)"
demo: "upstream launch on example image (56 tags), then corner-accuracy benchmark of plain AprilTag vs paper edge refinement vs cross-corner filter vs AprilTag 3 / OpenCV ArUco on 6 synthetic scenarios and on the paper's own 'forward' dataset (pure tags + checkerboard corners)"
run_command: "docker build -t osrr/unibwtas__apriltags_tas:demo . && docker run --rm --cpus=3 -e ROS_DOMAIN_ID=400 -v <data>:/data:ro osrr/unibwtas__apriltags_tas:demo"
result: success
result_detail: "paper dataset forward/pure tags: edge refinement cuts corner RMSE 0.335 -> 0.058 px (median 0.250 -> 0.052; paper reports median 0.017 px over all scenarios), OpenCV SUBPIX median 0.186 px (paper 0.17), AprilTag 3 RMSE-b 0.20; checkerboard + cross filter RMSE 0.052, max 0.25 px; ideal synthetic 0.039 -> 0.012 px; but refinement worsens error on blurred / reduced-contrast synthetic images (0.073 -> 0.167 px); [demo] RESULT: PASS"
fixes: catkin_simple not released for Noetic -> built from git; missing ROS deps -> rosdep; example PNGs are Git-LFS pointers -> fetched from media.githubusercontent.com; refinement crashes the node (Ceres Check failed num_row_a > 0) on tiny tags with empty edge mask -> docker/empty_edge_mask.patch keeps unrefined corners; pupil-apriltags needs numpy>=1.21 and segfaults in Detector.__del__ -> numpy 1.24.4 pinned, keep reference + os._exit; paper GT uses pixel-corner convention -> shifted by -0.5 px
image_size: 3.8 GB
build_minutes: 2
work_minutes: 85
date: "2026-12-08"
---

## Summary

`apriltags_tas` is a ROS 1 node wrapping the Humhu/Kaess C++ AprilTags detector with the two post-processing
steps proposed in the paper: a **direct edge refinement** (Ceres fit of each tag edge to an ideal 0->255
one-pixel ramp; corners = intersections of the refined lines) and a **cross-corner filter** (keeps only tags
whose corners are clean X-junctions in a checkerboard-style tag grid). The paper also compares AprilTag 3,
AprilTags C++, ArUco and OpenCV.

The image builds on ROS Noetic in about a minute (base image cached). The default run executes the upstream
launch file on the bundled example image, a synthetic benchmark with exact ground truth, and (when mounted)
the paper's own rendered dataset (the authors' 'forward' scenario, 50 images x 154 tags, 2448x2048, pure-tag and
checkerboard-corner variants). On the paper's data the refinement reduces the corner RMSE by about 6x
(0.335 -> 0.058 px), and the result is clearly better than AprilTag 3 and both OpenCV refinements. This matches
the paper's qualitative claim. The OpenCV SUBPIX median (0.186 px) matches the paper's 0.17 px. Our refinement
median (0.052 px) is about 3x the paper's 0.017 px, because we used only the forward scenario, which includes tags
up to 18 m away. On ideal synthetic images we get a median of 0.006 px. A synthetic sweep also shows that the refinement
**hurts** when edges are blurred (sigma 0.5-1.2 px) or the black/white levels are not 0/255. This is because its
cost function assumes a sharp, full-contrast step.

## Repository

- `apriltags/`: Humhu C++ AprilTags library (catkin, OpenCV, Eigen).
- `apriltags_msgs/`: `AprilTag` (id, corners_px, pose_3d) and `AprilTagDetections` messages.
- `apriltags_tas/`: node `apriltag_detector` (`src/apriltag_detector.cpp`; `edge_cost_functor.h`), dynamic
  reconfigure options `refine_corners`, `filter_cross_corners`, `only_known_tags`, `publish_tf`, `draw_image`;
  launch file `apriltag_detection.launch` in test-image mode on `example_images/0001.png` (Git LFS).
- No tests, no Dockerfile. The paper's dataset is not linked from the repo. The README.txt of the dataset
  (found via a Hugging Face mirror of the authors' SharePoint folder) describes 4 rendered scenarios
  (forward/circle/random/rotation) with a `tags.csv` ground truth.

## Steps

1. Read the README and the sources. Triage: ROS 1 C++ with Ceres 1.x API (`SetParameterization`,
   `HomogeneousVectorParameterization`), which means Noetic/focal (Ceres 1.14). No neural networks.
2. Dockerfile on `osrf/ros:noetic-desktop-focal` + `libceres-dev`, `python3-catkin-tools`, catkin_simple from
   git. First build failed with `fatal error: image_geometry/pinhole_camera_model.h: No such file`. Fixed
   with `rosdep install`. The build then took about 15 s for the workspace (`catkin build -j3`).
3. `example_images/*.png` are Git-LFS pointer files (`ASCII text`). They are fetched in the Dockerfile from
   media.githubusercontent.com (2448x2048 rendered tag wall).
4. Example run: in test-image mode the node publishes detections once at startup on a non-latched topic, so a
   subscriber misses them. Each dynamic_reconfigure update re-processes the stored image, so the demo captures
   plain / refine / refine+filter by `dynparam set`. Result: 61 tags detected in about 200 ms. Refinement moves
   corners by a median of 0.078 px, and the cross filter removes 5 tags, leaving 56.
5. Synthetic benchmark (`synth_tags.py`): a 36h11 board (OpenCV `DICT_APRILTAG_36h11` bitmaps) is warped by a
   random camera homography (tilt 0-60 deg, 0.6-1.5 m, f = 1000 px, 1280x960) into an 8x supersampled image and
   box-downsampled. This gives exact area integration, so a sharp edge becomes the 1-px ramp assumed by the
   paper's model. Optional blur, noise and contrast are added. Two layouts are used: "grid" (checkerboard,
   tags touch black squares at their corners, as in the example image) and "isolated" (white margin). The
   node is run via ROS for 3 configurations. Baselines run in `score.py`: AprilTag 3 (pupil-apriltags
   1.0.4.post11, `refine_edges=1`, no decimation), OpenCV 4.2 ArUco with `CORNER_REFINE_APRILTAG` and
   `CORNER_REFINE_SUBPIX`.
   - pupil-apriltags failed with `No module named 'numpy.typing'`. Fixed by pinning numpy 1.24.4.
   - `score.py` segfaulted in `pupil_apriltags/bindings.py ... in __del__`. Fixed by keeping a global
     reference and calling `os._exit`.
   - AprilTag 3 and OpenCV APRILTAG corners show a constant +0.5 px bias. This is AprilTag 3's
     pixel-corner coordinate convention, so the table also reports RMSE-b (RMSE after removing the mean
     offset).
6. Paper dataset: found the README via web search. Downloaded `forward.tar.xz` (157 MB) from the Hugging Face
   mirror `NoeFontana/apriltag-validation-data`. Its `tags.csv` gives image, tag_id, corner, GT x/y and
   visibility. First scoring showed a -0.50 px bias for every detector except AprilTag 3, so the GT uses the
   pixel-corner convention. `paper_gt.py` shifts it by -0.5 px.
7. The node crashed on the checkerboard images with refinement on:
   `F... small_blas.h:156] Check failed: num_row_a > 0 (0 vs. 0)`. For a tiny far tag (about 8 px), the
   10-px corner exclusion boxes erase the whole 5-px edge band, giving an empty residual block and a Ceres
   abort. `docker/empty_edge_mask.patch` (applied to the image copy only; `--build-arg PATCH=0` disables
   it) skips refinement for such tags and keeps the unrefined corners. `eval_ros.py` now also stops if the
   node stops answering.
8. Full default run with the dataset mounted: 7 min, host load about 2.5-3.3.

## Result

Final run (`--cpus=3`, host load 2.5-3.3; AprilTag detection 19 ms/img at 1280x960, about 104 ms/img at
2448x2048; refinement adds about 15 ms and 50 ms/img respectively, including ROS I/O):

```
[example] config plain: 61 tags / refine: 61 tags / full: 56 tags
[example] edge refinement vs plain AprilTag: 61 tags in common, corner displacement mean=0.097 median=0.078 p95=0.246 max=0.568 px
[demo] example image: 56 tags published on /apriltag_detector/detections

scenario ideal_grid (sharp, 0/255)                                   recall  mean   RMSE  median  p95    max    RMSE-b
AprilTag (Humhu C++), no refinement   [repo, refine=0 filter=0]  100.0%  0.032  0.039  0.026  0.071  0.188  0.039
+ direct edge refinement (paper)      [repo, refine=1 filter=0]  100.0%  0.008  0.012  0.006  0.021  0.089  0.012
+ refinement + cross-corner filter     [repo, refine=1 filter=1]  100.0%  0.008  0.012  0.006  0.021  0.089  0.012
AprilTag 3 (pupil-apriltags)          [baseline]                  31.7%  0.708  0.711  0.709  0.814  0.935  0.086
OpenCV ArUco, CORNER_REFINE_APRILTAG  [baseline]                  31.7%  0.639  0.651  0.622  0.906  1.205  0.166
OpenCV ArUco, CORNER_REFINE_SUBPIX    [baseline]                   4.2%  0.040  0.043  0.045  0.057  0.072  0.043
  ideal_isolated: plain 0.031 -> refine 0.010 RMSE (median 0.005); AT3 RMSE-b 0.082; ArUco SUBPIX 0.208 (all 100% recall)
  blur_grid (sigma 0.5-1.2):    plain 0.074 -> refine 0.131
  contrast_grid (30/220):       plain 0.041 -> refine 0.065
  camera_grid (blur+30/220+noise): plain 0.073 -> refine 0.167 (filter 0.165); camera_isolated 0.048 -> 0.149

paper dataset forward / pure_tags_images (50 images, 7700 fully visible tags)
AprilTag (Humhu C++), no refinement   [repo, refine=0 filter=0]   51.4%  0.285  0.335  0.250  0.624  1.328  0.335
+ direct edge refinement (paper)      [repo, refine=1 filter=0]   51.4%  0.050  0.058  0.052  0.076  2.168  0.058
+ refinement + cross-corner filter     [repo, refine=1 filter=1]    0.0%  (pure tags have no cross corners)
AprilTag 3 (pupil-apriltags)          [baseline]                  62.3%  0.631  0.648  0.621  0.874  1.313  0.204
OpenCV ArUco, CORNER_REFINE_APRILTAG  [baseline]                  22.2%  0.733  0.787  0.758  1.175  1.418  0.402
OpenCV ArUco, CORNER_REFINE_SUBPIX    [baseline]                  25.2%  0.450  0.654  0.186  1.410  2.056  0.654
paper dataset forward / checkerboard_corners_images
AprilTag (Humhu C++), no refinement   [repo, refine=0 filter=0]   53.9%  0.292  0.346  0.256  0.655  1.306  0.346
+ direct edge refinement (paper)      [repo, refine=1 filter=0]   53.9%  0.053  0.072  0.052  0.078  2.739  0.072
+ refinement + cross-corner filter     [repo, refine=1 filter=1]   42.5%  0.049  0.052  0.052  0.076  0.254  0.052
AprilTag 3 (pupil-apriltags)          [baseline]                  28.5%  0.693  0.717  0.698  0.973  2.975  0.246
OpenCV ArUco, CORNER_REFINE_APRILTAG  [baseline]                  10.6%  0.733  0.777  0.765  1.124  1.330  0.347
OpenCV ArUco, CORNER_REFINE_SUBPIX    [baseline]                   0.4%  0.419  0.575  0.125  1.080  1.168  0.575
[demo] RESULT: PASS
```

(Corner errors in pixels, in the pixel-centre convention. RMSE-b is the RMSE after removing each detector's mean
offset, which for AprilTag 3 and OpenCV APRILTAG is about +0.45-0.5 px from their pixel-corner convention.
Recall is the share of fully visible ground-truth tags; in the forward sequence many tags are only a few pixels wide.)

Comparison with the paper (abstract; the full tables are paywalled): "edge refinement reaches a median of
0.017 px vs 0.17 px for standard OpenCV corner refinement". Reproduced: OpenCV SUBPIX median 0.186 px on pure
tags, and the refinement is about 3.5-5x better than plain AprilTag C++ and far better than AprilTag 3 and ArUco. Our
refinement median is 0.052 px on the forward scenario alone (about 0.005 px on ideal synthetic data). The cross-corner filter
removes the outliers (max error 2.74 -> 0.25 px) at the cost of recall (53.9% -> 42.5%).

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/UniBwTAS__apriltags_tas.git
cd UniBwTAS__apriltags_tas
docker build --progress=plain -t osrr/unibwtas__apriltags_tas:demo .
# example image + synthetic benchmark only (no download):
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=400 osrr/unibwtas__apriltags_tas:demo
# with the paper's dataset (forward scenario, 157 MB):
docker/fetch_paper_data.sh <data> forward
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=400 -v <data>:/data:ro osrr/unibwtas__apriltags_tas:demo
# other scenarios: fetch_paper_data.sh <data> circle  and  -e PAPER_SCENARIO=circle ... run_demo.sh paper
```

## Limitations / notes

- Only the 'forward' scenario (50 images) of the paper's dataset was evaluated. circle/random/rotation
  (0.9-2.5 GB each) are supported by the scripts but were not run. The paper's exact table values could not be
  checked, only the abstract's medians.
- The ArUco standalone library from the paper was not run. OpenCV ArUco and AprilTag 3 (pupil-apriltags) were
  used as baselines. Low baseline recall on grid layouts is expected: those detectors do not separate tags whose
  black borders touch black squares at the corners.
- The edge refinement crashes the node on very small tags (empty edge mask leads to a Ceres CHECK abort). The image
  applies a 13-line guard patch; with `--build-arg PATCH=0` the original code is used. The original code is
  fine for the example image and the synthetic sets, but it aborts on the paper's forward checkerboard images.
- The refinement's cost assumes a sharp edge with intensities exactly 0 and 255. With optical blur or reduced
  contrast it increased the error 1.6-3x in our synthetic tests. The paper's rendered dataset is sharp and
  high-contrast, so the method works well there.
- The dataset is a third-party Hugging Face mirror (license "unknown", rights with the authors) of the
  authors' SharePoint folder.
- CPU only; no GPU used.
