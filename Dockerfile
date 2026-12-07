# apriltags_tas (ICRA 2020, "Determining and Improving the Localization Accuracy of AprilTag Detection")
# ROS 1 Noetic image: builds apriltags / apriltags_msgs / apriltags_tas with catkin and runs
# a headless demo + synthetic corner-accuracy benchmark (CPU only).
#
# Build:   docker build -t osrr/unibwtas__apriltags_tas:demo .
#
# Default run (headless, self-terminating; prints "[demo] RESULT: PASS|FAIL"):
#   1) upstream launch file on the bundled example image 0001.png (Git-LFS file, fetched at build time)
#   2) synthetic benchmark: tag grids rendered with known corner positions, detected by
#      (a) plain AprilTag (Humhu C++), (b) + paper's edge refinement, (c) + cross-corner filter,
#      and baselines AprilTag 3 (pupil-apriltags) and OpenCV ArUco APRILTAG refinement.
#          docker run --rm --cpus=3 -e ROS_DOMAIN_ID=400 osrr/unibwtas__apriltags_tas:demo
#
#   3) if the paper's dataset is mounted at /data (docker/fetch_paper_data.sh <dir> downloads the 'forward'
#      scenario, 157 MB, from a Hugging Face mirror), the same three node configurations + baselines on it:
#          docker run --rm --cpus=3 -e ROS_DOMAIN_ID=400 -v <dir>:/data:ro osrr/unibwtas__apriltags_tas:demo
#
# Options (environment): N_IMAGES (default 30), SCENARIOS, PAPER_SCENARIO (forward), PAPER_MAX_IMAGES,
#   ROS_MASTER_PORT (default 11700), OUT_DIR (default /tmp/tas_demo)
#   Only one part:  ... osrr/unibwtas__apriltags_tas:demo /ws/src/apriltags_tas/docker/run_demo.sh example|bench|paper
#   Interactive shell:        docker run --rm -it osrr/unibwtas__apriltags_tas:demo bash

FROM osrf/ros:noetic-desktop-focal

ENV DEBIAN_FRONTEND=noninteractive PIP_NO_CACHE_DIR=1

RUN apt-get update && apt-get install -y --no-install-recommends \
        libceres-dev libgoogle-glog-dev libopencv-dev python3-catkin-tools python3-pip \
        python3-opencv python3-numpy git curl patch \
    && rm -rf /var/lib/apt/lists/*

# AprilTag 3 baseline (Python bindings of the official C library)
RUN pip3 install pupil-apriltags==1.0.4.post11 "numpy==1.24.4"

WORKDIR /ws/src
# catkin_simple is not released for Noetic -> build from source
RUN git clone --depth 1 https://github.com/catkin/catkin_simple.git

COPY . /ws/src/apriltags_tas

# The example images are Git-LFS objects; a plain clone only has pointer files
RUN cd /ws/src/apriltags_tas/apriltags_tas/example_images \
    && for i in 0001 0002; do \
         if ! head -c 4 $i.png | grep -q PNG; then \
           curl -fsSL -o $i.png https://media.githubusercontent.com/media/UniBwTAS/apriltags_tas/master/apriltags_tas/example_images/$i.png; \
         fi; done \
    && file_ok=$(head -c 4 0001.png | grep -c PNG) && test "$file_ok" = 1

# Robustness patch (only touches the copy inside the image): skip the edge refinement for tags whose
# edge mask is empty (tiny/far tags) instead of letting Ceres abort the node. Disable: --build-arg PATCH=0
ARG PATCH=1
RUN if [ "$PATCH" = 1 ]; then cd /ws/src/apriltags_tas && patch -p1 < docker/empty_edge_mask.patch; fi

WORKDIR /ws
# Missing ROS deps (image_geometry, tf, ...) via rosdep
RUN apt-get update && (rosdep update --rosdistro noetic || true) \
    && rosdep install --from-paths src --ignore-src -r -y --rosdistro noetic \
    && rm -rf /var/lib/apt/lists/*
RUN . /opt/ros/noetic/setup.sh \
    && catkin config --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && catkin build -j3 --no-status --summarize

RUN chmod +x /ws/src/apriltags_tas/docker/*.sh
CMD ["/ws/src/apriltags_tas/docker/run_demo.sh"]
