#!/bin/bash
# Headless demo for apriltags_tas. Prints "[demo] RESULT: PASS|FAIL".
#   run_demo.sh            -> example image + synthetic accuracy benchmark
#   run_demo.sh example    -> example image only
#   run_demo.sh bench      -> benchmark only
set -u
MODE=${1:-all}
N_IMAGES=${N_IMAGES:-30}
PORT=${ROS_MASTER_PORT:-11700}
D=/ws/src/apriltags_tas/docker
OUT=${OUT_DIR:-/tmp/tas_demo}
mkdir -p "$OUT"
source /ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:$PORT ROS_HOME=$OUT/ros ROSCONSOLE_STDOUT_LINE_BUFFERED=1
roscore -p "$PORT" > "$OUT/roscore.log" 2>&1 &
ROSCORE=$!
trap 'kill $(jobs -p) 2>/dev/null; wait 2>/dev/null' EXIT
for i in $(seq 30); do rosparam list >/dev/null 2>&1 && break; sleep 0.5; done
PASS=1

if [ "$MODE" = all ] || [ "$MODE" = example ]; then
  echo "[demo] === 1) upstream launch file on example_images/0001.png (2448x2048) ==="
  roslaunch apriltags_tas apriltag_detection.launch > "$OUT/example_node.log" 2>&1 &
  NODE=$!
  for i in $(seq 60); do rosnode list 2>/dev/null | grep -q apriltag_detector && break; sleep 0.5; done
  sleep 3
  # In test-image mode the node publishes once at startup (not latched); every dynamic_reconfigure
  # update re-runs process() on the stored image, so each configuration is captured after a dynparam set.
  capture() {  # name, dynparam yaml
    python3 $D/listen_once.py "$OUT/example_$1.json" > "$OUT/example_$1.count" &
    local LIS=$!
    sleep 3
    rosrun dynamic_reconfigure dynparam set /apriltag_detector "$2" >/dev/null
    wait $LIS
  }
  capture plain  "{refine_corners: false, filter_cross_corners: false}"
  capture refine "{refine_corners: true, filter_cross_corners: false}"
  capture full   "{refine_corners: true, filter_cross_corners: true}"
  kill -INT $NODE 2>/dev/null; wait $NODE 2>/dev/null
  grep -E "Detected|Refined|Filtered" "$OUT/example_node.log" | sed 's/\x1b\[[0-9;]*m//g; s/^/[node] /' | tail -3
  NTAGS=$(cat "$OUT/example_full.count")
  for c in plain refine full; do echo "[example] config $c: $(cat $OUT/example_$c.count) tags"; done
  python3 $D/corner_consistency.py "$OUT/example_plain.json" "$OUT/example_refine.json" "edge refinement vs plain AprilTag"
  echo "[demo] example image: $NTAGS tags published on /apriltag_detector/detections"
  [ "${NTAGS:-0}" -ge 50 ] || PASS=0
fi

run_node_configs() {  # data_dir out_dir tag  (runs the node 3x: plain / refine / refine+filter)
  local DATA=$1 SO=$2 SC=$3 NIMG
  NIMG=$(ls "$DATA"/*.png | wc -l)
  for cfg in "plain false false" "refine true false" "full true true"; do
    set -- $cfg
    rosparam set /apriltag_detector/refine_corners $2
    rosparam set /apriltag_detector/filter_cross_corners $3
    rosparam set /apriltag_detector/publish_tf false
    rosparam set /apriltag_detector/draw_image false
    rosparam set /apriltag_detector/use_test_input_image false
    rosparam set /apriltag_detector/image_topic /camera/image
    rosparam set /apriltag_detector/camera_info_topic /camera/camera_info
    rosparam load /ws/src/apriltags_tas/apriltags_tas/config/tags.yaml /apriltag_detector
    ROSCONSOLE_STDOUT_LINE_BUFFERED=1 rosrun apriltags_tas apriltag_detector __name:=apriltag_detector > "$SO/node_$1.log" 2>&1 &
    NODE=$!
    T0=$(date +%s.%N)
    python3 $D/eval_ros.py "$DATA" "$SO/tas_$1.json" || PASS=0
    T1=$(date +%s.%N)
    kill -INT $NODE 2>/dev/null; wait $NODE 2>/dev/null
    MS=$(grep -o "Detected [0-9]* tags in [0-9]* ms" "$SO/node_$1.log" | awk '{s+=$5;n++} END{if(n) printf "%.0f", s/n}')
    echo "[demo] $SC config $1 (refine_corners=$2 filter_cross_corners=$3): AprilTag detection ${MS} ms/img, wall $(python3 -c "print(round(($T1-$T0)/$NIMG*1000))") ms/img incl. refinement + ROS I/O"
  done
}

# scenario name -> synthetic image settings (see synth_tags.py)
scenario_env() {
  case $1 in
    ideal_grid)     echo "SYN_LAYOUT=grid SYN_BLACK=0 SYN_WHITE=255 SYN_BLUR=0,0 SYN_NOISE=0.5,2" ;;
    camera_grid)    echo "SYN_LAYOUT=grid SYN_BLACK=30 SYN_WHITE=220 SYN_BLUR=0.5,1.2 SYN_NOISE=1,4" ;;
    blur_grid)      echo "SYN_LAYOUT=grid SYN_BLACK=0 SYN_WHITE=255 SYN_BLUR=0.5,1.2 SYN_NOISE=0.5,2" ;;
    contrast_grid)  echo "SYN_LAYOUT=grid SYN_BLACK=30 SYN_WHITE=220 SYN_BLUR=0,0 SYN_NOISE=0.5,2" ;;
    ideal_isolated) echo "SYN_LAYOUT=isolated SYN_BLACK=0 SYN_WHITE=255 SYN_BLUR=0,0 SYN_NOISE=0.5,2" ;;
    camera_isolated) echo "SYN_LAYOUT=isolated SYN_BLACK=30 SYN_WHITE=220 SYN_BLUR=0.5,1.2 SYN_NOISE=1,4" ;;
  esac
}

if [ "$MODE" = all ] || [ "$MODE" = bench ]; then
  for SC in ${SCENARIOS:-ideal_grid blur_grid contrast_grid camera_grid ideal_isolated camera_isolated}; do
    echo "[demo] === 2) synthetic corner-accuracy benchmark: scenario $SC ($N_IMAGES images) ==="
    SO=$OUT/$SC; mkdir -p "$SO"
    env $(scenario_env $SC) python3 $D/synth_tags.py "$SO/synth" "$N_IMAGES" 0 || PASS=0
    run_node_configs "$SO/synth" "$SO" $SC
    python3 $D/score.py "$SO/synth" "$SO"; RC=$?
    # pass criterion: refinement must improve accuracy in the scenario matching the paper's edge model
    if [ $SC = ideal_grid ] && [ $RC != 0 ]; then PASS=0; fi
  done
fi

# 3) the paper's own dataset (rendered, exact ground truth), if mounted at $PAPER_DATA
#    (scenario folders like forward/ with tags.csv, pure_tags_images/, checkerboard_corners_images/)
PAPER_DATA=${PAPER_DATA:-/data}
if { [ "$MODE" = all ] || [ "$MODE" = paper ]; } && [ -f "$PAPER_DATA/${PAPER_SCENARIO:-forward}/tags.csv" ]; then
  for SUB in pure_tags_images checkerboard_corners_images; do
    SC=paper_${PAPER_SCENARIO:-forward}_$SUB
    echo "[demo] === 3) paper dataset: ${PAPER_SCENARIO:-forward} / $SUB ==="
    SO=$OUT/$SC; mkdir -p "$SO"
    python3 $D/paper_gt.py "$PAPER_DATA/${PAPER_SCENARIO:-forward}" $SUB "$SO/data" ${PAPER_MAX_IMAGES:-0} || PASS=0
    run_node_configs "$SO/data" "$SO" $SC
    python3 $D/score.py "$SO/data" "$SO" || true
  done
elif [ "$MODE" = paper ]; then
  echo "[demo] paper dataset not found at $PAPER_DATA/${PAPER_SCENARIO:-forward}/tags.csv"; PASS=0
fi

echo "[demo] host load: $(cat /proc/loadavg)"
if [ $PASS = 1 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
[ $PASS = 1 ]
