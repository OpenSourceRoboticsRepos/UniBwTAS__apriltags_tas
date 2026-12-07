#!/usr/bin/env python3
"""Convert one scenario of the paper's dataset (README.txt / tags.csv, e.g. 'forward') into the gt.json
format used by eval_ros.py / score.py, with symlinks to the images.

Usage: paper_gt.py SCENARIO_DIR IMAGE_SUBDIR OUT_DIR [MAX_IMAGES]
  IMAGE_SUBDIR: pure_tags_images | checkerboard_corners_images
Only tags with tag_fully_visible == 1 are kept as ground truth.
The dataset's ground truth uses the pixel-corner convention (top-left corner of the image = (0,0), pixel
centres at k+0.5; verified: AprilTag 3, which uses that convention, shows no bias against it while all
other detectors show a -0.5 px bias). It is converted here to the pixel-centre convention used by the
repo's detector, OpenCV and the synthetic benchmark (x_centre = x_corner - 0.5); set GT_OFFSET=0 to keep it.
Camera (README.txt): pinhole, f = 1130 px, 2448 x 2048.
"""
import csv, json, os, sys
from collections import defaultdict

src, sub, out = sys.argv[1], sys.argv[2], sys.argv[3]
off = float(os.environ.get("GT_OFFSET", 0.5))
max_n = int(sys.argv[4]) if len(sys.argv) > 4 else 0
os.makedirs(out, exist_ok=True)
tags = defaultdict(lambda: defaultdict(dict))
for r in csv.DictReader(open(os.path.join(src, "tags.csv"))):
    if r["tag_fully_visible"] != "1":
        continue
    tags[r["image"]][r["tag_id"]][int(r["corner"])] = [float(r["ground_truth_x"]) - off, float(r["ground_truth_y"]) - off]
names = sorted(n for n in tags if os.path.exists(os.path.join(src, sub, n)))
if max_n:
    names = names[:max_n]
images = {}
for n in names:
    link = os.path.join(out, n)
    if not os.path.lexists(link):
        os.symlink(os.path.abspath(os.path.join(src, sub, n)), link)
    images[n] = {"tags": {t: [c[i] for i in range(4)] for t, c in tags[n].items() if len(c) == 4}}
K = [[1130.0, 0, 1223.5], [0, 1130.0, 1023.5], [0, 0, 1]]
json.dump({"K": K, "width": 2448, "height": 2048, "images": images}, open(os.path.join(out, "gt.json"), "w"))
print("[paper_gt] %s/%s: %d images, %d fully visible tags" %
      (os.path.basename(os.path.normpath(src)), sub, len(images), sum(len(v["tags"]) for v in images.values())))
