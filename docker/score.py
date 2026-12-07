#!/usr/bin/env python3
"""Run the baselines and score all detectors against the synthetic ground truth.

Usage: score.py DATA_DIR RESULTS_DIR
RESULTS_DIR contains tas_*.json from eval_ros.py; baselines are computed here:
  apriltag3      : AprilTag 3 C library (pupil-apriltags), refine_edges=1, quad_decimate=1
  aruco_apriltag : OpenCV ArUco DICT_APRILTAG_36h11 with CORNER_REFINE_APRILTAG
  aruco_subpix   : OpenCV ArUco DICT_APRILTAG_36h11 with CORNER_REFINE_SUBPIX
Matching: each detected quad is assigned to the ground-truth tag with the nearest centre
(< 0.3 tag edge); each detected corner to the nearest ground-truth corner of that tag.
"""
import glob, json, os, sys, time
import cv2
import numpy as np


_KEEP = []


def run_apriltag3(data_dir, names):
    from pupil_apriltags import Detector
    det = Detector(families="tag36h11", nthreads=1, quad_decimate=1.0, refine_edges=1)
    _KEEP.append(det)  # never garbage-collect: Detector.__del__ segfaults in pupil-apriltags 1.0.4.post11
    out = {}
    for n in names:
        g = cv2.imread(os.path.join(data_dir, n), cv2.IMREAD_GRAYSCALE)
        out[n] = [{"id": int(d.tag_id), "corners": d.corners.tolist()} for d in det.detect(g)]
    return out


def run_aruco(data_dir, names, method):
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    p = cv2.aruco.DetectorParameters_create()
    p.cornerRefinementMethod = method
    out = {}
    for n in names:
        g = cv2.imread(os.path.join(data_dir, n), cv2.IMREAD_GRAYSCALE)
        corners, ids, _ = cv2.aruco.detectMarkers(g, d, parameters=p)
        out[n] = [] if ids is None else \
            [{"id": int(i), "corners": c.reshape(4, 2).tolist()} for c, i in zip(corners, ids.ravel())]
    return out


def score(gt, det):
    errs, n_gt, n_tp, n_fp, n_img = [], 0, 0, 0, 0
    for name, g in gt["images"].items():
        gtags = {k: np.array(v) for k, v in g["tags"].items()}
        n_gt += len(gtags)
        d = det.get(name)
        if d is None:
            continue
        n_img += 1
        centres = {k: v.mean(0) for k, v in gtags.items()}
        used = set()
        for t in d:
            c = np.array(t["corners"], float)
            if c.shape != (4, 2) or not np.all(np.isfinite(c)):
                n_fp += 1
                continue
            k = min(centres, key=lambda k: np.linalg.norm(centres[k] - c.mean(0)))
            edge = np.linalg.norm(gtags[k][1] - gtags[k][0])
            if np.linalg.norm(centres[k] - c.mean(0)) > 0.3 * edge or k in used:
                n_fp += 1
                continue
            used.add(k)
            n_tp += 1
            for p in c:
                j = np.argmin(np.linalg.norm(gtags[k] - p, axis=1))
                errs.append(p - gtags[k][j])
    v = np.array(errs) if errs else np.full((1, 2), np.nan)
    e = np.linalg.norm(v, axis=1)
    bias = v.mean(0)
    e_unb = np.linalg.norm(v - bias, axis=1)
    return dict(recall=n_tp / max(n_gt, 1), tp=n_tp, fp=n_fp, n_gt=n_gt, images=n_img,
                mean=float(np.mean(e)), rmse=float(np.sqrt(np.mean(e ** 2))), median=float(np.median(e)),
                p95=float(np.percentile(e, 95)), max=float(np.max(e)),
                bias_x=float(bias[0]), bias_y=float(bias[1]), rmse_unbiased=float(np.sqrt(np.mean(e_unb ** 2))))


def main():
    data_dir, res_dir = sys.argv[1], sys.argv[2]
    gt = json.load(open(os.path.join(data_dir, "gt.json")))
    names = sorted(gt["images"])
    dets = {}
    labels = {"tas_plain": "AprilTag (Humhu C++), no refinement   [repo, refine=0 filter=0]",
              "tas_refine": "+ direct edge refinement (paper)      [repo, refine=1 filter=0]",
              "tas_full": "+ refinement + cross-corner filter     [repo, refine=1 filter=1]",
              "apriltag3": "AprilTag 3 (pupil-apriltags)          [baseline]",
              "aruco_apriltag": "OpenCV ArUco, CORNER_REFINE_APRILTAG  [baseline]",
              "aruco_subpix": "OpenCV ArUco, CORNER_REFINE_SUBPIX    [baseline]"}
    for f in sorted(glob.glob(os.path.join(res_dir, "tas_*.json"))):
        dets[os.path.basename(f)[:-5]] = json.load(open(f))
    timing = {}
    for key, fn in [("apriltag3", lambda: run_apriltag3(data_dir, names)),
                    ("aruco_apriltag", lambda: run_aruco(data_dir, names, cv2.aruco.CORNER_REFINE_APRILTAG)),
                    ("aruco_subpix", lambda: run_aruco(data_dir, names, cv2.aruco.CORNER_REFINE_SUBPIX))]:
        t = time.time()
        dets[key] = fn()
        timing[key] = (time.time() - t) / len(names)
    results = {}
    print("\n[bench] %d images %dx%d, %d ground-truth tags in the first; corner error in pixels" %
          (len(names), gt["width"], gt["height"], len(next(iter(gt["images"].values()))["tags"])))
    print("[bench] %-62s %7s %4s %6s %6s %6s %6s %6s %14s %8s" % ("detector", "recall", "FP", "mean", "RMSE", "median", "p95", "max", "bias(x,y)", "RMSE-b"))
    for key in ["tas_plain", "tas_refine", "tas_full", "apriltag3", "aruco_apriltag", "aruco_subpix"]:
        if key not in dets:
            continue
        s = score(gt, dets[key])
        results[key] = s
        print("[bench] %-62s %6.1f%% %4d %6.3f %6.3f %6.3f %6.3f %6.3f %6.3f,%6.3f %8.3f" %
              (labels[key], 100 * s["recall"], s["fp"], s["mean"], s["rmse"], s["median"], s["p95"], s["max"],
               s["bias_x"], s["bias_y"], s["rmse_unbiased"]))
    json.dump(results, open(os.path.join(res_dir, "scores.json"), "w"), indent=1)
    ok = ("tas_plain" in results and "tas_refine" in results and
          results["tas_refine"]["rmse"] < results["tas_plain"]["rmse"] and
          results["tas_refine"]["recall"] >= 0.95 * results["tas_plain"]["recall"])
    print("[bench] refinement reduces corner RMSE: %s" % ok)
    print("[bench] (RMSE-b = RMSE after removing the detector's mean (x,y) offset; AprilTag 3 reports corners in a"
          " convention shifted by +0.5 px w.r.t. pixel-centre coordinates)")
    return 0 if ok else 1


if __name__ == "__main__":
    rc = main()
    sys.stdout.flush()
    # pupil-apriltags 1.0.4.post11 segfaults in Detector.__del__ at interpreter shutdown -> skip teardown
    os._exit(rc)
