#!/usr/bin/env python3
"""Compare corner estimates of two detector configurations on the same (real/rendered) image without
ground truth: per tag id, displacement of each corner between configuration A and B.
Usage: corner_consistency.py A.json B.json LABEL"""
import json, sys
import numpy as np

a = {d["id"]: np.array(d["corners"]) for d in json.load(open(sys.argv[1]))}
b = {d["id"]: np.array(d["corners"]) for d in json.load(open(sys.argv[2]))}
common = sorted(set(a) & set(b))
sh = np.concatenate([np.linalg.norm(a[i] - b[i], axis=1) for i in common]) if common else np.array([np.nan])
print("[example] %s: %d tags in common, corner displacement mean=%.3f median=%.3f p95=%.3f max=%.3f px"
      % (sys.argv[3], len(common), np.nanmean(sh), np.nanmedian(sh), np.nanpercentile(sh, 95), np.nanmax(sh)))
