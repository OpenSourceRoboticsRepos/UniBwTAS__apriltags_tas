#!/bin/bash
# Download one scenario of the paper's rendered AprilTag dataset (Kallwies & Forkel, ICRA 2020).
# Original host: UniBw SharePoint (see README.txt); used here: Hugging Face mirror
# NoeFontana/apriltag-validation-data (license "unknown", all rights with the original authors).
# Usage: fetch_paper_data.sh <dir> [forward|circle|random|rotation]   (sizes: 157 MB, 941 MB, 1.6 GB, 2.5 GB)
set -e
DIR=${1:?target dir}; SC=${2:-forward}
mkdir -p "$DIR"; cd "$DIR"
curl -fL -o "$SC.tar.xz" "https://huggingface.co/datasets/NoeFontana/apriltag-validation-data/resolve/main/$SC.tar.xz"
curl -fsL -o README.txt "https://huggingface.co/datasets/NoeFontana/apriltag-validation-data/resolve/main/README.txt"
tar xJf "$SC.tar.xz" && rm "$SC.tar.xz"
ls "$DIR/$SC"
