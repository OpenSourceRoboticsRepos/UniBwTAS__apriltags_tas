#!/usr/bin/env python3
"""Render synthetic AprilTag-grid images with exactly known tag-corner positions.

Board layout follows the upstream example image (example_images/0001.png): a checkerboard whose
black squares are replaced by 36h11 tags, framed by a ring of plain black squares, so that every
tag corner is a cross (X) junction (the configuration assumed by filter_cross_corners).

Image formation: board bitmap -> perspective warp to an s-times supersampled image -> exact box
downsampling (area integration of each pixel) -> Gaussian blur (optics) -> Gaussian noise.
Pixel convention: integer coordinates are pixel centres.

Usage: synth_tags.py OUT_DIR [N_IMAGES] [SEED]
Writes OUT_DIR/img_XXXX.png and OUT_DIR/gt.json ({image: {tag_id: [[x,y]*4]}}).
"""
import json, os, sys
import cv2
import numpy as np

W, H = 1280, 960
FX = FY = 1000.0
CX, CY = (W - 1) / 2.0, (H - 1) / 2.0
K = np.array([[FX, 0, CX], [0, FY, CY], [0, 0, 1]])
ROWS, COLS = 4, 6          # inner checkerboard cells (tags on (r+c) even)
BITS = 8                   # 36h11 tag = 6x6 data bits + 1-bit black border
UNIT = 0.01                # metres per bit -> tag edge 8 cm
SS = 8                     # supersampling factor
PX_PER_BIT = 16            # resolution of the source bitmap
# Scenario parameters (environment variables)
#   SYN_LAYOUT=grid|isolated   grid: tags touching at corners (checkerboard, as in the repo example)
#                              isolated: every tag has a 1-bit white margin (no cross corners)
#   SYN_BLACK / SYN_WHITE      grey levels of the printed black / white
#   SYN_BLUR="lo,hi"           Gaussian optical blur sigma range [px] (0 = ideal pinhole + box pixel)
#   SYN_NOISE="lo,hi"          additive Gaussian noise sigma range [grey levels]
LAYOUT = os.environ.get("SYN_LAYOUT", "grid")
BLACK, WHITE = int(os.environ.get("SYN_BLACK", 30)), int(os.environ.get("SYN_WHITE", 220))
BLUR = [float(v) for v in os.environ.get("SYN_BLUR", "0.5,1.2").split(",")]
NOISE = [float(v) for v in os.environ.get("SYN_NOISE", "1,4").split(",")]


def tag_bitmap(dictionary, tag_id):
    if hasattr(cv2.aruco, "drawMarker"):
        m = cv2.aruco.drawMarker(dictionary, tag_id, BITS, borderBits=1)
    else:
        m = cv2.aruco.generateImageMarker(dictionary, tag_id, BITS, borderBits=1)
    return (m > 127).astype(np.uint8)


def board():
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    if LAYOUT == "isolated":
        cell = BITS + 2
        nr, nc = 3, 4
        bits = np.ones((nr * cell + 2, nc * cell + 2), np.uint8)
        tags = {}
        for r in range(nr):
            for c in range(nc):
                tid = r * nc + c
                x0, y0 = 1 + c * cell + 1, 1 + r * cell + 1
                bits[y0:y0 + BITS, x0:x0 + BITS] = tag_bitmap(d, tid)
                tags[tid] = [(x0, y0), (x0 + BITS, y0), (x0 + BITS, y0 + BITS), (x0, y0 + BITS)]
        img = np.where(np.kron(bits, np.ones((PX_PER_BIT, PX_PER_BIT), np.uint8)) > 0, WHITE, BLACK)
        return img.astype(np.uint8), tags, (bits.shape[1], bits.shape[0])
    nb_r, nb_c = (ROWS + 2) * BITS, (COLS + 2) * BITS
    bits = np.ones((nb_r, nb_c), np.uint8)
    tags = {}
    tid = 0
    for r in range(ROWS + 2):
        for c in range(COLS + 2):
            if (r + c) % 2:
                continue
            sl = np.s_[r * BITS:(r + 1) * BITS, c * BITS:(c + 1) * BITS]
            if r in (0, ROWS + 1) or c in (0, COLS + 1):
                bits[sl] = 0                  # outer ring: plain black squares
            else:
                bits[sl] = tag_bitmap(d, tid)
                x0, y0 = c * BITS, r * BITS   # corners in bit units (bit edges)
                tags[tid] = [(x0, y0), (x0 + BITS, y0), (x0 + BITS, y0 + BITS), (x0, y0 + BITS)]
                tid += 1
    img = np.where(np.kron(bits, np.ones((PX_PER_BIT, PX_PER_BIT), np.uint8)) > 0, WHITE, BLACK)
    return img.astype(np.uint8), tags, (nb_c, nb_r)


def rot(axis, ang):
    return cv2.Rodrigues(np.asarray(axis, float) * ang)[0]


def random_homography(rng, size_bits):
    """Homography from board bit-coordinates to image pixel coordinates."""
    wb, hb = size_bits
    tilt = np.deg2rad(rng.uniform(0, 60))
    phi = rng.uniform(0, 2 * np.pi)
    R = rot([np.cos(phi), np.sin(phi), 0], tilt) @ rot([0, 0, 1], np.deg2rad(rng.uniform(-30, 30)))
    z = rng.uniform(0.6, 1.5)
    t = np.array([rng.uniform(-0.15, 0.15), rng.uniform(-0.1, 0.1), z])
    # board point (bx,by) -> metric plane point centred on the board
    A = np.array([[UNIT, 0, -UNIT * wb / 2], [0, UNIT, -UNIT * hb / 2], [0, 0, 1]])
    Hm = K @ np.column_stack([R[:, 0], R[:, 1], t])
    return Hm @ A


def apply(Hm, pts):
    p = np.column_stack([np.asarray(pts, float), np.ones(len(pts))]) @ Hm.T
    return p[:, :2] / p[:, 2:]


def render(src, Hb, rng, blur_sigma, noise_sigma):
    # source pixel p = PX_PER_BIT*b - 0.5 ; supersampled u = SS*(x+0.5) - 0.5
    S_src = np.array([[PX_PER_BIT, 0, -0.5], [0, PX_PER_BIT, -0.5], [0, 0, 1]])
    S_up = np.array([[SS, 0, SS / 2 - 0.5], [0, SS, SS / 2 - 0.5], [0, 0, 1]])
    Hs = S_up @ Hb @ np.linalg.inv(S_src)
    bg = int(rng.uniform(90, 160))
    up = cv2.warpPerspective(src, Hs, (W * SS, H * SS), flags=cv2.INTER_LINEAR,
                             borderMode=cv2.BORDER_CONSTANT, borderValue=bg)
    img = up.reshape(H, SS, W, SS).mean(axis=(1, 3))          # exact area integration
    if blur_sigma > 0:
        img = cv2.GaussianBlur(img, (0, 0), blur_sigma)
    img = img + rng.normal(0, noise_sigma, img.shape)
    return np.clip(np.round(img), 0, 255).astype(np.uint8)


def main():
    out = sys.argv[1]
    n = int(sys.argv[2]) if len(sys.argv) > 2 else 40
    rng = np.random.default_rng(int(sys.argv[3]) if len(sys.argv) > 3 else 0)
    os.makedirs(out, exist_ok=True)
    src, tags, size_bits = board()
    gt = {}
    i = 0
    while i < n:
        Hb = random_homography(rng, size_bits)
        corners = apply(Hb, [(0, 0), (size_bits[0], 0), size_bits, (0, size_bits[1])])
        if corners[:, 0].min() < 20 or corners[:, 1].min() < 20 or \
           corners[:, 0].max() > W - 21 or corners[:, 1].max() > H - 21:
            continue
        blur = rng.uniform(*BLUR)
        noise = rng.uniform(*NOISE)
        img = render(src, Hb, rng, blur, noise)
        name = "img_%04d.png" % i
        cv2.imwrite(os.path.join(out, name), img)
        gt[name] = {"blur": blur, "noise": noise,
                    "tags": {str(t): apply(Hb, c).tolist() for t, c in tags.items()}}
        i += 1
    json.dump({"K": K.tolist(), "width": W, "height": H, "images": gt}, open(os.path.join(out, "gt.json"), "w"))
    print("[synth] wrote %d images (%d tags each, layout=%s, black/white=%d/%d, blur=%s, noise=%s) to %s"
          % (n, len(tags), LAYOUT, BLACK, WHITE, BLUR, NOISE, out))


if __name__ == "__main__":
    main()
