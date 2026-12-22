#!/usr/bin/env python3
"""048 T035 (042 T075) — Wide-Angle 1.26 mm Equidistant-Fisheye Lens Calibration Tool.

Fits OpenCV equidistant fisheye intrinsics (cx, cy, fx, fy, k1..k4) from checkerboard images
captured across the full 147 deg cone on 320x200 (or 640x400, auto-scaled to 320x200) and
emits a versioned `lens_cal_v1.json` (contracts/sidecar-schemas.md §3) including a 128-entry
monotone radial LUT (`r_px -> theta_deg`) for offline off-axis bearing and angular-rate scoring.
"""

from __future__ import annotations

import argparse
import glob
import math
from pathlib import Path
import sys

import numpy as np

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from sidecar_io import write_versioned_json


def build_radial_lut(
    fx: float, fy: float, k: list[float], r_max_px: float = 160.0, n_entries: int = 128
) -> list[float]:
    """Invert equidistant fisheye radial distortion r_d = f * theta * (1 + k1*t^2 + k2*t^4 + ...)."""
    f_avg = 0.5 * (fx + fy)
    k1, k2, k3, k4 = (k + [0.0, 0.0, 0.0, 0.0])[:4]
    thetas = np.linspace(0.0, math.radians(85.0), 4000)
    t2 = thetas * thetas
    theta_d = thetas * (1.0 + k1 * t2 + k2 * (t2 ** 2) + k3 * (t2 ** 3) + k4 * (t2 ** 4))
    r_d = f_avg * theta_d
    # Ensure strict monotonicity before inverting
    r_d = np.maximum.accumulate(r_d)
    r_grid = np.linspace(0.0, r_max_px, n_entries)
    theta_lut = np.interp(r_grid, r_d, np.degrees(thetas))
    return [round(float(x), 4) for x in theta_lut]


def calibrate_from_images(
    image_paths: list[Path],
    *,
    inner_cols: int = 7,
    inner_rows: int = 10,
    square_mm: float = 20.0,
    lens_id: str = "1.26mm_m12_ov9281_850nm",
    target_w: int = 320,
    target_h: int = 200,
) -> dict:
    import cv2  # imported lazily so build_radial_lut tests run even without cv2 on dev box

    objp = np.zeros((1, inner_cols * inner_rows, 3), np.float32)
    objp[0, :, :2] = np.mgrid[0:inner_cols, 0:inner_rows].T.reshape(-1, 2) * square_mm

    objpoints = []
    imgpoints = []
    img_shape = None
    for p in image_paths:
        img = cv2.imread(str(p), cv2.IMREAD_GRAYSCALE)
        if img is None:
            continue
        if img.shape[1] != target_w or img.shape[0] != target_h:
            img = cv2.resize(img, (target_w, target_h), interpolation=cv2.INTER_AREA)
        img_shape = (target_w, target_h)
        ok, corners = cv2.findChessboardCorners(
            img,
            (inner_cols, inner_rows),
            cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE,
        )
        if not ok:
            continue
        cv2.cornerSubPix(
            img,
            corners,
            (5, 5),
            (-1, -1),
            (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01),
        )
        objpoints.append(objp)
        imgpoints.append(corners.reshape(1, -1, 2).astype(np.float32))

    if len(objpoints) < 6 or img_shape is None:
        raise RuntimeError(f"Need >= 6 valid checkerboard views, found {len(objpoints)}")

    K = np.zeros((3, 3), dtype=np.float64)
    D = np.zeros((4, 1), dtype=np.float64)
    flags = (
        cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC
        + cv2.fisheye.CALIB_CHECK_COND
        + cv2.fisheye.CALIB_FIX_SKEW
    )
    rms, K, D, _, _ = cv2.fisheye.calibrate(
        objpoints,
        imgpoints,
        img_shape,
        K,
        D,
        None,
        None,
        flags,
        (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-6),
    )
    k_list = [round(float(x), 6) for x in D.ravel().tolist()]
    r_max_px = 160.0
    lut = build_radial_lut(float(K[0, 0]), float(K[1, 1]), k_list, r_max_px=r_max_px, n_entries=128)
    return {
        "format_version": 1,
        "lens_id": lens_id,
        "image_w": target_w,
        "image_h": target_h,
        "model": "equidistant_fisheye",
        "cx_px": round(float(K[0, 2]), 3),
        "cy_px": round(float(K[1, 2]), 3),
        "fx_px": round(float(K[0, 0]), 3),
        "fy_px": round(float(K[1, 1]), 3),
        "k": k_list,
        "max_half_angle_deg": 73.5,
        "reproj_rms_px": round(float(rms), 4),
        "radial_lut_r_max_px": r_max_px,
        "radial_lut_theta_deg": lut,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="048 T075 1.26 mm equidistant fisheye lens calibration")
    ap.add_argument("--images", required=True, help="Glob pattern for checkerboard PNG/JPG images")
    ap.add_argument("--inner-cols", type=int, default=7)
    ap.add_argument("--inner-rows", type=int, default=10)
    ap.add_argument("--square-mm", type=float, default=20.0)
    ap.add_argument("--out", required=True, help="Output lens_cal_v1.json path")
    args = ap.parse_args()

    paths = sorted(Path(p) for p in glob.glob(args.images))
    cal = calibrate_from_images(
        paths,
        inner_cols=args.inner_cols,
        inner_rows=args.inner_rows,
        square_mm=args.square_mm,
    )
    write_versioned_json(args.out, cal, format_version=1)
    print(f"calibrate_lens: wrote {args.out} (reproj_rms_px={cal['reproj_rms_px']})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
