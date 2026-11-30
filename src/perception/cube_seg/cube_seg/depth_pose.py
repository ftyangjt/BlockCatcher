"""Estimate visible surface geometry from a mask and registered metric depth."""

import cv2
import numpy as np


def deproject(pixels, depth, info):
    matrix = np.asarray(info.k).reshape(3, 3)
    model = info.distortion_model
    if not np.any(info.d):
        rays = (pixels - matrix[:2, 2]) / matrix.diagonal()[:2]
    elif model in ("plumb_bob", "rational_polynomial"):
        rays = cv2.undistortPoints(pixels[:, None], matrix, np.asarray(info.d))[:, 0]
    elif model == "equidistant":
        rays = cv2.fisheye.undistortPoints(pixels[:, None], matrix, np.asarray(info.d))[:, 0]
    elif model == "realsense_inverse_brown_conrady":
        import pyrealsense2 as rs

        intrinsics = rs.intrinsics()
        intrinsics.width, intrinsics.height = info.width, info.height
        intrinsics.fx, intrinsics.fy = matrix[0, 0], matrix[1, 1]
        intrinsics.ppx, intrinsics.ppy = matrix[0, 2], matrix[1, 2]
        intrinsics.model = rs.distortion.inverse_brown_conrady
        intrinsics.coeffs = list(info.d)
        return np.asarray([
            rs.rs2_deproject_pixel_to_point(intrinsics, pixel.tolist(), float(z))
            for pixel, z in zip(pixels, depth)
        ])
    else:
        raise ValueError(f"Unsupported camera distortion model: {model}")
    return np.column_stack((rays * depth[:, None], depth))


def dominant_normal(points):
    """Fit the strongest plane and face its normal toward the camera."""
    rng = np.random.default_rng(0)
    triplets = points[rng.integers(len(points), size=(96, 3))]
    normals = np.cross(triplets[:, 1] - triplets[:, 0], triplets[:, 2] - triplets[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    usable = lengths > 1e-8
    if not np.any(usable):
        return None, None
    normals = normals[usable] / lengths[usable, None]
    offsets = np.sum(normals * triplets[usable, 0], axis=1)
    tolerance_m = max(0.006, 0.005 * float(np.median(points[:, 2])))
    inliers = np.abs(np.einsum("ij,kj->ik", points, normals) - offsets) <= tolerance_m
    best = inliers[:, np.argmax(np.count_nonzero(inliers, axis=0))]
    if np.count_nonzero(best) < max(24, 0.55 * len(points)):
        return None, None

    face = points[best]
    center = face.mean(axis=0)
    _, spread, axes = np.linalg.svd(face - center, full_matrices=False)
    if spread[1] / np.sqrt(len(face)) < 0.003 or spread[2] > 0.4 * spread[1]:
        return None, None
    normal = axes[-1]
    if normal @ center > 0:
        normal = -normal
    return normal.tolist(), float(best.mean())


def estimate_surface(mask, depth_m, info):
    """Use interior depth samples to estimate a position and optional face normal."""
    interior = cv2.erode(mask.astype(np.uint8), np.ones((3, 3), dtype=np.uint8))
    y, x = np.nonzero(interior & np.isfinite(depth_m) & (depth_m > 0))
    if len(x) < 24:
        return None

    z = depth_m[y, x]
    median = np.median(z)
    deviation = np.abs(z - median)
    keep = deviation <= max(0.025, 4.0 * np.median(deviation))
    indices = np.flatnonzero(keep)
    if len(indices) < 24:
        return None

    sample = indices[np.linspace(0, len(indices) - 1, min(len(indices), 512), dtype=int)]
    pixels = np.column_stack((x[sample], y[sample])).astype(np.float64)
    points = deproject(pixels, z[sample], info)
    if not np.all(np.isfinite(points)):
        return None
    normal, inlier_fraction = dominant_normal(points)
    return {
        "position_camera_m": np.median(points, axis=0).tolist(),
        "surface_normal_camera": normal,
        "normal_inlier_fraction": inlier_fraction,
        "depth_pixel_count": int(len(indices)),
    }
