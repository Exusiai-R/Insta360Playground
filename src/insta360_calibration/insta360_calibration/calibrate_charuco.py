import argparse
import json
from pathlib import Path

import cv2
import numpy as np
import yaml
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix

from .common import (
    average_transforms,
    camera_matrix_to_offsets,
    create_charuco_board,
    detect_charuco,
    load_images,
    rotation_matrix_to_euler_zyx_degrees,
)

SDK_SOURCE_WIDTH = 10752.0
SDK_SOURCE_HEIGHT = 5376.0
SDK_REFERENCE_EXTRINSICS = {
    "rotation_deg_back_to_front": [0.161, 0.345, -0.342],
    "translation": [-0.001815, 0.000255, -0.032240],
}
SDK_LENS_PROFILES = {
    "front": {
        "center": [8064.150, 2695.390],
        "radius": 2653.695,
        "coeff4": [1.0, -0.18789330, 0.26976317, -0.08840336],
    },
    "back": {
        "center": [2695.070, 2685.860],
        "radius": 2659.246,
        "coeff4": [1.0, -0.18826792, 0.27027416, -0.08805816],
    },
}


def euler_zyx_degrees_to_rotation_matrix(rotation_deg):
    roll, pitch, yaw = np.deg2rad(np.asarray(rotation_deg, dtype=np.float64))
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, cr, -sr],
            [0.0, sr, cr],
        ],
        dtype=np.float64,
    )
    ry = np.array(
        [
            [cp, 0.0, sp],
            [0.0, 1.0, 0.0],
            [-sp, 0.0, cp],
        ],
        dtype=np.float64,
    )
    rz = np.array(
        [
            [cy, -sy, 0.0],
            [sy, cy, 0.0],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    return rz @ ry @ rx


def physical_to_virtual_node_rotation_degrees(physical_back_to_front_rotation):
    # The runtime virtual-camera mapper already applies the ideal front/back
    # direction flip for the rear lens. Export only the residual rotation.
    ideal_back_to_front = euler_zyx_degrees_to_rotation_matrix([0.0, 180.0, 0.0])
    residual_rotation = ideal_back_to_front.T @ physical_back_to_front_rotation
    return rotation_matrix_to_euler_zyx_degrees(residual_rotation)


def charuco_object_image_points(board, detection):
    ids = detection["charuco_ids"].reshape(-1).astype(np.int32)
    image_points = detection["charuco_corners"].astype(np.float64).reshape(-1, 1, 2)
    object_points = np.asarray(board.chessboardCorners, dtype=np.float64)[ids].reshape(-1, 1, 3)
    return object_points, image_points


def detection_quality(image_size, image_points):
    width, height = image_size
    pts = image_points.reshape(-1, 2)
    if len(pts) == 0:
        return {"count": 0, "coverage": 0.0, "edge_coverage": 0.0}

    min_xy = pts.min(axis=0)
    max_xy = pts.max(axis=0)
    coverage = float(((max_xy[0] - min_xy[0]) / max(width, 1)) * ((max_xy[1] - min_xy[1]) / max(height, 1)))

    margin = 0.18
    near_left = np.any(pts[:, 0] < width * margin)
    near_right = np.any(pts[:, 0] > width * (1.0 - margin))
    near_top = np.any(pts[:, 1] < height * margin)
    near_bottom = np.any(pts[:, 1] > height * (1.0 - margin))
    edge_coverage = float((near_left + near_right + near_top + near_bottom) / 4.0)
    return {
        "count": int(len(pts)),
        "coverage": coverage,
        "edge_coverage": edge_coverage,
    }


def charuco_homography_error(object_points, image_points):
    src = object_points.reshape(-1, 3)[:, :2].astype(np.float64)
    dst = image_points.reshape(-1, 2).astype(np.float64)
    homography, mask = cv2.findHomography(src, dst, cv2.RANSAC, 5.0)
    if homography is None or mask is None:
        return None, 0.0
    projected = cv2.perspectiveTransform(src.reshape(-1, 1, 2), homography).reshape(-1, 2)
    error = cv2.norm(dst, projected, cv2.NORM_L2) / np.sqrt(max(len(dst), 1))
    inlier_ratio = float(np.sum(mask)) / max(len(mask), 1)
    return float(error), inlier_ratio


def collect_detections(image_dir, board, dictionary, min_corners, min_coverage, max_homography_error=0.0):
    object_points = []
    image_points = []
    images = []
    image_size = None
    detections_by_stem = {}
    quality_by_stem = {}
    rejected = []

    for path in load_images(image_dir):
        image = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if image is None:
            continue
        height, width = image.shape[:2]
        if image_size is None:
            image_size = (width, height)
        elif image_size != (width, height):
            rejected.append({"image": str(path), "reason": f"size mismatch {(width, height)} != {image_size}"})
            continue

        detection = detect_charuco(image, board, dictionary)
        if detection is None or detection["count"] < min_corners:
            rejected.append({"image": str(path), "reason": "not enough charuco corners"})
            continue

        obj, img = charuco_object_image_points(board, detection)
        quality = detection_quality(image_size, img)
        homography_error, homography_inlier_ratio = charuco_homography_error(obj, img)
        if quality["coverage"] < min_coverage:
            rejected.append({
                "image": str(path),
                "reason": f"coverage {quality['coverage']:.3f} < {min_coverage:.3f}",
                **quality,
            })
            continue
        if max_homography_error > 0.0 and (homography_error is None or homography_error > max_homography_error):
            rejected.append({
                "image": str(path),
                "reason": "charuco geometry homography check failed",
                "homography_error": homography_error,
                "homography_inlier_ratio": homography_inlier_ratio,
                **quality,
            })
            continue

        object_points.append(obj)
        image_points.append(img)
        images.append(path)
        detections_by_stem[path.stem] = detection
        quality["homography_error"] = homography_error
        quality["homography_inlier_ratio"] = homography_inlier_ratio
        quality_by_stem[path.stem] = quality

    return object_points, image_points, images, image_size, detections_by_stem, quality_by_stem, rejected


def board_homography_score(data_dir, squares_x, squares_y, square_length, marker_length, dictionary_name, max_samples=12):
    board = create_charuco_board(squares_x, squares_y, square_length, marker_length, dictionary_name)
    dictionary = board.dictionary
    errors = []
    inlier_ratios = []
    counts = []

    for lens_name in ["front", "back"]:
        paths = load_images(Path(data_dir) / lens_name)
        if not paths:
            continue
        sample_indices = np.linspace(0, len(paths) - 1, min(max_samples, len(paths)), dtype=np.int64)
        for idx in sample_indices:
            image = cv2.imread(str(paths[int(idx)]), cv2.IMREAD_COLOR)
            if image is None:
                continue
            detection = detect_charuco(image, board, dictionary)
            if detection is None or detection["count"] < 8:
                continue
            obj, img = charuco_object_image_points(board, detection)
            src = obj.reshape(-1, 3)[:, :2].astype(np.float64)
            dst = img.reshape(-1, 2).astype(np.float64)
            homography, mask = cv2.findHomography(src, dst, cv2.RANSAC, 5.0)
            if homography is None or mask is None:
                continue
            projected = cv2.perspectiveTransform(src.reshape(-1, 1, 2), homography).reshape(-1, 2)
            error = cv2.norm(dst, projected, cv2.NORM_L2) / np.sqrt(max(len(dst), 1))
            inlier_ratio = float(np.sum(mask)) / max(len(mask), 1)
            errors.append(float(error))
            inlier_ratios.append(inlier_ratio)
            counts.append(int(detection["count"]))

    if not errors:
        return {
            "squares_x": int(squares_x),
            "squares_y": int(squares_y),
            "score": float("inf"),
            "median_homography_error": None,
            "mean_inlier_ratio": 0.0,
            "samples": 0,
            "mean_detected_corners": 0.0,
        }

    median_error = float(np.median(errors))
    mean_inlier_ratio = float(np.mean(inlier_ratios))
    score = median_error / max(mean_inlier_ratio, 0.05)
    return {
        "squares_x": int(squares_x),
        "squares_y": int(squares_y),
        "score": float(score),
        "median_homography_error": median_error,
        "mean_inlier_ratio": mean_inlier_ratio,
        "samples": int(len(errors)),
        "mean_detected_corners": float(np.mean(counts)),
    }


def choose_charuco_board(data_dir, args):
    candidates = [
        board_homography_score(
            data_dir,
            args.squares_x,
            args.squares_y,
            args.square_length,
            args.marker_length,
            args.dictionary,
        )
    ]
    if not args.no_auto_board_orientation and args.squares_x != args.squares_y:
        candidates.append(
            board_homography_score(
                data_dir,
                args.squares_y,
                args.squares_x,
                args.square_length,
                args.marker_length,
                args.dictionary,
            )
        )

    best = min(candidates, key=lambda item: item["score"])
    if best["squares_x"] != args.squares_x or best["squares_y"] != args.squares_y:
        print(
            "Auto-corrected Charuco board orientation: "
            f"requested {args.squares_x}x{args.squares_y}, using {best['squares_x']}x{best['squares_y']} "
            f"(median homography error {best['median_homography_error']:.3f}px)."
        )
    return create_charuco_board(
        best["squares_x"],
        best["squares_y"],
        args.square_length,
        args.marker_length,
        args.dictionary,
    ), best, candidates


def initial_camera_matrix(image_size):
    width, height = image_size
    focal = min(width, height) / np.pi
    return np.array(
        [
            [focal, 0.0, (width - 1) * 0.5],
            [0.0, focal, (height - 1) * 0.5],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )


def run_fisheye_calibration(object_points, image_points, image_size, flag_sets):
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 200, 1e-7)
    best = None
    errors = []

    for label, flags in flag_sets:
        k = initial_camera_matrix(image_size)
        d = np.zeros((4, 1), dtype=np.float64)
        try:
            rms, camera_matrix, dist_coeffs, rvecs, tvecs = cv2.fisheye.calibrate(
                object_points,
                image_points,
                image_size,
                k,
                d,
                flags=flags,
                criteria=criteria,
            )
        except cv2.error as exc:
            errors.append({"label": label, "error": str(exc)})
            continue

        fx = float(camera_matrix[0, 0])
        fy = float(camera_matrix[1, 1])
        cx = float(camera_matrix[0, 2])
        cy = float(camera_matrix[1, 2])
        width, height = image_size
        plausible = (
            0.05 * width < fx < 2.5 * width and
            0.05 * height < fy < 2.5 * height and
            -0.25 * width < cx < 1.25 * width and
            -0.25 * height < cy < 1.25 * height and
            np.all(np.isfinite(camera_matrix)) and
            np.all(np.isfinite(dist_coeffs))
        )
        if not plausible:
            errors.append({"label": label, "error": "implausible intrinsics", "rms": float(rms)})
            continue

        candidate = {
            "label": label,
            "rms": float(rms),
            "camera_matrix": camera_matrix,
            "dist_coeffs": dist_coeffs,
            "rvecs": rvecs,
            "tvecs": tvecs,
        }
        if best is None or candidate["rms"] < best["rms"]:
            best = candidate

    if best is None:
        raise RuntimeError(f"fisheye calibration failed for all flag sets: {errors}")
    best["attempt_errors"] = errors
    return best


def per_view_reprojection_errors(object_points, image_points, rvecs, tvecs, camera_matrix, dist_coeffs):
    errors = []
    for obj, img, rvec, tvec in zip(object_points, image_points, rvecs, tvecs):
        projected, _ = cv2.fisheye.projectPoints(obj, rvec, tvec, camera_matrix, dist_coeffs)
        err = cv2.norm(img, projected, cv2.NORM_L2) / np.sqrt(max(len(obj), 1))
        errors.append(float(err))
    return errors


def reprojection_inlier_indices(errors, max_error):
    if not errors:
        return []
    values = np.asarray(errors, dtype=np.float64)
    median = float(np.median(values))
    mad = float(np.median(np.abs(values - median)))
    robust_limit = median + 3.5 * max(1.4826 * mad, 1e-6)
    limit = min(float(max_error), robust_limit) if max_error > 0.0 else robust_limit
    return [idx for idx, value in enumerate(values) if value <= limit]


def calibrate_lens_once(object_points, image_points, image_size):
    flag_sets = [
        ("guess_recompute_fix_skew_check", cv2.fisheye.CALIB_USE_INTRINSIC_GUESS | cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW | cv2.fisheye.CALIB_CHECK_COND),
        ("guess_recompute_fix_skew", cv2.fisheye.CALIB_USE_INTRINSIC_GUESS | cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW),
        ("guess_recompute", cv2.fisheye.CALIB_USE_INTRINSIC_GUESS | cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC),
        ("recompute_fix_skew", cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW),
    ]
    result = run_fisheye_calibration(object_points, image_points, image_size, flag_sets)
    result["per_view_errors"] = per_view_reprojection_errors(
        object_points,
        image_points,
        result["rvecs"],
        result["tvecs"],
        result["camera_matrix"],
        result["dist_coeffs"],
    )
    return result


def subset(values, indices):
    return [values[idx] for idx in indices]


def split_image_sdk_layout(image_size):
    width, height = image_size
    return {
        "input_width": float(width * 2),
        "input_height": float(height),
        "half_width": float(width),
        "crop_x": 0.0,
        "crop_y": 0.0,
    }


def raw_center_to_split_center(name, raw_center, image_size):
    layout = split_image_sdk_layout(image_size)
    sx = layout["input_width"] / SDK_SOURCE_WIDTH
    sy = layout["input_height"] / SDK_SOURCE_HEIGHT
    full_x = float(raw_center[0]) * sx
    full_y = float(raw_center[1]) * sy

    if name == "front":
        half_x = full_x - layout["half_width"]
        split_x = full_y
        split_y = (layout["half_width"] - 1.0) - half_x
    else:
        split_x = (layout["input_height"] - 1.0) - full_y
        split_y = full_x
    return np.array([split_x - layout["crop_x"], split_y - layout["crop_y"]], dtype=np.float64)


def split_center_to_raw_center(name, split_center, image_size):
    layout = split_image_sdk_layout(image_size)
    sx = layout["input_width"] / SDK_SOURCE_WIDTH
    sy = layout["input_height"] / SDK_SOURCE_HEIGHT
    split_x = float(split_center[0]) + layout["crop_x"]
    split_y = float(split_center[1]) + layout["crop_y"]

    if name == "front":
        full_y = split_x
        half_x = (layout["half_width"] - 1.0) - split_y
        full_x = layout["half_width"] + half_x
    else:
        full_y = (layout["input_height"] - 1.0) - split_x
        full_x = split_y
    return [float(full_x / sx), float(full_y / sy)]


def sdk_lens_initial(name, image_size):
    profile = SDK_LENS_PROFILES[name]
    layout = split_image_sdk_layout(image_size)
    sx = layout["input_width"] / SDK_SOURCE_WIDTH
    sy = layout["input_height"] / SDK_SOURCE_HEIGHT
    scale = (sx + sy) * 0.5
    return {
        "name": name,
        "center": raw_center_to_split_center(name, profile["center"], image_size),
        "source_center": [float(x) for x in profile["center"]],
        "radius": float(profile["radius"]) * scale,
        "source_radius": float(profile["radius"]),
        "coeff4": np.asarray(profile["coeff4"], dtype=np.float64),
    }


def sdk_projected_radius(theta, radius, coeff4):
    x = np.clip(theta / (np.pi * 0.5), 0.0, 1.5)
    x2 = x * x
    return radius * (coeff4[0] * x + coeff4[1] * x * x2 + coeff4[2] * x * x2 * x2 + coeff4[3] * x * x2 * x2 * x2)


def sdk_inverse_theta(rho, radius, coeff4):
    target = np.asarray(rho, dtype=np.float64) / max(float(radius), 1e-9)
    lo = np.zeros_like(target)
    hi = np.full_like(target, 1.5)
    for _ in range(32):
        mid = (lo + hi) * 0.5
        mid2 = mid * mid
        value = coeff4[0] * mid + coeff4[1] * mid * mid2 + coeff4[2] * mid * mid2 * mid2 + coeff4[3] * mid * mid2 * mid2 * mid2
        lo = np.where(value < target, mid, lo)
        hi = np.where(value >= target, mid, hi)
    return (lo + hi) * 0.5 * (np.pi * 0.5)


def sdk_pixels_to_rays(name, image_points, lens):
    pts = image_points.reshape(-1, 2).astype(np.float64)
    delta = pts - lens["center"].reshape(1, 2)
    rho = np.linalg.norm(delta, axis=1)
    safe_rho = np.maximum(rho, 1e-9)
    rotated_dx = delta[:, 0] / safe_rho
    rotated_dy = delta[:, 1] / safe_rho

    if name == "front":
        raw_dx = -rotated_dy
        raw_dy = -rotated_dx
    else:
        raw_dx = rotated_dy
        raw_dy = rotated_dx

    theta = sdk_inverse_theta(rho, lens["radius"], lens["coeff4"])
    sin_theta = np.sin(theta)
    rays = np.column_stack([raw_dx * sin_theta, -raw_dy * sin_theta, np.cos(theta)])
    return rays


def sdk_project_points(name, object_points, rvec, tvec, lens):
    obj = object_points.reshape(-1, 3).astype(np.float64)
    rotation, _ = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64).reshape(3, 1))
    cam = (rotation @ obj.T).T + np.asarray(tvec, dtype=np.float64).reshape(1, 3)
    x = cam[:, 0]
    y = cam[:, 1]
    z = cam[:, 2]
    planar_r = np.sqrt(x * x + y * y)
    safe_r = np.maximum(planar_r, 1e-9)
    theta = np.arctan2(planar_r, np.abs(z))
    rho = sdk_projected_radius(theta, lens["radius"], lens["coeff4"])

    raw_dx = x / safe_r
    raw_dy = -y / safe_r
    if name == "front":
        rotated_dx = -raw_dy
        rotated_dy = -raw_dx
    else:
        rotated_dx = raw_dy
        rotated_dy = raw_dx

    projected = np.column_stack([
        lens["center"][0] + rotated_dx * rho,
        lens["center"][1] + rotated_dy * rho,
    ])
    valid = np.logical_and(z > 1e-5, theta < np.deg2rad(100.0))
    return projected, valid


def initial_pose_from_sdk_rays(name, object_points, image_points, lens):
    obj = object_points.reshape(-1, 3).astype(np.float64)
    rays = sdk_pixels_to_rays(name, image_points, lens)
    z = np.maximum(rays[:, 2], 0.05)
    normalized = np.column_stack([rays[:, 0] / z, rays[:, 1] / z]).astype(np.float64)
    camera_matrix = np.eye(3, dtype=np.float64)
    try:
        ok, rvec, tvec = cv2.solvePnP(
            obj,
            normalized,
            camera_matrix,
            None,
            flags=cv2.SOLVEPNP_ITERATIVE,
        )
    except cv2.error:
        ok = False
    if not ok:
        rvec = np.zeros((3, 1), dtype=np.float64)
        tvec = np.array([[0.0], [0.0], [0.6]], dtype=np.float64)
    if float(tvec[2]) < 0.05:
        tvec[2] = abs(float(tvec[2])) + 0.2
    return rvec.reshape(3), tvec.reshape(3)


def sdk_lens_from_vector(name, image_size, x):
    initial = sdk_lens_initial(name, image_size)
    radius_scale = float(np.exp(x[2]))
    return {
        "name": name,
        "center": initial["center"] + np.asarray(x[:2], dtype=np.float64),
        "radius": initial["radius"] * radius_scale,
        "radius_scale": radius_scale,
        "coeff4": initial["coeff4"],
        "initial": initial,
    }


def sdk_residual_vector(x, name, object_points, image_points, image_size):
    lens = sdk_lens_from_vector(name, image_size, x[:3])
    residuals = []
    pose_values = x[3:]
    for idx, (obj, img) in enumerate(zip(object_points, image_points)):
        pose = pose_values[idx * 6:(idx + 1) * 6]
        projected, valid = sdk_project_points(name, obj, pose[:3], pose[3:], lens)
        observed = img.reshape(-1, 2)
        res = (projected - observed).reshape(-1)
        if not np.all(valid):
            invalid = np.repeat(~valid, 2)
            res[invalid] += 200.0
        residuals.append(res)
    return np.concatenate(residuals) if residuals else np.array([], dtype=np.float64)


def sdk_per_view_errors(x, name, object_points, image_points, image_size):
    lens = sdk_lens_from_vector(name, image_size, x[:3])
    errors = []
    pose_values = x[3:]
    for idx, (obj, img) in enumerate(zip(object_points, image_points)):
        pose = pose_values[idx * 6:(idx + 1) * 6]
        projected, _ = sdk_project_points(name, obj, pose[:3], pose[3:], lens)
        observed = img.reshape(-1, 2)
        err = cv2.norm(observed, projected, cv2.NORM_L2) / np.sqrt(max(len(observed), 1))
        errors.append(float(err))
    return errors


def optimize_sdk_lens(name, object_points, image_points, image_size, args):
    initial_lens = sdk_lens_initial(name, image_size)
    poses = [initial_pose_from_sdk_rays(name, obj, img, initial_lens) for obj, img in zip(object_points, image_points)]
    x0_parts = [np.zeros(3, dtype=np.float64)]
    for rvec, tvec in poses:
        x0_parts.append(np.concatenate([rvec, tvec]))
    x0 = np.concatenate(x0_parts)

    center_bound = float(args.sdk_center_bound_px)
    radius_bound = float(args.sdk_radius_bound)
    lower = np.full_like(x0, -np.inf)
    upper = np.full_like(x0, np.inf)
    lower[:2] = -center_bound
    upper[:2] = center_bound
    lower[2] = np.log(1.0 / radius_bound)
    upper[2] = np.log(radius_bound)

    residual_count = sum(points.reshape(-1, 2).shape[0] * 2 for points in image_points)
    jac_sparsity = lil_matrix((residual_count, len(x0)), dtype=np.int8)
    row = 0
    for idx, points in enumerate(image_points):
        point_residuals = points.reshape(-1, 2).shape[0] * 2
        jac_sparsity[row:row + point_residuals, 0:3] = 1
        pose_col = 3 + idx * 6
        jac_sparsity[row:row + point_residuals, pose_col:pose_col + 6] = 1
        row += point_residuals

    print(f"Optimizing {name}: images={len(image_points)} residuals={residual_count} variables={len(x0)}")
    result = least_squares(
        sdk_residual_vector,
        x0,
        bounds=(lower, upper),
        args=(name, object_points, image_points, image_size),
        jac_sparsity=jac_sparsity.tocsr(),
        loss="soft_l1",
        f_scale=float(args.sdk_loss_f_scale),
        max_nfev=int(args.sdk_max_nfev),
        verbose=0,
    )
    errors = sdk_per_view_errors(result.x, name, object_points, image_points, image_size)
    total_points = sum(len(points) for points in image_points)
    residual = sdk_residual_vector(result.x, name, object_points, image_points, image_size)
    rms = float(np.sqrt(np.sum(residual * residual) / max(total_points, 1)))
    return result, errors, rms


def optimize_sdk_pose_for_view(name, object_points, image_points, lens):
    rvec, tvec = initial_pose_from_sdk_rays(name, object_points, image_points, lens)
    x0 = np.concatenate([rvec, tvec])

    def residual(pose):
        projected, valid = sdk_project_points(name, object_points, pose[:3], pose[3:], lens)
        res = (projected - image_points.reshape(-1, 2)).reshape(-1)
        if not np.all(valid):
            res[np.repeat(~valid, 2)] += 200.0
        return res

    result = least_squares(
        residual,
        x0,
        loss="soft_l1",
        f_scale=3.0,
        max_nfev=80,
    )
    final_residual = residual(result.x)
    error = float(np.sqrt(np.sum(final_residual * final_residual) / max(len(image_points), 1)))
    rotation, _ = cv2.Rodrigues(result.x[:3].reshape(3, 1))
    return rotation, result.x[3:].reshape(3), error


def limit_calibration_views(object_points, image_points, images, max_images):
    if max_images <= 0 or len(images) <= max_images:
        return object_points, image_points, images, []
    indices = np.linspace(0, len(images) - 1, int(max_images), dtype=np.int64)
    indices = sorted(set(int(x) for x in indices))
    kept = set(indices)
    skipped = [
        {"image": str(images[idx]), "reason": f"skipped by --max-images-per-lens={max_images}"}
        for idx in range(len(images)) if idx not in kept
    ]
    return subset(object_points, indices), subset(image_points, indices), subset(images, indices), skipped


def calibrate_lens_sdk(name, image_dir, board, dictionary, min_corners, min_coverage, max_reprojection_error, args):
    object_points, image_points, images, image_size, detections, quality, rejected = collect_detections(
        image_dir, board, dictionary, min_corners, min_coverage, float(args.max_homography_error))
    if len(object_points) < 10:
        raise RuntimeError(f"{name}: need at least 10 valid images, got {len(object_points)}")
    all_object_points = list(object_points)
    all_image_points = list(image_points)
    all_images = list(images)
    object_points, image_points, images, skipped_by_limit = limit_calibration_views(
        object_points, image_points, images, int(args.max_images_per_lens))

    first_result, first_errors, first_rms = optimize_sdk_lens(name, object_points, image_points, image_size, args)
    inlier_indices = reprojection_inlier_indices(first_errors, max_reprojection_error)
    outlier_images = []
    result = first_result
    errors = first_errors
    rms = first_rms

    if len(inlier_indices) >= 10 and len(inlier_indices) < len(object_points):
        outlier_set = set(range(len(object_points))) - set(inlier_indices)
        outlier_images = [
            {
                "image": str(images[idx]),
                "reason": "high sdk-polynomial reprojection error",
                "reprojection_error": first_errors[idx],
            }
            for idx in sorted(outlier_set)
        ]
        object_points = subset(object_points, inlier_indices)
        image_points = subset(image_points, inlier_indices)
        images = subset(images, inlier_indices)
        result, errors, rms = optimize_sdk_lens(name, object_points, image_points, image_size, args)

    lens = sdk_lens_from_vector(name, image_size, result.x[:3])
    source_center = split_center_to_raw_center(name, lens["center"], image_size)
    source_radius = lens["initial"]["source_radius"] * lens["radius_scale"]
    poses_by_stem = {}
    pose_errors_by_stem = {}
    pose_error_limit = max(float(args.max_reprojection_error) * 2.0, 6.0)
    for image_path, obj, img in zip(all_images, all_object_points, all_image_points):
        rotation, tvec, pose_error = optimize_sdk_pose_for_view(name, obj, img, lens)
        pose_errors_by_stem[image_path.stem] = pose_error
        if pose_error <= pose_error_limit:
            poses_by_stem[image_path.stem] = (rotation, tvec)

    pose_values = result.x[3:]
    rvecs = [pose_values[idx * 6:idx * 6 + 3].copy() for idx in range(len(images))]
    tvecs = [pose_values[idx * 6 + 3:idx * 6 + 6].copy() for idx in range(len(images))]

    coverage_values = [quality[path.stem]["coverage"] for path in images]
    edge_values = [quality[path.stem]["edge_coverage"] for path in images]
    return {
        "name": name,
        "calibration_model": "sdk_polynomial_offset_v2",
        "success": bool(result.success),
        "status": int(result.status),
        "message": str(result.message),
        "nfev": int(result.nfev),
        "rms": rms,
        "first_pass_rms": first_rms,
        "first_pass_valid_images": len(first_errors),
        "per_view_errors": errors,
        "image_size": image_size,
        "lens": {
            "center": [float(x) for x in lens["center"]],
            "initial_center": [float(x) for x in lens["initial"]["center"]],
            "center_delta_px": [float(x) for x in result.x[:2]],
            "radius": float(lens["radius"]),
            "initial_radius": float(lens["initial"]["radius"]),
            "radius_scale": float(lens["radius_scale"]),
            "source_center": [float(x) for x in source_center],
            "source_initial_center": [float(x) for x in lens["initial"]["source_center"]],
            "source_radius": float(source_radius),
            "source_initial_radius": float(lens["initial"]["source_radius"]),
            "coeff4": [float(x) for x in lens["coeff4"]],
        },
        "rvecs": rvecs,
        "tvecs": tvecs,
        "poses_by_stem": poses_by_stem,
        "pose_errors_by_stem": pose_errors_by_stem,
        "all_valid_pose_count": len(poses_by_stem),
        "object_points": object_points,
        "image_points": image_points,
        "images": images,
        "detections": detections,
        "quality": quality,
        "rejected": rejected,
        "skipped_by_limit": skipped_by_limit,
        "outlier_images": outlier_images,
        "mean_coverage": float(np.mean(coverage_values)) if coverage_values else 0.0,
        "mean_edge_coverage": float(np.mean(edge_values)) if edge_values else 0.0,
    }


def calibrate_lens(name, image_dir, board, dictionary, min_corners, min_coverage, max_reprojection_error, max_homography_error=0.0):
    object_points, image_points, images, image_size, detections, quality, rejected = collect_detections(
        image_dir, board, dictionary, min_corners, min_coverage, max_homography_error)
    if len(object_points) < 10:
        raise RuntimeError(f"{name}: need at least 10 valid images, got {len(object_points)}")

    first_pass = calibrate_lens_once(object_points, image_points, image_size)
    inlier_indices = reprojection_inlier_indices(first_pass["per_view_errors"], max_reprojection_error)
    outlier_images = []
    result = first_pass

    if len(inlier_indices) >= 10 and len(inlier_indices) < len(object_points):
        outlier_set = set(range(len(object_points))) - set(inlier_indices)
        outlier_images = [
            {
                "image": str(images[idx]),
                "reason": "high reprojection error",
                "reprojection_error": first_pass["per_view_errors"][idx],
            }
            for idx in sorted(outlier_set)
        ]
        object_points = subset(object_points, inlier_indices)
        image_points = subset(image_points, inlier_indices)
        images = subset(images, inlier_indices)
        result = calibrate_lens_once(object_points, image_points, image_size)

    coverage_values = [quality[path.stem]["coverage"] for path in images]
    edge_values = [quality[path.stem]["edge_coverage"] for path in images]
    return {
        "name": name,
        **result,
        "object_points": object_points,
        "image_points": image_points,
        "images": images,
        "image_size": image_size,
        "detections": detections,
        "quality": quality,
        "rejected": rejected,
        "outlier_images": outlier_images,
        "first_pass_rms": first_pass["rms"],
        "first_pass_valid_images": len(first_pass["per_view_errors"]),
        "mean_coverage": float(np.mean(coverage_values)) if coverage_values else 0.0,
        "mean_edge_coverage": float(np.mean(edge_values)) if edge_values else 0.0,
    }


def solve_board_pose_fisheye(object_points, image_points, camera_matrix, dist_coeffs):
    undistorted = cv2.fisheye.undistortPoints(image_points, camera_matrix, dist_coeffs, P=camera_matrix)
    ok, rvec, tvec = cv2.solvePnP(
        object_points.reshape(-1, 3),
        undistorted.reshape(-1, 2),
        camera_matrix,
        None,
        flags=cv2.SOLVEPNP_ITERATIVE,
    )
    if not ok:
        return None
    rotation, _ = cv2.Rodrigues(rvec)
    return rotation, tvec.reshape(3)


def estimate_board_poses(lens_result):
    if "poses_by_stem" in lens_result:
        return lens_result["poses_by_stem"]

    poses = {}
    for image_path, obj, img in zip(lens_result["images"], lens_result["object_points"], lens_result["image_points"]):
        pose = solve_board_pose_fisheye(
            obj,
            img,
            lens_result["camera_matrix"],
            lens_result["dist_coeffs"],
        )
        if pose is not None:
            poses[image_path.stem] = pose
    return poses


def robust_average_pose_transforms(transforms):
    if not transforms:
        return None, None, [], []

    rotvecs = []
    translations = []
    stems = []
    for stem, rotation, translation in transforms:
        rotvec, _ = cv2.Rodrigues(rotation)
        stems.append(stem)
        rotvecs.append(rotvec.reshape(3))
        translations.append(translation.reshape(3))

    rotvecs = np.asarray(rotvecs, dtype=np.float64)
    translations = np.asarray(translations, dtype=np.float64)
    rot_median = np.median(rotvecs, axis=0)
    trans_median = np.median(translations, axis=0)
    rot_errors = np.linalg.norm(rotvecs - rot_median, axis=1)
    trans_errors = np.linalg.norm(translations - trans_median, axis=1)

    def robust_limit(values):
        median = float(np.median(values))
        mad = float(np.median(np.abs(values - median)))
        return median + 3.5 * max(1.4826 * mad, 1e-9)

    rot_limit = robust_limit(rot_errors)
    trans_limit = robust_limit(trans_errors)
    inlier_mask = np.logical_and(rot_errors <= rot_limit, trans_errors <= trans_limit)
    if int(np.sum(inlier_mask)) < 3:
        inlier_mask = np.ones(len(transforms), dtype=bool)

    inlier_transforms = [(cv2.Rodrigues(rotvecs[idx])[0], translations[idx]) for idx in range(len(transforms)) if inlier_mask[idx]]
    rotation, translation = average_transforms(inlier_transforms)
    rejected = [
        {
            "frame": stems[idx],
            "rotation_error_deg": float(np.degrees(rot_errors[idx])),
            "translation_error": float(trans_errors[idx]),
        }
        for idx in range(len(transforms)) if not inlier_mask[idx]
    ]
    used = [stems[idx] for idx in range(len(transforms)) if inlier_mask[idx]]
    return rotation, translation, used, rejected


def estimate_back_to_front(front_result, back_result):
    front_poses = estimate_board_poses(front_result)
    back_poses = estimate_board_poses(back_result)
    common = sorted(set(front_poses.keys()) & set(back_poses.keys()))
    transforms = []
    for stem in common:
        r_front_board, t_front_board = front_poses[stem]
        r_back_board, t_back_board = back_poses[stem]

        t_front_board_4 = np.eye(4, dtype=np.float64)
        t_front_board_4[:3, :3] = r_front_board
        t_front_board_4[:3, 3] = t_front_board

        t_back_board_4 = np.eye(4, dtype=np.float64)
        t_back_board_4[:3, :3] = r_back_board
        t_back_board_4[:3, 3] = t_back_board

        t_front_back = t_front_board_4 @ np.linalg.inv(t_back_board_4)
        transforms.append((stem, t_front_back[:3, :3], t_front_back[:3, 3]))

    rotation, translation, used, rejected = robust_average_pose_transforms(transforms)
    return rotation, translation, len(transforms), used, rejected


def matrix_to_list(matrix):
    return np.asarray(matrix).reshape(-1).astype(float).tolist()


def auto_fisheye_radius_scale(front_result, back_result):
    scales = []
    for result in [front_result, back_result]:
        width, height = result["image_size"]
        focal = (float(result["camera_matrix"][0, 0]) + float(result["camera_matrix"][1, 1])) * 0.5
        scales.append(focal * np.pi / min(width, height))
    return float(np.clip(np.mean(scales), 0.50, 1.0))


def build_virtual_camera_yaml(front_result, back_result, rotation, translation, args):
    if front_result.get("calibration_model") == "sdk_polynomial_offset_v2":
        rotation_deg = SDK_REFERENCE_EXTRINSICS["rotation_deg_back_to_front"]
        translation_list = SDK_REFERENCE_EXTRINSICS["translation"]
        if rotation is not None and translation is not None:
            rotation_deg = physical_to_virtual_node_rotation_degrees(rotation)
            translation_list = [float(x) for x in translation]

        return {
            "virtual_cameras": {
                "ros__parameters": {
                    "input_projection": "dual_fisheye",
                    "input_topic": "/dual_fisheye/image",
                    "output_namespace": "/virtual_camera",
                    "frame_id_prefix": "virtual_camera",
                    "output_width": args.output_width,
                    "output_height": args.output_height,
                    "fov_deg": args.fov_deg,
                    "interpolation": "linear",
                    "projection_model": "sdk_polynomial",
                    "crop_size": args.crop_size,
                    "fisheye_radius_scale": 1.0,
                    "seam_blend_deg": 0.0,
                    "seam_z_offset": 0.0,
                    "cx_offset": 0.0,
                    "cy_offset": 0.0,
                    "front_cx_offset": 0.0,
                    "front_cy_offset": 0.0,
                    "back_cx_offset": 0.0,
                    "back_cy_offset": 0.0,
                    "translation": [round(x, 6) for x in translation_list],
                    "back_translation_z_offset": 0.0,
                    "rotation_deg_back_to_front": [round(x, 6) for x in rotation_deg],
                    "exposure_balance": True,
                    "exposure_balance_alpha": 0.05,
                    "exposure_balance_max_gain": 1.35,
                    "exposure_balance_radius_scale": 0.70,
                    "sdk_source_width": SDK_SOURCE_WIDTH,
                    "sdk_source_height": SDK_SOURCE_HEIGHT,
                    "front_lens_center": [round(x, 6) for x in (front_result["lens"]["source_center"] if args.export_optimized_lens else SDK_LENS_PROFILES["front"]["center"])],
                    "front_lens_radius": round(front_result["lens"]["source_radius"] if args.export_optimized_lens else SDK_LENS_PROFILES["front"]["radius"], 6),
                    "front_lens_coeff4": [round(x, 10) for x in front_result["lens"]["coeff4"]],
                    "back_lens_center": [round(x, 6) for x in (back_result["lens"]["source_center"] if args.export_optimized_lens else SDK_LENS_PROFILES["back"]["center"])],
                    "back_lens_radius": round(back_result["lens"]["source_radius"] if args.export_optimized_lens else SDK_LENS_PROFILES["back"]["radius"], 6),
                    "back_lens_coeff4": [round(x, 10) for x in back_result["lens"]["coeff4"]],
                    "camera_names": ["front", "right", "back", "left"],
                    "yaw_deg": [0.0, 90.0, 180.0, -90.0],
                    "pitch_deg": [0.0, 0.0, 0.0, 0.0],
                    "roll_deg": [0.0, 0.0, 0.0, 0.0],
                    "fov_deg_per_camera": [args.fov_deg, args.fov_deg, args.fov_deg, args.fov_deg],
                }
            }
        }

    front_offset = camera_matrix_to_offsets(front_result["camera_matrix"], front_result["image_size"])
    back_offset = camera_matrix_to_offsets(back_result["camera_matrix"], back_result["image_size"])
    cx_offset = float((front_offset[0] + back_offset[0]) * 0.5)
    cy_offset = float((front_offset[1] + back_offset[1]) * 0.5)
    radius_scale = auto_fisheye_radius_scale(front_result, back_result) if args.fisheye_radius_scale < 0 else args.fisheye_radius_scale

    rotation_deg = [-0.5, 0.0, 1.1]
    translation_list = [0.0, 0.0, -0.105]
    if rotation is not None and translation is not None:
        rotation_deg = rotation_matrix_to_euler_zyx_degrees(rotation)
        translation_list = [float(x) for x in translation]

    return {
        "virtual_cameras": {
            "ros__parameters": {
                "input_projection": "dual_fisheye",
                "input_topic": "/dual_fisheye/image",
                "output_namespace": "/virtual_camera",
                "frame_id_prefix": "virtual_camera",
                "output_width": args.output_width,
                "output_height": args.output_height,
                "fov_deg": args.fov_deg,
                "interpolation": "linear",
                "crop_size": args.crop_size,
                "fisheye_radius_scale": round(radius_scale, 6),
                "seam_blend_deg": 0.0,
                "seam_z_offset": 0.0,
                "cx_offset": round(cx_offset, 4),
                "cy_offset": round(cy_offset, 4),
                "translation": [round(x, 6) for x in translation_list],
                "back_translation_z_offset": 0.0,
                "rotation_deg_back_to_front": [round(x, 6) for x in rotation_deg],
                "exposure_balance": True,
                "exposure_balance_alpha": 0.05,
                "exposure_balance_max_gain": 1.35,
                "exposure_balance_radius_scale": 0.70,
                "camera_names": ["front", "right", "back", "left"],
                "yaw_deg": [0.0, 90.0, 180.0, -90.0],
                "pitch_deg": [0.0, 0.0, 0.0, 0.0],
                "roll_deg": [0.0, 0.0, 0.0, 0.0],
                "fov_deg_per_camera": [args.fov_deg, args.fov_deg, args.fov_deg, args.fov_deg],
            }
        }
    }


def lens_report(result):
    if result.get("calibration_model") == "sdk_polynomial_offset_v2":
        return {
            "valid_images": len(result["images"]),
            "rejected_images": len(result["rejected"]),
            "outlier_images": len(result["outlier_images"]),
            "calibration_model": result["calibration_model"],
            "success": result["success"],
            "status": result["status"],
            "message": result["message"],
            "nfev": result["nfev"],
            "rms": result["rms"],
            "first_pass_rms": result["first_pass_rms"],
            "first_pass_valid_images": result["first_pass_valid_images"],
            "image_size": result["image_size"],
            "lens": result["lens"],
            "all_valid_pose_count": result.get("all_valid_pose_count", 0),
            "mean_per_view_error": float(np.mean(result["per_view_errors"])) if result["per_view_errors"] else None,
            "max_per_view_error": float(np.max(result["per_view_errors"])) if result["per_view_errors"] else None,
            "mean_coverage": result["mean_coverage"],
            "mean_edge_coverage": result["mean_edge_coverage"],
            "rejected_sample": result["rejected"][:20],
            "skipped_by_limit_count": len(result.get("skipped_by_limit", [])),
            "skipped_by_limit_sample": result.get("skipped_by_limit", [])[:20],
            "outlier_sample": result["outlier_images"][:20],
        }

    return {
        "valid_images": len(result["images"]),
        "rejected_images": len(result["rejected"]),
        "outlier_images": len(result["outlier_images"]),
        "calibration_model": "opencv_fisheye_equidistant",
        "best_flag_set": result["label"],
        "rms": result["rms"],
        "first_pass_rms": result["first_pass_rms"],
        "first_pass_valid_images": result["first_pass_valid_images"],
        "image_size": result["image_size"],
        "camera_matrix": matrix_to_list(result["camera_matrix"]),
        "dist_coeffs": matrix_to_list(result["dist_coeffs"]),
        "mean_per_view_error": float(np.mean(result["per_view_errors"])) if result["per_view_errors"] else None,
        "max_per_view_error": float(np.max(result["per_view_errors"])) if result["per_view_errors"] else None,
        "mean_coverage": result["mean_coverage"],
        "mean_edge_coverage": result["mean_edge_coverage"],
        "attempt_errors": result["attempt_errors"],
        "rejected_sample": result["rejected"][:20],
        "outlier_sample": result["outlier_images"][:20],
    }


def extrinsics_difference_report(rotation, translation):
    if rotation is None or translation is None:
        return None
    rotation_deg = rotation_matrix_to_euler_zyx_degrees(rotation)
    translation_list = [float(x) for x in translation]
    ref_rotation = SDK_REFERENCE_EXTRINSICS["rotation_deg_back_to_front"]
    ref_translation = SDK_REFERENCE_EXTRINSICS["translation"]
    baseline = float(np.linalg.norm(np.asarray(translation_list, dtype=np.float64)))
    ref_baseline = float(np.linalg.norm(np.asarray(ref_translation, dtype=np.float64)))
    return {
        "sdk_reference_rotation_deg_back_to_front": ref_rotation,
        "sdk_reference_translation": ref_translation,
        "rotation_deg_difference_vs_sdk": [float(a - b) for a, b in zip(rotation_deg, ref_rotation)],
        "translation_difference_vs_sdk": [float(a - b) for a, b in zip(translation_list, ref_translation)],
        "baseline": baseline,
        "sdk_reference_baseline": ref_baseline,
        "baseline_ratio_vs_sdk": None if ref_baseline <= 0.0 else float(baseline / ref_baseline),
    }


def main():
    parser = argparse.ArgumentParser(description="Calibrate split front/back Charuco images with CameraSDK polynomial fisheye model and export virtual camera yaml.")
    parser.add_argument("--data-dir", required=True, help="Directory produced by capture_charuco_frames.")
    parser.add_argument("--output-dir", default=None)
    parser.add_argument("--squares-x", type=int, default=7)
    parser.add_argument("--squares-y", type=int, default=10)
    parser.add_argument("--square-length", type=float, required=True)
    parser.add_argument("--marker-length", type=float, required=True)
    parser.add_argument("--dictionary", default="DICT_5X5_100")
    parser.add_argument("--no-auto-board-orientation", action="store_true",
                        help="Disable automatic squares-x/squares-y swap detection.")
    parser.add_argument("--min-corners", type=int, default=12)
    parser.add_argument("--min-coverage", type=float, default=0.025)
    parser.add_argument("--max-homography-error", type=float, default=20.0,
                        help="Reject a frame before calibration if Charuco IDs do not fit a rough 2D board homography. Use <=0 to disable.")
    parser.add_argument("--max-reprojection-error", type=float, default=3.0,
                        help="Per-view RMS pixel threshold for automatic second-pass outlier rejection. Use <=0 for robust MAD only.")
    parser.add_argument("--crop-size", type=int, default=0)
    parser.add_argument("--fisheye-radius-scale", type=float, default=-1.0, help="Negative means derive from calibrated focal length.")
    parser.add_argument("--output-width", type=int, default=960)
    parser.add_argument("--output-height", type=int, default=960)
    parser.add_argument("--fov-deg", type=float, default=90.0)
    parser.add_argument("--model", choices=["sdk_polynomial", "opencv_fisheye"], default="sdk_polynomial",
                        help="Calibration model. sdk_polynomial matches the realtime virtual camera remap path.")
    parser.add_argument("--sdk-max-nfev", type=int, default=80, help="Maximum scipy least_squares evaluations per optimization pass.")
    parser.add_argument("--sdk-loss-f-scale", type=float, default=3.0, help="Robust soft_l1 loss scale in pixels.")
    parser.add_argument("--sdk-center-bound-px", type=float, default=30.0, help="Allowed per-lens center correction in split-image pixels.")
    parser.add_argument("--sdk-radius-bound", type=float, default=1.08, help="Allowed radius scale multiplier bound; 1.08 means [1/1.08, 1.08].")
    parser.add_argument("--max-images-per-lens", type=int, default=80,
                        help="Use at most this many valid images per lens for optimization. Use 0 for all images.")
    parser.add_argument("--export-optimized-lens", action="store_true",
                        help="Export optimized lens center/radius instead of the official CameraSDK offset[1] lens profile. Use only for high-coverage calibration data.")
    args = parser.parse_args()

    data_dir = Path(args.data_dir)
    output_dir = Path(args.output_dir) if args.output_dir else data_dir / "calibration_result"
    output_dir.mkdir(parents=True, exist_ok=True)

    board, selected_board_score, board_candidates = choose_charuco_board(data_dir, args)
    dictionary = board.dictionary

    if args.model == "sdk_polynomial":
        front = calibrate_lens_sdk("front", data_dir / "front", board, dictionary, args.min_corners,
                                   args.min_coverage, args.max_reprojection_error, args)
        back = calibrate_lens_sdk("back", data_dir / "back", board, dictionary, args.min_corners,
                                  args.min_coverage, args.max_reprojection_error, args)
    else:
        front = calibrate_lens("front", data_dir / "front", board, dictionary, args.min_corners,
                               args.min_coverage, args.max_reprojection_error, args.max_homography_error)
        back = calibrate_lens("back", data_dir / "back", board, dictionary, args.min_corners,
                              args.min_coverage, args.max_reprojection_error, args.max_homography_error)
    rotation, translation, common_pose_count, stereo_used, stereo_rejected = estimate_back_to_front(front, back)

    virtual_yaml = build_virtual_camera_yaml(front, back, rotation, translation, args)
    report = {
        "front": lens_report(front),
        "back": lens_report(back),
        "board": {
            "requested_squares_x": args.squares_x,
            "requested_squares_y": args.squares_y,
            "used_squares_x": selected_board_score["squares_x"],
            "used_squares_y": selected_board_score["squares_y"],
            "square_length": args.square_length,
            "marker_length": args.marker_length,
            "dictionary": args.dictionary,
            "auto_orientation_enabled": not args.no_auto_board_orientation,
            "orientation_candidates": board_candidates,
        },
        "stereo": {
            "pose_method": "fisheye_undistort_points_plus_solvePnP",
            "common_pose_count": common_pose_count,
            "used_pose_count": len(stereo_used),
            "rejected_pose_count": len(stereo_rejected),
            "used_frames_sample": stereo_used[:30],
            "rejected_frames_sample": stereo_rejected[:30],
            "rotation_deg_back_to_front": None if rotation is None else rotation_matrix_to_euler_zyx_degrees(rotation),
            "translation": None if translation is None else [float(x) for x in translation],
            "difference_vs_sdk_reference": extrinsics_difference_report(rotation, translation),
        },
        "virtual_camera_export": virtual_yaml["virtual_cameras"]["ros__parameters"],
        "quality_guidance": {
            "good_rms_px": "< 1.0 is good, < 0.5 is excellent if board measurements and detection are accurate",
            "good_common_pose_count": ">= 10 front/back common poses is recommended for useful extrinsic initialization",
            "coverage": "Capture board positions across center, edges, corners and especially the physical seam.",
            "sdk_polynomial_note": "This report uses the same polynomial fisheye projection family as the realtime virtual camera node. Coeff4 stays fixed by default; center/radius and board poses are optimized.",
            "export_policy": "virtual_cameras.yaml keeps the official CameraSDK lens center/radius by default and exports calibrated residual extrinsics. Use --export-optimized-lens only when lens coverage is strong enough.",
        },
    }
    with open(output_dir / "calibration_report.json", "w", encoding="utf-8") as f:
        json.dump(report, f, ensure_ascii=False, indent=2)

    with open(output_dir / "virtual_cameras.yaml", "w", encoding="utf-8") as f:
        yaml.safe_dump(virtual_yaml, f, sort_keys=False, allow_unicode=True)

    print(f"Wrote {output_dir / 'calibration_report.json'}")
    print(f"Wrote {output_dir / 'virtual_cameras.yaml'}")
    print(f"front {front['calibration_model']} rms={front['rms']:.4f} images={len(front['images'])} coverage={front['mean_coverage']:.3f}")
    print(f"back  {back['calibration_model']} rms={back['rms']:.4f} images={len(back['images'])} coverage={back['mean_coverage']:.3f}")
    print(f"common front/back board poses={common_pose_count}")
    if rotation is not None and translation is not None:
        print(f"rotation_deg_back_to_front={rotation_matrix_to_euler_zyx_degrees(rotation)}")
        print(f"translation={[float(x) for x in translation]}")
    print(f"exported model={virtual_yaml['virtual_cameras']['ros__parameters'].get('projection_model', 'opencv_fisheye')}")


if __name__ == "__main__":
    main()
