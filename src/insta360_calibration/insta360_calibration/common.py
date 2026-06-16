import json
from pathlib import Path

import cv2
import numpy as np


def aruco_dictionary(name):
    if not hasattr(cv2, "aruco"):
        raise RuntimeError("OpenCV was built without cv2.aruco")
    if not hasattr(cv2.aruco, name):
        raise ValueError(f"Unknown aruco dictionary: {name}")
    return cv2.aruco.Dictionary_get(getattr(cv2.aruco, name))


def create_charuco_board(squares_x, squares_y, square_length, marker_length, dictionary_name):
    dictionary = aruco_dictionary(dictionary_name)
    return cv2.aruco.CharucoBoard_create(
        int(squares_x),
        int(squares_y),
        float(square_length),
        float(marker_length),
        dictionary,
    )


def split_dual_fisheye(image, crop_size=0):
    if image is None or image.size == 0:
        raise ValueError("empty image")
    height, width = image.shape[:2]
    if width < 2 or height < 2:
        raise ValueError(f"image too small: {width}x{height}")

    midpoint = width // 2
    front_half = image[:, midpoint:width]
    back_half = image[:, :midpoint]
    front_full = cv2.rotate(front_half, cv2.ROTATE_90_COUNTERCLOCKWISE)
    back_full = cv2.rotate(back_half, cv2.ROTATE_90_CLOCKWISE)

    available = min(front_full.shape[0], front_full.shape[1], back_full.shape[0], back_full.shape[1])
    current_crop = min(int(crop_size), available) if int(crop_size) > 0 else available
    y0 = (front_full.shape[0] - current_crop) // 2
    x0 = (front_full.shape[1] - current_crop) // 2
    front = front_full[y0:y0 + current_crop, x0:x0 + current_crop].copy()
    back = back_full[y0:y0 + current_crop, x0:x0 + current_crop].copy()
    return front, back


def detect_charuco(image, board, dictionary):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
    parameters = cv2.aruco.DetectorParameters_create()
    marker_corners, marker_ids, _ = cv2.aruco.detectMarkers(gray, dictionary, parameters=parameters)
    if marker_ids is None or len(marker_ids) == 0:
        return None

    cv2.aruco.refineDetectedMarkers(gray, board, marker_corners, marker_ids, None, None)
    count, charuco_corners, charuco_ids = cv2.aruco.interpolateCornersCharuco(
        marker_corners,
        marker_ids,
        gray,
        board,
    )
    if charuco_ids is None or charuco_corners is None or int(count) < 4:
        return None
    return {
        "marker_corners": marker_corners,
        "marker_ids": marker_ids,
        "charuco_corners": charuco_corners,
        "charuco_ids": charuco_ids,
        "count": int(count),
    }


def draw_detection(image, detection):
    output = image.copy()
    if detection is None:
        return output
    cv2.aruco.drawDetectedMarkers(output, detection["marker_corners"], detection["marker_ids"])
    cv2.aruco.drawDetectedCornersCharuco(output, detection["charuco_corners"], detection["charuco_ids"])
    return output


def charuco_coverage(image_shape, detection):
    if detection is None:
        return {"count": 0, "coverage": 0.0, "edge_coverage": 0.0}
    height, width = image_shape[:2]
    pts = detection["charuco_corners"].reshape(-1, 2)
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
    return {"count": int(len(pts)), "coverage": coverage, "edge_coverage": edge_coverage}


def save_json(path, payload):
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(payload, f, ensure_ascii=False, indent=2)


def load_images(directory):
    directory = Path(directory)
    patterns = ["*.png", "*.jpg", "*.jpeg", "*.bmp"]
    files = []
    for pattern in patterns:
        files.extend(directory.glob(pattern))
    return sorted(files)


def camera_matrix_to_offsets(camera_matrix, image_size):
    width, height = image_size
    cx = float(camera_matrix[0, 2])
    cy = float(camera_matrix[1, 2])
    return cx - (width - 1) * 0.5, cy - (height - 1) * 0.5


def rotation_matrix_to_euler_zyx_degrees(rotation):
    sy = np.sqrt(rotation[0, 0] * rotation[0, 0] + rotation[1, 0] * rotation[1, 0])
    singular = sy < 1e-9
    if not singular:
        roll = np.arctan2(rotation[2, 1], rotation[2, 2])
        pitch = np.arctan2(-rotation[2, 0], sy)
        yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
    else:
        roll = np.arctan2(-rotation[1, 2], rotation[1, 1])
        pitch = np.arctan2(-rotation[2, 0], sy)
        yaw = 0.0
    return [float(np.degrees(roll)), float(np.degrees(pitch)), float(np.degrees(yaw))]


def average_transforms(transforms):
    if not transforms:
        return None, None
    translations = np.array([t for _, t in transforms], dtype=np.float64)
    rotvecs = []
    for rotation, _ in transforms:
        rotvec, _ = cv2.Rodrigues(rotation)
        rotvecs.append(rotvec.reshape(3))
    mean_rotvec = np.mean(np.array(rotvecs, dtype=np.float64), axis=0)
    mean_rotation, _ = cv2.Rodrigues(mean_rotvec)
    mean_translation = np.mean(translations, axis=0)
    return mean_rotation, mean_translation
