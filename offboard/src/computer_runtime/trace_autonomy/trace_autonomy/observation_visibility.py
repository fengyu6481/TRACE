"""Assess a calibrated fixed view for a specific colored target."""
import math

import cv2
import numpy as np


COLOR_RANGES = {
    "red": ((0, 100, 35), (12, 255, 255), (168, 100, 35), (179, 255, 255)),
    "green": ((35, 35, 25), (88, 255, 255)),
    "blue": ((90, 80, 30), (125, 255, 255)),
}


def target_color_mask(hsv, target):
    ranges = COLOR_RANGES[target]
    mask = cv2.inRange(hsv, ranges[0], ranges[1])
    if target == "red":
        mask |= cv2.inRange(hsv, ranges[2], ranges[3])
    return mask


def assess_visibility(
    bgr,
    depth,
    detections,
    reference_rgb,
    reference_depth,
    stable_mask,
    config,
    *,
    map_id,
    pose,
    image_age,
    rgb_depth_skew,
    target="red",
):
    def unknown(reason, metrics=None):
        return {"state": "UNOBSERVABLE", "reason": reason, "metrics": metrics or {}}

    if target not in COLOR_RANGES:
        return unknown("unsupported_target_color")
    if map_id != config["map_id"]:
        return unknown("map_mismatch")

    expected = tuple(config["image_size"][::-1])
    if (bgr is None or bgr.shape != expected + (3,) or depth.shape != expected
            or reference_rgb.shape != bgr.shape or reference_depth.shape != expected
            or stable_mask.shape != expected):
        return unknown("geometry_mismatch")
    if (not math.isfinite(image_age) or not 0 <= image_age <= config["maximum_image_age_s"]
            or not math.isfinite(rgb_depth_skew)
            or abs(rgb_depth_skew) > config["maximum_rgb_depth_skew_s"]):
        return unknown("stale_or_unsynchronized_image")

    pose = np.asarray(pose, float)
    anchor = np.asarray(config["pose_map"], float)
    if pose.shape != (3,) or not np.isfinite(pose).all():
        return unknown("pose_invalid")
    yaw = math.atan2(math.sin(pose[2] - anchor[2]), math.cos(pose[2] - anchor[2]))
    if (np.linalg.norm(pose[:2] - anchor[:2]) > config["maximum_pose_translation_m"]
            or abs(yaw) > config["maximum_pose_yaw_rad"]):
        return unknown("view_pose_outside_calibration")

    x, y, width, height = config["roi"]
    cx, cy, core_width, core_height = config["target_neighborhood"]
    region = np.zeros(expected, bool)
    region[y:y + height, x:x + width] = True
    mask = stable_mask.astype(bool) & region
    if mask.sum() < config["minimum_reference_depth_pixels"]:
        return unknown("reference_depth_insufficient")

    valid = np.isfinite(depth) & (depth > 0.3) & (depth < 2.5)
    delta = np.mean(np.abs(bgr.astype(float) - reference_rgb.astype(float)), axis=2)
    rgb = float(np.mean(delta[mask] < config["rgb_pixel_difference"]))
    depth_agreement = float(np.count_nonzero(
        mask & valid & (np.abs(depth - reference_depth) < config["depth_agreement_m"])
    ) / mask.sum())
    core = depth[cy:cy + core_height, cx:cx + core_width]
    near = np.isfinite(core) & (core > 0.3) & (
        core < config["target_depth_m"] - config["foreground_margin_m"]
    )
    foreground = float(np.mean(near))
    metrics = {
        "reference_rgb_agreement": rgb,
        "reference_depth_agreement": depth_agreement,
        "foreground_fraction": foreground,
        "reference_depth_pixels": int(mask.sum()),
    }
    if foreground > config["maximum_foreground_fraction"]:
        return unknown("closer_surface_blocks_target_region", metrics)
    if rgb < config["minimum_rgb_agreement"] or depth_agreement < config["minimum_depth_agreement"]:
        return unknown("reference_view_not_confirmed", metrics)

    candidates = []
    for detection in detections:
        if detection.get("color") != target:
            continue
        bx, by, box_width, box_height = detection["bbox"]
        u, v = bx + box_width / 2, by + box_height / 2
        if cx <= u < cx + core_width and cy <= v < cy + core_height:
            candidates.append(detection)
    if len(candidates) == 1:
        return {
            "state": "VISIBLE_TARGET",
            "reason": f"new_{target}_detection_in_confirmed_reference_view",
            "metrics": metrics,
            "detection": candidates[0],
        }
    if len(candidates) > 1:
        return unknown(f"ambiguous_{target}_detections", metrics)

    hsv = cv2.cvtColor(bgr[cy:cy + core_height, cx:cx + core_width], cv2.COLOR_BGR2HSV)
    target_mask = target_color_mask(hsv, target)
    count, _, stats, _ = cv2.connectedComponentsWithStats(target_mask)
    unresolved_threshold = config.get(
        f"unresolved_{target}_component_pixels",
        config.get("unresolved_red_component_pixels"),
    )
    if unresolved_threshold is None:
        return unknown("target_color_threshold_missing", metrics)
    if any(stat[cv2.CC_STAT_AREA] >= unresolved_threshold for stat in stats[1:count]):
        return unknown(f"{target}_candidate_has_no_valid_target_measurement", metrics)
    return {
        "state": "CLEAR_NO_TARGET",
        "reason": f"reference_view_and_depth_confirmed_without_{target}_candidate",
        "metrics": metrics,
    }
