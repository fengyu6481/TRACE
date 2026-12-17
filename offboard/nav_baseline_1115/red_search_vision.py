"""Classify the lab's white support and red block from parked RGB-D frames."""
from collections import Counter
import math
from types import SimpleNamespace

import cv2
import numpy as np

from trace_autonomy.perception import detect_blocks, rotation

VISIBLE_TARGET = 'VISIBLE_TARGET'
CLEAR_NO_TARGET = 'CLEAR_NO_TARGET'
UNOBSERVABLE = 'UNOBSERVABLE'

# Site-frame centres measured from the six observation views.
SUPPORTS = {'P1': (1.02, 3.10), 'P2': (2.57, 2.01), 'P3': (1.47, .06)}
TARGET_HEIGHT = .108


def align_parked_frame(row, scan_pose):
    """Express the parked camera in the arrival scan's measured map pose."""
    base_x, base_y, base_yaw = row['pose_map']
    x, y, yaw = scan_pose
    turn = yaw - base_yaw
    c, s = math.cos(turn), math.sin(turn)
    camera = row['camera_transform_map']
    tx, ty, tz = camera['translation']
    dx, dy = tx - base_x, ty - base_y
    a, b, d, w = camera['rotation_xyzw']
    cs, sn = math.cos(turn / 2), math.sin(turn / 2)
    return dict(row, camera_transform_map=dict(
        translation=[x + c * dx - s * dy, y + s * dx + c * dy, tz],
        rotation_xyzw=[cs * a - sn * b, sn * a + cs * b, cs * d + sn * w, cs * w - sn * d]))


def find_support(image, depths, cloud, target_xy, k):
    """Find the white stand by its RGB silhouette and the depth of its front face."""
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    white = (hsv[:, :, 1] < 65) & (hsv[:, :, 2] > 130)
    xy_error = np.linalg.norm(cloud[:, :2] - target_xy, axis=1)
    z = cloud[:, 2]
    face = (xy_error < .16) & (z > -.015) & (z < .115)
    # Segment only in-range white pixels, so white background furniture cannot
    # merge with the stand in the image and change the apparent dimensions.
    near_white = white & face.reshape(white.shape)
    silhouette = cv2.morphologyEx(near_white.astype(np.uint8), cv2.MORPH_CLOSE,
                                  np.ones((5, 3), np.uint8))
    _, mask, stats, _ = cv2.connectedComponentsWithStats(silhouette)
    matches = []
    for label, (x, y, width, height, _) in enumerate(stats[1:], 1):
        seen = (mask == label).ravel() & near_white.ravel()
        if np.count_nonzero(seen) < 60:
            continue
        distance = float(np.median(depths[seen]))
        width_m, height_m = np.array([width, height]) * distance / k[0, 0]
        low, high = np.quantile(z[seen], [.10, .90])
        if not (.035 <= width_m <= .135 and .055 <= height_m <= .19
                and high >= .045 and high - low >= .040):
            continue
        # Restore the top from contiguous white RGB before checking silhouette height.
        # The lower face must still have enough depth support at the expected location.
        top = int(y)
        middle = slice(x + width // 4, x + width - width // 4)
        search_top = max(0, top - round(k[1, 1] * .08 / distance))
        while top > search_top and np.mean(white[top - 1, middle]) >= .6:
            top -= 1
        visible_height = y + height - top
        if (.073 <= visible_height * distance / k[1, 1] <= .19
                and .25 <= width / visible_height <= 1.2):
            matches.append((np.count_nonzero(seen), (int(x), top, int(width)), distance))
    return max(matches, default=None)


def assess_frame(row, target_xy):
    image = cv2.imread(row['image'])
    depth = np.load(row['depth']).astype(np.float32)
    if (image is None or depth.ndim != 2 or image.shape[:2] != depth.shape
            or not np.any(np.isfinite(depth) & (depth > 0))):
        raise ValueError('invalid RGB-D image')
    if row['depth_encoding'] == '16UC1':
        depth *= .001
    camera = row['camera_transform_map']
    quaternion = SimpleNamespace(**dict(zip('xyzw', camera['rotation_xyzw'])))
    orientation = rotation(quaternion)
    translation = np.array(camera['translation'])
    target = np.array([*target_xy, TARGET_HEIGHT])
    camera_target = orientation.T @ (target - translation)
    distance = camera_target[2]
    if not .3 < distance < 2.5:
        return UNOBSERVABLE, 'target_region_out_of_view', None

    k = np.array(row['intrinsics']).reshape(3, 3)
    distortion = np.array(row['distortion'])
    pixel = cv2.projectPoints(camera_target.reshape(1, 3), np.zeros(3), np.zeros(3),
                              k, distortion)[0].reshape(2)
    u, v = pixel.round().astype(int)
    half_width = int(np.ceil(k[0, 0] * .14 / distance))
    half_height = int(np.ceil(k[1, 1] * .04 / distance))
    height, width = depth.shape
    if not (u - half_width >= 0 and u + half_width < width
            and v - half_height >= 0 and v + 4 * half_height < height):
        return UNOBSERVABLE, 'target_region_out_of_view', None

    ys = slice(v - half_height, v + 4 * half_height + 1)
    xs = slice(u - half_width, u + half_width + 1)
    yy, xx = np.mgrid[ys, xs]
    pixels = np.column_stack((xx.ravel(), yy.ravel())).astype(np.float32)
    rays = cv2.undistortPoints(pixels.reshape(-1, 1, 2), k, distortion).reshape(-1, 2)
    depths = depth[ys, xs].ravel()
    cloud = (np.column_stack((rays, np.ones(len(rays)))) * depths[:, None]) @ orientation.T
    cloud += translation
    if not np.any(np.isfinite(depths) & (depths > 0)):
        return UNOBSERVABLE, 'invalid_rgbd_frame', None
    support = find_support(image[ys, xs], depths, cloud, target_xy, k)
    if support is None:
        # A full cardboard occluder puts a nearer surface in front of the stand.
        core = depth[v-half_height:v+2*half_height+1, xs]
        if np.mean((core > .3) & (core < distance - .045)) >= .35:
            return UNOBSERVABLE, 'closer_surface_blocks_target_region', None
        return UNOBSERVABLE, 'white_support_not_visible', None

    _, (left, top, stand_width), stand_depth = support
    left += xs.start
    top += ys.start
    pad = round(k[0, 0] * .022 / stand_depth)
    above = round(k[1, 1] * .065 / stand_depth)
    cols = slice(max(0, left - pad), min(width, left + stand_width + pad))
    rows = slice(max(0, top - above), min(height, top + pad + 1))
    crop = image[rows, cols]
    hue, saturation, value = np.moveaxis(cv2.cvtColor(crop, cv2.COLOR_BGR2HSV), -1, 0)
    # Saturated red excludes the orange-brown cardboard seen in the lab.
    red = ((hue <= 9) | (hue >= 172)) & (saturation >= 125) & (value >= 35)
    _, labels, components, centers = cv2.connectedComponentsWithStats(red.astype(np.uint8))
    candidates = []
    unresolved = False
    for label, ((x, y, w, h, pixels), (cx, _)) in enumerate(zip(components[1:], centers[1:]), 1):
        # Use the overlap and vertical contact with the visible top of the stand.
        if not (left - 2 <= cx + cols.start <= left + stand_width + 2
                and abs(y + h + rows.start - top) <= max(4, pad // 2)):
            continue
        size = max(w, h) * stand_depth / k[0, 0]
        if (pixels >= 35 and min(w, h) >= 5 and pixels / (w * h) >= .55
                and .55 <= w / h <= 1.8 and .022 <= size <= .065):
            candidates.append((label, [int(x + cols.start), int(y + rows.start), int(w), int(h)]))
        elif pixels >= 8:
            unresolved = True
    if len(candidates) != 1:
        if candidates or unresolved:
            return UNOBSERVABLE, 'unresolved_red_candidate', None
        # A visible white stand and clean RGB above its top suffice for a negative.
        # The range to empty space or to the distant background is irrelevant.
        return CLEAR_NO_TARGET, 'white_support_visible_without_red_block', None

    label, bbox = candidates[0]
    detection = dict(color='red', bbox=bbox, measurement='rgb_with_support_depth', support_depth=stand_depth)
    # Depth on the block is optional evidence for a map position.
    area = np.zeros_like(image)
    selected = labels == label
    area[rows, cols][selected] = crop[selected]
    raised = translation - np.array([0., 0., TARGET_HEIGHT])
    transform = SimpleNamespace(transform=SimpleNamespace(
        rotation=quaternion, translation=SimpleNamespace(**dict(zip('xyz', raised)))))
    info = SimpleNamespace(k=row['intrinsics'], d=row['distortion'])
    for measured in detect_blocks(area, depth, info, transform):
        x, y, z = measured['position']
        if (measured['color'] == 'red' and np.hypot(x-target[0], y-target[1]) <= .16
                and -.035 <= z <= .07 and abs(measured['depth'] - stand_depth) < .08):
            measured['position'][2] += TARGET_HEIGHT
            detection.update(measured, measurement='block_depth')
    return VISIBLE_TARGET, 'red_block_on_visible_support', detection


def assess_station(rows, target_xy, scan_pose=None):
    """Confirm a consistent result within this visit's RGB-D batch."""
    if len(rows) != 3:
        return dict(state=UNOBSERVABLE, reason='insufficient_fresh_rgbd')
    outcomes = []
    for row in rows:
        try:
            aligned = align_parked_frame(row, scan_pose) if scan_pose is not None else row
            outcome = assess_frame(aligned, target_xy)
            if scan_pose is not None and outcome[1] == 'target_region_out_of_view':
                # A small scan correction can push the projected crop across the image edge.
                outcome = assess_frame(row, target_xy)
            outcomes.append(outcome)
        except (OSError, ValueError, cv2.error):
            outcomes.append((UNOBSERVABLE, 'invalid_rgbd_frame', None))
    counts = Counter(state for state, _, _ in outcomes)
    frame_reasons = [reason for _, reason, _ in outcomes]
    positives = [(row, detection) for row, (state, _, detection) in zip(rows, outcomes)
                 if state == VISIBLE_TARGET]
    if len(positives) >= 2:
        reference_box = np.median([d['bbox'] for _, d in positives], axis=0)
        consistent = [(row, d) for row, d in positives if np.max(np.abs(reference_box - d['bbox'])) <= 3]
        if len(consistent) >= 2:
            row, detection = next(((row, d) for row, d in consistent if d['measurement'] == 'block_depth'),
                                  consistent[len(consistent) // 2])
            return dict(state=VISIBLE_TARGET, reason='red_block_on_visible_support', frame_counts=dict(counts), frame_reasons=frame_reasons,
                        supporting_stamps=[frame['stamp'] for frame, _ in consistent],
                        stamp=row['stamp'], image=row['image'], detection=detection)

    hidden_reasons = {'white_support_not_visible', 'closer_surface_blocks_target_region'}
    visible_support = [row for row, (state, reason, _) in zip(rows, outcomes)
                       if state in (VISIBLE_TARGET, CLEAR_NO_TARGET)
                       or reason == 'unresolved_red_candidate']
    state, reason, row = UNOBSERVABLE, 'inconsistent_rgbd_observations', rows[1]
    if len(positives) < 2 and len(visible_support) >= 2:
        state, reason, row = CLEAR_NO_TARGET, 'no_confirmed_red_block_on_visible_support', visible_support[-1]
    elif all(why in hidden_reasons for _, why, _ in outcomes):
        reason = 'white_support_fully_hidden'
    return dict(state=state, reason=reason, frame_counts=dict(counts), frame_reasons=frame_reasons,
                stamp=row['stamp'], image=row['image'], detection=None)
