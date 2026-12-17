"""Coarse correlative search and separated hypothesis refinement on a saved grid."""
import math

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.optimize import minimize


def wrap(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


def transform(points, pose):
    c, s = np.cos(pose[2]), np.sin(pose[2])
    return points @ np.array([[c, s], [-s, c]]) + pose[:2]


def fixed_pose_support(tree, points, pose):
    distances = tree.query(transform(points, pose))[0]
    inliers = distances <= .10
    angles = np.arctan2(points[inliers, 1], points[inliers, 0])
    sectors = np.histogram(angles, bins=np.linspace(-np.pi, np.pi, 25))[0]
    return dict(inliers=int(inliers.sum()), agreement=float(inliers.mean()),
                sectors=sectors.tolist(), supported_sectors=int(np.sum(sectors >= 10)))


def qualify_cluttered_global(near, far):
    """Require repeatable support across directions and two global searches."""
    for fit in (near, far):
        if 'pose' not in fit or not fit['unique_hypothesis'] or fit['p50'] > .04:
            return False
        if max(fit['holdout_pose_pp']) > .05:
            return False
        support = fit['fixed_pose_support']
        good_scans = sum(row['inliers'] >= 135 and row['agreement'] >= .65
                         and row['supported_sectors'] >= 4 for row in support)
        if good_scans < .8 * len(support):
            return False
    return (math.dist(near['pose'][:2], far['pose'][:2]) <= .08
            and abs(wrap(near['pose'][2] - far['pose'][2])) <= .08)


def qualify_far_structure(near, far):
    """Long-range geometry resolves a locally repetitive near view."""
    if not far.get('unique_hypothesis'):
        return False
    for fit, inliers, agreement, sectors in ((near, 135, .65, 4), (far, 250, .80, 8)):
        if 'pose' not in fit or fit['p50'] > .04 or max(fit['holdout_pose_pp']) > .03:
            return False
        support = fit['fixed_pose_support']
        good = sum(row['inliers'] >= inliers and row['agreement'] >= agreement
                   and row['supported_sectors'] >= sectors for row in support)
        if not support or good < .8 * len(support):
            return False
    return (math.dist(near['pose'][:2], far['pose'][:2]) <= .05
            and abs(wrap(near['pose'][2] - far['pose'][2])) <= .04)


def qualify_local_global_far(local, global_fit):
    """Corroborate a cluttered parked view by independent local/global searches."""
    for fit in (local, global_fit):
        if (not fit.get('unique_hypothesis') or fit['p50'] > .04
                or max(fit['holdout_pose_pp']) > .035):
            return False
        support = fit['fixed_pose_support']
        good = sum(row['inliers'] >= 250 and row['agreement'] >= .65
                   and row['supported_sectors'] >= 8 for row in support)
        if not support or good < .8*len(support):
            return False
    return (math.dist(local['pose'][:2],global_fit['pose'][:2]) <= .04
            and abs(wrap(local['pose'][2]-global_fit['pose'][2])) <= .025)


def search(grid, points, tree):
    occupancy = np.asarray(grid['data']).reshape(grid['height'], grid['width'])
    resolution = grid['resolution']
    origin = np.asarray(grid['origin'])
    distance = distance_transform_edt(occupancy < 65) * resolution
    likelihood = np.exp(-0.5 * (distance / .13) ** 2).astype(np.float32)
    free_clearance = distance_transform_edt(occupancy == 0) * resolution
    yy, xx = np.where(free_clearance >= .15)
    if not len(xx):
        raise ValueError('no candidate chassis centers on map')
    cells = np.column_stack((xx, yy))
    centers = origin + (cells + .5) * resolution
    rays = points[np.linspace(0, len(points) - 1, min(144, len(points)), dtype=int)]
    peaks = []
    for yaw in np.arange(-np.pi, np.pi, np.pi / 36):
        offsets = np.rint(transform(rays, [0, 0, yaw]) / resolution).astype(int)
        x = cells[:, 0, None] + offsets[:, 0]
        y = cells[:, 1, None] + offsets[:, 1]
        inside = (x >= 0) & (x < occupancy.shape[1]) & (y >= 0) & (y < occupancy.shape[0])
        score = (likelihood[y.clip(0, occupancy.shape[0] - 1), x.clip(0, occupancy.shape[1] - 1)] * inside).mean(axis=1)
        for _ in range(6):
            index = int(score.argmax())
            if score[index] <= 0:
                break
            peaks.append((float(score[index]), np.r_[centers[index], yaw]))
            score[np.linalg.norm(centers - centers[index], axis=1) < .24] = -1

    def separated(a, b):
        return np.linalg.norm(a[:2] - b[:2]) > .18 or abs(wrap(a[2] - b[2])) > .18

    def cost(pose):
        residuals = tree.query(transform(points, pose))[0]
        return float(np.mean(1 - np.exp(-.5 * (residuals / .10) ** 2)))

    seeds = []
    for _, candidate in sorted(peaks, key=lambda row: -row[0]):
        if all(separated(candidate, previous) for previous in seeds):
            seeds.append(candidate)
            if len(seeds) == 35:
                break
    solutions = []
    for seed in seeds:
        radius = np.array([.15, .15, .13])
        fitted = minimize(cost, seed, method='Powell', bounds=list(zip(seed - radius, seed + radius)),
                          options={'maxiter': 22, 'xtol': .001, 'ftol': 1e-5})
        pose = fitted.x
        pose[2] = wrap(pose[2])
        x, y = np.floor((pose[:2] - origin) / resolution).astype(int)
        if 0 <= x < occupancy.shape[1] and 0 <= y < occupancy.shape[0] and free_clearance[y, x] >= .15:
            solutions.append((cost(pose), pose))
    distinct = []
    for score, pose in sorted(solutions, key=lambda row: row[0]):
        if all(separated(pose, previous) for _, previous in distinct):
            distinct.append((score, pose))
    return distinct
