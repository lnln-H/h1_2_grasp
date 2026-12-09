"""Geometry-only initial SAM2 prompt from aligned RGB-D and camera up.

The returned rectangle is an object candidate, not a 3-D pose or proof of
object identity. No ROS, controller, or robot side effects live in this module.
"""
import cv2
import numpy as np


def paperbox_prompt_box(depth, intrinsics, camera_up, object_size):
    depth = np.asarray(depth, dtype=np.float32)
    intrinsics = np.asarray(intrinsics, dtype=float).reshape(3, 3)
    up = np.asarray(camera_up, dtype=float)
    size = np.asarray(object_size, dtype=float)
    if depth.ndim != 2 or up.shape != (3,) or size.shape != (3,):
        raise ValueError('Expected depth image, camera-up vector and three object dimensions')
    if not np.isfinite(intrinsics).all() or min(intrinsics[0, 0], intrinsics[1, 1]) <= 0:
        raise ValueError('Invalid camera intrinsics')
    if not np.isfinite(up).all() or np.linalg.norm(up) < 1e-8 or not np.isfinite(size).all() or np.any(size <= 0):
        raise ValueError('Invalid camera-up vector or object dimensions')
    up = up / np.linalg.norm(up)
    h, w = depth.shape
    yy, xx = np.indices((h, w), dtype=np.float32)
    valid = np.isfinite(depth) & (depth >= 0.15) & (depth <= 1.5)
    # Signed height along gravity-aligned up; the constant offset is unknown.
    height = depth * (up[0] * (xx-intrinsics[0, 2])/intrinsics[0, 0]
                      + up[1] * (yy-intrinsics[1, 2])/intrinsics[1, 1] + up[2])
    sample = height[::4, ::4][valid[::4, ::4]]
    if sample.size < 200:
        return None, 'not enough valid depth to locate the support plane'
    low, high = np.percentile(sample, [0.5, 99.5])
    if high - low < 0.005:
        return None, 'no elevated object found'
    bins = max(2, int(np.ceil((high-low)/0.008)))
    counts, edges = np.histogram(sample, bins=bins, range=(low, high))
    index = int(np.argmax(counts))
    if counts[index] < max(80, int(sample.size * 0.04)):
        return None, 'no dominant support plane found'
    plane = 0.5 * (edges[index]+edges[index+1])
    # The expected box sits on the support, with its largest dimension 0.14 m.
    above = height-plane
    mask = (valid & (above > 0.012) & (above < max(size)*1.35)).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
    candidates = []
    for index in range(1, count):
        x, y, bw, bh, area = (int(v) for v in stats[index])
        if area < max(120, int(h*w*0.001)) or bw < 12 or bh < 12 or bw*bh > h*w*0.65:
            continue
        z = depth[(labels == index) & valid]
        if z.size < 100:
            continue
        median_z = float(np.median(z))
        width_m = bw*median_z/intrinsics[0, 0]
        height_m = bh*median_z/intrinsics[1, 1]
        # Loose projection envelope: partial/oblique box views are allowed.
        if not (0.035 <= max(width_m, height_m) <= max(size)*2.3):
            continue
        candidates.append((area, x, y, bw, bh))
    candidates.sort(reverse=True)
    if not candidates:
        return None, 'no box-sized object above the support plane'
    if len(candidates) > 1 and candidates[1][0] >= candidates[0][0]*0.65:
        return None, 'multiple similarly sized candidates; clear the scene'
    _, x, y, bw, bh = candidates[0]
    pad = max(3, round(0.04*max(bw, bh)))
    return [max(0, x-pad), max(0, y-pad), min(w-1, x+bw+pad), min(h-1, y+bh+pad)], 'ok'
