"""Align gravity-aligned LIO odometry to a saved LIO-SAM map (metres, radians)."""
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from realworld.visualization.h1_2_viewer.pointcloud import display_cloud


def read_xyz(path):
    """PCL savePCDFileBinary writes packed fields, without PointXYZ's padding."""
    header = {}
    with Path(path).open('rb') as f:
        for line in f:
            key, *values = line.decode('ascii').split()
            header[key] = values
            if key == 'DATA':
                break
        if header['DATA'] != ['binary']:
            raise ValueError('Expected binary PCD from lio_sam/save_map')
        kinds = {'F': 'f', 'I': 'i', 'U': 'u'}
        dtype = [(name, '<' + kinds[kind] + size, (int(count),))
                 for name, kind, size, count in zip(
                     header['FIELDS'], header['TYPE'], header['SIZE'], header['COUNT'])]
        points = np.fromfile(f, dtype=dtype, count=int(header['POINTS'][0]))
    return np.column_stack([points[k][:, 0] for k in 'xyz'])


def transform(points, pose):
    return points @ pose[:3, :3].T + pose[:3, 3]


def alignment(src, dst, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    pose = np.eye(4)
    pose[:2, :2] = [[c, -s], [s, c]]
    pose[:3, 3] = dst - pose[:3, :3] @ src
    return pose


SECTORS = 72
RADIUS = 12.


def context(points):
    """Scan Context variant: polar occupancy in height bands, yaw by circular shift."""
    x, y, z = points.T
    r = np.hypot(x, y)
    ring = np.floor(r / .5).astype(int)
    sector = np.floor(np.arctan2(y, x) * SECTORS / (2 * np.pi)).astype(int)
    band = np.digitize(z, [-.8, .4])
    use = (r >= 1) & (r < RADIUS)
    cells = np.zeros((3, int(RADIUS * 2), SECTORS))
    cells[band[use], ring[use], sector[use]] = 1
    return np.fft.rfft(cells.reshape(-1, SECTORS)) / max(1., np.sqrt(cells.sum()))


class MapMatcher:
    @classmethod
    def load(cls, directory):
        root = Path(directory).expanduser()
        return cls(read_xyz(root / 'GlobalMap.pcd'), read_xyz(root / 'trajectory.pcd'))

    def __init__(self, points, trajectory):
        # Reconstruct reference contexts at optimized keyframe locations.
        self.tree = cKDTree(display_cloud(points, len(points), .10))
        self.centers = display_cloud(trajectory, len(trajectory), .5)
        self.index = np.stack([
            context(self.tree.data[self.tree.query_ball_point(p, RADIUS + 1)] - p)
            for p in self.centers])

    def candidates(self, points, center):
        query = context(points - center)
        scores = np.fft.irfft(np.einsum('ijk,jk->ik', self.index, query.conj()))
        # Keep distinct headings even when two positions look alike.
        for _ in range(min(10, scores.size)):
            i, j = np.unravel_index(scores.argmax(), scores.shape)
            if scores[i, j] <= 0:
                return
            yield alignment(center, self.centers[i], j * 2 * np.pi / SECTORS)
            nearby = np.linalg.norm(self.centers - self.centers[i], axis=1) < 1.
            scores[np.ix_(nearby, (j + np.arange(-3, 4)) % SECTORS)] = -1

    def refine(self, points, pose):
        """Point-to-point ICP constrained to yaw and XYZ by the two IMU frames."""
        for gate in (.9, .45, .24):
            for _ in range(12):
                moved = transform(points, pose)
                dist, idx = self.tree.query(moved, distance_upper_bound=gate)
                keep = dist < gate
                if keep.sum() < 30:
                    return 0., pose
                a, b = moved[keep], self.tree.data[idx[keep]]
                ca, cb = a.mean(0), b.mean(0)
                h = (a[:, :2] - ca[:2]).T @ (b[:, :2] - cb[:2])
                angle = np.arctan2(h[0, 1] - h[1, 0], np.trace(h))
                pose = alignment(ca, cb, angle) @ pose
                if abs(angle) < .0005 and np.linalg.norm(ca - cb) < .002:
                    break
        dist, _ = self.tree.query(transform(points, pose), distance_upper_bound=.30)
        return np.maximum(0., 1 - (dist / .30)**2).mean(), pose

    def match(self, cloud, center, previous=None):
        points = display_cloud(cloud, 1800, .16)
        if previous is not None:
            score, pose = self.refine(points, previous)
            if score >= .45:
                return pose
        results = [self.refine(points, p) for p in self.candidates(points, center)]
        results.sort(key=lambda pair: -pair[0])
        if not results or results[0][0] < .45:
            return None
        score, best = results[0]
        for other_score, other in results[1:]:
            if score - other_score > .04:
                break
            if (np.linalg.norm(transform(center, other) - transform(center, best)) > .6
                    or np.trace(other[:2, :2].T @ best[:2, :2]) < 1.93):
                return None
        return best
