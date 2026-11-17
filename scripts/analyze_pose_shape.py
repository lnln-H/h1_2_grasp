"""Compare first raw FoundationPose estimates for paired pose-only runs.

The rotations of this homogeneous cuboid are equivalent under 180-degree
turns about each local axis. No adjustment is made to the recorded estimates.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def rotation_wxyz(q):
    w, x, y, z = q
    return Rotation.from_quat([x, y, z, w]).as_matrix()


def evaluate(path):
    episodes = json.loads(Path(path).read_text())
    symmetries = [np.eye(3), np.diag([1, -1, -1]), np.diag([-1, 1, -1]), np.diag([-1, -1, 1])]
    rows = []
    for episode in episodes:
        position = episode.get('planning_object_position')
        quaternion = episode.get('planning_object_quaternion')
        row = {'episode': episode['episode'], 'received_pose': position is not None and quaternion is not None}
        if row['received_pose']:
            estimated = rotation_wxyz(quaternion)
            truth = rotation_wxyz(episode['initial_object_quaternion'])
            diagnostic = Path(path).parent / f"pose_debug_{episode['episode']:03d}" / 'pose.json'
            if diagnostic.exists():
                frame_data = json.loads(diagnostic.read_text())
                capture_truth = frame_data.get('simulation_truth_at_capture')
                if capture_truth is not None:
                    frame_rotation = rotation_wxyz(frame_data['quaternion'])
                    frame_truth = rotation_wxyz(capture_truth['quaternion_wxyz'])
                    row['capture_position_error_mm'] = float(1000 * np.linalg.norm(
                        np.array(frame_data['position']) - capture_truth['position']))
                    row['capture_rotation_error_mod_symmetry_deg'] = min(
                        float(np.degrees(Rotation.from_matrix(frame_truth.T @ frame_rotation @ s).magnitude()))
                        for s in symmetries
                    )
                    row['capture_truth_tilt_deg_mod_180'] = float(np.degrees(np.arccos(
                        np.clip(abs(frame_truth[2, 2]), 0, 1))))
            # A downward Z axis can be the same untextured physical box; a
            # 90-degree exchange of unequal dimensions is not a symmetry.
            row['tilt_deg_mod_180'] = float(np.degrees(np.arccos(np.clip(abs(estimated[2, 2]), 0, 1))))
            row['upside_down'] = bool(estimated[2, 2] < 0)
            row['distance_from_initial_mm'] = float(1000 * np.linalg.norm(np.array(position) - episode['initial_object_position']))
            acceptance_position = episode.get('object_position_at_pose_acceptance')
            if acceptance_position is not None:
                row['truth_position_reference'] = 'at_pose_acceptance'
            else:
                # For historical POSE_RECEIVED-only trials the task terminates
                # at pose acceptance, so this is an approximation, not the
                # exact image-time pose (which requires pose_debug metadata).
                if episode.get('stage') != 'POSE_RECEIVED':
                    raise ValueError('Expected pose-only episode to approximate acceptance truth')
                acceptance_position = episode['object_position']
                row['truth_position_reference'] = 'pose_only_final_approximation'
            row['object_movement_from_initial_mm'] = float(1000 * np.linalg.norm(np.array(acceptance_position) - episode['initial_object_position']))
            row['position_error_at_acceptance_mm'] = float(1000 * np.linalg.norm(np.array(position) - acceptance_position))
            row['rotation_delta_from_initial_mod_symmetry_deg'] = min(
                float(np.degrees(Rotation.from_matrix(truth.T @ estimated @ s).magnitude())) for s in symmetries
            )
            if episode.get('object_quaternion_at_pose_acceptance') is not None:
                truth_at_acceptance = rotation_wxyz(episode['object_quaternion_at_pose_acceptance'])
                row['rotation_error_at_acceptance_mod_symmetry_deg'] = min(
                    float(np.degrees(Rotation.from_matrix(truth_at_acceptance.T @ estimated @ s).magnitude())) for s in symmetries
                )
        rows.append(row)
    valid = [r for r in rows if r['received_pose']]
    summary = {
        'episodes': len(rows),
        'received_poses': len(valid),
        'sideways_over_30_deg': sum(r['tilt_deg_mod_180'] > 30 for r in valid),
        'upside_down_representations': sum(r['upside_down'] for r in valid),
        'moved_over_5mm_before_acceptance': sum(r['object_movement_from_initial_mm'] > 5 for r in valid),
        'median_position_error_at_acceptance_mm': None if not valid else float(np.median([r['position_error_at_acceptance_mm'] for r in valid])),
        'max_position_error_at_acceptance_mm': None if not valid else float(max(r['position_error_at_acceptance_mm'] for r in valid)),
    }
    captured = [r for r in valid if 'capture_rotation_error_mod_symmetry_deg' in r]
    summary['same_stamp_truth_captures'] = len(captured)
    summary['capture_rotation_errors_over_30_deg'] = sum(r['capture_rotation_error_mod_symmetry_deg'] > 30 for r in captured)
    summary['physically_tilted_over_30_deg_at_capture'] = sum(r['capture_truth_tilt_deg_mod_180'] > 30 for r in captured)
    summary['max_capture_position_error_mm'] = None if not captured else max(r['capture_position_error_mm'] for r in captured)
    return {'summary': summary, 'episodes': rows}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('original')
    parser.add_argument('rectangular')
    args = parser.parse_args()
    original = json.loads(Path(args.original).read_text())
    rectangular = json.loads(Path(args.rectangular).read_text())
    if len(original) != len(rectangular):
        raise ValueError('Runs have different episode counts')
    for a, b in zip(original, rectangular):
        if not np.allclose(a['initial_object_position'][:2], b['initial_object_position'][:2], atol=1e-9):
            raise ValueError(f"Episode {a['episode']} has different sampled XY")
        if not np.allclose(a['initial_object_quaternion'], b['initial_object_quaternion'], atol=1e-9):
            raise ValueError(f"Episode {a['episode']} has different sampled orientation")
    print(json.dumps({'original': evaluate(args.original), 'rectangular': evaluate(args.rectangular)}, indent=2))


if __name__ == '__main__':
    main()
