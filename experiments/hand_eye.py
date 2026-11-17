"""Run the H1-2 eye-in-hand simulation or process an image/robot-pose dataset."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from h1_2_wbc.perception.hand_eye import (
    T_GL_OPTICAL,
    calibrate,
    grid_board,
    observe_board,
    pose_errors,
    transform,
    validate_transform,
)

MARKER_M = 0.030
GAP_M = 0.008
REFERENCE_BODY = "right_base_link"


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def write_image(path, image):
    if not cv2.imwrite(str(path), image):
        raise OSError(f"Cannot write {path}")


def board_image(board, margin=50):
    marker_px, pitch_px = 150, 190
    width, height = 3 * pitch_px + marker_px, 2 * pitch_px + marker_px
    image = np.full((height + 2 * margin, width + 2 * margin), 255, dtype=np.uint8)
    for index, marker_id in enumerate(board.getIds().ravel()):
        x = margin + index % 4 * pitch_px
        y = margin + index // 4 * pitch_px
        image[y:y + marker_px, x:x + marker_px] = cv2.aruco.generateImageMarker(
            board.getDictionary(), int(marker_id), marker_px,
        )
    edges = np.float32([
        [margin, margin], [margin + width, margin],
        [margin + width, margin + height], [margin, margin + height],
    ]) - 0.5
    return image, edges


def simulate(output, count, seed):
    import mujoco

    from h1_2_wbc.configuration import load_config
    from h1_2_wbc.envs.build_scene import build_scene

    config = load_config()
    scene, _ = build_scene(config, output / "scene")
    model = mujoco.MjModel.from_xml_path(str(scene))
    data = mujoco.MjData(model)
    hand_id = model.body(REFERENCE_BODY).id
    camera_id = model.camera("wrist_camera").id
    joints = [model.joint(f"right_{name}_joint").id for name in (
        "shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
        "wrist_roll", "wrist_pitch", "wrist_yaw",
    )]
    addresses = model.jnt_qposadr[joints]
    center = np.clip([0.0, -0.25, 0.0, 0.65, 0.0, 0.0, 0.0],
                     model.jnt_range[joints, 0], model.jnt_range[joints, 1])
    data.qpos[addresses] = center
    mujoco.mj_forward(model, data)

    def hand_pose():
        return transform(data.xmat[hand_id].reshape(3, 3), data.xpos[hand_id])

    def optical_pose():
        return transform(data.cam_xmat[camera_id].reshape(3, 3), data.cam_xpos[camera_id]) @ T_GL_OPTICAL

    truth = np.linalg.inv(hand_pose()) @ optical_pose()
    board = grid_board()
    texture, source = board_image(board)
    write_image(output / "board.png", texture)
    board_w, board_h, _ = board.getRightBottomCorner()
    outline = np.array([[0, 0, 0], [board_w, 0, 0], [board_w, board_h, 0], [0, board_h, 0]])
    fixed_target = optical_pose() @ transform(np.eye(3), [-board_w / 2, -board_h / 2, 0.55])

    camera = config.perception.camera
    width, height = camera.width, camera.height
    f = height / (2 * np.tan(np.deg2rad(model.cam_fovy[camera_id]) / 2))
    intrinsics = np.array([[f, 0, (width - 1) / 2], [0, f, (height - 1) / 2], [0, 0, 1]])
    distortion = np.zeros(5)
    dataset = {
        "hand_frame": REFERENCE_BODY,
        "image_size": [width, height],
        "camera_matrix": intrinsics.tolist(),
        "dist_coeffs": distortion.tolist(),
        "marker_length_m": MARKER_M,
        "marker_gap_m": GAP_M,
        "frames": [],
    }
    image_dir = output / "images"
    image_dir.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(seed)
    for _ in range(count * 200):
        if len(dataset["frames"]) == count:
            break
        data.qpos[addresses] = np.clip(center + rng.uniform(-0.35, 0.35, len(joints)),
                                      model.jnt_range[joints, 0], model.jnt_range[joints, 1])
        mujoco.mj_forward(model, data)
        optical_target = np.linalg.inv(optical_pose()) @ fixed_target
        rotation, position = optical_target[:3, :3], optical_target[:3, 3]
        if rotation[2, 2] < 0.55 or np.any((outline @ rotation.T + position)[:, 2] < 0.15):
            continue
        projected, _ = cv2.projectPoints(outline, cv2.Rodrigues(rotation)[0], position, intrinsics, distortion)
        uv = projected.reshape(4, 2)
        if np.any(uv < 15) or np.any(uv > np.array([width, height]) - 16):
            continue
        warp = cv2.getPerspectiveTransform(source, uv.astype(np.float32))
        image = cv2.warpPerspective(texture, warp, (width, height), borderValue=190)
        if observe_board(image, board, intrinsics, distortion) is None:
            continue
        relative = Path("images") / f"{len(dataset['frames']):03}.png"
        write_image(output / relative, image)
        dataset["frames"].append({"image": relative.as_posix(), "T_base_hand": hand_pose().tolist()})
    if len(dataset["frames"]) != count:
        raise RuntimeError(f"Only collected {len(dataset['frames'])} of {count} visible board views")
    path = output / "dataset.json"
    write_json(path, dataset)
    return path, truth


def solve_dataset(path, noise_px, seed, max_rms_px):
    dataset = json.loads(path.read_text(encoding="utf-8"))
    board = grid_board(dataset["marker_length_m"], dataset["marker_gap_m"])
    intrinsics = np.asarray(dataset["camera_matrix"], dtype=float)
    distortion = np.asarray(dataset["dist_coeffs"], dtype=float).reshape(-1)
    if (intrinsics.shape != (3, 3) or not np.isfinite(intrinsics).all()
            or min(intrinsics[0, 0], intrinsics[1, 1]) <= 0
            or not np.allclose(intrinsics[2], [0, 0, 1])
            or distortion.size not in (0, 4, 5, 8, 12, 14) or not np.isfinite(distortion).all()):
        raise ValueError("Invalid OpenCV pinhole camera_matrix or dist_coeffs")
    rng = np.random.default_rng(seed)
    observations, rejected = [], {}
    names = set()
    for frame in dataset["frames"]:
        name = frame["image"]
        if name in names:
            raise ValueError(f"Duplicate image entry: {name}")
        names.add(name)
        hand = validate_transform(frame["T_base_hand"])
        image = cv2.imread(str(path.parent / name), cv2.IMREAD_GRAYSCALE)
        if image is None:
            raise ValueError(f"Cannot read image: {path.parent / name}")
        if list(image.shape[::-1]) != dataset["image_size"]:
            raise ValueError(f"Image resolution differs from image_size: {name}")
        measurement = observe_board(image, board, intrinsics, distortion, rng, noise_px)
        if measurement is None:
            rejected[name] = "insufficient or duplicate board markers, or invalid PnP"
        elif measurement[1] > max_rms_px:
            rejected[name] = f"reprojection RMS {measurement[1]:.3f} px exceeds {max_rms_px:.3f} px"
        else:
            observations.append((name, hand, *measurement))
    if len(observations) < 10:
        raise ValueError(f"Need 10 accepted frames, got {len(observations)}. Rejected: {rejected}")
    result = calibrate(observations)
    result["hand_frame"] = dataset["hand_frame"]
    result["hand_eye_mujoco"]["reference_body"] = dataset["hand_frame"]
    result["rejected_frames"] = rejected
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    sim = sub.add_parser("simulate", help="Generate and solve a synthetic H1-2 dataset")
    sim.add_argument("--output", type=Path, default=Path("outputs/hand_eye"))
    sim.add_argument("--samples", type=int, default=30)
    sim.add_argument("--seed", type=int, default=7)
    sim.add_argument("--noise-px", type=float, default=0.0, help="Additional corner noise standard deviation")
    solve = sub.add_parser("solve", help="Solve from camera images and robot FK in a JSON manifest")
    solve.add_argument("dataset", type=Path)
    solve.add_argument("--result", type=Path, default=Path("outputs/hand_eye/result_real.json"))
    for command in (sim, solve):
        command.add_argument("--max-rms-px", type=float, default=1.5)
    args = parser.parse_args()
    if not np.isfinite(args.max_rms_px) or args.max_rms_px <= 0:
        parser.error("--max-rms-px must be positive and finite")
    try:
        if args.command == "simulate":
            if args.samples < 10 or args.seed < 0 or not np.isfinite(args.noise_px) or args.noise_px < 0:
                parser.error("need at least 10 samples, a nonnegative seed and finite nonnegative noise")
            dataset, truth = simulate(args.output, args.samples, args.seed)
            result = solve_dataset(dataset, args.noise_px, args.seed, args.max_rms_px)
            estimate = np.asarray(result["T_hand_optical"])
            result["simulation_truth_error"] = pose_errors(estimate, truth)
            result["simulation_T_hand_optical_truth"] = truth.tolist()
            result["simulation_corner_noise_px"] = args.noise_px
            result_path = args.output / "result.json"
        else:
            result = solve_dataset(args.dataset, 0.0, 0, args.max_rms_px)
            result_path = args.result
        write_json(result_path, result)
    except (KeyError, TypeError, ValueError, RuntimeError, OSError, cv2.error) as error:
        parser.exit(1, f"{error}\n")
    accepted = len(result["reprojection_rms_px"])
    validation = result["validation"]
    print(f"{accepted} accepted frames, {len(validation)} held out, {len(result['rejected_frames'])} rejected")
    print(f"Worst held-out closure: {max(row['translation_mm'] for row in validation):.2f} mm, "
          f"{max(row['rotation_deg'] for row in validation):.3f} deg")
    if "simulation_truth_error" in result:
        error = result["simulation_truth_error"]
        print(f"Error against simulation truth: {error['translation_mm']:.2f} mm, {error['rotation_deg']:.3f} deg")
    print(result_path)


if __name__ == "__main__":
    main()
