"""Run the H1-2 eye-in-hand simulation or process an image/robot-pose dataset."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from h1_2_wbc.perception.hand_eye import (
    T_GL_OPTICAL,
    calibrate,
    Checkerboard,
    board_from_dataset,
    detect_board_points,
    observe_board,
    pose_errors,
    transform,
    validate_transform,
)

REFERENCE_BODY = "right_base_link"


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def write_image(path, image):
    if not cv2.imwrite(str(path), image):
        raise OSError(f"Cannot write {path}")


def board_image(board):
    square_px, margin = 80, 80
    width, height = (board.columns + 1) * square_px, (board.rows + 1) * square_px
    image = np.full((height + 2 * margin, width + 2 * margin), 255, dtype=np.uint8)
    for row in range(board.rows + 1):
        for column in range(board.columns + 1):
            if (row + column) % 2 == 0:
                x, y = margin + column * square_px, margin + row * square_px
                image[y:y + square_px, x:x + square_px] = 0
    edges = np.float32([
        [margin, margin], [margin + width, margin],
        [margin + width, margin + height], [margin, margin + height],
    ]) - 0.5
    return image, edges


def simulate(output, count, seed, square_size_m=0.015):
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
    board = Checkerboard(square_size_m=square_size_m)
    texture, source = board_image(board)
    write_image(output / "board.png", texture)
    size = board.square_size_m
    board_w, board_h = (board.columns + 1) * size, (board.rows + 1) * size
    outline = np.array([
        [-size, -size, 0], [board.columns * size, -size, 0],
        [board.columns * size, board.rows * size, 0], [-size, board.rows * size, 0],
    ])
    fixed_target = optical_pose() @ transform(np.eye(3), [size - board_w / 2, size - board_h / 2, 0.55])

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
        "board": board.definition(),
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
    board = board_from_dataset(dataset)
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
            rejected[name] = "board detection/order validation failed, or invalid PnP"
        elif measurement[1] > max_rms_px:
            rejected[name] = f"reprojection RMS {measurement[1]:.3f} px exceeds {max_rms_px:.3f} px"
        else:
            observations.append((name, hand, *measurement))
    if len(observations) < 10:
        raise ValueError(f"Need 10 accepted frames, got {len(observations)}. Rejected: {rejected}")
    result = calibrate(observations)
    result["board"] = dataset.get("board", {"type": "aruco_grid_legacy"})
    result["hand_frame"] = dataset["hand_frame"]
    for key in ("base_frame", "optical_frame", "pose_time_source", "tf_query_time"):
        if key in dataset:
            result[key] = dataset[key]
    result["hand_eye_mujoco"]["reference_body"] = dataset["hand_frame"]
    result["rejected_frames"] = rejected
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    sim = sub.add_parser("simulate", help="Generate and solve a synthetic H1-2 dataset")
    sim.add_argument("--output", type=Path, default=Path("outputs/hand_eye_q12"))
    sim.add_argument("--square-size-m", type=float, default=0.015)
    sim.add_argument("--samples", type=int, default=30)
    sim.add_argument("--seed", type=int, default=7)
    sim.add_argument("--noise-px", type=float, default=0.0, help="Additional corner noise standard deviation")
    solve = sub.add_parser("solve", help="Solve from camera images and robot FK in a JSON manifest")
    solve.add_argument("dataset", type=Path)
    solve.add_argument("--result", type=Path, default=Path("outputs/hand_eye_q12/result_real.json"))
    for command in (sim, solve):
        command.add_argument("--max-rms-px", type=float, default=1.5)
    inspect = sub.add_parser("inspect", help="Write annotated board corners for every dataset image")
    inspect.add_argument("dataset", type=Path)
    inspect.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.command == "inspect":
        dataset = json.loads(args.dataset.read_text(encoding="utf-8"))
        board = board_from_dataset(dataset)
        args.output.mkdir(parents=True, exist_ok=True)
        report = {}
        for index, frame in enumerate(dataset["frames"]):
            image = cv2.imread(str(args.dataset.parent / frame["image"]))
            if image is None:
                parser.exit(1, f"Cannot read {frame['image']}\n")
            points = detect_board_points(image, board)
            report[frame["image"]] = {"detected": points is not None}
            if points is not None:
                _, uv = points
                for number, pixel in enumerate(uv):
                    center = tuple(np.rint(pixel).astype(int))
                    cv2.circle(image, center, 2, (0, 255, 0), -1)
                    if number in (0, 1, len(uv) - 1):
                        offset = {0: (-10, -12), 1: (2, 20), len(uv) - 1: (6, 3)}[number]
                        label_position = (center[0] + offset[0], center[1] + offset[1])
                        cv2.putText(image, str(number), label_position, cv2.FONT_HERSHEY_SIMPLEX,
                                    0.6, (0, 0, 255), 2)
                report[frame["image"]]["corner_count"] = len(uv)
            write_image(args.output / f"{index:03}.png", image)
        write_json(args.output / "detection.json", report)
        print(f"{sum(row['detected'] for row in report.values())}/{len(report)} boards detected")
        print(args.output)
        return
    if not np.isfinite(args.max_rms_px) or args.max_rms_px <= 0:
        parser.error("--max-rms-px must be positive and finite")
    try:
        if args.command == "simulate":
            if args.samples < 10 or args.seed < 0 or not np.isfinite(args.noise_px) or args.noise_px < 0:
                parser.error("need at least 10 samples, a nonnegative seed and finite nonnegative noise")
            dataset, truth = simulate(args.output, args.samples, args.seed, args.square_size_m)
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
