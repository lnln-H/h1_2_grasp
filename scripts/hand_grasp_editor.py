"""Standalone Newton ViewerGL hand grasp editor. Run with uv run python scripts/hand_grasp_editor.py."""

from __future__ import annotations

import json
from pathlib import Path

import hydra
import numpy as np

from h1_2_wbc.configuration import CONFIG_DIR
from h1_2_wbc.simulation.envs.hand import migrated_pose_path
from h1_2_wbc.paths import PROJECT_DIR as ROOT
from h1_2_wbc.poses import latest_migrated_pose
from h1_2_wbc.simulation.runtime.hand_editor import GraspEditor


@hydra.main(version_base="1.3", config_path=str(CONFIG_DIR), config_name="editor")
def main(args):
    if args.frames is not None and args.frames < 1:
        raise ValueError("frames must be positive")
    if args.hand not in ("left", "right"):
        raise ValueError("hand must be left or right")
    editor = GraspEditor(args.hand, config=args)
    frame_dt = 1 / args.simulation.render_hz
    pose = Path(args.pose or args.load or ROOT / f"grasp_poses/ftp_{args.hand}.json")
    if args.pose is None and args.load is None and not pose.is_file():
        candidate = latest_migrated_pose(pose, lambda path: not editor.load(path))
        if candidate is not None:
            pose = candidate
            print(f"已加载上次迁移后的抓姿: {pose}", flush=True)
    if args.load or pose.is_file():
        source = Path(args.load or pose)
        if editor.load(source):
            # The default path may still contain the old object, while a previous
            # session already saved the user's adjusted migrated pose.
            resumed = False
            if args.pose is None and args.load is None:
                candidate = latest_migrated_pose(source, lambda path: not editor.load(path))
                if candidate is not None:
                    pose = candidate
                    resumed = True
                    print(f"已加载上次迁移后的抓姿: {pose}", flush=True)
            if not resumed:
                # A rejected candidate may have changed the in-memory pose.
                editor.load(source)
                if pose.resolve() == source.resolve():
                    pose = migrated_pose_path(pose)
                print(
                    f"旧抓姿使用不同尺寸的物块，已保留手相对物块的位姿并调整物块高度；"
                    f"请重新检查接触。原文件保留，新姿态将保存到 {pose}",
                    flush=True,
                )
    if args.grasp_test:
        editor.save(pose)
        editor.start_grasp_test()
    if args.headless:
        if not editor.simulating:
            editor.set_simulating(True)
        for _ in range(args.frames or (args.grasp_frames if args.grasp_test else args.headless_frames)):
            editor.tick(frame_dt)
        if not np.all(np.isfinite(editor.data.qpos)) or any(w.number for w in editor.data.warning):
            raise RuntimeError("Physics validation failed: non-finite state or MuJoCo warning")
        print(
            f"OK: {args.hand} hand, {editor.model.nu} active / {len(editor.all_joint_names)} total joints, "
            f"block {editor.block_size[0]:.3f} x {editor.block_size[1]:.3f} x {editor.block_size[2]:.3f} m, "
            f"simulation time {editor.data.time:.3f}s, block z={editor.data.xpos[editor.block_id, 2]:.5f}m"
        )
        if args.grasp_test:
            print(json.dumps({"phase": editor.grasp_phase, "grasp_test": editor.grasp_result}, indent=2))
    else:
        from h1_2_wbc.simulation.apps.hand_viewer import HandViewer

        HandViewer(editor, pose, fps=args.simulation.render_hz).run(args.frames)


if __name__ == "__main__":
    main()
