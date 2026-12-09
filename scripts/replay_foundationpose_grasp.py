"""Watch a recorded object placement with a fresh FoundationPose observation."""

import argparse
import json
import sys
from datetime import datetime
from functools import partial
from pathlib import Path

import numpy as np

# Direct script execution starts sys.path in scripts/. Prefer the workspace
# over any older wheel installed in the ROS Python environment.
WORKSPACE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(WORKSPACE), str(WORKSPACE / "src")]

from experiments import newton_grasp
from h1_2_wbc.simulation.apps.workbench import run_experiment
from h1_2_wbc.configuration import load_config
from h1_2_wbc.planning import motion


class RecordedPlacementGrasp(newton_grasp.GraspTask):
    def __init__(self, model, metadata, config, *, placement):
        super().__init__(model, metadata, config)
        self.placement = placement
        if config.task.curobo_elbow_path and self.curobo_ik is None:
            raise RuntimeError("cuRobo was requested but the workspace grasp task did not initialize it")

    def result_details(self, state):
        return {
            **super().result_details(state),
            "grasp_code_path": str(Path(newton_grasp.__file__).resolve()),
            "motion_code_path": str(Path(motion.__file__).resolve()),
            "curobo_enabled": self.curobo_ik is not None,
        }

    def reset_options(self, rng):
        self.object_sample_attempts = 1
        print(f"Replaying original episode {self.placement['episode']}", flush=True)
        return {
            "object_position": np.asarray(self.placement["initial_object_position"], dtype=float),
            "object_quaternion": np.asarray(self.placement["initial_object_quaternion"], dtype=float),
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=int, choices=(3, 7, 8))
    parser.add_argument("--curobo-python", help="Enable elbow path selection using this CUDA Python")
    parser.add_argument("--curobo-solutions", type=int, default=8, metavar="N",
                        help="Request N arm solutions per waypoint (1–32, default 8)")
    parser.add_argument("--mujoco-fallback", action="store_true",
                        help="Try MuJoCo IK when all cuRobo grasp candidates fail")
    parser.add_argument("--headless", action="store_true", help="Run without an interactive window")
    parser.add_argument("--exit-on-result", action="store_true", help="Close the window when the trial finishes")
    args = parser.parse_args()
    if not 1 <= args.curobo_solutions <= 32:
        parser.error("--curobo-solutions must be between 1 and 32")
    if args.mujoco_fallback and args.curobo_python is None:
        parser.error("--mujoco-fallback requires --curobo-python")

    source = Path(__file__).with_name("replay_grasp_placements.json")
    if not source.is_file():
        parser.error(f"Recorded placements are missing: {source}")
    episodes = json.loads(source.read_text())
    placement = next((episode for episode in episodes if episode["episode"] == args.episode), None)
    if placement is None:
        parser.error(f"Episode {args.episode} is missing from {source}")

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    # Replay keeps its opt-in cuRobo CLI while using the unified configuration.
    curobo = (
        "task.curobo_elbow_path=false",
        "task.curobo_return_seeds=1",
        "task.curobo_python=null",
        "task.curobo_preflight_fallback=false",
    ) if args.curobo_python is None else (
        "task.curobo_elbow_path=true",
        f"task.curobo_return_seeds={args.curobo_solutions}",
        f"task.curobo_python={args.curobo_python}",
        f"task.curobo_preflight_fallback={str(args.mujoco_fallback).lower()}",
    )
    config = load_config(
        (
            "task.randomize_object=false",
            f"run.headless={str(args.headless).lower()}",
            "run.realtime=true",
            f"run.keep_window_open={str(not args.exit_on_result).lower()}",
            "run.show_contacts=true",
            "run.checkpoint_each_episode=false",
            f"run.capture.stage_frames={str(not args.headless).lower()}",
            f"run.capture.final_frame={str(not args.headless).lower()}",
            f"run.output_dir=outputs/fixed_grasp_foundationpose_visual/episode_{args.episode:02d}_{timestamp}",
            "task.outward_hand_yaw_deg=0.0",
            "task.prefer_opposite_grasp_on_retry=false",
            "task.execution_obstacle_clearance=null",
            "task.curobo_descent_position_limit_m=null",
            "task.curobo_descent_orientation_limit_deg=null",
            "controller.ik.min_elbow_outward_offset=0.02",
            *curobo,
        ),
        config_name="fixed_grasp_foundationpose",
    )
    print(f"Grasp code: {newton_grasp.__file__}", flush=True)
    print(f"Motion code: {motion.__file__}", flush=True)
    print(f"cuRobo elbow path: {'enabled' if config.task.curobo_elbow_path else 'disabled'}", flush=True)
    run_experiment(config, partial(RecordedPlacementGrasp, placement=placement))


if __name__ == "__main__":
    main()
