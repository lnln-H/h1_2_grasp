#!/usr/bin/env python3
"""Time the full offline FoundationPose registration pipeline on synthetic RGB-D."""
import argparse
import json
from pathlib import Path
import statistics
import time

from foundationpose_batch import active_robot_processes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repeats', type=int, default=3)
    parser.add_argument('--memory-fraction', type=float, default=0.5)
    parser.add_argument('--allow-drivers', action='store_true')
    parser.add_argument('--sam2', action='store_true', help='generate mask with SAM2 from a synthetic box prompt')
    parser.add_argument('--output', default='foundationpose_registration_results.json')
    args = parser.parse_args()
    if args.repeats < 1 or not 0 < args.memory_fraction <= 1:
        parser.error('repeats must be positive and memory-fraction in (0, 1]')
    active = active_robot_processes()
    vision = ('pc5_foundationpose.launch.py', '/pose_tracker_ros/lib/pose_tracker_ros/segmenter',
              '/pose_tracker_ros/lib/pose_tracker_ros/pose_tracker')
    if active and (not args.allow_drivers or any(any(s in line for s in vision) for line in active)):
        parser.exit(2, 'Stop vision and, unless --allow-drivers is set, hardware processes before benchmarking.\n')

    import torch
    from pose_tracker_core.config import Fpp
    from pose_tracker_core.gpu.foundationpose import selftest
    from pose_tracker_core.gpu.foundationpose.estimator import FoundationPose
    from pose_tracker_core.pose.tracker import GRANULARITY
    from pose_tracker_core.types import Frame

    torch.cuda.set_per_process_memory_fraction(args.memory_fraction)
    started = time.perf_counter()
    network = FoundationPose('torch')
    network.add_object('box', selftest.box_mesh())
    selftest.SIZE, selftest.FOCAL = 640, 800.0
    frame, mask = selftest.synthetic_frame(network, 'box', selftest.box_pose())
    K = frame.K.copy(); K[1, 2] -= 80
    frame = Frame(frame.rgb[80:560].copy(), frame.depth_m[80:560].copy(), K, 0)
    mask = mask[80:560].copy()
    click_model = None
    if args.sam2:
        import numpy as np
        from pose_tracker_core.gpu.segment.network import Sam2Network
        from pose_tracker_core.gpu.teach.clicks import ClickSession, load_click_model
        from pose_tracker_core.weights import SAM2_SMALL
        sam_network = Sam2Network(SAM2_SMALL.path(), compiled=False)
        click_model = load_click_model(sam_network)
        yy, xx = np.nonzero(mask)
        box = (max(0, int(xx.min()) - 5), max(0, int(yy.min()) - 5),
               min(639, int(xx.max()) + 5), min(479, int(yy.max()) + 5))
    torch.cuda.synchronize()
    load_s = time.perf_counter() - started

    def run():
        begin = time.perf_counter()
        sam_s = 0.0
        selected_mask = mask
        if click_model is not None:
            tick = time.perf_counter()
            selected_mask = ClickSession(click_model, frame.rgb).box('box', *box)
            torch.cuda.synchronize()
            sam_s = time.perf_counter() - tick
            if not selected_mask.any():
                raise RuntimeError('SAM2 generated an empty mask')
        prepared = network.prepare(frame)
        prepare_s = time.perf_counter() - begin - sam_s
        steps = network.register_steps(prepared, 'box', selected_mask, iterations=Fpp().register_iterations, **GRANULARITY)
        phase = next(steps)
        durations = {}
        while True:
            name = str(phase[0])
            tick = time.perf_counter()
            try:
                phase = next(steps)
            except StopIteration as done:
                durations[name] = durations.get(name, 0.0) + time.perf_counter() - tick
                result = done.value
                break
            durations[name] = durations.get(name, 0.0) + time.perf_counter() - tick
        torch.cuda.synchronize()
        if result is None or result.centred is None:
            raise RuntimeError('Registration did not return a pose')
        error_mm, error_deg = selftest.pose_error(network.to_obj('box', result.centred), selftest.box_pose())
        return {'total_s': time.perf_counter() - begin, 'sam2_prompt_s': sam_s, 'prepare_handle_s': prepare_s,
                'stage_s': durations, 'synthetic_error_mm': error_mm, 'synthetic_error_deg': error_deg}

    print(f'GPU={torch.cuda.get_device_name()} granularity={GRANULARITY} model_load_and_fixture_s={load_s:.3f}', flush=True)
    print('Warming up full registration...', flush=True)
    run()
    torch.cuda.reset_peak_memory_stats()
    runs = []
    for i in range(args.repeats):
        print(f'Measuring registration {i + 1}/{args.repeats}...', flush=True)
        runs.append(run())
        print(json.dumps(runs[-1]), flush=True)
    stages = sorted(set().union(*(r['stage_s'] for r in runs)))
    out = {'fixture': 'synthetic 640x480 RGB-D box; current configured rotation hypotheses',
           'sam2_enabled': args.sam2,
           'excludes': 'ROS, camera acquisition, SAM2 tracking setup, online SliceGate and concurrent tracking',
           'gpu': torch.cuda.get_device_name(), 'memory_fraction': args.memory_fraction,
           'granularity': GRANULARITY, 'register_iterations': Fpp().register_iterations,
           'initialization_s': load_s, 'runs': runs,
           'median_total_s': statistics.median(r['total_s'] for r in runs),
           'median_sam2_prompt_s': statistics.median(r['sam2_prompt_s'] for r in runs),
           'median_stage_s': {s: statistics.median(r['stage_s'].get(s, 0.0) for r in runs) for s in stages},
           'peak_torch_allocated_bytes': torch.cuda.max_memory_allocated(),
           'peak_torch_reserved_bytes': torch.cuda.max_memory_reserved()}
    Path(args.output).write_text(json.dumps(out, indent=2) + '\n')
    print(json.dumps(out), flush=True)


if __name__ == '__main__':
    main()
