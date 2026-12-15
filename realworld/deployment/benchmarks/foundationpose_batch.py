#!/usr/bin/env python3
"""Offline FoundationPose registration refiner batch benchmark (no ROS or robot commands)."""
import argparse
import json
from pathlib import Path
import statistics
import subprocess
import sys
import time


def active_robot_processes():
    markers = ('pc5_drivers.launch.py', 'pc5_foundationpose.launch.py',
               '/pose_tracker_ros/lib/pose_tracker_ros/segmenter',
               '/pose_tracker_ros/lib/pose_tracker_ros/pose_tracker', 'inspire_h1',
               'realsense2_camera_node', 'livox_ros_driver')
    found = []
    for path in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            args = path.read_bytes().replace(b'\0', b' ').decode(errors='replace')
            if any(marker in args for marker in markers):
                found.append(args[:250])
        except (OSError, ProcessLookupError):
            pass
    return found


def worker(args):
    import numpy as np
    import torch
    from pose_tracker_core.gpu.foundationpose import selftest
    from pose_tracker_core.gpu.foundationpose.estimator import FoundationPose
    from pose_tracker_core.types import Frame

    if not torch.cuda.is_available():
        raise RuntimeError('CUDA unavailable')
    torch.cuda.set_per_process_memory_fraction(args.memory_fraction)
    network = FoundationPose('torch')
    network.add_object('box', selftest.box_mesh())
    # Use the existing synthetic fixture at the deployed camera resolution.
    selftest.SIZE, selftest.FOCAL = 640, 800.0
    frame, mask = selftest.synthetic_frame(network, 'box', selftest.box_pose())
    K = frame.K.copy(); K[1, 2] -= 80
    frame = Frame(frame.rgb[80:560].copy(), frame.depth_m[80:560].copy(), K, 0)
    mask = mask[80:560].copy()
    with torch.inference_mode(), torch.cuda.stream(network.stream):
        prepared = network.prepare(frame).registration
        hypotheses = network._hypotheses(prepared, mask)
        indices = torch.arange(args.candidates, device=hypotheses.device) % len(hypotheses)
        initial = hypotheses[indices]
        torch.cuda.synchronize()
        torch.cuda.reset_peak_memory_stats()

        def run():
            for start in range(0, args.candidates, args.batch):
                poses = initial[start:start + args.batch].clone()
                poses, valid = network._refine(prepared, ('box',) * len(poses), poses, args.iterations, 'register')
                if not bool(valid.all()):
                    raise RuntimeError('non-finite refiner output')
            torch.cuda.synchronize()

        run()  # Warm GPU and allocator before measuring.
        samples = []
        for _ in range(args.repeats):
            start = time.perf_counter(); run(); samples.append(time.perf_counter() - start)
        free, total = torch.cuda.mem_get_info()
        result = {'batch': args.batch, 'candidates': args.candidates, 'iterations': args.iterations, 'seconds': samples,
                  'median_seconds': statistics.median(samples),
                  'candidate_passes_per_second': args.candidates * args.iterations / statistics.median(samples),
                  'peak_torch_allocated_bytes': torch.cuda.max_memory_allocated(),
                  'peak_torch_reserved_bytes': torch.cuda.max_memory_reserved(),
                  'cuda_free_bytes_after': free, 'cuda_total_bytes': total,
                  'gpu': torch.cuda.get_device_name()}
    print('BENCH_RESULT=' + json.dumps(result), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--batches', default='16,21,32,42,64,84,96,112,128,144,160,168,176,192,256', help='comma-separated batch sizes')
    parser.add_argument('--candidates', type=int, default=256, help='number of candidates (default 256; repeats current rotation grid)')
    parser.add_argument('--iterations', type=int, default=5)
    parser.add_argument('--repeats', type=int, default=2)
    parser.add_argument('--timeout', type=int, default=600, help='timeout in seconds per batch')
    parser.add_argument('--output', default='foundationpose_batch_results.json')
    parser.add_argument('--allow-drivers', action='store_true', help='allow running hardware drivers with a constrained memory budget')
    parser.add_argument('--memory-fraction', type=float, default=0.15, help='PyTorch CUDA allocator fraction (default 0.15)')
    parser.add_argument('--batch', type=int, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.iterations < 1 or args.repeats < 1 or args.timeout < 1 or args.candidates < 1 or not 0 < args.memory_fraction <= 1:
        parser.error('iterations, repeats and timeout must be positive')
    if args.batch is not None:
        worker(args); return
    try:
        batches = sorted(set(int(x) for x in args.batches.split(',')))
        if not batches or any(x < 1 or x > args.candidates for x in batches):
            raise ValueError()
    except ValueError:
        parser.error('batches must be comma-separated integers from 1 to candidates')
    active = active_robot_processes()
    vision = ('pc5_foundationpose.launch.py', '/pose_tracker_ros/lib/pose_tracker_ros/segmenter',
              '/pose_tracker_ros/lib/pose_tracker_ros/pose_tracker')
    if active and (not args.allow_drivers or any(any(m in line for m in vision) for line in active)):
        print('Stop PC5 hardware and vision processes using the site shutdown procedure before benchmarking:', file=sys.stderr)
        print('\n'.join(active), file=sys.stderr)
        sys.exit(2)
    results = []
    for batch in batches:
        active = active_robot_processes()
        if active and (not args.allow_drivers or any(any(m in line for m in vision) for line in active)):
            print('Robot processes appeared; stopping benchmark.', file=sys.stderr)
            break
        print(f'Testing batch {batch} ...', flush=True)
        command = [sys.executable, __file__, '--batch', str(batch), '--iterations', str(args.iterations),
                   '--repeats', str(args.repeats), '--timeout', str(args.timeout),
                   '--memory-fraction', str(args.memory_fraction), '--candidates', str(args.candidates)]
        try:
            proc = subprocess.run(command, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                  timeout=args.timeout)
            lines = [line for line in proc.stdout.splitlines() if line.startswith('BENCH_RESULT=')]
            if proc.returncode or not lines:
                results.append({'batch': batch, 'error': f'worker exit {proc.returncode}', 'output': proc.stdout[-3000:]})
                print(f'Batch {batch} failed; stopping to protect shared memory.', flush=True)
                break
            result = json.loads(lines[-1].split('=', 1)[1]); results.append(result)
            print(json.dumps(result, ensure_ascii=False), flush=True)
        except subprocess.TimeoutExpired:
            results.append({'batch': batch, 'error': 'timeout'}); break
    good = [r for r in results if 'median_seconds' in r]
    summary = {'note': 'Synthetic 640x480 box; refiner rendering and inference only; excludes scorer and live tracker contention.',
               'torch_cuda_memory_fraction': args.memory_fraction,
               'tested_batches': batches, 'results': results,
               'largest_successful_tested_batch': max((r['batch'] for r in good), default=None),
               'fastest_tested_batch': min(good, key=lambda r: r['median_seconds'])['batch'] if good else None}
    Path(args.output).write_text(json.dumps(summary, indent=2, ensure_ascii=False) + '\n')
    print(json.dumps(summary, ensure_ascii=False), flush=True)
    if not good or any('error' in r for r in results):
        sys.exit(1)


if __name__ == '__main__':
    main()
