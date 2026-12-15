# FoundationPose refiner 离线批量测试

按[日常停机流程](../DAILY_STARTUP_TMUX.md)停止 PC3 运控以及 PC5 硬件和识别进程后，在 PC5 执行：

```bash
source /home/unitree/miniforge3/etc/profile.d/conda.sh
conda activate pose_tracker
python /home/unitree/sim/newton_h1_2_scene/realworld/deployment/benchmarks/foundationpose_batch.py \
  --output /home/unitree/foundationpose_batch_results.json
```

脚本只运行合成 640×480 图像和盒子模型，不连接 ROS、不发送机器人命令。每个候选批量在独立进程中预热，再测量 256 个候选各 5 次 refiner 的渲染及推理时间；后端当前有 128 个旋转，因此额外 128 个重复，只用于压力测试。结果包括各次耗时、显存分配和保留峰值，以及测试过的最大成功批次与最快批次。可用 `--batches 64,72,80,88` 细测，也可用 `--repeats` 增加重复次数、`--candidates 128 --batches 16,32,64,128` 测实际候选数。

结果不包含 scorer、在线分片调度、真实 mesh/图像或其他任务的 GPU 竞争，最快测试批次不等于完整在线识别一定最快，也不能据此直接调整运行配置。最大成功批次仅在所测批次中成立。Jetson 使用共享内存，PyTorch 显存统计不是整机 RAM 占用；大批次可能耗尽内存。脚本发现 PC5 硬件或识别进程时拒绝开始；一次测试失败或超时后停止继续增大批量。完成测试并按现场流程检查后再启动设备。

现场明确允许保留 PC5 硬件驱动时，可附加 `--allow-drivers`；识别进程仍必须停止。默认限制基准进程 PyTorch CUDA 分配为设备总内存的 15%（可用 `--memory-fraction` 调整）；此限制不包括 CUDA 渲染器及其他进程的所有分配，不保证整机资源隔离。受限制测试的最大值只对该预算和当时负载有效。

测量当前批次设置下完整注册（包括评分渲染和 Scorer），可运行 `python /home/unitree/sim/newton_h1_2_scene/realworld/deployment/benchmarks/foundationpose_registration.py --sam2 --memory-fraction 0.5`；明确允许保留硬件驱动时加 `--allow-drivers`。脚本使用合成 RGB-D 图和框，顺序测量 SAM2 框选及 FoundationPose 注册，不含相机、ROS、SAM2 跟踪初始化、在线调度和并发跟踪。两模型在同一测试进程内，结果不能代替实际三机端到端延迟或真机精度测试。
