# FoundationPose → Newton ROS 2 Humble

Newton sends RGB-D images and camera information over ROS topics and requests
the latest object pose through the ROS service. It does not exchange live poses
with FoundationPose through a shared JSON or other intermediate pose file.
The optional `pose_debug_NNN/pose.json` and `depth_m.npy` files are diagnostic
outputs saved after receiving a pose; they are not inputs to the controller.
The JSON files in `grasp_poses/` are saved hand-grasp templates, not live
object-pose communication files.

The native (non-Docker) integration is installed and has been tested end to
end. The reference run used the wrist RGB-D camera, FoundationPose's returned
pose, and the normal Newton grasp controller. That historical run lifted the block `0.0977 m`.

The current ROS wrapper is owned by the experiment runtime, outside the
simulation environment. The grasp process publishes the synchronized RGB-D
topics and requests a trusted pose through
`/pose_tracker/tracker_services/get_object_pose`. It calls
`/pose_tracker/tracker_services/reset` at task completion and on reset; that
service clears both SAM2 and FoundationPose. Start tracker.launch.py again
after updating the code, so the `tracker_services` node is present. The
current RGB/depth subscriptions require reliable QoS; a different camera
publisher must offer compatible reliable QoS.

On the fixed-scene regression, both consecutive episodes successfully
localized and grasped after a reset. This fixed-scene result does not
measure randomized-scene performance or physical camera calibration.

There are two separate Pixi/Conda-compatible prefixes. **Do not source both
prefixes in one terminal.** They communicate only through ROS 2 DDS.

| terminal | directory | prefix | responsibility |
| --- | --- | --- | --- |
| A | `/home/lnln/pose_tracker_ros2` | `.pixi/envs/default` | ROS 2 Humble, SAM2, TensorRT, FoundationPose tracker |
| B | `/home/lnln/sim/newton_h1_2_scene` | `.pixi/envs/default` | Newton, MuJoCo, Warp, ROS 2 bridge and grasp controller |

## Start a grasp

Open **three terminals**. Keep the same `ROS_DOMAIN_ID` and
`RMW_IMPLEMENTATION` in all of them. Do not set `ROS_LOCALHOST_ONLY=1`; that
prevents the Cyclone DDS discovery needed here.

### Terminal A — FoundationPose tracker

```bash
cd /home/lnln/pose_tracker_ros2
source .pixi/envs/default/setup.bash
source install/setup.bash
export PATH="$PWD/.pixi/envs/default/bin:$PATH"
export ROS_DOMAIN_ID=25
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
# Laptop-safe setting: avoids the large torch.compile worker burst.
export POSE_TRACKER_SAM2_COMPILED=0

ros2 launch pose_tracker_bringup tracker.launch.py \
  image:=/newton/wrist/image \
  depth:=/newton/wrist/depth \
  camera_info:=/newton/wrist/camera_info
```

Wait until both `pose_tracker` and `segmenter` print `ready`.

### Terminal B — Newton grasp

```bash
cd /home/lnln/sim/newton_h1_2_scene
source .pixi/envs/default/setup.bash
source ros_ws/install/setup.bash
export PATH="$PWD/.pixi/envs/default/bin:$PATH"
export ROS_DOMAIN_ID=25
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

python -m experiments.newton_grasp \
  run.headless=false run.render_sensors=true run.seconds=100 \
  task.randomize_object=false \
  task.initialize_at_target_source=vision \
  perception.pose_tracker.enabled=true
```

`task.randomize_object=false` is the reproducible, already-successful
demonstration. Once that works, remove that override to use randomized object
placements. The initial red-object detector supplies one 2-D SAM2 prompt;
the controller uses only the resulting FoundationPose 6-D pose.

For floating-base standing grasps, add `--config-name standing_grasp` after
`experiments.newton_grasp`. The bundled `h1_2_policy_8287_nominal` controls
the 12 leg joints at 50 Hz using 339-dimensional observations. Automatic
base repositioning is disabled by default (`task.base_reposition.enabled=false`),
so the policy receives zero velocity commands. If repositioning is enabled,
the host generates velocity commands from pelvis position and velocity errors.
Candidate preflight uses the measured pelvis pose and observed block pose;
incremental arm IK tracks world-frame goals as the floating base moves.
The standing preset writes to `outputs/standing_grasp`. Model details and
validation scope are documented in [the run guide](run_standing_grasp.txt).

### Terminal C — live monitor

```bash
cd /home/lnln/sim/newton_h1_2_scene
source .pixi/envs/default/setup.bash
source ros_ws/install/setup.bash
export PATH="$PWD/.pixi/envs/default/bin:$PATH"
export ROS_DOMAIN_ID=25
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

ros2 node list
ros2 topic hz /pose_tracker/object_poses
# Stop after a few messages with Ctrl-C:
ros2 topic echo /pose_tracker/object_poses
```

During a healthy run, terminal A logs `block taught...`, then pose messages
appear on `/pose_tracker/object_poses`; terminal B prints `calibrated RGB-D
object pose:` before beginning the grasp stages.

## Visualisation

For the Newton/MuJoCo live window, change just one argument in terminal B:

```bash
run.headless=false
```

The window is the most useful visualisation: it shows the wrist-camera
observation movement, approach, closing, and lift. `run.render_sensors=true`
also saves sensor/render artefacts under `outputs/grasp/`; the final structured
result is `outputs/grasp/last_run.json` and includes success, lift height,
the FoundationPose planning pose, and all controller stages.

For a lightweight live ROS view, `ros2 topic echo /pose_tracker/object_poses`
shows the tracked ID, confidence/trust and pose; `ros2 topic hz` shows its
rate. The image topics are `/newton/wrist/image` and
`/newton/wrist/depth` if an image viewer is installed later.

## Visual localization and cuboid symmetry

The runtime does not reuse the environment's legacy RGB-D observation when
the ROS wrapper is enabled. Each accepted tracker observation identifies its
source as `foundationpose`; `last_run.json` stores
`planning_observation_source` and `localization_initial_position_error_m`.
The latter compares against the initial simulator position for evaluation
only; it is never fed back into the grasp planner.

For the current homogeneous box resting on the table,
`upright_symmetric_cuboid=true` chooses an upward-Z representative when the
tracker returns a geometrically equivalent 180-degree flip. The optional
`reject_non_upright` guard defaults to false: an observed 90-degree pose can
be a real object tipped by contact. Only enable that guard if the object is
known to be upright; then three distinct rejected frames trigger reset and
reacquisition, at most twice per episode. The symmetry conversion assumes
opposite faces are indistinguishable: disable it for different objects.

The default observation-camera target is now 1.50 m high. In a matched
10-sample small-region comparison the previous 1.35 m target moved two
objects by more than 5 mm, whereas the 1.50 m target moved none. This does
not guarantee collision-free viewing for all possible placements.

`localization_initial_position_error_m` measures the difference from the
object's **initial** position; it is not an estimator error if the robot moved
the object. `object_motion_during_observation_m` and
`localization_position_error_at_acceptance_m` help distinguish those cases.
For exact matching, pose-only `+task.pose_debug=true` stores RGB, depth,
estimated pose and simulator truth for the same image timestamp; that truth
is recorded for evaluation only and is never supplied to the estimator.

To test a smaller placement range without changing the default configuration,
add the Hydra override `task.object_xy_region.radii=[0.05,0.045]` and quote
it in the shell. A historical 10-episode diagnostic used that range and seed 2026. It
ran before the tilt-rejection guard was added and should not be interpreted
as the success rate of the final guard-enabled configuration.

## How the two sides communicate

```text
Newton wrist camera
  ├─ /newton/wrist/image       (RGB8)
  ├─ /newton/wrist/depth       (32FC1 metres)
  └─ /newton/wrist/camera_info
                  │ ROS 2 DDS / Cyclone DDS
                  ▼
FoundationPose + SAM2 (terminal A)
  ◄── AddObject + Prompt services (mesh and first SAM2 prompt)
  └─ /pose_tracker/object_poses  (TrackedObjectArray)
                  │ ROS 2 DDS / Cyclone DDS
                  ▼
Newton PoseTrackerBridge (terminal B)
  └─ stamped camera-pose lookup + optical-to-MuJoCo transform
                  ▼
Newton grasp controller → approach → close → lift
```

The bridge registers `assets/foundationpose/grasp_block.obj` with the tracker
automatically. It matches an incoming pose to the saved MuJoCo wrist pose for
exactly the same image timestamp, so the pose is transformed from the ROS
optical camera frame into the simulator world frame before planning.

## Process and GPU checks

Run either command in a separate terminal:

```bash
ps -eo pid,stat,etime,%cpu,%mem,cmd | \
  grep -E '[p]ose_tracker|[s]egmenter|[n]ewton_grasp'
nvidia-smi
```

`pose_tracker` and `segmenter` should remain while terminal A is open;
`newton_grasp` exists only for the episode. Stop a foreground program with
`Ctrl-C` in its own terminal. If a terminal was closed unexpectedly, first
identify its exact PID with the command above, then use `kill PID` — avoid a
broad `pkill` because it can terminate unrelated work.

## Reinstall only when source/dependencies change

Normal launches above do not download or install anything. If the project
files change, use the provided setup scripts instead of a raw exact `uv sync`:

```bash
cd /home/lnln/pose_tracker_ros2
./scripts/setup_foundationpose_humble_cp312.sh

cd /home/lnln/sim/newton_h1_2_scene
./scripts/setup_newton_ros_humble.sh
```

Those scripts preserve the ROS packages in the Pixi prefixes. A raw
`uv sync --locked --no-editable` targeting either `.pixi/envs/default` can
remove Conda-installed ROS files and should not be used here.
