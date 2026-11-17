"""Optional cuRobo V2 endpoint solver for the H1-2 grasp preflight."""

import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from h1_2_wbc.paths import ASSET_DIR


BASE_LINK = "torso_link"
TOOL_LINK = "right_base_link"


def right_arm_urdf(joint_names, lower, upper):
    """Extract the torso-to-hand chain from the same URDF used by the scene."""
    source = ET.parse(ASSET_DIR / "h1_2/h1_2_with_FTP_hand.urdf").getroot()
    parents = {joint.find("child").get("link"): joint for joint in source.findall("joint")}
    arm = ET.Element("robot", name="h1_2_right_arm")
    chain = []
    link = TOOL_LINK
    while link != BASE_LINK:
        joint = parents[link]
        chain.append(joint)
        link = joint.find("parent").get("link")
    limits = dict(zip(joint_names, zip(lower, upper)))
    chain_names = {joint.get("name") for joint in chain if joint.get("type") != "fixed"}
    if chain_names != limits.keys():
        raise ValueError("H1-2 URDF arm joints differ from the MuJoCo arm joints")
    ET.SubElement(arm, "link", name=BASE_LINK)
    for joint in reversed(chain):
        name = joint.get("name")
        if name in limits:
            lo, hi = limits[name]
            joint.find("limit").attrib.update(lower=str(lo), upper=str(hi))
        ET.SubElement(arm, "link", name=joint.find("child").get("link"))
        arm.append(joint)
    return ET.ElementTree(arm)


def tool_goals_in_torso(data, positions, rotation):
    """Convert world-frame grasp-site targets into cuRobo's hand-link poses."""
    torso, hand, site = data.body(BASE_LINK), data.body(TOOL_LINK), data.site("grasp_site")
    world_from_torso = torso.xmat.reshape(3, 3)
    world_from_hand = hand.xmat.reshape(3, 3)
    hand_from_site = world_from_hand.T @ site.xmat.reshape(3, 3)
    site_offset = world_from_hand.T @ (site.xpos - hand.xpos)
    desired_hand_rotation = rotation @ hand_from_site.T
    desired_hand_positions = positions - desired_hand_rotation @ site_offset
    local_positions = (desired_hand_positions - torso.xpos) @ world_from_torso
    xyzw = Rotation.from_matrix(world_from_torso.T @ desired_hand_rotation).as_quat()
    return local_positions, np.broadcast_to(xyzw[[3, 0, 1, 2]], (len(positions), 4)).copy()


class CuroboGraspIK:
    """Solve approach and grasp endpoints together on the GPU."""

    def __init__(self, arm_ik, task_config):
        try:
            import torch
        except ImportError as error:
            raise RuntimeError("cuRobo preflight requires cuRobo v0.9.0 and CUDA PyTorch") from error
        if not torch.cuda.is_available():
            raise RuntimeError("cuRobo preflight requires an NVIDIA GPU visible to CUDA PyTorch")
        try:
            from curobo.inverse_kinematics import InverseKinematics, InverseKinematicsCfg
            from curobo.types import GoalToolPose, JointState, Pose
        except ImportError as error:
            raise RuntimeError("Install cuRobo v0.9.0 in the grasp Python environment") from error
        try:
            torch.zeros(1, device="cuda").item()
        except RuntimeError as error:
            raise RuntimeError(
                f"PyTorch {torch.__version__} could not run a CUDA kernel on "
                f"{torch.cuda.get_device_name()}. Install a PyTorch build that supports this GPU."
            ) from error

        self.arm_ik = arm_ik
        self.torch = torch
        self.Pose, self.GoalToolPose, self.JointState = Pose, GoalToolPose, JointState
        model = arm_ik.model
        self.data = mujoco.MjData(model)
        self.names = [model.joint(joint_id).name for joint_id in arm_ik.joint_ids]
        limits = model.jnt_range[arm_ik.joint_ids]
        margin = arm_ik.settings.joint_margin
        self.lower, self.upper = limits[:, 0] + margin, limits[:, 1] - margin
        nominal = np.clip(model.qpos0[arm_ik.qadr], self.lower, self.upper)
        with tempfile.TemporaryDirectory(prefix="h1-curobo-") as directory:
            urdf = Path(directory) / "right_arm.urdf"
            right_arm_urdf(self.names, self.lower, self.upper).write(urdf)
            robot = {
                "kinematics": {
                    "format_version": 2.0,
                    "urdf_path": str(urdf),
                    "base_link": BASE_LINK,
                    "tool_frames": [TOOL_LINK],
                    "cspace": {
                        "joint_names": self.names,
                        "default_joint_position": nominal.tolist(),
                        "cspace_distance_weight": [1.0] * len(self.names),
                        "null_space_weight": [1.0] * len(self.names),
                    },
                }
            }
            config = InverseKinematicsCfg.create(
                robot=robot,
                num_seeds=32,
                max_batch_size=2,
                position_tolerance=float(task_config.pose_selection_ik_position_tolerance),
                orientation_tolerance=float(np.deg2rad(task_config.pose_selection_ik_orientation_tolerance_deg)),
                self_collision_check=False,
                load_collision_spheres=False,
            )
            self.solver = InverseKinematics(config)
        self.solver_order = [self.names.index(name) for name in self.solver.joint_names]
        if sorted(self.solver_order) != list(range(len(self.names))):
            raise RuntimeError("Unexpected cuRobo right-arm joint mapping")

    def solve(self, qpos, positions, rotation, *, return_seeds=1):
        """Return valid ranked joint solutions for each target, in scene joint order."""
        if not isinstance(return_seeds, int) or not 1 <= return_seeds <= 32:
            raise ValueError("task.curobo_return_seeds must be an integer from 1 to 32")
        self.data.qpos[:] = qpos
        mujoco.mj_kinematics(self.arm_ik.model, self.data)
        local_positions, quaternions = tool_goals_in_torso(self.data, positions, rotation)
        device = self.solver.device_cfg.device
        dtype = self.torch.float32
        pose = self.Pose(
            position=self.torch.as_tensor(local_positions, device=device, dtype=dtype),
            quaternion=self.torch.as_tensor(quaternions, device=device, dtype=dtype),
        )
        goal = self.GoalToolPose.from_poses({TOOL_LINK: pose}, num_goalset=1)
        current = qpos[self.arm_ik.qadr][self.solver_order]
        seed = self.torch.as_tensor(
            np.tile(current, (len(positions), 1, 1)), device=device, dtype=dtype
        )
        state = self.JointState.from_position(seed[:, 0], joint_names=self.solver.joint_names)
        result = self.solver.solve_pose(goal, current_state=state, seed_config=seed, return_seeds=return_seeds)
        success = result.success.detach().cpu().numpy().reshape(len(positions), return_seeds)
        solution = result.js_solution
        values = solution.position.detach().cpu().numpy().reshape(len(positions), return_seeds, -1)
        values = values[..., [solution.joint_names.index(name) for name in self.names]]
        valid = (
            success
            & np.isfinite(values).all(axis=-1)
            & (values >= self.lower - 1e-6).all(axis=-1)
            & (values <= self.upper + 1e-6).all(axis=-1)
        )
        return [np.clip(row[mask], self.lower, self.upper) for row, mask in zip(values, valid)]


class CuroboWorker:
    """Use an existing CUDA Python from a ROS environment with another Python ABI."""

    def __init__(self, python, scene_path, arm_ik, task_config):
        self.python = str(Path(python).expanduser())
        self.setup = {
            "scene_path": scene_path,
            "joint_names": [arm_ik.model.joint(j).name for j in arm_ik.joint_ids],
            "joint_margin": float(arm_ik.settings.joint_margin),
            "position_tolerance": float(task_config.pose_selection_ik_position_tolerance),
            "orientation_tolerance": float(task_config.pose_selection_ik_orientation_tolerance_deg),
        }
        self.process = None

    def _exchange(self, request):
        import json

        self.process.stdin.write(json.dumps(request, allow_nan=False) + "\n")
        self.process.stdin.flush()
        response = self.process.stdout.readline()
        if not response:
            raise RuntimeError(f"cuRobo worker closed its response stream ({self.python}); see worker stderr")
        return json.loads(response)

    def solve(self, qpos, positions, rotation, *, return_seeds=1):
        import os
        import subprocess

        if self.process is None:
            env = os.environ.copy()
            env["PYTHONPATH"] = str(Path(__file__).resolve().parents[2])
            self.process = subprocess.Popen(
                [self.python, "-u", "-m", "h1_2_wbc.kinematics.curobo_ik"],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, env=env,
            )
            self._exchange(self.setup)
        rows = self._exchange([qpos.tolist(), positions.tolist(), rotation.tolist(), return_seeds])
        return [np.asarray(row, dtype=float) for row in rows]

    def close(self):
        import subprocess

        if self.process is None:
            return
        self.process.stdin.close()
        try:
            self.process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        self.process.stdout.close()
        self.process = None


def _worker_main():
    import json
    import os
    import sys
    from types import SimpleNamespace

    # Reserve the protocol stream. Native CUDA and Python logs go to stderr.
    with os.fdopen(os.dup(sys.stdout.fileno()), "w", buffering=1) as reply:
        os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
        setup = json.loads(sys.stdin.readline())
        model = mujoco.MjModel.from_xml_path(setup["scene_path"])
        joint_ids = np.array([model.joint(name).id for name in setup["joint_names"]])
        arm = SimpleNamespace(
            model=model, joint_ids=joint_ids, qadr=model.jnt_qposadr[joint_ids],
            settings=SimpleNamespace(joint_margin=setup["joint_margin"]),
        )
        cfg = SimpleNamespace(
            pose_selection_ik_position_tolerance=setup["position_tolerance"],
            pose_selection_ik_orientation_tolerance_deg=setup["orientation_tolerance"],
        )
        solver = CuroboGraspIK(arm, cfg)
        print("null", file=reply, flush=True)
        for line in sys.stdin:
            qpos, positions, rotation, return_seeds = json.loads(line)
            results = solver.solve(np.array(qpos), np.array(positions), np.array(rotation), return_seeds=return_seeds)
            print(json.dumps([row.tolist() for row in results]), file=reply, flush=True)


if __name__ == "__main__":
    _worker_main()
