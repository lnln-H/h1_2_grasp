import numpy as np
from dataclasses import dataclass
from types import SimpleNamespace

from h1_2_wbc.perception.pose_tracker import CameraPose, PoseTrackerBridge, world_from_camera_pose, upright_cuboid_pose, rotation_from_xyzw
from h1_2_wbc.perception.pose_geometry import world_from_optical_pose


def test_optical_world_pose_does_not_flip_camera_axes():
    position, quaternion = world_from_optical_pose(
        [1., 2., 3.], np.eye(3), [.2, .3, .4], [0., 0., 0., 1.],
    )
    np.testing.assert_allclose(position, [1.2, 2.3, 3.4])
    np.testing.assert_allclose(quaternion, [1., 0., 0., 0.])


def test_calibrated_optical_fk_and_stamp_matched_object_pose():
    from pathlib import Path
    import json
    from omegaconf import OmegaConf
    from scipy.spatial.transform import Rotation

    root = Path(__file__).resolve().parents[1]
    settings = OmegaConf.load(root / 'config/perception/rgbd.yaml')
    assert not settings.pose_tracker.use_mujoco_camera_pose
    # Compare with the saved real calibration, not the converted camera config.
    result_path = root / 'outputs/hand_eye_real/session_01/result.json'
    if result_path.is_file():
        measured = json.loads(result_path.read_text())['T_hand_optical']
    else:
        q = settings.hand_eye_optical.quaternion_wxyz
        measured = np.eye(4)
        measured[:3, :3] = Rotation.from_quat([*q[1:], q[0]]).as_matrix()
        measured[:3, 3] = settings.hand_eye_optical.translation
    hand_transform = np.eye(4)
    hand_transform[:3, :3] = Rotation.from_euler('xyz', [.3, -.5, .8]).as_matrix()
    hand_transform[:3, 3] = [.2, -.4, 1.1]
    hand = SimpleNamespace(xpos=hand_transform[:3, 3].copy(), xmat=hand_transform[:3, :3].copy())
    bridge = object.__new__(PoseTrackerBridge)
    bridge.settings = settings
    bridge._mujoco_camera_id = None
    bridge.wrist_vision = SimpleNamespace(data=SimpleNamespace(body=lambda _: hand))
    p, r = bridge._camera_pose()
    expected = hand_transform @ measured
    np.testing.assert_allclose(p, expected[:3, 3], atol=1e-12)
    np.testing.assert_allclose(r, expected[:3, :3], atol=1e-12)
    bridge._camera_poses = {(1, 2): CameraPose(p.copy(), r.copy())}
    # Moving the hand after capture must not change this image's world pose.
    hand.xpos[:] += 1.
    bridge._prompted = True
    bridge.config = SimpleNamespace(object_id='block', upright_symmetric_cuboid=False)
    target = np.eye(4)
    target[:3, :3] = Rotation.from_euler('xyz', [-.2, .1, -.7]).as_matrix()
    target[:3, 3] = [.15, -.3, .9]
    optical_target = np.linalg.inv(expected) @ target
    q = Rotation.from_matrix(optical_target[:3, :3]).as_quat()
    position = SimpleNamespace(**dict(zip(('x', 'y', 'z'), optical_target[:3, 3])))
    orientation = SimpleNamespace(**dict(zip(('x', 'y', 'z', 'w'), q)))
    tracked = SimpleNamespace(id='block', trust=0, TRUST_OK=0, state='tracking',
                              decision='updated', score=1., visible=1.,
                              pose=SimpleNamespace(pose=SimpleNamespace(position=position, orientation=orientation)))
    message = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=2)), objects=[tracked])
    bridge._on_poses(message)
    np.testing.assert_allclose(bridge._latest['position'], target[:3, 3], atol=1e-12)
    w, x, y, z = bridge._latest['quaternion']
    np.testing.assert_allclose(rotation_from_xyzw([x, y, z, w]), target[:3, :3], atol=1e-12)


def test_ros_optical_pose_maps_to_mujoco_camera_basis():
    position, quaternion = world_from_camera_pose(
        camera_position=[1.0, 2.0, 3.0],
        camera_rotation=np.eye(3),
        position_ros=[0.2, 0.3, 0.4],
        orientation_xyzw=[0.0, 0.0, 0.0, 1.0],
    )
    # ROS optical: +x right, +y down, +z forward. MuJoCo: +x right, +y up, +z back.
    np.testing.assert_allclose(position, [1.2, 1.7, 2.6])
    np.testing.assert_allclose(np.abs(quaternion), [0.0, 1.0, 0.0, 0.0])


def test_cuboid_symmetry_flips_upside_down_representative_without_moving_yaw():
    # q = Rz(60°) Rx(180°): the same homogeneous box, with local Z down.
    q = upright_cuboid_pose([0.0, np.cos(np.pi / 6), np.sin(np.pi / 6), 0.0])
    rotation = rotation_from_xyzw([q[1], q[2], q[3], q[0]])
    np.testing.assert_allclose(rotation[:, 2], [0, 0, 1], atol=1e-12)
    np.testing.assert_allclose(np.arctan2(rotation[1, 0], rotation[0, 0]), np.pi / 3)


def test_sideways_pose_is_rejected_for_upright_block():
    class Logger:
        def warning(self, *args, **kwargs):
            pass

    bridge = object.__new__(PoseTrackerBridge)
    bridge._prompted = True
    bridge.config = SimpleNamespace(object_id='block', upright_symmetric_cuboid=True, reject_non_upright=True, upright_max_tilt_deg=30)
    bridge.node = SimpleNamespace(get_logger=lambda: Logger())
    bridge._latest = {'source': 'old'}
    bridge._tilt_rejected_stamps = set()
    bridge._tilt_reacquisitions = 0
    bridge._camera_poses = {(1, 2): CameraPose(np.zeros(3), np.eye(3))}
    position = SimpleNamespace(x=0.0, y=0.0, z=1.0)
    # Identity world optical pose leaves this 90-degree object tilt unchanged.
    orientation = SimpleNamespace(x=np.sqrt(0.5), y=0.0, z=0.0, w=np.sqrt(0.5))
    tracked = SimpleNamespace(id='block', trust=0, TRUST_OK=0, pose=SimpleNamespace(pose=SimpleNamespace(position=position, orientation=orientation)))
    bridge._on_poses(SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=2)), objects=[tracked]))
    assert bridge._latest is None


def test_true_sideways_pose_is_not_suppressed_by_default():
    bridge = object.__new__(PoseTrackerBridge)
    bridge._prompted = True
    bridge.config = SimpleNamespace(object_id='block', upright_symmetric_cuboid=True)
    bridge._latest = None
    bridge._tilt_rejected_stamps = set()
    bridge._camera_poses = {(1, 2): CameraPose(np.zeros(3), np.eye(3))}
    position = SimpleNamespace(x=0.0, y=0.0, z=1.0)
    orientation = SimpleNamespace(x=np.sqrt(0.5), y=0.0, z=0.0, w=np.sqrt(0.5))
    tracked = SimpleNamespace(id='block', trust=0, TRUST_OK=0, state='tracking', decision='updated', score=1., visible=1., pose=SimpleNamespace(pose=SimpleNamespace(position=position, orientation=orientation)))
    bridge._on_poses(SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=2)), objects=[tracked]))
    assert bridge._latest['source'] == 'foundationpose'
    w, x, y, z = bridge._latest['quaternion']
    assert abs(1 - 2 * (x*x + y*y)) < 1e-10


def test_sideways_reacquire_requires_three_distinct_frame_stamps():
    class Logger:
        def warning(self, *args, **kwargs):
            pass

    bridge = object.__new__(PoseTrackerBridge)
    bridge._prompted = True
    bridge.config = SimpleNamespace(object_id='block', upright_symmetric_cuboid=True, reject_non_upright=True, upright_max_tilt_deg=30)
    bridge.node = SimpleNamespace(get_logger=lambda: Logger())
    bridge._latest = None
    bridge._tilt_rejected_stamps = set()
    bridge._tilt_reacquisitions = 0
    bridge._camera_poses = {(1, i): CameraPose(np.zeros(3), np.eye(3)) for i in range(3)}
    calls = []
    bridge.reset = lambda **kwargs: calls.append(kwargs)
    position = SimpleNamespace(x=0.0, y=0.0, z=1.0)
    orientation = SimpleNamespace(x=np.sqrt(0.5), y=0.0, z=0.0, w=np.sqrt(0.5))
    tracked = SimpleNamespace(id='block', trust=0, TRUST_OK=0, pose=SimpleNamespace(pose=SimpleNamespace(position=position, orientation=orientation)))
    for stamp in (0, 0, 1):
        bridge._on_poses(SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=stamp)), objects=[tracked]))
    assert not calls
    bridge._on_poses(SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=2)), objects=[tracked]))
    assert calls == [{'reacquire': True}]


def test_reset_waits_for_inflight_registration_before_removing_object():
    class Future:
        def __init__(self):
            self.finished = False

        def done(self):
            return self.finished

    class Client:
        def __init__(self):
            self.calls = 0

        def service_is_ready(self):
            return True

        def call_async(self, request):
            self.calls += 1
            return Future()

    class Remove:
        class Request:
            pass

    class Config:
        object_id = 'block'

    bridge = object.__new__(PoseTrackerBridge)
    bridge._reset_in_progress = True
    bridge._add_future = Future()
    bridge._prompt_future = None
    bridge._remove_futures = []
    bridge._RemoveObject = Remove
    bridge.config = Config()
    bridge.reset_client = Client()
    assert not bridge._advance_reset()
    assert bridge.reset_client.calls == 0
    bridge._add_future.finished = True
    assert not bridge._advance_reset()
    assert bridge.reset_client.calls == 1


def test_runtime_does_not_reintroduce_legacy_observation_after_step(monkeypatch):
    from h1_2_wbc.runtime import workbench

    @dataclass
    class State:
        object_observation: object

    class Env:
        observation = {'source': 'legacy'}

        def step(self, action):
            return None, None, None, None, {'state': {'object_observation': self.observation}}

    class Task:
        finished = True

        def act(self, state):
            return None

    monkeypatch.setattr(workbench, 'WorkbenchState', State)
    sim = object.__new__(workbench.WorkbenchSimulation)
    sim.ros_wrapper = object()
    sim.env = Env()
    sim.task = Task()
    sim.state = State(None)
    sim._log_state = lambda: None
    sim._advance()
    assert sim.state.object_observation is None
    assert sim.env.observation is None


def test_prompt_box_uses_image_pixels_even_when_3d_pose_would_be_rejected():
    from h1_2_wbc.perception.wrist import WristVision

    vision = object.__new__(WristVision)
    vision.settings = SimpleNamespace(object=SimpleNamespace(
        hue_low=12, hue_high=170, min_saturation=125, min_value=70,
        depth_range=[0.025, 1.2], min_pixels=35, min_component_pixels=20,
        get=lambda key, default: 0,
    ))
    rgb = np.zeros((32, 32, 3), dtype=np.uint8)
    rgb[8:20, 5:25] = [255, 0, 0]
    depth = np.ones((32, 32), dtype=np.float32)
    assert vision.object_prompt_box(rgb, depth) == [5, 8, 24, 19]


def test_diagnostic_saves_stamp_matched_pose_and_images(tmp_path):
    import json
    bridge = object.__new__(PoseTrackerBridge)
    bridge._diagnostic_frames = {(1, 2): (np.zeros((32, 32, 3), np.uint8), np.ones((32, 32), np.float32), {'position': [0, 0, 0]})}
    bridge._camera_poses = {(1, 2): CameraPose(np.array([1., 2., 3.]), np.eye(3))}
    bridge.settings = SimpleNamespace(camera=SimpleNamespace(fx=20., fy=20., cx=16., cy=16.))
    bridge.wrist_vision = SimpleNamespace(model=SimpleNamespace(geom=lambda _: SimpleNamespace(size=np.array([.0375, .08, .035]))))
    obs = {'stamp_sec': 1, 'stamp_nanosec': 2, 'position_optical': [0., 0., 1.],
           'orientation_optical_xyzw': [0., 0., 0., 1.], 'position': np.zeros(3)}
    assert bridge.save_diagnostic(tmp_path, obs)
    metadata = json.loads((tmp_path / 'pose.json').read_text())
    assert metadata['camera_world_position'] == [1., 2., 3.]
    assert metadata['simulation_truth_at_capture']['position'] == [0, 0, 0]
    assert (tmp_path / 'rgb.png').is_file()
    assert (tmp_path / 'pose_overlay.png').is_file()
    np.testing.assert_array_equal(np.load(tmp_path / 'depth_m.npy'), np.ones((32, 32)))


def test_shape_experiment_meshes_match_the_declared_metres():
    from pathlib import Path
    root = Path(__file__).resolve().parents[1] / 'assets' / 'foundationpose'
    for name, expected in (
        ('grasp_block.obj', [0.075, 0.16, 0.07]),
        ('grasp_block_75x160x60.obj', [0.075, 0.16, 0.06]),
        ('grasp_block_75x160x50.obj', [0.075, 0.16, 0.05]),
    ):
        vertices = np.array([[float(x) for x in line.split()[1:4]]
                             for line in (root / name).read_text().splitlines() if line.startswith('v ')])
        np.testing.assert_allclose(np.ptp(vertices, axis=0), expected)
