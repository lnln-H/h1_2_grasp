"""FoundationPose rendering selects the camera named by the tracker frame."""
from types import SimpleNamespace as NS
import numpy as np
import pytest
from h1_2_viewer.foundation_pose import FoundationPoseView


@pytest.mark.parametrize('frame,link', [
    ('head_color_optical_frame', 'camera_link'),
    ('right_color_optical_frame', 'right_wrist_yaw_link'),
])
def test_render_uses_corresponding_camera_link(frame, link):
    called, rendered, statuses, cleared = [], [], [], []
    def tip(values, name, require_complete=False):
        called.append(name)
        return np.eye(4)
    spatial = NS(kinematics=NS(tip_matrix=tip), robot_frame='pelvis',
                 object_pose=lambda name, pose, size=None: rendered.append((name, pose)),
                 clear_object=cleared.append, log=lambda *args: None)
    view = FoundationPoseView.__new__(FoundationPoseView)
    view.dashboard = NS(spatial=spatial, due=lambda *args: True)
    view.profile = NS(joints=[])
    view.object_id = 'block'
    view.camera_frame = 'right_color_optical_frame'
    view.wrist_camera = np.eye(4)
    view.object_size = [1, 1, 1]
    view.stamp_offset = 0
    view.sync_tolerance = 1
    view.visible = set()
    view.meshes = NS(get=lambda object_id: (np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0]]), np.array([[0, 1, 2]])))
    view.show_status = statuses.append
    obj = NS(id='block', state='tracking', trust=1, TRUST_OK=1, held_frames=0,
             pose=NS(pose=NS(position=NS(x=0, y=0, z=1),
                             orientation=NS(x=0, y=0, z=0, w=1))))
    msg = NS(objects=[obj], header=NS(frame_id=frame, stamp=NS(sec=1, nanosec=0)))
    view.receive(msg, history=[(1, [])])
    assert link in called and rendered and frame in statuses[-1]
    if frame.startswith('head'):
        from scipy.spatial.transform import Rotation
        color = Rotation.from_quat([0.0006597930332645771, -0.00026204861933365464,
                                    0.004543691873550415, 0.99998939037323])
        expected = np.array([-0.00020862884412053972, 0.01491854153573513,
                             0.000011042822734452784]) + color.apply([1, 0, 0])
    else:
        expected = [0, 0, 1]
    np.testing.assert_allclose(rendered[0][1].position, expected, atol=1e-12)
    obj.id = 'silver_block'
    view.receive(msg, history=[(1, [])])
    assert rendered[-1][0] == 'foundation_silver_block'
    assert cleared == ['foundation_block']
    obj.state = 'holding'
    view.receive(msg, history=[(1, [])])
    assert cleared[-1] == 'foundation_silver_block'


def test_mesh_catalogue_loads_pc5_assets():
    from pathlib import Path
    from h1_2_viewer.object_meshes import ObjectMeshes
    meshes = ObjectMeshes(Path(__file__).resolve().parents[1])
    for name in ('block', 'silver_block'):
        vertices, faces = meshes.get(name)
        assert vertices.shape[1] == faces.shape[1] == 3
        assert len(vertices) and len(faces)
    with pytest.raises(ValueError, match='清单没有'):
        meshes.get('unknown')
