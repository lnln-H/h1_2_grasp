"""Optional ROS 2 transport. Imported only for live mode; subscriptions only."""
import sys
import time
from threading import Lock, Thread
from contextlib import nullcontext
import rclpy
from rclpy.node import Node

from .pointcloud import cloud_xyz
from .telemetry import unitree_body, named_body


class DashboardNode(Node):
    def __init__(self, dashboard, profile):
        super().__init__('h1_2_observation_dashboard', start_parameter_services=False, enable_rosout=False)
        self.dashboard = dashboard
        self.profile = profile
        self.pending = {}
        self.data_lock = Lock()
        self.subscriptions_ = []
        self.foundation_view = None
        if profile.settings['foundation_pose']['enabled']:
            try:
                from pose_tracker_msgs.msg import TrackedObjectArray
                from .foundation_pose import FoundationPoseView
                self.foundation_view = FoundationPoseView(dashboard, profile)
                self.subscribe(profile.settings['foundation_pose']['topic'], TrackedObjectArray, 'foundation_pose')
                from geometry_msgs.msg import PoseArray
                from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
                def observe(msg):
                    with self.data_lock:
                        self.pending['observe_pose'] = msg
                self.subscriptions_.append(self.create_subscription(
                    PoseArray, '/h1_2/grasp/observe_object_pose', observe,
                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                               reliability=ReliabilityPolicy.RELIABLE)))
                self.foundation_view.show_status('# FoundationPose\n\n等待跟踪结果。')
            except (ImportError, OSError, ValueError, KeyError) as error:
                print(f'FoundationPose display unavailable: {error}', file=sys.stderr)
                self.foundation_view = None
        source = profile.settings['source']
        if source['type'] == 'unitree':
            try:
                from unitree_hg.msg import LowState
            except ImportError as exc:
                raise RuntimeError('Unitree live mode requires built/sourced unitree_hg messages. Offline demo does not need ROS; standard JointState mode does not need Unitree body messages.') from exc
            body_type = LowState
        else:
            from sensor_msgs.msg import JointState
            body_type = JointState
        self.subscribe(source['state_topic'], body_type, 'body')
        if source['hand_topic']:
            try:
                from unitree_go.msg import MotorStates
            except ImportError as exc:
                raise RuntimeError('Inspire feedback requires unitree_go messages; set source.hand_topic: null to disable this optional stream.') from exc
            self.subscribe(source['hand_topic'], MotorStates, 'hands')
        from .spatial_ros import attach
        attach(self, dashboard, profile)
        # Camera subscriptions are managed on demand by image_gallery.
        from .client_observer import attach
        attach(self, profile)

    def subscribe(self, topic, msg_type, stream):
        def receive(msg):
            with self.data_lock:
                self.pending[stream] = msg
                if stream == 'body' and self.foundation_view is not None:
                    try:
                        decode = unitree_body if self.profile.settings['source']['type'] == 'unitree' else named_body
                        self.foundation_view.add_body(self.get_clock().now().nanoseconds * 1e-9,
                                                      decode(msg, self.profile.joints)[0])
                    except (ValueError, TypeError):
                        pass
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        self.subscriptions_.append(self.create_subscription(
            msg_type, topic, receive,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)))

    def render_pending(self):
        with self.data_lock:
            pending, self.pending = self.pending, {}
            body_history = tuple(self.foundation_view.history) if self.foundation_view is not None else ()
        self.client_pending = {}
        for stream, msg in pending.items():
            if stream in ('body_target', 'hand_target'):
                self.client_pending[stream] = msg
                continue
            try:
                if stream == 'body':
                    decode = unitree_body if self.profile.settings['source']['type'] == 'unitree' else named_body
                    self.dashboard.body(*decode(msg, self.profile.joints))
                    if self.profile.settings['source']['type'] == 'unitree' and self.profile.settings['attitude']['enabled']:
                        from .attitude import unitree_attitude
                        try:
                            self.dashboard.attitude(*unitree_attitude(msg))
                            self.dashboard.errors.pop('imu', None)
                        except (ValueError, TypeError) as exc:
                            self.dashboard.errors['imu'] = str(exc)
                elif stream == 'foundation_pose':
                    self.foundation_view.receive(msg, body_history)
                elif stream == 'observe_pose':
                    self.foundation_view.receive_observe(msg)
                elif stream.startswith('depth_cloud_closed_'):
                    from .hand_depth import clear_cloud
                    clear_cloud(self.dashboard, stream.rsplit('_', 1)[1])
                elif stream.startswith('depth_cloud_waiting_'):
                    self.dashboard.errors[stream.rsplit('_', 1)[1] + '_depth_cloud'] = msg
                elif stream.startswith('depth_cloud_'):
                    from .hand_depth import render_cloud
                    side = stream.rsplit('_', 1)[1]
                    try:
                        render_cloud(self.dashboard, self.profile, side, msg)
                    except (ValueError, TypeError, KeyError, OSError) as error:
                        self.dashboard.errors[side + '_depth_cloud'] = str(error)
                elif stream == 'lidar':
                    if self.dashboard.due('lidar_decode', self.profile.settings['runtime']['lidar_hz']):
                        self.dashboard.cloud(cloud_xyz(msg), msg.header.frame_id)
                elif stream.startswith('camera_'):
                    _, side, kind = stream.split('_')
                    from .head_camera_ros import decode_rgb, decode_depth
                    pixels = decode_rgb(msg) if kind == 'rgb' else decode_depth(msg)
                    self.dashboard.hand_camera_frame(side, kind, pixels)
                    self.dashboard.errors.pop(stream, None)
                elif stream == 'head_rgb':
                    self.dashboard.head_rgb(msg)
                    self.dashboard.errors.pop('head_video', None)
                elif stream == 'head_video_error':
                    self.dashboard.errors['head_video'] = msg
                elif stream == 'gallery_head_depth_closed':
                    # Remove the last point cloud when its only viewer closes.
                    import rerun as rr
                    self.dashboard.errors.pop('head_camera', None)
                    if self.dashboard.sensors is not None:
                        self.dashboard.sensors.latest.pop('head_depth', None)
                        self.dashboard.sensors.dirty.discard('head_depth')
                    rr.log('robot/sensors/head_depth', rr.Clear(recursive=True))
                elif stream == 'gallery_lidar_closed':
                    import rerun as rr
                    self.dashboard.last.pop('lidar', None)
                    self.dashboard.lidar_points = self.dashboard.lidar_display_points = 0
                    self.dashboard.lidar_frame = None
                    if self.dashboard.sensors is not None:
                        self.dashboard.sensors.latest.pop('lidar', None)
                        self.dashboard.sensors.dirty.discard('lidar')
                    rr.log('robot/sensors/lidar', rr.Clear(recursive=True))
                    rr.log('lidar_raw/points', rr.Clear(recursive=True))
                else:
                    self.dashboard.hands([m.q for m in msg.states])
            except (ValueError, TypeError, BufferError) as exc:
                self.dashboard.errors[stream] = str(exc)
                print(f'Rejected {stream}: {exc}', file=sys.stderr)
        from .spatial_ros import drain
        drain(self, self.dashboard, self.profile)
        from .head_camera_ros import drain as drain_head
        drain_head(self, self.dashboard, self.profile)
        from .client_observer import drain as drain_client
        drain_client(self, self.dashboard, self.profile)
        if self.foundation_view is not None:
            self.foundation_view.expire()


def run(dashboard, profile, ros_args, image_port=9091):
    node = None
    worker = None
    gallery = None
    failures = []
    rclpy.init(args=ros_args)
    try:
        node = DashboardNode(dashboard, profile)
        from .image_gallery import Gallery
        gallery = Gallery(node, profile, image_port)
        dashboard.image_gallery_url = f'http://127.0.0.1:{image_port}/'
        print(f'图像选择页面：http://127.0.0.1:{image_port}/ （仅勾选时订阅）', flush=True)
        def receive():
            try:
                rclpy.spin(node)
            except rclpy.executors.ExternalShutdownException:
                pass
            except Exception as exc:
                # Signal-driven shutdown may invalidate the wait set before spin returns.
                if rclpy.ok():
                    failures.append(exc)
        # DDS reception continues replacing latest samples even when Rerun applies backpressure.
        worker = Thread(target=receive, name='h1-2-read-only-dds', daemon=True)
        worker.start()
        interval = 1 / profile.settings['runtime']['hz']
        next_status = 0
        while rclpy.ok() and not failures:
            started = time.monotonic()
            batch = getattr(getattr(dashboard, 'spatial', None), 'batch', nullcontext)
            with batch():
                node.render_pending()
            if started >= next_status:
                dashboard.status()
                next_status = started + 1
            time.sleep(max(0, interval - (time.monotonic() - started)))
        if failures:
            raise failures[0]
    finally:
        if gallery is not None:
            gallery.close()
        rclpy.try_shutdown()
        if worker is not None:
            worker.join(timeout=3)
        if node is not None:
            node.destroy_node()
