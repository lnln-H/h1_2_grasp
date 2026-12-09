"""Record stationary ROS 2 image/CameraInfo/TF pairs for scripts.calibration.hand_eye."""

import argparse
import json
import select
import sys
import time
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from h1_2_wbc.perception.hand_eye import Checkerboard, observe_board, validate_transform


def image_array(message):
    """Decode common uncompressed 8-bit sensor_msgs/Image formats, including row padding."""
    channels = {"mono8": 1, "rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4}
    if message.encoding not in channels:
        raise ValueError(f"Unsupported encoding {message.encoding}; use an uncompressed 8-bit RGB/mono topic")
    count = channels[message.encoding]
    if (message.height <= 0 or message.width <= 0 or message.step < message.width * count
            or len(message.data) != message.height * message.step):
        raise ValueError("Invalid image dimensions, step or data length")
    rows = np.frombuffer(message.data, dtype=np.uint8).reshape(message.height, message.step)
    image = rows[:, :message.width * count].reshape(message.height, message.width, count)
    if count == 1:
        return image[:, :, 0].copy()
    conversions = {"rgb8": cv2.COLOR_RGB2BGR, "rgba8": cv2.COLOR_RGBA2BGR, "bgra8": cv2.COLOR_BGRA2BGR}
    if message.encoding == "bgr8":
        return image.copy()
    return cv2.cvtColor(image, conversions[message.encoding])


def camera_parameters(info, image, rectified):
    if (info.width, info.height) != (image.width, image.height):
        raise ValueError("CameraInfo resolution differs from the image")
    if not info.header.frame_id or info.header.frame_id != image.header.frame_id:
        raise ValueError("Image and CameraInfo need the same nonempty optical frame_id")
    if info.binning_x > 1 or info.binning_y > 1 or info.roi.width or info.roi.height:
        raise ValueError("This recorder requires a full-resolution stream without binning/ROI")
    if rectified:
        intrinsics = np.asarray(info.p, dtype=float).reshape(3, 4)[:, :3]
        distortion = np.zeros(5)
        if not np.allclose(info.r, np.eye(3).ravel()):
            raise ValueError("Rectified stream rotates the optical axes; use a raw stream for this recorder")
    else:
        if info.distortion_model != "plumb_bob":
            raise ValueError("Use a plumb_bob raw stream, or an axis-preserving rectified pinhole stream")
        intrinsics = np.asarray(info.k, dtype=float).reshape(3, 3)
        distortion = np.asarray(info.d, dtype=float)
        if len(distortion) not in (0, 4, 5):
            raise ValueError("Unexpected plumb_bob distortion coefficients")
    if (not np.isfinite(intrinsics).all() or not np.isfinite(distortion).all()
            or min(intrinsics[0, 0], intrinsics[1, 1]) <= 0
            or not np.allclose(intrinsics[2], [0, 0, 1])):
        raise ValueError("CameraInfo contains invalid or uncalibrated pinhole intrinsics")
    return {
        "image_size": [image.width, image.height],
        "camera_matrix": intrinsics.tolist(),
        "dist_coeffs": distortion.tolist(),
        "optical_frame": image.header.frame_id,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--image-topic", required=True)
    parser.add_argument("--camera-info-topic", required=True)
    parser.add_argument("--base-frame", required=True)
    parser.add_argument("--hand-frame", required=True)
    parser.add_argument("--output", type=Path, required=True, help="New, empty session directory")
    parser.add_argument("--square-size-m", type=float, default=0.015, help="DFvision Q12-200-15 square side in metres")
    parser.add_argument("--max-rms-px", type=float, default=1.5)
    parser.add_argument("--rectified", action="store_true", help="Use P and zero distortion for rectified images")
    parser.add_argument("--preview", action="store_true", help="Show RGB preview on the recording computer")
    parser.add_argument("--service-control", action="store_true", help="Control capture/finish with ROS services and preview keys")
    parser.add_argument("--pose-time-source", choices=("image_stamp_tf", "lowstate_receipt_time"),
                        default="image_stamp_tf", help="Record how the robot TF was timestamped")
    parser.add_argument("--tf-query-time", choices=("image_stamp", "image_receipt"), default="image_stamp",
                        help="Use camera stamp, or local image receipt time for stationary unsynchronized clocks")
    args, ros_args = parser.parse_known_args()
    if not np.isfinite(args.max_rms_px) or args.max_rms_px <= 0:
        parser.error("--max-rms-px must be finite and positive")
    try:
        board = Checkerboard(square_size_m=args.square_size_m)
    except ValueError as error:
        parser.error(str(error))
    if args.base_frame == args.hand_frame:
        parser.error("Base and hand frames must differ")
    if args.output.exists() and any(args.output.iterdir()):
        parser.error("Output must be an empty directory. Use a new directory for each session")

    import rclpy
    from rclpy.duration import Duration
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image
    from std_srvs.srv import Trigger
    from tf2_ros import Buffer, TransformException, TransformListener

    class Recorder(Node):
        def __init__(self):
            super().__init__("hand_eye_recorder")
            self.info = None
            self.armed = False
            self.pending = None
            self.dataset = None
            self.buffer = Buffer(cache_time=Duration(seconds=30))
            self.listener = TransformListener(self.buffer, self)
            self.info_sub = self.create_subscription(
                CameraInfo, args.camera_info_topic, self.on_info, qos_profile_sensor_data)
            self.image_sub = self.create_subscription(Image, args.image_topic, self.on_image, qos_profile_sensor_data)
            self.timer = self.create_timer(0.05, self.process_pending)
            self.last_stamp = None
            self.preview_at = 0.0
            self.finished = False
            if args.service_control:
                self.capture_service = self.create_service(Trigger, 'hand_eye/capture', self.capture_request)
                self.finish_service = self.create_service(Trigger, 'hand_eye/finish', self.finish_request)

        def arm_capture(self):
            if self.armed or self.pending is not None:
                return False
            self.armed = True
            print("Waiting for next image. Hold still until Saved appears.", flush=True)
            return True

        def capture_request(self, request, response):
            response.success = self.arm_capture()
            response.message = "Waiting for image" if response.success else "Capture already pending"
            return response

        def finish_request(self, request, response):
            if self.armed or self.pending is not None:
                response.success = False
                response.message = "Wait for pending capture to finish"
            else:
                self.finished = True
                response.success = True
                response.message = "Recording finished"
            return response

        def on_info(self, message):
            self.info = message

        def on_image(self, message):
            received_at = self.get_clock().now().to_msg()
            received_monotonic = time.monotonic()
            if args.preview and time.monotonic() - self.preview_at > 0.2:
                self.preview_at = time.monotonic()
                try:
                    cv2.imshow("Hand-eye RGB: keep all 12 x 9 squares visible", image_array(message))
                    key = cv2.waitKey(1) & 0xff
                    if args.service_control and key in (ord('s'), ord('S')):
                        self.arm_capture()
                    elif args.service_control and key in (ord('q'), ord('Q')):
                        if self.armed or self.pending is not None:
                            print("Wait for pending capture to finish before quitting.", flush=True)
                        else:
                            self.finished = True
                except (ValueError, cv2.error) as error:
                    self.get_logger().error(str(error))
            if self.armed and self.pending is None:
                self.armed = False
                self.pending = (message, self.info, received_monotonic, received_at)

        def process_pending(self):
            if self.pending is None:
                return
            image, info, started, received_at = self.pending
            try:
                if info is None:
                    raise ValueError("No CameraInfo received yet; wait and press Enter again")
                stamp = (image.header.stamp.sec, image.header.stamp.nanosec)
                if stamp == (0, 0) or stamp == self.last_stamp:
                    raise ValueError("Image timestamp is zero or repeats the last saved frame")
                parameters = camera_parameters(info, image, args.rectified)
                query_stamp = received_at if args.tf_query_time == "image_receipt" else image.header.stamp
                measured = self.buffer.lookup_transform(
                    args.base_frame, args.hand_frame, Time.from_msg(query_stamp))
                position, quaternion = measured.transform.translation, measured.transform.rotation
                rotation = Rotation.from_quat([quaternion.x, quaternion.y, quaternion.z, quaternion.w])
                matrix = np.eye(4)
                matrix[:3, :3] = rotation.as_matrix()
                matrix[:3, 3] = [position.x, position.y, position.z]
                validate_transform(matrix)
                pixels = image_array(image)
                observation = observe_board(
                    pixels, board, np.asarray(parameters["camera_matrix"]), np.asarray(parameters["dist_coeffs"]))
                if observation is None:
                    raise ValueError("Need all 11 x 8 inner corners and a clear black outer corner. "
                                     "Keep the entire checkerboard in view, then press Enter again")
                if observation[1] > args.max_rms_px:
                    raise ValueError(f"Reprojection RMS {observation[1]:.3f} px exceeds {args.max_rms_px:.3f} px")
                self.save(image, parameters, matrix, pixels, received_at, query_stamp)
                self.last_stamp = stamp
            except TransformException as error:
                if time.monotonic() - started < 3:
                    return
                self.get_logger().error(f"No TF at selected query time ({args.tf_query_time}). Check frame names and clocks. {error}")
            except (ValueError, OSError, cv2.error) as error:
                self.get_logger().error(str(error))
            self.pending = None

        def save(self, image, parameters, matrix, pixels, received_at, query_stamp):
            if self.dataset is None:
                self.dataset = {
                    "base_frame": args.base_frame,
                    "hand_frame": args.hand_frame,
                    "board": board.definition(),
                    "pose_time_source": args.pose_time_source,
                    "tf_query_time": args.tf_query_time,
                    **parameters,
                    "frames": [],
                }
            if any(self.dataset[key] != value for key, value in parameters.items()):
                raise ValueError("Camera parameters changed during this session. Start a new session")
            relative = Path("images") / f"{len(self.dataset['frames']):03}.png"
            args.output.mkdir(parents=True, exist_ok=True)
            (args.output / "images").mkdir(exist_ok=True)
            if not cv2.imwrite(str(args.output / relative), pixels):
                raise OSError("Failed to save image")
            row = {
                "image": relative.as_posix(),
                "stamp": {"sec": image.header.stamp.sec, "nanosec": image.header.stamp.nanosec},
                "image_receipt_stamp": {"sec": received_at.sec, "nanosec": received_at.nanosec},
                "tf_query_stamp": {"sec": query_stamp.sec, "nanosec": query_stamp.nanosec},
                "T_base_hand": matrix.tolist(),
            }
            candidate = {**self.dataset, "frames": [*self.dataset["frames"], row]}
            temporary = args.output / "dataset.json.tmp"
            temporary.write_text(json.dumps(candidate, indent=2, allow_nan=False) + "\n", encoding="utf-8")
            temporary.replace(args.output / "dataset.json")
            self.dataset = candidate
            print(f"Saved {relative}, total {len(candidate['frames'])}. Move, settle, then Enter.", flush=True)

    rclpy.init(args=ros_args)
    node = Recorder()
    if args.service_control:
        print("Keep base and board fixed. In preview press S to capture, Q to finish; or call /hand_eye/capture and /hand_eye/finish.", flush=True)
    else:
        print("DFvision Q12-200-15: 12 x 9 squares, 11 x 8 inner corners. Keep base and board fixed. At each stationary arm pose press Enter. Type q then Enter to finish.", flush=True)
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.05)
            if not args.service_control and select.select([sys.stdin], [], [], 0)[0]:
                command = sys.stdin.readline()
                if not command or command.strip().lower() == "q":
                    break
                if node.armed or node.pending is not None:
                    print("Waiting for the requested image/TF pair.", flush=True)
                else:
                    node.arm_capture()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if args.preview:
            cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
