"""Draw the wrist cameras' field of view as a wireframe frustum in the viewer."""

import numpy as np


class CameraFrustumDisplay:
    """Log a frustum outline for each named camera on every rendered frame.

    The frustum is rebuilt from the camera's current world pose and intrinsics,
    so it follows the wrist as the arm moves. Nothing is added to the physics
    model: only viewer line geometry is generated.
    """

    NAME = "camera_frustums"
    # Four centre-to-corner rays, four image-plane edges, and one optical-axis
    # tick are emitted for every camera by _segments().
    SEGMENTS_PER_CAMERA = 9

    def __init__(self, config, model, data, names, depth=0.12):
        self.config = config
        self.model, self.data = model, data
        self.names = tuple(names)
        self.depth = float(depth)
        self.viewer = None
        self.wp = None
        self.segment_count = self.SEGMENTS_PER_CAMERA * len(self.names)

    def attach(self, viewer):
        """Prepare the line buffers once the GL viewer exists."""
        import warp as wp

        self.viewer, self.wp = viewer, wp

    def _corner_offsets(self, camera):
        """Return the four frustum corner offsets at `self.depth`, camera-local.

        MuJoCo's camera frame, measured on a minimal single-camera model by
        placing balls at known local offsets and reading back their pixels:

            -Z = view direction (out of the screen)
            +X = image right
            +Y = image up

        That is the standard OpenGL convention. A corner therefore maps to
        local (x, y, z) = (right, up, -depth); the view axis is -Z, NOT +X.
        Using +X as the optical axis points the frustum 90 deg away from what
        the camera actually renders, which is the mismatch this fixes.
        """
        # MjvCamera.fovy is a 1-element array, so flatten before the trig.
        aspect = self.config.perception.camera.width / self.config.perception.camera.height
        fovy = float(np.asarray(camera.fovy, dtype=float).reshape(-1)[0])
        half_up = np.tan(np.radians(fovy) / 2.0) * self.depth
        half_right = half_up * aspect
        d = self.depth
        return np.array(
            [
                [half_right, half_up, -d],      # top-right
                [-half_right, half_up, -d],     # top-left
                [-half_right, -half_up, -d],    # bottom-left
                [half_right, -half_up, -d],     # bottom-right
            ],
            dtype=float,
        )

    # Colour by camera name, not by enumeration index: env.camera_names is
    # ordered (left_wrist_camera, wrist_camera), so indexing would paint the
    # left frustum with the right camera's colour.
    COLORS = {"wrist_camera": (0.1, 0.9, 0.4), "left_wrist_camera": (0.95, 0.55, 0.1)}
    DEFAULT_COLOR = (0.9, 0.9, 0.9)

    def _segments(self):
        """Return (starts, ends, colors) arrays in world coordinates."""
        rows = []
        for name in self.names:
            camera_id = self.model.camera(name).id
            position = np.array(self.data.cam_xpos[camera_id], dtype=float)
            rotation = np.array(self.data.cam_xmat[camera_id], dtype=float).reshape(3, 3)
            corners = position + self._corner_offsets(self.model.camera(name)) @ rotation.T
            color = self.COLORS.get(name, self.DEFAULT_COLOR)
            # Four rays from the optical centre, then the image-plane rectangle.
            for corner in corners:
                rows.append((position, corner, color))
            for step in range(4):
                rows.append((corners[step], corners[(step + 1) % 4], color))
            # A short optical-axis tick so the viewing direction is unambiguous.
            # The view axis is -Z in camera-local coordinates (see _corner_offsets).
            rows.append((position, position - rotation[:, 2] * self.depth * 0.6, color))
        return rows

    def draw(self):
        """Update the frustum lines; called once per rendered frame."""
        if self.viewer is None:
            return
        rows = self._segments()
        if len(rows) != self.segment_count:
            raise RuntimeError(
                f"Camera frustum generated {len(rows)} line segments, "
                f"but its buffers contain {self.segment_count}"
            )
        # Match Newton's official log_lines examples: build exact-size arrays
        # on the Viewer's device for each submitted frame. Keeping persistent
        # arrays on Warp's implicit default device made the rendering path
        # depend on process/device initialization order and could crash in the
        # native CUDA/OpenGL code instead of producing a Python device error.
        device = self.viewer.device
        starts = self.wp.array(
            np.asarray([row[0] for row in rows], dtype=np.float32),
            dtype=self.wp.vec3,
            device=device,
        )
        ends = self.wp.array(
            np.asarray([row[1] for row in rows], dtype=np.float32),
            dtype=self.wp.vec3,
            device=device,
        )
        colors = self.wp.array(
            np.asarray([row[2] for row in rows], dtype=np.float32),
            dtype=self.wp.vec3,
            device=device,
        )
        self.viewer.log_lines(self.NAME, starts, ends, colors, width=0.004)
