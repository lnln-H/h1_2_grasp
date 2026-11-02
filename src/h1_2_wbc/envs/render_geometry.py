"""Mark task collision geometry as visible without changing collision behavior."""

import newton


def show_scene_geometry(builder, robot_root, *, ground_color=None):
    """Show scene geoms; robot collision meshes stay hidden behind visual meshes."""
    for index, body in enumerate(builder.shape_body):
        label = builder.body_label[body] if body >= 0 else ""
        if robot_root not in label.split("/"):
            builder.shape_flags[index] |= int(newton.ShapeFlags.VISIBLE)
            # Newton cannot import MuJoCo's procedural checker material. Use a
            # configured neutral color instead of the importer fallback color.
            if ground_color is not None and builder.shape_label[index].endswith("/floor"):
                builder.shape_color[index] = tuple(float(value) for value in ground_color)
