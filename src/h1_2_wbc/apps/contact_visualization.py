"""Display native MuJoCo CPU contacts in Newton ViewerGL."""

import mujoco
import newton
import numpy as np
import warp as wp


class MuJoCoContactDisplay:
    """Draw the latest MuJoCo contacts using ViewerGL's contact controls.

    Newton 1.7 does not implement SolverMuJoCo.update_contacts for the native
    CPU backend. These samples come directly from its authoritative MjData,
    rather than a second collision query against the display model.
    """

    POINTS = "/mujoco_contacts/points"
    NORMALS = "/mujoco_contacts/normals"
    FORCES = "/mujoco_contacts/forces"

    def __init__(self, viewer, model, data, config):
        self.viewer, self.model, self.data, self.config = viewer, model, data, config

    def _hide(self):
        self.viewer.log_points(self.POINTS, None)
        self.viewer.log_arrows(self.NORMALS, None, None, None)
        self.viewer.log_arrows(self.FORCES, None, None, None)

    def draw(self, state=None):
        viewer, data, model = self.viewer, self.data, self.model
        if not viewer.show_contacts or data.ncon == 0:
            self._hide()
            return

        count = data.ncon
        points = np.empty((count, 3), dtype=np.float32)
        normals = np.empty((count, 3), dtype=np.float32)
        forces = np.zeros((count, 3), dtype=np.float32)
        local_force = np.zeros(6, dtype=np.float64)
        for index in range(count):
            contact = data.contact[index]
            frame = np.asarray(contact.frame).reshape(3, 3)
            points[index] = contact.pos
            normals[index] = frame[0]
            if viewer.show_contact_forces and contact.efc_address >= 0:
                mujoco.mj_contactForce(model, data, index, local_force)
                # MuJoCo reports force on geom2; Newton's ViewerGL contact
                # arrows use force on shape0 (geom1).
                forces[index] = -(frame.T @ local_force[:3])

        device = viewer.device
        starts = wp.array(points, dtype=wp.vec3, device=device)
        scale = float(viewer.contact_viz_scale)
        if viewer.show_contact_disks:
            colors = wp.full(count, wp.vec3(1.0, 0.72, 0.05), dtype=wp.vec3, device=device)
            viewer.log_points(self.POINTS, starts, radii=self.config.point_radius_m * scale, colors=colors)
        else:
            viewer.log_points(self.POINTS, None)

        if viewer.show_contact_normals:
            ends = points + normals * (self.config.normal_length_m * scale)
            viewer.log_arrows(self.NORMALS, starts, wp.array(ends, dtype=wp.vec3, device=device), (0.1, 1.0, 0.2))
        else:
            viewer.log_arrows(self.NORMALS, None, None, None)

        magnitude = np.linalg.norm(forces, axis=1)
        valid = magnitude > 1e-9
        if viewer.show_contact_forces and np.any(valid):
            lengths = (
                np.minimum(
                    magnitude[valid] * self.config.force_scale_m_per_n * float(viewer.contact_force_scale),
                    self.config.max_force_length_m,
                )
                * scale
            )
            force_starts = points[valid]
            ends = force_starts + forces[valid] / magnitude[valid, None] * lengths[:, None]
            viewer.log_arrows(
                self.FORCES,
                wp.array(force_starts, dtype=wp.vec3, device=device),
                wp.array(ends, dtype=wp.vec3, device=device),
                (1.0, 0.2, 0.1),
            )
        else:
            viewer.log_arrows(self.FORCES, None, None, None)


class NewtonContactDisplay:
    """Display Newton-native contacts already stored on the model device.

    A MuJoCo-Warp solver can refresh the provided buffer on demand. Other
    Newton solvers can pass their own contacts and optional force observables.
    """

    def __init__(self, viewer, contacts, *, solver=None, observables=None):
        self.viewer = viewer
        self.contacts = contacts
        self.solver = solver
        self.observables = observables

    def draw(self, state):
        if self.viewer.show_contacts and self.solver is not None and self.observables is None:
            self.solver.update_contacts(self.contacts, state)
        self.viewer.log_contacts(self.contacts, state, observables=self.observables)


def solver_contact_display(viewer, solver, config, *, contacts=None, observables=None):
    """Select the real contact source for either MuJoCo backend.

    Newton 1.7's MuJoCo-Warp contact exporter writes force to the optional
    Contacts.force buffer. Newer integrations may provide a solver observable
    directly to NewtonContactDisplay instead.
    """
    if solver.use_mujoco_cpu:
        return MuJoCoContactDisplay(viewer, solver.mj_model, solver.mj_data, config)
    if contacts is None:
        if observables is not None:
            raise ValueError("Contacts must be supplied with solver observables")
        contacts = newton.Contacts(
            rigid_contact_max=int(solver.mjw_data.naconmax),
            soft_contact_max=0,
            device=solver.model.device,
            requested_attributes={"force"},
        )
    return NewtonContactDisplay(viewer, contacts, solver=solver, observables=observables)
