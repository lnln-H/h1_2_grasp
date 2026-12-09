"""Bounded joint-space RRT-Connect with an injected swept-edge validator."""

from time import perf_counter
import numpy as np


class JointPathError(RuntimeError):
    pass


def plan_joint_path(start, goal, lower, upper, edge_valid, *, seed=0,
                    max_iterations=600, extension_step=.15, time_limit_s=2.):
    """Return a checked path including both endpoints, or fail without a command.

    The validator owns geometry, clearance and contact policy. Every tree edge,
    including shortcuts, must pass it. No robot or simulator is accessed here.
    """
    start, goal, lower, upper = (np.asarray(v, dtype=float) for v in (start, goal, lower, upper))
    if (start.ndim != 1 or not start.size or any(v.shape != start.shape for v in (goal, lower, upper))
            or not np.isfinite([start, goal, lower, upper]).all()
            or np.any(lower >= upper) or np.any(start < lower) or np.any(start > upper)
            or np.any(goal < lower) or np.any(goal > upper)):
        raise JointPathError("Joint path endpoints must be finite and within native bounds")
    if (max_iterations < 1 or not np.isfinite([extension_step, time_limit_s]).all()
            or min(extension_step, time_limit_s) <= 0):
        raise JointPathError("Joint path search budget and extension step must be positive")
    deadline = perf_counter() + time_limit_s
    if not edge_valid(start, start):
        raise JointPathError("Current posture is not valid under the clearance/contact policy")
    if not edge_valid(goal, goal):
        raise JointPathError("IK endpoint violates clearance; a detour cannot repair this endpoint")
    if edge_valid(start, goal):
        return np.stack((start, goal))
    rng = np.random.default_rng(seed)
    scale = upper - lower
    trees = [([start.copy()], [-1]), ([goal.copy()], [-1])]

    def extend(tree, target):
        nodes, parents = tree
        nearest = int(np.argmin([np.linalg.norm((q - target) / scale) for q in nodes]))
        delta = target - nodes[nearest]
        fraction = min(1., extension_step / max(float(np.max(np.abs(delta))), 1e-12))
        q = nodes[nearest] + fraction * delta
        if not edge_valid(nodes[nearest], q):
            return None
        nodes.append(q)
        parents.append(nearest)
        return len(nodes) - 1

    def trace(tree, index):
        nodes, parents = tree
        path = []
        while index >= 0:
            path.append(nodes[index])
            index = parents[index]
        return path[::-1]

    for iteration in range(max_iterations):
        if perf_counter() >= deadline:
            break
        side = iteration % 2
        first, second = trees[side], trees[1 - side]
        sample = second[0][0] if rng.random() < .15 else rng.uniform(lower, upper)
        index = extend(first, sample)
        if index is None:
            continue
        target = first[0][index]
        # Extend the other tree towards the new node until blocked or joined.
        while perf_counter() < deadline:
            other = extend(second, target)
            if other is None:
                break
            if np.max(np.abs(second[0][other] - target)) > 1e-10:
                continue
            left, right = trace(first, index), trace(second, other)
            path = left + right[-2::-1]
            if side:
                path.reverse()
            # Shortcut only with the same swept-edge validator. If the search
            # budget is exhausted, return the original checked tree segments.
            simplified, cursor = [path[0]], 0
            while cursor < len(path) - 1:
                chosen = cursor + 1
                for candidate in range(len(path) - 1, cursor + 1, -1):
                    if perf_counter() >= deadline:
                        break
                    if edge_valid(path[cursor], path[candidate]):
                        chosen = candidate
                        break
                simplified.append(path[chosen])
                cursor = chosen
            return np.stack(simplified)
    raise JointPathError(f"No clearance-valid joint route within {max_iterations} iterations / {time_limit_s:g}s")
