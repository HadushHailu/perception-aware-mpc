"""Planar arm/camera reconstruction for Patil 2014, Section V and VI-B.

Polygonal opaque links and an event-ray convex decomposition are reconstruction
choices, not recovered author geometry. Units: metres and radians. No plant or
hidden object truth is read here.
"""
from dataclasses import dataclass
import math

import numpy as np


def cross2(a, b):
    return a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]


def polygon_contains(point, polygon):
    """Ray-crossing containment; boundary convention is handled by distance."""
    a, b = polygon, np.roll(polygon, -1, axis=0)
    active = (a[:, 1] > point[1]) != (b[:, 1] > point[1])
    indices = np.flatnonzero(active)
    intersections = a[indices, 0] + (point[1] - a[indices, 1]) * (
        b[indices, 0] - a[indices, 0]) / (b[indices, 1] - a[indices, 1])
    return bool(np.count_nonzero(intersections > point[0]) % 2)


def segment_projections(point, polygon):
    starts = polygon
    edges = np.roll(polygon, -1, axis=0) - starts
    lengths2 = np.einsum('ij,ij->i', edges, edges)
    fraction = np.clip(np.einsum('ij,ij->i', point - starts, edges)
                       / np.maximum(lengths2, 1e-30), 0, 1)
    return starts + fraction[:, None] * edges


@dataclass(frozen=True)
class VisibleRegion:
    polygon: np.ndarray
    triangles: np.ndarray
    edge_features: tuple | None = None

    def nearest_features(self, point):
        """Stable physical feature labels, independent of event subdivision.

        Labels identify a frustum side, a physical surface or the pair of
        surfaces bordering a radial shadow edge. Tied nearest features are
        retained. This metadata does not alter the polygon or its distance.
        """
        if self.edge_features is None:
            return None
        distances = np.linalg.norm(segment_projections(np.asarray(point), self.polygon) - point, axis=1)
        nearest = np.flatnonzero(distances <= np.min(distances) + 1e-10)
        return tuple(sorted({self.edge_features[i] for i in nearest}))

    def signed_distance(self, point):
        point = np.asarray(point, dtype=float)
        if point.shape != (2,) or not np.isfinite(point).all():
            raise ValueError("point must be a finite 2D vector")
        distance = float(np.min(np.linalg.norm(segment_projections(point, self.polygon) - point,
                                               axis=1)))
        return -distance if polygon_contains(point, self.polygon) else distance

    def complement_halfspaces(self, point, nx):
        """Local convex subset of the visibility complement, without true state.

        Find a witness just outside the nearest exterior edge, then choose one
        excluding face per visible triangle, all containing that witness. Their
        intersection excludes every triangle. This mode choice is an explicit
        reconstruction of the paper's unspecified local convexification.
        """
        point = np.asarray(point, dtype=float)
        projections = segment_projections(point, self.polygon)
        edges = np.roll(self.polygon, -1, axis=0) - self.polygon
        lengths = np.linalg.norm(edges, axis=1)
        normals = np.column_stack((edges[:, 1], -edges[:, 0])) / np.maximum(lengths[:, None], 1e-30)
        order = np.argsort(np.linalg.norm(projections - point, axis=1))
        witness = None
        for index in order:
            if lengths[index] < 1e-10:
                continue
            candidate = projections[index] + normals[index] * 1e-6
            if self.signed_distance(candidate) > 1e-9:
                witness = candidate
                break
        if witness is None:
            raise ValueError("Cannot construct an exterior visibility witness")
        selected = []
        for triangle in self.triangles:
            edges = np.roll(triangle, -1, axis=0) - triangle
            outward = np.column_stack((edges[:, 1], -edges[:, 0]))
            outward /= np.linalg.norm(outward, axis=1)[:, None]
            bounds = np.einsum('ij,ij->i', outward, triangle)
            slack = outward @ witness - bounds
            index = int(np.argmax(slack))
            if slack[index] < -1e-9:
                raise ValueError("Exterior witness lies inside a visible cell")
            row = np.r_[-outward[index], -bounds[index]]
            if not any(np.allclose(row, prior, atol=1e-9, rtol=0) for prior in selected):
                selected.append(row)
        selected = np.asarray(selected)
        full = np.zeros((len(selected), nx))
        full[:, -2:] = selected[:, :2]
        return full, selected[:, 2], witness


@dataclass(frozen=True)
class PlanarArmGeometry:
    link_lengths: np.ndarray
    link_widths: np.ndarray
    base_position: np.ndarray
    camera_position: np.ndarray
    camera_heading: float
    camera_half_fov: float
    camera_depth: float
    rotating_camera: bool

    def __post_init__(self):
        for name, length in [('link_lengths', 3), ('link_widths', 3),
                             ('base_position', 2), ('camera_position', 2)]:
            value = np.asarray(getattr(self, name), dtype=float)
            if value.shape != (length,) or not np.isfinite(value).all():
                raise ValueError(f"Invalid {name}")
            value = value.copy()
            value.setflags(write=False)
            object.__setattr__(self, name, value)
        if np.any(self.link_lengths <= 0) or np.any(self.link_widths <= 0):
            raise ValueError("Link dimensions must be positive")
        if not all(math.isfinite(x) for x in [self.camera_heading, self.camera_half_fov, self.camera_depth]):
            raise ValueError("Camera settings must be finite")
        if not 0 < self.camera_half_fov < math.pi / 2 or self.camera_depth <= 0:
            raise ValueError("Invalid camera frustum")
        if type(self.rotating_camera) is not bool:
            raise ValueError("rotating_camera must be boolean")

    @property
    def nx(self):
        return 6 if self.rotating_camera else 5

    def joint_positions(self, angles):
        angles = np.asarray(angles, dtype=float)
        if angles.shape != (3,) or not np.isfinite(angles).all():
            raise ValueError("Expected three finite relative joint angles")
        directions = np.cumsum(angles)
        links = self.link_lengths[:, None] * np.column_stack((np.cos(directions), np.sin(directions)))
        return np.vstack((self.base_position, self.base_position + np.cumsum(links, axis=0)))

    def tip_and_jacobian(self, angles):
        positions = self.joint_positions(angles)
        remaining = positions[-1] - positions[:-1]
        return positions[-1], np.stack((-remaining[:, 1], remaining[:, 0]))

    def occluders(self, angles):
        positions = self.joint_positions(angles)
        starts, ends = positions[:-1], positions[1:]
        direction = (ends - starts) / self.link_lengths[:, None]
        side = np.column_stack((-direction[:, 1], direction[:, 0])) * self.link_widths[:, None] / 2
        return np.stack((starts - side, ends - side, ends + side, starts + side), axis=1)

    def frustum(self, state):
        state = np.asarray(state, dtype=float)
        if state.shape != (self.nx,) or not np.isfinite(state).all():
            raise ValueError("Invalid geometry state")
        heading = self.camera_heading + (state[3] if self.rotating_camera else 0)
        angles = heading + np.array([-self.camera_half_fov, self.camera_half_fov])
        radius = self.camera_depth / math.cos(self.camera_half_fov)
        tips = self.camera_position + radius * np.column_stack((np.cos(angles), np.sin(angles)))
        return heading, np.vstack((self.camera_position, tips))

    def visible_by_ray(self, state, point):
        """Independent segment/polygon test, used to validate the decomposition."""
        _, frustum = self.frustum(state)
        point = np.asarray(point, dtype=float)
        if not polygon_contains(point, frustum):
            return False
        start, direction = self.camera_position, point - self.camera_position
        for polygon in self.occluders(np.asarray(state)[:3]):
            if polygon_contains(start, polygon) or polygon_contains(point, polygon):
                return False
            for a, b in zip(polygon, np.roll(polygon, -1, axis=0)):
                edge = b - a
                denominator = cross2(direction, edge)
                if abs(denominator) < 1e-12:
                    continue
                t, u = cross2(a - start, edge) / denominator, cross2(a - start, direction) / denominator
                if 0 < t < 1 and 0 <= u <= 1:
                    return False
        return True

    def region(self, state):
        heading, frustum = self.frustum(state)
        polygons = self.occluders(np.asarray(state)[:3])
        if any(polygon_contains(self.camera_position, polygon) for polygon in polygons):
            raise ValueError("Camera lies inside arm geometry")
        starts = np.vstack((frustum[1:2], polygons.reshape(-1, 2)))
        ends = np.vstack((frustum[2:3], np.roll(polygons, -1, axis=1).reshape(-1, 2)))
        relative, edges = starts - self.camera_position, ends - starts
        # Edge intersections matter when adjacent link rectangles overlap.
        i, j = np.triu_indices(len(starts), 1)
        denominators = cross2(edges[i], edges[j])
        valid = np.abs(denominators) > 1e-12
        i, j, denominators = i[valid], j[valid], denominators[valid]
        offset = starts[j] - starts[i]
        t = cross2(offset, edges[j]) / denominators
        u = cross2(offset, edges[i]) / denominators
        valid = (t >= 0) & (t <= 1) & (u >= 0) & (u <= 1)
        events = np.vstack((starts, ends, starts[i[valid]] + t[valid, None] * edges[i[valid]]))
        event_direction = events - self.camera_position
        angle = (np.arctan2(event_direction[:, 1], event_direction[:, 0]) - heading + math.pi) % (2 * math.pi) - math.pi
        angles = np.sort(np.r_[-self.camera_half_fov,
                               angle[(angle > -self.camera_half_fov) & (angle < self.camera_half_fov)],
                               self.camera_half_fov])
        angles = angles[np.r_[True, np.diff(angles) > 1e-10]]
        middle = heading + (angles[:-1] + angles[1:]) / 2
        rays = np.column_stack((np.cos(middle), np.sin(middle)))
        denominator = cross2(rays[:, None, :], edges[None, :, :])
        safe = np.where(np.abs(denominator) > 1e-14, denominator, np.nan)
        t = cross2(relative, edges)[None, :] / safe
        u = cross2(relative[None, :, :], rays[:, None, :]) / safe
        distance = np.where((t > 1e-10) & (u >= -1e-10) & (u <= 1 + 1e-10), t, np.inf)
        selected = np.argmin(distance, axis=1)
        if not np.isfinite(np.min(distance, axis=1)).all():
            raise ValueError("A frustum ray has no finite boundary")
        bounds = heading + np.column_stack((angles[:-1], angles[1:]))
        endpoint_rays = np.stack((np.cos(bounds), np.sin(bounds)), axis=-1)
        denominator = cross2(endpoint_rays, edges[selected, None, :])
        if np.any(np.abs(denominator) < 1e-14):
            raise ValueError("Degenerate visibility event")
        distances = cross2(relative[selected], edges[selected])[:, None] / denominator
        endpoints = self.camera_position + distances[..., None] * endpoint_rays
        triangles = np.concatenate((np.broadcast_to(self.camera_position, (len(selected), 1, 2)), endpoints), axis=1)
        keep = cross2(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0]) > 1e-14
        triangles = triangles[keep]
        outline = np.vstack((self.camera_position, endpoints[keep].reshape(-1, 2)))
        surfaces = selected[keep]
        raw_features = [('frustum_side', 0)]
        for i, surface in enumerate(surfaces):
            raw_features.append(('surface', int(surface)))
            raw_features.append(('shadow', *sorted((int(surface), int(surfaces[i + 1]))))
                                if i + 1 < len(surfaces) else ('frustum_side', 1))
        indices = np.flatnonzero(np.r_[True, np.linalg.norm(np.diff(outline, axis=0), axis=1) > 1e-10])
        # If coincident event endpoints were removed, the outgoing edge takes
        # the feature of the last raw segment before the next retained node.
        features = tuple(raw_features[j - 1] for j in indices[1:]) + (raw_features[-1],)
        return VisibleRegion(outline[indices], triangles, features)

    def signed_distance(self, state):
        return self.region(state).signed_distance(np.asarray(state)[-2:])

    def distance_and_motion_gradient(self, state, step):
        """Central differences in mean joint/camera angles; object mean is static."""
        state = np.asarray(state, dtype=float)
        distance = self.signed_distance(state)
        gradient = np.zeros(self.nx)
        for index in range(self.nx - 2):
            perturbation = np.zeros(self.nx)
            perturbation[index] = step
            gradient[index] = (self.signed_distance(state + perturbation)
                               - self.signed_distance(state - perturbation)) / (2 * step)
        return distance, gradient
