"""Surveyed landing zone and parked payloads in a common east/north frame."""

import math

import numpy as np

from payload.delivery import metres_per_degree, vector

SIDE_M = 8 * 0.3048
HALF_PLANE = np.array([0.145, 0.425])
ROVER_RADIUS = 0.10
EDGE_RESERVE = 0.12
PARK_GAP = 0.80
# Center of tag 21 in the landed aircraft model (not the original world spawn).
SPAR_OFFSET = np.array([-0.003748009, 0.0])


def direction(yaw):
    return np.array([math.cos(yaw), math.sin(yaw)])


def planar_rotation(yaw):
    c, s = direction(yaw)
    return np.array([[c, -s], [s, c]])


def airframe_gap(point):
    """Disk-to-box distance with point expressed in the landed aircraft frame."""
    return float(np.linalg.norm(np.maximum(np.abs(point) - HALF_PLANE, 0))) - ROVER_RADIUS


class Survey:
    """Four consecutive WGS84 corners, either winding. Preserve the measured polygon."""

    def __init__(self, corners):
        self.wgs84 = np.asarray(corners, dtype=float)
        if (
            self.wgs84.shape != (4, 2)
            or not np.isfinite(self.wgs84).all()
            or (np.abs(self.wgs84) > [89.99, 180]).any()
        ):
            raise ValueError("Expected four surveyed [latitude_deg, longitude_deg] pairs")
        self.origin = self.wgs84.mean(axis=0)
        self.scale = metres_per_degree(self.origin[0])
        self.corners = (self.wgs84 - self.origin)[:, ::-1] * self.scale[::-1]
        edges = np.roll(self.corners, -1, axis=0) - self.corners
        lengths = np.linalg.norm(edges, axis=1)
        if np.max(np.abs(lengths - SIDE_M)) > 0.15:
            raise ValueError("Survey must trace the perimeter of an 8 ft DLZ")
        units = edges / lengths[:, None]
        if np.max(np.abs((units * np.roll(units, 1, axis=0)).sum(axis=1))) > 0.12:
            raise ValueError("Check DLZ corner angles")
        self.normals = units @ planar_rotation(-math.pi / 2)
        if self.normals[0] @ self.corners[0] > 0:
            self.normals *= -1
        if min(self.edge_gap(p) for p in self.corners) < -ROVER_RADIUS - 1e-6:
            raise ValueError("Non-convex DLZ")

    def enu(self, latitude_deg, longitude_deg):
        delta = vector([latitude_deg, longitude_deg], 2) - self.origin
        return (delta * self.scale)[::-1]

    def edge_gap(self, enu):
        return float(np.min(((enu - self.corners) * self.normals).sum(axis=1))) - ROVER_RADIUS

    def capture_position(self, record):
        """Reproject a saved WGS84 fix even if the new aircraft landing pose differs."""
        xy = self.enu(record["latitude_deg"], record["longitude_deg"])
        if self.edge_gap(xy) < 0:
            raise ValueError("Saved payload outside this survey")
        return xy


class Landing:
    """Transform the aircraft map through PX4 body FRD and NED into survey ENU."""

    def __init__(self, survey, aircraft, delivery):
        self.survey = survey
        ned = aircraft.validate() @ delivery.map_to_frd
        if ned[2, 2] > -0.99:
            raise ValueError("Expected upright tailsitter on a level pad")
        self.rotation = planar_rotation(math.atan2(ned[0, 0], ned[1, 0]))
        spar = aircraft.coordinates(delivery.lever)
        self.center = (
            survey.enu(spar["latitude_deg"], spar["longitude_deg"]) - self.rotation @ SPAR_OFFSET
        )
        if survey.edge_gap(self.center) < -ROVER_RADIUS - 1e-5:
            raise ValueError("Aircraft center outside survey")

    def enu(self, xy):
        return self.center + self.rotation @ xy

    def local(self, enu):
        return self.rotation.T @ (enu - self.center)

    def edge_gap(self, xy):
        return self.survey.edge_gap(self.enu(xy))
