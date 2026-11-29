"""SPEC pose ``{"position": [x, y, z], "orientation": [x, y, z, w]}`` -> Dora Nav's planar pose."""
from __future__ import annotations

import math
from typing import Any


def _numbers(value: Any, n: int, name: str) -> list[float]:
    if not isinstance(value, (list, tuple)) or len(value) != n:
        raise ValueError(f"{name} must be a length-{n} list")
    out: list[float] = []
    for v in value:
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            raise ValueError(f"{name} must hold {n} finite numbers")
        out.append(float(v))
    return out


def planar_pose(pose: Any) -> tuple[float, float, float]:
    """``(x, y, yaw)`` in the map frame. Height, roll and pitch are dropped: Dora Nav is planar.

    Raises ValueError with a message fit for an INVALID_PARAMS response.
    """
    if not isinstance(pose, dict) or "position" not in pose or "orientation" not in pose:
        raise ValueError("pose must include `position` (xyz) and `orientation` (xyzw)")
    x, y, _z = _numbers(pose["position"], 3, "position")
    qx, qy, qz, qw = _numbers(pose["orientation"], 4, "orientation")
    if qx * qx + qy * qy + qz * qz + qw * qw < 1e-12:
        raise ValueError("orientation must be a non-zero quaternion")
    # Scale-free form: an unnormalized quaternion gives the same yaw.
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), qw * qw + qx * qx - qy * qy - qz * qz)
    return x, y, yaw


def waypoint_pose(wp: Any) -> tuple[float, float, float]:
    """A named waypoint: the SPEC pose shape, or the flat ``{x, y, theta}`` (or ``yaw``)
    of older ``load_path.yml`` files."""
    if isinstance(wp, dict) and "position" not in wp and "x" in wp and "y" in wp:
        heading = wp.get("theta", wp.get("yaw", 0.0))
        x, y, yaw = _numbers([wp["x"], wp["y"], heading], 3, "x, y, theta")
        return x, y, yaw
    return planar_pose(wp)
