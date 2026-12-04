"""Pure validation helpers for converting odometry into a TF transform."""
from __future__ import annotations
import math


def normalize_transform(frame_id, child_frame_id, position, orientation):
    """Validate frames and finite pose values; normalize quaternion components."""
    parent = str(frame_id or "").strip()
    child = str(child_frame_id or "").strip()
    if not parent or not child:
        raise ValueError("Odometry must provide both parent and child frame IDs.")
    if parent == child:
        raise ValueError("Odometry parent and child frame IDs must differ.")
    try:
        px, py, pz = (float(position[k]) for k in ("x", "y", "z"))
        qx, qy, qz, qw = (float(orientation[k]) for k in ("x", "y", "z", "w"))
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError("Odometry pose fields are incomplete or non-numeric.") from exc
    values = (px, py, pz, qx, qy, qz, qw)
    if not all(math.isfinite(v) for v in values):
        raise ValueError("Odometry pose must contain only finite values.")
    norm = math.sqrt(qx*qx + qy*qy + qz*qz + qw*qw)
    if norm <= 1e-12:
        raise ValueError("Odometry orientation quaternion has zero magnitude.")
    return {
        "parent_frame": parent,
        "child_frame": child,
        "translation": {"x": px, "y": py, "z": pz},
        "rotation": {"x": qx/norm, "y": qy/norm, "z": qz/norm, "w": qw/norm},
    }
