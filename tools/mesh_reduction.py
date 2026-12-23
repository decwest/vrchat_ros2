"""Reduce binary STL assets with a 3 mm per-axis bounds check."""
import struct

import numpy as np

STL = np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])


def bounds(v):
    v = v.reshape(-1, 3)
    return np.stack([v.min(axis=0), v.max(axis=0)])


def simplify(source, dest, target, scale, *, pin_bounds=False):
    """Reduce a binary STL, returning face counts and maximum bounds change in mm."""
    with source.open("rb") as f:
        header = f.read(80)
        count, = struct.unpack("<I", f.read(4))
        if not count or source.stat().st_size != 84 + count * 50:
            raise ValueError(f"Expected binary STL: {source}")
        faces = np.fromfile(f, dtype=STL)
        original = faces["v"]
    if not np.isfinite(original).all():
        raise ValueError(f"Invalid coordinates: {source}")
    if count <= target:
        # Some exporters leave normals empty. RViz can shade these faces black.
        normals = faces["normal"]
        missing = ~np.isfinite(normals).all(axis=1) | ~np.any(normals, axis=1)
        if missing.any():
            v = original[missing].astype("f8")
            n = np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0])
            length = np.linalg.norm(n, axis=1)
            normals[missing] = n / np.where(length > 0, length, 1)[:, None]
        with dest.open("xb") as f:
            f.write(struct.pack("<80sI", header, count))
            faces.tofile(f)
        return count, count, 0.
    import pymeshlab
    if pin_bounds:
        # Degenerate faces can crash the native selected-face decimator.
        area = np.cross(original[:, 1] - original[:, 0], original[:, 2] - original[:, 0])
        original = original[np.any(area != 0, axis=1)]
        if not len(original):
            raise ValueError(f"No non-degenerate faces: {source}")
    vertices, indices = np.unique(original.reshape(-1, 3), axis=0, return_inverse=True)
    meshes = pymeshlab.MeshSet()
    meshes.add_mesh(pymeshlab.Mesh(vertices.astype('f8'), indices.reshape(-1, 3).astype('i4')))
    if pin_bounds:
        # Leave a face incident to each extreme vertex outside the decimator's selection.
        points = original.reshape(-1, 3)
        fixed = np.unique(np.r_[points.argmin(axis=0), points.argmax(axis=0)] // 3)
        meshes.compute_selection_by_condition_per_face(
            condselect=" && ".join(f"fi != {i}" for i in fixed))
        target = max(1, target - len(fixed))
    meshes.meshing_decimation_quadric_edge_collapse(
        targetfacenum=target, qualitythr=0.1, optimalplacement=False, selected=pin_bounds)
    mesh = meshes.current_mesh()
    triangles = mesh.vertex_matrix()[mesh.face_matrix()]
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    length = np.linalg.norm(normals, axis=1)
    valid = length > 0
    result = np.zeros(valid.sum(), dtype=STL)
    result["v"] = triangles[valid]
    result["normal"] = normals[valid] / length[valid, None]
    if not len(result) or not np.isfinite(result["v"]).all():
        raise ValueError(f"Invalid reduction: {source}")
    error = np.abs(bounds(original) - bounds(result["v"])).max() * scale * 1000
    if error > 3.0:
        raise ValueError(f"Bounds changed by more than 3 mm: {source}")
    with dest.open("xb") as f:
        f.write(struct.pack("<80sI", b"VRChat visual mesh", len(result)))
        result.tofile(f)
    return count, len(result), float(error)
