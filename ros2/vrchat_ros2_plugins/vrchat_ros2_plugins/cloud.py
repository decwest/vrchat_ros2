"""Pinhole projection of registered RGB and axial depth in the optical frame."""
import numpy as np


def xyzrgb(rgb, depth, width, height, k):
    """Return row-major, little-endian float32 x/y/z and packed 0x00RRGGBB."""
    z = np.frombuffer(depth, dtype="<f4").reshape(height, width)
    colors = np.frombuffer(rgb, dtype=np.uint8).reshape(height, width, 3)
    y, x = np.ogrid[:height, :width]
    points = np.empty((height, width, 4), dtype="<f4")
    valid = np.isfinite(z) & (z > 0)
    points[:, :, 2] = np.where(valid, z, np.nan)
    points[:, :, 0] = (x - k[2]) / k[0] * points[:, :, 2]
    points[:, :, 1] = (y - k[5]) / k[4] * points[:, :, 2]
    packed = points.view('u1').reshape(height, width, 16)
    packed[:, :, 12:15] = colors[:, :, ::-1]
    packed[:, :, 15] = 0
    return points.tobytes(), bool(valid.all())
