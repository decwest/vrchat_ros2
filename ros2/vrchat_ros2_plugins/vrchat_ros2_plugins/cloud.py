"""Pinhole projection of registered RGB and axial depth in the optical frame."""
import numpy as np


class DepthScan:
    """Project the two central rows into the camera mount's XY plane."""

    def __init__(self, camera):
        self.camera = camera
        self.frame, self.minimum = camera.mount, camera.near
        f = camera.width / (2 * np.tan(camera.hfov / 2))
        # Image columns increase rightwards, ROS yaw increases leftwards.
        slope = ((camera.width - 1) / 2 - np.arange(camera.width)) / f
        self.scale = np.hypot(1., slope)
        angle = np.arctan(slope)
        self.half = float(angle[0])
        # Symmetric angular bins, no finer than the central pixel spacing.
        mid = max(1, int(self.half * f))
        self.step = self.half / mid
        self.count = 2 * mid + 1
        self.bins = np.rint(angle / self.step).astype(int) + mid
        self.maximum = float(camera.far * self.scale[0])

    def ranges(self, depth):
        c = self.camera
        z = np.frombuffer(depth, dtype="<f4").reshape(c.height, c.width)
        rows = z[c.height//2-1:c.height//2+1]
        valid = np.isfinite(rows) & (rows >= c.near) & (rows <= c.far)
        nearest = np.where(valid, rows, np.inf).min(axis=0)
        result = np.full(self.count, np.inf)
        np.minimum.at(result, self.bins, nearest * self.scale)
        # Invalid depth does not demonstrate clear space.
        result[~np.isfinite(result)] = np.nan
        return result.tolist()


def front_covered(depth, width, height, near, far):
    """Require usable depth across the centre, even if the floor is visible."""
    z = np.frombuffer(depth, dtype="<f4").reshape(height, width)
    strip = z[height//2-3:height//2+3, width//4:3*width//4]
    valid = np.isfinite(strip) & (strip >= near) & (strip <= far)
    return all(block.mean() >= .80 for block in np.array_split(valid, 8, axis=1))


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
