"""Windows-side reader for the experimental 80x60 or 160x120 camera panel (NumPy)."""

import numpy as np


def decode_camera(bgra, scale=1):
    """Return RGB8, optical depth in metres (float32) and fraction of intact cells.

    A rejected panel returns (None, None, fraction) so gaps can be diagnosed.
    The check nibble detects single-bit flips. It cannot correct errors or
    prove that either render texture was refreshed on this display tick.
    """
    if scale not in (1, 2) or len(bgra) != 480 * 240 * 4 * scale**2:
        return None, None, 0.0
    w, h = 80 * scale, 60 * scale
    tile = np.frombuffer(bgra, dtype=np.uint8).reshape(h*4, w*6, 4)
    bits = tile[:, 2*w:, 1].reshape(h, 4, w, 4).transpose(0, 2, 1, 3).reshape(h, w, 16)
    words = np.packbits(bits >= 128, axis=2).view(">u2")[:, :, 0]
    codes = words >> 4
    intact = ((codes ^ (codes >> 4) ^ (codes >> 8) ^ 10) & 15) == (words & 15)
    intact &= (codes == 0) | ((codes >= 25) & (codes <= 4000))
    fraction = float(intact.mean())
    if fraction < 0.95:
        return None, None, fraction
    depth = codes.astype("<f4") / 500.0
    depth[~intact | (codes == 0)] = np.nan
    rgb = tile[1:2*h:2, 1:2*w:2, 2::-1].copy()
    return rgb, depth, fraction
