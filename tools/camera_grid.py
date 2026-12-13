"""Windows-side reader for the experimental 80x60 camera panel (NumPy)."""

import numpy as np


def decode_camera(bgra):
    """Return RGB8, optical depth in metres (float32) and fraction of intact cells.

    A rejected panel returns (None, None, fraction) so gaps can be diagnosed.
    The check nibble detects single-bit flips. It cannot correct errors or
    prove that either render texture was refreshed on this display tick.
    """
    if len(bgra) != 480 * 240 * 4:
        return None, None, 0.0
    tile = np.frombuffer(bgra, dtype=np.uint8).reshape(240, 480, 4)
    bits = tile[:, 160:, 1].reshape(60, 4, 80, 4).transpose(0, 2, 1, 3).reshape(60, 80, 16)
    words = np.packbits(bits >= 128, axis=2).view(">u2")[:, :, 0]
    codes = words >> 4
    intact = ((codes ^ (codes >> 4) ^ (codes >> 8) ^ 10) & 15) == (words & 15)
    intact &= (codes == 0) | ((codes >= 25) & (codes <= 4000))
    fraction = float(intact.mean())
    if fraction < 0.95:
        return None, None, fraction
    depth = codes.astype("<f4") / 500.0
    depth[~intact | (codes == 0)] = np.nan
    rgb = tile[1:120:2, 1:160:2, 2::-1].copy()
    return rgb, depth, fraction
