"""Run with a directory from CameraGridCheck.Run. Requires NumPy."""
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from camera_grid import decode_camera


def check(folder):
    scale = 2 if (folder / 'sign.bgra').stat().st_size == 960*480*4 else 1
    w, h = 80 * scale, 60 * scale
    def sample(name):
        rgb, depth, intact = decode_camera((folder / (name + ".bgra")).read_bytes(), scale)
        assert rgb is not None, name
        assert rgb.shape == (h, w, 3) and depth.shape == (h, w) and intact == 1, name
        return rgb, depth

    assert np.isnan(sample("wall0")[1]).all()
    for mm in (500, 1000, 1235, 2000, 4000, 7500):
        rgb, depth = sample("wall" + str(mm))
        error = float(np.max(np.abs(depth * 1000 - mm)))
        print(f"{mm} mm: max difference {error:.4f} mm")
        assert error <= 1.001 and (rgb[:, :, 1] > 200).all()

    rgb, depth = sample("sign")
    red = (rgb[:, :, 0] > 200) & (rgb[:, :, 1] < 50)
    # The 2 cm thick sign also exposes its right side at 160x120.
    assert red.any() and np.array_equal(red, (depth >= 1) & (depth <= 1.02))
    assert (depth[~red] == 2).all()
    assert np.where(red)[0].mean() < h/2 and np.where(red)[1].mean() < w/2
    rgb2, depth2 = sample("viewer")
    assert np.array_equal(rgb, rgb2) and np.array_equal(depth, depth2)
    turned, _ = sample("turn")
    assert np.where(turned[:, :, 0] > 200)[1].mean() > np.where(red)[1].mean() + 5
    assert abs(sample("forward")[1][h//2, w//2] - 1.4) < 0.001
    # A single corrupt bit invalidates its pixel. A missing panel invalidates the frame.
    buf = bytearray((folder / "sign.bgra").read_bytes())
    buf[4 * 2 * w + 1] ^= 255
    assert np.isnan(decode_camera(buf, scale)[1][0, 0])
    assert decode_camera(bytes(len(buf)), scale) == (None, None, 0.0)
    print(f"PASS: {red.sum()} registered foreground pixels, independent camera, invalid depth")


if __name__ == "__main__":
    check(Path(sys.argv[1]))
