"""Windows GPU check. Run with the directory from CameraGridCheck.Run."""
from pathlib import Path
import subprocess
import sys
import time
import uuid

import SpoutGL

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from shader_stream import read_panel
from spout_reader import SpoutReader
from test_pose import GPU, grid


def send(folder, name):
    scale = 2 if (folder/'sign.bgra').stat().st_size == 960*480*4 else 1
    w, h = 640*scale, 480*scale
    raw = bytearray(w * h * 4)
    for top, width, data in ((8, 128, grid(GPU)), (160, 480*scale, (folder / "sign.bgra").read_bytes())):
        for row in range(len(data) // (width * 4)):
            offset = ((top + row) * w + 8) * 4
            raw[offset:offset + width*4] = data[width*row*4:width*(row+1)*4]
    with SpoutGL.SpoutSender() as sender:
        sender.setSenderName(name)
        for _ in range(250):
            sender.sendImage(raw, w, h, SpoutGL.enums.GL_BGRA_EXT, False, 0)
            time.sleep(.04)


def check(folder):
    name = "ROS2GridCheck-" + uuid.uuid4().hex[:8]
    expected = (folder / "sign.bgra").read_bytes()
    process = subprocess.Popen([sys.executable, __file__, str(folder), name])
    try:
        with SpoutReader(name).open() as reader:
            end = time.monotonic() + 8
            while time.monotonic() < end:
                state, sample, panel = read_panel(reader, 2 if len(expected) == 960*480*4 else 1)
                if sample:
                    assert bytes(panel)[0::4] == expected[0::4]
                    assert bytes(panel)[1::4] == expected[1::4]
                    assert bytes(panel)[2::4] == expected[2::4]
                    print("PASS: pose and all BGR bytes of the Unity camera panel via Spout")
                    return
                time.sleep(.03)
            raise TimeoutError(state)
    finally:
        process.terminate()
        process.wait(timeout=5)


if __name__ == "__main__":
    if len(sys.argv) == 3:
        send(Path(sys.argv[1]), sys.argv[2])
    else:
        check(Path(sys.argv[1]))
