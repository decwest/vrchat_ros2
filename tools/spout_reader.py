"""Explicitly named local Spout input. Never read the desktop on failure."""
from contextlib import contextmanager


class SpoutReader:
    def __init__(self, name, invert=False):
        self.name = name
        self.invert = invert
        self.buffer = None
        self.size = None

    @contextmanager
    def open(self):
        import SpoutGL
        self.format = SpoutGL.enums.GL_BGRA_EXT
        with SpoutGL.SpoutReceiver() as self.receiver:
            self.receiver.setReceiverName(self.name)
            yield self

    def grab(self, width, height):
        r = self.receiver
        if self.name not in r.getSenderList():
            return "no_sender", None
        ok = r.receiveImage(self.buffer, self.format, self.invert, 0)
        size = r.getSenderWidth(), r.getSenderHeight()
        if r.isUpdated() or self.size != size:
            self.size = size
            w, h = size
            self.buffer = bytearray(w * h * 4) if 0 < w <= 8192 and 0 < h <= 8192 else None
            return "resizing", None
        if not ok or not self.buffer:
            return "unavailable", None
        w, h = size
        if w < width + 8 or h < height + 8:
            return "too_small", None
        source = memoryview(self.buffer)
        crop = b"".join(source[(y*w+8)*4:(y*w+8+width)*4] for y in range(8, 8+height))
        # VRChat's DXGI_FORMAT_R8G8B8A8_UNORM frames arrive in native RGBA
        # order with SpoutGL 0.1.2 even when GL_BGRA_EXT is requested.
        # Normalize only the crop to the desktop reader's BGRA contract.
        if r.getSenderFormat() == 28:
            bgra = bytearray(crop)
            bgra[0::4], bgra[2::4] = crop[2::4], crop[0::4]
            return "ok", bytes(bgra)
        return "ok", crop
