"""Convert an `xwd` capture (32 bpp ZPixmap) to PNG, so a window can be inspected without a GUI.
Usage: xwd -id <window id> -silent -out w.xwd && python3 xwd_to_png.py w.xwd w.png     (window ids: xwininfo -root -tree)"""
import struct, sys
import numpy as np
from PIL import Image
b = open(sys.argv[1], "rb").read()
h = struct.unpack(">25I", b[:100])
hs, W, H, bpl, bpp, ncol = h[0], h[4], h[5], h[12], h[11], h[19]
off = hs + ncol * 12
a = np.frombuffer(b[off:off + bpl * H], np.uint8).reshape(H, bpl)[:, :W * 4].reshape(H, W, 4)
Image.fromarray(a[:, :, [2, 1, 0]]).save(sys.argv[2])   # little-endian BGRX -> RGB
print(W, H, "->", sys.argv[2])
