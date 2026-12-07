#!/usr/bin/env python3
"""Convert an XWD (ZPixmap, TrueColor) dump to PNG.

Handles both packed 24bpp (3 bytes/pixel, row stride = bytes_per_line) and
32bpp pixels. Channel order follows the stored byte layout on this X server
(verified: 24bpp rows are stored R,G,B with 4-byte-aligned row stride).

Usage: xwd2png.py in.xwd out.png
"""
import struct, sys
import numpy as np
from PIL import Image

def main():
    src, out = sys.argv[1], sys.argv[2]
    d = open(src, 'rb').read()
    (hs, ver, fmt, depth, w, h, xoff, order, bunit, bbitorder, bpad,
     bpp, bpl, vclass, rmask, gmask, bmask, brgb, colormap_entries, ncolors,
     ww, wh, wx, wy, bw) = struct.unpack('>25I', d[:100])
    if fmt != 2:
        raise SystemExit(f'unsupported pixmap_format {fmt}')
    off = hs + ncolors * 12
    raw = np.frombuffer(d[off:off + bpl*h], dtype=np.uint8).reshape(h, bpl)

    if bpp == 24:
        # 3 bytes/pixel, stored R,G,B; rows padded to bytes_per_line
        px = raw[:, :w*3].reshape(h, w, 3)
        rgb = px
    elif bpp == 32:
        px = raw[:, :w*4].reshape(h, w, 4)
        # little-endian 0x00RRGGBB -> bytes B,G,R,X
        rgb = np.stack([px[:, :, 2], px[:, :, 1], px[:, :, 0]], axis=2)
    else:
        raise SystemExit(f'unsupported bpp {bpp}')

    Image.fromarray(np.ascontiguousarray(rgb)).save(out)
    a = np.asarray(Image.open(out).convert('RGB'))
    print({'width': w, 'height': h, 'bpp': bpp,
           'mean': [round(float(x),1) for x in a.reshape(-1,3).mean(0)],
           'std': round(float(a.std()),1), 'out': out})

if __name__ == '__main__':
    main()
