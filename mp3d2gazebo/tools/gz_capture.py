#!/usr/bin/env python3
"""Parse `gz topic -e -u <camera image topic>` text output and save a PNG.

The message is text-format protobuf with the image bytes C-escaped inside
data: "..." (PixelFormat 3 = RGB_INT8, 2 = L_INT8). Saves the first frame.

Usage: gz_capture.py <raw_text_file> <out.png>
"""
import json, sys
import numpy as np
from PIL import Image

def unescape(s, i):
    """Unescape C string starting after opening quote; return (bytes, next_index)."""
    out = bytearray()
    n = len(s)
    while i < n:
        c = s[i]
        if c == '\\':
            i += 1
            if i >= n: break
            d = s[i]
            if d in '01234567':
                j = i; val = 0; k = 0
                while j < n and k < 3 and s[j] in '01234567':
                    val = val*8 + (ord(s[j])-48); j += 1; k += 1
                out.append(val & 0xff); i = j
            else:
                mp = {'n':10,'t':9,'r':13,'\\':92,'"':34,"'":39,'a':7,'b':8,'f':12,'v':11}
                out.append(mp.get(d, ord(d))); i += 1
        elif c == '"':
            return bytes(out), i+1
        else:
            out.append(ord(c)); i += 1
    return bytes(out), i

def main():
    src, out = sys.argv[1], sys.argv[2]
    s = open(src, 'r', errors='replace').read()
    k = s.find('image {')
    if k < 0:
        print(json.dumps({'ok': False, 'error': 'no image message'})); sys.exit(1)
    seg = s[k:]
    def field(name):
        p = seg.find(name + ':')
        if p < 0: return None
        e = p + len(name) + 1
        j = e
        while j < len(seg) and seg[j] in ' \t': j += 1
        e2 = j
        while e2 < len(seg) and (seg[e2].isdigit()): e2 += 1
        return int(seg[j:e2]) if e2 > j else None
    w = field('width'); h = field('height'); fmt = field('pixel_format'); step = field('step')
    dp = seg.find('data: "')
    if dp < 0:
        print(json.dumps({'ok': False, 'error': 'no data field'})); sys.exit(1)
    data, _ = unescape(seg, dp + len('data: "'))
    ch = 3 if fmt == 3 else (1 if fmt in (1, 2) else 4)
    if len(data) < w*h*ch:
        print(json.dumps({'ok': False, 'error': f'short data {len(data)} < {w*h*ch}'})); sys.exit(1)
    arr = np.frombuffer(data[:w*h*ch], dtype=np.uint8).reshape(h, w, ch)
    if ch == 1:
        img = Image.fromarray(arr[:, :, 0], 'L').convert('RGB')
    elif ch == 3:
        img = Image.fromarray(arr, 'RGB')
    else:
        img = Image.fromarray(arr[:, :, :3], 'RGB')
    img.save(out)
    a = np.asarray(img)
    stats = {'ok': True, 'width': w, 'height': h, 'pixel_format': fmt,
             'mean': float(a.mean()), 'std': float(a.std()),
             'nonblank': bool(a.std() > 5.0), 'out': out}
    print(json.dumps(stats))

if __name__ == '__main__':
    main()
