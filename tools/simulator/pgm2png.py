"""Склеить снимки экрана симулятора (128x64 PGM) в одну PNG, увеличив в 3 раза."""
import sys, zlib, struct

def read_pgm(p):
    d = open(p, 'rb').read()
    head, px = d.split(b'\n', 1)
    return px[:128 * 64]

out, files = sys.argv[1], sys.argv[2:]
S, GAP = 3, 12
W = 128 * S + 2 * GAP
H = len(files) * (64 * S + GAP) + GAP
img = [[40] * W for _ in range(H)]
for n, f in enumerate(files):
    px = read_pgm(f)
    oy = GAP + n * (64 * S + GAP)
    for y in range(64 * S):
        for x in range(128 * S):
            v = px[(y // S) * 128 + x // S]
            img[oy + y][GAP + x] = 230 if v else 10
raw = b''.join(b'\x00' + bytes(r) for r in img)
def chunk(t, d):
    c = struct.pack('>I', len(d)) + t + d
    return c + struct.pack('>I', zlib.crc32(t + d) & 0xffffffff)
png = b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', W, H, 8, 0, 0, 0, 0)) + chunk(b'IDAT', zlib.compress(raw, 9)) + chunk(b'IEND', b'')
open(out, 'wb').write(png)
