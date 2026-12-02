#!/usr/bin/env python3
"""Decode a cubevp vtrace dump (debugfs cubevp/vtrace) and print every change of source/curve.

Record = 40 bytes, little endian: t_ns (u64), key (u32, displayed pts in 1/90000 s), curve_key (u32, pts the
applied curve was made for, 0 = none), source (u16: 1 = USER/base curve, 3 = AHEAD), index (u16),
g[48], g[80], g[112] (u16 gains), fp (u16), luma_sum (u32), pix_sum (u32).
A hole = source 1 with curve_key 0; a held curve (hold patch) = source 3 with curve_key 0.
usage: vtrace_decode.py dump.bin
"""
import collections
import struct
import sys

d = open(sys.argv[1], 'rb').read()
R = sorted(r for r in (struct.unpack_from('<QIIHHHHHHII', d, i) for i in range(0, len(d) - 39, 40)) if r[0])
t0 = R[0][0]
print(len(R), 'entries, span %.2f s' % ((R[-1][0] - t0) / 1e9))
print('sources', dict(collections.Counter(r[3] for r in R)))
prev = None
for r in R:
    sig = (r[3], r[2], r[5:8])
    if sig != prev:
        luma = r[9] / r[10] if r[10] else 0
        print('%8.3f src=%d key=%d curve=%d g=%s luma=%.0f' % ((r[0] - t0) / 1e9, r[3], r[1], r[2], r[5:8], luma))
    prev = sig
