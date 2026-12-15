#!/usr/bin/env python3
"""Wrap a gzip'd kernel Image in a legacy U-Boot uImage header.

Our loader (load_kernel/uImage.c) only checks the magic, then decompresses
(ih_comp != 0) to ih_load and jumps there. The header mirrors the vendor
uImage (os 5 = Linux, arch 0x13, type 2 = kernel, comp 1 = gzip).
usage: mkuimage.py <Image.gz> <load/entry addr hex> <name> <out>
"""
import struct
import sys
import time
import zlib

src, addr, name, out = sys.argv[1], int(sys.argv[2], 16), sys.argv[3], sys.argv[4]
data = open(src, 'rb').read()
assert data[:2] == b'\x1f\x8b', 'input is not gzip'

def header(hcrc):
    return struct.pack('>7I4B32s', 0x27051956, hcrc, int(time.time()), len(data),
                       addr, addr, zlib.crc32(data) & 0xffffffff,
                       5, 0x13, 2, 1, name.encode()[:31])

h = header(0)
h = header(zlib.crc32(h) & 0xffffffff)
open(out, 'wb').write(h + data)
print('%s: %d bytes, load/entry 0x%08x, name %s' % (out, len(h) + len(data), addr, name))
