#!/usr/bin/env python3
"""Quick binary STL inspector: prints triangle count and bounding box."""
import struct
import sys
from pathlib import Path


def inspect(path):
    p = Path(path)
    if not p.exists():
        print('Missing:', path)
        return
    with p.open('rb') as f:
        header = f.read(80)
        count_bytes = f.read(4)
        if len(count_bytes) < 4:
            print('Not a binary STL or file too small')
            return
        tri_count = struct.unpack('<I', count_bytes)[0]
        print(f'Triangles: {tri_count}')
        minx = miny = minz = float('inf')
        maxx = maxy = maxz = float('-inf')
        for i in range(tri_count):
            data = f.read(50)
            if len(data) < 50:
                print('Unexpected EOF at triangle', i)
                break
            # each triangle: normal(3f) v1(3f) v2(3f) v3(3f) attr(2B)
            vals = struct.unpack('<12fH', data)
            # vertices are vals[3:12]
            vx = [vals[3], vals[6], vals[9]]
            vy = [vals[4], vals[7], vals[10]]
            vz = [vals[5], vals[8], vals[11]]
            for x, y, z in zip(vx, vy, vz):
                minx = min(minx, x); miny = min(miny, y); minz = min(minz, z)
                maxx = max(maxx, x); maxy = max(maxy, y); maxz = max(maxz, z)
        print('Bounds:')
        print(f'  x: {minx:.6f} .. {maxx:.6f}')
        print(f'  y: {miny:.6f} .. {maxy:.6f}')
        print(f'  z: {minz:.6f} .. {maxz:.6f}')


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print('Usage: check_stl.py file.stl')
        sys.exit(1)
    inspect(sys.argv[1])
