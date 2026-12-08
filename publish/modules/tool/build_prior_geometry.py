#!/usr/bin/env python3
"""Add conservative 1/10-cell obstacle support masks to a separate terrain NPZ."""
import argparse
import hashlib
import io
import json
import os
from pathlib import Path
import zipfile

import numpy as np


def digest(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def pcd_points(path):
    header = {}
    with Path(path).open('rb') as stream:
        while True:
            line = stream.readline()
            if not line:
                raise ValueError('PCD header is truncated')
            parts = line.decode('ascii').strip().split()
            if not parts or parts[0].startswith('#'):
                continue
            header[parts[0]] = parts[1:]
            if parts[0] == 'DATA':
                offset = stream.tell()
                break
    if header['DATA'] != ['binary']:
        raise ValueError('Geometry preparation requires an uncompressed binary PCD')
    counts = list(map(int, header.get('COUNT', ['1'] * len(header['FIELDS']))))
    types = {('F', 4): '<f4', ('F', 8): '<f8', ('U', 1): 'u1',
             ('U', 2): '<u2', ('U', 4): '<u4', ('I', 4): '<i4'}
    fields = []
    for name, size, kind, count in zip(header['FIELDS'], header['SIZE'], header['TYPE'], counts):
        dtype = types[(kind, int(size))]
        fields.append((name, dtype) if count == 1 else (name, dtype, (count,)))
    dtype = np.dtype(fields)
    length = int(header.get('POINTS', [str(int(header['WIDTH'][0]) *
                 int(header['HEIGHT'][0]))])[0])
    if Path(path).stat().st_size < offset + length * dtype.itemsize:
        raise ValueError('PCD point data is truncated')
    return np.memmap(path, mode='r', offset=offset, dtype=dtype, shape=(length,))


def current(pcd, terrain, output, height):
    try:
        with np.load(output, allow_pickle=False) as data:
            meta = json.loads(data['meta'].item())
            if 'geometry_ground' not in data:
                return False
        stat = Path(pcd).stat()
        return (meta.get('geometry_format_version') == 1 and
                meta.get('geometry_source_map') == digest(terrain) and
                meta.get('geometry_source_size') == stat.st_size and
                meta.get('geometry_source_mtime_ns') == stat.st_mtime_ns and
                np.float32(meta.get('geometry_target_height', 0)) >= np.float32(height))
    except (OSError, ValueError, KeyError):
        return False


def build(pcd, terrain, output, height=1.70, minimum_height=0.03):
    if Path(terrain).resolve() == Path(output).resolve():
        raise ValueError('Output must be separate from the original terrain map')
    stat = Path(pcd).stat()
    with np.load(terrain, allow_pickle=False) as source:
        layers = {key: np.array(source[key], order='F', copy=True) for key in source.files}
    meta = json.loads(layers['meta'].item())
    if meta.get('start_index', [0, 0]) != [0, 0]:
        raise ValueError('Only normalized, non-rolling prior caches are supported')
    nx, ny = meta['size']
    res = float(meta['resolution'])
    origin = np.array(meta['position']) - np.array([nx, ny]) * res * .5
    masks = np.zeros((7, nx, ny), dtype=np.uint16)
    points = pcd_points(pcd)
    used = 0
    for begin in range(0, len(points), 250000):
        chunk = points[begin:begin + 250000]
        x, y, z = (np.asarray(chunk[key], dtype=np.float64) for key in ('x', 'y', 'z'))
        valid = np.isfinite(x + y + z)
        x, y, z = x[valid], y[valid], z[valid]
        gx, gy = (x - origin[0]) / res, (y - origin[1]) / res
        ix, iy = np.floor(gx).astype(np.int64), np.floor(gy).astype(np.int64)
        valid = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
        ix, iy, gx, gy, z = (a[valid] for a in (ix, iy, gx, gy, z))
        row, col = nx - 1 - ix, ny - 1 - iy
        elevation = layers['elevation'][row, col]
        clearance = layers['clearance'][row, col]
        valid = (np.isfinite(elevation) & np.isfinite(clearance) & (clearance < height) &
                 (z - elevation >= minimum_height) & (z - elevation <= height))
        row, col, gx, gy, ix, iy = (a[valid] for a in (row, col, gx, gy, ix, iy))
        sx = np.clip(np.floor((gx - ix) * 10).astype(np.int64), 0, 9)
        sy = np.clip(np.floor((gy - iy) * 10).astype(np.int64), 0, 9)
        bit = sx + 10 * sy
        np.bitwise_or.at(masks, (bit // 16, row, col), (1 << (bit % 16)).astype(np.uint16))
        used += len(bit)
    covered = np.any(masks != 0, axis=0)
    for group in range(7):
        layers[f'geometry_mask_{group}'] = np.asfortranarray(masks[group], dtype=np.float32)
    layers['geometry_height'] = np.asfortranarray(
        np.where(covered, height, np.nan), dtype=np.float32)
    layers['geometry_ground'] = np.array(layers['elevation'], order='F', copy=True)
    meta.update(geometry_format_version=1,
                geometry_source_map=digest(terrain), geometry_source_size=stat.st_size,
                geometry_source_mtime_ns=stat.st_mtime_ns, geometry_target_height=height)
    layers['meta'] = np.array(json.dumps(meta).encode())
    after = Path(pcd).stat()
    if (stat.st_size, stat.st_mtime_ns) != (after.st_size, after.st_mtime_ns):
        raise ValueError('PCD changed during geometry preparation')
    output = Path(output)
    temporary = output.with_name(output.name + '.tmp')
    # FastDEM's NPZ reader supports STORE entries with ordinary ZIP headers.
    with zipfile.ZipFile(temporary, 'w', compression=zipfile.ZIP_STORED) as archive:
        for name, layer in layers.items():
            stream = io.BytesIO()
            np.save(stream, layer, allow_pickle=False)
            archive.writestr(name + '.npy', stream.getvalue())
    os.replace(temporary, output)
    return {'source_points': len(points), 'support_points': used,
            'supported_cells': int(covered.sum()), 'output': str(output)}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pcd', required=True)
    parser.add_argument('--terrain', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--height', type=float, default=1.70)
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    if args.check:
        raise SystemExit(0 if current(args.pcd, args.terrain, args.output, args.height) else 1)
    print(json.dumps(build(args.pcd, args.terrain, args.output, args.height)))
