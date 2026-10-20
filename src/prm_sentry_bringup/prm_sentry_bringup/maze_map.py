"""Rasterize the official maze's preserved, axis-aligned collision boxes.

No runtime world data enters perception. This is an offline static map asset.
"""
import argparse
import hashlib
import math
from pathlib import Path
import xml.etree.ElementTree as ET


def pose(element):
    values = list(map(float, element.findtext('pose', '0 0 0 0 0 0').split()))
    if len(values) != 6 or not all(math.isfinite(x) for x in values) or any(abs(x) > 1e-12 for x in values[3:]):
        raise ValueError('Only unrotated finite poses are supported; do not silently approximate ramps')
    if element.find('pose') is not None and element.find('pose').get('relative_to'):
        raise ValueError('Named pose references need explicit resolution')
    return values[:3]


def collision_boxes(world_path):
    world = ET.parse(world_path).find('world')
    if world is None or world.findall('.//include') or world.findall('.//mesh') or world.findall('.//heightmap'):
        raise ValueError('Expected a self-contained plane/box maze')
    boxes = []
    for model in world.findall('model'):
        if model.findtext('static') not in ('true', '1'):
            raise ValueError('Static map cannot include moving models')
        if model.findall('model'):
            raise ValueError('Nested models need explicit pose resolution')
        mp = pose(model)
        for link in model.findall('link'):
            lp = pose(link)
            for collision in link.findall('collision'):
                cp = pose(collision)
                geometry = collision.find('geometry')
                if geometry.find('plane') is not None:
                    continue
                if geometry.find('box') is None:
                    raise ValueError('Unrecognized collision geometry')
                size = list(map(float, geometry.findtext('box/size').split()))
                if len(size) != 3 or not all(math.isfinite(v) and v > 0 for v in size):
                    raise ValueError('Invalid collision box dimensions')
                xyz = [a+b+c for a, b, c in zip(mp, lp, cp)]
                boxes.append((xyz[0]-size[0]/2, xyz[1]-size[1]/2,
                              xyz[0]+size[0]/2, xyz[1]+size[1]/2))
    if not boxes:
        raise ValueError('No static obstacles found')
    return boxes


def rasterize(boxes, resolution=0.05, origin=(-10.5, -10.5), width=420, height=420):
    if resolution <= 0 or not math.isfinite(resolution) or width <= 0 or height <= 0:
        raise ValueError('Invalid grid dimensions')
    # Outside the 20 x 20 m maze is unknown; inside is known static free space.
    pixels = bytearray([205])*(width*height)
    for row in range(height):
        y = origin[1]+(height-row-0.5)*resolution
        for col in range(width):
            x = origin[0]+(col+0.5)*resolution
            if -10 < x < 10 and -10 < y < 10:
                pixels[row*width+col] = 254
    # Conservative cell/box intersection preserves the original 1 cm outer walls.
    for xmin, ymin, xmax, ymax in boxes:
        lo_x = max(0, math.floor((xmin-origin[0])/resolution))
        hi_x = min(width-1, math.floor((xmax-origin[0])/resolution))
        lo_y = max(0, math.floor((ymin-origin[1])/resolution))
        hi_y = min(height-1, math.floor((ymax-origin[1])/resolution))
        for y in range(lo_y, hi_y+1):
            row = height-1-y  # PGM row 0 is north; map origin is southwest.
            for x in range(lo_x, hi_x+1):
                pixels[row*width+x] = 0
    return pixels


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--world', required=True, type=Path)
    parser.add_argument('--out-dir', required=True, type=Path)
    args = parser.parse_args()
    boxes = collision_boxes(args.world)
    pixels = rasterize(boxes)
    args.out_dir.mkdir(parents=True, exist_ok=True)
    (args.out_dir/'maze.pgm').write_bytes(b'P5\n420 420\n255\n'+pixels)
    # 205 must remain between thresholds after map_server's 1 - pixel/255
    # conversion; free_thresh=0.25 would incorrectly turn unknown into free.
    (args.out_dir/'maze.yaml').write_text('image: maze.pgm\nmode: trinary\nresolution: 0.05\norigin: [-10.5, -10.5, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    digest = hashlib.sha256(args.world.read_bytes()).hexdigest()
    (args.out_dir/'PROVENANCE.txt').write_text(
        f'Offline collision projection of TurtleBot4 maze, Apache-2.0.\nSource world SHA256: {digest}\n'
        'Cell/box intersection is conservative. No robot inflation is baked into this map.\n')
    print(f'Generated maze map from {len(boxes)} collision boxes; world SHA256 {digest}')


if __name__ == '__main__':
    main()
