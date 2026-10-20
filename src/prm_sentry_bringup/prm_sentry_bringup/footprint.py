"""Conservative XY envelope of the generated fixed omni collision geometry."""
import itertools
import math
import xml.etree.ElementTree as ET


def multiply(a, b):
    return [[sum(a[i][k]*b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def rotate(matrix, v):
    return [sum(matrix[i][j]*v[j] for j in range(3)) for i in range(3)]


def transform(values):
    x, y, z, r, p, a = values
    cr, sr, cp, sp, ca, sa = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(a), math.sin(a)
    return [[ca*cp, ca*sp*sr-sa*cr, ca*sp*cr+sa*sr],
            [sa*cp, sa*sp*sr+ca*cr, sa*sp*cr-ca*sr], [-sp, cp*sr, cp*cr]], [x, y, z]


def compose(parent, local):
    rotation = multiply(parent[0], local[0])
    shift = rotate(parent[0], local[1])
    return rotation, [shift[i]+parent[1][i] for i in range(3)]


def collision_footprint(sdf):
    model = ET.fromstring(sdf).find('model')
    resolved = {'__model__': transform([0]*6)}
    pending = {link.attrib['name']: link for link in model.findall('link')}
    while pending:
        progress = False
        for name, link in list(pending.items()):
            pose = link.find('pose')
            parent = pose.get('relative_to', '__model__') if pose is not None else '__model__'
            if parent not in resolved:
                continue
            local = transform(list(map(float, pose.text.split())) if pose is not None else [0]*6)
            resolved[name] = compose(resolved[parent], local)
            del pending[name]; progress = True
        if not progress:
            raise ValueError('Unsupported/unresolved collision frame graph')
    points = []
    for link in model.findall('link'):
        for collision in link.findall('collision'):
            pose = collision.find('pose')
            if pose is not None and pose.get('relative_to'):
                raise ValueError('Collision-specific named poses need resolution')
            local = transform(list(map(float, pose.text.split())) if pose is not None else [0]*6)
            rotation, translation = compose(resolved[link.attrib['name']], local)
            geometry = collision.find('geometry')
            if geometry.find('box') is not None:
                half = [float(x)/2 for x in geometry.findtext('box/size').split()]
                for signs in itertools.product((-1, 1), repeat=3):
                    p = rotate(rotation, [a*b for a, b in zip(half, signs)])
                    points.append((p[0]+translation[0], p[1]+translation[1]))
            elif geometry.find('sphere') is not None:
                radius = float(geometry.findtext('sphere/radius'))
                points.extend((translation[0]+sx*radius, translation[1]+sy*radius) for sx, sy in itertools.product((-1, 1), repeat=2))
            else:
                raise ValueError('Unsupported footprint geometry')
    xmin, xmax = min(p[0] for p in points), max(p[0] for p in points)
    ymin, ymax = min(p[1] for p in points), max(p[1] for p in points)
    return [[xmin, ymin], [xmax, ymin], [xmax, ymax], [xmin, ymax]]
