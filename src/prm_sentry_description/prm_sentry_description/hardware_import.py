"""Read-only neutral-CAD/mesh and physical-property gates; never load native SLDASM.

Passing preparation does not establish as-built calibration or controls compatibility.
"""
import hashlib
import math
from pathlib import Path
import struct


def finite_vector(value, length):
    return isinstance(value, list) and len(value) == length and all(type(v) in (int,float) and math.isfinite(v) for v in value)


def determinant(m):
    return m[0][0]*(m[1][1]*m[2][2]-m[1][2]*m[2][1])-m[0][1]*(m[1][0]*m[2][2]-m[1][2]*m[2][0])+m[0][2]*(m[1][0]*m[2][1]-m[1][1]*m[2][0])


def physical_inertia(matrix):
    if not isinstance(matrix, list) or len(matrix) != 3 or not all(finite_vector(row,3) for row in matrix): return False
    scale = max(abs(v) for row in matrix for v in row)
    if scale <= 0: return False
    m = [[v/scale for v in row] for row in matrix]
    if any(abs(m[i][j]-m[j][i]) > 1e-9 for i in range(3) for j in range(3)): return False
    if m[0][0] <= 0 or m[0][0]*m[1][1]-m[0][1]**2 <= 0 or determinant(m) <= 0: return False
    # J=(trace(I)/2)Id-I must be PSD: equivalent to principal-moment triangle inequalities.
    trace = sum(m[i][i] for i in range(3))/2
    j = [[trace-m[i][i] if i==k else -m[i][k] for k in range(3)] for i in range(3)]
    return all(j[i][i] >= -1e-10 for i in range(3)) and all(j[i][i]*j[k][k]-j[i][k]**2 >= -1e-10 for i in range(3) for k in range(i+1,3)) and determinant(j) >= -1e-10


def stl_bounds(path, scale, xyz_rpy):
    if not math.isfinite(scale) or scale <= 0 or not finite_vector(xyz_rpy,6): raise ValueError('Explicit positive mesh scale and finite transform required')
    path = Path(path)
    if path.stat().st_size > 200*1024*1024: raise ValueError('Mesh too large for this preparation tool; decimate deliberately')
    raw = path.read_bytes(); vertices = []
    count = struct.unpack_from('<I',raw,80)[0] if len(raw)>=84 else 0
    if count and 84+count*50 == len(raw):
        for n in range(count):
            values = struct.unpack_from('<12fH',raw,84+n*50)
            vertices.extend((values[i],values[i+1],values[i+2]) for i in (3,6,9))
    else:
        text = raw.decode('ascii')
        if not text.lstrip().lower().startswith('solid') or 'endsolid' not in text.lower(): raise ValueError('Invalid STL')
        for line in text.splitlines():
            tokens = line.split()
            if tokens and tokens[0].lower()=='vertex':
                if len(tokens)!=4: raise ValueError('Invalid STL vertex')
                vertices.append(tuple(map(float,tokens[1:])))
    if not vertices or len(vertices)%3 or not all(math.isfinite(v) for p in vertices for v in p): raise ValueError('Invalid/nonfinite STL geometry')
    x,y,z,roll,pitch,yaw = xyz_rpy
    cr,sr,cp,sp,cy,sy = math.cos(roll),math.sin(roll),math.cos(pitch),math.sin(pitch),math.cos(yaw),math.sin(yaw)
    rotation = [[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr], [sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]]
    transformed = [tuple((x,y,z)[i]+sum(rotation[i][j]*p[j]*scale for j in range(3)) for i in range(3)) for p in vertices]
    return dict(minimum=[min(p[i] for p in transformed) for i in range(3)],
                maximum=[max(p[i] for p in transformed) for i in range(3)], triangles=len(vertices)//3)


def validate_import(data, cad_root):
    root = Path(cad_root).resolve(); issues = []
    if not isinstance(data,dict) or data.get('schema_version')!=1: raise ValueError('Expected hardware-import schema_version=1')
    if data.get('runtime_units')!='m_kg_s' or data.get('cad_length_units') not in ('mm','m'): raise ValueError('Explicit CAD and runtime units required')
    geometry_issues = []
    source = data.get('neutral_assembly', {}) or {}
    if not source.get('file'):
        geometry_issues.append('Complete neutral assembly export not provided')
    else:
        path = (root/source['file']).resolve()
        if not path.is_relative_to(root) or not path.is_file(): geometry_issues.append('Neutral assembly path absent/outside CAD root')
        else:
            content = path.read_bytes()
            if not content.lstrip().startswith(b'ISO-10303-21;'): geometry_issues.append('Neutral assembly is not STEP text')
            if source.get('sha256') != hashlib.sha256(content).hexdigest(): geometry_issues.append('Neutral assembly provenance SHA256 missing/mismatched')
    parts = data.get('rigid_parts', [])
    bounds = {}
    if not isinstance(parts,list) or not parts: geometry_issues.append('No transformed rigid collision meshes provided')
    else:
        names = set()
        for part in parts:
            name = part.get('name','')
            if not name or name in names: raise ValueError('Invalid/duplicate rigid part')
            names.add(name)
            try:
                path = (root/part['collision_stl']).resolve()
                if not path.is_relative_to(root): raise ValueError('Mesh outside CAD root')
                if part.get('sha256') != hashlib.sha256(path.read_bytes()).hexdigest(): raise ValueError('Mesh SHA256 missing/mismatched')
                bounds[name] = stl_bounds(path, .001 if data['cad_length_units']=='mm' else 1., part['mesh_to_base_xyz_rpy'])
            except (KeyError, OSError, ValueError) as error: geometry_issues.append(f'{name}: {error}')
    mass = data.get('mass_properties', {}) or {}
    dynamics = type(mass.get('mass_kg')) in (float,int) and math.isfinite(mass['mass_kg']) and mass['mass_kg']>0 and \
        finite_vector(mass.get('center_of_mass_m'),3) and physical_inertia(mass.get('inertia_kg_m2')) and \
        mass.get('inertia_reference')=='center_of_mass_base_axes' and bool(mass.get('operating_configuration'))
    mounts = data.get('sensor_mounts')
    sensors = isinstance(mounts,dict) and all(name in mounts and finite_vector(mounts[name].get('xyz_rpy_m_rad'),6) and
        mounts[name].get('parent') in ('base_link','gimbal_yaw_link','gimbal_pitch_link') for name in ('lidar_mount_link','imu_link'))
    issues.extend(geometry_issues)
    if not dynamics: issues.append('Operating mass/COM/physically valid inertia and reference/configuration unverified')
    if not sensors: issues.append('LiDAR/selected IMU parent frames and transforms unverified')
    return dict(geometry_ready=not geometry_issues, dynamics_ready=bool(dynamics), sensor_mounts_ready=bool(sensors),
                ready_for_hardware_profile=not issues, blockers=issues, transformed_mesh_bounds_m=bounds,
                warning='Preparation only; does not modify the simulator, infer CAD mates, or calibrate controls/traction')
