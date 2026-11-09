import hashlib
import math
from pathlib import Path
import pytest
import yaml
from prm_sentry_description.hardware_import import physical_inertia,stl_bounds,validate_import


def test_physical_inertia_is_more_than_positive_diagonals():
    assert physical_inertia([[2.5,.5,0],[.5,2.5,0],[0,0,3]])
    assert not physical_inertia([[1,0,0],[0,1,0],[0,0,3]])
    assert not physical_inertia([[1,2,0],[2,1,0],[0,0,1]])
    assert not physical_inertia([[1,float('nan'),0],[0,1,0],[0,0,1]])


def test_mesh_units_transform_provenance_and_pending_manifest(tmp_path):
    mesh=tmp_path/'part.stl'
    mesh.write_text('solid p\n facet normal 0 0 1\n outer loop\n vertex 0 0 0\n vertex 1000 0 0\n vertex 0 1000 0\n endloop\n endfacet\nendsolid p\n')
    bounds=stl_bounds(mesh,.001,[1,2,3,0,0,math.pi/2])
    assert bounds['minimum']==pytest.approx([0,2,3]) and bounds['maximum']==pytest.approx([1,3,3])
    source=tmp_path/'robot.step';source.write_text('ISO-10303-21;\nEND-ISO-10303-21;\n')
    data=dict(schema_version=1,runtime_units='m_kg_s',cad_length_units='mm',
        neutral_assembly=dict(file='robot.step',sha256=hashlib.sha256(source.read_bytes()).hexdigest()),
        rigid_parts=[dict(name='base',collision_stl='part.stl',sha256=hashlib.sha256(mesh.read_bytes()).hexdigest(),mesh_to_base_xyz_rpy=[0]*6)],
        mass_properties=dict(mass_kg=20,center_of_mass_m=[0,0,0],inertia_kg_m2=[[1,0,0],[0,1,0],[0,0,1]],inertia_reference='center_of_mass_base_axes',operating_configuration='test-only fixture'),
        sensor_mounts={name:dict(parent='base_link',xyz_rpy_m_rad=[0]*6) for name in ('lidar_mount_link','imu_link')})
    assert validate_import(data,tmp_path)['ready_for_hardware_profile']
    data['neutral_assembly']['sha256']='bad'
    assert not validate_import(data,tmp_path)['geometry_ready']
    data['neutral_assembly']={};data['rigid_parts']=[];data['mass_properties']={};data['sensor_mounts']=None
    result=validate_import(data,tmp_path)
    assert not result['ready_for_hardware_profile'] and len(result['blockers'])>=3
