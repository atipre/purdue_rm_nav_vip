"""Expand a numeric YAML profile into SDF and matching fixed sensor URDF.

No Xacro dependency: string.Template is sufficient for this single drive profile.
The SDF is authoritative for physics. URDF exposes only base and sensor mounts.
"""
import math
from pathlib import Path
from string import Template
import xml.etree.ElementTree as ET

import yaml


def load_profile(path):
    p = yaml.safe_load(Path(path).read_text())
    if p.get('profile') != 'provisional_diff_drive':
        raise ValueError('Only provisional_diff_drive is implemented')
    for key in ('length', 'width', 'height', 'mass', 'base_height',
                'wheel_radius', 'wheel_width', 'wheel_separation', 'wheel_mass',
                'caster_radius', 'caster_x', 'scan_rate', 'imu_rate'):
        value = p[key]
        if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f'{key} must be finite and positive')
    for key in ('lidar_pose', 'imu_pose'):
        if len(p[key]) != 6 or not all(isinstance(x, (float, int)) and math.isfinite(x) for x in p[key]):
            raise ValueError(f'{key} must have six finite numbers')
    if p['base_height'] <= p['height'] / 2:
        raise ValueError('Body collision must clear the floor')
    if p['wheel_separation'] <= p['width'] + p['wheel_width']:
        raise ValueError('Wheel collisions overlap the body')
    if p['caster_x'] + p['caster_radius'] >= p['length'] / 2:
        raise ValueError('Casters must fit below body')
    return p


def render_model(p, template_path):
    v = dict(p)
    m, length, width, height = (p[k] for k in ('mass', 'length', 'width', 'height'))
    v.update(ixx=m*(width**2+height**2)/12,
             iyy=m*(length**2+height**2)/12, izz=m*(length**2+width**2)/12)
    # Model origin is base_link; nominal lowest collision z is -base_height.
    wheels = []
    r, w, wm = (p[k] for k in ('wheel_radius', 'wheel_width', 'wheel_mass'))
    for side, sign in (('left', 1), ('right', -1)):
        wheels.append(f'''
        <link name="{side}_wheel">
          <pose>0 {sign*p['wheel_separation']/2} {r-p['base_height']} 0 0 0</pose>
          <inertial><mass>{wm}</mass><inertia>
            <ixx>{wm*(3*r*r+w*w)/12}</ixx><iyy>{wm*r*r/2}</iyy>
            <izz>{wm*(3*r*r+w*w)/12}</izz></inertia></inertial>
          <collision name="wheel"><pose>0 0 0 1.5707963267948966 0 0</pose>
            <geometry><cylinder><radius>{r}</radius><length>{w}</length></cylinder></geometry>
            <surface><friction><ode><mu>1</mu><mu2>1</mu2></ode></friction></surface>
          </collision>
          <visual name="wheel"><pose>0 0 0 1.5707963267948966 0 0</pose>
            <geometry><cylinder><radius>{r}</radius><length>{w}</length></cylinder></geometry>
          </visual>
        </link>
        <joint name="{side}_wheel_joint" type="revolute">
          <parent>base_link</parent><child>{side}_wheel</child>
          <axis><xyz>0 1 0</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis>
        </joint>''')
    cr = p['caster_radius']
    for side, sign in (('front', 1), ('rear', -1)):
        wheels.append(f'''
        <link name="{side}_caster">
          <pose>{sign*p['caster_x']} 0 {cr-p['base_height']} 0 0 0</pose>
          <inertial><mass>0.1</mass><inertia><ixx>{0.04*cr*cr}</ixx>
            <iyy>{0.04*cr*cr}</iyy><izz>{0.04*cr*cr}</izz></inertia></inertial>
          <collision name="caster"><geometry><sphere><radius>{cr}</radius></sphere></geometry>
            <surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface>
          </collision>
          <visual name="caster"><geometry><sphere><radius>{cr}</radius></sphere></geometry></visual>
        </link>
        <joint name="{side}_caster_joint" type="fixed"><parent>base_link</parent><child>{side}_caster</child></joint>''')
    v['running_gear'] = ''.join(wheels)
    v['lidar_pose'] = ' '.join(map(str, p['lidar_pose']))
    v['imu_pose'] = ' '.join(map(str, p['imu_pose']))
    sdf = Template(Path(template_path).read_text()).substitute(v)
    ET.fromstring(sdf)
    robot = ET.Element('robot', name=p['profile'])
    ET.SubElement(robot, 'link', name='base_link')
    for sensor in ('lidar', 'imu'):
        ET.SubElement(robot, 'link', name=sensor+'_link')
        joint = ET.SubElement(robot, 'joint', name=sensor+'_mount', type='fixed')
        ET.SubElement(joint, 'parent', link='base_link')
        ET.SubElement(joint, 'child', link=sensor+'_link')
        pose = p[sensor+'_pose']
        ET.SubElement(joint, 'origin', xyz=' '.join(map(str, pose[:3])), rpy=' '.join(map(str, pose[3:])))
    return sdf, ET.tostring(robot, encoding='unicode')
