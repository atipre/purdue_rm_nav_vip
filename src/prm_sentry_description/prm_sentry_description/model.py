"""Expand numeric YAML profiles into SDF and matching fixed-geometry URDF.

No Xacro dependency: omni uses ElementTree and the legacy profile a small template.
The SDF is authoritative for physics. The omni URDF shares its rigid structure.
"""
import math
from pathlib import Path
from string import Template
import xml.etree.ElementTree as ET

import yaml


def load_profile(path):
    p = yaml.safe_load(Path(path).read_text())
    if not isinstance(p, dict):
        raise ValueError('Profile must be a YAML mapping')
    if p.get('profile') == 'provisional_omni':
        return validate_omni(p)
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


def render_model(p, template_path=None, *, planar_odometry=False):
    if p['profile'] == 'provisional_omni':
        return render_omni(p, planar_odometry=planar_odometry)
    if planar_odometry:
        raise ValueError('Planar base_footprint odometry requires the omni profile')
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
          <visual name="wheel_visual"><pose>0 0 0 1.5707963267948966 0 0</pose>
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
          <visual name="caster_visual"><geometry><sphere><radius>{cr}</radius></sphere></geometry></visual>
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


def positive(value, name):
    if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value) or value <= 0:
        raise ValueError(f'{name} must be finite and positive')


def numeric_vector(value, length, name):
    if not isinstance(value, list) or len(value) != length or not all(
            not isinstance(x, bool) and isinstance(x, (float, int)) and math.isfinite(x) for x in value):
        raise ValueError(f'{name} must have {length} finite numbers')


def validate_omni(p):
    for name in ('length', 'width', 'height', 'mass', 'base_height', 'support_radius',
                 'support_x', 'support_y', 'support_mass', 'wheel_visual_radius',
                 'scan_rate', 'imu_rate', 'max_linear_speed', 'max_angular_speed',
                 'command_timeout', 'backend_timeout', 'velocity_gain', 'max_acceleration',
                 'yaw_torque_gain', 'max_torque'):
        positive(p.get(name), name)
    if p['base_height'] <= p['height']/2 or p['support_radius'] >= p['base_height']:
        raise ValueError('Body must clear floor and support centers must be below base')
    if p['support_x'] >= p['length']/2 or p['support_y'] > p['width']/2:
        raise ValueError('Support centers must fit under chassis')
    if p['backend_timeout'] <= p['command_timeout']:
        raise ValueError('Backend watchdog must allow the gate watchdog to expire first')
    parts, mounts = p.get('parts'), p.get('mounts')
    if not isinstance(parts, dict) or not isinstance(mounts, dict):
        raise ValueError('parts and mounts must be mappings')
    required = {'tower_link', 'gimbal_yaw_link', 'gimbal_pitch_link'}
    if not required <= parts.keys() or not {'lidar_mount_link', 'camera_mount_link', 'imu_link', 'debug_scan_link'} <= mounts.keys():
        raise ValueError('Missing required structure or sensor frames')
    all_names = {'base_link', *parts, *mounts}
    if len(all_names) != 1+len(parts)+len(mounts):
        raise ValueError('Duplicate link names')
    entries = {**parts, **mounts}
    for name, item in entries.items():
        if not isinstance(name, str) or not name.replace('_', '').isalnum():
            raise ValueError('Link names must be alphanumeric with underscores')
        numeric_vector(item.get('pose'), 6, name+'.pose')
        if item.get('parent') not in all_names:
            raise ValueError(f'{name}: unknown parent')
        visited, parent = {name}, item['parent']
        while parent != 'base_link':
            if parent not in entries:
                raise ValueError(f'{name}: unknown ancestor')
            if parent in visited:
                raise ValueError('Frame tree has a cycle')
            visited.add(parent)
            parent = entries[parent]['parent']
        if name in parts:
            numeric_vector(item.get('size'), 3, name+'.size')
            for dim in item['size']:
                positive(dim, name+'.size')
            positive(item.get('mass'), name+'.mass')
    return p


def text_element(parent, tag, value):
    e = ET.SubElement(parent, tag)
    e.text = ' '.join(map(str, value)) if isinstance(value, (list, tuple)) else str(value)
    return e


def render_omni(p, *, planar_odometry=False):
    """Single rigid omni proxy; shared SDF/URDF geometry and explicit mount tree."""
    validate_omni(p)
    if planar_odometry and ('base_footprint' in p['parts'] or 'base_footprint' in p['mounts']):
        raise ValueError('base_footprint is reserved for the virtual planar navigation frame')
    root = ET.Element('sdf', version='1.8')
    model = ET.SubElement(root, 'model', name='provisional_sentry', canonical_link='base_link')
    robot = ET.Element('robot', name=p['profile'])
    links = {}

    def box(name, parent, pose, size, mass, color='0.55 0.55 0.58 1', collision=True):
        link = ET.SubElement(model, 'link', name=name)
        links[name] = link
        visual_link = ET.SubElement(robot, 'link', name=name)
        if parent:
            text_element(link, 'pose', pose).set('relative_to', parent)
            joint = ET.SubElement(model, 'joint', name=name+'_joint', type='fixed')
            text_element(joint, 'parent', parent); text_element(joint, 'child', name)
            joint = ET.SubElement(robot, 'joint', name=name+'_joint', type='fixed')
            ET.SubElement(joint, 'parent', link=parent); ET.SubElement(joint, 'child', link=name)
            ET.SubElement(joint, 'origin', xyz=' '.join(map(str, pose[:3])), rpy=' '.join(map(str, pose[3:])))
        # Lightweight mass for empty mount links is explicit and included in total_mass.
        inertial = ET.SubElement(link, 'inertial'); text_element(inertial, 'mass', mass)
        inertia = ET.SubElement(inertial, 'inertia')
        dims = size or [0.01]*3
        for axis, a, b in [('ixx', 1, 2), ('iyy', 0, 2), ('izz', 0, 1)]:
            text_element(inertia, axis, mass*(dims[a]**2+dims[b]**2)/12)
        if size:
            for tag in (['visual', 'collision'] if collision else ['visual']):
                item = ET.SubElement(link, tag, name=name+'_'+tag)
                text_element(ET.SubElement(ET.SubElement(item, 'geometry'), 'box'), 'size', size)
                if tag == 'visual':
                    material = ET.SubElement(item, 'material')
                    text_element(material, 'ambient', color); text_element(material, 'diffuse', color)
                # URDF geometry uses attributes; all geometry uses identical local origin.
                uitem = ET.SubElement(visual_link, tag)
                ET.SubElement(ET.SubElement(uitem, 'geometry'), 'box', size=' '.join(map(str, size)))
                if tag == 'visual':
                    mat = ET.SubElement(uitem, 'material', name=name+'_color')
                    ET.SubElement(mat, 'color', rgba=color)
        return link

    base = box('base_link', None, None, [p['length'], p['width'], p['height']], p['mass'], '0.65 0.52 0.24 1')
    for name, part in p['parts'].items():
        box(name, part['parent'], part['pose'], part['size'], part['mass'])
    for name, mount in p['mounts'].items():
        box(name, mount['parent'], mount['pose'], None, 0.001)
    if planar_odometry:
        # Virtual navigation frame only; no added physical link, mass or contact.
        frame = ET.SubElement(model, 'frame', name='base_footprint', attached_to='base_link')
        text_element(frame, 'pose', [0, 0, -p['base_height'], 0, 0, 0]).set('relative_to', 'base_link')
        ET.SubElement(robot, 'link', name='base_footprint')
        joint = ET.SubElement(robot, 'joint', name='planar_base_joint', type='fixed')
        ET.SubElement(joint, 'parent', link='base_footprint')
        ET.SubElement(joint, 'child', link='base_link')
        ET.SubElement(joint, 'origin', xyz=f"0 0 {p['base_height']}", rpy='0 0 0')
    # Four freely sliding spherical contacts, NOT a measured wheel arrangement.
    # Decorative double-row wheels expose the photographic cue without claiming kinematics.
    for index, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        name = f'proxy_support_{index}'
        radius = p['support_radius']
        link = box(name, 'base_link', [sx*p['support_x'], sy*p['support_y'], radius-p['base_height'], 0, 0, 0], None, p['support_mass'])
        inertia = link.find('inertial/inertia')
        for e in inertia:
            e.text = str(0.4*p['support_mass']*radius**2)
        contact = ET.SubElement(link, 'collision', name='sliding_contact')
        text_element(ET.SubElement(ET.SubElement(contact, 'geometry'), 'sphere'), 'radius', radius)
        ode = ET.SubElement(ET.SubElement(ET.SubElement(contact, 'surface'), 'friction'), 'ode')
        text_element(ode, 'mu', 0); text_element(ode, 'mu2', 0)
        for row in (-1, 1):
            wheel = ET.SubElement(link, 'visual', name=f'wheel_row_{row}')
            text_element(wheel, 'pose', [0, row*0.018, p['wheel_visual_radius']-radius, math.pi/2, 0, 0])
            cyl = ET.SubElement(ET.SubElement(wheel, 'geometry'), 'cylinder')
            text_element(cyl, 'radius', p['wheel_visual_radius']); text_element(cyl, 'length', 0.025)

    def sensor(name, kind, frame, topic, rate):
        result = ET.SubElement(links[frame], 'sensor', name=name, type=kind)
        text_element(result, 'ignition_frame_id', frame)
        text_element(result, 'topic', topic); text_element(result, 'always_on', 'true')
        text_element(result, 'update_rate', rate)
        return result
    laser = sensor('debug_planar_scan', 'gpu_lidar', 'debug_scan_link', '/sim/scan', p['scan_rate'])
    lidar = ET.SubElement(laser, 'lidar')
    horizontal = ET.SubElement(ET.SubElement(lidar, 'scan'), 'horizontal')
    for tag, value in [('samples', 720), ('resolution', 1), ('min_angle', -math.pi), ('max_angle', math.pi)]:
        text_element(horizontal, tag, value)
    ranges = ET.SubElement(lidar, 'range')
    for tag, value in [('min', 0.10), ('max', 12.0), ('resolution', 0.01)]:
        text_element(ranges, tag, value)
    sensor('provisional_imu', 'imu', 'imu_link', '/sim/imu', p['imu_rate'])
    total_mass = p['mass']+sum(x['mass'] for x in p['parts'].values())+4*p['support_mass']+0.001*len(p['mounts'])
    drive = ET.SubElement(model, 'plugin', filename='libprm_guarded_omni_drive.so', name='prm_sentry_sim::GuardedOmniDrive')
    text_element(drive, 'topic', '/sim/chassis/cmd_vel'); text_element(drive, 'total_mass', total_mass)
    for name in ('max_linear_speed', 'max_angular_speed', 'velocity_gain', 'max_acceleration', 'yaw_torque_gain', 'max_torque'):
        text_element(drive, name, p[name])
    text_element(drive, 'command_timeout', p['backend_timeout'])
    if planar_odometry:
        text_element(drive, 'odom_child_frame', 'base_footprint')
    gt = ET.SubElement(model, 'plugin', filename='ignition-gazebo-odometry-publisher-system', name='ignition::gazebo::systems::OdometryPublisher')
    for tag, value in [('odom_frame', 'world'), ('robot_base_frame', 'base_link'),
                       ('odom_topic', '/sim/ground_truth'), ('tf_topic', '/sim/ground_truth_tf_unused'),
                       ('dimensions', 3), ('odom_publish_frequency', 50)]:
        text_element(gt, tag, value)
    ET.indent(root); ET.indent(robot)
    return ET.tostring(root, encoding='unicode'), ET.tostring(robot, encoding='unicode')
