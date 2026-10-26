"""Attach evaluation without changing any physical geometry or sensor frames."""
from pathlib import Path
import xml.etree.ElementTree as ET


def instrument_contacts(sdf, world_path, profile, output_directory=None):
    root = ET.fromstring(sdf)
    model = root.find('model')
    world = ET.parse(world_path).find('world')
    if model is None or world is None:
        raise ValueError('Collision instrumentation requires one robot and one world')
    world_name = world.get('name')
    floors = {'training': ('floor', 'solid', 'solid'), 'maze': ('ground_plane', 'link', 'collision')}
    if world_name not in floors:
        raise ValueError('Unreviewed world: explicitly identify its normal ground collision first')
    ground_model, ground_link, ground_collision = floors[world_name]
    ground = world.find(f"model[@name='{ground_model}']/link[@name='{ground_link}']/collision[@name='{ground_collision}']")
    if ground is None:
        raise ValueError('Configured ground collision is absent from the world')
    shapes = {link.get('name')+'::'+collision.get('name')
              for link in model.findall('link') for collision in link.findall('collision')}
    if profile == 'provisional_omni':
        supports = {f'proxy_support_{index}::sliding_contact' for index in range(4)}
    elif profile == 'provisional_diff_drive':
        supports = {'left_wheel::wheel', 'right_wheel::wheel', 'front_caster::caster', 'rear_caster::caster'}
    else:
        raise ValueError('Unreviewed robot profile: identify normal ground supports first')
    if not supports <= shapes:
        raise ValueError('Configured support collisions are absent from the robot')
    if any(plugin.get('name') == 'prm_sentry_sim::CollisionMonitor' for plugin in model.findall('plugin')):
        raise ValueError('Duplicate collision monitor')
    monitor = ET.SubElement(model, 'plugin', name='prm_sentry_sim::CollisionMonitor',
                            filename='libprm_collision_monitor.so')
    for tag, value in [('world_name', world_name), ('profile_name', profile),
                       ('ground_collision', '::'.join((world_name, *floors[world_name])))]:
        ET.SubElement(monitor, tag).text = value
    for shape in sorted(shapes):
        ET.SubElement(monitor, 'robot_collision').text = shape
    for support in sorted(supports):
        ET.SubElement(monitor, 'support_collision').text = support
    if output_directory is not None:
        if not str(output_directory).strip():
            raise ValueError('Collision output directory cannot be empty')
        ET.SubElement(monitor, 'output_directory').text = str(Path(output_directory).expanduser().resolve())
    return ET.tostring(root, encoding='unicode')
