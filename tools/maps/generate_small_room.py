#!/usr/bin/env python3
"""Generate the SDF world and its navigation map from the same geometry."""
from pathlib import Path
import json
import math
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
DEST = ROOT / 'src/robot_bringup'
RES = 0.05
ORIGIN = (-4.3, -3.3)
WIDTH, HEIGHT = 172, 132

# The usable room is 8m x 6m; all obstacles extend above the laser plane.
BOXES = [
    dict(name='wall_west', x=-4.075, y=0, sx=0.15, sy=6.3, height=1.2, color='0.55 0.62 0.68 1', wall=True),
    dict(name='wall_east', x=4.075, y=0, sx=0.15, sy=6.3, height=1.2, color='0.55 0.62 0.68 1', wall=True),
    dict(name='wall_north', x=0, y=3.075, sx=8.3, sy=0.15, height=1.2, color='0.55 0.62 0.68 1', wall=True),
    dict(name='wall_south', x=0, y=-3.075, sx=8.3, sy=0.15, height=1.2, color='0.55 0.62 0.68 1', wall=True),
    dict(name='orange_box', x=-2.0, y=1.3, sx=0.9, sy=0.7, height=0.7, color='0.95 0.45 0.12 1'),
    dict(name='long_barrier', x=-1.5, y=-1.4, sx=1.5, sy=0.3, height=0.5, color='0.75 0.55 0.25 1'),
    dict(name='l_barrier_vertical', x=1.6, y=-1.2, sx=0.2, sy=1.1, height=0.8, color='0.58 0.38 0.78 1'),
    dict(name='l_barrier_horizontal', x=2.05, y=-1.65, sx=1.1, sy=0.2, height=0.8, color='0.58 0.38 0.78 1'),
]
CYLINDERS = [dict(name='teal_cylinder', x=1.5, y=1.3, radius=0.35, height=1.0, color='0.12 0.65 0.62 1')]


def element(parent, tag, text=None, **attrs):
    e = ET.SubElement(parent, tag, attrs)
    if text is not None:
        e.text = str(text)
    return e


def shape(parent, spec):
    geometry = element(parent, 'geometry')
    if 'radius' in spec:
        c = element(geometry, 'cylinder')
        element(c, 'radius', spec['radius'])
        element(c, 'length', spec['height'])
    else:
        element(element(geometry, 'box'), 'size', f"{spec['sx']} {spec['sy']} {spec['height']}")


def build():
    sdf = ET.Element('sdf', version='1.10')
    # Keep the world name used by the existing bridge and verification tools.
    world = element(sdf, 'world', name='empty')
    physics = element(world, 'physics', name='1ms', type='ignored')
    element(physics, 'max_step_size', 0.001)
    element(physics, 'real_time_factor', 1)
    for name, filename in [('Physics','physics'), ('UserCommands','user-commands'),
                           ('SceneBroadcaster','scene-broadcaster'), ('Contact','contact'),
                           ('Imu','imu'), ('Sensors','sensors')]:
        plugin = element(world, 'plugin', name='gz::sim::systems::' + name, filename='gz-sim-' + filename + '-system')
        if name == 'Sensors':
            element(plugin, 'render_engine', 'ogre2')
    element(world, 'gravity', '0 0 -9.8')
    scene = element(world, 'scene')
    element(scene, 'ambient', '0.6 0.6 0.6 1')
    element(scene, 'background', '0.85 0.88 0.92 1')
    light = element(world, 'light', name='sun', type='directional')
    element(light, 'pose', '0 0 10 0 0 0')
    element(light, 'diffuse', '0.9 0.9 0.9 1')
    element(light, 'direction', '-0.5 0.2 -1')
    element(light, 'cast_shadows', 'true')
    ground = element(world, 'model', name='ground_plane')
    element(ground, 'static', 'true')
    link = element(ground, 'link', name='link')
    for kind in ['collision', 'visual']:
        obj = element(link, kind, name=kind)
        plane = element(element(obj, 'geometry'), 'plane')
        element(plane, 'normal', '0 0 1')
        element(plane, 'size', '10 8')
        if kind == 'visual':
            material = element(obj, 'material')
            element(material, 'ambient', '0.88 0.88 0.85 1')
            element(material, 'diffuse', '0.88 0.88 0.85 1')
    for spec in BOXES + CYLINDERS:
        model = element(world, 'model', name=spec['name'])
        element(model, 'static', 'true')
        element(model, 'pose', f"{spec['x']} {spec['y']} {spec['height']/2} 0 0 0")
        link = element(model, 'link', name='link')
        shape(element(link, 'collision', name='collision'), spec)
        visual = element(link, 'visual', name='visual')
        shape(visual, spec)
        material = element(visual, 'material')
        element(material, 'ambient', spec['color'])
        element(material, 'diffuse', spec['color'])
    ET.indent(sdf)
    (DEST / 'worlds/small_room.sdf').write_text(ET.tostring(sdf, encoding='unicode') + '\n')

    pixels = bytearray()
    half = RES / 2
    for row in range(HEIGHT):
        y = ORIGIN[1] + (HEIGHT - row - 0.5) * RES
        for col in range(WIDTH):
            x = ORIGIN[0] + (col + 0.5) * RES
            # Conservatively mark every cell intersecting an obstacle footprint.
            occupied = any(abs(x - b['x']) <= b['sx']/2 + half and
                           abs(y - b['y']) <= b['sy']/2 + half for b in BOXES)
            occupied |= any(math.hypot(max(abs(x - c['x']) - half, 0),
                                      max(abs(y - c['y']) - half, 0)) <= c['radius'] for c in CYLINDERS)
            inside = -4 < x < 4 and -3 < y < 3
            pixels.append(0 if occupied else (254 if inside else 205))
    (DEST / 'maps/small_room.pgm').write_bytes(f'P5\n{WIDTH} {HEIGHT}\n255\n'.encode() + pixels)
    (DEST / 'maps/small_room.yaml').write_text(
        'image: small_room.pgm\nmode: trinary\nresolution: 0.05\norigin: [-4.3, -3.3, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    (DEST / 'worlds/small_room_geometry.json').write_text(json.dumps(
        {'room_size_m': [8,6], 'boxes': BOXES, 'cylinders': CYLINDERS}, indent=2) + '\n')
    print('Generated 8m x 6m room, four obstacle types, matching SDF and occupancy map.')

if __name__ == '__main__':
    build()
