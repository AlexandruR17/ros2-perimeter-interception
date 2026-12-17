"""The committed world files must match the generator output."""

import os
import xml.etree.ElementTree as ET

from perimeter_defense_world.generate_world import FENCE_MESH_VISIBILITY_FLAG, world_sdf
from perimeter_defense_world.geometry import load_layout

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ZONES = os.path.join(PKG, 'config', 'zones.yaml')


def test_committed_worlds_up_to_date():
    layout = load_layout(ZONES)
    for night, suffix in ((False, 'day'), (True, 'night')):
        for lite in (False, True):
            name = f'fob3_{suffix}{"_lite" if lite else ""}.sdf'
            with open(os.path.join(PKG, 'worlds', name), encoding='utf-8') as f:
                assert f.read() == world_sdf(layout, night, lite=lite), f'{name} is stale'


def test_lite_world_keeps_everything_the_sensors_see():
    layout = load_layout(ZONES)
    full, lite = ET.fromstring(world_sdf(layout)), ET.fromstring(world_sdf(layout, lite=True))
    names = lambda root: {m.get('name') for m in root.iter('model')}   # noqa: E731
    assert names(full) - names(lite) == {'windbreaks'}
    assert lite.find('world/scene/shadows').text == 'false'
    assert len(list(full.iter('collision'))) == len(list(lite.iter('collision')))


def test_world_is_valid_xml_with_all_models():
    layout = load_layout(ZONES)
    root = ET.fromstring(world_sdf(layout))
    names = {m.get('name') for m in root.iter('model')}
    for obstacle in layout.obstacles():
        assert obstacle.name in names
    assert 'perimeter_fence' in names


def test_real_time_factor_is_one():
    root = ET.fromstring(world_sdf(load_layout(ZONES)))
    assert float(root.find('world/physics/real_time_factor').text) == 1.0


def test_fence_mesh_hidden_from_lidar():
    root = ET.fromstring(world_sdf(load_layout(ZONES)))
    flags = [int(v.find('visibility_flags').text) for v in root.iter('visual')
             if v.find('visibility_flags') is not None]
    assert flags and all(f == FENCE_MESH_VISIBILITY_FLAG for f in flags)
    # The robot lidar mask must exclude exactly that bit.
    mask = 4294967293
    assert mask & FENCE_MESH_VISIBILITY_FLAG == 0


def test_decor_is_scenery_only():
    """The decor must be visible to the eye and invisible to the sensors."""
    layout = load_layout(ZONES)
    decor = [m for m in ET.fromstring(world_sdf(layout)).iter('model') if m.get('name') == 'fob3_decor']
    assert len(decor) == 1
    visuals = list(decor[0].iter('visual'))
    assert len(visuals) >= 40
    assert not list(decor[0].iter('collision'))
    for visual in visuals:
        flags = visual.find('visibility_flags')
        assert flags is not None, visual.get('name')
        assert int(flags.text, 16) == FENCE_MESH_VISIBILITY_FLAG


def test_vehicle_meshes_are_shipped_with_their_attribution():
    """perimeter_defense_sim/vehicles.py asks for these by model:// URI."""
    model = os.path.join(PKG, 'models', 'fob3_vehicles')
    for name in ('meshes/pickup.dae', 'meshes/pioneer_chassis.dae', 'meshes/pioneer_wheel.dae',
                 'materials/textures/pickup_diffuse.jpg', 'materials/textures/wheels2.jpg',
                 'meshes/pickup_diffuse.jpg', 'meshes/wheels2.jpg',
                 'model.config', 'THIRD_PARTY.md'):
        assert os.path.getsize(os.path.join(model, *name.split('/'))) > 0, name
    # pickup.dae names its textures by bare file name, and Gazebo looks for such a
    # name beside the mesh: the copy there is what the renderer actually finds.
    for texture in ('pickup_diffuse.jpg', 'wheels2.jpg'):
        with open(os.path.join(model, 'meshes', texture), 'rb') as f:
            beside_mesh = f.read()
        with open(os.path.join(model, 'materials', 'textures', texture), 'rb') as f:
            assert beside_mesh == f.read(), texture
    with open(os.path.join(model, 'THIRD_PARTY.md'), encoding='utf-8') as f:
        notice = f.read()
    assert 'Creative Commons Attribution 3.0' in notice
    assert 'osrf/gazebo_models' in notice
