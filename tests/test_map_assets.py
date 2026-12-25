from pathlib import Path

import pytest
import yaml

from tools.validate_map import read_pgm_header, validate_map


PROJECT_ROOT = Path(__file__).resolve().parents[1]
MAP_YAML = PROJECT_ROOT / "existing_map" / "apartment_v9_furnished_map.yaml"


def test_existing_map_metadata_and_dimensions():
    report = validate_map(MAP_YAML)

    assert report["mode"] == "trinary"
    assert report["resolution_m_per_pixel"] == pytest.approx(0.05)
    assert report["origin"] == pytest.approx([-1.5, -3.2, 0.0])
    assert report["width_pixels"] == 333
    assert report["height_pixels"] == 278
    assert report["width_m"] == pytest.approx(16.65)
    assert report["height_m"] == pytest.approx(13.90)


def test_pgm_parser_rejects_truncated_binary_payload(tmp_path):
    broken = tmp_path / "broken.pgm"
    broken.write_bytes(b"P5\n2 2\n255\n\x00\x01")

    with pytest.raises(ValueError, match="payload"):
        read_pgm_header(broken)


@pytest.mark.parametrize("field,value", [
    ("resolution", float("nan")), ("resolution", float("inf")),
    ("origin", [1, float("inf"), 0]), ("origin", [0, 1, 0.2]),
    ("negate", 2), ("mode", "unsupported"), ("occupied_thresh", 0.1),
])
def test_map_rejects_unsupported_geometry_and_encoding(tmp_path, field, value):
    metadata = yaml.safe_load(MAP_YAML.read_text())
    metadata[field] = value
    metadata["image"] = str(MAP_YAML.parent / metadata["image"])
    path = tmp_path / "map.yaml"
    path.write_text(yaml.safe_dump(metadata))
    with pytest.raises(ValueError):
        validate_map(path)


@pytest.mark.parametrize("image", [
    b"P2\n1 1\n255\n", b"P2\n1 1\n255\n42\n", b"P5\n# unfinished header",
    b"P5\n1 1\n65535\n\x00\x00", b"P5\n1 1\n255\n\x00\x01",
])
def test_validator_rejects_images_the_runtime_cannot_use(tmp_path, image):
    path = tmp_path / "bad.pgm"
    path.write_bytes(image)
    with pytest.raises(ValueError):
        read_pgm_header(path)


def test_bathroom_fixture_and_velocity_bridge():
    """Keep the visible fixture and contact geometry co-located and prevent bypass."""
    from xml.etree import ElementTree as ET
    src = PROJECT_ROOT / 'ros2_ws/src'
    sim = src / 'xunsheng_sim'
    world = ET.parse(sim / 'worlds/apartment.world')
    toilet = world.find(".//include[name='sem_toilet_24']")
    assert toilet.findtext('uri') == 'model://official_standard_toilet'
    folder = sim / 'models/official_standard_toilet'
    link = ET.parse(folder / 'model.sdf').find('model/link')
    visual, = link.findall('visual')
    collision, = link.findall('collision')
    assert visual.findtext('pose') == collision.findtext('pose')
    def geometry(node):
        return ET.canonicalize(ET.tostring(node.find('geometry')), strip_text=True)
    assert geometry(visual) == geometry(collision)
    assert (folder / collision.findtext('geometry/mesh/uri')).is_file()
    entries = yaml.safe_load((src / 'xunsheng_robot/config/gz_bridge.yaml').read_text())
    velocity, = [row for row in entries if row['gz_topic_name'].strip('/') == 'cmd_vel']
    assert velocity['ros_topic_name'] == 'drive/guarded_cmd_vel'


def test_original_conflicts_clear_visible_mesh_with_full_robot_radius():
    """Conservatively project the entire mesh onto the floor using its COLLADA frame."""
    import math
    from xml.etree import ElementTree as ET
    import numpy as np

    sim = PROJECT_ROOT / 'ros2_ws/src/xunsheng_sim'
    world = ET.parse(sim / 'worlds/apartment.world')
    fixture = world.find(".//include[name='sem_toilet_24']")
    pose = np.fromstring(fixture.findtext('pose'), sep=' ')
    assert not pose[3:].any()
    folder = sim / 'models/official_standard_toilet'
    mesh = ET.parse(folder / 'model.sdf').find('.//collision/geometry/mesh')
    assert mesh.find('scale') is None
    dae = ET.parse(folder / mesh.findtext('uri'))
    assert dae.find('.//{*}up_axis').text == 'Z_UP'
    scale = float(dae.find('.//{*}unit').get('meter'))
    frame = np.fromstring(dae.find('.//{*}node/{*}matrix').text, sep=' ').reshape(4, 4)
    array = dae.find(".//{*}float_array[@id='Toilet-POSITION-array']")
    vertices = np.fromstring(array.text, sep=' ').reshape(-1, 3)
    xyz = (vertices @ frame[:3, :3].T + frame[:3, 3]) * scale + pose[:3]
    low = xyz.min(axis=0)[:2]
    high = xyz.max(axis=0)[:2]
    assert np.all(high - low > 0.4)
    # All ten former fixture conflicts plus the observed first impact position.
    for point in (
        (2.725, 5.825), (2.725, 5.475), (1.225, 4.975), (2.725, 4.975), (2.725, 4.525),
        (1.125, 6.525), (3.225, 5.825), (1.075, 5.225), (3.225, 5.475), (1.175, 4.575),
        (3.30223, 5.72463),
    ):
        assert math.dist(point, np.clip(point, low, high)) > 0.182


def test_bumper_envelope_matches_navigation_and_scoring():
    """Check the radial extent of the actual expanded bumper corners."""
    import math
    from xml.etree import ElementTree as ET
    xacro = pytest.importorskip('xacro')

    src = PROJECT_ROOT / 'ros2_ws/src'
    robot = src / 'xunsheng_robot/urdf/robot.urdf.xacro'
    tree = ET.fromstring(xacro.process_file(str(robot)).toxml())
    radii = []
    for collision in tree.iter('collision'):
        if not collision.get('name', '').startswith('bumper_'):
            continue
        pose = collision.find('origin')
        x, y, _ = map(float, pose.get('xyz').split())
        yaw = float(pose.get('rpy').split()[2])
        width, thickness, _ = map(float, collision.find('geometry/box').get('size').split())
        for u in (-width / 2, width / 2):
            for v in (-thickness / 2, thickness / 2):
                radii.append(math.hypot(x + u * math.cos(yaw) - v * math.sin(yaw),
                                        y + u * math.sin(yaw) + v * math.cos(yaw)))
    assert len(radii) == 48
    expected = math.ceil(max(radii) * 1000) / 1000
    planner = yaml.safe_load((src / 'xunsheng_planner/config/planner_params.yaml').read_text())
    scoring = yaml.safe_load((src / 'xunsheng_eval/config/stage7_trial.yaml').read_text())
    nav = yaml.safe_load((src / 'xunsheng_bringup/config/nav2_params.yaml').read_text())
    assert planner['robot_radius_m'] == scoring['safety']['robot_radius_m'] == expected
    for key in ('global_costmap', 'local_costmap'):
        assert nav[key][key]['ros__parameters']['robot_radius'] == expected
    assert nav['collision_monitor']['ros__parameters']['PolygonStop']['radius'] > expected
