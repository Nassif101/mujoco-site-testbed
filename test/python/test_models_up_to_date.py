"""The committed generated files equal what their generators write now: the URDF from description/urdf, the test site
from its boxes file. (The robot and site models have their own checks in the generator tests.)"""
from pathlib import Path

import generate_site_model as gsm
import mobile_manipulator as urdf

ROOT = Path(__file__).resolve().parents[2]


def test_urdf_is_current():
    assert (ROOT / "data/robot/mobile_manipulator.urdf").read_bytes() == urdf.urdf_text().encode()  # bytes: LF endings too


def test_urdf_meshes_exist():
    # package://mujoco_site_testbed/<path> is data/<path> in the source tree (the package installs data/ as its share)
    text = urdf.urdf_text()
    uris = {part.split('"')[0] for part in text.split('filename="package://mujoco_site_testbed/')[1:]}
    assert uris, "no mesh references"
    assert [u for u in sorted(uris) if not (ROOT / "data" / u).is_file()] == []


def test_test_site_is_current():
    assert (ROOT / "test/data/two_boxes.site.xml").read_bytes() == gsm.generate_site(ROOT / "test/data/two_boxes.yaml").encode()
