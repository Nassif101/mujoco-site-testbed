"""Tests of the MuJoCo site model generator: every box a static geom, the checksum, the door fixtures."""
import hashlib
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
import yaml

import generate_site_model as gsm

ROOT = Path(__file__).resolve().parents[2]
SITE = ROOT / "data/sites/construction_site_v2"
BOXES = SITE / "boxes.yaml"
COMMITTED = SITE / "site.xml"


@pytest.fixture(scope="module")
def boxes():
    return yaml.safe_load(BOXES.read_text())["boxes"]


@pytest.fixture(scope="module")
def model():
    return ET.fromstring(gsm.generate_site(BOXES))


def site_geoms(model):
    return {g.get("name"): g for g in model.iter("geom") if g.get("name", "").startswith("site/")}


def floats(text):
    return [float(v) for v in text.split()]


def test_every_box_becomes_a_geom(boxes, model):
    geoms = site_geoms(model)
    assert len(boxes) == 604
    assert len(geoms) == 604
    for box in boxes:
        g = geoms["site/" + box["name"]]
        assert g.get("type", "box") == "box"
        np.testing.assert_allclose(floats(g.get("pos")), box["center"], atol=1e-6)
        np.testing.assert_allclose(floats(g.get("size")), [s / 2 for s in box["size"]], atol=1e-6)
        yaw = box["yaw"]
        np.testing.assert_allclose(floats(g.get("quat")), [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)], atol=1e-6)


def test_geoms_collide_only_with_the_robot(model):
    for g in site_geoms(model).values():
        assert g.get("class") == "site"
    site_default = next(d for d in model.iter("default") if d.get("class") == "site").find("geom")
    assert (site_default.get("contype"), site_default.get("conaffinity"), site_default.get("group")) == ("1", "2", "0")
    ground = next(g for g in model.iter("geom") if g.get("name") == "ground")
    assert ground.get("type") == "plane"
    # the ground meets the robot's body geoms (contype 6) but not its wheels (contype 2) nor the site
    assert (ground.get("contype"), ground.get("conaffinity")) == ("8", "4")


def test_checksum_and_generator_embedded(model):
    texts = {t.get("name"): t.get("data") for t in model.iter("text")}
    assert texts["site_checksum"] == "sha256:" + hashlib.sha256(BOXES.read_bytes()).hexdigest()
    assert texts["generator"] == "generate_site_model 1"


def test_committed_model_is_current():
    assert COMMITTED.read_text() == gsm.generate_site(BOXES)


def test_the_model_is_named_after_its_site(model):
    assert model.get("model") == "construction_site_v2"  # the directory of boxes.yaml


def test_a_user_box_file(tmp_path):
    # any boxes file: a model named after the file, a static geom per box and the ground
    boxes = tmp_path / "yard.yaml"
    boxes.write_text("boxes:\n"
                     "  - {name: wall, center: [2.0, 0.0, 0.5], size: [0.2, 4.0, 1.0], yaw: 0.0}\n"
                     "  - {name: crate, center: [0.0, 2.0, 0.3], size: [0.6, 0.6, 0.6], yaw: 0.5}\n")
    model = ET.fromstring(gsm.generate_site(boxes))
    assert model.get("model") == "yard"
    assert sorted(site_geoms(model)) == ["site/crate", "site/wall"]
    assert any(g.get("name") == "ground" for g in model.iter("geom"))


# Site fixtures: (frame name, opening between the jambs m, lintel underside m).
DOORS = [("DoorFrame105", 1.05, 2.10), ("DoorFrame130", 1.30, 2.10), ("DoorR4Frame", 1.05, 2.10),
         ("DoorSFrame", 1.05, 2.10), ("DoorR1Frame", 1.30, 2.10)]  # the last two are yawed 90 degrees


def test_a_leaning_box_keeps_its_roll_and_pitch(tmp_path):
    # R = Rz(yaw) Ry(pitch) Rx(roll), as the scenarios' obstacles turn
    path = tmp_path / "lean.yaml"
    path.write_text("boxes:\n  - {name: b, center: [0, 0, 1], size: [1, 2, 0.2], yaw: 0.5, roll: 0.25, pitch: -0.1}\n"
                    "  - {name: c, center: [0, 0, 1], size: [1, 2, 0.2], yaw: 0.5, pitch: 0.3}\n")
    geoms = site_geoms(ET.fromstring(gsm.generate_site(path)))

    def rotation(yaw, pitch, roll):
        cy, sy, cp, sp, cr, sr = (f(a) for a in (yaw, pitch, roll) for f in (math.cos, math.sin))
        return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
                @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))

    def from_quat(w, x, y, z):
        return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                         [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                         [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])

    for name, angles in (("site/b", (0.5, -0.1, 0.25)), ("site/c", (0.5, 0.3, 0.0))):
        assert np.allclose(from_quat(*floats(geoms[name].get("quat"))), rotation(*angles), atol=1e-12)
    path.write_text("boxes:\n  - {name: b, center: [0, 0, 1], size: [1, 2, 0.2], yaw: 0, roll: steep}\n")
    with pytest.raises(ValueError, match="box 0 .b.: 'roll'"):
        gsm.read_boxes(path)


@pytest.mark.parametrize("frame, opening, underside", DOORS)
def test_door_fixtures(model, frame, opening, underside):
    geoms = {n.split("/")[-2] + "/" + n.split("/")[-1]: g for n, g in site_geoms(model).items()}
    jambs = [geoms[f"{frame}/proxy_{i}"] for i in (0, 1)]
    lintel = geoms[f"{frame}/proxy_2"]
    # the jambs' faces along the frame's own axis (yaw 0: x; yaw pi/2: y)
    yaw = 2 * math.atan2(floats(jambs[0].get("quat"))[3], floats(jambs[0].get("quat"))[0])
    axis = 0 if abs(math.sin(yaw)) < 0.5 else 1
    centres = sorted(floats(j.get("pos"))[axis] for j in jambs)
    half_width = floats(jambs[0].get("size"))[0]  # the jamb's local x half size lies along the frame's axis
    assert centres[1] - centres[0] - 2 * half_width == pytest.approx(opening, abs=1e-6)
    lintel_bottom = floats(lintel.get("pos"))[2] - floats(lintel.get("size"))[2]
    assert lintel_bottom == pytest.approx(underside, abs=1e-6)


def test_the_name_rule_holds_from_inside_the_site_directory(monkeypatch):
    monkeypatch.chdir(SITE)
    assert ET.fromstring(gsm.generate_site("boxes.yaml")).get("model") == "construction_site_v2"


@pytest.mark.parametrize("text, words", [
    ("boxes:\n  - {name: a, center: [0, 0, 0.5], size: [1, 1, 1], yaw: 0}\n  - {name: b, center: [0, 0, 0.5], size: [1, 1, 1]}\n",
     ["box 1", "b", "yaw"]),
    ("boxes:\n  - {name: a, center: [0, 0], size: [1, 1, 1], yaw: 0}\n", ["box 0", "center"]),
    ("boxes:\n  - {name: a, center: [0, 0, 0.5], size: [1, 1, 1], yaw: 0}\n  - {name: a, center: [2, 0, 0.5], size: [1, 1, 1], yaw: 0}\n",
     ["box 1", "a", "twice"]),
    ("crates: []\n", ["boxes"]),
    ("", ["boxes"]),
])
def test_a_bad_boxes_file_names_the_file_and_the_box(tmp_path, text, words):
    boxes = tmp_path / "bad.yaml"
    boxes.write_text(text)
    with pytest.raises(ValueError) as error:
        gsm.generate_site(boxes)
    for word in [str(boxes)] + words:
        assert word in str(error.value)
