"""Logikos patikrinimai be Webots: python3 tests/test_logic.py arba pytest tests."""

import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, "controllers", "common"), os.path.join(ROOT, "controllers", "bot")]

import site_plan as site  # noqa: E402
from site_plan import choose_zone  # noqa: E402
from vision import Blob, color_name, to_world  # noqa: E402


def blob(bottom):
    return Blob(u=160, bottom=bottom, area=100, color="red", width=320, height=240, fov=1.1)


def test_colour_names():
    # raudonos atspalvis OpenCV skalėje persivynioja per 180
    assert [color_name(h) for h in (2, 178, 60, 115, 25)] == ["red", "red", "green", "blue", "unknown"]


def test_every_slot_lies_in_its_own_zone():
    for zone in site.ZONES:
        for x, y in site.slots(zone):
            assert site.zone_at(x, y) == zone


def test_scenarios_have_every_setting():
    for name in site.SCENARIOS:
        assert set(site.scenario(name)) == set(site.DEFAULT)


def test_floor_position_of_image_centre():
    ahead, left = blob(120).floor_position()
    assert abs(ahead - (0.4275 / math.tan(0.5) + 0.05)) < 1e-9 and left == 0


def test_blob_above_horizon_has_no_floor_position():
    assert blob(0).floor_position() is not None
    assert blob(0).floor_position(body_pitch=-0.1) is None


def test_to_world_facing_west():
    x, y = to_world(-1.6, 0.0, math.pi, 1.0, 0.5)
    assert abs(x + 2.6) < 1e-9 and abs(y + 0.5) < 1e-9


def test_choose_zone():
    assert choose_zone("red", {}) == "red"
    assert choose_zone("unknown", {}) == "check"
    assert choose_zone("red", {"red": 4}) == "check"
    assert choose_zone("red", {"red": 4, "check": 4}) is None


if __name__ == "__main__":
    for name, test in list(globals().items()):
        if name.startswith("test_"):
            test()
    print("all checks passed")
