"""first_match: the SendCommand reply matcher (no ROS spin, no hardware)."""

import re

from succorfish_driver.succorfish_driver_node import first_match


def test_first_match_finds_earliest():
    lines = ["#TO", "#R001T10", "#R002T20"]
    assert first_match(lines, re.compile(r"T\d+")) == "#R001T10"


def test_first_match_no_hit_returns_none():
    assert first_match(["#TO", "junk"], re.compile(r"^#R\d{3}T\d+$")) is None
