"""The reader-stall check is pure, and both shipped profiles set the limit."""

from pathlib import Path

import yaml

from succorfish_driver.succorfish_driver_node import _reader_stalled

_CONFIG = Path(__file__).resolve().parents[1] / "config"


def test_a_reader_that_has_not_started_is_not_stalled() -> None:
    assert _reader_stalled(0.0, 100.0, 10.0) is False


def test_progress_inside_the_limit_is_not_a_stall() -> None:
    assert _reader_stalled(90.0, 100.0, 10.0) is False  # exactly the limit
    assert _reader_stalled(95.0, 100.0, 10.0) is False


def test_no_progress_past_the_limit_is_a_stall() -> None:
    assert _reader_stalled(89.9, 100.0, 10.0) is True


def test_shipped_profiles_set_the_stall_limit() -> None:
    for name in ("teensy.yaml", "succorfish.yaml"):
        doc = yaml.safe_load((_CONFIG / name).read_text())
        assert doc["/**"]["ros__parameters"]["reader_stall_s"] == 10.0
