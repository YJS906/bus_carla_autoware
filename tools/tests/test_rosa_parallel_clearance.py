"""Right-positive lane coordinates, in metres."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from plot_rosa_geometry import interval


def test_front_wheel_slice_at_lineup_is_infeasible():
    low, high = interval(-1.87547, -1.94726, 1.94727, 2.41825, .12, .40)
    assert low == pytest.approx(.19179)
    assert high == pytest.approx(.07098)
    assert low-high == pytest.approx(.12081)


def test_body_alone_would_indicate_a_false_fit():
    low, high = interval(-1.87547, -1.59, 1.59, 2.41825, .12, .40)
    assert low < 0 < high


def test_asymmetric_clearance_exact_fit():
    assert interval(-2.2, -2, 1.8, 2.2, .2, .4) == pytest.approx((0,0))
