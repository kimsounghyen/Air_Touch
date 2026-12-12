"""브리지 노드의 속도 제한 함수 (rclpy 필요)."""
import math

import pytest

rclpy = pytest.importorskip('rclpy')

from av_base.openrb_bridge_node import limit_wheel_speed, ramp  # noqa: E402


def test_limit_keeps_curvature():
    v, w = limit_wheel_speed(0.3, 2.0, 0.033, 0.16, 55.0)
    assert w / v == pytest.approx(2.0 / 0.3)
    k = 60 / (2 * math.pi * 0.033)
    assert max(abs((v - w * 0.08) * k), abs((v + w * 0.08) * k)) == pytest.approx(55.0)


def test_limit_passthrough():
    assert limit_wheel_speed(0.1, 0.2, 0.033, 0.16, 55.0) == (0.1, 0.2)


def test_ramp():
    assert ramp(0.0, 1.0, 0.1) == pytest.approx(0.1)
    assert ramp(0.5, 0.0, 0.1) == pytest.approx(0.4)
    assert ramp(0.0, 0.05, 0.1) == pytest.approx(0.05)
