"""합성 영상으로 차선 인식 검증: 바닥에 흰 선 2개를 투영해 그리고 중심 위치를 맞히는지 확인"""
import math

import cv2
import numpy as np
import pytest

from av_lane.lane_core import CameraModel, LaneDetector, LaneParams


def render(cam, lines, line_w=0.03):
    """lines: [(lat0, curvature)] 바닥 위 선을 영상에 그림. lat = lat0 + 0.5*curv*fwd^2"""
    img = np.full((cam.height, cam.width, 3), 64, np.uint8)
    for lat0, curv in lines:
        pts_l, pts_r = [], []
        for f in np.linspace(0.2, 2.0, 200):
            lat = lat0 + 0.5 * curv * f * f
            a = cam.ground_to_pixel(f, lat + line_w / 2)
            b = cam.ground_to_pixel(f, lat - line_w / 2)
            if a and b:
                pts_l.append(a)
                pts_r.append(b)
        poly = np.array(pts_l + pts_r[::-1], np.int32)
        cv2.fillPoly(img, [poly], (255, 255, 255))
    return img


@pytest.mark.parametrize('offset', [0.0, 0.05, -0.07])
@pytest.mark.parametrize('pitch', [0.0, 0.26])
def test_straight_lane_center(offset, pitch):
    cam = CameraModel.from_fov(320, 240, 1.36, 0.1482, pitch)
    det = LaneDetector(cam, LaneParams())
    det.prev_center = offset
    img = render(cam, [(offset + 0.2, 0.0), (offset - 0.2, 0.0)])
    r = det.process(img)
    assert r.ok
    assert r.left is not None and r.right is not None
    assert r.center_lat == pytest.approx(offset, abs=0.02)
    assert abs(r.heading) < 0.08


def test_curve_heading_sign():
    cam = CameraModel.from_fov(320, 240, 1.36, 0.1482, 0.0)
    det = LaneDetector(cam, LaneParams())
    curv = 1.0 / 0.7                     # 반지름 0.7m 왼쪽 커브
    img = render(cam, [(0.2, curv), (-0.2, curv)])
    r = det.process(img)
    assert r.ok
    la = det.p.lookahead
    assert r.center_lat == pytest.approx(0.5 * curv * la * la, abs=0.03)
    assert r.heading > 0.3


def test_single_line_fallback():
    cam = CameraModel.from_fov(320, 240, 1.36, 0.1482, 0.0)
    det = LaneDetector(cam, LaneParams())
    img = render(cam, [(-0.2, 0.0)])     # 오른쪽 선만
    r = det.process(img)
    assert r.ok and r.left is None and r.right is not None
    assert r.center_lat == pytest.approx(0.0, abs=0.03)


def test_no_lane():
    cam = CameraModel.from_fov(320, 240, 1.36, 0.1482, 0.0)
    det = LaneDetector(cam, LaneParams())
    r = det.process(np.full((240, 320, 3), 64, np.uint8))
    assert not r.ok


def test_ground_projection_center():
    cam = CameraModel.from_fov(320, 240, 1.36, 0.15, 0.0)
    u, v = cam.ground_to_pixel(1.0, 0.0)
    assert u == pytest.approx(160)
    assert v == pytest.approx(120 + cam.fy * 0.15)
    assert cam.ground_to_pixel(-1.0, 0.0) is None or math.isfinite(u)
