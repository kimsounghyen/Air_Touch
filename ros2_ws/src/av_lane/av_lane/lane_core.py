"""차선 인식 핵심 알고리즘 (ROS 없이 테스트 가능)

1. 버드아이뷰(BEV): 카메라 높이·숙인 각도·내부 파라미터로 바닥 평면 → 영상 호모그래피를 계산해
   영상을 위에서 내려다본 평면도로 펴 줍니다. 그래서 1px = 고정 길이(m)라서 결과가 바로 미터 단위.
2. 흰 선 추출: 밝기 문턱값(+ 밝기 분포에 따라 자동으로 올림).
3. 슬라이딩 윈도: 아래(가까운 쪽)에서 위로 창을 옮기며 왼쪽/오른쪽 선의 점을 모음.
4. 선마다 2차식 lat = a*fwd^2 + b*fwd + c 로 맞춤 → 두 선의 가운데가 차선 중심.
   한쪽만 보이면 차선 폭의 절반만큼 옮겨서 중심을 추정.

좌표: 차량 기준 fwd(앞, m), lat(왼쪽 +, m). fwd는 렌즈 위치 기준.
"""
from dataclasses import dataclass, field
import math

import cv2
import numpy as np


@dataclass
class CameraModel:
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int
    cam_height: float           # 렌즈 높이 (m)
    pitch: float = 0.0          # 아래로 숙인 각도 (rad)

    @staticmethod
    def from_fov(width, height, hfov, cam_height, pitch=0.0):
        fx = (width / 2.0) / math.tan(hfov / 2.0)
        return CameraModel(fx, fx, width / 2.0, height / 2.0, width, height, cam_height, pitch)

    def ground_to_pixel(self, fwd, lat):
        """바닥 위 점(fwd, lat) → 영상 픽셀 (u, v). 카메라 뒤면 None"""
        c, s, h = math.cos(self.pitch), math.sin(self.pitch), self.cam_height
        zc = fwd * c + h * s
        if zc <= 1e-6:
            return None
        yc = h * c - fwd * s
        xc = -lat
        return self.fx * xc / zc + self.cx, self.fy * yc / zc + self.cy


@dataclass
class LaneParams:
    fwd_min: float = 0.28        # BEV 범위: 렌즈 앞 거리 (m)
    fwd_max: float = 1.00
    lat_max: float = 0.50        # 좌우 ±(m)
    res: float = 0.005           # BEV 해상도 (m/px)
    lane_width: float = 0.40     # 차선 폭 (흰 선 중심 사이, m)
    white_thresh: int = 170      # 흰색 문턱값(0~255)
    n_windows: int = 10
    window_half_w: float = 0.06  # 윈도 반폭 (m)
    min_pix: int = 15            # 선 하나로 인정할 최소 픽셀 수
    lookahead: float = 0.45      # 목표점 거리 (렌즈 기준 m)


@dataclass
class LaneResult:
    ok: bool = False
    center_lat: float = 0.0      # 목표 거리에서 차선 중심의 좌우 위치 (m, 왼쪽 +)
    heading: float = 0.0         # 차선 중심 방향 (rad, 왼쪽 +)
    left: object = None          # 다항식 계수 (np.poly1d) 또는 None
    right: object = None
    debug: np.ndarray = field(default=None, repr=False)


class LaneDetector:
    def __init__(self, cam: CameraModel, p: LaneParams = LaneParams()):
        self.cam = cam
        self.p = p
        self.bev_h = int(round((p.fwd_max - p.fwd_min) / p.res))
        self.bev_w = int(round(2 * p.lat_max / p.res))
        self.H = self._homography()
        self.prev_center = 0.0

    # BEV 픽셀 (col, row) ↔ 바닥 좌표: row 0 = fwd_max(먼 쪽), col 0 = lat_max(왼쪽)
    def bev_to_ground(self, col, row):
        return self.p.fwd_max - row * self.p.res, self.p.lat_max - col * self.p.res

    def ground_to_bev(self, fwd, lat):
        return (self.p.lat_max - lat) / self.p.res, (self.p.fwd_max - fwd) / self.p.res

    def _homography(self):
        p = self.p
        corners = [(p.fwd_max, p.lat_max), (p.fwd_max, -p.lat_max),
                   (p.fwd_min, -p.lat_max), (p.fwd_min, p.lat_max)]
        src = np.float32([self.cam.ground_to_pixel(f, l) for f, l in corners])
        dst = np.float32([self.ground_to_bev(f, l) for f, l in corners])
        return cv2.getPerspectiveTransform(src, dst)

    def birdseye(self, bgr):
        if bgr.shape[1] != self.cam.width or bgr.shape[0] != self.cam.height:
            bgr = cv2.resize(bgr, (self.cam.width, self.cam.height))
        return cv2.warpPerspective(bgr, self.H, (self.bev_w, self.bev_h), flags=cv2.INTER_LINEAR,
                                   borderMode=cv2.BORDER_CONSTANT, borderValue=0)

    def white_mask(self, bev_bgr):
        hls = cv2.cvtColor(bev_bgr, cv2.COLOR_BGR2HLS)
        light, sat = hls[:, :, 1], hls[:, :, 2]
        valid = light > 0
        thr = self.p.white_thresh
        if valid.any():   # 조명이 밝으면 문턱값을 자동으로 올림
            vals = light[valid]
            thr = max(thr, int(np.mean(vals) + 2.5 * np.std(vals)))
            thr = min(thr, 240)
        mask = ((light >= thr) & (sat < 120)).astype(np.uint8) * 255
        return cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))

    def _start_cols(self, mask):
        """아래쪽 1/3 열 히스토그램에서 왼쪽/오른쪽 선의 시작 열 찾기 (이전 중심 근처 우선)"""
        p = self.p
        hist = mask[self.bev_h * 2 // 3:, :].sum(0).astype(np.float32)
        hist = np.convolve(hist, np.ones(5) / 5, mode='same')
        res = []
        for side in (+1, -1):   # +1 왼쪽 선, -1 오른쪽 선
            exp_lat = self.prev_center + side * p.lane_width / 2
            exp_col, _ = self.ground_to_bev(p.fwd_min, exp_lat)
            span = int(0.6 * p.lane_width / p.res / 2 + 0.5)
            lo, hi = int(max(0, exp_col - span)), int(min(self.bev_w, exp_col + span))
            if hi - lo < 3 or hist[lo:hi].max() < 255 * 3:
                res.append(None)
            else:
                res.append(lo + int(np.argmax(hist[lo:hi])))
        return res

    def _track(self, mask, col0):
        p = self.p
        if col0 is None:
            return None
        ys, xs = np.nonzero(mask)
        win_h = self.bev_h // p.n_windows
        hw = int(p.window_half_w / p.res)
        col = col0
        keep = []
        for i in range(p.n_windows):
            y_hi = self.bev_h - i * win_h
            y_lo = y_hi - win_h
            sel = (ys >= y_lo) & (ys < y_hi) & (xs >= col - hw) & (xs < col + hw)
            idx = np.nonzero(sel)[0]
            keep.append(idx)
            if len(idx) > 5:
                col = int(np.mean(xs[idx]))
        idx = np.concatenate(keep)
        if len(idx) < p.min_pix:
            return None
        fwd, lat = self.bev_to_ground(xs[idx].astype(np.float64), ys[idx].astype(np.float64))
        spread = fwd.max() - fwd.min()
        deg = 2 if spread > 0.25 else 1
        return np.poly1d(np.polyfit(fwd, lat, deg)), (xs[idx], ys[idx])

    def process(self, bgr, want_debug=True):
        p = self.p
        bev = self.birdseye(bgr)
        mask = self.white_mask(bev)
        cl, cr = self._start_cols(mask)
        L = self._track(mask, cl)
        R = self._track(mask, cr)
        # 두 선이 같은 선을 잡은 경우 (간격이 너무 좁음) → 이전 중심에 가까운 쪽만 남김
        if L and R:
            gap = L[0](p.lookahead) - R[0](p.lookahead)
            if gap < 0.5 * p.lane_width:
                if abs(L[0](p.lookahead) - p.lane_width / 2 - self.prev_center) < \
                        abs(R[0](p.lookahead) + p.lane_width / 2 - self.prev_center):
                    R = None
                else:
                    L = None
        res = LaneResult(left=L[0] if L else None, right=R[0] if R else None)
        la = p.lookahead
        if L and R:
            c = (L[0] + R[0]) / 2
            res.ok = True
        elif L:
            c = L[0] - p.lane_width / 2
            res.ok = True
        elif R:
            c = R[0] + p.lane_width / 2
            res.ok = True
        if res.ok:
            res.center_lat = float(c(la))
            res.heading = float(math.atan(np.polyder(c)(la)))
            self.prev_center = float(np.clip(c(p.fwd_min), -p.lane_width, p.lane_width))
        else:
            self.prev_center *= 0.9
        if want_debug:
            dbg = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR) // 3 + bev // 2
            for tr, color in ((L, (255, 80, 80)), (R, (80, 80, 255))):
                if tr:
                    dbg[tr[1][1], tr[1][0]] = color
            if res.ok:
                for f in np.linspace(p.fwd_min, p.fwd_max, 30):
                    u, v = self.ground_to_bev(f, float(c(f)))
                    cv2.circle(dbg, (int(u), int(v)), 1, (0, 255, 0), -1)
                u, v = self.ground_to_bev(la, res.center_lat)
                cv2.circle(dbg, (int(u), int(v)), 5, (0, 255, 255), 2)
            u0, _ = self.ground_to_bev(0, 0)
            cv2.line(dbg, (int(u0), 0), (int(u0), self.bev_h), (128, 128, 128), 1)
            res.debug = dbg
        return res
