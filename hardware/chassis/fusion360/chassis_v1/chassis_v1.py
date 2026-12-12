# -*- coding: utf-8 -*-
"""자율주행차 샤시 v1 — Fusion 360 스크립트

Fusion 360 > 유틸리티 > 추가 기능(Scripts and Add-Ins) > 스크립트 탭 > "+" 로 이 폴더(chassis_v1)를 추가하고 실행하세요.
새 디자인 문서에 아래를 만듭니다.
  - 직접 만드는 부품(판 3장, XL430 브래킷 2개, 라이다·웹캠 마운트, 볼캐스터 스페이서 2개, M3 서포트)을 Fusion 스케치·돌출로 모델링
  - 구매 부품(XL430, 바퀴, 볼캐스터, 배터리, 전원 PCB, Jetson+J401, OpenRB-150, XL4015, YDLIDAR X4 PRO, 웹캠, 안테나)은
    같은 폴더의 purchased_parts.step 을 불러와 참조용으로 배치
  - 판 두께, 서포트 길이 같은 값은 사용자 파라미터(수정 > 파라미터 변경)로 만들어 돌출 거리와 연결

좌표: X 앞(+), Y 왼쪽(+), Z 위. 단위 mm. 원점 = 두 바퀴 축 바로 아래 바닥.
"""
import adsk.core, adsk.fusion, traceback, os

# ---------------- 치수 (mm) ----------------
T = 3.0                    # 판 두께
BRK_T = 3.0                # 브래킷 윗판 두께
S12, S23 = 45.0, 55.0      # M3 서포트 길이
P1 = 33.0 + 28.5 / 2 + BRK_T   # 1층 판 아랫면 50.25
P2 = P1 + T + S12              # 98.25
P3 = P2 + T + S23              # 156.25
CAST_H = 20.0
SPACER = P1 - CAST_H           # 30.25
LM_H = 12.0                    # 라이다 마운트 높이
XL_H, XL_D = 46.5, 34.0
XL_XC = 11.25 - XL_H / 2       # 모터 본체 중심 X (-12)
XL_YC = 160 / 2 - 18 / 2 - 4.5 - 3.0 - XL_D / 2   # 46.5
BAT_Y = -38.0
CAM_X = 90.0

ST12 = [(x, y) for x in (-92, 92) for y in (-58, 58)]
ST23 = [(x, y) for x in (-62, 62) for y in (-58, 58)]
PCB_HOLES = [(dx, 30 + dy) for dx in (-43.5, 43.5) for dy in (-26, 26)]
CASTER_HOLES = [(cx + dx, 0) for cx in (-72, 72) for dx in (-20, 20)]
BRK_M3 = [(XL_XC + dx, s * XL_YC + dy) for s in (1, -1) for dx in (-30, 30) for dy in (-12, 12)]
J_HOLES = [(-96 + a, -50 + b) for a, b in [(3.7, 3.7), (3.7, 95.7), (62.3, 3.7), (62.3, 95.7)]]
RB_HOLES = [(32 + dx, dy) for dx in (-9.5, 9.5) for dy in (-30, 30)]
BUCK_HOLES = [(62 + dx, dy) for dx in (-10.5, 10.5) for dy in (-23, 23)]
CAM_HOLES = [(CAM_X - 4, -15), (CAM_X - 4, 15)]
LM_M3 = [(dx, dy) for dx in (-30, 30) for dy in (-30, 30)]
ANT = [(-66, 42), (-66, -42)]
LID_HOLES = [(-39.9, 0), (38.6, 13.0), (38.6, -13.0)]

PARAMS = [  # 이름, 값, 설명
    ("plate_t", T, "샤시 판 두께"),
    ("bracket_t", BRK_T, "모터 브래킷 윗판 두께 (M2.6x6 셀프태핑 기준)"),
    ("standoff_12", S12, "1->2층 M3 서포트 길이"),
    ("standoff_23", S23, "2->3층 M3 서포트 길이"),
    ("spacer_h", SPACER, "볼캐스터 스페이서 높이"),
    ("lidar_mount_h", LM_H, "라이다 마운트 높이"),
]

app = adsk.core.Application.get()
ui = app.userInterface


def cm(v):
    return v / 10.0


def pt(x, y, z=0.0):
    return adsk.core.Point3D.create(cm(x), cm(y), cm(z))


def vin(v):
    """숫자(mm) 또는 파라미터 식(str)"""
    if isinstance(v, str):
        return adsk.core.ValueInput.createByString(v)
    return adsk.core.ValueInput.createByString("{:.4f} mm".format(v))


class Part:
    """하나의 컴포넌트. 로컬 좌표에서 만들고 occurrence 변환으로 제자리에 놓음."""

    def __init__(self, root, name, x=0.0, y=0.0, z=0.0):
        m = adsk.core.Matrix3D.create()
        m.translation = adsk.core.Vector3D.create(cm(x), cm(y), cm(z))
        self.occ = root.occurrences.addNewComponent(m)
        self.comp = self.occ.component
        self.comp.name = name
        self.body = None

    def sketch(self, z=0.0):
        c = self.comp
        if abs(z) < 1e-9:
            plane = c.xYConstructionPlane
        else:
            pi = c.constructionPlanes.createInput()
            pi.setByOffset(c.xYConstructionPlane, vin(z))
            plane = c.constructionPlanes.add(pi)
        return c.sketches.add(plane)

    def extrude(self, sk, dist, op, all_profiles=True):
        profs = adsk.core.ObjectCollection.create()
        if all_profiles:
            for i in range(sk.profiles.count):
                profs.add(sk.profiles.item(i))
        else:
            profs.add(sk.profiles.item(0))
        ei = self.comp.features.extrudeFeatures.createInput(profs, op)
        ei.setDistanceExtent(False, vin(dist))
        if op != adsk.fusion.FeatureOperations.NewBodyFeatureOperation and self.body is not None:
            ei.participantBodies = [self.body]
        f = self.comp.features.extrudeFeatures.add(ei)
        if self.body is None and f.bodies.count:
            self.body = f.bodies.item(0)
        return f

    # --- 모양 ---
    def box(self, cx, cy, lx, ly, z, h, op):
        sk = self.sketch(z)
        sk.sketchCurves.sketchLines.addCenterPointRectangle(pt(cx, cy), pt(cx + lx / 2, cy + ly / 2))
        return self.extrude(sk, h, op)

    def holes(self, pts, d, z, h):
        if not pts:
            return
        sk = self.sketch(z)
        for (x, y) in pts:
            sk.sketchCurves.sketchCircles.addByCenterRadius(pt(x, y), cm(d / 2))
        self.extrude(sk, h, CUT)

    def circle_cut(self, cx, cy, r, z, h):
        self.holes([(cx, cy)], 2 * r, z, h)

    def rect_cut(self, cx, cy, lx, ly, z, h):
        self.box(cx, cy, lx, ly, z, h, CUT)

    def slot_cut(self, cx, cy, lx, ly, z, h):
        """장공: 긴 쪽 방향으로 양끝이 둥근 홈 (lx, ly = 전체 길이·폭)"""
        sk = self.sketch(z)
        L = sk.sketchCurves.sketchLines
        C = sk.sketchCurves.sketchCircles
        if lx >= ly:
            r = ly / 2
            L.addCenterPointRectangle(pt(cx, cy), pt(cx + lx / 2 - r, cy + r))
            C.addByCenterRadius(pt(cx - lx / 2 + r, cy), cm(r))
            C.addByCenterRadius(pt(cx + lx / 2 - r, cy), cm(r))
        else:
            r = lx / 2
            L.addCenterPointRectangle(pt(cx, cy), pt(cx + r, cy + ly / 2 - r))
            C.addByCenterRadius(pt(cx, cy - ly / 2 + r), cm(r))
            C.addByCenterRadius(pt(cx, cy + ly / 2 - r), cm(r))
        self.extrude(sk, h, CUT)

    def fillet_vertical(self, r, half_x, half_y):
        """외곽 네 모서리의 세로 모서리만 둥글게"""
        if self.body is None:
            return
        edges = adsk.core.ObjectCollection.create()
        for e in self.body.edges:
            a, b = e.startVertex.geometry, e.endVertex.geometry
            if abs(a.x - b.x) < 1e-6 and abs(a.y - b.y) < 1e-6 and \
                    abs(abs(a.x) - cm(half_x)) < 1e-4 and abs(abs(a.y) - cm(half_y)) < 1e-4:
                edges.add(e)
        if edges.count:
            fi = self.comp.features.filletFeatures.createInput()
            fi.addConstantRadiusEdgeSet(edges, vin(r), True)
            self.comp.features.filletFeatures.add(fi)


def color(part, rgb, name):
    """바디에 단순 색 입히기 (외관 라이브러리의 Paint 복사)"""
    try:
        des = adsk.fusion.Design.cast(app.activeProduct)
        ap = des.appearances.itemByName(name)
        if ap is None:
            lib = app.materialLibraries.itemByName("Fusion 360 Appearance Library")
            base = lib.appearances.itemByName("Paint - Enamel Glossy (Yellow)")
            ap = des.appearances.addByCopy(base, name)
            for p in ap.appearanceProperties:
                if isinstance(p, adsk.core.ColorProperty) and p.id in ("opaque_albedo", "generic_diffuse"):
                    p.value = adsk.core.Color.create(rgb[0], rgb[1], rgb[2], 255)
        for b in part.comp.bRepBodies:
            b.appearance = ap
    except Exception:
        pass  # 외관 이름이 언어판마다 달라도 형상은 그대로


def make_plate(root, name, L, W, z, holes, slots, rects=()):
    p = Part(root, name, 0, 0, z)
    p.box(0, 0, L, W, 0, "plate_t", NEW)
    p.fillet_vertical(10, L / 2, W / 2)
    groups = {}
    for d, pts in holes:
        groups.setdefault(d, []).extend(pts)
    for d, pts in groups.items():
        p.holes(pts, d, 0, "plate_t")
    for (sx, sy, lx, ly) in slots:
        p.slot_cut(sx, sy, lx, ly, 0, "plate_t")
    for (rx, ry, lx, ly) in rects:
        p.rect_cut(rx, ry, lx, ly, 0, "plate_t")
    color(p, (200, 208, 214), "chassis_plate")
    return p


def make_standoffs(root, name, pts, z, length_param):
    p = Part(root, name, 0, 0, z)
    sk = p.sketch(0)
    for (x, y) in pts:
        sk.sketchCurves.sketchCircles.addByCenterRadius(pt(x, y), cm(2.75))
    p.extrude(sk, length_param, NEW)
    color(p, (180, 180, 172), "standoff_metal")
    return p


def make_bracket(root, side):
    nm = "모터 브래킷 " + ("왼쪽" if side > 0 else "오른쪽")
    p = Part(root, nm, XL_XC, side * XL_YC, P1 - BRK_T)
    p.box(0, 0, 70, 38, 0, "bracket_t", NEW)
    p.fillet_vertical(4, 35, 19)
    p.box(-15, -side * (XL_D / 2 + 1.0), 12, 2.0, -10, 10, JOIN)        # 안쪽 정렬 립 (아이들러·커넥터 피해 뒤쪽만)
    p.box(-XL_H / 2 - 1.0, 0, 2.0, XL_D - 4, -6, 6, JOIN)                  # 뒤쪽 멈춤턱
    p.holes([(dx, dy) for dx in (-30, 30) for dy in (-12, 12)], 3.3, 0, "bracket_t")
    # XL430 옆면 탭 구멍 (ROBOTIS 공식 신형 STEP 실측: 혼 축 기준 X -28 / -4, 두께 가운데 기준 ±6) -> M2.6 통과 Ø2.9
    p.holes([(dx, dy) for dx in (-16, 8) for dy in (-6, 6)], 2.9, 0, "bracket_t")
    color(p, (250, 140, 40), "printed_orange")
    return p


def make_caster_spacer(root, cx):
    p = Part(root, "볼캐스터 스페이서 " + ("앞" if cx > 0 else "뒤"), cx, 0, CAST_H)
    p.box(0, 0, 52, 14, 0, "spacer_h", NEW)
    p.fillet_vertical(5, 26, 7)
    p.holes([(-20, 0), (20, 0)], 3.2, 0, "spacer_h")
    color(p, (250, 140, 40), "printed_orange")
    return p


def make_lidar_mount(root):
    p = Part(root, "라이다 마운트", 0, 0, P3 + T)
    p.box(0, 0, 96, 70, 0, "lidar_mount_h", NEW)
    p.fillet_vertical(8, 48, 35)
    p.holes(LM_M3, 3.3, 0, "lidar_mount_h")
    p.holes(LM_M3, 6.2, LM_H - 3.2, 3.2)                 # M3 카운터보어
    p.holes(LID_HOLES, 2.7, 0, "lidar_mount_h")
    p.rect_cut(20, -10, 26, 22, 0, "lidar_mount_h")      # PH2.0 8P 커넥터·케이블 통로
    p.circle_cut(0, 0, 22, 0, "lidar_mount_h")           # 가운데 비움
    p.circle_cut(50, 0, 9.5, 0, "lidar_mount_h")         # 라이다 모터 자리
    color(p, (250, 140, 40), "printed_orange")
    return p


def make_webcam_mount(root):
    p = Part(root, "웹캠 마운트", CAM_X, 0, P2 + T)
    p.box(0, 0, 16, 44, 0, 3, NEW)                       # 바닥
    p.box(4, 0, 4, 44, 3, 26, JOIN)                      # 기둥
    p.box(13, 0, 22, 44, 29, 3, JOIN)                    # 선반
    p.holes([(-4, -15), (-4, 15)], 3.3, 0, 3)
    p.holes([(22, 0)], 6.6, 29, 3)                       # 1/4" 삼각대 나사 구멍
    for y in (-17, 17):                                  # 케이블타이 슬롯
        p.rect_cut(4, y, 3, 5, 12, 10)
    color(p, (250, 140, 40), "printed_orange")
    return p


def run(context):
    global NEW, JOIN, CUT
    try:
        NEW = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
        JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
        CUT = adsk.fusion.FeatureOperations.CutFeatureOperation

        doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        des = adsk.fusion.Design.cast(app.activeProduct)
        des.designType = adsk.fusion.DesignTypes.ParametricDesignType
        des.fusionUnitsManager.distanceDisplayUnits = adsk.fusion.DistanceUnits.MillimeterDistanceUnits
        root = des.rootComponent
        root.name = "자율주행차 샤시 v1"

        for nm, val, cmt in PARAMS:
            if des.userParameters.itemByName(nm) is None:
                des.userParameters.add(nm, vin(val), "mm", cmt)

        # 판 3장
        make_plate(root, "1층 판", 200, 136, P1,
                   [(3.2, ST12 + PCB_HOLES + CASTER_HOLES + BRK_M3)],
                   [(-84, 25, 10, 30), (78, 30, 10, 24)],
                   [(bx, BAT_Y + s * 23.5, 22, 4) for bx in (-58, 58) for s in (-1, 1)])
        make_plate(root, "2층 판", 200, 136, P2,
                   [(3.2, ST12 + ST23 + BUCK_HOLES + CAM_HOLES), (2.7, J_HOLES), (2.2, RB_HOLES)],
                   [(-4, 0, 10, 60)])
        make_plate(root, "3층 판", 150, 136, P3,
                   [(3.2, ST23 + LM_M3), (6.5, ANT)],
                   [(-50, 30, 24, 10)])
        # 서포트
        make_standoffs(root, "M3 서포트 45mm x4", ST12, P1 + T, "standoff_12")
        make_standoffs(root, "M3 서포트 55mm x4", ST23, P2 + T, "standoff_23")
        # 프린팅 부품
        make_bracket(root, 1)
        make_bracket(root, -1)
        make_caster_spacer(root, -72)
        make_caster_spacer(root, 72)
        make_lidar_mount(root)
        make_webcam_mount(root)

        # 구매 부품 (참조용 STEP)
        step = os.path.join(os.path.dirname(os.path.realpath(__file__)), "purchased_parts.step")
        msg = ""
        if os.path.exists(step):
            m = adsk.core.Matrix3D.create()
            ref = root.occurrences.addNewComponent(m)
            ref.component.name = "구매 부품 (참조)"
            opts = app.importManager.createSTEPImportOptions(step)
            app.importManager.importToTarget(opts, ref.component)
        else:
            msg = "\n\npurchased_parts.step 을 찾지 못해 구매 부품은 빠졌어요. 스크립트와 같은 폴더에 두세요."

        app.activeViewport.fit()
        ui.messageBox("샤시 v1을 만들었어요.\n수정 > 파라미터 변경에서 판 두께, 서포트 길이 등을 바꿀 수 있어요." + msg)
    except Exception:
        if ui:
            ui.messageBox("실패:\n{}".format(traceback.format_exc()))
