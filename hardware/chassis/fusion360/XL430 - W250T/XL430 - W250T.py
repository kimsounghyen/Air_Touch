"""XL430-W250T (2018년 신형) 모델 — Fusion 스크립트

이 파일 내용을 "XL430 - W250T.py"에 통째로 덮어쓰고 Fusion에서 Shift+S > 스크립트 > XL430 - W250T > 실행.
지금 열려 있는 디자인에 "XL430-W250T" 컴포넌트를 하나 만듭니다.

치수는 ROBOTIS 공식 신형 STEP(XL430-W250-T New)을 직접 측정한 값입니다.
  - 케이스 28.5 x 46.5 x 34, 혼 축은 앞끝에서 11.25
  - 출력 혼 Ø20.5 x 3.5 (케이스 면에서 2.0 튀어나옴), PCD16 구멍 8개 (Ø2.0 x4, Ø1.7 x4), 허브는 케이스 면 +3.0
  - 반대쪽 아이들러 (같은 구멍 배치, 허브는 케이스 면 +3.6)
  - 위·아래 면 셀프태핑 구멍 각 4개: 혼 축에서 길이 방향 -4 / -28, 두께 방향 ±6 (24 x 12), Ø2.1 깊이 4
  - 앞·뒤 끝면 탭 구멍 각 4개 (12 x 16), 아이들러 면 탭 구멍 2개, 케이스 나사 자리 4곳
  - 커넥터 입구 (위·아래 면에 하나씩)

좌표: 원점 = 혼 축 위, 케이스 두께의 가운데. 출력 혼이 +Y. 단위 mm.
샤시 v1의 왼쪽 모터 자리에 두려면 컴포넌트를 (X 0, Y 46.5, Z 33)으로 옮기면 됩니다.
"""

import traceback
import adsk.core
import adsk.fusion

app = adsk.core.Application.get()
ui = app.userInterface

# ---------------- XL430-W250T (2018년 신형) 치수 ----------------
# ROBOTIS 공식 STEP(XL430-W250-T New, e-Manual 도면 다운로드 no=773)을 측정한 값. 단위 mm.
# 좌표: 원점 = 혼 축 위, 케이스 두께(34)의 가운데. X = 케이스 길이 방향(혼 쪽 끝이 +11.25),
#       Y = 혼 축 (출력 혼이 +Y, 아이들러가 -Y), Z = 케이스 폭 방향 (28.5).
XL = dict(
    x_front=11.25, x_back=-35.25,        # 길이 46.5
    half_d=17.0,                         # 두께 34 (Y)
    half_w=14.25,                        # 폭 28.5 (Z)
    horn_d=20.5, horn_t=3.5, horn_in=1.5,     # 혼 Ø20.5 x 3.5, 케이스 면에서 1.5 들어가 앉음 -> 2.0 튀어나옴
    horn_pocket_d=20.8,
    horn_cbore_d=12.2, horn_cbore_t=1.2,      # 혼 바깥 가운데 홈
    hub_d=7.9, hub_out=1.0,                   # 출력축 허브: 혼 바깥면에서 1.0 더 나옴 (케이스 면 +3.0)
    pcd=16.0, hole_a=2.0, hole_b=1.7,         # PCD16: 0/90/180/270도 Ø2.0, 45도 방향 Ø1.7
    idler_hub_d=8.0, idler_hub_out=1.6,       # 아이들러 쪽 허브 (케이스 면 +3.6)
    tap_d=2.1, tap_depth=4.0,                 # 셀프태핑 구멍 (최대 깊이 4)
    side_taps=[(-28.0, -6.0), (-28.0, 6.0), (-4.0, -6.0), (-4.0, 6.0)],   # 위·아래 면 (X, Y)
    end_taps=[(-6.0, -8.0), (-6.0, 8.0), (6.0, -8.0), (6.0, 8.0)],        # 앞·뒤 끝면 (Y, Z)
    idler_face_taps=[(-8.0, -11.0), (-8.0, 11.0)],                        # 아이들러 쪽 면 (X, Z)
    case_screws=[(8.0, -11.0), (8.0, 11.0), (-32.0, -11.0), (-32.0, 11.0)],  # 양쪽 큰 면의 케이스 나사 (X, Z)
    case_screw_d=6.5, case_screw_recess=0.5,
    conn_x=(-19.3, -8.9), conn_y=(4.7, 10.8), conn_depth=5.9,   # 커넥터 입구 (위·아래 면에 하나씩)
)


def cm(v):
    return v / 10.0


def vin(mm):
    return adsk.core.ValueInput.createByString("{:.4f} mm".format(mm))


NEW = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
CUT = adsk.fusion.FeatureOperations.CutFeatureOperation


def axis_plane(comp, axis, value):
    """축(x/y/z)에 수직이고 그 축 좌표가 value(mm)인 작업 평면. 오프셋 방향이 반대로 잡히면 다시 만듦."""
    base = {"x": comp.yZConstructionPlane, "y": comp.xZConstructionPlane, "z": comp.xYConstructionPlane}[axis]
    if abs(value) < 1e-9:
        return base
    planes = comp.constructionPlanes
    for sign in (1, -1):
        pi = planes.createInput()
        pi.setByOffset(base, vin(sign * value))
        p = planes.add(pi)
        o = p.geometry.origin
        got = {"x": o.x, "y": o.y, "z": o.z}[axis]
        if abs(got - cm(value)) < 1e-6:
            return p
        p.deleteMe()
    raise RuntimeError("작업 평면을 만들지 못했어요: {} = {}".format(axis, value))


def sketch_on(comp, axis, value, name):
    sk = comp.sketches.add(axis_plane(comp, axis, value))
    sk.name = name
    return sk


def model_pt(sk, x, y, z):
    """모델 좌표(mm) -> 스케치 좌표. 평면 방향과 상관없이 정확한 자리에 그림."""
    return sk.modelToSketchSpace(adsk.core.Point3D.create(cm(x), cm(y), cm(z)))


def circles(sk, centers, d):
    for c in centers:
        sk.sketchCurves.sketchCircles.addByCenterRadius(model_pt(sk, *c), cm(d / 2))


def rect(sk, p1, p2):
    sk.sketchCurves.sketchLines.addTwoPointRectangle(model_pt(sk, *p1), model_pt(sk, *p2))


def profiles(sk):
    c = adsk.core.ObjectCollection.create()
    for i in range(sk.profiles.count):
        c.add(sk.profiles.item(i))
    return c


def sym_extrude(comp, sk, length, op, bodies=None):
    """스케치 평면을 가운데 두고 양쪽으로 length/2씩 (방향 문제 없음)"""
    ei = comp.features.extrudeFeatures.createInput(profiles(sk), op)
    ei.setSymmetricExtent(vin(length), True)
    if bodies:
        ei.participantBodies = bodies
    f = comp.features.extrudeFeatures.add(ei)
    return f.bodies.item(0) if f.bodies.count else None


def build_xl430(comp):
    X = XL
    xf, xb, hd, hw = X["x_front"], X["x_back"], X["half_d"], X["half_w"]
    xc = (xf + xb) / 2

    # 1) 케이스 46.5 x 34 x 28.5
    sk = sketch_on(comp, "z", 0, "케이스")
    rect(sk, (xb, -hd, 0), (xf, hd, 0))
    body = sym_extrude(comp, sk, 2 * hw, NEW)
    body.name = "XL430 케이스"

    # 2) 혼 자리 (양쪽 큰 면에 Ø20.8, 깊이 1.5)
    for s in (1, -1):
        sk = sketch_on(comp, "y", s * (hd - X["horn_in"] / 2), "혼 자리")
        circles(sk, [(0, 0, 0)], X["horn_pocket_d"])
        sym_extrude(comp, sk, X["horn_in"], CUT, [body])

    pcd = X["pcd"] / 2
    holes_a = [(pcd * c, 0, pcd * s) for c, s in ((1, 0), (0, 1), (-1, 0), (0, -1))]
    holes_b = [(pcd * c * 0.7071, 0, pcd * s * 0.7071) for c, s in ((1, 1), (-1, 1), (-1, -1), (1, -1))]

    def horn(side, name, hub_d, hub_out):
        y_in = side * (hd - X["horn_in"])               # 혼 안쪽 면
        y_out = y_in + side * X["horn_t"]               # 혼 바깥 면
        yc_ = (y_in + y_out) / 2
        sk = sketch_on(comp, "y", yc_, name)
        circles(sk, [(0, yc_, 0)], X["horn_d"])
        h = sym_extrude(comp, sk, X["horn_t"], NEW)
        h.name = name
        # 가운데 홈
        yc2 = y_out - side * X["horn_cbore_t"] / 2
        sk = sketch_on(comp, "y", yc2, name + " 가운데 홈")
        circles(sk, [(0, yc2, 0)], X["horn_cbore_d"])
        sym_extrude(comp, sk, X["horn_cbore_t"], CUT, [h])
        # PCD16 구멍 8개 (관통)
        sk = sketch_on(comp, "y", yc_, name + " 구멍")
        circles(sk, [(x, yc_, z) for x, _, z in holes_a], X["hole_a"])
        circles(sk, [(x, yc_, z) for x, _, z in holes_b], X["hole_b"])
        sym_extrude(comp, sk, X["horn_t"] + 0.2, CUT, [h])
        # 허브 (가운데 홈 바닥 ~ 바깥면 + hub_out)
        y0 = y_out - side * X["horn_cbore_t"]
        y1 = y_out + side * hub_out
        yc3 = (y0 + y1) / 2
        sk = sketch_on(comp, "y", yc3, name + " 허브")
        circles(sk, [(0, yc3, 0)], hub_d)
        sym_extrude(comp, sk, abs(y1 - y0), JOIN, [h])
        return h

    horn_out = horn(1, "출력 혼 HN11-I101", X["hub_d"], X["hub_out"])
    horn_idl = horn(-1, "아이들러", X["idler_hub_d"], X["idler_hub_out"])

    # 3) 위·아래 면 셀프태핑 구멍 4개씩 (Ø2.1, 깊이 4) — 브래킷 고정용
    for s, nm in ((1, "윗면 탭 구멍"), (-1, "아랫면 탭 구멍")):
        zc = s * (hw - X["tap_depth"] / 2)
        sk = sketch_on(comp, "z", zc, nm)
        circles(sk, [(x, y, zc) for x, y in X["side_taps"]], X["tap_d"])
        sym_extrude(comp, sk, X["tap_depth"], CUT, [body])

    # 4) 앞·뒤 끝면 셀프태핑 구멍 4개씩
    for xface, nm in ((xf, "앞 끝면 탭 구멍"), (xb, "뒤 끝면 탭 구멍")):
        s = 1 if xface > 0 else -1
        xc_ = xface - s * X["tap_depth"] / 2
        sk = sketch_on(comp, "x", xc_, nm)
        circles(sk, [(xc_, y, z) for y, z in X["end_taps"]], X["tap_d"])
        sym_extrude(comp, sk, X["tap_depth"], CUT, [body])

    # 5) 아이들러 쪽 면 탭 구멍 2개
    yc_ = -(hd - X["tap_depth"] / 2)
    sk = sketch_on(comp, "y", yc_, "아이들러 면 탭 구멍")
    circles(sk, [(x, yc_, z) for x, z in X["idler_face_taps"]], X["tap_d"])
    sym_extrude(comp, sk, X["tap_depth"], CUT, [body])

    # 6) 케이스 나사 자리 (양쪽 큰 면 4곳, 얕게 표시)
    for s in (1, -1):
        yc_ = s * (hd - X["case_screw_recess"] / 2)
        sk = sketch_on(comp, "y", yc_, "케이스 나사 자리")
        circles(sk, [(x, yc_, z) for x, z in X["case_screws"]], X["case_screw_d"])
        sym_extrude(comp, sk, X["case_screw_recess"], CUT, [body])

    # 7) 커넥터 입구 (JST EH 3P, 위·아래 면에 하나씩)
    for s in (1, -1):
        zc = s * (hw - X["conn_depth"] / 2)
        sk = sketch_on(comp, "z", zc, "커넥터 입구")
        rect(sk, (X["conn_x"][0], X["conn_y"][0], zc), (X["conn_x"][1], X["conn_y"][1], zc))
        sym_extrude(comp, sk, X["conn_depth"], CUT, [body])

    # 색 (실패해도 형상은 그대로)
    try:
        des = adsk.fusion.Design.cast(app.activeProduct)
        lib = app.materialLibraries.itemByName("Fusion 360 Appearance Library") or app.materialLibraries.item(0)
        for b, nm, src in ((body, "xl430_case", "Plastic - Matte (Black)"),
                           (horn_out, "xl430_horn", "Plastic - Glossy (Black)"),
                           (horn_idl, "xl430_horn", "Plastic - Glossy (Black)")):
            ap = des.appearances.itemByName(nm)
            if ap is None:
                base = lib.appearances.itemByName(src)
                if base is None:
                    continue
                ap = des.appearances.addByCopy(base, nm)
            b.appearance = ap
    except Exception:
        pass
    return body


def run(_context: str):
    """Fusion이 스크립트를 실행할 때 부르는 함수"""
    try:
        des = adsk.fusion.Design.cast(app.activeProduct)
        if des is None:
            ui.messageBox("디자인 작업공간에서 실행해 주세요.")
            return
        if des.designType != adsk.fusion.DesignTypes.ParametricDesignType:
            des.designType = adsk.fusion.DesignTypes.ParametricDesignType
        occ = des.rootComponent.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        comp = occ.component
        comp.name = "XL430-W250T"
        build_xl430(comp)
        app.activeViewport.fit()
        ui.messageBox("XL430-W250T (신형)을 만들었어요.")
    except:  # pylint:disable=bare-except
        msg = traceback.format_exc()
        app.log("Failed:\n" + msg)
        ui.messageBox("만들지 못했어요. 이 내용을 보내 주세요:\n\n" + msg[-1500:])
