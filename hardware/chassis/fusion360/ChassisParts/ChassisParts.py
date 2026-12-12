# -*- coding: utf-8 -*-
"""자율주행차 부품 애드인 (Fusion 360)

디자인 작업공간 > 솔리드 > 만들기 패널에 "자율주행차 부품" 버튼을 추가합니다.
버튼을 누르면 부품과 놓을 위치를 고르는 창이 뜨고, 지금 열려 있는 디자인에 새 컴포넌트로 만들어 넣습니다.

지금 들어 있는 부품
  1. XL430-W250T 2018년 신형 (ROBOTIS 공식 STEP 실측 치수)

좌표: X 앞(+), Y 왼쪽(+), Z 위, 단위 mm. 원점은 두 바퀴 축 바로 아래 바닥 (샤시 v1과 같은 기준).
"""
import adsk.core, adsk.fusion, traceback, math

APP = adsk.core.Application.get()
UI = APP.userInterface
CMD_ID = "amb_chassis_parts_insert"
CMD_NAME = "자율주행차 부품"
PANEL_ID = "SolidCreatePanel"
HANDLERS = []          # 이벤트 핸들러는 전역에 잡아 둬야 Fusion이 지우지 않음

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

TRACK, WHEEL_W, AXLE_Z = 160.0, 18.0, 33.0
XL_Y_CENTER = 46.5      # 샤시 v1에서 모터 케이스 두께 가운데의 Y (케이스 29.5~63.5, 혼 허브 끝 66.5)

PARTS = ["XL430-W250T"]
PLACES = ["원점", "샤시 왼쪽 모터 자리", "샤시 오른쪽 모터 자리"]

app = APP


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


def placement(place):
    m = adsk.core.Matrix3D.create()
    if place == PLACES[1]:          # 왼쪽: 혼이 +Y
        m.translation = adsk.core.Vector3D.create(0, cm(XL_Y_CENTER), cm(AXLE_Z))
    elif place == PLACES[2]:        # 오른쪽: X축으로 180도 돌려 혼이 -Y
        m.setToRotation(math.pi, adsk.core.Vector3D.create(1, 0, 0), adsk.core.Point3D.create(0, 0, 0))
        m.translation = adsk.core.Vector3D.create(0, cm(-XL_Y_CENTER), cm(AXLE_Z))
    return m


def insert(part, place):
    des = adsk.fusion.Design.cast(APP.activeProduct)
    if des is None:
        UI.messageBox("디자인 작업공간에서 실행해 주세요.")
        return
    if des.designType != adsk.fusion.DesignTypes.ParametricDesignType:
        des.designType = adsk.fusion.DesignTypes.ParametricDesignType
    root = des.rootComponent
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = part + ("" if place == PLACES[0] else " (" + place.replace("샤시 ", "").replace(" 모터 자리", "") + ")")
    if part == "XL430-W250T":
        build_xl430(comp)
    # 위치는 컴포넌트를 다 만든 뒤 옮김 (스케치 기준은 로컬 원점)
    occ.transform = placement(place)
    try:
        des.snapshots.add()     # 위치 고정 (파라메트릭 문서에서 이동을 확정)
    except Exception:
        pass


class ExecuteHandler(adsk.core.CommandEventHandler):
    def notify(self, args):
        try:
            inputs = args.command.commandInputs
            part = inputs.itemById("part").selectedItem.name
            place = inputs.itemById("place").selectedItem.name
            insert(part, place)
        except Exception:
            UI.messageBox("부품을 만들지 못했어요:\n" + traceback.format_exc())


class CreatedHandler(adsk.core.CommandCreatedEventHandler):
    def notify(self, args):
        try:
            cmd = args.command
            ins = cmd.commandInputs
            dd = ins.addDropDownCommandInput("part", "부품", adsk.core.DropDownStyles.TextListDropDownStyle)
            for i, p in enumerate(PARTS):
                dd.listItems.add(p, i == 0)
            pl = ins.addDropDownCommandInput("place", "위치", adsk.core.DropDownStyles.TextListDropDownStyle)
            for i, p in enumerate(PLACES):
                pl.listItems.add(p, i == 1)
            ins.addTextBoxCommandInput("info", "", "열린 디자인에 새 컴포넌트로 만듭니다. 문서가 '읽기 전용'이면 먼저 편집 가능한 문서를 여세요.", 3, True)
            h = ExecuteHandler()
            cmd.execute.add(h)
            HANDLERS.append(h)
        except Exception:
            UI.messageBox("창을 열지 못했어요:\n" + traceback.format_exc())


def run(context):
    try:
        cd = UI.commandDefinitions.itemById(CMD_ID)
        if cd:
            cd.deleteMe()
        cd = UI.commandDefinitions.addButtonDefinition(CMD_ID, CMD_NAME, "샤시 v1 기준 부품(XL430-W250T 등)을 지금 디자인에 넣습니다.", "")
        h = CreatedHandler()
        cd.commandCreated.add(h)
        HANDLERS.append(h)
        panel = UI.allToolbarPanels.itemById(PANEL_ID)
        if panel and not panel.controls.itemById(CMD_ID):
            panel.controls.addCommand(cd).isPromotedByDefault = False
    except Exception:
        UI.messageBox("애드인 시작 실패:\n" + traceback.format_exc())


def stop(context):
    try:
        panel = UI.allToolbarPanels.itemById(PANEL_ID)
        if panel:
            c = panel.controls.itemById(CMD_ID)
            if c:
                c.deleteMe()
        cd = UI.commandDefinitions.itemById(CMD_ID)
        if cd:
            cd.deleteMe()
    except Exception:
        pass
