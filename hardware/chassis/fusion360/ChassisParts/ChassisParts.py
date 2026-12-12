# -*- coding: utf-8 -*-
"""자율주행차 부품 애드인 (Fusion 360)

디자인 작업공간 > 솔리드 > 만들기 패널에 "자율주행차 부품" 버튼을 추가합니다.
버튼을 누르면 부품과 놓을 위치를 고르는 창이 뜨고, 지금 열려 있는 디자인에 새 컴포넌트로 만들어 넣습니다.

지금 들어 있는 부품
  1. XL430-W250T 2018년 신형 (공식 STEP 치수 + 실물 사진 형상: 커넥터, 나사, 홈, LED 창)

좌표: X 앞(+), Y 왼쪽(+), Z 위, 단위 mm. 원점은 두 바퀴 축 바로 아래 바닥 (샤시 v1과 같은 기준).
"""
import adsk.core, adsk.fusion, traceback, math

APP = adsk.core.Application.get()
UI = APP.userInterface
CMD_ID = "amb_chassis_parts_insert"
CMD_NAME = "자율주행차 부품"
PANEL_ID = "SolidCreatePanel"
HANDLERS = []          # 이벤트 핸들러는 전역에 잡아 둬야 Fusion이 지우지 않음

# ==== XL430 GEOMETRY BEGIN ====
# XL430-W250-T (2018 신형) 형상
#  - 바깥 치수·혼 위치·탭 구멍: ROBOTIS 공식 STEP 실측
#  - 케이스 나사, 커넥터, LED 창, 홈, 라벨: 실물 사진 5장 기준
# 좌표 (mm): 원점 = 혼 축 위, 케이스 두께 가운데
#   X = 길이 (+X 앞 끝, 혼 쪽 끝 11.25 / 뒤 끝 -35.25)
#   Y = 혼 축 (+Y 출력 혼 면, -Y 아이들러 면, 케이스 두께 34)
#   Z = 폭 (28.5, 브래킷이 닿는 넓은 옆면이 Z = +-14.25)
XL = dict(
    x_front=11.25, x_back=-35.25, half_d=17.0, half_w=14.25,
    edge_step=0.9,                                    # 길이 방향 모서리 4곳 계단
    horn_d=20.5, horn_t=3.5, horn_in=1.5, horn_pocket_d=20.8,
    horn_cbore_d=12.2, horn_cbore_t=1.2, hub_d=7.9, hub_end=20.0,
    pcd=16.0, insert_d=3.0, hole_a=2.0, hole_b=1.7,   # 황동 인서트 4개 + 검은 구멍 4개
    idler_hub_d=8.0, idler_hub_end=20.6,
    tap_d=2.1, tap_depth=4.0,
    side_rows=(-28.0, -4.0), side_tap_y=6.0,          # 넓은 옆면: 구멍 2개 + 가운데 홈 2줄, 2줄
    end_tap=(6.0, 8.0),                                # 앞·뒤 끝면: (Y, +-Z) 구멍 + 아래 세로 홈 2줄
    case_screws=[(8.0, -11.0), (8.0, 11.0), (-32.0, -11.0), (-32.0, 11.0)],
    conn_x=(-19.3, -8.9), conn_z=8.25, conn_depth=5.9,   # 커넥터 2개: 아이들러 면 양쪽 모서리
)


def xl430_features():
    """(작업, 대상 바디, 이름, 축, 축 시작, 축 끝, [도형]) 목록.
    도형은 축에 수직인 평면의 두 좌표로: ("r", u0, v0, u1, v1) 사각형, ("c", u, v, 지름) 원.
    축 x -> (y, z), 축 y -> (x, z), 축 z -> (x, y)."""
    X = XL
    xf, xb, hd, hw = X["x_front"], X["x_back"], X["half_d"], X["half_w"]
    F = []

    def f(op, tgt, name, axis, a0, a1, shapes):
        F.append((op, tgt, name, axis, min(a0, a1), max(a0, a1), shapes))

    # 1) 케이스
    f("new", "case", "케이스", "z", -hw, hw, [("r", xb, -hd, xf, hd)])
    e = X["edge_step"]
    f("cut", "case", "모서리 계단", "x", xb - 1, xf + 1,
      [("r", sy * hd - sy * e, sz * hw - sz * e, sy * (hd + 1), sz * (hw + 1)) for sy in (1, -1) for sz in (1, -1)])

    # 2) 혼 자리 (양쪽 면 Ø20.8 x 1.5)
    for s in (1, -1):
        f("cut", "case", "혼 자리", "y", s * hd, s * (hd - X["horn_in"]), [("c", 0, 0, X["horn_pocket_d"])])

    pcd = X["pcd"] / 2
    ha = [(pcd * c, pcd * s) for c, s in ((1, 0), (0, 1), (-1, 0), (0, -1))]
    hb = [(pcd * c * 0.70711, pcd * s * 0.70711) for c, s in ((1, 1), (-1, 1), (-1, -1), (1, -1))]

    # 3) 출력 혼
    y_in, y_out = hd - X["horn_in"], hd - X["horn_in"] + X["horn_t"]
    f("new", "horn", "출력 혼", "y", y_in, y_out, [("c", 0, 0, X["horn_d"])])
    f("cut", "horn", "혼 가운데 홈", "y", y_out - X["horn_cbore_t"], y_out + 0.1, [("c", 0, 0, X["horn_cbore_d"])])
    f("cut", "horn", "인서트 자리", "y", y_in - 0.2, y_out + 0.2, [("c", u, v, X["insert_d"]) for u, v in ha])
    f("new", "brass", "황동 인서트", "y", y_in, y_out, [("c", u, v, X["insert_d"]) for u, v in ha])
    f("cut", "horn+brass", "인서트 나사 구멍", "y", y_in - 0.2, y_out + 0.2, [("c", u, v, X["hole_a"]) for u, v in ha])
    f("cut", "horn", "혼 구멍", "y", y_in - 0.2, y_out + 0.2, [("c", u, v, X["hole_b"]) for u, v in hb])
    f("join", "horn", "출력축 허브", "y", y_out - X["horn_cbore_t"], X["hub_end"], [("c", 0, 0, X["hub_d"])])
    f("cut", "horn", "혼 나사 자리", "y", X["hub_end"] - 0.6, X["hub_end"] + 0.1, [("c", 0, 0, 4.4)])
    f("new", "screw", "혼 나사", "y", X["hub_end"] - 0.6, X["hub_end"] - 0.1, [("c", 0, 0, 4.0)])

    # 4) 아이들러 (위쪽 홈 + 가운데 황동)
    f("new", "idler", "아이들러", "y", -y_in, -y_out, [("c", 0, 0, X["horn_d"])])
    f("cut", "idler", "아이들러 홈", "y", -y_in + 0.2, -y_out - 0.2, [("r", 7.6, -1.0, 10.6, 1.0)])
    f("join", "idler", "아이들러 허브", "y", -(y_out - 1.0), -X["idler_hub_end"], [("c", 0, 0, X["idler_hub_d"])])
    f("cut", "idler", "아이들러 인서트 자리", "y", -X["idler_hub_end"] - 0.1, -(y_out - 0.4), [("c", 0, 0, 3.2)])
    f("new", "brass", "아이들러 인서트", "y", -X["idler_hub_end"] + 0.1, -(y_out - 0.4), [("c", 0, 0, 3.2)])
    f("cut", "brass", "아이들러 인서트 구멍", "y", -X["idler_hub_end"] - 0.1, -y_out, [("c", 0, 0, 1.6)])

    # 5) 넓은 옆면 (브래킷 면): 구멍 2개 + 홈 2줄 x 2줄
    td, tdp = X["tap_d"], X["tap_depth"]
    for s in (1, -1):
        f("cut", "case", "옆면 탭 구멍", "z", s * hw, s * (hw - tdp),
          [("c", r, sy * X["side_tap_y"], td) for r in X["side_rows"] for sy in (1, -1)])
        f("cut", "case", "옆면 홈", "z", s * hw, s * (hw - 1.0),
          [("r", r + o - 0.35, -3.6, r + o + 0.35, 3.6) for r in X["side_rows"] for o in (-0.75, 0.75)])

    # 6) 앞·뒤 끝면: 구멍 + 아래로 세로 홈 2줄
    ey, ez = X["end_tap"]
    for xface in (xf, xb):
        s = 1 if xface > 0 else -1
        f("cut", "case", "끝면 탭 구멍", "x", xface, xface - s * tdp, [("c", ey, sz * ez, td) for sz in (1, -1)])
        f("cut", "case", "끝면 홈", "x", xface, xface - s * 1.0,
          [("r", -2.5, sz * ez + o - 0.35, 3.5, sz * ez + o + 0.35) for sz in (1, -1) for o in (-0.75, 0.75)])

    # 7) 케이스 나사 (양쪽 큰 면 4개씩, 십자 나사 머리)
    for s in (1, -1):
        f("cut", "case", "케이스 나사 자리", "y", s * hd, s * (hd - 1.3), [("c", u, v, 4.6) for u, v in X["case_screws"]])
        f("new", "screw", "케이스 나사", "y", s * (hd - 1.3), s * (hd - 0.4), [("c", u, v, 4.2) for u, v in X["case_screws"]])
        f("cut", "screw", "십자 홈", "y", s * (hd - 1.0), s * (hd - 0.3),
          [sh for u, v in X["case_screws"] for sh in (("r", u - 1.4, v - 0.3, u + 1.4, v + 0.3),
                                                       ("r", u - 0.3, v - 1.4, u + 0.3, v + 1.4))])
    f("cut", "screw", "혼 나사 십자 홈", "y", X["hub_end"] - 0.4, X["hub_end"],
      [("r", -1.6, -0.3, 1.6, 0.3), ("r", -0.3, -1.6, 0.3, 1.6)])

    # 8) 혼 면: 혼 옆 작은 나사, 혼 아래 작은 구멍 2개, 라벨
    f("cut", "case", "작은 나사 자리", "y", hd, hd - 0.5, [("c", 0, 12.0, 2.4)])
    f("new", "screw", "작은 나사", "y", hd - 0.5, hd + 0.2, [("c", 0, 12.0, 2.2)])
    f("cut", "case", "혼 아래 구멍", "y", hd, hd - 2.0, [("c", -5.6, 10.0, 1.5), ("c", -5.6, -10.0, 1.5)])
    f("new", "label", "라벨 (DYNAMIXEL XL430-W250-T)", "y", hd, hd + 0.2, [("r", -33.8, -8.0, -25.8, 4.8)])

    # 9) 아이들러 면: 커넥터 띠, 양쪽 모서리 커넥터 2개, LED 창
    cx0, cx1 = X["conn_x"]
    f("cut", "case", "커넥터 띠", "y", -hd, -hd + 0.8, [("r", cx0, -hw - 1, cx1, hw + 1)])
    f("cut", "case", "커넥터 자리", "y", -hd - 1, -hd + X["conn_depth"],
      [("r", cx0, X["conn_z"], cx1, hw + 1), ("r", cx0, -hw - 1, cx1, -X["conn_z"])])
    f("new", "conn", "커넥터 JST EH 3P", "y", -hd + 0.9, -hd + X["conn_depth"],
      [("r", cx0 + 0.4, 8.6, cx1 - 0.4, 12.8), ("r", cx0 + 0.4, -12.8, cx1 - 0.4, -8.6)])
    f("cut", "conn", "커넥터 입구", "y", -hd + 0.8, -hd + 4.4,
      [("r", cx0 + 1.2, 9.7, cx1 - 1.2, 11.7), ("r", cx0 + 1.2, -11.7, cx1 - 1.2, -9.7)])
    f("new", "pins", "커넥터 핀", "y", -hd + 1.4, -hd + 4.4,
      [("r", px - 0.32, sz * 10.7 - 0.32, px + 0.32, sz * 10.7 + 0.32) for px in (-16.6, -14.1, -11.6) for sz in (1, -1)])
    f("cut", "case", "LED 창 자리", "y", -hd - 1, -hd + 2.6, [("r", 10.4, -3.4, xf + 1, 3.4)])
    f("new", "led", "LED 창", "y", -hd, -hd + 2.5, [("r", 10.45, -3.3, xf, 3.3)])
    return F


XL_LOOKS = {   # 대상 바디 -> (이름, 후보 외관들)
    "case": ("xl430_case", ["Plastic - Matte (Black)"]),
    "horn": ("xl430_horn", ["Plastic - Glossy (Black)"]),
    "idler": ("xl430_horn", ["Plastic - Glossy (Black)"]),
    "label": ("xl430_horn", ["Plastic - Glossy (Black)"]),
    "brass": ("xl430_brass", ["Brass - Polished", "Brass - Satin", "Brass"]),
    "screw": ("xl430_screw", ["Steel - Satin", "Steel - Polished", "Aluminum - Satin"]),
    "conn": ("xl430_conn", ["Plastic - Glossy (White)", "Plastic - Matte (White)"]),
    "pins": ("xl430_pins", ["Gold - Polished", "Brass - Polished"]),
    "led": ("xl430_led", ["Plastic - Translucent Matte (White)", "Glass - Clear", "Glass (Clear)"]),
}
# ==== XL430 GEOMETRY END ====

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


_PLANES = {}


def _plane(comp, axis, value):
    key = (comp.name, axis, round(value, 4))
    p = _PLANES.get(key)
    if p is None or not p.isValid:
        p = axis_plane(comp, axis, value)
        _PLANES[key] = p
    return p


def _pt3(axis, a, u, v):
    return {"x": (a, u, v), "y": (u, a, v), "z": (u, v, a)}[axis]


def build_xl430(comp):
    """xl430_features() 목록을 차례로 스케치 + 대칭 돌출로 만든다. 바디 이름은 기능 이름."""
    _PLANES.clear()
    ops = {"new": NEW, "join": JOIN, "cut": CUT}
    bodies = {}
    for op, tgt, name, axis, a0, a1, shapes in xl430_features():
        mid = (a0 + a1) / 2
        sk = comp.sketches.add(_plane(comp, axis, mid))
        sk.name = name
        for sh in shapes:
            if sh[0] == "r":
                rect(sk, _pt3(axis, mid, sh[1], sh[2]), _pt3(axis, mid, sh[3], sh[4]))
            else:
                circles(sk, [_pt3(axis, mid, sh[1], sh[2])], sh[3])
        ei = comp.features.extrudeFeatures.createInput(profiles(sk), ops[op])
        ei.setSymmetricExtent(vin(a1 - a0), True)
        if op != "new":
            parts = adsk.core.ObjectCollection.create()
            for t in tgt.split("+"):
                for b in bodies.get(t, []):
                    parts.add(b)
            ei.participantBodies = [parts.item(i) for i in range(parts.count)]
        feat = comp.features.extrudeFeatures.add(ei)
        feat.name = name
        if op == "new":
            for i in range(feat.bodies.count):
                b = feat.bodies.item(i)
                b.name = name if feat.bodies.count == 1 else "{} {}".format(name, i + 1)
                bodies.setdefault(tgt, []).append(b)

    # 색 (실패해도 형상은 그대로)
    try:
        des = adsk.fusion.Design.cast(app.activeProduct)
        libs = [app.materialLibraries.itemByName("Fusion 360 Appearance Library"),
                app.materialLibraries.itemByName("Fusion Appearance Library")]
        libs = [l for l in libs if l] or [app.materialLibraries.item(0)]
        for tgt, (nm, cands) in XL_LOOKS.items():
            ap = des.appearances.itemByName(nm)
            if ap is None:
                base = None
                for lib in libs:
                    for c in cands:
                        base = lib.appearances.itemByName(c)
                        if base:
                            break
                    if base:
                        break
                if base is None:
                    continue
                ap = des.appearances.addByCopy(base, nm)
            for b in bodies.get(tgt, []):
                b.appearance = ap
    except Exception:
        pass
    return bodies["case"][0]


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
