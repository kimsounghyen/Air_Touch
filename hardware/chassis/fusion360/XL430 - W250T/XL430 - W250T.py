"""XL430-W250T 모델 (Fusion 스크립트)

이 파일 내용을 "XL430 - W250T.py"에 통째로 덮어쓰고, Fusion에서 Shift+S > 스크립트 > XL430 - W250T > 실행.
지금 열려 있는 디자인에 "XL430-W250T" 컴포넌트를 하나 만듭니다.
  - 본체 28.5 x 46.5 x 34 (ROBOTIS 공개 치수), 모서리 R1.5
  - 혼 HN11-I101 근사 (Ø20 x 3, 가운데 구멍 + PCD16 M2 구멍 8개), 반대쪽 아이들러 보스
  - 위·아래 옆면 셀프태핑 구멍 4개씩 (Ø2.2, 깊이 4, 간격은 임시값 20 x 16)
  - 뒤쪽 아랫면 커넥터 자리 2개

좌표: 혼 축 = Y축, 혼 중심 = 원점, 혼은 +Y 쪽, 본체는 -Y 쪽. 단위 mm.
샤시 v1의 왼쪽 모터 자리에 두려면 컴포넌트를 (X 0, Y 63.5, Z 33)으로 옮기면 됩니다.
"""

import traceback
import math
import adsk.core
import adsk.fusion

app = adsk.core.Application.get()
ui = app.userInterface

# ---------------- XL430-W250T 치수 (mm) ----------------
# 본체 W 28.5 (Z) x H 46.5 (X) x D 34 (Y). 혼 축이 로컬 원점의 Y축.
XL = dict(
    W=28.5, H=46.5, D=34.0,
    horn_from_end=11.25,   # 혼 중심 ~ 본체 앞끝 (근사, 공식 도면으로 확인 필요)
    horn_d=20.0, horn_t=3.0, horn_pcd=16.0, horn_hole=2.0, horn_center=4.0,
    idler_d=10.0, idler_t=1.5,
    tap_dx=10.0, tap_dy=8.0, tap_d=2.2, tap_depth=4.0,   # 옆면 셀프태핑 구멍: 임시 간격(브래킷 장공과 같음), 최대 깊이 4
    fillet=1.5,
)
TRACK, WHEEL_W, AXLE_Z = 160.0, 18.0, 33.0
Y_HORN_FACE = TRACK / 2 - WHEEL_W / 2 - 4.5          # 혼 바깥면 Y (66.5) — 샤시 v1과 같은 값
Y_BODY_OUT = Y_HORN_FACE - XL["horn_t"]              # 본체 바깥면 Y (63.5)



def cm(v):
    return v / 10.0


def pt(x, y, z=0.0):
    return adsk.core.Point3D.create(cm(x), cm(y), cm(z))


def vin(mm):
    return adsk.core.ValueInput.createByString("{:.4f} mm".format(mm))


def offset_plane(comp, base, d):
    pi = comp.constructionPlanes.createInput()
    pi.setByOffset(base, vin(d))
    return comp.constructionPlanes.add(pi)


def all_profiles(sk):
    c = adsk.core.ObjectCollection.create()
    for i in range(sk.profiles.count):
        c.add(sk.profiles.item(i))
    return c


def extrude(comp, profs, dist, op, bodies=None, symmetric=False):
    ei = comp.features.extrudeFeatures.createInput(profs, op)
    if symmetric:
        ei.setSymmetricExtent(vin(dist), True)
    else:
        ei.setDistanceExtent(False, vin(dist))
    if bodies:
        ei.participantBodies = bodies
    return comp.features.extrudeFeatures.add(ei)


def build_xl430(comp):
    NEW = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
    JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
    CUT = adsk.fusion.FeatureOperations.CutFeatureOperation
    W, H, D = XL["W"], XL["H"], XL["D"]
    x_front = XL["horn_from_end"]
    x_back = x_front - H
    xc, yc = (x_front + x_back) / 2, -D / 2

    # 1) 본체: XY 평면에서 Z = -W/2 위치에 사각형, 위로 W 돌출
    sk = comp.sketches.add(offset_plane(comp, comp.xYConstructionPlane, -W / 2))
    sk.name = "본체"
    sk.sketchCurves.sketchLines.addTwoPointRectangle(pt(x_back, -D), pt(x_front, 0))
    body = extrude(comp, sk.profiles.item(0), W, NEW).bodies.item(0)
    body.name = "XL430 본체"

    # 2) 본체 모서리 둥글게 (Y 방향 모서리 4개)
    edges = adsk.core.ObjectCollection.create()
    for e in body.edges:
        a, b = e.startVertex.geometry, e.endVertex.geometry
        if abs(a.x - b.x) < 1e-6 and abs(a.z - b.z) < 1e-6 and abs(a.y - b.y) > 1e-6:
            edges.add(e)
    if edges.count:
        fi = comp.features.filletFeatures.createInput()
        fi.addConstantRadiusEdgeSet(edges, vin(XL["fillet"]), True)
        comp.features.filletFeatures.add(fi)

    # 3) 혼 (HN11-I101 근사): XZ 평면에서 Y = horn_t/2 만큼 띄운 면에 대칭 돌출 -> Y 0~3
    hp = offset_plane(comp, comp.xZConstructionPlane, 0)
    sk = comp.sketches.add(hp)
    sk.name = "혼"
    # XZ 스케치의 좌표 방향과 상관없이 원점 대칭 형상만 그림
    sk.sketchCurves.sketchCircles.addByCenterRadius(adsk.core.Point3D.create(0, 0, 0), cm(XL["horn_d"] / 2))
    horn_ext = comp.features.extrudeFeatures.createInput(sk.profiles.item(0), NEW)
    horn_ext.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(vin(XL["horn_t"])),
                              adsk.fusion.ExtentDirections.PositiveExtentDirection)
    horn = comp.features.extrudeFeatures.add(horn_ext).bodies.item(0)
    # 혼이 본체 쪽(-Y)으로 났으면 +Y 쪽으로 옮김
    bb = horn.boundingBox
    if bb.maxPoint.y < 1e-6:
        mv = adsk.core.ObjectCollection.create()
        mv.add(horn)
        t = adsk.core.Matrix3D.create()
        t.translation = adsk.core.Vector3D.create(0, cm(XL["horn_t"]), 0)
        mi = comp.features.moveFeatures.createInput2(mv)
        mi.defineAsFreeMove(t)
        comp.features.moveFeatures.add(mi)
    horn.name = "혼 HN11-I101 (근사)"

    # 혼 구멍: 가운데 + PCD 16에 M2 8개
    sk = comp.sketches.add(offset_plane(comp, comp.xZConstructionPlane, 0))
    sk.name = "혼 구멍"
    C = sk.sketchCurves.sketchCircles
    C.addByCenterRadius(adsk.core.Point3D.create(0, 0, 0), cm(XL["horn_center"] / 2))
    for i in range(8):
        a = math.radians(22.5 + 45 * i)
        C.addByCenterRadius(adsk.core.Point3D.create(cm(XL["horn_pcd"] / 2 * math.cos(a)),
                                                     cm(XL["horn_pcd"] / 2 * math.sin(a)), 0), cm(XL["horn_hole"] / 2))
    extrude(comp, all_profiles(sk), XL["horn_t"] * 2 + 0.2, CUT, bodies=[horn], symmetric=True)

    # 4) 반대쪽 아이들러 보스 (Y = -D 바깥으로 1.5)
    sk = comp.sketches.add(offset_plane(comp, comp.xZConstructionPlane, 0))
    sk.name = "아이들러 보스"
    sk.sketchCurves.sketchCircles.addByCenterRadius(adsk.core.Point3D.create(0, 0, 0), cm(XL["idler_d"] / 2))
    bi = comp.features.extrudeFeatures.createInput(sk.profiles.item(0), NEW)
    bi.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(vin(XL["idler_t"])),
                        adsk.fusion.ExtentDirections.PositiveExtentDirection)
    keep = comp.features.extrudeFeatures.add(bi).bodies.item(0)
    # 어느 쪽으로 났든 Y = -D-1.5 ~ -D 로 옮김
    dy = -D - XL["idler_t"] if keep.boundingBox.maxPoint.y > 1e-6 else -D
    mv = adsk.core.ObjectCollection.create()
    mv.add(keep)
    t = adsk.core.Matrix3D.create()
    t.translation = adsk.core.Vector3D.create(0, cm(dy), 0)
    mi = comp.features.moveFeatures.createInput2(mv)
    mi.defineAsFreeMove(t)
    comp.features.moveFeatures.add(mi)
    keep.name = "아이들러 보스"

    # 5) 옆면 셀프태핑 구멍 (위·아래 면, 깊이 4)
    taps = [(xc + sx * XL["tap_dx"], yc + sy * XL["tap_dy"]) for sx in (-1, 1) for sy in (-1, 1)]
    for z0, nm in ((W / 2 - XL["tap_depth"], "윗면 탭 구멍"), (-W / 2, "아랫면 탭 구멍")):
        sk = comp.sketches.add(offset_plane(comp, comp.xYConstructionPlane, z0))
        sk.name = nm
        for (x, y) in taps:
            sk.sketchCurves.sketchCircles.addByCenterRadius(pt(x, y), cm(XL["tap_d"] / 2))
        extrude(comp, all_profiles(sk), XL["tap_depth"], CUT, bodies=[body])

    # 6) 뒤쪽 아랫면 커넥터 자리 (JST EH 3P x2, 근사)
    sk = comp.sketches.add(offset_plane(comp, comp.xYConstructionPlane, -W / 2))
    sk.name = "커넥터 자리"
    for y in (yc - 8, yc + 8):
        sk.sketchCurves.sketchLines.addCenterPointRectangle(pt(x_back + 5, y), pt(x_back + 5 + 3.5, y + 5))
    extrude(comp, all_profiles(sk), 6, CUT, bodies=[body])

    # 색
    try:
        des = adsk.fusion.Design.cast(app.activeProduct)
        lib = app.materialLibraries.itemByName("Fusion 360 Appearance Library") or app.materialLibraries.item(0)
        dark = lib.appearances.itemByName("Plastic - Matte (Black)")
        alu = lib.appearances.itemByName("Aluminum - Satin")
        if dark:
            body.appearance = des.appearances.addByCopy(dark, "xl430_body") if des.appearances.itemByName("xl430_body") is None else des.appearances.itemByName("xl430_body")
        if alu:
            horn.appearance = des.appearances.addByCopy(alu, "xl430_horn") if des.appearances.itemByName("xl430_horn") is None else des.appearances.itemByName("xl430_horn")
    except Exception:
        pass




def run(_context: str):
    """Fusion이 스크립트를 실행할 때 부르는 함수"""
    try:
        des = adsk.fusion.Design.cast(app.activeProduct)
        if des is None:
            ui.messageBox("디자인 작업공간에서 실행해 주세요.")
            return
        if des.designType != adsk.fusion.DesignTypes.ParametricDesignType:
            des.designType = adsk.fusion.DesignTypes.ParametricDesignType
        root = des.rootComponent
        occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        comp = occ.component
        comp.name = "XL430-W250T"
        build_xl430(comp)
        app.activeViewport.fit()
        ui.messageBox("XL430-W250T를 만들었어요.")
    except:  # pylint:disable=bare-except
        msg = traceback.format_exc()
        app.log("Failed:\n" + msg)
        ui.messageBox("만들지 못했어요. 이 내용을 보내 주세요:\n\n" + msg[-1500:])
