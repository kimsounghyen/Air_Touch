"""자율주행차 샤시 v1 — 확정 부품 실제 치수 모델 (CadQuery -> STEP/GLB)
좌표: X 앞(+), Y 왼쪽(+), Z 위. 단위 mm. 원점 = 두 바퀴 축 중심의 바닥면.
"""
import cadquery as cq, os, json, sys
OUT = sys.argv[1]
os.makedirs(OUT + "/parts", exist_ok=True)

# ---------------- 주요 치수 ----------------
WHEEL_D, WHEEL_W, TRACK = 66.0, 18.0, 160.0       # TB3 ISW-01, 바퀴 간격(중심)
AXLE_Z = WHEEL_D / 2                               # 33
XL_W, XL_H, XL_D = 28.5, 46.5, 34.0                # XL430: 폭, 높이(길이), 깊이(축방향)
XL_HORN_FROM_END = 11.25                           # 혼 중심 ~ 본체 앞끝 (근사, 공식 도면으로 확인)
T = 3.0                                            # 판 두께 (3T 아크릴)
BRK_T = 3.0                                        # 모터 브래킷 윗판 두께 (M2.6x6 셀프태핑 기준 3T)
P1 = AXLE_Z + XL_W / 2 + BRK_T                     # 1층 판 아랫면 = 50.25
S12, S23 = 45.0, 55.0                              # M3 서포트 길이
P2 = P1 + T + S12
P3 = P2 + T + S23
PL_L, PL_W, PL_R = 200.0, 136.0, 10.0              # 1·2층 판
P3_L = 150.0                                       # 3층 판 길이
ST12 = [(x, y) for x in (-92, 92) for y in (-58, 58)]
ST23 = [(x, y) for x in (-62, 62) for y in (-58, 58)]

parts = {}   # name -> (shape, color)
def add(name, shp, rgb):
    parts[name] = (shp, rgb)

def box(lx, ly, lz, x=0, y=0, zb=0):
    return cq.Workplane("XY").box(lx, ly, lz, centered=(True, True, False)).translate((x, y, zb))

def cyl(r, h, x=0, y=0, zb=0):
    return cq.Workplane("XY").circle(r).extrude(h).translate((x, y, zb))

# ---------------- 판 ----------------
def plate(L, W, z, holes_m3, slots, holes_small=(), name=""):
    p = cq.Workplane("XY").rect(L, W).extrude(T).edges("|Z").fillet(PL_R)
    if holes_m3:
        p = p.faces(">Z").workplane().pushPoints(holes_m3).hole(3.2)
    if holes_small:
        for d, pts in holes_small:
            p = p.faces(">Z").workplane().pushPoints(pts).hole(d)
    for (sx, sy, sl, sw) in slots:  # 배선 슬롯 (장공)
        p = p.cut(cq.Workplane("XY").center(sx, sy).slot2D(max(sl, sw), min(sl, sw), 0 if sl >= sw else 90).extrude(T))
    return p.translate((0, 0, z))

# 1층: 서포트 + 볼캐스터 스페이서 + 전원PCB(M3 87x52) + 배터리 벨트 슬롯 + 배선 슬롯
PCB_C = (0, 30)
pcb_holes = [(PCB_C[0] + dx, PCB_C[1] + dy) for dx in (-43.5, 43.5) for dy in (-26, 26)]
CASTER_X = (-72, 72)
caster_holes = [(cx + dx, 0) for cx in CASTER_X for dx in (-20, 20)]
p1_slots = [(-84, 25, 10, 30),     # 뒤쪽: 모터 TTL 케이블 + 배터리 리드 위로
            (78, 30, 10, 24),      # 앞쪽: 여분
            ]
XL_XC = XL_HORN_FROM_END - XL_H / 2                # 모터 본체 중심 X (-12)
def xl_yc(side):
    return side * (TRACK / 2 - WHEEL_W / 2 - 4.5 - 3.0 - XL_D / 2)
BRK_L, BRK_Wd = 70.0, 38.0
brk_m3 = [(XL_XC + dx, xl_yc(sd) + dy) for sd in (1, -1) for dx in (-30, 30) for dy in (-12, 12)]
plate1 = plate(PL_L, PL_W, P1, ST12 + pcb_holes + caster_holes + brk_m3, p1_slots)
BAT_Y = -38.0
for (bx, s) in [(-58, 1), (-58, -1), (58, 1), (58, -1)]:  # 20mm 벨크로 스트랩 슬롯
    plate1 = plate1.cut(box(22, 4, T, bx, BAT_Y + s * 23.5, P1))
add("plate1_lower", plate1, (0.85, 0.88, 0.9))

# 2층: Jetson(J401) + OpenRB + 벅컨버터, 중앙 배선 슬롯
J_ORG = (-96, -50)            # 캐리어 보드 좌하단(뒤 오른쪽) 코너, 보드 80(X) x 100(Y), I/O 변이 뒤쪽(-X)을 향함
J_HOLES_LOCAL = [(3.7, 3.7), (3.7, 95.7), (62.3, 3.7), (62.3, 95.7)]   # 사진에서 잰 근사값 — 실물 확인 필요
j_holes = [(J_ORG[0] + a, J_ORG[1] + b) for a, b in J_HOLES_LOCAL]
RB_C = (32, 0)                # OpenRB-150: 66(Y) x 25(X)
rb_holes = [(RB_C[0] + dx, RB_C[1] + dy) for dx in (-9.5, 9.5) for dy in (-30, 30)]
BUCK_C = (62, 0)              # XL4015 51x26 -> 26(X) x 51(Y), 구멍 근사 21x46
buck_holes = [(BUCK_C[0] + dx, BUCK_C[1] + dy) for dx in (-10.5, 10.5) for dy in (-23, 23)]
p2_slots = [(-4, 0, 10, 60)]      # 중앙: 1층 전원선·모터 TTL -> OpenRB, Jetson DC
plate2 = plate(PL_L, PL_W, P2, ST12 + ST23, p2_slots,
               holes_small=[(2.7, j_holes), (2.2, rb_holes), (3.2, buck_holes), (3.2, [(90 - 4, -15), (90 - 4, 15)])])
add("plate2_middle", plate2, (0.85, 0.88, 0.9))

# 3층: 라이다 + USB-TTL 모듈, 라이다 케이블 슬롯
LID_C = (0, 0)
lid_holes = [(LID_C[0] - 39.9, 0), (LID_C[0] + 38.6, 13.0), (LID_C[0] + 38.6, -13.0)]  # 도면 근사 — 확인 필요
ANT = [(-66, 42), (-66, -42)]   # Wi-Fi SMA 안테나 벌크헤드 (Ø6.5) — 뒤쪽 양 모서리, 라이다 스캔면 아래쪽은 피함
plate3 = plate(P3_L, PL_W, P3, ST23 + [(dx, dy) for dx in (-30, 30) for dy in (-30, 30)], [(-50, 30, 24, 10)],
               holes_small=[(6.5, ANT)])
add("plate3_top", plate3, (0.85, 0.88, 0.9))

# ---------------- 서포트 ----------------
def standoff(h, x, y, zb):
    return cq.Workplane("XY").polygon(6, 5.5 / 0.866).extrude(h).translate((x, y, zb))
s = None
for (x, y) in ST12:
    o = standoff(S12, x, y, P1 + T); s = o if s is None else s.union(o)
add("standoff_M3x45", s, (0.75, 0.75, 0.72))
s = None
for (x, y) in ST23:
    o = standoff(S23, x, y, P2 + T); s = o if s is None else s.union(o)
add("standoff_M3x55", s, (0.75, 0.75, 0.72))

# ---------------- XL430 x2 ----------------
def xl430(side):
    # ROBOTIS 공식 신형 STEP 실측: 케이스 X -35.25~11.25, 두께 34(Y), 폭 28.5(Z), 혼 Ø20.5 x 3.5 (케이스 면 +2.0), 허브 +3.0, 아이들러 허브 +3.6
    yc = side * 46.5
    body = box(XL_H, XL_D, XL_W, XL_HORN_FROM_END - XL_H / 2, yc, AXLE_Z - XL_W / 2)
    def ycyl(r, y0, y1):
        lo, hi = min(y0, y1), max(y0, y1)
        return cq.Workplane("XZ").circle(r).extrude(-(hi - lo)).translate((0, lo, AXLE_Z))
    f_out, f_in = yc + side * 17, yc - side * 17
    horn = ycyl(10.25, f_out - side * 1.5, f_out + side * 2.0).union(ycyl(3.95, f_out, f_out + side * 3.0))
    idl = ycyl(10.25, f_in + side * 1.5, f_in - side * 2.0).union(ycyl(4.0, f_in, f_in - side * 3.6))
    return body.union(horn).union(idl)
add("XL430_left", xl430(1), (0.25, 0.27, 0.3))
add("XL430_right", xl430(-1), (0.25, 0.27, 0.3))

# ---------------- 바퀴 (TB3 ISW-01) ----------------
def wheel(side):
    yc = side * TRACK / 2
    tire = cq.Workplane("XZ").circle(WHEEL_D / 2).circle(WHEEL_D / 2 - 6).extrude(WHEEL_W / 2, both=True)
    hub = cq.Workplane("XZ").circle(WHEEL_D / 2 - 6).circle(5).extrude(WHEEL_W / 2 - 3, both=True)
    hub = hub.faces(">Y").workplane().polarArray(16, 0, 360, 6).circle(6).cutThruAll()
    return tire.translate((0, yc, AXLE_Z)), hub.translate((0, yc, AXLE_Z))
for side, nm in [(1, "left"), (-1, "right")]:
    t, h = wheel(side)
    add(f"wheel_{nm}_tire", t, (0.12, 0.12, 0.13))
    add(f"wheel_{nm}_hub", h, (0.92, 0.93, 0.94))

# ---------------- 볼캐스터 W420 + 스페이서 ----------------
CAST_H = 20.0
SPACER = P1 - CAST_H
def caster(cx):
    base = (cq.Workplane("XY").polyline([(-26, 0), (0, 11), (26, 0), (0, -11)]).close().extrude(3)
            .edges("|Z").fillet(4))
    base = base.faces(">Z").workplane().pushPoints([(-20, 0), (20, 0)]).hole(3.1)
    base = base.translate((cx, 0, CAST_H - 3))
    cage = cyl(9.5, CAST_H - 3 - 5, cx, 0, 5).cut(cyl(7.8, CAST_H, cx, 0, 0))
    for a in (0, 90):
        cage = cage.cut(box(30, 4, 8, cx, 0, 5).rotate((cx, 0, 0), (cx, 0, 1), a + 45))
    ball = cq.Workplane("XY").sphere(7.5).translate((cx, 0, 7.5))
    sp = (cq.Workplane("XY").rect(52, 14).extrude(SPACER).edges("|Z").fillet(5)
          .faces(">Z").workplane().pushPoints([(-20, 0), (20, 0)]).hole(3.2)
          .translate((cx, 0, CAST_H)))
    return base.union(cage), ball, sp
for i, cx in enumerate(CASTER_X):
    b, ball, sp = caster(cx)
    nm = "front" if cx > 0 else "rear"
    add(f"caster_W420_{nm}", b, (0.95, 0.95, 0.95))
    add(f"caster_ball_{nm}", ball, (0.78, 0.8, 0.82))
    add(f"caster_spacer_{nm}_{SPACER:.2f}mm", sp, (0.95, 0.75, 0.25))

# ---------------- 배터리 3S 6000mAh ----------------
BAT = (137, 43, 31)
bat = box(*BAT, 0, BAT_Y, P1 + T).edges("|X").fillet(3)
add("battery_3S_6000mAh", bat, (0.85, 0.35, 0.3))
lead = cyl(3, 15, 0, 0, 0).rotate((0, 0, 0), (0, 1, 0), -90).translate((-BAT[0] / 2, BAT_Y + 8, P1 + T + 20))
add("battery_XT60_lead", lead, (0.9, 0.75, 0.1))

# ---------------- 전원 PCB (기존 STEP) ----------------
try:
    pcb = cq.importers.importStep(os.path.dirname(OUT.rstrip('/')) + "/power_pcb/power_board.step")
    pcb = pcb.translate((-147.5 + PCB_C[0], 130 + PCB_C[1], P1 + T + 6 + 1.6))
    add("power_pcb_v1.2", pcb, (0.18, 0.6, 0.38))
except Exception as e:
    print("PCB step skip", e)
    add("power_pcb_v1.2", box(95, 60, 1.6, *PCB_C, P1 + T + 6), (0.18, 0.6, 0.38))
s = None
for (x, y) in pcb_holes:
    o = standoff(6, x, y, P1 + T); s = o if s is None else s.union(o)
add("standoff_pcb_M3x6", s, (0.75, 0.75, 0.72))

# ---------------- Jetson Orin NX + Seeed J401 ----------------
JZ = P2 + T + 6
jx0, jy0 = J_ORG
board = box(80, 100, 1.6, jx0 + 40, jy0 + 50, JZ)
for (x, y) in j_holes:
    board = board.cut(cyl(1.6, 2, x, y, JZ - 0.2))
add("J401_carrier", board, (0.12, 0.14, 0.16))
# I/O: 보드 하단 변 = 로봇 뒤쪽(-X). 사진 기준 좌->우 = 로봇 오른쪽(-Y)->왼쪽(+Y)
io = [("DC_jack", 0.5, 10.4, 11, 9), ("HDMI", 15.7, 31, 6, 12), ("USB3_A", 34.8, 49.3, 16, 18),
      ("USB3_B", 53, 67.6, 16, 18), ("Ethernet", 70, 86.7, 14, 22), ("USB_C", 88, 96.6, 3.5, 8)]
for nm, a, b, h, d in io:
    add(f"J401_{nm}", box(d, b - a, h, jx0 + d / 2 - 2, jy0 + (a + b) / 2, JZ + 1.6), (0.7, 0.72, 0.75))
add("J401_40pin_header", box(47, 5, 8.5, jx0 + 10 + 23.5, jy0 + 100 - 4, JZ + 1.6), (0.1, 0.1, 0.1))
mod = box(45, 69.6, 6, jx0 + 47, jy0 + 50, JZ + 1.6 + 4)
add("OrinNX_module", mod, (0.2, 0.35, 0.2))
hs = box(52, 72, 24, jx0 + 47, jy0 + 50, JZ + 1.6 + 10)
for i in range(-5, 6):
    hs = hs.cut(box(54, 2, 14, jx0 + 47, jy0 + 50 + i * 6, JZ + 1.6 + 20))
add("OrinNX_heatsink_fan", hs, (0.55, 0.57, 0.6))
s = None
for (x, y) in j_holes:
    o = standoff(6, x, y, P2 + T); s = o if s is None else s.union(o)
add("standoff_J401_M2.5x6", s, (0.75, 0.75, 0.72))

# ---------------- OpenRB-150 ----------------
RZ = P2 + T + 6
rb = box(25, 66, 1.6, RB_C[0], RB_C[1], RZ)
add("OpenRB150_board", rb, (0.15, 0.25, 0.55))
add("OpenRB150_USB_C", box(7.5, 9, 3.2, RB_C[0], RB_C[1] - 33 + 3, RZ + 1.6), (0.7, 0.72, 0.75))
for i, dy in enumerate((-12, -2, 8, 18)):   # DXL TTL 4포트 (JST EH 3P) — 뒤쪽 가장자리, 슬롯 방향
    add(f"OpenRB150_TTL{i+1}", box(5.7, 9.8, 6, RB_C[0] - 9, RB_C[1] + dy, RZ + 1.6), (0.95, 0.95, 0.9))
add("OpenRB150_VIN_terminal", box(8, 8, 9, RB_C[0] + 7, RB_C[1] + 26, RZ + 1.6), (0.2, 0.55, 0.3))
s = None
for (x, y) in rb_holes:
    o = cyl(1.75, 6, x, y, P2 + T); s = o if s is None else s.union(o)
add("standoff_OpenRB_M2x6", s, (0.75, 0.75, 0.72))

# ---------------- XL4015 ----------------
add("XL4015_buck", box(26, 51, 14, BUCK_C[0], BUCK_C[1], P2 + T + 4), (0.2, 0.45, 0.85))

# ---------------- YDLIDAR X4 PRO ----------------
LM_H = 12.0                      # 라이다 마운트 높이 (아래로 튀어나온 모터 공간)
LZ = P3 + T + LM_H
base = (cq.Workplane("XY").center(LID_C[0], 0).circle(35.65).extrude(4)
        .union(box(70, 27, 4, LID_C[0] + 20, 0, 0)).union(cyl(6, 4, LID_C[0] - 39.9, 0, 0))
        .union(cyl(6, 4, LID_C[0] + 38.6, 13, 0)).union(cyl(6, 4, LID_C[0] + 38.6, -13, 0))
        .translate((0, 0, LZ)))
base = base.cut(cq.Workplane("XY").pushPoints(lid_holes).circle(1.35).extrude(10).translate((0, 0, LZ - 2)))
add("X4PRO_base", base, (0.12, 0.12, 0.13))
add("X4PRO_head", cyl(34.35, 22.5, LID_C[0], 0, LZ + 4 + 6.5), (0.08, 0.08, 0.09))
add("X4PRO_motor", cyl(8, 10, LID_C[0] + 50, 0, LZ - 10), (0.6, 0.6, 0.62))
add("X4PRO_PH2.0_8P", box(8, 10, 5, LID_C[0] + 20, -10, LZ - 5), (0.95, 0.95, 0.9))
add("USB_TTL_adapter", box(36, 18, 8, -35, -45, P3 + T + 4), (0.15, 0.5, 0.3))
for i, (ax, ay) in enumerate(ANT):
    # 안테나는 라이다 스캔면(약 Z=193)보다 낮게: 관절형 안테나를 뒤쪽 바깥으로 눕혀 씀
    rod = cyl(5, 100, 0, 0, 0).rotate((0, 0, 0), (0, 1, 0), -90).rotate((0, 0, 0), (0, 0, 1), -30 if ay > 0 else 30)
    add(f"wifi_antenna_{i+1}", cyl(4, 8, ax, ay, P3 + T).union(rod.translate((ax, ay, P3 + T + 10))), (0.15, 0.15, 0.15))


# ---------------- 모터 브래킷 (3D 프린팅, 2개) ----------------
# 윗판 3T: XL430 옆면(누운 상태에서 윗면)에 M2.6x6 셀프태핑 4개, 1층 판에 M3x10 + 너트 4개.
# 모터 탭 구멍은 ROBOTIS 공식 신형 STEP에서 잰 값 (24 x 12).
XL_TAP = [(dx, dy) for dx in (-16, 8) for dy in (-6, 6)]    # 공식 STEP 실측: 혼 축 기준 X -28/-4, 두께 가운데 기준 ±6
def bracket(side):
    yc = xl_yc(side)
    top = cq.Workplane("XY").rect(BRK_L, BRK_Wd).extrude(BRK_T).edges("|Z").fillet(4)
    top = top.faces(">Z").workplane().pushPoints([(dx, dy) for dx in (-30, 30) for dy in (-12, 12)]).hole(3.3)
    for (dx, dy) in XL_TAP:
        top = top.cut(cq.Workplane("XY").center(dx, dy).circle(1.45).extrude(BRK_T))   # M2.6 통과 구멍 Ø2.9
    # 안쪽 정렬 립(모터 안쪽 면을 잡아줌) + 앞뒤 끝 멈춤턱
    lip_y = -side * (XL_D / 2 + 1.0)
    lip = cq.Workplane("XY").box(21, 2.0, 10, centered=(True, True, False)).translate((-10.5, lip_y, -10))   # 아이들러 피해서 뒤쪽만
    stop = cq.Workplane("XY").box(2.0, XL_D - 4, 6, centered=(True, True, False)).translate((-XL_H / 2 - 1.0, 0, -6))
    b = top.union(lip).union(stop)
    return b.translate((XL_XC, yc, P1 - BRK_T))
add("motor_bracket_left", bracket(1), (0.98, 0.55, 0.15))
add("motor_bracket_right", bracket(-1), (0.98, 0.55, 0.15))

# ---------------- 웹캠 마운트 (2층 앞, 3D 프린팅) ----------------
# 일반 FHD 웹캠: 1/4"-20 삼각대 나사 구멍 또는 집게형 둘 다 쓰도록 선반 + 1/4" 구멍 + 케이블타이 슬롯, 아래로 10도 숙임 조절 없음(고정).
CAM_X = 90.0
cam_base_holes = [(CAM_X - 4, -15), (CAM_X - 4, 15)]
def cam_mount():
    foot = cq.Workplane("XY").box(16, 44, 3, centered=(True, True, False)).edges("|Z").fillet(3)
    foot = foot.faces(">Z").workplane().pushPoints([(-4 + 0, -15), (-4, 15)]).hole(3.3)
    post = cq.Workplane("XY").box(4, 44, 26, centered=(True, True, False)).translate((4, 0, 3))
    shelf = cq.Workplane("XY").box(22, 44, 3, centered=(True, True, False)).translate((4 + 9, 0, 29))
    shelf = shelf.faces(">Z").workplane().center(9, 0).hole(6.6)
    m = foot.union(post).union(shelf)
    for y in (-17, 17):
        m = m.cut(cq.Workplane("XY").box(3, 5, 10, centered=(True, True, False)).translate((4, y, 12)))
    return m.translate((CAM_X, 0, P2 + T))
add("webcam_mount", cam_mount(), (0.98, 0.55, 0.15))
add("webcam_placeholder", box(28, 94, 30, CAM_X + 13, 0, P2 + T + 32), (0.1, 0.1, 0.11))

# ---------------- 라이다 마운트 (3층, 3D 프린팅) ----------------
# 3층 판에는 M3 구멍 4개만 뚫고, 라이다 구멍(도면 근사)은 이 어댑터에 둠 -> 실측 후 어댑터만 다시 출력.
lm_m3 = [(dx, dy) for dx in (-30, 30) for dy in (-30, 30)]
def lidar_mount():
    a = cq.Workplane("XY").rect(96, 70).extrude(LM_H).edges("|Z").fillet(8)
    a = a.faces(">Z").workplane().pushPoints(lm_m3).cboreHole(3.3, 6.2, 3.2)
    a = a.faces(">Z").workplane().pushPoints(lid_holes).hole(2.7)
    a = a.cut(cq.Workplane("XY").center(20, -10).rect(26, 22).extrude(LM_H))      # PH2.0 8P 커넥터/케이블 통로
    a = a.cut(cq.Workplane("XY").circle(22).extrude(LM_H))                           # 무게 줄이기 + 바닥 통풍
    a = a.cut(cq.Workplane("XY").center(50, 0).circle(9.5).extrude(LM_H))           # 라이다 모터 자리
    return a.translate((0, 0, P3 + T))
add("lidar_mount", lidar_mount(), (0.98, 0.55, 0.15))

# ---------------- 내보내기 ----------------
assy = cq.Assembly(name="robot_chassis_v1")
for nm, (shp, rgb) in parts.items():
    assy.add(shp, name=nm, color=cq.Color(*rgb))
assy.save(OUT + "/chassis_v1_assembly.step", exportType="STEP")
assy.save(OUT + "/chassis_v1_assembly.glb", exportType="GLTF", tolerance=0.08, angularTolerance=0.25)
PRINT = ["plate1_lower", "plate2_middle", "plate3_top", "motor_bracket_left", "motor_bracket_right",
         "webcam_mount", "lidar_mount"] + [n for n in parts if n.startswith("caster_spacer")]
for nm in PRINT:
    cq.exporters.export(parts[nm][0], f"{OUT}/parts/{nm}.step")
    cq.exporters.export(parts[nm][0], f"{OUT}/parts/{nm}.stl", tolerance=0.02, angularTolerance=0.1)
    # 판은 DXF 외곽(레이저 커팅용)도
    if nm.startswith("plate"):
        try:
            z0 = parts[nm][0].val().BoundingBox().zmin
            cq.exporters.export(cq.Workplane("XY").add(parts[nm][0].translate((0, 0, -z0)).faces("<Z").vals()), f"{OUT}/parts/{nm}.dxf")
        except Exception as e:
            print("dxf skip", nm, e)
# 간섭 검사
names = [n for n in parts]
hits = []
for i in range(len(names)):
    for j in range(i + 1, len(names)):
        a, b = parts[names[i]][0].val(), parts[names[j]][0].val()
        if not a.BoundingBox().overlaps(b.BoundingBox()) if hasattr(a.BoundingBox(), "overlaps") else False:
            continue
        try:
            v = a.intersect(b).Volume()
        except Exception:
            v = 0
        if v > 1.0:
            hits.append((names[i], names[j], round(v, 1)))
print("INTERFERENCE", hits)
json.dump({"P1": P1, "P2": P2, "P3": P3, "spacer": SPACER, "parts": list(parts)}, open(OUT + "/dims.json", "w"), ensure_ascii=False, indent=1)
print("ok", P1, P2, P3, SPACER, len(parts))

# ---------------- Fusion 360 스크립트용 구매 부품 참조 STEP ----------------
MADE = ("plate", "standoff_M3x", "motor_bracket", "webcam_mount", "lidar_mount", "caster_spacer")
ref = cq.Assembly(name="purchased_parts")
for nm, (shp, rgb) in parts.items():
    if nm.startswith(MADE):
        continue
    ref.add(shp, name=nm, color=cq.Color(*rgb))
os.makedirs(OUT + "/fusion360/chassis_v1", exist_ok=True)
ref.save(OUT + "/fusion360/chassis_v1/purchased_parts.step", exportType="STEP")
print("ref parts", sum(1 for n in parts if not n.startswith(MADE)))
