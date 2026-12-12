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
