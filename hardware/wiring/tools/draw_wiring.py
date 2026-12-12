#!/usr/bin/env python3
"""자율주행차 전체 배선도 SVG 생성기.

사용법: python3 draw_wiring.py <출력 폴더>
  -> wiring_diagram.svg 생성 (PNG는 render_png.js로 변환)
"""
import sys
from pathlib import Path

W, H = 1900, 1360
FONT = "'Noto Sans CJK KR','Noto Sans KR','Malgun Gothic','Apple SD Gothic Neo',sans-serif"

C = {
    "vbat": "#d62728",   # 배터리 전압 (+)
    "gnd": "#222222",    # GND (-)
    "v5": "#ff8c00",     # 5V
    "usb": "#1f77b4",    # USB 데이터
    "dxl": "#2ca02c",    # 다이나믹셀 TTL 버스
    "uart": "#9467bd",   # 라이다 UART 신호
    "rf": "#7f7f7f",     # 안테나/기타
    "box": "#f7f7f7",
    "pcb": "#e8f3e8",
    "edge": "#444444",
}

out = []


def esc(s):
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def text(x, y, s, size=14, weight="normal", anchor="start", color="#222", italic=False):
    st = ' font-style="italic"' if italic else ""
    out.append(
        f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{weight}" '
        f'text-anchor="{anchor}" fill="{color}"{st}>{esc(s)}</text>'
    )


def lines(x, y, rows, size=13, gap=19, **kw):
    for i, r in enumerate(rows):
        text(x, y + i * gap, r, size=size, **kw)


def box(x, y, w, h, title, fill=None, rows=(), title_size=17, dash=False, rx=10):
    d = ' stroke-dasharray="6,4"' if dash else ""
    out.append(
        f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{rx}" '
        f'fill="{fill or C["box"]}" stroke="{C["edge"]}" stroke-width="2"{d}/>'
    )
    if title:
        text(x + 12, y + 26, title, size=title_size, weight="bold")
    if rows:
        lines(x + 12, y + 50, rows)


def small(x, y, w, h, label, sub=None, fill="#ffffff"):
    out.append(
        f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="5" fill="{fill}" '
        f'stroke="{C["edge"]}" stroke-width="1.5"/>'
    )
    cy = y + h / 2 + (0 if sub else 5)
    text(x + w / 2, cy - (2 if sub else 0), label, size=13, weight="bold", anchor="middle")
    if sub:
        text(x + w / 2, cy + 15, sub, size=11, anchor="middle", color="#555")


def wire(pts, color, width=3.5, dash=False, halo=False):
    p = " ".join(f"{x},{y}" for x, y in pts)
    if halo:
        out.append(
            f'<polyline points="{p}" fill="none" stroke="#ffffff" stroke-width="{width + 7}" '
            f'stroke-linejoin="round"/>'
        )
    d = ' stroke-dasharray="8,5"' if dash else ""
    out.append(
        f'<polyline points="{p}" fill="none" stroke="{color}" stroke-width="{width}" '
        f'stroke-linejoin="round" stroke-linecap="round"{d}/>'
    )


def pair(pts, off=6, width=3.5):
    """+ (빨강) / - (검정) 전원 쌍. 첫 선을 기준으로 오른쪽/아래로 off만큼 평행 이동."""
    # 각 세그먼트 방향에 따라 수직 오프셋 계산 (축 정렬 선만 사용)
    def shifted(sign):
        res = []
        n = len(pts)
        for i, (x, y) in enumerate(pts):
            dx = dy = 0
            segs = []
            if i > 0:
                segs.append((pts[i - 1], pts[i]))
            if i < n - 1:
                segs.append((pts[i], pts[i + 1]))
            for (ax, ay), (bx, by) in segs:
                if ay == by:  # 수평선 -> y 이동
                    dy = sign * off
                else:  # 수직선 -> x 이동
                    dx = sign * off
            res.append((x + dx, y + dy))
        return res

    wire(shifted(-1), C["vbat"], width)
    wire(shifted(+1), C["gnd"], width)


def label(x, y, s, color="#222", size=12, anchor="start", bg=True, weight="bold"):
    if bg:
        wpx = len(s) * size * 0.62 + 8
        bx = x - 4 if anchor == "start" else (x - wpx / 2 if anchor == "middle" else x - wpx + 4)
        out.append(
            f'<rect x="{bx}" y="{y - size}" width="{wpx}" height="{size + 6}" rx="3" '
            f'fill="#ffffff" fill-opacity="0.92"/>'
        )
    text(x, y, s, size=size, weight=weight, anchor=anchor, color=color)


def dot(x, y, color):
    out.append(f'<circle cx="{x}" cy="{y}" r="5" fill="{color}"/>')


def build():
    out.append(
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" '
        f'viewBox="0 0 {W} {H}" font-family="{FONT}">'
    )
    out.append(f'<rect width="{W}" height="{H}" fill="#ffffff"/>')
    text(40, 52, "자율주행차 전체 배선도 (v1.0)", size=30, weight="bold")
    text(40, 84, "3S LiPo → 전원 분배 PCB v1.2 → Jetson Orin NX / OpenRB-150 + XL430 ×2 / XL4015(5V) → YDLIDAR X4 PRO  ·  "
         "빨강 = 배터리 + (9.9–12.6V), 검정 = GND, 주황 = 5V", size=15, color="#555")

    # ---------------- 배터리 + 전압 알람 ----------------
    box(40, 150, 240, 170, "3S LiPo 배터리", rows=[
        "11.1V 공칭 (9.9–12.6V 사용)",
        "용량 6000mAh 기준으로 계산",
        "출력: XT60(F) 리드",
        "밸런스 잭 JST-XH 4P",
    ])
    box(40, 410, 240, 110, "전압 알람 C66", fill="#fff7e6", rows=[
        "밸런스 잭에 꽂음 (방향 확인)",
        "경보 전압 3.5V/셀 설정",
        "(젯슨 하한 9V 보호)",
    ])
    wire([(160, 320), (160, 410)], C["rf"], width=2.5)
    label(168, 372, "밸런스 4P", color="#555", size=11)

    # 배터리 -> J1
    pair([(280, 230), (412, 230)])
    label(288, 212, "14–16AWG · XT60", color=C["vbat"])
    label(288, 258, "≤ 7.2A 피크", color="#555", weight="normal")

    # ---------------- 전원 PCB ----------------
    box(400, 130, 410, 380, "전원 분배 PCB v1.2  (95×60mm, 2oz)", fill=C["pcb"])
    small(412, 205, 72, 50, "J1", "BATT IN")
    small(510, 205, 80, 50, "F1", "ATO 15A")
    small(615, 205, 92, 50, "Q1", "P-MOSFET")
    small(738, 205, 72, 50, "J2", "OUT1")
    small(738, 375, 72, 50, "J3", "OUT2")
    wire([(484, 230), (510, 230)], C["vbat"], 3)
    wire([(590, 230), (615, 230)], C["vbat"], 3)
    wire([(707, 230), (738, 230)], C["vbat"], 3)
    wire([(722, 230), (722, 400), (738, 400)], C["vbat"], 3)
    dot(722, 230, C["vbat"])
    text(470, 196, "J1~J3 = XT60PW-M (수)  ·  VBAT_RAW → VBAT_F → VOUT", size=11, color="#555")
    small(415, 300, 135, 62, "SW1 슬라이드", "또는 J4 외부 버튼(XH-2P)")
    wire([(550, 331), (661, 331), (661, 255)], C["rf"], 2, dash=True)
    text(568, 324, "게이트 제어", size=11, color="#555")
    small(575, 380, 120, 40, "C1 1000µF 25V")
    small(575, 428, 120, 36, "D1 ON LED")
    wire([(695, 400), (722, 400)], C["vbat"], 2)
    text(412, 492, "GND: 하단 전면 동박 — 모든 XT60 (−) 공통", size=12, color="#333")
    text(412, 478, "SW1 OFF(기본) = 출력 차단, 배터리는 Q1 앞까지 살아 있음", size=11, color="#555")

    # ---------------- J2 -> 어댑터 -> 젯슨 ----------------
    pair([(810, 230), (880, 230)])
    small(880, 200, 190, 62, "XT60(F)–DC5525(M)", "어댑터 (중심 + / 바깥 −)", fill="#fff7e6")
    pair([(1070, 230), (1152, 230)])
    label(818, 212, "18AWG", color=C["vbat"])
    label(1076, 212, "18AWG", color=C["vbat"])
    label(1076, 258, "≤ 4A", color="#555", weight="normal")

    # ---------------- 젯슨 ----------------
    box(1150, 110, 450, 470, "Jetson Orin NX + reComputer J401", fill="#eef4fb", rows=[])
    small(1152, 205, 120, 50, "DC 잭", "5.5×2.5 · 9–19V")
    lines(1170, 290, [
        "M.2 Key M : NVMe SSD (장착 완료)",
        "M.2 Key E : Intel AX210 Wi-Fi/BT",
        "USB-C : 장치 모드 (플래싱 전용)",
        "          → 주변기기 연결 금지",
        "팬 : 4핀 5V PWM 헤더 (모듈 방열판)",
        "전원 모드 : 15W 권장 (nvpmodel)",
        "책상 개발 시 : 전원 어댑터를 DC 잭에",
        "  (배터리 쪽 플러그와 교대로 사용)",
    ], size=13, gap=21)
    # USB 포트들 (하단)
    small(1170, 528, 110, 50, "USB-A #1", "OpenRB-150")
    small(1300, 528, 110, 50, "USB-A #4", "예비 (키보드 등)")
    small(1430, 528, 110, 50, "USB-A #2", "라이다 USB-TTL")
    # 오른쪽 포트
    small(1490, 175, 110, 50, "M.2 Key E", "AX210")
    small(1490, 395, 110, 50, "USB-A #3", "웹캠")

    # 안테나
    box(1660, 140, 210, 110, "안테나 ×2", fill=C["box"], rows=["IPEX MHF4 → AX210", "MAIN / AUX 단자", "샤시 상판 바깥쪽 배치"], title_size=15)
    wire([(1600, 196), (1660, 196)], C["rf"], 2.5, dash=True)
    wire([(1600, 206), (1660, 206)], C["rf"], 2.5, dash=True)
    # 웹캠
    box(1660, 365, 210, 110, "웹캠 FHD 1080p", fill=C["box"], rows=["USB 2.0 · 5V 약 0.25A", "(젯슨 USB 전원)", "UVC → /dev/video0"], title_size=15)
    wire([(1600, 420), (1660, 420)], C["usb"], 4)
    label(1606, 410, "USB", color=C["usb"], size=11)

    # ---------------- J3 -> Y 케이블 ----------------
    pair([(810, 400), (858, 400)])
    small(858, 376, 96, 48, "Y 케이블", "XT60 1→2", fill="#fff7e6")
    label(814, 384, "18AWG", color=C["vbat"], size=11)
    # 분기 A -> OpenRB 단자 (아래로)
    pair([(906, 424), (906, 640), (580, 640), (580, 692)])
    label(700, 668, "분기 A: XT60(F) + 18–20AWG → 나사 단자  ≤ 2.7A", color=C["vbat"])
    # 분기 B -> XL4015
    pair([(954, 400), (1030, 400), (1030, 700)])
    label(1044, 470, "분기 B: 20AWG", color=C["vbat"])
    label(1044, 488, "≤ 0.5A", color="#555", weight="normal")

    # ---------------- OpenRB-150 ----------------
    box(300, 692, 400, 240, "ROBOTIS OpenRB-150", fill="#eef7ee", rows=[])
    small(520, 692, 120, 46, "Terminal VIN", "+ / − 나사 단자")
    lines(316, 762, [
        "전원 점퍼 → VIN(DXL) 쪽 (필수)",
        "VIN 3.7–12.6V, DXL 포트 최대 3A",
        "극성 반대 = 보드 영구 손상",
        "USB-C : 데이터 전용으로 젯슨과 연결",
        "TTL1 사용 · TTL2–4 비움 (57600bps)",
    ], size=13, gap=20)
    small(320, 886, 90, 46, "TTL1", "JST EH 3P")
    small(612, 740, 88, 46, "USB-C", "데이터")
    # OpenRB USB -> 젯슨 USB-A #1
    wire([(656, 740), (656, 600), (1225, 600), (1225, 578)], C["usb"], 4, halo=True)
    label(700, 592, "USB-A ↔ USB-C 데이터 케이블 20–30cm (충전 전용 케이블 X)", color=C["usb"])

    # ---------------- XL430 ×2 ----------------
    box(80, 1010, 250, 130, "XL430-W250-T  ID 1", fill="#f3f9f3", rows=["왼쪽 바퀴", "6.5–12V · 정지 1.3A", "포트 A ← OpenRB / 포트 B →"], title_size=15)
    box(400, 1010, 250, 130, "XL430-W250-T  ID 2", fill="#f3f9f3", rows=["오른쪽 바퀴", "6.5–12V · 정지 1.3A", "포트 A ← ID1 / 포트 B 비움"], title_size=15)
    wire([(365, 932), (365, 972), (205, 972), (205, 1010)], C["dxl"], 5)
    wire([(330, 1075), (400, 1075)], C["dxl"], 5)
    label(195, 998, "다이나믹셀 3P TTL 케이블 #1", color=C["dxl"], anchor="end")
    label(300, 1166, "케이블 #2 (데이지체인)", color=C["dxl"])
    text(80, 1196, "3P 핀: 1 GND · 2 VDD(배터리 전압) · 3 DATA  —  전원 켠 채로 꽂고 빼지 말 것", size=12, color="#333")
    text(80, 1216, "케이블이 짧으면 ID2를 OpenRB TTL2에 직접 연결해도 같은 버스 (전기적으로 동일)", size=12, color="#555")

    # ---------------- XL4015 ----------------
    box(930, 700, 230, 160, "XL4015 벅 컨버터", fill="#fff4e0", rows=[
        "IN+ / IN− : 9.9–12.6V",
        "OUT+ / OUT− : 5.0V 고정",
        "※ 라이다 연결 전에",
        "  멀티미터로 5.0V 맞춤",
    ], title_size=15)
    # 5V -> 라이다
    wire([(1160, 774), (1220, 774)], C["v5"], 3.5)
    wire([(1160, 786), (1220, 786)], C["gnd"], 3.5)
    label(1166, 762, "5V", color=C["v5"], size=11)

    # ---------------- 라이다 ----------------
    box(1220, 690, 300, 240, "YDLIDAR X4 PRO", fill="#f4effa", rows=[])
    lines(1236, 742, [
        "PH2.0-8P 커넥터 (핀 이름 기준 연결)",
        "VCC ← XL4015 OUT+ (4.8–5.2V)",
        "GND ← XL4015 OUT− + USB-TTL GND",
        "Tx  → USB-TTL RXD (3.3V, 128000bps)",
        "M_CTR : 비움 (기본 회전 속도)",
        "NC : 비움",
        "기동 0.8–1A · 동작 0.33A",
    ], size=13, gap=21)
    # 라이다 -> USB-TTL
    wire([(1520, 780), (1600, 780)], C["uart"], 3.5)
    wire([(1520, 800), (1600, 800)], C["gnd"], 3)
    label(1526, 770, "Tx→RXD", color=C["uart"], size=11)
    label(1530, 822, "GND", color=C["gnd"], size=11)

    # ---------------- USB-TTL ----------------
    box(1600, 700, 260, 170, "USB-TTL 모듈", fill="#f4effa", rows=[
        "RXD ← 라이다 Tx",
        "GND ↔ 라이다 GND",
        "TXD · VCC(5V/3.3V) 핀 비움",
        "로직 3.3V · 128000bps",
        "→ /dev/ttyUSB0",
    ], title_size=15)
    wire([(1730, 700), (1730, 640), (1485, 640), (1485, 578)], C["usb"], 4, halo=True)
    label(1560, 632, "USB 케이블", color=C["usb"])

    # ---------------- 범례 ----------------
    lx, ly = 720, 1000
    box(lx, ly, 470, 250, "범례", fill="#ffffff", title_size=16)
    items = [
        (C["vbat"], False, "배터리 + (VOUT, 9.9–12.6V)"),
        (C["gnd"], False, "GND (−) — 전 시스템 공통"),
        (C["v5"], False, "5V (XL4015 → 라이다)"),
        (C["usb"], False, "USB 데이터 (젯슨 호스트)"),
        (C["dxl"], False, "다이나믹셀 TTL 버스 (GND·VDD·DATA)"),
        (C["uart"], False, "라이다 UART 신호 (단방향)"),
        (C["rf"], True, "안테나 / 제어 신호 / 밸런스선"),
    ]
    for i, (col, dsh, s) in enumerate(items):
        yy = ly + 56 + i * 27
        wire([(lx + 16, yy - 5), (lx + 76, yy - 5)], col, 4, dash=dsh)
        text(lx + 90, yy, s, size=13)

    # ---------------- 전류 예산 ----------------
    bx, by = 1220, 960
    box(bx, by, 650, 350, "전류 예산 (배터리 11.1V 기준)", fill="#ffffff", title_size=16)
    rows = [
        ("부하", "일반 주행", "최악(피크)"),
        ("젯슨 (SSD·웹캠·AX210 포함)", "1.8A (20W)", "4.0A (45W)"),
        ("XL430 ×2", "0.5A", "2.6A (정지 토크)"),
        ("라이다 (XL4015 효율 88%)", "0.17A", "0.51A (기동)"),
        ("OpenRB-150 로직", "0.05A", "0.05A"),
        ("합계", "≈ 2.5A (28W)", "≈ 7.2A (80W)"),
    ]
    cx = [bx + 16, bx + 300, bx + 460]
    for i, r in enumerate(rows):
        yy = by + 60 + i * 26
        wgt = "bold" if i in (0, 5) else "normal"
        for j, cell in enumerate(r):
            text(cx[j], yy, cell, size=13, weight=wgt)
        if i in (0, 4):
            out.append(f'<line x1="{bx + 12}" y1="{yy + 8}" x2="{bx + 636}" y2="{yy + 8}" stroke="#bbb"/>')
    lines(bx + 16, by + 236, [
        "퓨즈 15A = 피크 7.2A의 약 2배 · J3 분기 합계 ≤ 3.2A",
        "주행 시간 (사용 가능 용량 80% 가정):",
        "  6000mAh → 일반 약 1.9시간 / 고부하(4A) 약 1.2시간",
        "  5000mAh → 약 1.6시간 / 2200mAh → 약 0.7시간",
        "추정치: 젯슨 실제 소비는 tegrastats로 측정해 갱신",
    ], size=13, gap=22)

    out.append("</svg>")
    return "\n".join(out)


if __name__ == "__main__":
    dst = Path(sys.argv[1] if len(sys.argv) > 1 else ".")
    dst.mkdir(parents=True, exist_ok=True)
    (dst / "wiring_diagram.svg").write_text(build(), encoding="utf-8")
    print("wrote", dst / "wiring_diagram.svg")
