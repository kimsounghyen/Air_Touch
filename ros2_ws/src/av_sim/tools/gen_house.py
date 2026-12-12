#!/usr/bin/env python3
"""집 구조 월드(worlds/house.sdf) 생성기.

8x6m 집: 방 4개 + 가운데 복도, 문 폭 0.7m(차폭 0.178m의 약 4배), 가구 대신 상자·기둥.
    python3 tools/gen_house.py > worlds/house.sdf

  y=3 ┌──────────┬─────┬──────────────┐
      │  방 A     │     │   방 C        │
      │          ═ 복도 ═              │  ═ : 문
      ├──═──────┤     ├─────═────────┤ y=1 (오른쪽)
      │  방 B     │     │   거실 D      │ y=0 (왼쪽)
      │          ═     ═              │
  y=-3└──────────┴─────┴──────────────┘
    x=-4       x=-1  x=0.5           x=4
"""
T = 0.05     # 벽 두께
H = 0.30     # 벽 높이
DOOR = 0.7

# (x1, y1, x2, y2, [문 중심 위치(축 좌표)])  — 가로 또는 세로 벽만
WALLS = [
    (-4, 3, 4, 3, []), (-4, -3, 4, -3, []), (-4, -3, -4, 3, []), (4, -3, 4, 3, []),   # 바깥
    (-1, -3, -1, 3, [1.5, -1.5]),        # 왼쪽 방들 ↔ 복도
    (-4, 0, -1, 0, [-2.5]),              # 방 A ↔ 방 B
    (0.5, -3, 0.5, 3, [2.2, -0.8]),      # 복도 ↔ 방 C, 거실 D
    (0.5, 1, 4, 1, [2.8]),               # 방 C ↔ 거실 D
]

# 가구 배치 규칙: 벽에 딱 붙이거나(틈 0), 벽에서 0.45m 이상 띄운다.
# 0.2~0.4m 틈은 차(폭 0.18m)가 '들어갈 수는 있지만 돌 수 없는' 함정이 되어 Nav2가 갇힌다.
BOXES = [   # (이름, x, y, yaw, sx, sy, sz, 색)
    ('table', 2.0, -1.6, 0.0, 0.6, 0.4, 0.25, '0.6 0.4 0.2'),
    ('sofa', 3.4, -2.80, 0.0, 0.9, 0.35, 0.3, '0.3 0.3 0.6'),
    ('shelf', 1.3, 0.85, 0.0, 0.5, 0.25, 0.3, '0.6 0.4 0.2'),
    ('bed', -3.525, 2.375, 0.0, 0.9, 1.2, 0.25, '0.8 0.8 0.9'),
    ('desk', -2.0, -2.775, 0.0, 0.8, 0.4, 0.25, '0.6 0.4 0.2'),
    ('box_corr', -0.45, 0.6, 0.3, 0.25, 0.25, 0.2, '0.9 0.5 0.1'),
    ('cabinet', 3.725, 2.825, 0.0, 0.5, 0.3, 0.3, '0.6 0.4 0.2'),
]
CYLS = [    # (이름, x, y, 반지름, 높이)
    ('plant', 3.2, -0.2, 0.12, 0.3),
    ('lamp', -2.0, -1.0, 0.08, 0.3),
    ('pillar_c', 1.6, 2.2, 0.1, 0.3),
]


def box(name, x, y, yaw, sx, sy, sz, rgb='0.85 0.85 0.8'):
    return (f'      <collision name="{name}_c"><pose>{x:.3f} {y:.3f} {sz/2:.3f} 0 0 {yaw}</pose>'
            f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz}</size></box></geometry></collision>\n'
            f'      <visual name="{name}_v"><pose>{x:.3f} {y:.3f} {sz/2:.3f} 0 0 {yaw}</pose>'
            f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz}</size></box></geometry>'
            f'<material><diffuse>{rgb} 1</diffuse><ambient>{rgb} 1</ambient></material></visual>\n')


def wall_segments(x1, y1, x2, y2, doors):
    vertical = x1 == x2
    a0, a1 = (y1, y2) if vertical else (x1, x2)
    cuts = sorted((d - DOOR / 2, d + DOOR / 2) for d in doors)
    pieces, cur = [], a0
    for c0, c1 in cuts:
        pieces.append((cur, c0))
        cur = c1
    pieces.append((cur, a1))
    out = []
    for p0, p1 in pieces:
        L = p1 - p0
        if L <= 0.01:
            continue
        m = (p0 + p1) / 2
        if vertical:
            out.append((x1, m, T, L + T))
        else:
            out.append((m, y1, L + T, T))
    return out


def main():
    print('''<?xml version="1.0"?>
<!-- 자동 생성 파일: tools/gen_house.py 로 다시 만들 수 있음 -->
<!-- 8x6m 집 구조: 방 4개 + 복도, 문 폭 0.7m. 시작점 복도 아래 (-0.25, -2.2), 지도 좌표 = 월드 좌표 - (-0.25, -2.2) -->
<sdf version="1.8">
  <world name="house">
    <physics name="2ms" type="ignored"><max_step_size>0.002</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors"/>  <!-- 렌더 엔진은 런치의 render_engine 인자로 정함 -->
    <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.7 0.7 0.7 1</background></scene>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows><pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.4 0.2 -0.9</direction>
    </light>
    <model name="ground"><static>true</static>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>
          <material><ambient>0.35 0.33 0.3 1</ambient><diffuse>0.35 0.33 0.3 1</diffuse></material></visual>
      </link>
    </model>
    <model name="walls"><static>true</static><link name="link">''')
    i = 0
    for x1, y1, x2, y2, doors in WALLS:
        for cx, cy, sx, sy in wall_segments(x1, y1, x2, y2, doors):
            print(box(f'w{i}', cx, cy, 0, sx, sy, H), end='')
            i += 1
    print('    </link></model>')
    print('    <model name="furniture"><static>true</static><link name="link">')
    for n, x, y, yaw, sx, sy, sz, rgb in BOXES:
        print(box(n, x, y, yaw, sx, sy, sz, rgb), end='')
    for n, x, y, r, h in CYLS:
        print(f'      <collision name="{n}_c"><pose>{x} {y} {h/2} 0 0 0</pose><geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry></collision>')
        print(f'      <visual name="{n}_v"><pose>{x} {y} {h/2} 0 0 0</pose><geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>'
              f'<material><diffuse>0.2 0.6 0.3 1</diffuse><ambient>0.2 0.6 0.3 1</ambient></material></visual>')
    print('    </link></model>')
    print('  </world>\n</sdf>')


if __name__ == '__main__':
    main()
