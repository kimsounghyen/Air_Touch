#!/usr/bin/env python3
"""차선 주행 연습용 월드(worlds/lane_track.sdf) 생성기.

트랙: 직선 1.6m + 반원 2개(스타디움형), 차선 폭 0.40m(차폭 0.178m의 약 2.2배),
흰 실선 2개(바깥/안쪽, 폭 3cm). 바깥 벽 4x4m는 라이다 SLAM용.
치수를 바꾸려면 아래 상수를 고치고 다시 실행:
    python3 tools/gen_lane_track.py > worlds/lane_track.sdf
"""
import math

STRAIGHT = 1.6     # 직선 길이 (m)
R_CENTER = 0.70    # 차선 중심 반원 반지름 (m)
LANE_W = 0.40      # 차선 폭 (m)
LINE_W = 0.03      # 흰 선 폭 (m)
ARC_SEG = 40       # 반원 하나를 나누는 조각 수

HEADER = """<?xml version="1.0"?>
<!-- 자동 생성 파일: tools/gen_lane_track.py 로 다시 만들 수 있음 -->
<!-- 차선 주행 트랙: 스타디움형, 차선 폭 {lw:.2f}m, 흰 실선 2개. 시작점 (0, {y0:.2f}) 반시계 방향 -->
<sdf version="1.8">
  <world name="lane_track">
    <physics name="2ms" type="ignored"><max_step_size>0.002</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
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
          <material><ambient>0.25 0.25 0.27 1</ambient><diffuse>0.25 0.25 0.27 1</diffuse></material></visual>
      </link>
    </model>

    <model name="walls"><static>true</static><link name="link">
      <collision name="n"><pose>0 2 0.15 0 0 0</pose><geometry><box><size>4 0.05 0.3</size></box></geometry></collision>
      <visual name="n"><pose>0 2 0.15 0 0 0</pose><geometry><box><size>4 0.05 0.3</size></box></geometry></visual>
      <collision name="s"><pose>0 -2 0.15 0 0 0</pose><geometry><box><size>4 0.05 0.3</size></box></geometry></collision>
      <visual name="s"><pose>0 -2 0.15 0 0 0</pose><geometry><box><size>4 0.05 0.3</size></box></geometry></visual>
      <collision name="e"><pose>2 0 0.15 0 0 0</pose><geometry><box><size>0.05 4 0.3</size></box></geometry></collision>
      <visual name="e"><pose>2 0 0.15 0 0 0</pose><geometry><box><size>0.05 4 0.3</size></box></geometry></visual>
      <collision name="w"><pose>-2 0 0.15 0 0 0</pose><geometry><box><size>0.05 4 0.3</size></box></geometry></collision>
      <visual name="w"><pose>-2 0 0.15 0 0 0</pose><geometry><box><size>0.05 4 0.3</size></box></geometry></visual>
    </link></model>

    <!-- 트랙 밖 장애물 (SLAM 특징점용) -->
    <model name="box_ne"><static>true</static><pose>1.6 1.5 0.1 0 0 0.4</pose><link name="link">
      <collision name="c"><geometry><box><size>0.25 0.25 0.2</size></box></geometry></collision>
      <visual name="v"><geometry><box><size>0.25 0.25 0.2</size></box></geometry>
        <material><diffuse>0.9 0.5 0.1 1</diffuse><ambient>0.9 0.5 0.1 1</ambient></material></visual></link></model>
    <model name="box_sw"><static>true</static><pose>-1.5 -1.6 0.1 0 0 0</pose><link name="link">
      <collision name="c"><geometry><box><size>0.3 0.15 0.2</size></box></geometry></collision>
      <visual name="v"><geometry><box><size>0.3 0.15 0.2</size></box></geometry>
        <material><diffuse>0.9 0.5 0.1 1</diffuse><ambient>0.9 0.5 0.1 1</ambient></material></visual></link></model>
    <model name="pillar_in"><static>true</static><pose>0 0 0.15 0 0 0</pose><link name="link">
      <collision name="c"><geometry><cylinder><radius>0.08</radius><length>0.3</length></cylinder></geometry></collision>
      <visual name="v"><geometry><cylinder><radius>0.08</radius><length>0.3</length></cylinder></geometry>
        <material><diffuse>0.2 0.5 0.9 1</diffuse><ambient>0.2 0.5 0.9 1</ambient></material></visual></link></model>
"""

MAT = ("<material><diffuse>1 1 1 1</diffuse><ambient>1 1 1 1</ambient>"
       "<emissive>0.6 0.6 0.6 1</emissive></material>")


def seg(name, x, y, yaw, length):
    return (f'      <visual name="{name}"><pose>{x:.4f} {y:.4f} 0.001 0 0 {yaw:.4f}</pose>'
            f'<geometry><box><size>{length:.4f} {LINE_W} 0.001</size></box></geometry>{MAT}</visual>\n')


def line(prefix, r):
    out = []
    h = STRAIGHT / 2
    out.append(seg(f'{prefix}_s', 0, -r, 0, STRAIGHT + 0.01))   # 아래 직선
    out.append(seg(f'{prefix}_n', 0, r, 0, STRAIGHT + 0.01))    # 위 직선
    for side, cx, a0 in (('e', h, -math.pi / 2), ('w', -h, math.pi / 2)):
        for i in range(ARC_SEG):
            a1 = a0 + math.pi * i / ARC_SEG
            a2 = a0 + math.pi * (i + 1) / ARC_SEG
            am = (a1 + a2) / 2
            chord = 2 * r * math.sin(math.pi / ARC_SEG / 2) + 0.004
            out.append(seg(f'{prefix}_{side}{i}', cx + r * math.cos(am), r * math.sin(am),
                           am + math.pi / 2, chord))
    return ''.join(out)


def main():
    print(HEADER.format(lw=LANE_W, y0=-R_CENTER), end='')
    print('    <!-- 차선 (충돌 없음, 시각 요소만) -->')
    print('    <model name="lane"><static>true</static><link name="link">')
    print(line('outer', R_CENTER + LANE_W / 2), end='')
    print(line('inner', R_CENTER - LANE_W / 2), end='')
    print('    </link></model>')
    print('  </world>\n</sdf>')


if __name__ == '__main__':
    main()
