#!/usr/bin/env python3
"""프런티어 탐색: SLAM 지도(/map)에서 '아는 빈 칸'과 '모르는 칸'의 경계(프런티어)를 찾아
가장 가까운 큰 프런티어로 Nav2 목표를 보내는 것을 반복합니다. 더 갈 곳이 없으면 멈춥니다.

slam.launch.py explore:=true 로 같이 실행되거나, 단독으로:
    ros2 run av_navigation auto_explore.py
"""
import math

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


class AutoExplore(Node):
    def __init__(self):
        super().__init__('auto_explore')
        self.declare_parameter('min_frontier_cells', 8)     # 이보다 작은 프런티어 무시
        self.declare_parameter('min_goal_dist', 0.35)       # 너무 가까운 프런티어 무시(m)
        self.declare_parameter('clearance', 0.18)           # 목표 주변에 벽이 없어야 하는 거리(m)
        self.declare_parameter('goal_timeout', 90.0)        # 목표 하나당 최대 시간(s)
        self.declare_parameter('done_after_empty', 3)       # 프런티어 없음이 연속 n번이면 종료
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.map = None
        self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)
        self.tf = Buffer()
        TransformListener(self.tf, self, spin_thread=False)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.blacklist = []           # 실패한 목표 (x, y)
        self.goal_handle = None
        self.goal_xy = None
        self.goal_start = None
        self.empty_count = 0
        self.finished = False
        self.timer = self.create_timer(1.0, self.tick)
        self.get_logger().info('프런티어 탐색 시작')

    def on_map(self, msg):
        self.map = msg

    def robot_xy(self):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', Time())
            return t.transform.translation.x, t.transform.translation.y
        except Exception:
            return None

    def frontiers(self):
        m = self.map
        w, h, res = m.info.width, m.info.height, m.info.resolution
        g = np.array(m.data, dtype=np.int16).reshape(h, w)
        free = g == 0
        unknown = g == -1
        occ = g > 50
        # 빈 칸 중 4방향 이웃에 모르는 칸이 있는 것
        nb = np.zeros_like(unknown)
        nb[1:, :] |= unknown[:-1, :]
        nb[:-1, :] |= unknown[1:, :]
        nb[:, 1:] |= unknown[:, :-1]
        nb[:, :-1] |= unknown[:, 1:]
        fr = free & nb
        # 벽 근처 프런티어 제외 (clearance)
        c = max(1, int(self.get_parameter('clearance').value / res))
        occ_d = occ.copy()
        for dy in range(-c, c + 1):
            for dx in range(-c, c + 1):
                occ_d |= np.roll(np.roll(occ, dy, 0), dx, 1)
        fr &= ~occ_d
        # 연결된 덩어리로 묶기 (8방향 BFS)
        ys, xs = np.nonzero(fr)
        seen = set()
        cells = set(zip(ys.tolist(), xs.tolist()))
        groups = []
        for start in cells:
            if start in seen:
                continue
            stack, grp = [start], []
            seen.add(start)
            while stack:
                cy, cx = stack.pop()
                grp.append((cy, cx))
                for dy in (-1, 0, 1):
                    for dx in (-1, 0, 1):
                        n = (cy + dy, cx + dx)
                        if n in cells and n not in seen:
                            seen.add(n)
                            stack.append(n)
            groups.append(grp)
        ox, oy = m.info.origin.position.x, m.info.origin.position.y
        out = []
        for grp in groups:
            if len(grp) < self.get_parameter('min_frontier_cells').value:
                continue
            # 덩어리 중심에 가장 가까운 실제 프런티어 칸을 목표로
            a = np.array(grp)
            cy, cx = a.mean(0)
            k = np.argmin((a[:, 0] - cy) ** 2 + (a[:, 1] - cx) ** 2)
            gy, gx = a[k]
            out.append((ox + (gx + 0.5) * res, oy + (gy + 0.5) * res, len(grp)))
        return out

    def send(self, x, y, rx, ry):
        yaw = math.atan2(y - ry, x - rx)
        goal = NavigateToPose.Goal()
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        goal.pose = p
        self.goal_xy = (x, y)
        self.goal_start = self.get_clock().now()
        self.get_logger().info(f'프런티어 ({x:.2f}, {y:.2f})로 이동')
        fut = self.nav.send_goal_async(goal)
        fut.add_done_callback(self.on_accept)

    def on_accept(self, fut):
        h = fut.result()
        if not h.accepted:
            self.blacklist.append(self.goal_xy)
            self.goal_xy = None
            return
        self.goal_handle = h
        h.get_result_async().add_done_callback(self.on_result)

    def on_result(self, fut):
        st = fut.result().status
        if st != GoalStatus.STATUS_SUCCEEDED and self.goal_xy:
            self.get_logger().warn(f'프런티어 도달 실패(status={st}) → 제외')
            self.blacklist.append(self.goal_xy)
        self.goal_handle = None
        self.goal_xy = None

    def tick(self):
        if self.finished or self.map is None or not self.nav.server_is_ready():
            return
        if self.goal_xy is not None:
            limit = Duration(seconds=self.get_parameter('goal_timeout').value)
            if self.get_clock().now() - self.goal_start > limit and self.goal_handle:
                self.get_logger().warn('시간 초과 → 취소 후 제외')
                self.blacklist.append(self.goal_xy)
                self.goal_handle.cancel_goal_async()
                self.goal_xy = None
                self.goal_handle = None
            return
        r = self.robot_xy()
        if r is None:
            return
        rx, ry = r
        mind = self.get_parameter('min_goal_dist').value
        cands = []
        for x, y, n in self.frontiers():
            d = math.hypot(x - rx, y - ry)
            if d < mind or any(math.hypot(x - bx, y - by) < 0.3 for bx, by in self.blacklist):
                continue
            cands.append((d - 0.01 * n, x, y))   # 가깝고 큰 프런티어 우선
        if not cands:
            self.empty_count += 1
            if self.empty_count >= self.get_parameter('done_after_empty').value:
                self.get_logger().info('더 탐색할 프런티어 없음 → 탐색 완료. 지도 저장: '
                                       'ros2 run nav2_map_server map_saver_cli -f <경로>')
                self.finished = True
            return
        self.empty_count = 0
        _, x, y = min(cands)
        self.send(x, y, rx, ry)


def main():
    rclpy.init()
    node = AutoExplore()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
