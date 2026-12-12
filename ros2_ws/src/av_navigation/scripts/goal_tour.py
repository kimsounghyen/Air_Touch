#!/usr/bin/env python3
"""Nav2 목표 지점 순회

ros2 run av_navigation goal_tour.py --ros-args -p waypoints:="x,y,yaw; x,y,yaw; ..." [-p loop:=false]

각 목표를 NavigateToPose 액션으로 차례로 보내고 결과를 출력합니다.
모두 성공하면 종료 코드 0, 하나라도 실패하면 1.
"""
import math
import sys

import rclpy
import rclpy.task
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node


def parse(text):
    pts = []
    for chunk in text.split(';'):
        chunk = chunk.strip()
        if not chunk:
            continue
        v = [float(s) for s in chunk.split(',')]
        pts.append((v[0], v[1], v[2] if len(v) > 2 else 0.0))
    return pts


class GoalTour(Node):
    def __init__(self):
        super().__init__('goal_tour')
        # 기본값: test_arena 지도(map 좌표). 기둥을 돌아 오른쪽 아래 → 오른쪽 위 → 왼쪽 위 → 출발점
        self.declare_parameter('waypoints', '1.2,0.0,1.57; 1.5,2.7,3.14; -1.4,2.6,-1.57; 0.0,0.0,0.0')
        self.declare_parameter('loop', False)
        self.declare_parameter('timeout', 180.0)   # 목표 하나당 제한 시간(시뮬레이션 시간 기준 아님, 벽시계 s)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def go(self, x, y, yaw):
        goal = NavigateToPose.Goal()
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        goal.pose = p
        self.get_logger().info(f'목표 ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°) 전송')
        for attempt in range(30):   # Nav2가 막 켜진 직후에는 활성화 전이라 거부될 수 있음 → 재시도
            fut = self.client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, fut)
            handle = fut.result()
            if handle.accepted:
                break
            self.get_logger().warn('목표 거부됨 (Nav2 준비 중?) → 2초 후 재시도')
            rclpy.spin_until_future_complete(self, rclpy.task.Future(), timeout_sec=2.0)
        else:
            self.get_logger().error('목표가 계속 거부됨')
            return False
        res = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res, timeout_sec=self.get_parameter('timeout').value)
        if not res.done():
            self.get_logger().error('시간 초과 → 취소')
            handle.cancel_goal_async()
            return False
        ok = res.result().status == GoalStatus.STATUS_SUCCEEDED
        (self.get_logger().info if ok else self.get_logger().error)(
            '도착' if ok else f'실패 (status={res.result().status})')
        return ok

    def run(self):
        if not self.client.wait_for_server(timeout_sec=60.0):
            self.get_logger().error('navigate_to_pose 액션 서버 없음 (Nav2가 떠 있나요?)')
            return False
        pts = parse(self.get_parameter('waypoints').value)
        all_ok = True
        while True:
            for x, y, yaw in pts:
                all_ok &= self.go(x, y, yaw)
            if not self.get_parameter('loop').value:
                return all_ok


def main():
    rclpy.init()
    node = GoalTour()
    ok = node.run()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
