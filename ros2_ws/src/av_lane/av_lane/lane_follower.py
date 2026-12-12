"""차선 추종 노드 (Pure Pursuit)

구독: /lane/target (PointStamped, base_link), /lane/detected (Bool), /scan (앞 장애물 정지용)
발행: /cmd_vel (geometry_msgs/Twist)

목표점 (x, y)까지 원호로 가는 곡률 k = 2y / (x² + y²) 를 계산하고
w = v·k. 곡률이 클수록 속도를 줄입니다. 차선을 lost_timeout 동안 못 찾거나
앞쪽 stop_distance 안에 장애물이 있으면 정지합니다.
"""
import math

import rclpy
from geometry_msgs.msg import PointStamped, Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool


class LaneFollower(Node):
    def __init__(self):
        super().__init__('lane_follower')
        d = self.declare_parameter
        d('speed', 0.12)              # 직선 속도 (m/s). XL430 한계 약 0.178m/s
        d('min_speed', 0.05)          # 급커브 최저 속도
        d('max_angular', 1.5)         # rad/s
        d('curv_slowdown', 0.5)       # 곡률 1/m 당 감속 비율
        d('lost_timeout', 0.6)        # s
        d('stop_distance', 0.25)      # 앞 장애물 정지 거리 (m, 라이다 기준)
        d('front_half_angle', 0.35)   # 앞쪽으로 보는 범위 ±rad
        d('rate', 20.0)
        self.target = None
        self.last_seen = None
        self.blocked = False
        self.stopped = True
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(PointStamped, '/lane/target', self.on_target, 10)
        self.create_subscription(Bool, '/lane/detected', self.on_detected, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(1.0 / self.get_parameter('rate').value, self.step)
        self.get_logger().info('차선 추종 시작')

    def on_target(self, msg):
        self.target = (msg.point.x, msg.point.y)
        self.last_seen = self.get_clock().now()

    def on_detected(self, msg):
        pass   # 검출 여부는 last_seen 시간으로 판단

    def on_scan(self, msg):
        ha = self.get_parameter('front_half_angle').value
        sd = self.get_parameter('stop_distance').value
        blocked = False
        for i, r in enumerate(msg.ranges):
            a = msg.angle_min + i * msg.angle_increment
            a = math.atan2(math.sin(a), math.cos(a))
            if abs(a) <= ha and msg.range_min < r < sd:
                blocked = True
                break
        if blocked != self.blocked:
            self.get_logger().warn('앞에 장애물 → 정지' if blocked else '장애물 사라짐 → 재출발')
        self.blocked = blocked

    def step(self):
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        cmd = Twist()
        now = self.get_clock().now()
        lost = self.last_seen is None or (now - self.last_seen).nanoseconds * 1e-9 > g('lost_timeout')
        if lost or self.blocked or self.target is None:
            if not self.stopped:
                if lost:
                    self.get_logger().warn('차선 놓침 → 정지')
                self.pub.publish(cmd)
                self.stopped = True
            return
        x, y = self.target
        k = 2.0 * y / (x * x + y * y)
        v = max(g('min_speed'), g('speed') * (1.0 - g('curv_slowdown') * min(abs(k), 1.0 / g('curv_slowdown'))))
        w = max(-g('max_angular'), min(g('max_angular'), v * k))
        cmd.linear.x = v
        cmd.angular.z = w
        self.pub.publish(cmd)
        self.stopped = False


def main():
    rclpy.init()
    node = LaneFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.pub.publish(Twist())
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
