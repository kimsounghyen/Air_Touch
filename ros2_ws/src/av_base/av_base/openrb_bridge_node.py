"""OpenRB-150 ↔ ROS 2 브리지 노드.

구독  /cmd_vel        geometry_msgs/Twist   (linear.x [m/s], angular.z [rad/s])
발행  /odom           nav_msgs/Odometry     (odom → base_footprint)
      /tf             odom → base_footprint (publish_tf:=true 일 때)
      /joint_states   바퀴 관절 각도·속도 (robot_state_publisher가 바퀴 TF를 만듦)
      /battery_state  sensor_msgs/BatteryState (XL430이 읽은 입력 전압, 1Hz)
서비스 ~/reset_odometry  std_srvs/Trigger

안전장치
  - /cmd_vel이 cmd_timeout 동안 끊기면 정지 명령을 보냄 (펌웨어 워치독 300ms와 이중)
  - 속도·가속도 제한, 바퀴 rpm이 한계를 넘으면 v, w를 같은 비율로 줄여 궤적 유지
  - 입력 전압이 low_voltage_cutoff 아래로 low_voltage_hold초 머물면 모터 정지 후 잠금 (노드 재시작으로 해제)
  - USB가 빠지거나 OpenRB가 응답하지 않으면 2초마다 다시 연결
"""
from __future__ import annotations

import math
import signal
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import BatteryState, JointState
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from av_base.openrb import TICKS_PER_REV, OpenRB

RECONNECT_S = 2.0


def clamp(x: float, lim: float) -> float:
    return max(-lim, min(lim, x))


def ramp(cur: float, target: float, max_step: float) -> float:
    return cur + clamp(target - cur, max_step)


def yaw_to_quat(yaw: float):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


def limit_wheel_speed(v: float, w: float, wheel_radius: float, wheel_sep: float,
                      max_rpm: float) -> tuple[float, float]:
    """바퀴 rpm이 max_rpm을 넘으면 v, w를 같은 비율로 줄인다 (회전 반경 유지)."""
    k = 60.0 / (2 * math.pi * wheel_radius)
    rpm_l = (v - w * wheel_sep / 2) * k
    rpm_r = (v + w * wheel_sep / 2) * k
    peak = max(abs(rpm_l), abs(rpm_r))
    if peak > max_rpm > 0:
        s = max_rpm / peak
        return v * s, w * s
    return v, w


class OpenRBBridge(Node):
    def __init__(self):
        super().__init__('openrb_bridge')
        p = self.declare_parameter
        self.port = p('port', '/dev/openrb').value
        self.baud = p('baud', 115200).value
        self.wheel_radius = p('wheel_radius', 0.033).value
        self.wheel_sep = p('wheel_separation', 0.160).value
        self.left_dir = p('left_dir', 1).value
        self.right_dir = p('right_dir', -1).value
        self.max_linear = p('max_linear', 0.20).value
        self.max_angular = p('max_angular', 2.0).value
        self.max_wheel_rpm = p('max_wheel_rpm', 55.0).value
        self.max_lin_acc = p('max_linear_accel', 0.5).value
        self.max_ang_acc = p('max_angular_accel', 4.0).value
        self.cmd_timeout = p('cmd_timeout', 0.5).value
        control_rate = p('control_rate', 20.0).value
        publish_rate = p('publish_rate', 50.0).value
        self.odom_frame = p('odom_frame', 'odom').value
        self.base_frame = p('base_frame', 'base_footprint').value
        self.publish_tf = p('publish_tf', True).value
        self.joint_names = [p('left_wheel_joint', 'left_wheel_joint').value,
                            p('right_wheel_joint', 'right_wheel_joint').value]
        self.low_v_cutoff = p('low_voltage_cutoff', 10.0).value
        self.low_v_hold = p('low_voltage_hold', 3.0).value

        self.bot: OpenRB | None = None
        self._last_connect_try = -1e9
        self._cmd = (0.0, 0.0)
        self._cmd_time = -1e9
        self._out = (0.0, 0.0)              # 가속도 제한을 거친 실제 명령
        self._last_state_t = 0.0
        self._pos0: tuple | None = None
        self._low_v_since: float | None = None
        self.low_voltage_latched = False
        self._was_moving = False
        self._connected_at = 0.0

        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.batt_pub = self.create_publisher(BatteryState, 'battery_state', 10)
        self.tf_pub = TransformBroadcaster(self) if self.publish_tf else None
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10)
        self.create_service(Trigger, '~/reset_odometry', self._on_reset)

        self._control_dt = 1.0 / control_rate
        self.create_timer(self._control_dt, self._control_loop)
        self.create_timer(1.0 / publish_rate, self._publish_state)
        self.create_timer(1.0, self._publish_battery)
        self.create_timer(10.0, self._log_stats)

        self.get_logger().info(
            f'OpenRB 브리지 시작: port={self.port}, 바퀴 r={self.wheel_radius} m, '
            f'간격={self.wheel_sep} m, 최대 {self.max_linear} m/s')
        self._ensure_connected()

    # ---------------- 연결 ----------------
    def _ensure_connected(self) -> bool:
        if self.bot is not None:
            if self.bot.alive:
                return True
            self.get_logger().error('OpenRB 연결이 끊겼습니다. 다시 연결합니다')
            try:
                self.bot.close()
            except Exception:  # noqa: BLE001  이미 끊긴 포트 정리
                pass
            self.bot = None
        now = time.monotonic()
        if now - self._last_connect_try < RECONNECT_S:
            return False
        self._last_connect_try = now
        try:
            self.bot = OpenRB(self.port, self.wheel_radius, self.wheel_sep,
                              right_dir=self.right_dir, left_dir=self.left_dir, baud=self.baud,
                              on_message=self._on_mcu_message).start(wait_ready=1.5)
        except Exception as e:  # noqa: BLE001  포트 없음/권한/응답 없음 모두 재시도
            self.bot = None
            self.get_logger().warn(f'OpenRB 연결 실패 ({self.port}): {e}',
                                   throttle_duration_sec=10.0)
            return False
        self._pos0 = None
        self._out = (0.0, 0.0)
        self._was_moving = False
        self._connected_at = time.monotonic()
        self.get_logger().info(f'OpenRB 연결됨: {self.port}')
        return True

    def _on_mcu_message(self, line: str):
        if line.startswith('E,'):
            self.get_logger().warn(f'[OpenRB] {line[2:]}', throttle_duration_sec=2.0)
        else:
            self.get_logger().info(f'[OpenRB] {line[2:]}')

    # ---------------- 명령 ----------------
    def _on_cmd(self, msg: Twist):
        self._cmd = (msg.linear.x, msg.angular.z)
        self._cmd_time = time.monotonic()

    def target_velocity(self, now: float) -> tuple[float, float]:
        """현재 보내야 할 목표 (v, w): 타임아웃·잠금·제한 반영 전 단계."""
        if self.low_voltage_latched or now - self._cmd_time > self.cmd_timeout:
            return 0.0, 0.0
        v = clamp(self._cmd[0], self.max_linear)
        w = clamp(self._cmd[1], self.max_angular)
        return limit_wheel_speed(v, w, self.wheel_radius, self.wheel_sep, self.max_wheel_rpm)

    def _control_loop(self):
        if not self._ensure_connected():
            return
        v_t, w_t = self.target_velocity(time.monotonic())
        dt = self._control_dt
        v = ramp(self._out[0], v_t, self.max_lin_acc * dt)
        w = ramp(self._out[1], w_t, self.max_ang_acc * dt)
        if self.low_voltage_latched:
            v, w = 0.0, 0.0                 # 저전압은 램프 없이 즉시 정지
        self._out = (v, w)
        try:
            if v == 0.0 and w == 0.0:
                # 멈춰 있을 때는 정지 명령을 한 번만 보내면 됨 (펌웨어 워치독은 '움직일 때'만 감시)
                if self._was_moving:
                    self.bot.stop()
                self._was_moving = False
            else:
                self.bot.set_velocity(v, w)
                self._was_moving = True
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'명령 전송 실패: {e}')

    # ---------------- 상태 발행 ----------------
    def _stamp(self, t_host: float):
        """수신 시각(time.monotonic)을 ROS 시각으로 변환."""
        age = max(0.0, time.monotonic() - t_host)
        return Time(nanoseconds=self.get_clock().now().nanoseconds - int(age * 1e9)).to_msg()

    def _publish_state(self):
        if self.bot is None:
            return
        st, od = self.bot.snapshot()
        if st.t_host == self._last_state_t:
            return                          # 새 데이터 없음
        self._last_state_t = st.t_host
        stamp = self._stamp(st.t_host)
        qx, qy, qz, qw = yaw_to_quat(od.theta)

        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = od.x
        msg.pose.pose.position.y = od.y
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.twist.twist.linear.x = od.v
        msg.twist.twist.angular.z = od.w
        # 2D 주행: z, roll, pitch는 모름(큰 값), x, y, yaw는 바퀴 오도메트리 수준
        msg.pose.covariance[0] = msg.pose.covariance[7] = 1e-3
        msg.pose.covariance[14] = msg.pose.covariance[21] = msg.pose.covariance[28] = 1e6
        msg.pose.covariance[35] = 1e-2
        msg.twist.covariance[0] = msg.twist.covariance[7] = 1e-3
        msg.twist.covariance[14] = msg.twist.covariance[21] = msg.twist.covariance[28] = 1e6
        msg.twist.covariance[35] = 1e-2
        self.odom_pub.publish(msg)

        if self.tf_pub is not None:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self.odom_frame
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x = od.x
            tf.transform.translation.y = od.y
            tf.transform.rotation.x = qx
            tf.transform.rotation.y = qy
            tf.transform.rotation.z = qz
            tf.transform.rotation.w = qw
            self.tf_pub.sendTransform(tf)

        if self._pos0 is None:
            self._pos0 = st.pos
        rad_per_tick = 2 * math.pi / TICKS_PER_REV
        dirs = (self.left_dir, self.right_dir)
        js = JointState()
        js.header.stamp = stamp
        js.name = list(self.joint_names)
        js.position = [(st.pos[i] - self._pos0[i]) * rad_per_tick * dirs[i] for i in range(2)]
        js.velocity = [st.rpm[i] * 2 * math.pi / 60 for i in range(2)]
        self.joint_pub.publish(js)

    def _publish_battery(self):
        if self.bot is None:
            return
        st, _ = self.bot.snapshot()
        if st.voltage <= 0.0:
            return
        self._check_low_voltage(st.voltage, time.monotonic())
        b = BatteryState()
        b.header.stamp = self.get_clock().now().to_msg()
        b.voltage = float(st.voltage)
        b.current = b.charge = b.capacity = b.design_capacity = b.percentage = float('nan')
        b.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIPO
        b.power_supply_health = (BatteryState.POWER_SUPPLY_HEALTH_DEAD if self.low_voltage_latched
                                 else BatteryState.POWER_SUPPLY_HEALTH_GOOD)
        b.present = True
        self.batt_pub.publish(b)

    def _check_low_voltage(self, voltage: float, now: float):
        if self.low_voltage_latched or self.low_v_cutoff <= 0:
            return
        if voltage >= self.low_v_cutoff:
            self._low_v_since = None
            return
        if self._low_v_since is None:
            self._low_v_since = now
            self.get_logger().warn(f'배터리 전압 낮음: {voltage:.1f} V')
        elif now - self._low_v_since >= self.low_v_hold:
            self.low_voltage_latched = True
            self.get_logger().error(
                f'배터리 {voltage:.1f} V < {self.low_v_cutoff} V: 모터를 멈추고 잠급니다. '
                '배터리를 충전/교체한 뒤 노드를 다시 시작하세요.')
            if self.bot is not None:
                try:
                    self.bot.stop()
                except Exception:  # noqa: BLE001
                    pass

    def _log_stats(self):
        if self.bot is None:
            return
        s = self.bot.stats
        self.get_logger().debug(
            f'수신 {s.rate_hz:.1f} Hz, 오류 {s.rx_errors}, 명령확인 {s.rtt_ms:.1f} ms')
        if s.rate_hz < 30.0 and time.monotonic() - self._connected_at > 3.0:
            self.get_logger().warn(f'OpenRB 상태 수신이 느립니다: {s.rate_hz:.1f} Hz (정상 50Hz)')

    def _on_reset(self, _req, res):
        if self.bot is None:
            res.success, res.message = False, 'OpenRB 미연결'
            return res
        self.bot.reset_odometry()
        res.success, res.message = True, '오도메트리를 0으로 초기화했습니다'
        return res

    def shutdown(self):
        if self.bot is not None:
            try:
                self.bot.close()        # 정지 명령 후 포트 닫기
            except Exception:  # noqa: BLE001
                pass
            self.bot = None


def main(args=None):
    rclpy.init(args=args)
    node = OpenRBBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # launch가 Ctrl+C를 두 번 보내도 정지 명령·포트 정리는 끝까지 하도록
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
