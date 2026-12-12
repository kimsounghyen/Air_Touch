"""OpenRB-150 시리얼 프로토콜 클라이언트 (ROS 의존성 없음).

motor_control/jetson/openrb_bridge.py 를 ROS 노드에서 쓰기 좋게 정리한 버전이다.
프로토콜은 motor_control/openrb_firmware/openrb_firmware.ino 와 같다.

  PC → OpenRB   V,<seq>,<rpmL>,<rpmR>   (모터 기준 rpm)   /   S (즉시 정지)
  OpenRB → PC   D,<ms>,<seq>,<posL>,<posR>,<velL>,<velR>,<loadL>,<loadR>,<voltL>,<voltR>   (50Hz)
                I,<msg> 정보 / E,<msg> 에러

- 시리얼 포트는 이 클래스 하나만 연다.
- 수신 스레드가 'D,...' 줄을 계속 읽어 최신 상태를 갱신하고 오도메트리를 적분한다.
- 송신은 호출한 스레드에서 바로 write 한다 (기다림 없음).
"""
from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, field, replace
from typing import Callable, Optional

import serial

TICKS_PER_REV = 4096
RPM_PER_RAW = 0.229
LOAD_PCT_PER_RAW = 0.1


@dataclass
class MotorState:
    t_host: float = 0.0            # 수신 시각 (time.monotonic)
    t_mcu_ms: int = 0              # OpenRB 시각
    acked_seq: int = 0             # OpenRB가 마지막으로 적용한 명령 번호
    pos: tuple = (0, 0)            # 누적 엔코더 (L, R), 모터 기준 방향
    rpm: tuple = (0.0, 0.0)        # 현재 속도 (L, R), 바퀴 기준 방향(전진 +)
    load_pct: tuple = (0.0, 0.0)   # 부하 추정값 [%] (XL430은 전류 센서 없음)
    voltage: float = 0.0           # 입력 전압 [V] (두 모터 중 0이 아닌 값의 평균, 1초마다 갱신)


@dataclass
class Odometry:
    x: float = 0.0                 # [m]
    y: float = 0.0                 # [m]
    theta: float = 0.0             # [rad]
    v: float = 0.0                 # [m/s] 측정된 전진 속도
    w: float = 0.0                 # [rad/s] 측정된 회전 속도


@dataclass
class Stats:
    rx_lines: int = 0
    rx_errors: int = 0
    rtt_ms: float = float('nan')   # 명령 전송 → OpenRB 적용 확인까지
    rate_hz: float = 0.0           # 상태 수신 주기
    messages: list = field(default_factory=list)


class OpenRB:
    def __init__(self, port: str, wheel_radius: float, wheel_base: float,
                 right_dir: int = -1, left_dir: int = 1, baud: int = 115200,
                 on_message: Optional[Callable[[str], None]] = None):
        self.wheel_radius = wheel_radius
        self.wheel_base = wheel_base
        self.dir = (left_dir, right_dir)
        self.on_message = on_message or (lambda line: print(f'[OpenRB] {line}'))

        self.ser = serial.Serial(port, baud, timeout=0.05)
        self._lock = threading.Lock()
        self._write_lock = threading.Lock()
        self._running = False
        self._thread: threading.Thread | None = None

        self.state = MotorState()
        self.odom = Odometry()
        self.stats = Stats()

        self._seq = 0
        self._sent_at: dict[int, float] = {}
        self._prev_pos: tuple | None = None
        self._prev_t: float | None = None
        self._voltage = 0.0

    # ---------------- 수명 ----------------
    def start(self, wait_ready: float = 3.0):
        self._running = True
        self._thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._thread.start()
        t0 = time.monotonic()
        while time.monotonic() - t0 < wait_ready:      # 첫 상태가 올 때까지 대기
            if self.stats.rx_lines > 0:
                return self
            if not self.alive:
                break
            time.sleep(0.01)
        self.close()
        raise TimeoutError('OpenRB에서 상태 데이터가 오지 않습니다 (포트/펌웨어/모터 전원 확인)')

    @property
    def alive(self) -> bool:
        """수신 스레드가 살아 있는지 (USB가 빠지면 False)."""
        return self._thread is not None and self._thread.is_alive()

    def close(self):
        try:
            self.stop()
        except (serial.SerialException, OSError):
            pass
        finally:
            self._running = False
            if self._thread and self._thread is not threading.current_thread():
                self._thread.join(timeout=1.0)
            self.ser.close()

    def __enter__(self):
        return self.start()

    def __exit__(self, *exc):
        self.close()

    # ---------------- 송신 ----------------
    def set_wheel_rpm(self, rpm_left: float, rpm_right: float):
        """바퀴 기준 rpm (전진 +). 모터 장착 방향은 여기서 보정."""
        with self._write_lock:
            self._seq = (self._seq + 1) & 0xFFFF
            seq = self._seq
            line = f'V,{seq},{rpm_left * self.dir[0]:.2f},{rpm_right * self.dir[1]:.2f}\n'
            self._sent_at[seq] = time.monotonic()
            if len(self._sent_at) > 200:
                self._sent_at.pop(next(iter(self._sent_at)))
            self.ser.write(line.encode())

    def velocity_to_rpm(self, v: float, w: float) -> tuple[float, float]:
        v_l = v - w * self.wheel_base / 2
        v_r = v + w * self.wheel_base / 2
        k = 60.0 / (2 * math.pi * self.wheel_radius)
        return v_l * k, v_r * k

    def set_velocity(self, v: float, w: float):
        """차체 속도 명령. v [m/s] 전진 +, w [rad/s] 왼쪽 회전 +."""
        self.set_wheel_rpm(*self.velocity_to_rpm(v, w))

    def stop(self):
        with self._write_lock:
            self.ser.write(b'S\n')

    def reset_odometry(self):
        with self._lock:
            self.odom = Odometry()

    # ---------------- 수신 (백그라운드 스레드) ----------------
    def _rx_loop(self):
        last_rate_t = time.monotonic()
        count = 0
        while self._running:
            try:
                raw = self.ser.readline()
            except (serial.SerialException, OSError, TypeError):
                # TypeError: 포트가 닫히는 도중 pyserial 내부에서 날 수 있음
                break
            if raw:
                line = raw.decode(errors='ignore').strip()
                if line.startswith('D,'):
                    if self._handle_data(line):
                        count += 1
                elif line.startswith(('I,', 'E,')):
                    self.stats.messages.append(line)
                    del self.stats.messages[:-20]
                    self.on_message(line)
            now = time.monotonic()
            if now - last_rate_t >= 1.0:
                self.stats.rate_hz = count / (now - last_rate_t)
                count, last_rate_t = 0, now

    def _handle_data(self, line: str) -> bool:
        try:
            f = line.split(',')
            t_mcu, seq = int(f[1]), int(f[2])
            pos = (int(f[3]), int(f[4]))
            vel = (int(f[5]), int(f[6]))
            load = (int(f[7]), int(f[8]))
            volts = [int(x) / 10.0 for x in f[9:11]]
        except (IndexError, ValueError):
            self.stats.rx_errors += 1
            return False

        valid = [v for v in volts if v > 0.0]       # 부팅 직후 1초는 0
        if valid:
            self._voltage = sum(valid) / len(valid)

        now = time.monotonic()
        dl, dr = self.dir
        st = MotorState(
            t_host=now, t_mcu_ms=t_mcu, acked_seq=seq, pos=pos,
            rpm=(vel[0] * RPM_PER_RAW * dl, vel[1] * RPM_PER_RAW * dr),
            load_pct=(load[0] * LOAD_PCT_PER_RAW, load[1] * LOAD_PCT_PER_RAW),
            voltage=self._voltage,
        )

        with self._write_lock:
            sent = self._sent_at.pop(seq, None)
        if sent is not None:
            self.stats.rtt_ms = (now - sent) * 1000

        with self._lock:
            self.state = st
            self._integrate(pos, now)
        self.stats.rx_lines += 1
        return True

    def _integrate(self, pos: tuple, now: float):
        if self._prev_pos is None:
            self._prev_pos, self._prev_t = pos, now
            return
        m_per_tick = 2 * math.pi * self.wheel_radius / TICKS_PER_REV
        d_l = (pos[0] - self._prev_pos[0]) * m_per_tick * self.dir[0]
        d_r = (pos[1] - self._prev_pos[1]) * m_per_tick * self.dir[1]
        dt = max(now - self._prev_t, 1e-3)
        self._prev_pos, self._prev_t = pos, now

        d = (d_l + d_r) / 2
        dth = (d_r - d_l) / self.wheel_base
        o = self.odom
        o.x += d * math.cos(o.theta + dth / 2)
        o.y += d * math.sin(o.theta + dth / 2)
        o.theta = math.atan2(math.sin(o.theta + dth), math.cos(o.theta + dth))
        o.v, o.w = d / dt, dth / dt

    def snapshot(self) -> tuple[MotorState, Odometry]:
        """일관된 (상태, 오도메트리) 한 쌍을 복사해서 돌려준다."""
        with self._lock:
            return self.state, replace(self.odom)
