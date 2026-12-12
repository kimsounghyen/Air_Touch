"""가상 OpenRB-150: 하드웨어 없이 브리지 노드를 시험할 때 쓴다.

가상 시리얼 포트(pty)를 만들고 /tmp/openrb_fake 로 링크를 건 뒤, 실제 펌웨어와 같은 프로토콜로 동작한다.
  - 'V,seq,rpmL,rpmR' 를 받으면 모터 속도가 1차 지연(약 50ms)으로 따라감
  - 20ms마다 'D,...' 상태 보고, 300ms 동안 명령이 없으면 워치독 정지
  - 전압은 --voltage 값 (배터리 보호 기능 시험용)

  ros2 run av_base fake_openrb                      # 터미널 1
  ros2 run av_base openrb_bridge --ros-args -p port:=/tmp/openrb_fake    # 터미널 2
"""
import argparse
import os
import pty
import select
import signal
import time
import tty

RPM_PER_RAW = 0.229
VEL_LIMIT_RAW = 265
REPORT_S = 0.020
WATCHDOG_S = 0.300
TAU_S = 0.05


class FakeOpenRB:
    def __init__(self, link: str = '/tmp/openrb_fake', voltage: float = 12.0):
        self.master, slave = pty.openpty()
        tty.setraw(slave)
        self.slave_name = os.ttyname(slave)
        self._slave_fd = slave          # 열어 둬야 상대가 닫아도 EIO가 나지 않음
        self.link = link
        if link:
            try:
                os.unlink(link)
            except FileNotFoundError:
                pass
            os.symlink(self.slave_name, link)
        self.voltage = voltage
        self.goal = [0, 0]              # raw
        self.vel = [0.0, 0.0]           # raw (연속값)
        self.pos = [0.0, 0.0]           # ticks
        self.seq = 0
        self.last_cmd = time.monotonic()
        self.t0 = time.monotonic()
        self._buf = b''
        self._running = True

    def stop(self):
        """run() 루프를 끝낸다 (다른 스레드에서 호출)."""
        self._running = False

    def close(self):
        os.close(self.master)
        os.close(self._slave_fd)
        if self.link and os.path.islink(self.link):
            os.unlink(self.link)

    @staticmethod
    def _rpm_to_raw(rpm: float) -> int:
        raw = int(round(rpm / RPM_PER_RAW))
        return max(-VEL_LIMIT_RAW, min(VEL_LIMIT_RAW, raw))

    def _write(self, text: str):
        os.write(self.master, (text + '\r\n').encode())

    def _handle(self, line: str):
        if line.startswith('S'):
            self.goal = [0, 0]
            self.last_cmd = time.monotonic()
        elif line.startswith('V,'):
            try:
                _, seq, l, r = line.split(',')
                self.goal = [self._rpm_to_raw(float(l)), self._rpm_to_raw(float(r))]
                self.seq = int(seq) & 0xFFFF
                self.last_cmd = time.monotonic()
            except ValueError:
                self._write(f'E,unknown:{line}')
        else:
            self._write(f'E,unknown:{line}')

    def step(self, dt: float):
        if any(self.goal) and time.monotonic() - self.last_cmd > WATCHDOG_S:
            self.goal = [0, 0]
            self._write('I,watchdog stop')
        a = min(1.0, dt / TAU_S)
        for i in range(2):
            self.vel[i] += (self.goal[i] - self.vel[i]) * a
            # raw 속도 → ticks/s : raw * 0.229 rpm * 4096 / 60
            self.pos[i] += self.vel[i] * RPM_PER_RAW * 4096 / 60 * dt

    def report(self):
        ms = int((time.monotonic() - self.t0) * 1000)
        v10 = int(round(self.voltage * 10))
        vel = [int(round(v)) for v in self.vel]
        load = [int(v * 0.5) for v in vel]
        self._write(f'D,{ms},{self.seq},{int(self.pos[0])},{int(self.pos[1])},'
                    f'{vel[0]},{vel[1]},{load[0]},{load[1]},{v10},{v10}')

    def run(self, duration: float = float('inf')):
        self._write('I,READY')
        t_end = time.monotonic() + duration
        last = time.monotonic()
        next_report = last
        while self._running and time.monotonic() < t_end:
            timeout = min(0.1, max(0.0, next_report - time.monotonic()))
            r, _, _ = select.select([self.master], [], [], timeout)
            if r:
                try:
                    self._buf += os.read(self.master, 1024)
                except OSError:
                    self._buf = b''
                while b'\n' in self._buf:
                    line, self._buf = self._buf.split(b'\n', 1)
                    line = line.decode(errors='ignore').strip()
                    if line:
                        self._handle(line)
            now = time.monotonic()
            if now >= next_report:
                self.step(now - last)
                last = now
                self.report()
                next_report += REPORT_S
                if next_report < now:           # 밀렸으면 따라잡지 않고 다시 맞춤
                    next_report = now + REPORT_S


def main():
    ap = argparse.ArgumentParser(description='가상 OpenRB-150 (하드웨어 없이 브리지 시험)')
    ap.add_argument('--link', default='/tmp/openrb_fake', help='만들 포트 링크 경로')
    ap.add_argument('--voltage', type=float, default=12.0, help='보고할 입력 전압 [V]')
    ap.add_argument('--duration', type=float, default=float('inf'))
    args, _ = ap.parse_known_args()     # ros2 run 이 붙이는 --ros-args 무시
    fake = FakeOpenRB(args.link, args.voltage)
    print(f'가상 OpenRB 준비: {args.link} -> {fake.slave_name}', flush=True)
    try:
        fake.run(args.duration)
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        fake.close()


if __name__ == '__main__':
    main()
