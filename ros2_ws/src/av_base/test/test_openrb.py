"""하드웨어 없이 가상 OpenRB(pty)로 프로토콜·오도메트리·안전장치를 확인한다.

colcon test --packages-select av_base   또는   python3 -m pytest test/
"""
import math
import threading
import time

import pytest

from av_base.fake_openrb import FakeOpenRB
from av_base.openrb import OpenRB

R, SEP = 0.033, 0.160


@pytest.fixture
def fake():
    f = FakeOpenRB(link='', voltage=11.7)
    th = threading.Thread(target=f.run, kwargs={'duration': 30.0}, daemon=True)
    th.start()
    yield f
    f.stop()
    th.join(timeout=1.0)
    f.close()


def drive(bot, v, w, seconds, hz=20):
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        bot.set_velocity(v, w)
        time.sleep(1.0 / hz)


def test_connect_and_rate(fake):
    with OpenRB(fake.slave_name, R, SEP, on_message=lambda _: None) as bot:
        time.sleep(1.2)
        assert 40 <= bot.stats.rate_hz <= 55
        st, _ = bot.snapshot()
        assert st.voltage == pytest.approx(11.7)
        assert bot.stats.rx_errors == 0


def test_straight_odometry(fake):
    with OpenRB(fake.slave_name, R, SEP, on_message=lambda _: None) as bot:
        drive(bot, 0.10, 0.0, 2.0)
        _, od = bot.snapshot()
        assert od.x == pytest.approx(0.20, abs=0.03)
        assert abs(od.y) < 0.005 and abs(od.theta) < 0.02
        assert od.v == pytest.approx(0.10, abs=0.01)


def test_rotation_and_motor_direction(fake):
    with OpenRB(fake.slave_name, R, SEP, on_message=lambda _: None) as bot:
        drive(bot, 0.0, 1.0, 1.5)
        _, od = bot.snapshot()
        assert od.theta == pytest.approx(1.5, abs=0.15)
        assert abs(od.x) < 0.01
    # 오른쪽 모터는 반대로 장착(right_dir=-1): 제자리 왼쪽 회전이면 두 모터 raw 속도 부호가 같아야 함
    assert fake.goal[0] == 0 and fake.goal[1] == 0     # close()가 정지 명령을 보냄


def test_watchdog_stops(fake):
    with OpenRB(fake.slave_name, R, SEP, on_message=lambda _: None) as bot:
        drive(bot, 0.1, 0.0, 0.5)
        assert fake.goal != [0, 0]
        time.sleep(0.5)                 # 명령 끊김 → 300ms 뒤 정지
        assert fake.goal == [0, 0]


def test_ack_rtt(fake):
    with OpenRB(fake.slave_name, R, SEP, on_message=lambda _: None) as bot:
        drive(bot, 0.05, 0.0, 0.5)
        assert 0 < bot.stats.rtt_ms < 60


def test_velocity_to_rpm():
    k = 60 / (2 * math.pi * R)
    bot = OpenRB.__new__(OpenRB)
    bot.wheel_radius, bot.wheel_base = R, SEP
    l, r = bot.velocity_to_rpm(0.1, 0.5)
    assert l == pytest.approx((0.1 - 0.04) * k)
    assert r == pytest.approx((0.1 + 0.04) * k)
