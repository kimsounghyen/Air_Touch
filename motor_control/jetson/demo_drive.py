"""
데이터 파이프라인 데모: 읽기 → 판단 → 명령 을 20Hz로 반복한다.

  python demo_drive.py --port COM11            (윈도우)
  python demo_drive.py --port /dev/ttyACM0     (젯슨)

처음에는 반드시 바퀴를 바닥에서 띄운 상태로 실행하세요.
Ctrl+C 로 언제든 정지합니다.
"""
import argparse
import math
import time

from openrb_bridge import OpenRB

# ---- 로봇 치수: 실제 값으로 바꾸세요 ----
WHEEL_RADIUS = 0.0325   # [m]
WHEEL_BASE = 0.16       # [m] 좌우 바퀴 중심 간격
RIGHT_DIR = -1          # 오른쪽 모터가 좌우 대칭으로 달려 있으면 -1

CONTROL_HZ = 20


def decide(t: float, odom) -> tuple[float, float]:
    """
    '판단' 자리. 지금은 시간에 따라 정해진 동작을 하지만,
    나중에는 여기서 카메라/라이다 결과를 보고 (v, w)를 정하면 된다.
    """
    if t < 3.0:
        return 0.05, 0.0          # 3초 직진
    if t < 6.0:
        return 0.0, 0.5           # 3초 제자리 왼쪽 회전
    if t < 9.0:
        return 0.05, -0.3         # 3초 오른쪽 커브
    return None                    # 끝


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    args = ap.parse_args()

    with OpenRB(args.port, WHEEL_RADIUS, WHEEL_BASE, right_dir=RIGHT_DIR) as bot:
        print("연결됨. 시작합니다.")
        bot.reset_odometry()
        period = 1.0 / CONTROL_HZ
        t0 = time.monotonic()
        next_tick = t0
        last_print = 0.0
        try:
            while True:
                now = time.monotonic()
                t = now - t0

                # 1) 읽기: 수신 스레드가 갱신해 둔 최신 상태를 가져온다 (기다림 없음)
                state, odom = bot.snapshot()
                age_ms = (now - state.t_host) * 1000

                # 2) 판단
                cmd = decide(t, odom)
                if cmd is None:
                    break

                # 3) 명령: 바로 시리얼로 나간다. 같은 명령이라도 매 주기 다시 보내서
                #    OpenRB 워치독(300ms)이 '살아있음'으로 인식하게 한다.
                bot.set_velocity(*cmd)

                if t - last_print >= 0.25:
                    last_print = t
                    print(f"t={t:5.2f}s cmd v={cmd[0]:+.2f} w={cmd[1]:+.2f} | "
                          f"x={odom.x:+.3f} y={odom.y:+.3f} θ={math.degrees(odom.theta):+7.2f}° | "
                          f"rpm L={state.rpm[0]:+6.1f} R={state.rpm[1]:+6.1f} | "
                          f"{state.voltage:.1f}V | 수신 {bot.stats.rate_hz:4.1f}Hz "
                          f"데이터나이 {age_ms:4.1f}ms 명령확인 {bot.stats.rtt_ms:5.1f}ms")

                next_tick += period
                time.sleep(max(0.0, next_tick - time.monotonic()))
        except KeyboardInterrupt:
            print("\n중단")
        finally:
            bot.stop()

        time.sleep(0.2)
        _, odom = bot.snapshot()
        print(f"최종 위치: x={odom.x:.3f} m, y={odom.y:.3f} m, θ={math.degrees(odom.theta):.1f}°")


if __name__ == "__main__":
    main()
