import math
import time
import openarm_can as oa


def deg2rad(deg: float) -> float:
    return deg * math.pi / 180.0


def send_pos(arm, kp: float, kd: float, pos: float):
    arm.get_arm().mit_control_all([
        oa.MITParam(kp, kd, pos, 0.0, 0.0)
    ])
    arm.recv_all()


def ramp_move(arm, kp: float, kd: float,
              start_pos: float, end_pos: float,
              duration: float, dt: float):
    """
    线性插值运动：start_pos -> end_pos
    """
    t0 = time.monotonic()

    while True:
        elapsed = time.monotonic() - t0
        ratio = min(elapsed / duration, 1.0)

        cmd_pos = start_pos + ratio * (end_pos - start_pos)
        send_pos(arm, kp, kd, cmd_pos)

        if ratio >= 1.0:
            break

        time.sleep(dt)

    # 结束补一拍
    send_pos(arm, kp, kd, end_pos)


def hold_pos(arm, kp: float, kd: float,
             pos: float, hold_time: float, dt: float):
    """
    持续保持某个位置
    """
    t0 = time.monotonic()

    while True:
        if time.monotonic() - t0 >= hold_time:
            break

        send_pos(arm, kp, kd, pos)
        time.sleep(dt)


def main():
    # =========================
    # 参数
    # =========================
    CAN_IF = "can0"

    MOTOR_TYPE = oa.MotorType.DM4310
    SEND_ID = 0x01
    RECV_ID = 0x11

    KP = 130.0
    KD = 0.8

    TARGET_DEG = -45.0
    MOVE_TIME = 3.0
    HOLD_TIME = 2.0
    RETURN_TIME = 3.0
    ZERO_HOLD_TIME = 1.0
    DT = 0.01

    target_rad = deg2rad(TARGET_DEG)
    zero_rad = 0.0

    # =========================
    # 初始化
    # =========================
    arm = oa.OpenArm(CAN_IF, False)
    arm.init_arm_motors([MOTOR_TYPE], [SEND_ID], [RECV_ID])
    arm.set_callback_mode_all(oa.CallbackMode.STATE)

    print("[INFO] Enabling motor...")
    arm.enable_all()
    time.sleep(0.2)

    # 同步几帧
    for _ in range(5):
        arm.recv_all()
        time.sleep(0.01)

    motor = arm.get_arm().get_motors()[0]
    start_pos = motor.get_position()

    # ✅ 只在这里打印一次 kp/kd
    print(f"[INFO] kp={KP}, kd={KD}")

    try:
        # =========================
        # 1) 去目标位
        # =========================
        print("[INFO] MOVE → target")
        ramp_move(arm, KP, KD, start_pos, target_rad, MOVE_TIME, DT)

        # =========================
        # 2) 保持目标位
        # =========================
        print("[INFO] HOLD target")
        hold_pos(arm, KP, KD, target_rad, HOLD_TIME, DT)

        # =========================
        # 3) 回零（对称）
        # =========================
        print("[INFO] RETURN → zero")
        ramp_move(arm, KP, KD, target_rad, zero_rad, RETURN_TIME, DT)

        # =========================
        # 4) 保持零位
        # =========================
        print("[INFO] HOLD zero")
        hold_pos(arm, KP, KD, zero_rad, ZERO_HOLD_TIME, DT)

        print("[INFO] Test finished.")

    except KeyboardInterrupt:
        print("\n[WARN] Interrupted by user.")

    finally:
        print("[INFO] Disabling motor...")
        try:
            arm.disable_all()
        except Exception as e:
            print(f"[WARN] disable_all() failed: {e}")
        print("[INFO] Program end.")


if __name__ == "__main__":
    main()