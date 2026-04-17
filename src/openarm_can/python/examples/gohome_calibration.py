# Copyright 2025 Enactic, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import openarm_can as oa
import time
import numpy as np

# 参考限位
mech_lim = [
    [np.deg2rad(-80),  np.deg2rad(200)],
    [np.deg2rad(-100), np.deg2rad(100)],
    [np.deg2rad(-90),  np.deg2rad(90)],
    [np.deg2rad(-140),    np.deg2rad(0)],
    [np.deg2rad(-90),  np.deg2rad(90)],
    [np.deg2rad(-45),  np.deg2rad(45)],
    [np.deg2rad(-90),  np.deg2rad(90)],
    [np.deg2rad(-60),  np.deg2rad(0)]
]

# Initialize arm motors
motor_types = [
    oa.MotorType.DM8009, 
    oa.MotorType.DM8009, 
    oa.MotorType.DM4340,
    oa.MotorType.DM4340,
    oa.MotorType.DM4310,
    oa.MotorType.DM4310,
    oa.MotorType.DM4310,
    oa.MotorType.DM4310
]

send_ids = [0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08]
recv_ids = list(np.array(send_ids)+16)

def init_arm():
    arm = oa.OpenArm("can0", False)
    _arm = oa.OpenArm("can1", False)
    arm.init_arm_motors(motor_types, send_ids, recv_ids)
    _arm.init_arm_motors(motor_types, send_ids, recv_ids)

    # Initialize gripper
    arm.init_gripper_motor(oa.MotorType.DM4310, 0x08, 0x18)
    _arm.init_gripper_motor(oa.MotorType.DM4310, 0x08, 0x18)
    arm.set_callback_mode_all(oa.CallbackMode.STATE)
    _arm.set_callback_mode_all(oa.CallbackMode.STATE)
    # Use high-level operations
    arm.enable_all()
    _arm.enable_all()
    time.sleep(0.1)

    # kp,kd,q,dq,tau
    # 位置刚度(转动力度)，速度阻尼(防抖动)，目标位置，转动速度，重力补偿(额外力矩)
    # return to zero position
    arm.get_arm().mit_control_all([oa.MITParam(5, 0.5, 0, 0, 0)
                                for _ in range(len(motor_types))])
    _arm.get_arm().mit_control_all([oa.MITParam(5, 0.5, 0, 0, 0)
                                for _ in range(len(motor_types))])

    # arm.refresh_all()
    # _arm.refresh_all()
    # arm.recv_all()
    # _arm.recv_all()

    return arm, _arm

def bump_to_limit(xarm, comp, joint_id,
                    step_deg=5, kp=4.0, kd=1.1, torque_bias=0.0):
    """Step until mechanical stop. Return traveled delta [rad]."""
    idx = int(joint_id)
    step_rad = np.deg2rad(step_deg)
    tau_cmd = np.copysign(1.0, step_deg) * abs(torque_bias)

    xarm.refresh_all()
    xarm.recv_all()
    motor = comp.get_motors()[idx]

    q_start = motor.get_position()
    q_target = q_start

    last_q = q_start
    q_th = 0.01 # TODO:看情况改
    stable_count = 0
    stable_required = 3

    while True:
        q_target += step_rad
        # print(f"q_target:{q_target}")
        comp.mit_control_one(idx, oa.MITParam(kp, kd, q_target, 0.0, tau_cmd))
        time.sleep(0.1)

        xarm.refresh_all()
        xarm.recv_all()
        m = comp.get_motors()[idx]
        
        pos = m.get_position()
        # print(f"xarm_pos:{pos}")

        if abs(pos - last_q) < q_th:
            stable_count += 1
        else:
            stable_count = 0

        if stable_count >= stable_required:
            delta_rad = m.get_position() - q_start
            delta_deg = np.rad2deg(delta_rad)
            print(f"[INFO] mechanical stop (Joint {joint_id+1}): "
                  f"{delta_rad:.4f} rad / {delta_deg:.2f}°")
            return float(delta_rad)
        
        last_q = pos

def interpolate(xarm, comp, joint_id: int, target_rad,
                kp=8.0, kd=1.8, torque_assist=0, interp_time=1, n_steps=30):
    """Linear interp with MIT control."""
    """kp,kd,interp_time,n_steps暂定"""

    idx = int(joint_id)
    
    xarm.refresh_all()
    xarm.recv_all()
    m = comp.get_motors()[idx]
    q0 = m.get_position()
    # print(f"q0:{q0}")

    deleta_q = float(target_rad) - q0
    dt = interp_time / n_steps
    tau = np.copysign(1.0, target_rad - q0) * abs(torque_assist)

    for i in range(n_steps + 1):
        alpha = i / n_steps
        q = q0 + deleta_q * alpha
        # print(q)
        # q = np.clip(q,mech_lim[idx][0], mech_lim[idx][1])
        # tau重力补偿暂时还是0
        comp.mit_control_one(idx, oa.MITParam(kp, kd, q, 0.0, tau))
        xarm.refresh_all()
        xarm.recv_all()
        time.sleep(dt)

def go_home_main(arm, _arm):
    rad2 = bump_to_limit(arm, arm.get_arm(), 2)
    precise2 = np.deg2rad(90)-rad2
    print(f"[PYINFO] precise:{precise2} rad")
    interpolate(arm, arm.get_arm(), 2, 0-precise2)

    _rad2 = bump_to_limit(_arm, _arm.get_arm(), 2)
    _precise2 = np.deg2rad(90)-_rad2
    print(f"[PYINFO] precise:{_precise2} rad")
    interpolate(_arm, _arm.get_arm(), 2, 0-_precise2)

    rad4 = bump_to_limit(arm, arm.get_arm(), 4)
    precise4 = np.deg2rad(90)-rad4
    print(f"[PYINFO] precise:{precise4} rad")
    
    _rad4 = bump_to_limit(_arm, _arm.get_arm(), 4)
    _precise4 = np.deg2rad(90)-_rad4
    print(f"[PYINFO] precise:{_precise4} rad")

    rad5 = bump_to_limit(arm, arm.get_arm(), 5)
    precise5 = np.deg2rad(45)-rad5
    print(f"[PYINFO] precise:{precise5} rad")
    interpolate(arm, arm.get_arm(), 5, 0-precise5)

    _rad5 = bump_to_limit(_arm, _arm.get_arm(), 5)
    _precise5 = np.deg2rad(45)-_rad5
    print(f"[PYINFO] precise:{_precise5} rad")
    interpolate(_arm, _arm.get_arm(), 5, 0-_precise5)

    # 给0x06撞限位让空间
    interpolate(arm, arm.get_arm(), 4, 0-precise4)
    interpolate(_arm, _arm.get_arm(), 4, 0-_precise4)

    rad6 = bump_to_limit(arm, arm.get_arm(), 6)
    precise6 = np.deg2rad(90)-rad6
    print(f"[PYINFO] precise:{precise6} rad")
    interpolate(arm, arm.get_arm(), 6, 0-precise6)

    _rad6 = bump_to_limit(_arm, _arm.get_arm(), 6, step_deg=-5)
    _precise6 = np.deg2rad(-90)-_rad6
    print(f"[PYINFO] precise:{_precise6} rad")
    interpolate(_arm, _arm.get_arm(), 6, 0-_precise6)

    return True

def main_go_home():
    arm, _arm = init_arm()

    go_home_main(arm, _arm)

if __name__ == "__main__":
    main_go_home()