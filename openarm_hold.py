#!/usr/bin/env python3
"""
openarm_hold.py —— 原地保持（hold-in-place）

为什么需要它：
    `enable`(0xFC) 只是打开驱动器（灯变绿、ERR 位置 1），帧里不带 kp/kd。
    MIT 模式下  τ = kp*(p_des-p) + kd*(v_des-v) + tau_ff
    没有 MIT 帧 => kp=kd=tau_ff=0 => 力矩恒为 0 => 电机是软的（能用手随意掰）。

本脚本做的事：
    1) 用 0x7FF + 0xCC 读出每个关节当前角度，作为保持目标
    2) 发使能帧 0xFC
    3) 以 --rate 持续发 MIT 帧（目标=当前角度，v_des=0，tau_ff=0），电机变硬
    4) Ctrl+C 自动发失能帧 0xFD

安全建议：
    * 第一次跑，先 --dry-run 只读不动
    * kp 从 15 起步，kd 从 0.8 起步；抖/响就降 kp、加 kd
    * 人扶住机械臂，手放在电源开关上

用法：
    python3 openarm_hold.py --dry-run                 # 只读，不使能、不动
    python3 openarm_hold.py --kp 15 --kd 0.8          # 全部关节保持
    python3 openarm_hold.py --ids 8 --kp 20 --kd 1.0  # 只保持夹爪
    python3 openarm_hold.py --duration 5              # 保持 5 秒后自动失能
"""
import argparse
import time

import can

PMAX = 12.5                 # 所有 DM 电机位置量程都是 +-12.5 rad
KP_MAX, KD_MAX = 500.0, 5.0  # MIT_KP_RANGE / MIT_KD_RANGE

# id: (反馈ID, VMAX, TMAX, 型号)   —— 来自 tables.py MOTOR_LIMIT_PARAMS
# 型号判定依据: 减速比/TMAX  (9/54=DM8009, 40/28=DM4340, 10/10=DM4310)
MOTORS = {
    1: (0x11, 45.0, 54.0, "dm8009"),
    2: (0x12, 45.0, 54.0, "dm8009"),
    3: (0x13, 8.0, 28.0, "dm4340"),
    4: (0x14, 8.0, 28.0, "dm4340"),
    5: (0x15, 30.0, 10.0, "dm4310"),
    6: (0x16, 30.0, 10.0, "dm4310"),
    7: (0x17, 30.0, 10.0, "dm4310"),
    8: (0x18, 30.0, 10.0, "dm4310"),
}

CMD_ENABLE = 0xFC
CMD_DISABLE = 0xFD
CMD_REFRESH = 0xCC
PARAM_ID = 0x7FF


def f2u(x, lo, hi, bits):
    """浮点 -> 无符号整数（按量程归一化）"""
    x = min(max(x, lo), hi)
    return int((x - lo) * ((1 << bits) - 1) / (hi - lo))


def u2f(u, lo, hi, bits):
    """无符号整数 -> 浮点"""
    return u * (hi - lo) / ((1 << bits) - 1) + lo


def pack_mit(pos, vel, kp, kd, tau, vmax, tmax):
    """按 OpenArm 官方位序打包 8 字节 MIT 控制帧"""
    q = f2u(pos, -PMAX, PMAX, 16)
    dq = f2u(vel, -vmax, vmax, 12)
    k = f2u(kp, 0.0, KP_MAX, 12)
    d = f2u(kd, 0.0, KD_MAX, 12)
    t = f2u(tau, -tmax, tmax, 12)
    return [
        (q >> 8) & 0xFF,                    # 位置 高8
        q & 0xFF,                           # 位置 低8
        (dq >> 4) & 0xFF,                   # 速度 高8
        ((dq & 0xF) << 4) | ((k >> 8) & 0xF),  # 速度低4 | kp高4
        k & 0xFF,                           # kp 低8
        (d >> 4) & 0xFF,                    # kd 高8
        ((d & 0xF) << 4) | ((t >> 8) & 0xF),   # kd低4 | 力矩高4
        t & 0xFF,                           # 力矩 低8
    ]


def decode(data, vmax, tmax):
    """解析反馈帧: ID, 位置, 速度, 力矩, MOS温度, 转子温度"""
    mid = data[0]
    pos = u2f((data[1] << 8) | data[2], -PMAX, PMAX, 16)
    vel = u2f((data[3] << 4) | (data[4] >> 4), -vmax, vmax, 12)
    tau = u2f(((data[4] & 0xF) << 8) | data[5], -tmax, tmax, 12)
    return mid, pos, vel, tau, data[6], data[7]


def send_simple(bus, mid, cmd):
    """发送使能/失能帧: 7 个 0xFF + 命令字节"""
    bus.send(can.Message(
        arbitration_id=mid,
        data=[0xFF] * 7 + [cmd],
        is_extended_id=False,
        is_fd=False,
    ))


def main():
    ap = argparse.ArgumentParser(description="OpenArm 原地保持：读当前角度后持续发 MIT 帧使电机变硬")
    ap.add_argument("--iface", default="can1", help="SocketCAN 接口 (默认 can1)")
    ap.add_argument("--ids", default="1,2,3,4,5,6,7,8", help="电机 ID，逗号分隔")
    ap.add_argument("--kp", type=float, default=15.0, help="位置刚度 (0~500，建议 10~60)")
    ap.add_argument("--kd", type=float, default=0.8, help="阻尼 (0~5，建议 0.3~2)")
    ap.add_argument("--rate", type=float, default=200.0, help="发送频率 Hz")
    ap.add_argument("--duration", type=float, default=0.0, help="保持秒数，0=一直保持")
    ap.add_argument("--dry-run", action="store_true", help="只读角度，不使能、不发控制帧")
    args = ap.parse_args()

    ids = [int(x) for x in args.ids.replace(",", " ").split()]
    bad = [i for i in ids if i not in MOTORS]
    if bad:
        print(f"[!] 未知电机 ID: {bad}")
        return 2

    bus = can.interface.Bus(channel=args.iface, interface="socketcan", fd=True)
    enabled = False  # 只有真正使能过，退出时才需要失能
    try:
        # ---- 1. 读当前角度 ----
        print(f">>> 读取 {args.iface} 上 ID {ids} 的当前角度 ...")
        for mid in ids:
            bus.send(can.Message(
                arbitration_id=PARAM_ID,
                data=[mid & 0xFF, (mid >> 8) & 0xFF, CMD_REFRESH, 0, 0, 0, 0, 0],
                is_extended_id=False, is_fd=False,
            ))

        want = {MOTORS[i][0]: i for i in ids}
        targets = {}
        t_end = time.time() + 1.0
        while time.time() < t_end and len(targets) < len(ids):
            m = bus.recv(timeout=0.05)
            if m is None or m.arbitration_id not in want:
                continue
            mid = want[m.arbitration_id]
            vmax, tmax = MOTORS[mid][1], MOTORS[mid][2]
            _, pos, _, _, tmos, trot = decode(bytes(m.data), vmax, tmax)
            targets[mid] = pos
            print(f"    电机 {mid} ({MOTORS[mid][3]}): 位置 {pos:+.4f} rad   "
                  f"温度 {tmos}/{trot} C")

        for mid in ids:
            if mid not in targets:
                print(f"    [!] 电机 {mid} 没有反馈")

        if not targets:
            print(">>> 没有任何反馈，退出。")
            return 1

        if args.dry_run:
            print(">>> --dry-run：不使能、不发控制帧，直接退出。")
            return 0

        # ---- 2. 使能 ----
        print(f">>> 使能 {sorted(targets)} ...")
        for mid in targets:
            send_simple(bus, mid, CMD_ENABLE)
            time.sleep(0.01)
        enabled = True

        # ---- 3. 保持 ----
        print(f">>> 保持中：kp={args.kp} kd={args.kd} rate={args.rate}Hz "
              f"（Ctrl+C 停止并失能）")
        period = 1.0 / args.rate
        t0 = time.time()
        n = 0
        while True:
            if args.duration and (time.time() - t0) >= args.duration:
                break
            now = time.time()
            for mid in targets:
                vmax, tmax = MOTORS[mid][1], MOTORS[mid][2]
                data = pack_mit(targets[mid], 0.0, args.kp, args.kd, 0.0, vmax, tmax)
                bus.send(can.Message(
                    arbitration_id=mid, data=data,
                    is_extended_id=False, is_fd=True, bitrate_switch=True,
                ))
            # 读掉反馈，避免 RX 缓冲溢出
            while True:
                m = bus.recv(timeout=0)
                if m is None:
                    break
                if m.arbitration_id in want:
                    mid = want[m.arbitration_id]
                    _, pos, _, tau, _, _ = decode(bytes(m.data), MOTORS[mid][1], MOTORS[mid][2])
                    targets[mid] = pos  # 用实测角度刷新目标，防止漂移累积
                    n += 1
                    if n % 200 == 0:
                        print(f"    [{time.time()-t0:5.1f}s] 电机 {mid} "
                              f"pos={pos:+.4f} tau={tau:+.3f} Nm")
            # 节奏控制
            dt = period - (time.time() - now)
            if dt > 0:
                time.sleep(dt)

        return 0

    except KeyboardInterrupt:
        print("\n>>> 收到 Ctrl+C")
        return 0
    finally:
        try:
            if enabled:
                print(">>> 失能 ...")
                for mid in ids:
                    send_simple(bus, mid, CMD_DISABLE)
                    time.sleep(0.005)
        finally:
            bus.shutdown()
            print(">>> 已关闭总线。" + ("（电机已失能）" if enabled else "（未改动电机状态）"))


if __name__ == "__main__":
    raise SystemExit(main())
