#!/usr/bin/env python3
r"""Pitch 轴重力前馈系数辨识工具.

固件通过 USB CDC 以 ASCII CSV 输出, 每行:
    t_ms, angle_mrad, speed_mrad_s, torque_fb_mNm, torque_cmd_mNm,
    temp_mos, temp_rotor, enabled

模型:  tau_g(theta) = A*sin(theta) + B*cos(theta) + C     [N*m, theta: rad]

用法(Windows 上用 .bat, 它会用 py 启动真正的 Python; 直接敲 python 可能
     命中的是应用商店空壳, 静默退出没有任何输出):
    # 1. 采集(任意串口终端也行, 这里方便一点)
    tools\pitch_gravity.bat record -p COM21 -o pitch.csv

    # 2. 拟合
    tools\pitch_gravity.bat fit -i pitch.csv

标定流程(必须按这个来, 否则拟合出来的是噪声):
  0. 先断电/失能, 用手把轴从一端推到另一端, 读 angle_mrad, 确定真实行程,
     把 pitch_ctrl.c / robot_def.h 的 PITCH_MIN_RAD/MAX_RAD 收窄到实际行程。
     ! 不收敛限, 轴会一直顶在机械限位上, 测到的"保持力矩"是限位反力, 不是负载。
  1. PITCH_GC_MODE = 1, PITCH_GC_A/B/C = 0。
  2. 建议 PITCH_STA_K2 先保持 0(纯 P), 或很小; 积分越大, 静止保持力矩里
     混入的控制器历史越多。
  3. 在行程内选 5~7 个角度。每个角度:
        a) 从小角度往大角度推到该点, 等 3 秒不动
        b) 再从大角度往小角度推回该点, 等 3 秒不动
     正反各停一次 —— 摩擦在两次里符号相反, 取平均正好抵消。
  4. 一次录完, 用 fit 自动配对。

依赖: record 需要 pyserial, fit 需要 numpy.  pip install pyserial numpy
"""
import argparse
import csv
import math
import sys

COLS = ["t_ms", "angle_mrad", "speed_mrad_s", "torque_fb_mNm",
        "torque_cmd_mNm", "temp_mos", "temp_rotor", "enabled"]


def cmd_record(args):
    try:
        import serial
    except ImportError:
        sys.exit("需要 pyserial: py -3 -m pip install pyserial")

    # 先占住输出文件, 再开串口:
    # 文件被子占用(最常见是 Excel/记事本还开着 csv)时能直接给出可操作的提示,
    # 而不是先开串口再抛一个看不懂的 PermissionError。
    try:
        f = open(args.out, "w", newline="")
    except PermissionError:
        # 被占用(Excel/VS Code/残留 python)时别卡住, 自动换个带时间戳的名字
        import os
        import time
        stem, ext = os.path.splitext(args.out)
        alt = f"{stem}_{time.strftime('%Y%m%d_%H%M%S')}{ext or '.csv'}"
        print(f"{args.out} 被占用, 改写到 {alt}")
        args.out = alt
        try:
            f = open(alt, "w", newline="")
        except OSError as e:
            sys.exit(f"无法写入 {alt}: {e}")
    except OSError as e:
        sys.exit(f"无法写入 {args.out}: {e}")

    try:
        ser = serial.Serial(args.port, 115200, timeout=1)
    except Exception as e:
        f.close()
        sys.exit(f"打开串口 {args.port} 失败: {e}")

    print(f"已打开 {args.port}, 输出到 {args.out} (Ctrl+C 结束)")
    n = 0
    w = csv.writer(f)
    w.writerow(COLS)
    try:
        while args.seconds == 0 or n < args.seconds * 100:
            line = ser.readline().decode("ascii", errors="ignore").strip()
            if not line:
                continue
            parts = line.split(",")
            if len(parts) != len(COLS):
                continue
            w.writerow(parts)
            n += 1
            if n % 100 == 0:
                print(f"\r{n} 行", end="", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        f.close()
        ser.close()
    print(f"\n完成: {args.out}, 共 {n} 行")


def _collect_runs(path, thr, min_len):
    """把连续静止(|speed|<=thr)且长度>=min_len 的段抽成 (angle, torque, dir)。

    每个静止段只取后 1/3 的均值, 避开进入静止时积分还在爬的过程。
    dir: 进入该段之前的运动方向 (+1 由小角度来, -1 由大角度来)。
    """
    import statistics as st
    rows = list(csv.DictReader(open(path, newline="")))
    ang = [int(r["angle_mrad"]) for r in rows]
    spd = [int(r["speed_mrad_s"]) for r in rows]
    tq = [int(r["torque_cmd_mNm"]) for r in rows]
    runs, i = [], 0
    while i < len(spd):
        if abs(spd[i]) <= thr:
            j = i
            while j < len(spd) and abs(spd[j]) <= thr:
                j += 1
            if j - i >= min_len:
                k0 = i + (j - i) * 2 // 3
                pre = spd[max(0, i - 15):i]
                d = 1 if (pre and st.mean(pre) > 0) else (-1 if pre else 0)
                runs.append((st.mean(ang[k0:j]) * 1e-3,
                             st.mean(tq[k0:j]) * 1e-3, d))
            i = j
        else:
            i += 1
    return runs


def cmd_fit(args):
    try:
        import numpy as np
    except ImportError:
        sys.exit("需要 numpy: py -3 -m pip install numpy")

    runs = _collect_runs(args.inp, args.max_speed * 1000.0, args.min_run)
    if len(runs) < 4:
        sys.exit(f"有效静止段只有 {len(runs)} 段, 太少。每个角度停够 3 秒再来。")

    # ---- 正反配对: 摩擦抵消 ----
    used = [False] * len(runs)
    pairs = []
    for a in range(len(runs)):
        if used[a]:
            continue
        best, bestd = None, args.angle_tol
        for b in range(a + 1, len(runs)):
            if used[b] or runs[a][2] == 0 or runs[b][2] == 0:
                continue
            if runs[a][2] == runs[b][2]:
                continue                      # 同方向不能配
            d = abs(runs[a][0] - runs[b][0])
            if d < bestd:
                best, bestd = b, d
        if best is not None:
            used[a] = used[best] = True
            th = 0.5 * (runs[a][0] + runs[best][0])
            tau = 0.5 * (runs[a][1] + runs[best][1])
            fr = 0.5 * abs(runs[a][1] - runs[best][1])
            pairs.append((th, tau, fr))
    singles = [r for i, r in enumerate(runs) if not used[i]]

    print(f"静止段 {len(runs)} 个 → 正反配对 {len(pairs)} 对, 落单 {len(singles)} 段")
    if pairs:
        print(f"正反半差(=摩擦) 中位 {sorted(p[2] for p in pairs)[len(pairs)//2]*1000:.0f} mN*m")

    data = [(p[0], p[1]) for p in pairs] + [(r[0], r[1]) for r in singles]
    th = np.array([d[0] for d in data])
    tau = np.array([d[1] for d in data])
    H = np.column_stack([np.sin(th), np.cos(th), np.ones_like(th)])
    coef, *_ = np.linalg.lstsq(H, tau, rcond=None)
    a, b, c = coef
    resid = tau - H @ coef
    rms = float(np.sqrt(np.mean(resid ** 2)))

    print(f"\n角度范围 {th.min():+.3f} ~ {th.max():+.3f} rad")
    print(f"  A = {a:+.6f}")
    print(f"  B = {b:+.6f}")
    print(f"  C = {c:+.6f}")
    print(f"  RMS 残差 = {rms*1000:.1f} mN*m  (负载均值 {np.mean(tau)*1000:.0f} mN*m)")

    # ---- 诊断 ----
    print()
    amp = math.hypot(a, b)
    if amp < 0.15 * max(abs(c), 1e-6):
        print("! 诊断: |A|,|B| 远小于 C, 负载几乎是一个常数, 不像单摆重力。")
        print("  优先怀疑: 轴顶在机械限位上 / 有恒力弹簧或走线扭簧 / 采数据时手扶着。")
        print("  这种情况下建议先只给常数前馈: A=B=0, C=%.2f" % c)
    if len(singles) > len(pairs):
        print("! 诊断: 落单段比配对数还多, 正反各停一次的流程可能没做到位。")

    print("\n填回 application/shoot/pitch_ctrl.c:")
    print(f"  #define PITCH_GC_A     {a:.6f}f")
    print(f"  #define PITCH_GC_B     {b:.6f}f")
    print(f"  #define PITCH_GC_C     {c:.6f}f")


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)

    pr = sub.add_parser("record", help="从 USB 虚拟串口采集 CSV")
    pr.add_argument("-p", "--port", required=True, help="如 COM21")
    pr.add_argument("-o", "--out", default="pitch.csv")
    pr.add_argument("-s", "--seconds", type=int, default=0, help="0 = 直到 Ctrl+C")
    pr.set_defaults(func=cmd_record)

    pf = sub.add_parser("fit", help="分段 + 正反配对 + 最小二乘拟合 A/B/C")
    pf.add_argument("-i", "--input", dest="inp", default="pitch.csv")
    pf.add_argument("--max-speed", dest="max_speed", type=float, default=0.02,
                    help="静止判据 rad/s (默认 0.02 = 20 mrad/s)")
    pf.add_argument("--min-run", dest="min_run", type=int, default=35,
                    help="静止段最短采样数(默认 35, 约 0.5s)")
    pf.add_argument("--angle-tol", dest="angle_tol", type=float, default=0.12,
                    help="正反配对允许的角度差 rad (默认 0.12)")
    pf.set_defaults(func=cmd_fit)

    args = p.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
