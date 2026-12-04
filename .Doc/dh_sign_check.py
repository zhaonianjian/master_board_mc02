# -*- coding: utf-8 -*-
"""
!! 这不是在跑固件。这是一个 Python 镜像, 用来验证 DH 表里
   "theta = c +/- q" 这种写法怎么落到 robotics.cpp 的 Link::T(q) 上
   (那里把 theta_dh 硬编码成 q + offset_ , 输入的符号永远是 +)。

本脚本自包含(不 import grav_smc_mirror, 因为它没有 main guard, 一 import 就刷屏)。
代数与 grav_smc_mirror.py 完全一致。
"""
import math

GRAV = (0.0, 0.0, -9.81)   # robotics.h:136  gravity_[2][0] = -9.81f


def matmul(A, B):
    n, m, p = len(A), len(B), len(B[0])
    return [[sum(A[i][k] * B[k][j] for k in range(m)) for j in range(p)] for i in range(n)]


def transpose(A):
    return [list(r) for r in zip(*A)]


def matvec(A, v):
    return tuple(sum(A[i][j] * v[j] for j in range(len(v))) for i in range(len(A)))


def cross(a, b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def sub(a, b):
    return tuple(x-y for x, y in zip(a, b))


def add(a, b):
    return tuple(x+y for x, y in zip(a, b))


def scale(a, s):
    return tuple(x*s for x in a)


def eye4():
    return [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]


def dh_fkine(theta, d, a, alpha):
    ct, st, ca, sa = math.cos(theta), math.sin(theta), math.cos(alpha), math.sin(alpha)
    return [[ct, -st*ca,  st*sa, a*ct],
            [st,  ct*ca, -ct*sa, a*st],
            [0.0,    sa,     ca,    d],
            [0.0,   0.0,    0.0,  1.0]]


def t2p(T):
    return (T[0][3], T[1][3], T[2][3])


def t2r(T):
    return [[T[i][j] for j in range(3)] for i in range(3)]


class Link:
    """对应 robotics.cpp Link::T(q)：dh_.theta = q + offset_。
    输入的符号在库里是写死的 +1, 没有 per-joint 的 sign 字段。"""
    def __init__(self, d, a, alpha, m, rc):
        self.d, self.a, self.alpha = d, a, alpha
        self.m, self.rc = m, rc

    def T(self, theta_dh):
        return dh_fkine(theta_dh, self.d, self.a, self.alpha)


def fkine_all(links, q_dh):
    Ts, T = [eye4()], eye4()
    for i, lk in enumerate(links):
        T = matmul(T, lk.T(q_dh[i]))
        Ts.append(T)
    return Ts


def rne_static(links, q_dh):
    """robotics.h:290 rne() 在 qv=qa=0, he=0 下的化简(与 grav_smc_mirror 同)."""
    n = len(links)
    Ts = fkine_all(links, q_dh)
    ez = (0.0, 0.0, 1.0)
    f = [None]*(n+1); mu = [None]*(n+1)
    f[n] = (0.0, 0.0, 0.0); mu[n] = (0.0, 0.0, 0.0)
    R_0i = t2r(Ts[n])
    tau = [0.0]*n
    for i in range(n, 0, -1):
        lk = links[i-1]
        T_im1_i = lk.T(q_dh[i-1])
        P = t2p(T_im1_i)
        RT = transpose(t2r(T_im1_i))
        R_0im1 = matmul(R_0i, RT)
        f_im1 = sub(f[i], scale(GRAV, lk.m))
        mu_im1 = add(mu[i], cross(f[i], matvec(R_0i, lk.rc)))
        mu_im1 = sub(mu_im1, cross(f_im1, matvec(R_0i, add(matvec(RT, P), lk.rc))))
        tau[i-1] = dot(mu_im1, matvec(R_0im1, ez))
        f[i-1], mu[i-1] = f_im1, mu_im1
        R_0i = R_0im1
    return tau


D = math.radians

# ---- 用户图里的 DH 表: theta_i = c_i + s_i * q_i --------------------------
#          alpha        a        d         c(常数项)   s
DH = [
    (D(90.0),  -0.020,   0.0455,   D(-90.0),  -1),   # yaw     -90 - q
    (D(0.0),    0.240,   0.0,      D(0.0),    -1),   # pitch1     - q
    (D(-90.0),  0.078,  -0.0015,   D(90.0),   +1),   # pitch2  90 + q
    (D(90.0),   0.0,     0.2255,   D(0.0),    -1),   # roll       - q
    (D(-90.0),  0.0,    -0.012,    D(0.0),    -1),   # pitch3     - q
    (D(0.0),    0.0,     0.0,      D(0.0),    -1),   # roll2      - q
]
# ! 质量/质心是编的(表里没有), 本脚本只验证"符号约定", 不验证力矩数值
MASS = [1.0, 1.5, 1.2, 0.8, 0.5, 0.2]
RC   = [(0.0, 0.0, 0.02)] * 6

LINKS = [Link(DH[i][2], DH[i][1], DH[i][0], MASS[i], RC[i]) for i in range(6)]
C = [DH[i][3] for i in range(6)]
S = [DH[i][4] for i in range(6)]

print("=" * 78)
print("DH 表: theta_i = c_i + s_i * q_i      (s = -1 的关节有 %d 个)" % S.count(-1))
print("=" * 78)
for i in range(6):
    print("  J%d  alpha=%+7.2f deg  a=%+8.4f  d=%+8.4f   theta = %+7.2f deg %s q"
          % (i+1, math.degrees(DH[i][0]), DH[i][1], DH[i][2],
             math.degrees(DH[i][3]), "+" if S[i] > 0 else "-"))


def truth(q_enc):
    """真值: theta = c + s*q 时, 电机该出多少力矩。
    rne 给的是共轭于 theta 的保持力矩 tau_theta; 电机力矩共轭于 q,
    而 d(theta) = s*d(q) => 由虚功 tau_motor = s * tau_theta。"""
    theta = [C[i] + S[i]*q_enc[i] for i in range(6)]
    tau_theta = rne_static(LINKS, theta)
    return [S[i]*tau_theta[i] for i in range(6)]


def wiring(q_enc, input_sign, offset, gain):
    """模拟库里真实发生的事: theta_dh = (input_sign*q) + offset, 输出再乘 gain。"""
    q_in = [input_sign[i]*q_enc[i] for i in range(6)]
    theta = [q_in[i] + offset[i] for i in range(6)]
    tau_raw = rne_static(LINKS, theta)
    return [gain[i]*tau_raw[i] for i in range(6)]


TESTS = [
    ("A  输入 s*q + offset c + gain s   <-- 提议方案", lambda q: wiring(q, S, C, S)),
    ("B  输入 q   + offset c + gain s   <-- 只翻输出增益", lambda q: wiring(q, [1]*6, C, S)),
    ("C  输入 q   + offset 0 + gain 1   <-- 现状(全默认)", lambda q: wiring(q, [1]*6, [0]*6, [1]*6)),
    ("D  输入 s*q + offset 0 + gain s   <-- 翻了输入没填 offset", lambda q: wiring(q, S, [0]*6, S)),
    ("E  输入 q   + offset c + gain 1   <-- 只填 offset", lambda q: wiring(q, [1]*6, C, [1]*6)),
]

POSES = [
    [0.0]*6,
    [0.3, -0.4, 0.5, 0.2, -0.3, 0.1],
    [-0.6, 0.2, -0.9, 0.4, 0.7, -0.5],
    [1.1, 0.8, 0.3, -0.7, 0.9, 0.6],
]

print()
print("=" * 78)
print("四个姿态下, 各方案与真值的最大误差 (N*m)")
print("=" * 78)
hdr = "  pose |"
for name, _ in TESTS:
    hdr += "%12s" % name.split()[0]
print(hdr)
maxerr = {}
for pi, q in enumerate(POSES):
    tv = truth(q)
    row = "  %4d |" % (pi+1)
    for name, fn in TESTS:
        e = max(abs(a-b) for a, b in zip(fn(q), tv))
        maxerr[name] = max(maxerr.get(name, 0.0), e)
        row += "%12.2e" % e
    print(row)

print()
print("=" * 78)
print("总结: 四个姿态里的最大误差")
print("=" * 78)
for name, _ in TESTS:
    print("  %-52s %10.2e  %s"
          % (name, maxerr[name], "OK 正确" if maxerr[name] < 1e-6 else "!! 错误"))

print()
print("=" * 78)
print("逐关节对比: 正确方案 vs 只填 offset (gain=1), pose 2")
print("=" * 78)
q = POSES[1]
tv = truth(q)
good = wiring(q, S, C, S)
offonly = wiring(q, [1]*6, C, [1]*6)
print("  jnt  s   true_tau     |A - true|     |E - true|")
for i in range(6):
    print("  J%d  %+d  %+9.4f   %10.2e   %10.4f"
          % (i+1, S[i], tv[i], abs(good[i]-tv[i]), abs(offonly[i]-tv[i])))

print()
print("=" * 78)
print("反过来: 能不能把 s=-1 吃掉, 只靠库的 offset? 不行 —— 因为")
print("  offset 是平移(theta = q + c), s 是反射(theta = c - q),")
print("  一次反射在 q 的定义域上不是任何平移。下面用 J2 单独看:")
print("=" * 78)
i = 1
print("   J2(s=-1) 真值 tau(q) 随 q 的变化, 与 '用 offset 近似' 的对比:")
print("     q_enc     true_tau        |offset-only 算出来的|     差")
for qq in [-1.0, -0.5, 0.0, 0.5, 1.0]:
    qe = [0.0]*6
    qe[i] = qq
    t = truth(qe)[i]
    e = wiring(qe, [1]*6, C, [1]*6)[i]
    print("   %+7.3f  %+12.5f  %+18.5f  %12.5f" % (qq, t, e, abs(t-e)))

print()
print("=" * 78)
print("占位安全性: m 全 0 时, rne 的输出是不是恒为 0?")
print("  (决定能不能把 enable 先开着、只等质量/质心填进来)")
print("=" * 78)
import random
ZERO_LINKS = [Link(DH[i][2], DH[i][1], DH[i][0], 0.0, (0.0, 0.0, 0.0)) for i in range(6)]
random.seed(20261008)
worst_m0 = 0.0
for _ in range(500):
    qq = [random.uniform(-3.2, 3.2) for _ in range(6)]
    th = [C[i] + S[i]*qq[i] for i in range(6)]
    worst_m0 = max(worst_m0, max(abs(x) for x in rne_static(ZERO_LINKS, th)))
print("  随机 500 组姿态(含 offset 后 theta 落在 ~[-4.8, 4.8]), |tau| 最大值 = %.3e" % worst_m0)
print("  -> %s" % ("恒为 0.0, enable 开着也只是补 0, 安全"
                   if worst_m0 == 0.0 else "!! 不为 0, 不能这么放"))

print()
print("  对照组: 只把 J2 的 m 从 0 改成 1.5, 其余仍为 0")
one_links = list(ZERO_LINKS)
one_links[1] = Link(DH[1][2], DH[1][1], DH[1][0], 1.5, (0.0, -0.12, 0.0))
for qq in ([0.0]*6, [0.3, -0.4, 0.5, 0.2, -0.3, 0.1]):
    th = [C[i] + S[i]*qq[i] for i in range(6)]
    tv = rne_static(one_links, th)
    print("    q = %s" % ["%+.2f" % x for x in qq])
    print("      tau = %s" % ["%+.4f" % x for x in tv])
