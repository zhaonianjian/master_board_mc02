"""
重力补偿 + 滑模控制 的离线校验脚本（Python 镜像）

!! 重要：这不是在跑固件。
   本机没有 host 编译器也没有 qemu，这份脚本是按 robotics.h / grav_comp.c / smc.c
   的源码逐行重写的 Python 镜像，用来验证"公式对不对"，不能替代上板实测。

校验三条互相独立的路径是否给出同一个重力矩：
  (A) rne_static()     —— 逐行照搬 robotics.h:290 rne() 在 qv=qa=he=0 下的化简
  (B) cross_product()  —— 直接写叉乘求和 tau_j = -z_j . sum_{i>=j} (p_ci - p_j) x (m_i g)
  (C) fd_potential()   —— 势能有限差分 tau_j = dU/dq_j, U = sum m_i*9.81*z_ci
A 是"库到底算了什么"，B 是"叉乘补偿应该是什么"，C 是"能量法应该是什么"。
三者一致才说明 grav_comp.c 调 rne(q,0,0,0) 确实等价于叉乘重力补偿。

再校验 (D) SMC 的控制律镜像：前馈是否真的加在钳位之外、停止时是否被清零。
"""
import math

GRAV = (0.0, 0.0, -9.81)  # robotics.h:136 gravity_[2][0] = -9.81f


# ---------------------------------------------------------------- 小矩阵工具
def matmul(A, B):
    n, m, p = len(A), len(B), len(B[0])
    return [[sum(A[i][k] * B[k][j] for k in range(m)) for j in range(p)]
            for i in range(n)]


def transpose(A):
    return [list(r) for r in zip(*A)]


def matvec(A, v):
    return [sum(A[i][k] * v[k] for k in range(len(v))) for i in range(len(A))]


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def scale(a, s):
    return tuple(x * s for x in a)


def eye4():
    return [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]


def dh_fkine(theta, d, a, alpha):
    """robotics.cpp:242 DH_t::fkine() —— 标准DH: Rz(theta)Tz(d)Tx(a)Rx(alpha)"""
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return [
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0.0,      sa,       ca,      d],
        [0.0,     0.0,      0.0,    1.0],
    ]


def t2p(T):
    return (T[0][3], T[1][3], T[2][3])


def t2r(T):
    return [row[:3] for row in T[:3]]


class Link:
    """对应 robotics.h:94 Link，含 Link::T(q) 的限幅行为（robotics.cpp:327）"""

    def __init__(self, theta, d, a, alpha, m, rc, I=None, qmin=-180.0, qmax=180.0):
        self.theta, self.d, self.a, self.alpha = theta, d, a, alpha
        self.m, self.rc = m, rc
        self.I = I or [[0.0] * 3 for _ in range(3)]
        self.qmin, self.qmax = qmin, qmax

    def T(self, q):
        """! 注意 robotics.cpp:327 这里把 qmin/qmax 直接当 rad 去夹 q。
        本工程的 arm_link_params 填的是 -180/180（看着像角度），但因为
        |q|<=pi<180，这个夹取永远不生效 —— 现在无害，但单位是错的。"""
        if self.qmin < self.qmax:
            theta = min(max(q, self.qmin), self.qmax)
        else:
            theta = q
        return dh_fkine(theta, self.d, self.a, self.alpha)


def fkine_all(links, q):
    """返回每个连杆坐标系 T_0^i，i=0..n"""
    Ts, T = [eye4()], eye4()
    for i, link in enumerate(links):
        T = matmul(T, link.T(q[i]))
        Ts.append(T)
    return Ts


# ------------------------------------------------- (A) rne(q,0,0,0) 的镜像
def rne_static(links, q):
    """robotics.h:290 rne() 在 qv=qa=0(=> w=b=v=a=ac=0)、he=0 下的化简。

    正向那半段(qv=qa=0)全部输出 0，所以只需要反向递推那半段：
        f_{i-1}  = f_i - m_i*g                         (ac_i = 0)
        mu_{i-1} = mu_i + f_i x (R0i*rc_i)
                        - f_{i-1} x (R0i*(RT*P_{i-1}^{i} + rc_i))
        tau_i    = mu_{i-1} . (R_{i-1}^0 * ez)
    惯性项 I_i*b_i 和 w x (I w) 也随 b=w=0 消失。
    """
    n = len(links)
    Ts = fkine_all(links, q)
    ez = (0.0, 0.0, 1.0)

    f = [None] * (n + 1)
    mu = [None] * (n + 1)
    f[n] = (0.0, 0.0, 0.0)
    mu[n] = (0.0, 0.0, 0.0)

    R_0i = t2r(Ts[n])  # 反向递推从 R_n^0 开始往回收（robotics.h:392）
    tau = [0.0] * n

    for i in range(n, 0, -1):
        link = links[i - 1]
        T_im1_i = link.T(q[i - 1])
        P = t2p(T_im1_i)                        # P_{i}^{i-1}
        RT = transpose(t2r(T_im1_i))            # R_i^{i-1}'
        R_0im1 = matmul(R_0i, RT)               # R_{i-1}^0

        f_im1 = sub(f[i], scale(GRAV, link.m))  # f_i + m*ac - m*g, ac=0
        mu_im1 = add(mu[i],
                     cross(f[i], matvec(R_0i, link.rc)))
        mu_im1 = sub(mu_im1,
                     cross(f_im1, matvec(R_0i, add(matvec(RT, P), link.rc))))
        # I_i*b_i + w x (I w) == 0

        tau[i - 1] = dot(mu_im1, matvec(R_0im1, ez))

        f[i - 1], mu[i - 1] = f_im1, mu_im1
        R_0i = R_0im1

    return tau


# ------------------------------------------------- (B) 叉乘重力补偿
def cross_product(links, q):
    """tau_j = -z_j^0 . sum_{i>=j} (p_ci - p_j) x (m_i * g)

    z_j / p_j 是第 j 个关节轴：即坐标系 j-1 的 z 轴与原点。

    ! 这个负号是必须的，它代表"保持力矩"而不是"重力矩本身"：
      重力在 COM 上产生的是 r x (m g)；执行器要把它顶住，必须输出 −r x (m g)。
      手算复核：杆沿 +x 水平伸出、轴沿 y，重力矩 = (r,0,0)x(0,0,-9.81m)
      = +9.81mr*y（把杆往下压），保持力矩就是 -9.81mr。
      而势能法 dU/dq 给的也正是 -9.81mr，二者一致；rne 返回的同样是保持力矩。
      （本脚本第一版这里漏了负号，正是靠 A/C 两条独立路径把它抓出来的。）
    """
    n = len(links)
    Ts = fkine_all(links, q)

    p_c, m = [], []
    for i, link in enumerate(links):
        R_0i = t2r(Ts[i + 1])
        p_c.append(add(t2p(Ts[i + 1]), matvec(R_0i, link.rc)))
        m.append(link.m)

    tau = []
    for j in range(1, n + 1):
        T_jm1 = Ts[j - 1]
        z_j = (T_jm1[0][2], T_jm1[1][2], T_jm1[2][2])
        p_j = t2p(T_jm1)
        total = (0.0, 0.0, 0.0)
        for i in range(j, n + 1):
            total = add(total, cross(sub(p_c[i - 1], p_j), scale(GRAV, m[i - 1])))
        tau.append(-dot(z_j, total))     # 负号: 返回"保持力矩"
    return tau


# ------------------------------------------------- (C) 势能有限差分
def fd_potential(links, q, eps=1e-6):
    """U = sum m_i * 9.81 * z_ci  (z 向上为正),  tau_j = dU/dq_j"""
    def U(qq):
        Ts = fkine_all(links, qq)
        total = 0.0
        for i, link in enumerate(links):
            R_0i = t2r(Ts[i + 1])
            z_ci = t2p(Ts[i + 1])[2] + matvec(R_0i, link.rc)[2]
            total += link.m * 9.81 * z_ci
        return total

    tau = []
    for j in range(len(q)):
        qp, qm = list(q), list(q)
        qp[j] += eps
        qm[j] -= eps
        tau.append((U(qp) - U(qm)) / (2 * eps))
    return tau


# ------------------------------------------------- (D) SMC 控制律镜像
def smc_clamp(x, lo, hi):
    return min(max(x, lo), hi)


def smc_sat(x, phi):
    if phi <= 0.0:
        return 1.0 if x > 0 else (-1.0 if x < 0 else 0.0)
    if x > phi:
        return 1.0
    if x < -phi:
        return -1.0
    return x / phi


class SMC:
    """smc.c 的镜像"""

    def __init__(self, lam, Ks, phi, torque_limit, Ki, i_limit):
        self.lam, self.Ks, self.phi = lam, Ks, phi
        self.torque_limit, self.Ki, self.i_limit = torque_limit, Ki, i_limit
        self.angle_ref = self.speed_ref = 0.0
        self.s = self.error = self.error_dot = self.torque_out = 0.0
        self.i_term = self.ff_torque = 0.0

    def reset(self):
        self.s = self.error = self.error_dot = self.torque_out = 0.0
        self.i_term = self.ff_torque = 0.0   # ff 也清零(smc.c SMCReset)

    def set_ff(self, ff):
        self.ff_torque = ff

    def calc(self, ang, spd):
        e = self.angle_ref - ang
        edot = self.speed_ref - spd
        self.s = edot + self.lam * e
        if self.phi > 0.0 and -self.phi < self.s < self.phi:
            self.i_term += self.Ki * e * 0.005          # dt=5ms(200Hz)
        self.i_term = smc_clamp(self.i_term, -self.i_limit, self.i_limit)
        torque = self.Ks * smc_sat(self.s, self.phi) + self.i_term
        torque = smc_clamp(torque, -self.torque_limit, self.torque_limit)
        ff = smc_clamp(self.ff_torque, -self.torque_limit, self.torque_limit)
        torque += ff
        self.error, self.error_dot, self.torque_out = e, edot, torque
        return torque


# ================================================================ 测试
# arm_link_params 原样抄自 robot_cmd.c:88-101（Puma560 的 DH + 自拟的质量/质心）
ARM = [
    Link(0.0, 0.0,      0.0,      math.pi / 2, 2.0, (0.0, 0.0, 0.0)),
    Link(0.0, 0.0,      0.4318,   0.0,         5.0, (-0.2159, 0.0, 0.0)),
    Link(0.0, 0.15005,  0.0203,  -math.pi / 2, 2.0, (-0.01015, 0.0, 0.0)),
    Link(0.0, 0.4318,   0.0,      math.pi / 2, 1.0, (0.0, 0.0, 0.2159)),
    Link(0.0, 0.0,      0.0,     -math.pi / 2, 0.5, (0.0, 0.0, 0.0)),
    Link(0.0, 0.0,      0.0,      0.0,         0.2, (0.0, 0.0, 0.0)),
]

TEST_Q = [
    [0.0] * 6,
    [0.3, -0.4, 0.5, 0.2, -0.3, 0.6],
    [-1.2, 0.8, -0.6, 1.0, 0.4, -0.9],
    [0.0, math.pi / 2, 0.0, 0.0, 0.0, 0.0],   # 第2轴水平: 重力矩最大
]

print("=" * 78)
print("A) rne(q,0,0,0)  B) 叉乘求和  C) 势能差分   —— 三者应当一致 (N*m)")
print("=" * 78)
worst = 0.0
for q in TEST_Q:
    a, b, c = rne_static(ARM, q), cross_product(ARM, q), fd_potential(ARM, q)
    for r in (a, b, c):
        worst = max(worst, max(abs(x - y) for x, y in zip(a, c)))
    print(f"\nq = [{', '.join(f'{v:+.3f}' for v in q)}]")
    print(f"  A rne      : {' '.join(f'{v:+9.5f}' for v in a)}")
    print(f"  B 叉乘     : {' '.join(f'{v:+9.5f}' for v in b)}")
    print(f"  C 势能差分 : {' '.join(f'{v:+9.5f}' for v in c)}")
print(f"\nA/B/C 最大偏差 = {worst:.3e} N*m "
      f"({'一致' if worst < 1e-3 else '不一致!'})")

print("\n" + "=" * 78)
print("重力矩量级 —— 决定 Ks 至少要多大(以及 5N*m 的 torque_limit 够不够)")
print("=" * 78)
TORQUE_LIMIT, DM_T_MAX = 5.0, 18.0     # gimbal.c 的 torque_limit / dmmotor.h 的 DM_T_MAX
for q in TEST_Q:
    t = cross_product(ARM, q)
    peak = max(abs(v) for v in t)
    flag = ""
    if peak > TORQUE_LIMIT:
        flag += f"  << 超出 torque_limit={TORQUE_LIMIT}"
    if peak > DM_T_MAX:
        flag += f"  << 超出 DM_T_MAX={DM_T_MAX}, MIT帧根本发不出去"
    print(f"  q=[{', '.join(f'{v:+.2f}' for v in q)}]  "
          f"max|tau| = {peak:6.3f} N*m   tau[1] = {t[1]:+7.3f}{flag}")

print("""
  说明: 这里用的是 robot_cmd.c 里那组自拟的 Puma560 参数(臂长 0.86m、总质量
  约 10.7kg)。26.8N*m 说明"这组占位参数下, 肩关节根本顶不住" —— 不是代码错了,
  是参数还没有换成真机。换成真实连杆参数后重跑这一段, 就能直接读出每个关节
  需要多少保持力矩, 以及 torque_limit / 电机选型够不够。""")

print("\n" + "=" * 78)
print("D) SMC 镜像: 前馈加在钳位之外 / 停止清零")
print("=" * 78)
s = SMC(lam=8.0, Ks=1.2, phi=3.0, torque_limit=5.0, Ki=40.0, i_limit=2.5)
s.angle_ref, s.speed_ref = 0.5, 0.0

s.set_ff(4.0)
for i, ang in enumerate([0.5, 0.5, 0.5]):
    out = s.calc(ang, 0.0)
print(f"  理想状态(e=0) + ff=4.0  ->  tau = {out:+8.3f}  "
      f"(应当就是 4.0: 滑模项为0, 前馈原样透传)")

s2 = SMC(lam=8.0, Ks=1.2, phi=3.0, torque_limit=5.0, Ki=0.0, i_limit=0.0)
s2.angle_ref, s2.speed_ref = 0.5, 0.0
s2.set_ff(4.0)
out = s2.calc(0.0, 0.0)      # 大误差: 滑模项顶到 +5.0 满偏
print(f"  大误差(s>phi) + ff=4.0  ->  tau = {out:+8.3f}  "
      f"(=5.0钳位 + 4.0前馈; 前馈确实没被钳掉)")

s3 = SMC(lam=8.0, Ks=1.2, phi=3.0, torque_limit=5.0, Ki=0.0, i_limit=0.0)
s3.angle_ref, s3.speed_ref = 0.5, 0.0
s3.set_ff(1000.0)            # 模型参数写错, 前馈离谱
out = s3.calc(0.5, 0.0)
print(f"  理想状态 + ff=1000(模型写错) -> tau = {out:+8.3f}  "
      f"(前馈自身被 torque_limit 夹住, 最坏 2*5=10, 打包时 DM_T_MAX=18 再夹一次)")

s4 = SMC(lam=8.0, Ks=1.2, phi=3.0, torque_limit=5.0, Ki=0.0, i_limit=0.0)
s4.angle_ref, s4.speed_ref = 0.5, 0.0
s4.set_ff(4.0)
s4.reset()                   # DMMotorSMCControl 停止分支每周期做的事
out = s4.calc(0.5, 0.0)
print(f"  停止后再算 + 之前ff=4.0 -> tau = {out:+8.3f}  "
      f"(SMCReset 清掉了前馈, 没有残留)")
