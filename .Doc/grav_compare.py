# -*- coding: utf-8 -*-
"""
!! This is NOT firmware. It is a Python mirror of GravityCompCalculate()
   built on the algebra already verified in dh_sign_check.py, used only to
   compare three candidate wirings against the numbers MATLAB printed.

Link::T(q) mirror: theta_dh = q + offset  (robotics.cpp:335), no per-joint sign.
"""
import math

GRAV = (0.0, 0.0, -9.81)   # robotics.h  gravity_[2][0] = -9.81f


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

# ---- DH table as it appears in the user's sheet: theta_i = c_i + s_i * q_i ----
#              alpha       a        d         c          s
DH = [
    (D(90.0),  -0.020,   0.0455,   D(-90.0),  -1),   # J1 yaw     -90 - q
    (D(0.0),    0.240,   0.0,      D(0.0),    -1),   # J2 pitch1      - q
    (D(-90.0),  0.078,  -0.0015,   D(90.0),   +1),   # J3 pitch2   90 + q
    (D(90.0),   0.0,     0.2255,   D(0.0),    -1),   # J4 roll        - q
    (D(-90.0),  0.0,    -0.012,    D(0.0),    -1),   # J5 pitch3      - q
    (D(0.0),    0.0,     0.0,      D(0.0),    -1),   # J6 roll2       - q
]
# ---- masses / COM exactly as currently typed into arm_link_params (robot_cmd.c) ----
MASS = [0.492, 0.509, 0.226, 0.229, 0.207, 0.0]
RC = [(0.010201, 0.016501, 0.039616),
      (-0.027589, 0.000510, -0.000183),
      (-0.018618, 0.005206, -0.020006),
      (-0.163676, 0.077959, -0.006897),
      (-0.275122, 0.078001, -0.008492),
      (0.0, 0.0, 0.0)]

LINKS = [Link(DH[i][2], DH[i][1], DH[i][0], MASS[i], RC[i]) for i in range(6)]
C = [DH[i][3] for i in range(6)]
S = [DH[i][4] for i in range(6)]


def wiring(q_enc, input_sign, offset, gain):
    """What the library actually computes: theta_dh = sign*q + offset, out *= gain."""
    q_in = [input_sign[i]*q_enc[i] for i in range(6)]
    theta = [q_in[i] + offset[i] for i in range(6)]
    tau_raw = rne_static(LINKS, theta)
    return [gain[i]*tau_raw[i] for i in range(6)]


# target pose, in DEGREES, as printed by MATLAB
Q_DEG = [0.0, -35.0, 52.0, 0.0, 29.0, 0.0]
# MATLAB's answers
MATLAB = [0.0000, 1.4849, -0.6621, -0.1896, 0.4139, 0.0000]

q_rad = [math.radians(x) for x in Q_DEG]        # honest deg -> rad
q_bad = [(x / math.pi) if x else 0.0 for x in Q_DEG]   # what robot_cmd.c:527-532 does

CASES = [
    ("B  code NOW  q=x/pi, sign +1, off=C, gain 1", wiring(q_bad, [1]*6, C, [1]*6)),
    ("C  code  q=rad(q), sign +1, off=C, gain 1", wiring(q_rad, [1]*6, C, [1]*6)),
    ("D  code  q=rad(q), sign S,  off=C, gain S", wiring(q_rad, S, C, S)),
    ("E  code  q=rad(q), sign S,  off=0, gain S", wiring(q_rad, S, [0]*6, S)),
    ("F  code  q=rad(q), sign +1, off=0, gain 1", wiring(q_rad, [1]*6, [0]*6, [1]*6)),
    ("G  code  q=x/pi,   sign S,  off=C, gain S", wiring(q_bad, S, C, S)),
]

print("q_des [deg] = %s" % Q_DEG)
print("q_rad       = %s   <- 35deg = %.4f rad" % (["%+.4f" % x for x in q_rad], q_rad[1]))
print("q_bad=x/pi  = %s   <- 18.24x too big" % ["%+.4f" % x for x in q_bad])
print()
print("%-46s %s" % ("case", "  ".join("J%d" % (i+1) for i in range(6))))
print("-" * 46 + " " + "-" * 44)
print("%-46s %s" % ("A  MATLAB (what you pasted)", "  ".join("%+.4f" % x for x in MATLAB)))
for name, tau in CASES:
    err = max(abs(a-b) for a, b in zip(tau, MATLAB))
    print("%-46s %s   maxdiff=%.4f" % (name, "  ".join("%+.4f" % x for x in tau), err))
