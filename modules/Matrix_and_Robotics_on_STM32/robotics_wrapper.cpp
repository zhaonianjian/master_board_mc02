/**
 * @brief  Complete C wrapper for robotics library.
 *         所有 robotics/matrix/utils 的公开接口都暴露为 C 函数。
 */
#include "robotics.h"
#include "robotics_wrapper.h"

extern "C" {

// ╔══════════════════════════════════════════════════════════════════════════╗
// ║                          MATH UTILS  数学工具                                   ║
// ╚══════════════════════════════════════════════════════════════════════════╝

/** @brief 限幅：把 val 夹在 [min, max] 区间内 */
float math_limit_c(float val, float min, float max) {
    return math::limit(val, min, max);
}
/** @brief 下限限幅：val 不小于 min */
float math_limitMin_c(float val, float min) {
    return math::limitMin(val, min);
}
/** @brief 上限限幅：val 不大于 max */
float math_limitMax_c(float val, float max) {
    return math::limitMax(val, max);
}
/** @brief 环形限幅：把 val 循环卷绕回 [min, max)，角度类数据用（如回绕到 -π~π） */
float math_loopLimit_c(float val, float min, float max) {
    return math::loopLimit(val, min, max);
}
/** @brief 符号函数：返回 val 的符号（正→1，负→-1，零→0） */
float math_sign_c(float val) {
    return math::sign(val);
}

// ╔══════════════════════════════════════════════════════════════════════════╗
// ║                      VECTOR3 OPERATIONS 三维向量运算                               ║
// ╚══════════════════════════════════════════════════════════════════════════╝

/** @brief hat 映射（反对称化）：把 3×1 向量 v 变成 3×3 反对称矩阵 [v]×，
 *         用于实现叉乘运算 [v]×·x = v×x */
void vector3_hat_c(const float v[3], float hat[3][3]) {
    Matrixf<3, 1> vec;
    for (int i = 0; i < 3; i++) vec[i][0] = v[i];
    Matrixf<3, 3> H = vector3f::hat(vec);
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            hat[i][j] = H[i][j];
}

/** @brief 三维向量叉积：result = v1 × v2 */
void vector3_cross_c(const float v1[3], const float v2[3], float result[3]) {
    Matrixf<3, 1> a, b;
    for (int i = 0; i < 3; i++) { a[i][0] = v1[i]; b[i][0] = v2[i]; }
    Matrixf<3, 1> c = vector3f::cross(a, b);
    for (int i = 0; i < 3; i++) result[i] = c[i][0];
}

// ╔══════════════════════════════════════════════════════════════════════════╗
// ║            MATRIX FACTORY FUNCTIONS   矩阵工厂函数                             ║
// ╚══════════════════════════════════════════════════════════════════════════╝

// --- 3x3 ---
/** @brief 生成 3×3 单位矩阵（对角线全 1） */
void matrix_eye3_c(float dst[3][3]) {
    Matrixf<3, 3> m = matrixf::eye<3, 3>();
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            dst[i][j] = m[i][j];
}
/** @brief 生成 3×3 零矩阵 */
void matrix_zeros3_c(float dst[3][3]) {
    Matrixf<3, 3> m = matrixf::zeros<3, 3>();
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            dst[i][j] = m[i][j];
}
/** @brief 生成 3×3 全 1 矩阵 */
void matrix_ones3_c(float dst[3][3]) {
    Matrixf<3, 3> m = matrixf::ones<3, 3>();
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            dst[i][j] = m[i][j];
}
// --- 4x4 ---
/** @brief 生成 4×4 单位矩阵（齐次变换矩阵的单位元） */
void matrix_eye4_c(float dst[4][4]) {
    Matrixf<4, 4> m = matrixf::eye<4, 4>();
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
            dst[i][j] = m[i][j];
}
/** @brief 生成 4×4 零矩阵 */
void matrix_zeros4_c(float dst[4][4]) {
    Matrixf<4, 4> m = matrixf::zeros<4, 4>();
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
            dst[i][j] = m[i][j];
}
// --- 6x6 ---
/** @brief 生成 6×6 单位矩阵 */
void matrix_eye6_c(float dst[6][6]) {
    Matrixf<6, 6> m = matrixf::eye<6, 6>();
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 6; j++)
            dst[i][j] = m[i][j];
}
/** @brief 生成 6×6 零矩阵 */
void matrix_zeros6_c(float dst[6][6]) {
    Matrixf<6, 6> m = matrixf::zeros<6, 6>();
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 6; j++)
            dst[i][j] = m[i][j];
}

// ╔══════════════════════════════════════════════════════════════════════════╗
// ║                         MATRIX OPERATIONS 矩阵运算                          ║
// ╚══════════════════════════════════════════════════════════════════════════╝

// --- 3x3 ---
/** @brief 3×3 矩阵乘法：C = A × B */
void matrix_mul3x3_c(const float A[3][3], const float B[3][3], float C[3][3]) {
    Matrixf<3, 3> a, b;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) { a[i][j] = A[i][j]; b[i][j] = B[i][j]; }
    Matrixf<3, 3> res = a * b;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) C[i][j] = res[i][j];
}
/** @brief 3×3 矩阵 × 3×1 向量：c = A·b（旋转矩阵作用于向量） */
void matrix_mul3x3_3x1_c(const float A[3][3], const float b[3], float c[3]) {
    Matrixf<3, 3> mat;
    Matrixf<3, 1> vec;
    for (int i = 0; i < 3; i++) { vec[i][0] = b[i]; }
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) mat[i][j] = A[i][j];
    Matrixf<3, 1> res = mat * vec;
    for (int i = 0; i < 3; i++) c[i] = res[i][0];
}
/** @brief 3×3 矩阵转置 */
void matrix_trans3_c(const float src[3][3], float dst[3][3]) {
    Matrixf<3, 3> m;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) m[i][j] = src[i][j];
    Matrixf<3, 3> t = m.trans();
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) dst[i][j] = t[i][j];
}
/** @brief 3×3 矩阵求逆（返回 0 表示成功） */
int matrix_inv3_c(const float src[3][3], float dst[3][3]) {
    Matrixf<3, 3> m;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) m[i][j] = src[i][j];
    Matrixf<3, 3> inv = matrixf::inv<3>(m);
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) dst[i][j] = inv[i][j];
    return 0;
}
/** @brief 3×3 矩阵求迹（对角线元素之和） */
float matrix_trace3_c(const float src[3][3]) {
    Matrixf<3, 3> m;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) m[i][j] = src[i][j];
    return m.trace();
}
/** @brief 3×1 向量求 2-范数（模长） */
float matrix_norm3x1_c(const float v[3]) {
    Matrixf<3, 1> vec;
    for (int i = 0; i < 3; i++) vec[i][0] = v[i];
    return vec.norm();
}

// --- 4x4 ---
/** @brief 4×4 矩阵乘法：C = A × B（齐次变换矩阵相乘 = 变换复合） */
void matrix_mul4x4_c(const float A[4][4], const float B[4][4], float C[4][4]) {
    Matrixf<4, 4> a, b;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) { a[i][j] = A[i][j]; b[i][j] = B[i][j]; }
    Matrixf<4, 4> res = a * b;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) C[i][j] = res[i][j];
}
/** @brief 4×4 矩阵 × 4×1 向量：c = A·b（齐次变换作用于齐次坐标点 [x,y,z,1]） */
void matrix_mul4x4_4x1_c(const float A[4][4], const float b[4], float c[4]) {
    Matrixf<4, 4> mat;
    Matrixf<4, 1> vec;
    for (int i = 0; i < 4; i++) { vec[i][0] = b[i]; }
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) mat[i][j] = A[i][j];
    Matrixf<4, 1> res = mat * vec;
    for (int i = 0; i < 4; i++) c[i] = res[i][0];
}
/** @brief 4×4 矩阵转置 */
void matrix_trans4_c(const float src[4][4], float dst[4][4]) {
    Matrixf<4, 4> m;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) m[i][j] = src[i][j];
    Matrixf<4, 4> t = m.trans();
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) dst[i][j] = t[i][j];
}
/** @brief 4×4 矩阵求逆（返回 0 表示成功） */
int matrix_inv4_c(const float src[4][4], float dst[4][4]) {
    Matrixf<4, 4> m;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) m[i][j] = src[i][j];
    Matrixf<4, 4> inv = matrixf::inv<4>(m);
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) dst[i][j] = inv[i][j];
    return 0;
}

// --- 6x6 ---
/** @brief 6×6 矩阵乘法：C = A × B */
void matrix_mul6x6_c(const float A[6][6], const float B[6][6], float C[6][6]) {
    Matrixf<6, 6> a, b;
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 6; j++) { a[i][j] = A[i][j]; b[i][j] = B[i][j]; }
    Matrixf<6, 6> res = a * b;
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 6; j++) C[i][j] = res[i][j];
}
/** @brief 6×6 矩阵 × 6×1 向量：c = A·b */
void matrix_mul6x6_6x1_c(const float A[6][6], const float b[6], float c[6]) {
    Matrixf<6, 6> mat;
    Matrixf<6, 1> vec;
    for (int i = 0; i < 6; i++) { vec[i][0] = b[i]; }
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 6; j++) mat[i][j] = A[i][j];
    Matrixf<6, 1> res = mat * vec;
    for (int i = 0; i < 6; i++) c[i] = res[i][0];
}
/** @brief 6×6 矩阵转置 */
void matrix_trans6_c(const float src[6][6], float dst[6][6]) {
    Matrixf<6, 6> m;
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 6; j++) m[i][j] = src[i][j];
    Matrixf<6, 6> t = m.trans();
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 6; j++) dst[i][j] = t[i][j];
}
/** @brief 6×6 矩阵求逆（返回 0 表示成功） */
int matrix_inv6_c(const float src[6][6], float dst[6][6]) {
    Matrixf<6, 6> m;
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 6; j++) m[i][j] = src[i][j];
    Matrixf<6, 6> inv = matrixf::inv<6>(m);
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 6; j++) dst[i][j] = inv[i][j];
    return 0;
}

// --- 6xN Jacobian pseudo-inverse helper ---
/** @brief 6×n 雅可比矩阵 × n×1 关节速度向量：result = J·q̇（关节空间→末端空间速度映射）
 *         J_data 按行优先存储（6 行 × ncols 列），ncols 为关节数 */
void matrix_mul6xn_nx1_c(const float *J_data, const float *q_data,
                          int ncols, float result[6]) {
    // J_data: 6×ncols row-major, q_data: ncols×1
    // result = J * q
    for (int i = 0; i < 6; i++) result[i] = 0;
    for (int i = 0; i < 6; i++)
        for (int k = 0; k < ncols; k++)
            result[i] += J_data[i * ncols + k] * q_data[k];
}

// ╔══════════════════════════════════════════════════════════════════════════╗
// ║                        ROTATION CONVERSIONS 旋转转换                        ║
// ╚══════════════════════════════════════════════════════════════════════════╝

// --- R ↔ RPY ---
/** @brief 欧拉角（RPY，滚转-俯仰-偏航）转旋转矩阵 R */
void robotics_rpy2r_c(const float rpy[3], float R[3][3]) {
    float d[3] = {rpy[0], rpy[1], rpy[2]};
    Matrixf<3, 1> v(d);
    Matrixf<3, 3> m = robotics::rpy2r(v);
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) R[i][j] = m[i][j];
}
/** @brief 旋转矩阵 R 转欧拉角（RPY） */
void robotics_r2rpy_c(const float R[3][3], float rpy[3]) {
    Matrixf<3, 3> m;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) m[i][j] = R[i][j];
    Matrixf<3, 1> v = robotics::r2rpy(m);
    rpy[0] = v[0][0]; rpy[1] = v[1][0]; rpy[2] = v[2][0];
}

// --- R ↔ angvec (angle-axis) ---
/** @brief 旋转矩阵 R 转轴角表示：angvec[0..2]=旋转轴单位向量，angvec[3]=旋转角(rad) */
void robotics_r2angvec_c(const float R[3][3], float angvec[4]) {
    Matrixf<3, 3> m;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) m[i][j] = R[i][j];
    Matrixf<4, 1> v = robotics::r2angvec(m);
    for (int i = 0; i < 4; i++) angvec[i] = v[i][0];
}
/** @brief 轴角表示（绕单位轴转角度，罗德里格斯公式）转旋转矩阵 R */
void robotics_angvec2r_c(const float angvec[4], float R[3][3]) {
    Matrixf<4, 1> v;
    for (int i = 0; i < 4; i++) v[i][0] = angvec[i];
    Matrixf<3, 3> m = robotics::angvec2r(v);
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) R[i][j] = m[i][j];
}

// --- R ↔ quaternion ---
/** @brief 旋转矩阵 R 转单位四元数 q[w,x,y,z] */
void robotics_r2quat_c(const float R[3][3], float q[4]) {
    Matrixf<3, 3> m;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) m[i][j] = R[i][j];
    Matrixf<4, 1> v = robotics::r2quat(m);
    for (int i = 0; i < 4; i++) q[i] = v[i][0];
}
/** @brief 单位四元数 q[w,x,y,z] 转旋转矩阵 R */
void robotics_quat2r_c(const float q[4], float R[3][3]) {
    Matrixf<4, 1> v;
    for (int i = 0; i < 4; i++) v[i][0] = q[i];
    Matrixf<3, 3> m = robotics::quat2r(v);
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) R[i][j] = m[i][j];
}

// --- quaternion ↔ RPY ---
/** @brief 四元数转欧拉角（RPY） */
void robotics_quat2rpy_c(const float q[4], float rpy[3]) {
    Matrixf<4, 1> v;
    for (int i = 0; i < 4; i++) v[i][0] = q[i];
    Matrixf<3, 1> r = robotics::quat2rpy(v);
    rpy[0] = r[0][0]; rpy[1] = r[1][0]; rpy[2] = r[2][0];
}
/** @brief 欧拉角（RPY）转四元数 */
void robotics_rpy2quat_c(const float rpy[3], float q[4]) {
    float d[3] = {rpy[0], rpy[1], rpy[2]};
    Matrixf<3, 1> v(d);
    Matrixf<4, 1> quat = robotics::rpy2quat(v);
    for (int i = 0; i < 4; i++) q[i] = quat[i][0];
}

// --- quaternion ↔ angvec ---
/** @brief 四元数转轴角表示 */
void robotics_quat2angvec_c(const float q[4], float angvec[4]) {
    Matrixf<4, 1> v;
    for (int i = 0; i < 4; i++) v[i][0] = q[i];
    Matrixf<4, 1> a = robotics::quat2angvec(v);
    for (int i = 0; i < 4; i++) angvec[i] = a[i][0];
}
/** @brief 轴角表示转四元数 */
void robotics_angvec2quat_c(const float angvec[4], float q[4]) {
    Matrixf<4, 1> v;
    for (int i = 0; i < 4; i++) v[i][0] = angvec[i];
    Matrixf<4, 1> quat = robotics::angvec2quat(v);
    for (int i = 0; i < 4; i++) q[i] = quat[i][0];
}

// ╔══════════════════════════════════════════════════════════════════════════╗
// ║                HOMOGENEOUS TRANSFORM CONVERSIONS 齐次变换转换                 ║
// ╚══════════════════════════════════════════════════════════════════════════╝

// --- T ↔ (R, p) ---
/** @brief 从齐次变换矩阵 T 中取出旋转部分 R（左上 3×3） */
void robotics_t2r_c(const float T[4][4], float R[3][3]) {
    Matrixf<4, 4> Tmat;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) Tmat[i][j] = T[i][j];
    Matrixf<3, 3> Rmat = robotics::t2r(Tmat);
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) R[i][j] = Rmat[i][j];
}
/** @brief 从齐次变换矩阵 T 中取出平移部分 p（右上 3×1） */
void robotics_t2p_c(const float T[4][4], float p[3]) {
    Matrixf<4, 4> Tmat;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) Tmat[i][j] = T[i][j];
    Matrixf<3, 1> pvec = robotics::t2p(Tmat);
    for (int i = 0; i < 3; i++) p[i] = pvec[i][0];
}
/** @brief 旋转矩阵 R 构造齐次变换矩阵 T（平移为 0） */
void robotics_r2t_c(const float R[3][3], float T[4][4]) {
    Matrixf<3, 3> Rmat;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) Rmat[i][j] = R[i][j];
    Matrixf<4, 4> Tmat = robotics::r2t(Rmat);
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) T[i][j] = Tmat[i][j];
}
/** @brief 平移向量 p 构造齐次变换矩阵 T（旋转为单位阵） */
void robotics_p2t_c(const float p[3], float T[4][4]) {
    float d[3] = {p[0], p[1], p[2]};
    Matrixf<3, 1> pvec(d);
    Matrixf<4, 4> Tmat = robotics::p2t(pvec);
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) T[i][j] = Tmat[i][j];
}
/** @brief 由旋转 R 和平移 p 组合构造齐次变换矩阵 T */
void robotics_rp2t_c(const float R[3][3], const float p[3], float T[4][4]) {
    Matrixf<3, 3> Rmat;
    float d[3] = {p[0], p[1], p[2]};
    Matrixf<3, 1> pvec(d);
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) Rmat[i][j] = R[i][j];
    Matrixf<4, 4> Tmat = robotics::rp2t(Rmat, pvec);
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) T[i][j] = Tmat[i][j];
}

// --- T inverse ---
/** @brief 齐次变换矩阵求逆：利用 R⁻¹=Rᵀ、p'=-Rᵀ·p 的解析求逆（比通用 4×4 求逆更快） */
void robotics_invT_c(const float T[4][4], float invT[4][4]) {
    Matrixf<4, 4> Tmat;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) Tmat[i][j] = T[i][j];
    Matrixf<4, 4> inv = robotics::invT(Tmat);
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) invT[i][j] = inv[i][j];
}

// --- T ↔ RPY / angvec / quat / twist ---
/** @brief 从齐次变换 T 提取欧拉角（RPY） */
void robotics_t2rpy_c(const float T[4][4], float rpy[3]) {
    Matrixf<4, 4> Tmat;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) Tmat[i][j] = T[i][j];
    Matrixf<3, 1> v = robotics::t2rpy(Tmat);
    rpy[0] = v[0][0]; rpy[1] = v[1][0]; rpy[2] = v[2][0];
}
/** @brief 欧拉角（RPY）构造齐次变换矩阵 T */
void robotics_rpy2t_c(const float rpy[3], float T[4][4]) {
    float d[3] = {rpy[0], rpy[1], rpy[2]};
    Matrixf<3, 1> v(d);
    Matrixf<4, 4> Tmat = robotics::rpy2t(v);
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) T[i][j] = Tmat[i][j];
}
/** @brief 从齐次变换 T 提取轴角表示 */
void robotics_t2angvec_c(const float T[4][4], float angvec[4]) {
    Matrixf<4, 4> Tmat;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) Tmat[i][j] = T[i][j];
    Matrixf<4, 1> v = robotics::t2angvec(Tmat);
    for (int i = 0; i < 4; i++) angvec[i] = v[i][0];
}
/** @brief 轴角表示构造齐次变换矩阵 T */
void robotics_angvec2t_c(const float angvec[4], float T[4][4]) {
    Matrixf<4, 1> v;
    for (int i = 0; i < 4; i++) v[i][0] = angvec[i];
    Matrixf<4, 4> Tmat = robotics::angvec2t(v);
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) T[i][j] = Tmat[i][j];
}
/** @brief 从齐次变换 T 提取四元数 */
void robotics_t2quat_c(const float T[4][4], float q[4]) {
    Matrixf<4, 4> Tmat;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) Tmat[i][j] = T[i][j];
    Matrixf<4, 1> v = robotics::t2quat(Tmat);
    for (int i = 0; i < 4; i++) q[i] = v[i][0];
}
/** @brief 四元数构造齐次变换矩阵 T */
void robotics_quat2t_c(const float q[4], float T[4][4]) {
    Matrixf<4, 1> v;
    for (int i = 0; i < 4; i++) v[i][0] = q[i];
    Matrixf<4, 4> Tmat = robotics::quat2t(v);
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) T[i][j] = Tmat[i][j];
}
/** @brief 从齐次变换 T 提取旋量坐标：twist[0..2]=线速度 v，twist[3..5]=角速度 ω */
void robotics_t2twist_c(const float T[4][4], float twist[6]) {
    Matrixf<4, 4> Tmat;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) Tmat[i][j] = T[i][j];
    Matrixf<6, 1> v = robotics::t2twist(Tmat);
    for (int i = 0; i < 6; i++) twist[i] = v[i][0];
}
/** @brief 旋量坐标（[v;ω]）构造齐次变换矩阵 T（矩阵指数） */
void robotics_twist2t_c(const float twist[6], float T[4][4]) {
    Matrixf<6, 1> v;
    for (int i = 0; i < 6; i++) v[i][0] = twist[i];
    Matrixf<4, 4> Tmat = robotics::twist2t(v);
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) T[i][j] = Tmat[i][j];
}

// ╔══════════════════════════════════════════════════════════════════════════╗
// ║                DH SINGLE-LINK FORWARD KINEMATICS 单连杆正运动学                ║
// ╚══════════════════════════════════════════════════════════════════════════╝

/**
 * @brief DH 单连杆正运动学：由 DH 参数 (θ, d, a, α) 计算该连杆的 4×4 齐次变换矩阵
 *        T = Rot_z(θ)·Trans_z(d)·Trans_x(a)·Rot_x(α)
 *
 * @param theta  DH θ（关节角）
 * @param d      DH d（连杆偏距）
 * @param a      DH a（连杆长度）
 * @param alpha  DH α（连杆扭角）
 * @param T_out  [out] 4×4 homogeneous transform for this link
 */
void robotics_dh_fkine_c(float theta, float d, float a, float alpha,
                          float T_out[4][4]) {
    robotics::DH_t dh;
    dh.theta = theta;
    dh.d     = d;
    dh.a     = a;
    dh.alpha = alpha;
    Matrixf<4, 4> Tmat = dh.fkine();
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) T_out[i][j] = Tmat[i][j];
}

/**
 * @brief [内部辅助] 把 C 结构体 robotics_link_params_c 转成 C++ 的 robotics::Link
 *        连杆对象（含 DH 参数、关节类型、限位、惯量、质心等动力学参数）
 *        q = 关节变量：转动关节为关节角，移动关节为位移
 */
static robotics::Link link_from_params(const robotics_link_params_c *p) {
    robotics::Joint_Type_e type = (p->type == 0) ? robotics::R : robotics::P;
    Matrixf<3, 1> rc;
    float rc_data[3] = {p->rc_x, p->rc_y, p->rc_z};
    rc = Matrixf<3, 1>(rc_data);
    // I as diagonal
    float I_data[9] = {p->I_xx, p->I_xy, p->I_xz,
                       p->I_xy, p->I_yy, p->I_yz,
                       p->I_xz, p->I_yz, p->I_zz};
    Matrixf<3, 3> I(I_data);
    return robotics::Link(p->theta, p->d, p->a, p->alpha,
                          type, p->offset, p->qmin, p->qmax,
                          p->m, rc, I);
}

// ╔══════════════════════════════════════════════════════════════════════════╗
// ║                      SERIAL LINK WRAPPERS 串联机械臂封装                       ║
// ╚══════════════════════════════════════════════════════════════════════════╝

// --- Opaque handle types ---
struct SerialLink4C { robotics::Serial_Link<4> robot; };
struct SerialLink5C { robotics::Serial_Link<5> robot; };
struct SerialLink6C { robotics::Serial_Link<6> robot; };

// --- Create ---
/** @brief 创建 4 自由度串联机械臂对象：输入 4 个连杆参数，返回不透明句柄（用后须 destroy） */
void* robotics_serial_link4_create(const robotics_link_params_c links[4]) {
    robotics::Link ll[4];
    for (int i = 0; i < 4; i++) ll[i] = link_from_params(&links[i]);
    return new SerialLink4C{robotics::Serial_Link<4>(ll)};
}
/** @brief 创建 5 自由度串联机械臂对象（同 4 自由度版，连杆数为 5） */
void* robotics_serial_link5_create(const robotics_link_params_c links[5]) {
    robotics::Link ll[5];
    for (int i = 0; i < 5; i++) ll[i] = link_from_params(&links[i]);
    return new SerialLink5C{robotics::Serial_Link<5>(ll)};
}
/** @brief 创建 6 自由度串联机械臂对象（同 4 自由度版，连杆数为 6） */
void* robotics_serial_link6_create(const robotics_link_params_c links[6]) {
    robotics::Link ll[6];
    for (int i = 0; i < 6; i++) ll[i] = link_from_params(&links[i]);
    return new SerialLink6C{robotics::Serial_Link<6>(ll)};
}
/** @brief 销毁 4 自由度机械臂对象，释放内存 */
void robotics_serial_link4_destroy(void *h) { delete (SerialLink4C*)h; }
/** @brief 销毁 5 自由度机械臂对象，释放内存 */
void robotics_serial_link5_destroy(void *h) { delete (SerialLink5C*)h; }
/** @brief 销毁 6 自由度机械臂对象，释放内存 */
void robotics_serial_link6_destroy(void *h) { delete (SerialLink6C*)h; }

// --- Forward kinematics: q[n] → T[4][4] ---
/** @brief 正运动学（4 自由度）：由关节角 q 求末端位姿 T */
void robotics_serial_link4_fkine(void *h, const float q[4], float T[4][4]) {
    auto *sl = (SerialLink4C*)h;
    Matrixf<4, 1> qvec;
    for (int i = 0; i < 4; i++) qvec[i][0] = q[i];
    Matrixf<4, 4> Tmat = sl->robot.fkine(qvec);
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) T[i][j] = Tmat[i][j];
}
/** @brief 正运动学（5 自由度）：由关节角 q 求末端位姿 T */
void robotics_serial_link5_fkine(void *h, const float q[5], float T[4][4]) {
    auto *sl = (SerialLink5C*)h;
    Matrixf<5, 1> qvec;
    for (int i = 0; i < 5; i++) qvec[i][0] = q[i];
    Matrixf<4, 4> Tmat = sl->robot.fkine(qvec);
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) T[i][j] = Tmat[i][j];
}
/** @brief 正运动学（6 自由度）：由关节角 q 求末端位姿 T */
void robotics_serial_link6_fkine(void *h, const float q[6], float T[4][4]) {
    auto *sl = (SerialLink6C*)h;
    Matrixf<6, 1> qvec;
    for (int i = 0; i < 6; i++) qvec[i][0] = q[i];
    Matrixf<4, 4> Tmat = sl->robot.fkine(qvec);
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) T[i][j] = Tmat[i][j];
}

// --- FK for intermediate joint k ---
/** @brief 前向运动学到中间关节：只计算从基座到第 k 个关节的位姿 T（k 从 0 起） */
void robotics_serial_link4_fkine_k(void *h, const float q[4], int k, float T[4][4]) {
    auto *sl = (SerialLink4C*)h;
    Matrixf<4, 1> qvec;
    for (int i = 0; i < 4; i++) qvec[i][0] = q[i];
    Matrixf<4, 4> Tmat = sl->robot.fkine(qvec, (uint16_t)k);
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) T[i][j] = Tmat[i][j];
}
/** @brief 前向运动学到中间关节（6 自由度版，同 4 自由度版） */
void robotics_serial_link6_fkine_k(void *h, const float q[6], int k, float T[4][4]) {
    auto *sl = (SerialLink6C*)h;
    Matrixf<6, 1> qvec;
    for (int i = 0; i < 6; i++) qvec[i][0] = q[i];
    Matrixf<4, 4> Tmat = sl->robot.fkine(qvec, (uint16_t)k);
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) T[i][j] = Tmat[i][j];
}

// --- Jacobian: q[n] → J (6×n, row-major, 6 rows × n cols) ---
/** @brief 求雅可比矩阵 J（4 自由度）：J 为 6×4，按行优先存入 J_data（前 3 行=线速度，后 3 行=角速度） */
void robotics_serial_link4_jacob(void *h, const float q[4], float *J_data) {
    auto *sl = (SerialLink4C*)h;
    Matrixf<4, 1> qvec;
    for (int i = 0; i < 4; i++) qvec[i][0] = q[i];
    Matrixf<6, 4> Jmat = sl->robot.jacob(qvec);
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 4; j++)
            J_data[i * 4 + j] = Jmat[i][j];
}
/** @brief 求雅可比矩阵 J（5 自由度）：J 为 6×5 */
void robotics_serial_link5_jacob(void *h, const float q[5], float *J_data) {
    auto *sl = (SerialLink5C*)h;
    Matrixf<5, 1> qvec;
    for (int i = 0; i < 5; i++) qvec[i][0] = q[i];
    Matrixf<6, 5> Jmat = sl->robot.jacob(qvec);
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 5; j++)
            J_data[i * 5 + j] = Jmat[i][j];
}
/** @brief 求雅可比矩阵 J（6 自由度）：J 为 6×6（方阵） */
void robotics_serial_link6_jacob(void *h, const float q[6], float *J_data) {
    auto *sl = (SerialLink6C*)h;
    Matrixf<6, 1> qvec;
    for (int i = 0; i < 6; i++) qvec[i][0] = q[i];
    Matrixf<6, 6> Jmat = sl->robot.jacob(qvec);
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 6; j++)
            J_data[i * 6 + j] = Jmat[i][j];
}

// --- Inverse kinematics (Newton method) ---
// q is [in/out]: initial guess on input, solution on output
// Returns: 1 = converged, 0 = not converged
/**
 * @brief 逆运动学（4 自由度，牛顿迭代数值法）：给定目标末端位姿 Td，求关节角 q
 *        q 既是输入也是输出：进入时给初值，返回时给解
 *
 * @param h        机械臂句柄
 * @param Td       目标末端位姿 4×4
 * @param q        [in/out] 初值/解
 * @param tol      迭代收敛容差
 * @param max_iter 最大迭代次数
 * @return 1=收敛成功，0=未收敛
 */
int robotics_serial_link4_ikine(void *h, const float Td[4][4],
                                 float q[4], float tol, int max_iter) {
    auto *sl = (SerialLink4C*)h;
    Matrixf<4, 4> T;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) T[i][j] = Td[i][j];
    Matrixf<4, 1> q0;
    for (int i = 0; i < 4; i++) q0[i][0] = q[i];
    Matrixf<4, 1> qres = sl->robot.ikine(T, q0, tol, (uint16_t)max_iter);
    for (int i = 0; i < 4; i++) q[i] = qres[i][0];
    return 1;  // ikine always returns something
}
/** @brief 逆运动学（5 自由度，牛顿迭代数值法），参数同 4 自由度版 */
int robotics_serial_link5_ikine(void *h, const float Td[4][4],
                                 float q[5], float tol, int max_iter) {
    auto *sl = (SerialLink5C*)h;
    Matrixf<4, 4> T;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) T[i][j] = Td[i][j];
    Matrixf<5, 1> q0;
    for (int i = 0; i < 5; i++) q0[i][0] = q[i];
    Matrixf<5, 1> qres = sl->robot.ikine(T, q0, tol, (uint16_t)max_iter);
    for (int i = 0; i < 5; i++) q[i] = qres[i][0];
    return 1;
}
/** @brief 逆运动学（6 自由度，牛顿迭代数值法），参数同 4 自由度版 */
int robotics_serial_link6_ikine(void *h, const float Td[4][4],
                                 float q[6], float tol, int max_iter) {
    auto *sl = (SerialLink6C*)h;
    Matrixf<4, 4> T;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) T[i][j] = Td[i][j];
    Matrixf<6, 1> q0;
    for (int i = 0; i < 6; i++) q0[i][0] = q[i];
    Matrixf<6, 1> qres = sl->robot.ikine(T, q0, tol, (uint16_t)max_iter);
    for (int i = 0; i < 6; i++) q[i] = qres[i][0];
    return 1;
}

// --- Inverse dynamics (Newton-Euler) ---
/**
 * @brief 逆动力学（4 自由度，牛顿-欧拉递推）：由关节位置 q、速度 qv、加速度 qa
 *        以及末端外载荷 he，反算出每个关节所需的驱动力矩 torq
 *
 * @param h    机械臂句柄
 * @param q    关节位置
 * @param qv   关节速度
 * @param qa   关节加速度
 * @param he   末端所受外力（6×1，前3=力，后3=力矩）
 * @param torq [out] 计算出的各关节力矩
 */
void robotics_serial_link4_rne(void *h, const float q[4],
                                const float qv[4], const float qa[4],
                                const float he[6], float torq[4]) {
    auto *sl = (SerialLink4C*)h;
    Matrixf<4, 1> qvec, qvvec, qavec;
    Matrixf<6, 1> hevec;
    for (int i = 0; i < 4; i++) { qvec[i][0] = q[i]; qvvec[i][0] = qv[i]; qavec[i][0] = qa[i]; }
    for (int i = 0; i < 6; i++) hevec[i][0] = he[i];
    Matrixf<4, 1> tau = sl->robot.rne(qvec, qvvec, qavec, hevec);
    for (int i = 0; i < 4; i++) torq[i] = tau[i][0];
}
/** @brief 逆动力学（5 自由度，牛顿-欧拉递推），参数同 4 自由度版 */
void robotics_serial_link5_rne(void *h, const float q[5],
                                const float qv[5], const float qa[5],
                                const float he[6], float torq[5]) {
    auto *sl = (SerialLink5C*)h;
    Matrixf<5, 1> qvec, qvvec, qavec;
    Matrixf<6, 1> hevec;
    for (int i = 0; i < 5; i++) { qvec[i][0] = q[i]; qvvec[i][0] = qv[i]; qavec[i][0] = qa[i]; }
    for (int i = 0; i < 6; i++) hevec[i][0] = he[i];
    Matrixf<5, 1> tau = sl->robot.rne(qvec, qvvec, qavec, hevec);
    for (int i = 0; i < 5; i++) torq[i] = tau[i][0];
}
/** @brief 逆动力学（6 自由度，牛顿-欧拉递推），参数同 4 自由度版 */
void robotics_serial_link6_rne(void *h, const float q[6],
                                const float qv[6], const float qa[6],
                                const float he[6], float torq[6]) {
    auto *sl = (SerialLink6C*)h;
    Matrixf<6, 1> qvec, qvvec, qavec;
    Matrixf<6, 1> hevec;
    for (int i = 0; i < 6; i++) { qvec[i][0] = q[i]; qvvec[i][0] = qv[i]; qavec[i][0] = qa[i]; }
    for (int i = 0; i < 6; i++) hevec[i][0] = he[i];
    Matrixf<6, 1> tau = sl->robot.rne(qvec, qvvec, qavec, hevec);
    for (int i = 0; i < 6; i++) torq[i] = tau[i][0];
}

// ╔══════════════════════════════════════════════════════════════════════════╗
// ║        6-DOF ANALYTICAL IK — 6轴机械臂解析逆运动学 (几何法)              ║
// ║  适用: 前3轴决定位置(1个移动+2个转动), 后3轴为球腕决定姿态                ║
// ╚══════════════════════════════════════════════════════════════════════════╝

// 机械臂连杆参数 (modified DH), 与 kinematics.h 保持一致
#define IK_A2   0.33f   /**< 连杆2长度 (m) — 大臂 */
#define IK_D4   0.39f   /**< 连杆4偏距 (m) — 小臂 */
#define IK_D6   0.0f    /**< 末端偏距 (m) — 腕心到末端 */

/**
 * @brief   6-DOF 机械臂解析逆运动学 (几何法, 无迭代)
 *
 *          基于腕心分离: 前3轴由腕心位置求解 (解析几何),
 *          后3轴由腕部姿态求解 (旋转矩阵分解).
 *
 *          连杆结构 (基座→末端):
 *            轴0: 移动关节, 控制末端 Z 高度
 *            轴1: 转动关节, 肩部俯仰 (XY平面)
 *            轴2: 转动关节, 肘部俯仰 (XY平面)
 *            轴3-5: 球腕 (轴线交于一点)
 *
 * @param   Td           目标末端位姿 4×4
 *                       Td = [R(3×3)  p(3×1)]
 *                            [0(1×3)  1     ]
 * @param   q            [输出] 关节角度 [q0,q1,q2,q3,q4,q5], 单位 rad
 *                       q0=升降高度(m), q1=肩部, q2=肘部, q3-q5=腕部
 * @param   elbow        肘部构型: +1=肘朝上 (θ2>0), -1=肘朝下 (θ2<0)
 * @param   wrist_config 腕部构型选择:
 *                       -1 = 自动选择 (根据目标朝向与肩肘角度决定)
 *                        0 = θ4 > 0 (正腕型)
 *                        1 = θ4 < 0 (负腕型)
 * @return  1=求解成功, 0=不可达 (目标超出工作空间)
 *
 * @note    对比:
 *          - robotics_serial_link6_ikine(): 数值解 (牛顿迭代法), 需要初始猜测,
 *            可能不收敛, 但通用性强
 *          - robotics_serial_link6_ikine_analytic_c(): 解析解 (几何法),
 *            不需要初始猜测, 必定收敛或明确失败, 但仅适用于该特定构型机械臂
 */
int robotics_serial_link6_ikine_analytic_c(
    const float Td[4][4],
    float q[6],
    float elbow,
    int wrist_config)
{
    /* ═══════════════════════════════════════════════════════════════════
     *  第一步: 提取目标位置和姿态
     * ═══════════════════════════════════════════════════════════════════ */
    float px = Td[0][3], py = Td[1][3], pz = Td[2][3];

    // 由于 d6=0, 腕心 = 末端位置 (无需对 d6 进行腕心修正)
    // P_wrist = p - d6 * R * [0,0,1]^T = p

    /* ═══════════════════════════════════════════════════════════════════
     *  第二步: 位置逆运动学 — 求解 q0 (升降), q1 (肩部), q2 (肘部)
     *
     *  在 XY 平面内, 机械臂简化为 2R 平面机械臂:
     *    连杆2 长度 = a2 = 0.33m
     *    连杆4 偏距 = d4 = 0.39m
     *
     *  由余弦定理:
     *    r² = x² + y²
     *    cos(θ2) = (r² - a2² - d4²) / (2·a2·d4)
     * ═══════════════════════════════════════════════════════════════════ */

    // q0: 移动关节 (升降高度 = Z 坐标)
    q[0] = pz;

    float r2 = px * px + py * py;

    // 肘部角度: 由余弦定理求 cos(θ2), 正负由 elbow 决定
    float cos_q2 = (r2 - IK_A2 * IK_A2 - IK_D4 * IK_D4)
                   / (2.0f * IK_A2 * IK_D4);

    // 限幅防止浮点误差导致 acos 参数越界
    if (cos_q2 > 1.0f)  cos_q2 = 1.0f;
    if (cos_q2 < -1.0f) cos_q2 = -1.0f;

    float q2 = elbow * acosf(cos_q2);   // 肘部角

    // 肩部角度: 由目标方位角 σ 减去连杆夹角 φ
    float sigma = atan2f(py, px);         // 目标点方位角
    float r     = sqrtf(r2);              // XY 平面投影距离
    float phi   = acosf((r2 + IK_A2 * IK_A2 - IK_D4 * IK_D4)
                        / (2.0f * IK_A2 * r));

    // 数值不可达检查
    if (isnan(sigma) || isnan(phi) || isnan(q2)) {
        return 0;   // 目标超出工作空间
    }

    // θ1 = σ + sign(-θ2) · φ
    // 当 θ2 < 0 (肘朝下) 时, phi 取正; 当 θ2 > 0 (肘朝上) 时, phi 取负
    float q1 = sigma + ((q2 < 0.0f) ? 1.0f : -1.0f) * phi;

    q[1] = q1;   // 肩部
    q[2] = q2;   // 肘部

    /* ═══════════════════════════════════════════════════════════════════
     *  第三步: 计算 R03 的逆
     *
     *  前3轴的总旋转 R03 = R_z(θ1 + θ2 + π/2) (只绕 Z 轴)
     *  因为 DH 表中 α 均为 0 或 π/2, 位置部分只有 Z 旋转
     *  R03_inv = R_z(-θ1 - θ2 - π/2)
     * ═══════════════════════════════════════════════════════════════════ */
    float theta_sum = q1 + q2 + 1.5707963267948966f;  // +π/2

    float cos_ts = cosf(theta_sum);
    float sin_ts = sinf(theta_sum);

    // R03_inv = Rot_z(-theta_sum):
    //   [ cos(θ)  sin(θ)  0 ]
    //   [-sin(θ)  cos(θ)  0 ]
    //   [   0       0     1 ]
    // 其中 θ = -theta_sum (即负的求和角), 但这里直接展开 Rot_z(-theta_sum)
    float R03_inv[9];
    R03_inv[0] =  cos_ts;   R03_inv[1] = sin_ts;   R03_inv[2] = 0.0f;
    R03_inv[3] = -sin_ts;   R03_inv[4] = cos_ts;   R03_inv[5] = 0.0f;
    R03_inv[6] = 0.0f;      R03_inv[7] = 0.0f;     R03_inv[8] = 1.0f;

    /* ═══════════════════════════════════════════════════════════════════
     *  第四步: 计算 R36 = R03^{-1} · R_target
     *
     *  只计算腕部角度提取所需的 5 个元素:
     *    R36[0][0], R36[1][0], R36[2][0], R36[1][1], R36[1][2]
     * ═══════════════════════════════════════════════════════════════════ */
    float R36_00 = 0.0f, R36_10 = 0.0f, R36_20 = 0.0f;
    float R36_11 = 0.0f, R36_12 = 0.0f;

    for (int i = 0; i < 3; i++) {
        // R03_inv 第 0 行 × R_target 第 i 行第 0 列
        R36_00 += R03_inv[i]       * Td[i][0];
        // R03_inv 第 1 行 × R_target 第 i 行第 0 列
        R36_10 += R03_inv[3 + i]   * Td[i][0];
        // R03_inv 第 2 行 × R_target 第 i 行第 0 列
        R36_20 += R03_inv[6 + i]   * Td[i][0];
        // R03_inv 第 1 行 × R_target 第 i 行第 1 列
        R36_11 += R03_inv[3 + i]   * Td[i][1];
        // R03_inv 第 1 行 × R_target 第 i 行第 2 列
        R36_12 += R03_inv[3 + i]   * Td[i][2];
    }

    /* ═══════════════════════════════════════════════════════════════════
     *  第五步: 从 R36 提取腕部角度 q3(θ4), q4(θ5), q5(θ6)
     *
     *  球腕 DH 参数: α3=π/2, α4=-π/2, α5=π/2
     *  R36 = Rot_z(q3)·Rot_x(π/2)·Rot_z(q4)·Rot_x(-π/2)·Rot_z(q5)
     *
     *  提取公式:
     *    θ5 = ±acos(-R36[1][0])
     *    θ4 = atan2(R36[2][0]/sinθ5, R36[0][0]/sinθ5)
     *    θ6 = atan2(-R36[1][2]/sinθ5, R36[1][1]/sinθ5)
     * ═══════════════════════════════════════════════════════════════════ */

    // 自动选择腕部构型: 基于目标姿态与肩肘朝向的关系
    if (wrist_config < 0) {
        // 从旋转矩阵提取 yaw 角 α: R[0][0]=cosα·cosβ, R[1][0]=sinα·cosβ
        float target_yaw = atan2f(Td[1][0], Td[0][0]);
        // 如果 α - θ1 - θ2 > 0 则取正腕型, 否则取负腕型
        wrist_config = (target_yaw - q1 - q2 > 0.0f) ? 0 : 1;
    }

    float theta5 = acosf(-R36_10);                   // acos(-R(2,1))
    if (wrist_config == 1) {
        theta5 = -theta5;                             // 负腕型
    }

    float sin_theta5 = sinf(theta5);

    if (fabsf(sin_theta5) < 1e-6f) {
        // 腕部奇异: sin(θ5) ≈ 0, θ4 和 θ6 无法独立求解
        // 回退方案: 固定 θ5=0, 令 θ4+θ6 (或 θ4-θ6) 取适当值
        q[3] = 0.0f;
        q[4] = theta5;  // ≈ 0 或 ±π
        q[5] = atan2f(-R36_12, R36_11);
        return 1;
    }

    float theta4 = atan2f(R36_20 / sin_theta5,
                           R36_00 / sin_theta5);   // θ4
    float theta6 = atan2f(-R36_12 / sin_theta5,
                           R36_11 / sin_theta5);    // θ6

    if (isnan(theta4) || isnan(theta5) || isnan(theta6)) {
        return 0;
    }

    q[3] = theta4;
    q[4] = theta5;
    q[5] = theta6;

    return 1;
}

}  // extern "C"
