/**
 * @brief  Matrix_and_Robotics_on_STM32 的 C 语言封装层
 *
 *  用法:
 *    1. #include "robotics_wrapper.h"
 *    2. 直接调用下面任意函数
 *    3. 机械臂用: create → fkine/jacob/ikine/rne → destroy
 *
 *  约定:
 *    - 所有角度 / 欧拉角: 弧度 (rad)
 *    - 四元数: [q0,q1,q2,q3] = [cos(θ/2), rx·sin(θ/2), ry·sin(θ/2), rz·sin(θ/2)]
 *    - RPY (欧拉角 ZYX): [yaw, pitch, roll]
 *    - 齐次变换矩阵 T: 4×4, T = [R(3×3), p(3×1); 0(1×3), 1]
 *    - angvec (角度轴): [rx, ry, rz, θ], 单位旋转轴 + 转角
 *    - twist: [vx, vy, vz, ωx, ωy, ωz], 平移速度 + 旋转速度
 */
#ifndef ROBOTICS_WRAPPER_H
#define ROBOTICS_WRAPPER_H

#ifdef __cplusplus
extern "C"
{
#endif

    // ─── 前向声明（内部使用，外部不可见） ──────────────────────────────────
    struct SerialLink4C;
    struct SerialLink5C;
    struct SerialLink6C;

    // ╔══════════════════════════════════════════════════════════════════════════╗
    // ║                      LINK PARAMETERS — 连杆参数结构体                    ║
    // ╚══════════════════════════════════════════════════════════════════════════╝

    /** 关节类型: 转动关节 / 移动关节 */
    typedef enum
    {
        JOINT_REVOLUTE = 0,
        JOINT_PRISMATIC = 1
    } joint_type_e;

    /**
     * @brief 单个连杆的 DH 参数 + 动力学参数
     *
     * @note 惯性张量 I 是对称矩阵，只存 6 个独立分量:
     *         [ I_xx  I_xy  I_xz ]
     *     I = [ I_xy  I_yy  I_yz ]
     *         [ I_xz  I_yz  I_zz ]
     */
    typedef struct
    {
        // ── 标准DH 参数 ──
        float theta; /**< 关节角 (rad)，转动关节会被 q+offset 覆盖 */
        float d;     /**< 连杆偏距 (m) */
        float a;     /**< 连杆长度 (m) */
        float alpha; /**< 连杆扭转角 (rad) */

        // ── 关节属性 ──
        joint_type_e type; /**< 关节类型: 0=转动, 1=移动 */
        float offset;      /**< 关节零位偏移量 */
        float qmin;        /**< 关节下极限 (qmin>=qmax 表示不限位) */
        float qmax;        /**< 关节上极限 */

        // ── 动力学参数 ──
        float m;                /**< 连杆质量 (kg) */
        float rc_x, rc_y, rc_z; /**< 质心在连杆坐标系中的坐标 (m) */
        float I_xx, I_xy, I_xz; /**< 惯性张量上三角 (kg·m²) */
        float I_yy, I_yz;       /**< 惯性张量 (填法见上方矩阵) */
        float I_zz;             /**< 惯性张量 */
    } robotics_link_params_c;

    // ╔══════════════════════════════════════════════════════════════════════════╗
    // ║                    MATH UTILS — 数学工具函数                            ║
    // ╚══════════════════════════════════════════════════════════════════════════╝

    /** 限幅: val 限制在 [min, max] 区间内。min>max 时原样返回 */
    float math_limit_c(float val, float min, float max);

    /** 下限幅: val 小于 min 时返回 min，否则原样返回 */
    float math_limitMin_c(float val, float min);

    /** 上限幅: val 大于 max 时返回 max，否则原样返回 */
    float math_limitMax_c(float val, float max);

    /** 角度循环限幅: 将 val 折叠到 [min, max) 区间，例如让角度保持在 [-π, π) */
    float math_loopLimit_c(float val, float min, float max);

    /** 符号函数: val>0 返回 1, val<0 返回 -1, val==0 返回 0 */
    float math_sign_c(float val);

    // ╔══════════════════════════════════════════════════════════════════════════╗
    // ║                  VECTOR3 — 三维向量运算                                 ║
    // ╚══════════════════════════════════════════════════════════════════════════╝

    /**
     * @brief hat map: 将 3×1 向量映射为 3×3 反对称矩阵
     * @param  v    输入向量 [x, y, z]
     * @param  hat  输出的 3×3 反对称矩阵:
     *              [ 0  -z   y ]
     *              [ z   0  -x ]
     *              [-y   x   0 ]
     * @note  常用于叉积的矩阵形式: v×w = hat(v)·w
     */
    void vector3_hat_c(const float v[3], float hat[3][3]);

    /**
     * @brief 三维向量叉积: result = v1 × v2
     * @param v1     向量 1
     * @param v2     向量 2
     * @param result 叉积结果
     */
    void vector3_cross_c(const float v1[3], const float v2[3], float result[3]);

    // ╔══════════════════════════════════════════════════════════════════════════╗
    // ║             MATRIX FACTORY — 特殊矩阵生成                               ║
    // ╚══════════════════════════════════════════════════════════════════════════╝

    /** 生成 3×3 单位阵（对角线全 1） */
    void matrix_eye3_c(float dst[3][3]);

    /** 生成 3×3 全零阵 */
    void matrix_zeros3_c(float dst[3][3]);

    /** 生成 3×3 全 1 阵 */
    void matrix_ones3_c(float dst[3][3]);

    /** 生成 4×4 单位阵 */
    void matrix_eye4_c(float dst[4][4]);

    /** 生成 4×4 全零阵 */
    void matrix_zeros4_c(float dst[4][4]);

    /** 生成 6×6 单位阵 */
    void matrix_eye6_c(float dst[6][6]);

    /** 生成 6×6 全零阵 */
    void matrix_zeros6_c(float dst[6][6]);

    // ╔══════════════════════════════════════════════════════════════════════════╗
    // ║            MATRIX OPS — 3×3 / 3×1 矩阵运算                             ║
    // ╚══════════════════════════════════════════════════════════════════════════╝

    /** 3×3 矩阵乘法: C = A × B */
    void matrix_mul3x3_c(const float A[3][3], const float B[3][3], float C[3][3]);

    /** 3×3 矩阵乘 3×1 向量: c = A × b */
    void matrix_mul3x3_3x1_c(const float A[3][3], const float b[3], float c[3]);

    /** 3×3 矩阵转置: dst = src^T */
    void matrix_trans3_c(const float src[3][3], float dst[3][3]);

    /** 3×3 矩阵求逆 (高斯消元法): dst = src^{-1}。成功返回 0，奇异矩阵返回非 0 */
    int matrix_inv3_c(const float src[3][3], float dst[3][3]);

    /** 3×3 矩阵的迹 (对角线元素之和) */
    float matrix_trace3_c(const float src[3][3]);

    /** 3×1 向量的欧几里得范数 (长度)，等于 sqrt(v[0]²+v[1]²+v[2]²) */
    float matrix_norm3x1_c(const float v[3]);

    // ╔══════════════════════════════════════════════════════════════════════════╗
    // ║            MATRIX OPS — 4×4 / 4×1 矩阵运算                             ║
    // ╚══════════════════════════════════════════════════════════════════════════╝

    /** 4×4 矩阵乘法: C = A × B (常用于齐次变换矩阵连乘) */
    void matrix_mul4x4_c(const float A[4][4], const float B[4][4], float C[4][4]);

    /** 4×4 矩阵乘 4×1 向量: c = A × b (齐次变换作用于点) */
    void matrix_mul4x4_4x1_c(const float A[4][4], const float b[4], float c[4]);

    /** 4×4 矩阵转置 */
    void matrix_trans4_c(const float src[4][4], float dst[4][4]);

    /** 4×4 矩阵求逆。成功返回 0，奇异矩阵返回非 0 */
    int matrix_inv4_c(const float src[4][4], float dst[4][4]);

    // ╔══════════════════════════════════════════════════════════════════════════╗
    // ║            MATRIX OPS — 6×6 / 6×1 矩阵运算                             ║
    // ╚══════════════════════════════════════════════════════════════════════════╝

    /** 6×6 矩阵乘法 */
    void matrix_mul6x6_c(const float A[6][6], const float B[6][6], float C[6][6]);

    /** 6×6 矩阵乘 6×1 向量 */
    void matrix_mul6x6_6x1_c(const float A[6][6], const float b[6], float c[6]);

    /** 6×6 矩阵转置 */
    void matrix_trans6_c(const float src[6][6], float dst[6][6]);

    /** 6×6 矩阵求逆。成功返回 0，奇异矩阵返回非 0 */
    int matrix_inv6_c(const float src[6][6], float dst[6][6]);

    // ╔══════════════════════════════════════════════════════════════════════════╗
    // ║     Jacobian × joint_vel — 雅可比乘关节速度辅助函数                     ║
    // ╚══════════════════════════════════════════════════════════════════════════╝

    /**
     * @brief 雅可比矩阵乘关节速度: result[6] = J(6×N) × q(N)
     * @param J_data   雅可比矩阵，行优先存储 (6 行 × ncols 列)
     * @param q_data   关节速度 / 关节位移 (长度 = ncols)
     * @param ncols    关节数量 N
     * @param result   输出 6×1 向量 [末端速度; 末端角速度]
     */
    void matrix_mul6xn_nx1_c(const float *J_data, const float *q_data,
                             int ncols, float result[6]);

    // ╔══════════════════════════════════════════════════════════════════════════╗
    // ║       ROTATION CONVERSIONS — 旋转表示之间的 8 组相互转换 (16 个)         ║
    // ║       覆盖: R (旋转矩阵) / RPY (欧拉角) / quat (四元数) / angvec (角度轴) ║
    // ╚══════════════════════════════════════════════════════════════════════════╝

    // ─── R ↔ RPY (旋转矩阵 ↔ 欧拉角 ZYX) ───

    /** 欧拉角 → 旋转矩阵。rpy = [yaw, pitch, roll]，单位 rad */
    void robotics_rpy2r_c(const float rpy[3], float R[3][3]);

    /** 旋转矩阵 → 欧拉角。输出 rpy = [yaw, pitch, roll]，单位 rad */
    void robotics_r2rpy_c(const float R[3][3], float rpy[3]);

    // ─── R ↔ angvec (旋转矩阵 ↔ 角度轴) ───

    /** 旋转矩阵 → 角度轴。angvec = [rx, ry, rz, θ]，[rx,ry,rz] 为单位旋转轴 */
    void robotics_r2angvec_c(const float R[3][3], float angvec[4]);

    /** 角度轴 → 旋转矩阵 (Rodrigues 公式) */
    void robotics_angvec2r_c(const float angvec[4], float R[3][3]);

    // ─── R ↔ quaternion (旋转矩阵 ↔ 四元数) ───

    /** 旋转矩阵 → 四元数。q = [q0=cos(θ/2), q1=rx·sin(θ/2), q2=ry·sin(θ/2), q3=rz·sin(θ/2)] */
    void robotics_r2quat_c(const float R[3][3], float q[4]);

    /** 四元数 → 旋转矩阵 */
    void robotics_quat2r_c(const float q[4], float R[3][3]);

    // ─── quaternion ↔ RPY (四元数 ↔ 欧拉角) ───

    /** 四元数 → 欧拉角 ZYX。输出 rpy = [yaw, pitch, roll] (rad) */
    void robotics_quat2rpy_c(const float q[4], float rpy[3]);

    /** 欧拉角 ZYX → 四元数 */
    void robotics_rpy2quat_c(const float rpy[3], float q[4]);

    // ─── quaternion ↔ angvec (四元数 ↔ 角度轴) ───

    /** 四元数 → 角度轴 */
    void robotics_quat2angvec_c(const float q[4], float angvec[4]);

    /** 角度轴 → 四元数 */
    void robotics_angvec2quat_c(const float angvec[4], float q[4]);

    // ╔══════════════════════════════════════════════════════════════════════════╗
    // ║   HOMOGENEOUS TRANSFORM — 齐次变换矩阵 T(4×4) 与各表示的相互转换 (13个)  ║
    // ║   T = [R(3×3)  p(3×1)]                                                  ║
    // ║       [0(1×3)  1    ]                                                   ║
    // ╚══════════════════════════════════════════════════════════════════════════╝

    // ─── T ↔ (R, p)  分解 / 组合 ───

    /** 从 T 提取旋转矩阵 R (左上 3×3) */
    void robotics_t2r_c(const float T[4][4], float R[3][3]);

    /** 从 T 提取平移向量 p (右上 3×1，末端位置) */
    void robotics_t2p_c(const float T[4][4], float p[3]);

    /** 纯旋转矩阵 → T (平移为 0) */
    void robotics_r2t_c(const float R[3][3], float T[4][4]);

    /** 纯平移向量 → T (旋转为单位阵) */
    void robotics_p2t_c(const float p[3], float T[4][4]);

    /** 旋转矩阵 + 平移向量 → T */
    void robotics_rp2t_c(const float R[3][3], const float p[3], float T[4][4]);

    // ─── T 的逆 ───

    /**
     * @brief 求齐次变换矩阵的逆
     *        公式: T^{-1} = [R^T, -R^T·p; 0, 1]
     *        用于从末端坐标系 → 基坐标系的变换
     */
    void robotics_invT_c(const float T[4][4], float invT[4][4]);

    // ─── T ↔ RPY / angvec / quat / twist ───

    /** T → RPY: 从 T 中提取旋转部分，转为欧拉角 ZYX */
    void robotics_t2rpy_c(const float T[4][4], float rpy[3]);

    /** RPY → T: 欧拉角生成 T（平移为 0） */
    void robotics_rpy2t_c(const float rpy[3], float T[4][4]);

    /** T → 角度轴: 提取旋转部分转为角度轴表示 */
    void robotics_t2angvec_c(const float T[4][4], float angvec[4]);

    /** 角度轴 → T（平移为 0） */
    void robotics_angvec2t_c(const float angvec[4], float T[4][4]);

    /** T → 四元数: 提取旋转部分转为四元数 */
    void robotics_t2quat_c(const float T[4][4], float q[4]);

    /** 四元数 → T（平移为 0） */
    void robotics_quat2t_c(const float q[4], float T[4][4]);

    /**
     * @brief T → twist (六维位姿误差向量)
     *        twist = [p, φ] 其中 p 是平移，φ = r·θ 是旋转角度轴乘以转角
     *        用于逆运动学迭代中的误差表示
     */
    void robotics_t2twist_c(const float T[4][4], float twist[6]);

    /** twist → T (t2twist 的逆操作) */
    void robotics_twist2t_c(const float twist[6], float T[4][4]);

    // ╔══════════════════════════════════════════════════════════════════════════╗
    // ║             DH SINGLE-LINK — 单连杆 DH 正运动学                         ║
    // ╚══════════════════════════════════════════════════════════════════════════╝

    /**
     * @brief 单个 DH 连杆的正运动学: 4 个 DH 参数 → 4×4 齐次变换矩阵
     * @param  theta  连杆转角 (rad)
     * @param  d      连杆偏距 (m)
     * @param  a      连杆长度 (m)
     * @param  alpha  连杆扭转角 (rad)
     * @param  T_out  输出的 4×4 齐次变换矩阵 T_{i}^{i-1}
     *
     * 标准 DH 变换:
     *   T = Rot_z(θ) · Trans_z(d) · Trans_x(a) · Rot_x(α)
     */
    void robotics_dh_fkine_c(float theta, float d, float a, float alpha,
                             float T_out[4][4]);

    // ╔══════════════════════════════════════════════════════════════════════════╗
    // ║       SERIAL LINK — 4 轴串联机械臂 (create / destroy / fkine / jacob    ║
    // ║                                         / ikine / rne)                   ║
    // ╚══════════════════════════════════════════════════════════════════════════╝

    /**
     * @brief 创建 4 轴串联机械臂
     * @param  links  连杆参数数组 (长度 4)，按照基座→末端的顺序填写
     * @return 不透明句柄，传给其他 serial_link4_xxx 函数
     * @note   使用完毕后必须调用 serial_link4_destroy 释放
     */
    void *robotics_serial_link4_create(const robotics_link_params_c links[4]);

    /** 销毁 4 轴机械臂，释放内存 */
    void robotics_serial_link4_destroy(void *h);

    /**
     * @brief 正运动学 (FK): 关节角 → 末端位姿
     * @param  h    机械臂句柄
     * @param  q    关节角数组 (长度 4)，单位 rad
     * @param  T    输出末端齐次变换矩阵 T_4^0
     */
    void robotics_serial_link4_fkine(void *h, const float q[4], float T[4][4]);

    /**
     * @brief 中间连杆的正运动学: 关节角 → 第 k 个关节坐标系的位姿
     * @param  h    机械臂句柄
     * @param  q    关节角数组 (长度 4)
     * @param  k    关节编号 (1~4)，k=4 等效于 fkine
     * @param  T    输出 T_k^0
     */
    void robotics_serial_link4_fkine_k(void *h, const float q[4], int k, float T[4][4]);

    /**
     * @brief 雅可比矩阵: 关节角 → 6×4 雅可比
     * @param  h       机械臂句柄
     * @param  q       关节角数组 (长度 4)
     * @param  J_data  输出雅可比矩阵 (6 行 × 4 列，行优先排列)
     *                 前 3 行: 末端位置对关节角的偏导
     *                 后 3 行: 末端姿态对关节角的偏导
     * @note  J_data 需要预分配至少 6×4 = 24 个 float
     */
    void robotics_serial_link4_jacob(void *h, const float q[4], float *J_data);

    /**
     * @brief 逆运动学 (牛顿迭代法, 数值解): 目标位姿 → 关节角
     * @param  h        机械臂句柄
     * @param  Td       目标末端位姿 4×4
     * @param  q        [输入] 初始猜测关节角; [输出] 求解结果关节角 (长度 4)
     * @param  tol      收敛容差，例如 1e-4。越小越精确但迭代可能更多
     * @param  max_iter 最大迭代次数，例如 50
     * @return 始终返回 1 (不收敛时给出最后迭代值)
     */
    int robotics_serial_link4_ikine(void *h, const float Td[4][4],
                                    float q[4], float tol, int max_iter);

    /**
     * @brief 逆动力学 (牛顿-欧拉法): 运动状态 → 关节力矩
     * @param  h     机械臂句柄
     * @param  q     关节位置 (长度 4)，rad
     * @param  qv    关节速度 (长度 4)，rad/s
     * @param  qa    关节加速度 (长度 4)，rad/s²
     * @param  he    末端外力/力矩 [fx,fy,fz, τx,τy,τz]。无外力时传全 0
     * @param  torq  输出关节力矩 (长度 4)，N·m 或 N (取决于关节类型)
     * @note  重力默认沿 base 系 Z 轴向下 (-9.81 m/s²)
     */
    void robotics_serial_link4_rne(void *h, const float q[4],
                                   const float qv[4], const float qa[4],
                                   const float he[6], float torq[4]);

    // ╔══════════════════════════════════════════════════════════════════════════╗
    // ║       SERIAL LINK — 5 轴串联机械臂                                      ║
    // ╚══════════════════════════════════════════════════════════════════════════╝

    /** @brief 创建 5 轴机械臂。参数说明同 4 轴版本 */
    void *robotics_serial_link5_create(const robotics_link_params_c links[5]);
    void robotics_serial_link5_destroy(void *h);
    /** 正运动学: q(5) → T(4×4) */
    void robotics_serial_link5_fkine(void *h, const float q[5], float T[4][4]);
    /** 雅可比: q(5) → J(6×5) */
    void robotics_serial_link5_jacob(void *h, const float q[5], float *J_data);
    /** 逆运动学 (牛顿迭代法, 数值解): Td + q0(5) → q(5) */
    int robotics_serial_link5_ikine(void *h, const float Td[4][4],
                                    float q[5], float tol, int max_iter);
    /** 逆动力学: q,qv,qa(5) + he(6) → torq(5) */
    void robotics_serial_link5_rne(void *h, const float q[5],
                                   const float qv[5], const float qa[5],
                                   const float he[6], float torq[5]);

    // ╔══════════════════════════════════════════════════════════════════════════╗
    // ║       SERIAL LINK — 6 轴串联机械臂                                      ║
    // ╚══════════════════════════════════════════════════════════════════════════╝

    /** @brief 创建 6 轴机械臂。参数说明同 4 轴版本 */
    void *robotics_serial_link6_create(const robotics_link_params_c links[6]);
    void robotics_serial_link6_destroy(void *h);
    /** 正运动学: q(6) → T(4×4) */
    void robotics_serial_link6_fkine(void *h, const float q[6], float T[4][4]);
    /** 中间关节正运动学: q(6) → T_k^0 (k=1~6) */
    void robotics_serial_link6_fkine_k(void *h, const float q[6], int k, float T[4][4]);
    /** 雅可比: q(6) → J(6×6) */
    void robotics_serial_link6_jacob(void *h, const float q[6], float *J_data);
    /**
     * @brief 逆运动学 (牛顿迭代法, 数值解)
     * @note  需要初始猜测 q, 可能不收敛到目标精度
     * @see   robotics_serial_link6_ikine_analytic_c() — 解析解, 无需初值
     */
    int robotics_serial_link6_ikine(void *h, const float Td[4][4],
                                    float q[6], float tol, int max_iter);
    /** 逆动力学: q,qv,qa(6) + he(6) → torq(6) */
    void robotics_serial_link6_rne(void *h, const float q[6],
                                   const float qv[6], const float qa[6],
                                   const float he[6], float torq[6]);

    /**
     * @brief 6-DOF 机械臂解析逆运动学 (几何法, 解析解)
     *
     *        基于腕心分离原理: 前 3 轴由腕心位置用解析几何求解,
     *        后 3 轴由腕部旋转矩阵直接分解.
     *
     *        适用构型: 1 移动 + 5 转动 (球腕), modified DH:
     *          轴0: 移动关节 (升降)
     *          轴1-2: 平面 2R 臂 (肩部 + 肘部)
     *          轴3-5: 球腕 (三轴交于腕心)
     *
     *        连杆参数: a2=0.33m, d4=0.39m, d6=0.0m (与 kinematics.h 一致)
     *
     * @param  Td           目标末端位姿 [4][4], 行优先
     *                      Td = [R(3×3)  p(3×1); 0 0 0 1]
     * @param  q            [输出] 关节角 [q0,q1,q2,q3,q4,q5] (rad)
     *                      q0: 升降高度 (m)
     *                      q1: 肩部角度
     *                      q2: 肘部角度
     *                      q3-q5: 腕部角度
     * @param  elbow        肘部构型: +1=肘朝上, -1=肘朝下
     * @param  wrist_config 腕部构型:
     *                      -1 = 自动选择
     *                       0 = 正腕型 (θ5 > 0)
     *                       1 = 负腕型 (θ5 < 0)
     * @return 1=求解成功, 0=不可达 (目标超出工作空间或腕部奇异)
     *
     * @note  与 ikine (牛顿迭代法) 的区别:
     *        - 不需要初始猜测
     *        - 不需要机械臂句柄 (不依赖 DH 参数建模, 参数硬编码)
     *        - 无迭代, 确定性强, 适合实时控制
     *        - O(1) 时间, 不会发散
     */
    int robotics_serial_link6_ikine_analytic_c(
        const float Td[4][4],
        float q[6],
        float elbow,
        int wrist_config);

#ifdef __cplusplus
}
#endif
#endif // ROBOTICS_WRAPPER_H
