#ifndef FOC_VEL_LOOP_H
#define FOC_VEL_LOOP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* 速度指令与斜坡 (rad/s, 按电机正方向对齐) */
    volatile float vel_target;      /* 目标角速度 (rad/s) */
    volatile float vel_ramped;      /* 经加速度限幅后的瞬时参考角速度 (rad/s) */
    volatile float accel_limit;     /* 加速度上限 (rad/s^2), <=0 表示不限斜坡(纯阶跃) */

    /* 2-DOF PI 控制器参数:
     * Iq* = kp * (beta * vel_ref - vel_meas) + integral(ki * (vel_ref - vel_meas))
     * beta = 1.0 为经典 PI, beta = 0.0 为无零点 I-P, beta = 0.3~0.7 兼顾极速响应与极低超调 */
    volatile float kp;              /* 比例增益 A / (rad/s) */
    volatile float ki;              /* 积分增益 A / rad */
    volatile float beta;            /* 比例设定值加权系数 [0.0, 1.0] */

    /* 限幅 */
    volatile float iq_limit;        /* 速度环输出力矩电流上限 (A) */
    volatile float vel_max;         /* 安全最高转速上限 (rad/s) */

    /* 内部状态与输出 */
    float integrator;               /* 积分项 (A) */
    volatile float iq_out;          /* 当前输出力矩电流指令 (A) */
    volatile uint8_t saturated;     /* 1=输出已触顶限幅 */
} foc_vel_loop_t;

void foc_vel_loop_init(foc_vel_loop_t *vl,
                       float kp,
                       float ki,
                       float beta,
                       float iq_limit_a,
                       float vel_max_rads);

/**
 * @brief 无扰复位速度环 (切换模式或重新使能时调用)
 */
void foc_vel_loop_reset(foc_vel_loop_t *vl, float current_vel_rads);

/**
 * @brief 执行一步 2-DOF 速度环计算 (推荐 4 kHz, dt = 250us)
 * @param vl           速度环实例
 * @param vel_meas     实测对齐机械角速度 (rad/s)
 * @param dt_s         控制周期 (s)
 * @param inner_v_sat  内环电压是否饱和 (1=已顶母线电压上限, 触发防积分饱和冻结)
 * @return 目标 q 轴力矩电流 Iq_ref (A)
 */
float foc_vel_loop_step(foc_vel_loop_t *vl,
                        float vel_meas,
                        float dt_s,
                        uint8_t inner_v_sat);

#ifdef __cplusplus
}
#endif

#endif /* FOC_VEL_LOOP_H */
