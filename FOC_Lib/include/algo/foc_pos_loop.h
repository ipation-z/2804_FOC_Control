#ifndef FOC_POS_LOOP_H
#define FOC_POS_LOOP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* 位置目标与在线轨迹规划 (单位: rad, 已按电机正方向对齐) */
    volatile float pos_target;      /* 用户目标绝对多圈机械角 (rad) */
    volatile float pos_traj;        /* 轨迹规划当前参考位置 (rad) */
    volatile float vel_traj;        /* 轨迹规划当前前馈速度 (rad/s) */
    volatile float pos_zero_offset; /* 机械零点偏置 (rad), 用于 ZERO=1 设当前点为 0° */

    /* 位置环控制参数 */
    volatile float kp;              /* 位置比例增益 (1/s): vel_cmd = kp * pos_err */
    volatile float ki;              /* 末端精定位微积分增益 (1/s^2, 仅在 |err|<3° 启用消除静摩擦残差) */
    volatile float kd;              /* 主动速度阻尼增益 (引入相位超前零点提升稳定裕度) */
    volatile float vel_ff_gain;     /* 轨迹速度前馈系数 [0.0, 1.0] */

    /* 运动学限幅 */
    volatile float vel_limit;       /* 位置模式最大允许速度 (rad/s) */
    volatile float accel_limit;     /* 梯形轨迹最大加速度 (rad/s^2), <=0 表示纯阶跃模式 */

    /* 内部状态与观测输出 */
    float pos_integrator;           /* 末端精定位微积分状态 (rad/s) */
    volatile float pos_meas;        /* 扣零后的当前机械角 (rad) */
    volatile float pos_err;         /* pos_target - pos_meas (rad) */
    volatile float vel_out;         /* 输出给速度环的目标角速度 (rad/s) */
} foc_pos_loop_t;

void foc_pos_loop_init(foc_pos_loop_t *pl,
                       float kp,
                       float ki,
                       float kd,
                       float vel_limit_rads,
                       float accel_limit_rads2);

/**
 * @brief 将当前编码器绝对机械角设为位置零点 (0.00°) 并无扰复位轨迹
 */
void foc_pos_loop_set_zero(foc_pos_loop_t *pl, float raw_mech_pos_signed);

/**
 * @brief 无扰复位位置环 (切入位置模式或重新使能时将目标对齐当前位置防飞车)
 */
void foc_pos_loop_reset(foc_pos_loop_t *pl, float raw_mech_pos_signed, float current_vel_rads);

/**
 * @brief 执行一步位置环 + 在线梯形轨迹规划 (与 4 kHz 速度环同频执行, 零额外级间延迟)
 * @param pl                   位置环实例
 * @param raw_mech_pos_signed  当前连续多圈机械角 (rad, 已按 sensor_dir 对齐)
 * @param vel_meas             当前对齐角速度 (rad/s)
 * @param dt_s                 控制周期 (s, 4 kHz 下为 250us)
 * @return 目标角速度指令 vel_ref (rad/s)
 */
float foc_pos_loop_step(foc_pos_loop_t *pl,
                        float raw_mech_pos_signed,
                        float vel_meas,
                        float dt_s);

#ifdef __cplusplus
}
#endif

#endif /* FOC_POS_LOOP_H */
