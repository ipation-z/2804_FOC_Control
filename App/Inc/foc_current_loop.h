#ifndef FOC_CURRENT_LOOP_H
#define FOC_CURRENT_LOOP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* 目标电流 (A) */
    volatile float id_ref;
    volatile float iq_ref;

    /* 带宽法整定的 PI 增益: Kp = 2*pi*bw*Ls, Ki = 2*pi*bw*Rs */
    volatile float bw_hz;
    volatile float kp_d;
    volatile float ki_d;
    volatile float kp_q;
    volatile float ki_q;

    /* 安全限幅与功能开关 */
    volatile float i_max;           /* 最大允许指令电流 (A) */
    volatile float v_limit;         /* 软件相电压矢量幅值硬上限 (V) */
    volatile uint8_t decouple_en;   /* 1=开启 -we*Ls*Iq / +we*Ls*Id 交叉耦合前馈解耦 */

    /* 内部积分状态 */
    float int_d;
    float int_q;

    /* 输出与观测 */
    volatile float ud_out;
    volatile float uq_out;
    volatile uint8_t saturated;
} foc_curr_loop_t;

void foc_curr_loop_init(foc_curr_loop_t *loop,
                        float bw_hz,
                        float i_max_a,
                        float v_limit_v);

void foc_curr_loop_set_bandwidth(foc_curr_loop_t *loop, float bw_hz);

void foc_curr_loop_reset(foc_curr_loop_t *loop);

/**
 * @brief 20 kHz 电流环单步计算 (PI + 交叉耦合解耦 + 电压圆限幅 + 无扰反算抗饱和)
 * @param loop      电流环实例
 * @param id_meas   实测 d 轴电流 (A)
 * @param iq_meas   实测 q 轴电流 (A)
 * @param omega_e   电角速度 (rad/s, 已按 sensor_dir 对齐)
 * @param vbus_v    当前母线电压 (V)
 * @param dt_s      控制周期 (s, 20 kHz 下为 50e-6f)
 * @param ud_out    输出 d 轴电压指令 (V)
 * @param uq_out    输出 q 轴电压指令 (V)
 */
void foc_curr_loop_step(foc_curr_loop_t *loop,
                        float id_meas,
                        float iq_meas,
                        float omega_e,
                        float vbus_v,
                        float dt_s,
                        float *ud_out,
                        float *uq_out);

#ifdef __cplusplus
}
#endif

#endif /* FOC_CURRENT_LOOP_H */
