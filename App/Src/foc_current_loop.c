#include "foc_current_loop.h"
#include "foc_config.h"
#include <math.h>

#define CURR_LOOP_TWO_PI            6.28318530718f
/* 7段式 SVPWM 线性调制最大相电压峰值 = Vbus / sqrt(3), 留 0.90 余量匹配 [0.05, 0.95] 占空比限幅 */
#define CURR_LOOP_SVPWM_VBUS_RATIO  0.51961524227f  /* 0.90 / sqrt(3) */

static inline float clampf(float val, float lo, float hi)
{
    if (val < lo) {
        return lo;
    }
    if (val > hi) {
        return hi;
    }
    return val;
}

void foc_curr_loop_init(foc_curr_loop_t *loop,
                        float bw_hz,
                        float i_max_a,
                        float v_limit_v)
{
    loop->id_ref = 0.0f;
    loop->iq_ref = 0.0f;
    loop->i_max = clampf(i_max_a, 0.1f, MOTOR_CURRENT_PEAK_MAX_A);
    loop->v_limit = clampf(v_limit_v, 0.5f, 7.0f);
    loop->decouple_en = 1U;
    loop->int_d = 0.0f;
    loop->int_q = 0.0f;
    loop->ud_out = 0.0f;
    loop->uq_out = 0.0f;
    loop->saturated = 0U;

    foc_curr_loop_set_bandwidth(loop, bw_hz);
}

void foc_curr_loop_set_bandwidth(foc_curr_loop_t *loop, float bw_hz)
{
    float bw = clampf(bw_hz, 50.0f, 1800.0f);
    float wc = CURR_LOOP_TWO_PI * bw;
    float kp = wc * MOTOR_LS_EFF_H;
    float ki = wc * MOTOR_RS_EFF_OHM;

    loop->bw_hz = bw;
    loop->kp_d = kp;
    loop->ki_d = ki;
    loop->kp_q = kp;
    loop->ki_q = ki;
}

void foc_curr_loop_reset(foc_curr_loop_t *loop)
{
    loop->int_d = 0.0f;
    loop->int_q = 0.0f;
    loop->ud_out = 0.0f;
    loop->uq_out = 0.0f;
    loop->saturated = 0U;
}

void foc_curr_loop_step(foc_curr_loop_t *loop,
                        float id_meas,
                        float iq_meas,
                        float omega_e,
                        float vbus_v,
                        float dt_s,
                        float *ud_out,
                        float *uq_out)
{
    /* 1. 电流圆限幅: 保护电机与功率级不超过 i_max */
    float id_t = loop->id_ref;
    float iq_t = loop->iq_ref;
    float i_max = loop->i_max;
    float i_mag2 = (id_t * id_t) + (iq_t * iq_t);
    if (i_mag2 > (i_max * i_max)) {
        float scale = i_max / sqrtf(i_mag2);
        id_t *= scale;
        iq_t *= scale;
    }

    /* 2. 计算当前可用最大相电压矢量半径 (取母线线性上限与软件安全上限较小值) */
    float v_max = vbus_v * CURR_LOOP_SVPWM_VBUS_RATIO;
    if (v_max > loop->v_limit) {
        v_max = loop->v_limit;
    }
    if (v_max < 0.3f) {
        v_max = 0.3f;
    }

    /* 3. 电流误差与比例项 */
    float err_d = id_t - id_meas;
    float err_q = iq_t - iq_meas;

    float p_d = loop->kp_d * err_d;
    float p_q = loop->kp_q * err_q;

    /* 4. 交叉耦合 + 反电动势前馈解耦: ud_ff = -we*Ls*Iq, uq_ff = +we*Ls*Id + we*Psi_ff */
    float ff_d = 0.0f;
    float ff_q = 0.0f;
    if (loop->decouple_en != 0U) {
        float ff_d_lim = 0.5f * v_max;
        float ff_q_lim = 0.90f * v_max;
        ff_d = clampf(-omega_e * MOTOR_LS_EFF_H * iq_meas, -ff_d_lim, ff_d_lim);
        ff_q = clampf((omega_e * MOTOR_LS_EFF_H * id_meas) + (omega_e * FOC_BEMF_FF_FLUX_WB),
                      -ff_q_lim, ff_q_lim);
    }

    /* 5. 试算积分与合成电压 */
    float int_d_new = loop->int_d + (loop->ki_d * err_d * dt_s);
    float int_q_new = loop->int_q + (loop->ki_q * err_q * dt_s);

    float ud = p_d + int_d_new + ff_d;
    float uq = p_q + int_q_new + ff_q;

    /* 6. 电压矢量圆限幅 + 无扰反算抗饱和 (Anti-Windup) */
    float v_mag2 = (ud * ud) + (uq * uq);
    if (v_mag2 > (v_max * v_max)) {
        float scale = v_max / sqrtf(v_mag2);
        ud *= scale;
        uq *= scale;
        loop->saturated = 1U;

        /* 反算积分项, 保证退出饱和瞬间无积分过冲迟滞 */
        loop->int_d = clampf(ud - p_d - ff_d, -v_max, v_max);
        loop->int_q = clampf(uq - p_q - ff_q, -v_max, v_max);
    } else {
        loop->saturated = 0U;
        loop->int_d = int_d_new;
        loop->int_q = int_q_new;
    }

    loop->ud_out = ud;
    loop->uq_out = uq;
    *ud_out = ud;
    *uq_out = uq;
}
