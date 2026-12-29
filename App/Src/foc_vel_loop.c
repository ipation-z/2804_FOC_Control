#include "foc_vel_loop.h"
#include "foc_config.h"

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

void foc_vel_loop_init(foc_vel_loop_t *vl,
                       float kp,
                       float ki,
                       float beta,
                       float iq_limit_a,
                       float vel_max_rads)
{
    vl->vel_target = 0.0f;
    vl->vel_ramped = 0.0f;
    vl->accel_limit = 0.0f;
    vl->kp = (kp >= 0.0f) ? kp : 0.0f;
    vl->ki = (ki >= 0.0f) ? ki : 0.0f;
    vl->beta = clampf(beta, 0.0f, 1.0f);
    vl->iq_limit = clampf(iq_limit_a, 0.1f, FOC_CURR_LOOP_I_MAX_A);
    vl->vel_max = clampf(vel_max_rads, 5.0f, 300.0f);
    vl->integrator = 0.0f;
    vl->iq_out = 0.0f;
    vl->saturated = 0U;
}

void foc_vel_loop_reset(foc_vel_loop_t *vl, float current_vel_rads)
{
    vl->vel_ramped = clampf(current_vel_rads, -vl->vel_max, vl->vel_max);
    vl->integrator = 0.0f;
    vl->iq_out = 0.0f;
    vl->saturated = 0U;
}

float foc_vel_loop_step(foc_vel_loop_t *vl,
                        float vel_meas,
                        float dt_s,
                        uint8_t inner_v_sat)
{
    /* 1. 目标速度限幅与可选加速度斜坡 */
    float target = clampf(vl->vel_target, -vl->vel_max, vl->vel_max);
    if (vl->accel_limit > 0.0f) {
        float dv = vl->accel_limit * dt_s;
        if (vl->vel_ramped < (target - dv)) {
            vl->vel_ramped += dv;
        } else if (vl->vel_ramped > (target + dv)) {
            vl->vel_ramped -= dv;
        } else {
            vl->vel_ramped = target;
        }
    } else {
        vl->vel_ramped = target;
    }

    float vel_ref = vl->vel_ramped;
    float err = vel_ref - vel_meas;

    /* 2. 2-DOF 比例项 (beta 抑制设定值阶跃零点过冲, 同时保留完整抗负载扰动刚度) */
    float beta = clampf(vl->beta, 0.0f, 1.0f);
    float p_term = vl->kp * ((beta * vel_ref) - vel_meas);

    /* 3. 条件积分 + 双重防饱和 (外环电流顶限 + 内环母线电压顶限)
     *    注意: 2-DOF (beta < 1) 在高速稳态下 p_term = kp*(beta-1)*vel_ref 为负,
     *    积分器必须允许补偿该稳态偏置, 因此只限幅总输出 u 到 ±i_lim, 不直接把 integrator 截死在 ±i_lim! */
    float i_lim = clampf(vl->iq_limit, 0.1f, FOC_CURR_LOOP_I_MAX_A);
    float int_bound = i_lim + (vl->kp * vl->vel_max);
    float int_new = vl->integrator;
    float u_trial = p_term + int_new;

    /* 若内环已顶母线电压且误差仍在同向推大, 冻结积分防积分风暴 */
    if ((inner_v_sat == 0U) || ((err * u_trial) < 0.0f)) {
        int_new = vl->integrator + (vl->ki * err * dt_s);
    }

    float u = p_term + int_new;
    if (u > i_lim) {
        u = i_lim;
        vl->saturated = 1U;
        vl->integrator = clampf(u - p_term, -int_bound, int_bound);
    } else if (u < -i_lim) {
        u = -i_lim;
        vl->saturated = 1U;
        vl->integrator = clampf(u - p_term, -int_bound, int_bound);
    } else {
        vl->saturated = 0U;
        vl->integrator = clampf(int_new, -int_bound, int_bound);
    }

    vl->iq_out = u;
    return u;
}
