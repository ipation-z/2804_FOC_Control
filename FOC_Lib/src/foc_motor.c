#include "foc_motor.h"
#include <stddef.h>

#define FOC_RAD_TO_DEG  (180.0f / FOC_PI)
#define FOC_DEG_TO_RAD  (FOC_PI / 180.0f)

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

static uint32_t foc_motor_refresh_faults(foc_motor_t *m)
{
    uint32_t flags = FOC_FAULT_NONE;

    if ((m->curr.calibrated == 0U) || (m->core.calibrated == 0U)) {
        flags |= FOC_FAULT_NOT_CAL;
    }
    if (m->curr.ocp_tripped != 0U) {
        flags |= FOC_FAULT_OCP;
    }

    bsp_vbus_status_t vs = bsp_vbus_get_status(&m->vbus);
    if (vs == VBUS_STATUS_UNDERVOLTAGE) {
        flags |= FOC_FAULT_VBUS_UVP;
    } else if (vs == VBUS_STATUS_OVERVOLTAGE) {
        flags |= FOC_FAULT_VBUS_OVP;
    }

    m->fault_flags = flags;
    return flags;
}

HAL_StatusTypeDef foc_motor_init(foc_motor_t *m, const foc_motor_hw_t *hw)
{
    if (m == NULL || hw == NULL) {
        return HAL_ERROR;
    }

    m->hw = *hw;
    m->isr_active = 0U;
    m->enabled = 0U;
    m->mode = (uint8_t)FOC_MODE_DISABLED;
    m->fault_flags = FOC_FAULT_NOT_CAL;
    m->vel_div_cnt = 0U;
    m->step_test_active = 0U;
    m->step_test_tick = 0U;
    m->step_test_amp_a = 0.35f;

    bsp_led_boot_sequence();

    if (bsp_vbus_init(&m->vbus, hw->hadc1, 0.1f) != HAL_OK) {
        return HAL_ERROR;
    }
    if (foc_cordic_init(hw->hcordic) != HAL_OK) {
        return HAL_ERROR;
    }

    mt6701_init(&m->encoder, hw->hspi_enc, hw->enc_cs_port, hw->enc_cs_pin, FOC_PLL_BW_RADS);
    (void)mt6701_update(&m->encoder, FOC_PWM_PERIOD_S);

    foc_pwm_init(&m->pwm, hw->htim_pwm);
    foc_core_init(&m->core, &m->encoder, &m->pwm, &m->vbus);
    foc_curr_loop_init(&m->curr_loop,
                       FOC_CURR_LOOP_BW_HZ,
                       FOC_CURR_LOOP_I_MAX_A,
                       FOC_CURR_LOOP_V_LIMIT_V);
    foc_vel_loop_init(&m->vel_loop,
                      FOC_VEL_KP_INIT,
                      FOC_VEL_KI_INIT,
                      FOC_VEL_BETA_INIT,
                      FOC_VEL_IQ_LIMIT_A,
                      FOC_VEL_MAX_RADS);
    foc_pos_loop_init(&m->pos_loop,
                      FOC_POS_KP_INIT,
                      FOC_POS_KI_INIT,
                      FOC_POS_KD_INIT,
                      FOC_POS_VEL_LIMIT_RADS,
                      FOC_POS_ACCEL_LIMIT_RADS2);
    m->core.v_limit = FOC_CURR_LOOP_V_LIMIT_V;
    foc_scope_init(&m->scope);

    /* 启动片内三运放 + ADC1/2 20 kHz 同步注入采样 (此时 isr_active=0, 只采零偏不控功率管) */
    if (foc_current_init(&m->curr,
                         hw->hadc1, hw->hadc2,
                         hw->hopamp1, hw->hopamp2, hw->hopamp3,
                         hw->htim_pwm) != HAL_OK) {
        return HAL_ERROR;
    }

    return HAL_OK;
}

uint8_t foc_motor_calibrate(foc_motor_t *m)
{
    if (m == NULL) {
        return 0U;
    }

    m->isr_active = 0U;
    m->enabled = 0U;

    uint8_t curr_ok = foc_current_calibrate_offsets(&m->curr, 1024U);
    if (curr_ok == 0U) {
        (void)foc_motor_refresh_faults(m);
        return 0U;
    }

    uint8_t enc_ok = foc_calibrate_sensor(&m->core);
    if (enc_ok == 0U) {
        (void)foc_motor_refresh_faults(m);
        return 0U;
    }

    foc_curr_loop_reset(&m->curr_loop);
    foc_vel_loop_reset(&m->vel_loop, m->core.mech_vel_signed);
    foc_pos_loop_set_zero(&m->pos_loop, m->core.mech_pos_signed);

    (void)foc_motor_refresh_faults(m);
    return 1U;
}

void foc_motor_start(foc_motor_t *m, foc_motor_mode_t initial_mode)
{
    if (m == NULL) {
        return;
    }
    if ((m->curr.calibrated == 0U) || (m->core.calibrated == 0U)) {
        return;
    }

    foc_curr_loop_reset(&m->curr_loop);
    foc_vel_loop_reset(&m->vel_loop, m->core.mech_vel_signed);
    foc_pos_loop_reset(&m->pos_loop, m->core.mech_pos_signed, m->core.mech_vel_signed);
    m->vel_div_cnt = 0U;
    m->mode = (uint8_t)initial_mode;
    m->enabled = (initial_mode != FOC_MODE_DISABLED) ? 1U : 0U;
    m->isr_active = 1U;
}

void foc_motor_enable(foc_motor_t *m, uint8_t enable)
{
    if (m == NULL) {
        return;
    }

    if (enable != 0U) {
        m->curr.ocp_tripped = 0U;
        m->curr.ocp_consec = 0U;
        foc_curr_loop_reset(&m->curr_loop);
        foc_vel_loop_reset(&m->vel_loop, m->core.mech_vel_signed);
        foc_pos_loop_reset(&m->pos_loop, m->core.mech_pos_signed, m->core.mech_vel_signed);
        if (m->mode == (uint8_t)FOC_MODE_DISABLED) {
            m->mode = (uint8_t)FOC_MODE_POSITION;
        }
        m->enabled = 1U;
    } else {
        m->step_test_active = 0U;
        m->vel_loop.vel_target = 0.0f;
        m->curr_loop.id_ref = 0.0f;
        m->curr_loop.iq_ref = 0.0f;
        m->enabled = 0U;
    }
}

void foc_motor_set_mode(foc_motor_t *m, foc_motor_mode_t mode)
{
    if (m == NULL) {
        return;
    }
    if (m->mode == (uint8_t)mode) {
        return;
    }

    m->step_test_active = 0U;
    if (mode == FOC_MODE_DISABLED) {
        foc_motor_enable(m, 0U);
        m->mode = (uint8_t)FOC_MODE_DISABLED;
        return;
    }

    if (mode == FOC_MODE_VELOCITY) {
        foc_vel_loop_reset(&m->vel_loop, m->core.mech_vel_signed);
    } else if (mode == FOC_MODE_POSITION) {
        foc_pos_loop_reset(&m->pos_loop, m->core.mech_pos_signed, m->core.mech_vel_signed);
        foc_vel_loop_reset(&m->vel_loop, m->core.mech_vel_signed);
    }
    m->mode = (uint8_t)mode;
}

void foc_motor_set_torque_iq(foc_motor_t *m, float iq_a)
{
    if (m == NULL) {
        return;
    }
    foc_motor_set_dq_current(m, 0.0f, iq_a);
}

void foc_motor_set_dq_current(foc_motor_t *m, float id_a, float iq_a)
{
    if (m == NULL) {
        return;
    }
    m->step_test_active = 0U;
    m->mode = (uint8_t)FOC_MODE_TORQUE;
    m->curr_loop.id_ref = clampf(id_a, -0.80f, 0.80f);
    m->curr_loop.iq_ref = clampf(iq_a, -m->curr_loop.i_max, m->curr_loop.i_max);
}

void foc_motor_set_velocity(foc_motor_t *m, float vel_rads)
{
    if (m == NULL) {
        return;
    }
    foc_motor_set_mode(m, FOC_MODE_VELOCITY);
    m->vel_loop.vel_target = clampf(vel_rads, -m->vel_loop.vel_max, m->vel_loop.vel_max);
}

void foc_motor_set_velocity_rpm(foc_motor_t *m, float rpm)
{
    foc_motor_set_velocity(m, rpm * (FOC_TWO_PI / 60.0f));
}

void foc_motor_set_position_rad(foc_motor_t *m, float pos_rad)
{
    if (m == NULL) {
        return;
    }
    foc_motor_set_mode(m, FOC_MODE_POSITION);
    m->pos_loop.pos_target = pos_rad;
}

void foc_motor_set_position_deg(foc_motor_t *m, float pos_deg)
{
    foc_motor_set_position_rad(m, pos_deg * FOC_DEG_TO_RAD);
}

void foc_motor_set_zero(foc_motor_t *m)
{
    if (m == NULL) {
        return;
    }
    foc_pos_loop_set_zero(&m->pos_loop, m->core.mech_pos_signed);
}

void foc_motor_set_current_bw(foc_motor_t *m, float bw_hz)
{
    if (m == NULL) {
        return;
    }
    foc_curr_loop_set_bandwidth(&m->curr_loop, bw_hz);
}

void foc_motor_set_voltage_limit(foc_motor_t *m, float v_limit_v)
{
    if (m == NULL) {
        return;
    }
    float v = clampf(v_limit_v, 0.5f, 6.5f);
    m->curr_loop.v_limit = v;
    m->core.v_limit = v;
}

void foc_motor_set_observer_bw(foc_motor_t *m, float pll_bw_rads)
{
    if (m == NULL) {
        return;
    }
    if (pll_bw_rads >= 50.0f && pll_bw_rads <= 2000.0f) {
        mt6701_set_pll_bandwidth(&m->encoder, pll_bw_rads);
    }
}

void foc_motor_set_vel_kp(foc_motor_t *m, float kp)
{
    if (m != NULL && kp >= 0.0f && kp <= 0.5f) {
        m->vel_loop.kp = kp;
    }
}

void foc_motor_set_vel_ki(foc_motor_t *m, float ki)
{
    if (m != NULL && ki >= 0.0f && ki <= 100.0f) {
        m->vel_loop.ki = ki;
    }
}

void foc_motor_set_vel_beta(foc_motor_t *m, float beta)
{
    if (m != NULL) {
        m->vel_loop.beta = clampf(beta, 0.0f, 1.0f);
    }
}

void foc_motor_set_vel_accel_limit(foc_motor_t *m, float accel_rads2)
{
    if (m != NULL) {
        m->vel_loop.accel_limit = (accel_rads2 > 0.0f) ? accel_rads2 : 0.0f;
    }
}

void foc_motor_set_vel_iq_limit(foc_motor_t *m, float iq_limit_a)
{
    if (m != NULL) {
        m->vel_loop.iq_limit = clampf(iq_limit_a, 0.1f, FOC_CURR_LOOP_I_MAX_A);
    }
}

void foc_motor_set_pos_kp(foc_motor_t *m, float kp)
{
    if (m != NULL && kp >= 0.0f && kp <= 300.0f) {
        m->pos_loop.kp = kp;
    }
}

void foc_motor_set_pos_ki(foc_motor_t *m, float ki)
{
    if (m != NULL && ki >= 0.0f && ki <= 2000.0f) {
        m->pos_loop.ki = ki;
    }
}

void foc_motor_set_pos_kd(foc_motor_t *m, float kd)
{
    if (m != NULL && kd >= 0.0f && kd <= 2.0f) {
        m->pos_loop.kd = kd;
    }
}

void foc_motor_set_pos_vel_limit(foc_motor_t *m, float vel_limit_rads)
{
    if (m != NULL) {
        m->pos_loop.vel_limit = clampf(vel_limit_rads, 1.0f, FOC_VEL_MAX_RADS);
    }
}

void foc_motor_set_pos_accel_limit(foc_motor_t *m, float accel_rads2)
{
    if (m != NULL) {
        m->pos_loop.accel_limit = clampf(accel_rads2, 0.0f, 20000.0f);
    }
}

void foc_motor_start_id_step_test(foc_motor_t *m, float amp_a)
{
    if (m == NULL) {
        return;
    }
    m->step_test_active = 0U;
    m->mode = (uint8_t)FOC_MODE_TORQUE;
    m->step_test_amp_a = clampf(amp_a, 0.05f, 0.60f);
    m->step_test_tick = 0U;
    foc_scope_arm(&m->scope, 1U);
    m->step_test_active = 1U;
}

void foc_motor_isr_20khz(foc_motor_t *m, ADC_HandleTypeDef *hadc)
{
    if (m == NULL || hadc == NULL || hadc != m->hw.hadc2) {
        return;
    }

    /* 1. 采样三相下桥臂电流 + 零偏校准 + 瞬时过流检查 */
    uint8_t curr_ok = foc_current_isr_sample(&m->curr);

    if (m->isr_active == 0U) {
        return;
    }

    /* 2. 安全联锁: 过流 / 母线异常 / 失能时立即关断功率管并清零三环状态 */
    if ((curr_ok == 0U) ||
        (bsp_vbus_get_status(&m->vbus) != VBUS_STATUS_OK) ||
        (m->enabled == 0U) ||
        (m->mode == (uint8_t)FOC_MODE_DISABLED)) {
        foc_curr_loop_reset(&m->curr_loop);
        foc_vel_loop_reset(&m->vel_loop, m->core.mech_vel_signed);
        foc_pos_loop_reset(&m->pos_loop, m->core.mech_pos_signed, m->core.mech_vel_signed);
        if (m->pwm.enabled != 0U) {
            foc_disable(&m->core);
        }
        return;
    }

    if (m->pwm.enabled == 0U) {
        (void)foc_pwm_enable(&m->pwm);
    }

    /* 3. 20 kHz 读取编码器 (带电磁力矩前馈龙伯格速度观测) -> 电角 -> CORDIC -> Clarke/Park */
    float obs_accel_ff = (float)m->core.sensor_dir * FOC_OBS_KM_FF * m->curr.iq;
    (void)mt6701_update_with_ff(&m->encoder, FOC_PWM_PERIOD_S, obs_accel_ff);
    foc_update_angle(&m->core);

    float sin_t = 0.0f, cos_t = 1.0f;
    foc_sincos(m->core.elec_angle_rad, &sin_t, &cos_t);
    foc_current_update_dq(&m->curr, sin_t, cos_t);

    /* 4. 外环 4 kHz (每 5 拍 20 kHz 中断执行 1 次): 位置环(可选) -> 2-DOF 速度环 -> Iq_ref */
    if (m->mode >= (uint8_t)FOC_MODE_VELOCITY) {
        m->vel_div_cnt++;
        if (m->vel_div_cnt >= FOC_VEL_LOOP_DIV) {
            m->vel_div_cnt = 0U;
            if (m->mode == (uint8_t)FOC_MODE_POSITION) {
                m->vel_loop.vel_target = foc_pos_loop_step(&m->pos_loop,
                                                           m->core.mech_pos_signed,
                                                           m->core.mech_vel_signed,
                                                           FOC_VEL_LOOP_DT_S);
            }
            m->curr_loop.id_ref = 0.0f;
            m->curr_loop.iq_ref = foc_vel_loop_step(&m->vel_loop,
                                                    m->core.mech_vel_signed,
                                                    FOC_VEL_LOOP_DT_S,
                                                    m->curr_loop.saturated);
        }
    } else if (m->step_test_active != 0U) {
        uint32_t tk = m->step_test_tick;
        if (tk < 100U) {
            m->curr_loop.id_ref = 0.0f;
            m->curr_loop.iq_ref = 0.0f;
        } else if (tk < 600U) {
            m->curr_loop.id_ref = m->step_test_amp_a;
            m->curr_loop.iq_ref = 0.0f;
        } else if (tk < FOC_SCOPE_LEN) {
            m->curr_loop.id_ref = 0.0f;
            m->curr_loop.iq_ref = 0.0f;
        } else {
            m->curr_loop.id_ref = 0.0f;
            m->curr_loop.iq_ref = 0.0f;
            m->step_test_active = 0U;
        }
        m->step_test_tick = tk + 1U;
    }

    /* 5. 内环 20 kHz Id/Iq 电流闭环 PI + 交叉与反电势解耦 + 1.5 拍电角超前补偿 */
    float vbus_v = bsp_vbus_get_voltage(&m->vbus);
    float omega_e = m->core.mech_vel_signed * (float)MOTOR_POLE_PAIRS;
    float ud = 0.0f, uq = 0.0f;
    foc_curr_loop_step(&m->curr_loop, m->curr.id, m->curr.iq,
                       omega_e, vbus_v, FOC_PWM_PERIOD_S,
                       &ud, &uq);

    float theta_out = foc_wrap_0_2pi(m->core.elec_angle_rad + (1.5f * FOC_PWM_PERIOD_S * omega_e));
    float sin_out = sin_t, cos_out = cos_t;
    foc_sincos(theta_out, &sin_out, &cos_out);

    float u_alpha = 0.0f, u_beta = 0.0f;
    float ta = 0.5f, tb = 0.5f, tc = 0.5f;
    m->core.ud_cmd = ud;
    m->core.uq_cmd = uq;
    foc_inv_park(ud, uq, sin_out, cos_out, &u_alpha, &u_beta);
    foc_svpwm(u_alpha, u_beta, vbus_v, m->curr_loop.v_limit, &ta, &tb, &tc);
    foc_pwm_set_duty(&m->pwm, ta, tb, tc);

    /* 6. 片内高速示波器录波 (支持任意模式按通道采样) */
    foc_scope_isr_push(&m->scope,
                       (m->pos_loop.pos_target * FOC_RAD_TO_DEG) * 0.001f,
                       (m->pos_loop.pos_meas * FOC_RAD_TO_DEG) * 0.001f,
                       (m->pos_loop.pos_err * FOC_RAD_TO_DEG) * 0.01f,
                       m->vel_loop.vel_ramped * 0.01f,
                       m->core.mech_vel_signed * 0.01f,
                       m->curr.iq,
                       m->core.mech_vel_signed, m->pos_loop.pos_target * FOC_RAD_TO_DEG,
                       vbus_v);
}

void foc_motor_poll_100hz(foc_motor_t *m, uint32_t now_ms)
{
    if (m == NULL) {
        return;
    }

    (void)bsp_vbus_sample(&m->vbus);
    uint32_t flags = foc_motor_refresh_faults(m);

    bsp_led_state_t led_state = LED_STATE_NORMAL;
    if ((flags & FOC_FAULT_OCP) != 0U) {
        led_state = LED_STATE_FAULT_OCP;
    } else if ((flags & (FOC_FAULT_VBUS_UVP | FOC_FAULT_VBUS_OVP | FOC_FAULT_NOT_CAL)) != 0U) {
        led_state = LED_STATE_FAULT_VBUS;
    }
    bsp_led_update_state(led_state, now_ms);
}

void foc_motor_get_status(const foc_motor_t *m, foc_motor_status_t *out)
{
    if (m == NULL || out == NULL) {
        return;
    }

    out->mode = (foc_motor_mode_t)m->mode;
    out->enabled = m->enabled;
    out->calibrated = (uint8_t)((m->curr.calibrated != 0U) && (m->core.calibrated != 0U));
    out->fault_flags = m->fault_flags;

    out->vbus_v = bsp_vbus_get_voltage(&m->vbus);
    out->pos_rad = m->pos_loop.pos_meas;
    out->pos_deg = m->pos_loop.pos_meas * FOC_RAD_TO_DEG;
    out->pos_target_deg = m->pos_loop.pos_target * FOC_RAD_TO_DEG;
    out->pos_err_deg = m->pos_loop.pos_err * FOC_RAD_TO_DEG;
    out->vel_rads = m->core.mech_vel_signed;
    out->vel_ref_rads = m->vel_loop.vel_ramped;
    out->iq_ref_a = m->curr_loop.iq_ref;
    out->iq_filt_a = m->curr.iq_filt;
    out->id_filt_a = m->curr.id_filt;
    out->uq_out_v = m->curr_loop.uq_out;
    out->enc_crc_err = m->encoder.crc_err_count;
}
