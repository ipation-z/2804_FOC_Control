#include "foc_core.h"
#include "bsp_led.h"
#include "foc_config.h"
#include "foc_math.h"
#include <math.h>

/* 内部辅助: 按给定电角度与 (ud, uq) 直接发 SVPWM */
static void foc_apply_elec_voltage(foc_ctrl_t *foc, float elec_angle, float ud, float uq)
{
    float sin_t = 0.0f, cos_t = 1.0f;
    float u_alpha = 0.0f, u_beta = 0.0f;
    float ta = 0.5f, tb = 0.5f, tc = 0.5f;

    foc_sincos(elec_angle, &sin_t, &cos_t);
    foc_inv_park(ud, uq, sin_t, cos_t, &u_alpha, &u_beta);
    foc_svpwm(u_alpha, u_beta, bsp_vbus_get_voltage(foc->vbus), foc->v_limit, &ta, &tb, &tc);
    foc_pwm_set_duty(foc->pwm, ta, tb, tc);
}

/* 内部辅助: 平滑拖转电角度从 start_rad 到 end_rad (步数 steps, 每步 1ms) */
static void foc_calib_sweep(foc_ctrl_t *foc, float start_rad, float end_rad, float ud, uint32_t steps_ms)
{
    for (uint32_t i = 0U; i <= steps_ms; i++) {
        float frac = (float)i / (float)steps_ms;
        float ang = start_rad + (end_rad - start_rad) * frac;
        foc_apply_elec_voltage(foc, ang, ud, 0.0f);
        HAL_Delay(1);
        (void)mt6701_update(foc->enc, 0.001f);
        bsp_led_update_state(LED_STATE_CALIBRATING, HAL_GetTick());
    }
}

void foc_core_init(foc_ctrl_t *foc, mt6701_t *enc, foc_pwm_t *pwm, bsp_vbus_t *vbus)
{
    if (foc == NULL) {
        return;
    }
    foc->enc = enc;
    foc->pwm = pwm;
    foc->vbus = vbus;
    foc->state = FOC_STATE_DISABLED;
    foc->calibrated = 0U;
    foc->sensor_dir = 1;
    foc->zero_elec_angle_rad = 0.0f;
    foc->measured_pp = 0.0f;
    foc->elec_angle_rad = 0.0f;
    foc->mech_pos_signed = 0.0f;
    foc->mech_vel_signed = 0.0f;
    foc->ud_cmd = 0.0f;
    foc->uq_cmd = 0.0f;
    foc->v_limit = FOC_VOLTAGE_FOC_LIMIT_V;
}

uint8_t foc_calibrate_sensor(foc_ctrl_t *foc)
{
    if (foc == NULL || foc->enc == NULL || foc->pwm == NULL || foc->vbus == NULL) {
        return 0U;
    }

    (void)bsp_vbus_sample(foc->vbus);
    if (bsp_vbus_get_status(foc->vbus) != VBUS_STATUS_OK) {
        foc_disable(foc);
        foc->state = FOC_STATE_FAULT;
        return 0U;
    }

    foc->state = FOC_STATE_CALIBRATING;
    foc->calibrated = 0U;
    if (foc_pwm_enable(foc->pwm) != HAL_OK) {
        foc_disable(foc);
        foc->state = FOC_STATE_FAULT;
        return 0U;
    }

    /* 1. 软升压吸合到初始电角度 0.0 rad */
    for (uint32_t i = 1U; i <= 150U; i++) {
        float ud = FOC_ALIGN_UD_V * ((float)i / 150.0f);
        foc_apply_elec_voltage(foc, 0.0f, ud, 0.0f);
        HAL_Delay(1);
        (void)mt6701_update(foc->enc, 0.001f);
        bsp_led_update_state(LED_STATE_CALIBRATING, HAL_GetTick());
    }
    HAL_Delay(120);
    (void)mt6701_update(foc->enc, 0.001f);
    float angle_start = foc->enc->total_angle_rad;

    /* 2. 先正向扫 1 个电周期判定编码器方向 (sensor_dir) 与极对数有效性 */
    foc_calib_sweep(foc, 0.0f, FOC_TWO_PI, FOC_ALIGN_UD_V, 250U);
    HAL_Delay(60);
    (void)mt6701_update(foc->enc, 0.001f);
    float angle_1e = foc->enc->total_angle_rad;

    float mech_delta = angle_1e - angle_start;
    float abs_delta = fabsf(mech_delta);
    if (abs_delta < 0.35f || abs_delta > 2.0f) {
        foc_disable(foc);
        foc->state = FOC_STATE_FAULT;
        return 0U;
    }

    foc->sensor_dir = (mech_delta > 0.0f) ? 1 : -1;

    /* 3. 全机械整圈 (7 个电周期 = 360° 机械角) 双向连续扫描圆均值标定电角度零偏:
     *    同时消除 360° 磁环偏心谐波、12N14P 齿槽谐波以及正反转轴承静摩擦滞后! */
    const float full_elec_span = (float)MOTOR_POLE_PAIRS * FOC_TWO_PI;
    const uint32_t sweep_ms = 900U;
    float sum_sin = 0.0f;
    float sum_cos = 0.0f;
    uint32_t valid_cnt = 0U;

    /* 3a: 正向扫满 1 个完整机械整圈 (2*PI -> 2*PI + 7*2*PI) */
    float mech_fwd_start = foc->enc->total_angle_rad;
    for (uint32_t i = 0U; i <= sweep_ms; i++) {
        float cmd_e = FOC_TWO_PI + full_elec_span * ((float)i / (float)sweep_ms);
        foc_apply_elec_voltage(foc, foc_wrap_0_2pi(cmd_e), FOC_ALIGN_UD_V, 0.0f);
        HAL_Delay(1);
        if (mt6701_update(foc->enc, 0.001f) != 0U) {
            /* 去掉头尾各 50ms 启停过渡段, 只在匀速段累加 */
            if (i >= 50U && i <= (sweep_ms - 50U)) {
                float raw_e = (float)foc->sensor_dir * (float)MOTOR_POLE_PAIRS * foc->enc->mech_angle_rad;
                float diff_e = foc_wrap_0_2pi(raw_e - cmd_e);
                float s = 0.0f, c = 1.0f;
                foc_sincos(diff_e, &s, &c);
                sum_sin += s;
                sum_cos += c;
                valid_cnt++;
            }
        }
        bsp_led_update_state(LED_STATE_CALIBRATING, HAL_GetTick());
    }
    float mech_fwd_end = foc->enc->total_angle_rad;
    float full_mech_delta = fabsf(mech_fwd_end - mech_fwd_start);
    if (full_mech_delta > 3.0f) {
        foc->measured_pp = full_elec_span / full_mech_delta;
    } else {
        foc->measured_pp = FOC_TWO_PI / abs_delta;
    }

    HAL_Delay(80);

    /* 3b: 反向扫回 1 个完整机械整圈 (2*PI + 7*2*PI -> 2*PI), 精确抵消动态摩擦滞后 */
    for (uint32_t i = 0U; i <= sweep_ms; i++) {
        float cmd_e = FOC_TWO_PI + full_elec_span * (1.0f - ((float)i / (float)sweep_ms));
        foc_apply_elec_voltage(foc, foc_wrap_0_2pi(cmd_e), FOC_ALIGN_UD_V, 0.0f);
        HAL_Delay(1);
        if (mt6701_update(foc->enc, 0.001f) != 0U) {
            if (i >= 50U && i <= (sweep_ms - 50U)) {
                float raw_e = (float)foc->sensor_dir * (float)MOTOR_POLE_PAIRS * foc->enc->mech_angle_rad;
                float diff_e = foc_wrap_0_2pi(raw_e - cmd_e);
                float s = 0.0f, c = 1.0f;
                foc_sincos(diff_e, &s, &c);
                sum_sin += s;
                sum_cos += c;
                valid_cnt++;
            }
        }
        bsp_led_update_state(LED_STATE_CALIBRATING, HAL_GetTick());
    }

    if (valid_cnt == 0U) {
        foc_disable(foc);
        foc->state = FOC_STATE_FAULT;
        return 0U;
    }
    foc->zero_elec_angle_rad = foc_wrap_0_2pi(atan2f(sum_sin, sum_cos));

    /* 4. 标定完成, 先卸力归零准备切入闭环 */
    foc_apply_elec_voltage(foc, 0.0f, 0.0f, 0.0f);
    foc->calibrated = 1U;
    foc->state = FOC_STATE_VOLTAGE_CLOSED_LOOP;
    foc_update_angle(foc);
    return 1U;
}

void foc_update_angle(foc_ctrl_t *foc)
{
    if (foc == NULL || foc->enc == NULL) {
        return;
    }
    float raw_elec = (float)foc->sensor_dir * (float)MOTOR_POLE_PAIRS * foc->enc->mech_angle_rad;
    foc->elec_angle_rad = foc_wrap_0_2pi(raw_elec - foc->zero_elec_angle_rad);
    foc->mech_pos_signed = (float)foc->sensor_dir * foc->enc->total_angle_rad;
    foc->mech_vel_signed = (float)foc->sensor_dir * foc->enc->pll_vel_rads;
}

void foc_set_voltage(foc_ctrl_t *foc, float ud, float uq)
{
    if (foc == NULL || foc->calibrated == 0U || foc->pwm->enabled == 0U) {
        return;
    }

    foc->ud_cmd = ud;
    foc->uq_cmd = uq;
    foc_apply_elec_voltage(foc, foc->elec_angle_rad, ud, uq);
}

void foc_disable(foc_ctrl_t *foc)
{
    if (foc == NULL) {
        return;
    }
    foc->ud_cmd = 0.0f;
    foc->uq_cmd = 0.0f;
    if (foc->pwm != NULL) {
        foc_pwm_disable(foc->pwm);
    }
    foc->state = FOC_STATE_DISABLED;
}
