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

/* 内部辅助: 静止保持 hold_ms 并在末尾采集 64 次均值电角度 (圆均值避免跨 0° 误差) */
static float foc_calib_hold_and_measure_elec(foc_ctrl_t *foc, float hold_elec_rad, float ud, uint32_t hold_ms)
{
    foc_apply_elec_voltage(foc, hold_elec_rad, ud, 0.0f);
    for (uint32_t i = 0U; i < hold_ms; i++) {
        HAL_Delay(1);
        (void)mt6701_update(foc->enc, 0.001f);
        bsp_led_update_state(LED_STATE_CALIBRATING, HAL_GetTick());
    }

    float sum_sin = 0.0f;
    float sum_cos = 0.0f;
    uint32_t valid = 0U;
    for (uint32_t i = 0U; i < 64U; i++) {
        if (mt6701_update(foc->enc, 0.001f) != 0U) {
            float raw_e = foc_wrap_0_2pi((float)foc->sensor_dir * (float)MOTOR_POLE_PAIRS * foc->enc->mech_angle_rad);
            float s = 0.0f, c = 1.0f;
            foc_sincos(raw_e, &s, &c);
            sum_sin += s;
            sum_cos += c;
            valid++;
        }
        HAL_Delay(1);
    }

    if (valid == 0U) {
        return 0.0f;
    }
    return foc_wrap_0_2pi(atan2f(sum_sin, sum_cos));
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

    /* 1. 软升压吸合到初始电角度 -PI/2 */
    for (uint32_t i = 1U; i <= 150U; i++) {
        float ud = FOC_ALIGN_UD_V * ((float)i / 150.0f);
        foc_apply_elec_voltage(foc, -0.5f * FOC_PI, ud, 0.0f);
        HAL_Delay(1);
        (void)mt6701_update(foc->enc, 0.001f);
        bsp_led_update_state(LED_STATE_CALIBRATING, HAL_GetTick());
    }
    HAL_Delay(150);
    (void)mt6701_update(foc->enc, 0.001f);
    float angle_start = foc->enc->total_angle_rad;

    /* 2. 正向平滑扫过 1 个完整电周期 (-PI/2 -> +3*PI/2), 自动判定方向与校验极对数 */
    foc_calib_sweep(foc, -0.5f * FOC_PI, 1.5f * FOC_PI, FOC_ALIGN_UD_V, 400U);
    HAL_Delay(100);
    (void)mt6701_update(foc->enc, 0.001f);
    float angle_end = foc->enc->total_angle_rad;

    float mech_delta = angle_end - angle_start;
    float abs_delta = fabsf(mech_delta);
    /* 7 对极 1 个电周期理论机械角为 2*PI/7 ≈ 0.8976 rad, 放宽到 [0.35, 2.0] rad 判有效性 */
    if (abs_delta < 0.35f || abs_delta > 2.0f) {
        foc_disable(foc);
        foc->state = FOC_STATE_FAULT;
        return 0U;
    }

    foc->sensor_dir = (mech_delta > 0.0f) ? 1 : -1;
    foc->measured_pp = FOC_TWO_PI / abs_delta;

    /* 3. 双向对齐电角度 0.0 rad 消除轴承静摩擦与齿槽磁滞误差 */
    /* 3a: 从 +3*PI/2 回到 +2*PI (= 0 rad, 正向逼近) */
    foc_calib_sweep(foc, 1.5f * FOC_PI, 2.0f * FOC_PI, FOC_ALIGN_UD_V, 150U);
    float zero_fwd = foc_calib_hold_and_measure_elec(foc, 0.0f, FOC_ALIGN_UD_V, 250U);

    /* 3b: 先往正方向越过到 +PI/2, 再反向回到 0.0 rad (反向逼近) */
    foc_calib_sweep(foc, 0.0f, 0.5f * FOC_PI, FOC_ALIGN_UD_V, 150U);
    foc_calib_sweep(foc, 0.5f * FOC_PI, 0.0f, FOC_ALIGN_UD_V, 150U);
    float zero_rev = foc_calib_hold_and_measure_elec(foc, 0.0f, FOC_ALIGN_UD_V, 250U);

    /* 3c: 取两次对齐的圆周中点作为最终零电角度偏置 */
    float diff = foc_wrap_pm_pi(zero_rev - zero_fwd);
    foc->zero_elec_angle_rad = foc_wrap_0_2pi(zero_fwd + 0.5f * diff);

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
