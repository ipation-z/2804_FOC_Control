#include "foc_pwm.h"
#include "foc_config.h"

static inline float clamp_duty(float d)
{
    if (d < FOC_PWM_DUTY_MIN) {
        return FOC_PWM_DUTY_MIN;
    }
    if (d > FOC_PWM_DUTY_MAX) {
        return FOC_PWM_DUTY_MAX;
    }
    return d;
}

void foc_pwm_init(foc_pwm_t *pwm, TIM_HandleTypeDef *htim)
{
    if (pwm == NULL) {
        return;
    }
    pwm->htim = htim;
    pwm->enabled = 0U;
    pwm->duty_a = 0.5f;
    pwm->duty_b = 0.5f;
    pwm->duty_c = 0.5f;

    if (htim != NULL) {
        __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_1, 0U);
        __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_2, 0U);
        __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_3, 0U);
    }
}

HAL_StatusTypeDef foc_pwm_enable(foc_pwm_t *pwm)
{
    if (pwm == NULL || pwm->htim == NULL) {
        return HAL_ERROR;
    }
    if (pwm->enabled != 0U) {
        return HAL_OK;
    }

    /* 启动瞬间三相先给 50% (相间零压差), 无冲击平顺切入 */
    foc_pwm_set_duty(pwm, 0.5f, 0.5f, 0.5f);

    if (HAL_TIM_PWM_Start(pwm->htim, TIM_CHANNEL_1) != HAL_OK) return HAL_ERROR;
    if (HAL_TIMEx_PWMN_Start(pwm->htim, TIM_CHANNEL_1) != HAL_OK) return HAL_ERROR;
    if (HAL_TIM_PWM_Start(pwm->htim, TIM_CHANNEL_2) != HAL_OK) return HAL_ERROR;
    if (HAL_TIMEx_PWMN_Start(pwm->htim, TIM_CHANNEL_2) != HAL_OK) return HAL_ERROR;
    if (HAL_TIM_PWM_Start(pwm->htim, TIM_CHANNEL_3) != HAL_OK) return HAL_ERROR;
    if (HAL_TIMEx_PWMN_Start(pwm->htim, TIM_CHANNEL_3) != HAL_OK) return HAL_ERROR;
    if (HAL_TIM_PWM_Start(pwm->htim, TIM_CHANNEL_4) != HAL_OK) return HAL_ERROR;

    pwm->enabled = 1U;
    return HAL_OK;
}

void foc_pwm_disable(foc_pwm_t *pwm)
{
    if (pwm == NULL || pwm->htim == NULL) {
        return;
    }

    (void)HAL_TIM_PWM_Stop(pwm->htim, TIM_CHANNEL_1);
    (void)HAL_TIMEx_PWMN_Stop(pwm->htim, TIM_CHANNEL_1);
    (void)HAL_TIM_PWM_Stop(pwm->htim, TIM_CHANNEL_2);
    (void)HAL_TIMEx_PWMN_Stop(pwm->htim, TIM_CHANNEL_2);
    (void)HAL_TIM_PWM_Stop(pwm->htim, TIM_CHANNEL_3);
    (void)HAL_TIMEx_PWMN_Stop(pwm->htim, TIM_CHANNEL_3);
    (void)HAL_TIM_PWM_Stop(pwm->htim, TIM_CHANNEL_4);

    __HAL_TIM_SET_COMPARE(pwm->htim, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COMPARE(pwm->htim, TIM_CHANNEL_2, 0U);
    __HAL_TIM_SET_COMPARE(pwm->htim, TIM_CHANNEL_3, 0U);

    pwm->duty_a = 0.0f;
    pwm->duty_b = 0.0f;
    pwm->duty_c = 0.0f;
    pwm->enabled = 0U;
}

void foc_pwm_set_duty(foc_pwm_t *pwm, float ta, float tb, float tc)
{
    if (pwm == NULL || pwm->htim == NULL) {
        return;
    }

    ta = clamp_duty(ta);
    tb = clamp_duty(tb);
    tc = clamp_duty(tc);

    pwm->duty_a = ta;
    pwm->duty_b = tb;
    pwm->duty_c = tc;

    const float arr_f = (float)FOC_TIM1_ARR;
    pwm->htim->Instance->CCR1 = (uint32_t)(ta * arr_f + 0.5f);
    pwm->htim->Instance->CCR2 = (uint32_t)(tb * arr_f + 0.5f);
    pwm->htim->Instance->CCR3 = (uint32_t)(tc * arr_f + 0.5f);
}
