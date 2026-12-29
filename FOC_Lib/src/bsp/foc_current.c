#include "foc_current.h"
#include "foc_config.h"
#include "foc_math.h"
#include <math.h>

/* 1 LSB 对应相电流 (A/count) = (3.3 / 4095) / 0.375 ≈ 0.00214896 A/LSB */
static const float k_amps_per_count = (BOARD_VDDA_V / BOARD_ADC_MAX_COUNTS) / BOARD_CURRENT_V_PER_A;

HAL_StatusTypeDef foc_current_init(foc_current_t *curr,
                                   ADC_HandleTypeDef *hadc1,
                                   ADC_HandleTypeDef *hadc2,
                                   OPAMP_HandleTypeDef *hopamp1,
                                   OPAMP_HandleTypeDef *hopamp2,
                                   OPAMP_HandleTypeDef *hopamp3,
                                   TIM_HandleTypeDef *htim1)
{
    if (curr == NULL || hadc1 == NULL || hadc2 == NULL ||
        hopamp1 == NULL || hopamp2 == NULL || hopamp3 == NULL || htim1 == NULL) {
        return HAL_ERROR;
    }

    curr->hadc1 = hadc1;
    curr->hadc2 = hadc2;
    curr->hopamp1 = hopamp1;
    curr->hopamp2 = hopamp2;
    curr->hopamp3 = hopamp3;
    curr->htim1 = htim1;

    curr->raw_u = 2048U;
    curr->raw_v = 2048U;
    curr->raw_w = 2048U;
    curr->offset_u = 2048.0f;
    curr->offset_v = 2048.0f;
    curr->offset_w = 2048.0f;

    curr->calib_active = 0U;
    curr->calib_target = 0U;
    curr->calib_count = 0U;
    curr->calib_sum_u = 0U;
    curr->calib_sum_v = 0U;
    curr->calib_sum_w = 0U;
    curr->calibrated = 0U;

    curr->iu = 0.0f;
    curr->iv = 0.0f;
    curr->iw = 0.0f;
    curr->i_sum = 0.0f;
    curr->i_alpha = 0.0f;
    curr->i_beta = 0.0f;
    curr->id = 0.0f;
    curr->iq = 0.0f;
    curr->id_filt = 0.0f;
    curr->iq_filt = 0.0f;

    curr->ocp_tripped = 0U;
    curr->ocp_consec = 0U;
    curr->isr_count = 0U;

    /* 1. 校准 ADC2 (ADC1 已在 bsp_vbus_init 中校准) */
    if (HAL_ADCEx_Calibration_Start(curr->hadc2, ADC_SINGLE_ENDED) != HAL_OK) {
        return HAL_ERROR;
    }

    /* 2. 启动内部三路运放 (PGA Gain=8, 内部直连 ADC) 并等待偏置稳定至 1.65V */
    if (HAL_OPAMP_Start(curr->hopamp1) != HAL_OK) return HAL_ERROR;
    if (HAL_OPAMP_Start(curr->hopamp2) != HAL_OK) return HAL_ERROR;
    if (HAL_OPAMP_Start(curr->hopamp3) != HAL_OK) return HAL_ERROR;
    HAL_Delay(5);

    /* 3. 启动同步注入采样: ADC1 无中断, 仅 ADC2 开注入完成中断 (ADC2 有 2 个通道后完成) */
    if (HAL_ADCEx_InjectedStart(curr->hadc1) != HAL_OK) return HAL_ERROR;
    if (HAL_ADCEx_InjectedStart_IT(curr->hadc2) != HAL_OK) return HAL_ERROR;

    /* 4. 仅启动 TIM1_CH4 (No Output) 开始以 20 kHz 触发 ADC1/2 注入采样, CH1/2/3 此时保持关断 */
    if (HAL_TIM_PWM_Start(curr->htim1, TIM_CHANNEL_4) != HAL_OK) return HAL_ERROR;

    return HAL_OK;
}

uint8_t foc_current_calibrate_offsets(foc_current_t *curr, uint32_t samples)
{
    if (curr == NULL || samples == 0U) {
        return 0U;
    }

    curr->calibrated = 0U;
    curr->calib_sum_u = 0U;
    curr->calib_sum_v = 0U;
    curr->calib_sum_w = 0U;
    curr->calib_count = 0U;
    curr->calib_target = samples;
    curr->calib_active = 1U;

    uint32_t start_ms = HAL_GetTick();
    while (curr->calib_active != 0U) {
        if ((HAL_GetTick() - start_ms) > 500U) {
            curr->calib_active = 0U;
            return 0U;
        }
    }

    curr->offset_u = (float)curr->calib_sum_u / (float)samples;
    curr->offset_v = (float)curr->calib_sum_v / (float)samples;
    curr->offset_w = (float)curr->calib_sum_w / (float)samples;

    /* 校验零偏合理范围 (15k/1k/PGA8 理论 2048, 允许宽容区间 [1500, 2600]) */
    if (curr->offset_u < 1500.0f || curr->offset_u > 2600.0f ||
        curr->offset_v < 1500.0f || curr->offset_v > 2600.0f ||
        curr->offset_w < 1500.0f || curr->offset_w > 2600.0f) {
        return 0U;
    }

    curr->calibrated = 1U;
    return 1U;
}

uint8_t foc_current_isr_sample(foc_current_t *curr)
{
    /* 严格对应原理图映射:
     * U 相 (VS1, R25) -> OPAMP3 -> ADC2 Injected Rank 2 (JDR2)
     * V 相 (VS2, R26) -> OPAMP2 -> ADC2 Injected Rank 1 (JDR1)
     * W 相 (VS3, R27) -> OPAMP1 -> ADC1 Injected Rank 1 (JDR1)
     */
    uint16_t rw = (uint16_t)curr->hadc1->Instance->JDR1;
    uint16_t rv = (uint16_t)curr->hadc2->Instance->JDR1;
    uint16_t ru = (uint16_t)curr->hadc2->Instance->JDR2;

    curr->raw_u = ru;
    curr->raw_v = rv;
    curr->raw_w = rw;
    curr->isr_count++;

    if (curr->calib_active != 0U) {
        curr->calib_sum_u += ru;
        curr->calib_sum_v += rv;
        curr->calib_sum_w += rw;
        curr->calib_count++;
        if (curr->calib_count >= curr->calib_target) {
            curr->calib_active = 0U;
        }
        return 0U;
    }

    if (curr->calibrated == 0U) {
        return 0U;
    }

    /* 下桥臂续流电流方向推导:
     * 相电流 > 0 (流出半桥进入电机) 时, 续流经 GND -> 采样电阻 -> 下管 -> 电机,
     * 采样电阻高端相对 GND 为负压, 因此 ADC 读数低于零偏: I = (offset - raw) * k
     */
    float iu = (curr->offset_u - (float)ru) * k_amps_per_count;
    float iv = (curr->offset_v - (float)rv) * k_amps_per_count;
    float iw = (curr->offset_w - (float)rw) * k_amps_per_count;

    curr->iu = iu;
    curr->iv = iv;
    curr->iw = iw;
    curr->i_sum = iu + iv + iw;

    /* 瞬时软件过流保护 (连续 3 帧超过 2.6A 触发锁存, 抗单点毛刺) */
    if (fabsf(iu) > MOTOR_CURRENT_OCP_A ||
        fabsf(iv) > MOTOR_CURRENT_OCP_A ||
        fabsf(iw) > MOTOR_CURRENT_OCP_A) {
        if (curr->ocp_consec < 3U) {
            curr->ocp_consec++;
        }
        if (curr->ocp_consec >= 3U) {
            curr->ocp_tripped = 1U;
            return 0U;
        }
    } else {
        curr->ocp_consec = 0U;
    }

    return (curr->ocp_tripped == 0U) ? 1U : 0U;
}

void foc_current_update_dq(foc_current_t *curr, float sin_t, float cos_t)
{
    float ia = 0.0f, ib = 0.0f;
    float id = 0.0f, iq = 0.0f;

    foc_clarke(curr->iu, curr->iv, curr->iw, &ia, &ib);
    foc_park(ia, ib, sin_t, cos_t, &id, &iq);

    curr->i_alpha = ia;
    curr->i_beta = ib;
    curr->id = id;
    curr->iq = iq;

    /* 一阶低通平滑 (20kHz 下 alpha=0.02 => 截止约 64 Hz), 仅用于 VOFA+ 清晰观测 */
    curr->id_filt += 0.02f * (id - curr->id_filt);
    curr->iq_filt += 0.02f * (iq - curr->iq_filt);
}
