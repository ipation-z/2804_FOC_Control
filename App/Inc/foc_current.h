#ifndef FOC_CURRENT_H
#define FOC_CURRENT_H

#include "stm32g4xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    ADC_HandleTypeDef *hadc1;
    ADC_HandleTypeDef *hadc2;
    OPAMP_HandleTypeDef *hopamp1;
    OPAMP_HandleTypeDef *hopamp2;
    OPAMP_HandleTypeDef *hopamp3;
    TIM_HandleTypeDef *htim1;

    /* 硬件映射: U=OPAMP3(ADC2_JDR2), V=OPAMP2(ADC2_JDR1), W=OPAMP1(ADC1_JDR1) */
    volatile uint16_t raw_u;
    volatile uint16_t raw_v;
    volatile uint16_t raw_w;

    /* 零电流偏置 (理论值 ~2048 对应 1.65V) */
    float offset_u;
    float offset_v;
    float offset_w;

    /* 零偏校准累加器 (ISR 内累积) */
    volatile uint8_t calib_active;
    volatile uint32_t calib_target;
    volatile uint32_t calib_count;
    volatile uint32_t calib_sum_u;
    volatile uint32_t calib_sum_v;
    volatile uint32_t calib_sum_w;
    volatile uint8_t calibrated;

    /* 换算后三相电流 (A, 正号=由半桥流出进入电机绕组) */
    volatile float iu;
    volatile float iv;
    volatile float iw;
    volatile float i_sum;       /* 理论应接近 0, 用来验证三相采样平衡度 */

    /* Clarke / Park 电流 */
    volatile float i_alpha;
    volatile float i_beta;
    volatile float id;
    volatile float iq;
    volatile float id_filt;     /* 低通平滑值便于 VOFA+ 观察 */
    volatile float iq_filt;

    /* 保护与统计 */
    volatile uint8_t ocp_tripped;
    volatile uint8_t ocp_consec;
    volatile uint32_t isr_count;
} foc_current_t;

HAL_StatusTypeDef foc_current_init(foc_current_t *curr,
                                   ADC_HandleTypeDef *hadc1,
                                   ADC_HandleTypeDef *hadc2,
                                   OPAMP_HandleTypeDef *hopamp1,
                                   OPAMP_HandleTypeDef *hopamp2,
                                   OPAMP_HandleTypeDef *hopamp3,
                                   TIM_HandleTypeDef *htim1);

/**
 * @brief 在 PWM 关断零电流状态下采集 samples 帧(如 1024 帧 ≈ 51ms)完成三相零偏校准
 * @return 1=校准成功且零点在合理区间, 0=超时或零点异常
 */
uint8_t foc_current_calibrate_offsets(foc_current_t *curr, uint32_t samples);

/**
 * @brief 在 20 kHz ADC2 注入完成中断里调用, 读取三相原始码并换算电流与过流检查
 * @return 1=正常且已校准, 0=校准中或触发过流
 */
uint8_t foc_current_isr_sample(foc_current_t *curr);

/**
 * @brief 在 20 kHz 中断里结合当前电角度 (sin_t, cos_t) 计算 Id / Iq
 */
void foc_current_update_dq(foc_current_t *curr, float sin_t, float cos_t);

#ifdef __cplusplus
}
#endif

#endif /* FOC_CURRENT_H */
