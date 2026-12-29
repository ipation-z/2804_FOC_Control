#ifndef FOC_MATH_H
#define FOC_MATH_H

#include "stm32g4xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FOC_PI              3.14159265359f
#define FOC_TWO_PI          6.28318530718f
#define FOC_INV_PI          0.31830988618f
#define FOC_SQRT3_BY_2      0.86602540378f
#define FOC_ONE_BY_SQRT3    0.57735026919f

/**
 * @brief 配置 STM32G4 硬件 CORDIC 为单次写入同步输出 (cos, sin) 模式 (6 周期 24-bit 精度)
 */
HAL_StatusTypeDef foc_cordic_init(CORDIC_HandleTypeDef *hcordic);

/**
 * @brief 使用硬件 CORDIC 高速计算 sin(angle_rad) 与 cos(angle_rad)
 */
void foc_sincos(float angle_rad, float *sin_out, float *cos_out);

/**
 * @brief 角度归一化到 [0, 2*PI)
 */
float foc_wrap_0_2pi(float angle_rad);

/**
 * @brief 角度归一化到 [-PI, +PI)
 */
float foc_wrap_pm_pi(float angle_rad);

/**
 * @brief 反 Park 变换: (Ud, Uq) -> (U_alpha, U_beta)
 */
void foc_inv_park(float ud, float uq, float sin_t, float cos_t,
                  float *u_alpha, float *u_beta);

/**
 * @brief 三相等幅值 Clarke 变换: (Iu, Iv, Iw) -> (I_alpha, I_beta)
 */
void foc_clarke(float iu, float iv, float iw,
                float *i_alpha, float *i_beta);

/**
 * @brief Park 变换: (I_alpha, I_beta) -> (Id, Iq)
 */
void foc_park(float i_alpha, float i_beta, float sin_t, float cos_t,
              float *id, float *iq);

/**
 * @brief 7 段式 SVPWM (零序中点注入法, 等价经典扇区 7 段式马鞍波)
 * @param u_alpha   alpha 轴相电压 (V)
 * @param u_beta    beta 轴相电压 (V)
 * @param vbus      当前母线电压 (V)
 * @param v_limit   软件安全相电压模长硬上限 (V)
 * @param ta,tb,tc  输出三相占空比 [FOC_PWM_DUTY_MIN, FOC_PWM_DUTY_MAX]
 */
void foc_svpwm(float u_alpha, float u_beta, float vbus, float v_limit,
               float *ta, float *tb, float *tc);

#ifdef __cplusplus
}
#endif

#endif /* FOC_MATH_H */
