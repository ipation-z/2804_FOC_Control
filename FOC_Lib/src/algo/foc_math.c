#include "foc_math.h"
#include "foc_config.h"
#include <math.h>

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

float foc_wrap_0_2pi(float angle_rad)
{
    angle_rad = fmodf(angle_rad, FOC_TWO_PI);
    if (angle_rad < 0.0f) {
        angle_rad += FOC_TWO_PI;
    }
    return angle_rad;
}

float foc_wrap_pm_pi(float angle_rad)
{
    angle_rad = foc_wrap_0_2pi(angle_rad);
    if (angle_rad >= FOC_PI) {
        angle_rad -= FOC_TWO_PI;
    }
    return angle_rad;
}

HAL_StatusTypeDef foc_cordic_init(CORDIC_HandleTypeDef *hcordic)
{
    if (hcordic == NULL) {
        return HAL_ERROR;
    }

    CORDIC_ConfigTypeDef cfg = {0};
    cfg.Function  = CORDIC_FUNCTION_COSINE;   /* 输出顺序: RDATA[0]=cos, RDATA[1]=sin */
    cfg.Scale     = CORDIC_SCALE_0;
    cfg.InSize    = CORDIC_INSIZE_32BITS;     /* q1.31 输入 */
    cfg.OutSize   = CORDIC_OUTSIZE_32BITS;    /* q1.31 输出 */
    cfg.NbWrite   = CORDIC_NBWRITE_1;         /* 仅写角度, 模长默认 1.0 (0x7FFFFFFF) */
    cfg.NbRead    = CORDIC_NBREAD_2;          /* 一次连读 cos 与 sin */
    cfg.Precision = CORDIC_PRECISION_6CYCLES; /* 24-bit 浮点级精度 (~35ns @ 170MHz) */

    return HAL_CORDIC_Configure(hcordic, &cfg);
}

void foc_sincos(float angle_rad, float *sin_out, float *cos_out)
{
    /* 1. 归一化到 [-PI, +PI) 并映射到 q1.31 [-1, +1) */
    float norm = foc_wrap_pm_pi(angle_rad) * FOC_INV_PI;
    float scaled = norm * 2147483648.0f;
    if (scaled >= 2147483647.0f) {
        scaled = 2147483647.0f;
    } else if (scaled <= -2147483648.0f) {
        scaled = -2147483648.0f;
    }
    int32_t q31_angle = (int32_t)scaled;

    /* 2. 写 CORDIC WDATA 启动硬件计算; 读 RDATA 硬件自动零开销等待就绪 */
    CORDIC->WDATA = (uint32_t)q31_angle;
    int32_t q31_cos = (int32_t)CORDIC->RDATA;
    int32_t q31_sin = (int32_t)CORDIC->RDATA;

    const float q31_to_f = 4.6566128730773926e-10f; /* 1.0 / 2^31 */
    if (cos_out != NULL) {
        *cos_out = (float)q31_cos * q31_to_f;
    }
    if (sin_out != NULL) {
        *sin_out = (float)q31_sin * q31_to_f;
    }
}

void foc_inv_park(float ud, float uq, float sin_t, float cos_t,
                  float *u_alpha, float *u_beta)
{
    *u_alpha = (ud * cos_t) - (uq * sin_t);
    *u_beta  = (ud * sin_t) + (uq * cos_t);
}

void foc_clarke(float iu, float iv, float iw,
                float *i_alpha, float *i_beta)
{
    /* 等幅值三相对称 Clarke 变换 (天然抑制共模零序噪声) */
    *i_alpha = (2.0f * iu - iv - iw) * 0.3333333333f;
    *i_beta  = (iv - iw) * FOC_ONE_BY_SQRT3;
}

void foc_park(float i_alpha, float i_beta, float sin_t, float cos_t,
              float *id, float *iq)
{
    *id = (i_alpha * cos_t) + (i_beta * sin_t);
    *iq = (-i_alpha * sin_t) + (i_beta * cos_t);
}

void foc_svpwm(float u_alpha, float u_beta, float vbus, float v_limit,
               float *ta, float *tb, float *tc)
{
    if (vbus < 1.0f) {
        *ta = 0.5f;
        *tb = 0.5f;
        *tc = 0.5f;
        return;
    }

    /* 1. 电压矢量圆限幅: 取 0.90*Vbus/sqrt(3) 与软件安全限压 v_limit 的较小值 */
    float max_mod = vbus * (0.90f * FOC_ONE_BY_SQRT3);
    if (v_limit > 0.0f && v_limit < max_mod) {
        max_mod = v_limit;
    }

    float mag_sq = (u_alpha * u_alpha) + (u_beta * u_beta);
    float max_sq = max_mod * max_mod;
    if (mag_sq > max_sq) {
        float scale = max_mod / sqrtf(mag_sq);
        u_alpha *= scale;
        u_beta  *= scale;
    }

    /* 2. 逆 Clarke 变换 */
    float ua = u_alpha;
    float ub = (-0.5f * u_alpha) + (FOC_SQRT3_BY_2 * u_beta);
    float uc = (-0.5f * u_alpha) - (FOC_SQRT3_BY_2 * u_beta);

    /* 3. 7 段式 SVPWM 零序分量注入 (马鞍波) */
    float u_max = ua;
    if (ub > u_max) u_max = ub;
    if (uc > u_max) u_max = uc;

    float u_min = ua;
    if (ub < u_min) u_min = ub;
    if (uc < u_min) u_min = uc;

    float u_zero = -0.5f * (u_max + u_min);

    float inv_vbus = 1.0f / vbus;
    *ta = clampf(0.5f + ((ua + u_zero) * inv_vbus), FOC_PWM_DUTY_MIN, FOC_PWM_DUTY_MAX);
    *tb = clampf(0.5f + ((ub + u_zero) * inv_vbus), FOC_PWM_DUTY_MIN, FOC_PWM_DUTY_MAX);
    *tc = clampf(0.5f + ((uc + u_zero) * inv_vbus), FOC_PWM_DUTY_MIN, FOC_PWM_DUTY_MAX);
}
