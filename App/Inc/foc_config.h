#ifndef FOC_CONFIG_H
#define FOC_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 1. 2804 无刷电机参数 (来自电机实测规格表: 12N14P, 220KV)
 * ============================================================================ */
#define MOTOR_POLE_PAIRS            7U          /* 极对数 Pp (12N14P) */
#define MOTOR_RS_OHM                2.55f       /* 相电阻 Rs (Ohm), 线电阻 5.1 Ohm */
#define MOTOR_LS_H                  0.0009f     /* 相电感 Ls (H), 0.9 mH (线电感 1.8 mH) */
#define MOTOR_FLUX_WB               0.0035f     /* 永磁体磁链 (Wb) */
#define MOTOR_KV                    220.0f      /* KV 值 (RPM/V) */
#define MOTOR_KT_NM_PER_A           0.0434f     /* 扭矩常数 Kt = Ke (Nm/A) */
#define MOTOR_INERTIA_KGM2          3.7e-6f     /* 转子转动惯量 J (3700 g*mm^2) */

#define MOTOR_VBUS_NOMINAL_V        12.0f       /* 额定供电电压 (V) */
#define MOTOR_CURRENT_RATED_A       0.5f        /* 额定电流 (A), 1A 以内温升正常 */
#define MOTOR_CURRENT_CONT_MAX_A    1.0f        /* 持续温升正常上限 (A) */
#define MOTOR_CURRENT_PEAK_MAX_A    2.0f        /* 峰值允许相电流上限 (A) */
#define MOTOR_CURRENT_OCP_A         2.6f        /* 软件瞬时过流保护阈值 (A) */

/* ============================================================================
 * 2. 硬件板级参数 (2026BJTU 2804FOC驱动原理图)
 * ============================================================================ */
#define BOARD_VDDA_V                3.3f        /* ADC 参考电压 VREF+ = VDDA */
#define BOARD_ADC_MAX_COUNTS        4095.0f     /* 12-bit ADC 满量程 */

/* 母线电压采样: PA0 (ADC1_IN1), R38 = 100kOhm, R39 = 20kOhm => 分压比 1/6 */
#define BOARD_VBUS_R_HIGH_OHM       100000.0f
#define BOARD_VBUS_R_LOW_OHM        20000.0f
#define BOARD_VBUS_DIV_RATIO        ((BOARD_VBUS_R_HIGH_OHM + BOARD_VBUS_R_LOW_OHM) / BOARD_VBUS_R_LOW_OHM)
#define BOARD_VBUS_UVP_V            7.0f        /* 欠压保护阈值 (V) */
#define BOARD_VBUS_OVP_V            15.5f       /* 过压保护阈值 (V), 保护 SMBJ15A TVS */

/* 下桥臂三电阻电流采样: R25/26/27 = 50mOhm, R42..44 = 1k, R45..47 = 15k, OPAMP PGA = 8 */
#define BOARD_SHUNT_OHM             0.05f
#define BOARD_OPAMP_PGA_GAIN        8.0f
#define BOARD_OPAMP_ATTEN           (15.0f / 16.0f)
#define BOARD_CURRENT_EFF_GAIN      (BOARD_OPAMP_PGA_GAIN * BOARD_OPAMP_ATTEN) /* 7.5 V/V */
#define BOARD_CURRENT_V_PER_A       (BOARD_SHUNT_OHM * BOARD_CURRENT_EFF_GAIN) /* 0.375 V/A */

/* TIM1 PWM 参数: 170 MHz, Center-Aligned Mode 1, ARR = 4249 => 20 kHz */
#define FOC_PWM_FREQ_HZ             20000.0f
#define FOC_PWM_PERIOD_S            (1.0f / FOC_PWM_FREQ_HZ)
#define FOC_TIM1_ARR                4249U
#define FOC_PWM_DUTY_MIN            0.05f       /* 最小占空比: 保障下管采样窗口与自举电容充电 */
#define FOC_PWM_DUTY_MAX            0.95f       /* 最大占空比: 防止自举电容掉电烧上管 */

/* Phase 3 无限流电源软件安全保护参数 (2804 相电阻 2.55Ohm: <=2.0V => 堵转最大 <=0.78A, 1A内温升正常) */
#define FOC_OPENLOOP_V_LIMIT_V      2.0f        /* 开环相电压绝对硬上限 (V) */
#define FOC_OPENLOOP_UQ_LOW_V       0.80f       /* 低速档电压 (V, 堵转 <= 0.31A) */
#define FOC_OPENLOOP_UQ_MID_V       1.15f       /* 中速档电压 (V, 堵转 <= 0.45A) */
#define FOC_OPENLOOP_UQ_HIGH_V      1.75f       /* 高速档电压 (V, 堵转 <= 0.69A) */
#define FOC_OPENLOOP_VEL_LOW_RADS   2.0f        /* 低速档: 2 rad/s  (~19 RPM) */
#define FOC_OPENLOOP_VEL_MID_RADS   12.0f       /* 中速档: 12 rad/s (~115 RPM) */
#define FOC_OPENLOOP_VEL_HIGH_RADS  35.0f       /* 高速档: 35 rad/s (~334 RPM) */
#define FOC_OPENLOOP_ACCEL_RADS2    12.0f       /* 开环平滑加减速斜率 (rad/s^2, 防止提速失步) */
#define FOC_OPENLOOP_RAMP_S         0.8f        /* 软启动升压时间 (s) */

#ifdef __cplusplus
}
#endif

#endif /* FOC_CONFIG_H */
