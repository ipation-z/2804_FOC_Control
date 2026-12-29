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

/* Phase 4 标定与闭环电压 FOC 软件安全参数 (无限流电源下 <=2.0V 堵转最大 0.78A 安全无发热) */
#define FOC_ALIGN_UD_V              1.00f       /* d 轴吸合标定电压 (V, 电流 ~0.39A) */
#define FOC_VOLTAGE_FOC_LIMIT_V     2.00f       /* Phase 4 闭环电压模式硬上限 (V) */
#define FOC_LOOP_FREQ_HZ            5000.0f     /* Phase 4 闭环更新频率 (5 kHz, DWT 精确定时) */
#define FOC_LOOP_DT_S               (1.0f / FOC_LOOP_FREQ_HZ)

/* Phase 6 20 kHz 闭环电流环参数 (实板 5 档辨识 + 19 组零点扫频最优整定)
 * 实测含 MOS/采样电阻/导线等效回路: R_eff = 2.954 Ohm, L_eff = 0.83 mH => 真实极点 566.4 Hz
 * 控制器零点精确对消至 566.4 Hz @ 1050 Hz 带宽: Kp = 5.48 V/A, Ki = 19489 V/(A*s)
 * 2% 调节时间从 0.95ms 压缩至 0.30ms (提速 3.2 倍), 超调 ~1%, 消除凹陷拖尾 */
#define MOTOR_RS_EFF_OHM            2.954f      /* 实测整回路等效相电阻 (含 50mΩ 采样 + MOS + 导线) */
#define MOTOR_LS_EFF_H              0.00083f    /* 实测 20 kHz 高频等效相电感 (0.83 mH) */
#define FOC_CURR_LOOP_BW_HZ         1050.0f     /* 实测最优带宽 1050 Hz (零点锁定 566.4 Hz 真实极点) */
#define FOC_CURR_LOOP_I_MAX_A       1.80f       /* 放开至电机 2.0A 峰值的 90% (持续堵转请保持 <=1.0A 防烫) */
#define FOC_CURR_LOOP_V_LIMIT_V     6.50f       /* 完全放开软件电压限幅 (硬件内部按 Vbus*0.5196 锁在线性区) */
#define FOC_BEMF_FF_FLUX_WB         0.0030f     /* 反电势前馈磁链 (~90% 实测值 0.00332 Wb) */

/* Phase 7 4 kHz 高响应 2-DOF 速度环参数 (实板多轮扫频最优定参 + 带力矩前馈龙伯格速度观测器)
 * 实测机械增益 Km ≈ 11500 rad/(s^2*A), 机械极点 p_m ≈ 0.78 rad/s
 * 实测最优参数: PLL_FF=600 rad/s, Kp=0.028, Ki=2.66 (零点 zv=95 rad/s), beta=0.45
 * 全速段 (15~140 rad/s) 实测: Ts5%=15.5~20.7ms, 超调 0.4~1.3%, 电流噪声 5.6mA */
#define FOC_VEL_LOOP_DIV            5U          /* 20 kHz / 5 = 4 kHz (250 us) */
#define FOC_VEL_LOOP_DT_S           (FOC_PWM_PERIOD_S * (float)FOC_VEL_LOOP_DIV)
#define FOC_PLL_BW_RADS             600.0f      /* 带力矩前馈龙伯格观测器带宽 (~95 Hz, 零滞后+低噪) */
#define FOC_OBS_KM_FF               9000.0f     /* 观测器电磁加速度前馈增益 (~80% 实测 Km, 带负载仍稳定) */
#define FOC_VEL_KP_INIT             0.028f      /* 实测最优比例增益 A / (rad/s) */
#define FOC_VEL_KI_INIT             2.66f       /* 实测最优积分增益 A / rad (最优零点 zv = 95 rad/s ≈ 15.1 Hz) */
#define FOC_VEL_BETA_INIT           0.45f       /* 2-DOF 设定值权重 (全速段压制超调至 <1.5%, 同时保留全额抗扰刚度) */
#define FOC_VEL_IQ_LIMIT_A          1.50f       /* 速度环输出力矩电流上限 (A) */
#define FOC_VEL_MAX_RADS            220.0f      /* 安全最高角速度上限 (~2100 RPM) */

/* Phase 8 三环串级高精度位置环实测最优参数 (6 阶极点验证: f_gc=15.3Hz, PM=63.9°, 静态噪 1.7mA)
 * 内环速度闭环 36.1 Hz, 位置环引入 Kd 相位超前零点 + ±3° 末端微积分消除轴承静摩擦微差 */
#define FOC_POS_KP_INIT             105.0f      /* 实测最优位置比例增益 (1/s) */
#define FOC_POS_KI_INIT             350.0f      /* 末端 ±3° 精定位微积分增益 (1/s^2, 将 1° 微步误差压至 <0.03°) */
#define FOC_POS_KD_INIT             0.08f       /* 主动速度阻尼增益 (PM=63.9°, 0.8% 超调, 1.7mA 静音驻停) */
#define FOC_POS_VEL_LIMIT_RADS      120.0f      /* 位置模式默认最高转速 (~1146 RPM) */
#define FOC_POS_ACCEL_LIMIT_RADS2   2000.0f     /* 默认梯形轨迹加速度 (平滑无过冲, 设 PACC=0 可切纯阶跃模式) */

#ifdef __cplusplus
}
#endif

#endif /* FOC_CONFIG_H */
