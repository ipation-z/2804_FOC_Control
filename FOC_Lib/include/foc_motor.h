#ifndef FOC_MOTOR_H
#define FOC_MOTOR_H

#include "stm32g4xx_hal.h"
#include "foc_config.h"
#include "bsp/bsp_led.h"
#include "bsp/bsp_vbus.h"
#include "bsp/foc_pwm.h"
#include "bsp/foc_current.h"
#include "bsp/mt6701.h"
#include "algo/foc_math.h"
#include "algo/foc_core.h"
#include "algo/foc_current_loop.h"
#include "algo/foc_vel_loop.h"
#include "algo/foc_pos_loop.h"
#include "diag/foc_scope.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 电机控制模式枚举
 */
typedef enum {
    FOC_MODE_DISABLED = 0U,     /* 失能 (关断 6 路功率管, 自由滑行) */
    FOC_MODE_TORQUE   = 1U,     /* 电流/力矩闭环 (20 kHz Id/Iq PI) */
    FOC_MODE_VELOCITY = 2U,     /* 速度-电流双环 (4 kHz 2-DOF 速度环 -> 20 kHz 电流环) */
    FOC_MODE_POSITION = 3U,     /* 位置-速度-电流三环 (4 kHz 轨迹位置+速度 -> 20 kHz 电流环) */
} foc_motor_mode_t;

/**
 * @brief 底层故障状态位掩码 (支持组合故障)
 */
typedef enum {
    FOC_FAULT_NONE       = 0x00U,
    FOC_FAULT_NOT_CAL    = 0x01U,   /* 尚未完成零偏或电角度标定 */
    FOC_FAULT_VBUS_UVP   = 0x02U,   /* 母线欠压 */
    FOC_FAULT_VBUS_OVP   = 0x04U,   /* 母线过压 */
    FOC_FAULT_OCP        = 0x08U,   /* 软件瞬时过流锁存 */
} foc_motor_fault_t;

/**
 * @brief 板级外设句柄注入结构体 (由上层 main.c 传入, 实现驱动库与 CubeMX 解耦)
 */
typedef struct {
    ADC_HandleTypeDef    *hadc1;
    ADC_HandleTypeDef    *hadc2;
    CORDIC_HandleTypeDef *hcordic;
    OPAMP_HandleTypeDef  *hopamp1;
    OPAMP_HandleTypeDef  *hopamp2;
    OPAMP_HandleTypeDef  *hopamp3;
    SPI_HandleTypeDef    *hspi_enc;
    TIM_HandleTypeDef    *htim_pwm;
    GPIO_TypeDef         *enc_cs_port;
    uint16_t              enc_cs_pin;
} foc_motor_hw_t;

/**
 * @brief 电机运行时只读状态快照 (供 VOFA+ / CAN / 上层状态机统一读取)
 */
typedef struct {
    foc_motor_mode_t mode;
    uint8_t          enabled;
    uint8_t          calibrated;
    uint32_t         fault_flags;

    float vbus_v;               /* 母线电压 (V) */
    float pos_rad;              /* 扣零后连续多圈机械角 (rad) */
    float pos_deg;              /* 扣零后连续多圈机械角 (°) */
    float pos_target_deg;       /* 位置目标角度 (°) */
    float pos_err_deg;          /* 位置误差 (°) */
    float vel_rads;             /* 对齐后机械角速度 (rad/s) */
    float vel_ref_rads;         /* 速度参考角速度 (rad/s) */
    float iq_ref_a;             /* 目标 q 轴电流 (A) */
    float iq_filt_a;            /* 实测平滑 q 轴电流 (A) */
    float id_filt_a;            /* 实测平滑 d 轴电流 (A) */
    float uq_out_v;             /* q 轴输出电压 (V) */
    uint32_t enc_crc_err;       /* 编码器累计 CRC 校验失败计数 */
} foc_motor_status_t;

/**
 * @brief 2804 无刷电机三环 FOC 底层驱动对象 (静态零堆分配)
 */
typedef struct {
    /* 硬件外设与子模块实例 (公开成员便于 ST-Link / MCUViewer 实时观测) */
    foc_motor_hw_t  hw;
    bsp_vbus_t      vbus;
    mt6701_t        encoder;
    foc_pwm_t       pwm;
    foc_ctrl_t      core;
    foc_current_t   curr;
    foc_curr_loop_t curr_loop;
    foc_vel_loop_t  vel_loop;
    foc_pos_loop_t  pos_loop;
    foc_scope_t     scope;

    /* 调度与状态机字段 */
    volatile uint8_t  isr_active;       /* 1=标定完成后放行 20 kHz 闭环控制 */
    volatile uint8_t  enabled;          /* 1=使能输出, 0=失能卸力 */
    volatile uint8_t  mode;             /* foc_motor_mode_t */
    volatile uint32_t fault_flags;      /* foc_motor_fault_t 位掩码 */
    uint8_t           vel_div_cnt;      /* 20 kHz -> 4 kHz 分频计数 */

    /* 静止 d 轴阶跃自检状态 */
    volatile uint8_t  step_test_active;
    volatile uint32_t step_test_tick;
    volatile float    step_test_amp_a;
} foc_motor_t;

/* ============================================================================
 * 1. 生命周期与标定 API
 * ============================================================================ */

/**
 * @brief 初始化三环 FOC 底层驱动库与所有板级外设子模块
 * @return HAL_OK 表示初始化成功
 */
HAL_StatusTypeDef foc_motor_init(foc_motor_t *m, const foc_motor_hw_t *hw);

/**
 * @brief 执行上电全套标定: 三相零电流偏置 (51ms) + 全 360° 双向电角度零偏 (约 2.2s)
 * @note  必须在主循环启用闭环前调用, 期间保持电机空载可自由旋转
 * @return 1=标定成功并设当前点为位置零点, 0=标定失败(已安全关断输出)
 */
uint8_t foc_motor_calibrate(foc_motor_t *m);

/**
 * @brief 启动 20 kHz 闭环控制调度 (以 initial_mode 进入待命, 默认推荐位置驻停)
 */
void foc_motor_start(foc_motor_t *m, foc_motor_mode_t initial_mode);

/**
 * @brief 使能或失能电机功率输出 (重新使能时自动清除锁存过流故障并无扰复位三环)
 */
void foc_motor_enable(foc_motor_t *m, uint8_t enable);

/* ============================================================================
 * 2. 模式切换与目标给定 API (均为无扰切换, 线程/主循环安全)
 * ============================================================================ */

void foc_motor_set_mode(foc_motor_t *m, foc_motor_mode_t mode);
void foc_motor_set_torque_iq(foc_motor_t *m, float iq_a);
void foc_motor_set_dq_current(foc_motor_t *m, float id_a, float iq_a);
void foc_motor_set_velocity(foc_motor_t *m, float vel_rads);
void foc_motor_set_velocity_rpm(foc_motor_t *m, float rpm);
void foc_motor_set_position_rad(foc_motor_t *m, float pos_rad);
void foc_motor_set_position_deg(foc_motor_t *m, float pos_deg);
void foc_motor_set_zero(foc_motor_t *m);

/* ============================================================================
 * 3. 实时在线调参与诊断 API
 * ============================================================================ */

void foc_motor_set_current_bw(foc_motor_t *m, float bw_hz);
void foc_motor_set_voltage_limit(foc_motor_t *m, float v_limit_v);
void foc_motor_set_observer_bw(foc_motor_t *m, float pll_bw_rads);

void foc_motor_set_vel_kp(foc_motor_t *m, float kp);
void foc_motor_set_vel_ki(foc_motor_t *m, float ki);
void foc_motor_set_vel_beta(foc_motor_t *m, float beta);
void foc_motor_set_vel_accel_limit(foc_motor_t *m, float accel_rads2);
void foc_motor_set_vel_iq_limit(foc_motor_t *m, float iq_limit_a);

void foc_motor_set_pos_kp(foc_motor_t *m, float kp);
void foc_motor_set_pos_ki(foc_motor_t *m, float ki);
void foc_motor_set_pos_kd(foc_motor_t *m, float kd);
void foc_motor_set_pos_vel_limit(foc_motor_t *m, float vel_limit_rads);
void foc_motor_set_pos_accel_limit(foc_motor_t *m, float accel_rads2);

/**
 * @brief 触发一次 51.2 ms 静止 d 轴电流阶跃自检并同步启动 20 kHz 片内示波器录波
 */
void foc_motor_start_id_step_test(foc_motor_t *m, float amp_a);

/* ============================================================================
 * 4. 实时中断钩子、周期维护与状态读取 API
 * ============================================================================ */

/**
 * @brief 20 kHz (50 us) 核心实时 FOC 中断入口 (在 HAL_ADCEx_InjectedConvCpltCallback 中调用)
 */
void foc_motor_isr_20khz(foc_motor_t *m, ADC_HandleTypeDef *hadc);

/**
 * @brief 100 Hz (10 ms) 周期维护: 采样母线电压、刷新故障掩码与板载 RGB 状态指示灯
 */
void foc_motor_poll_100hz(foc_motor_t *m, uint32_t now_ms);

/**
 * @brief 读取只读状态快照 (便于 VOFA+ / CAN / 上层业务统一读取)
 */
void foc_motor_get_status(const foc_motor_t *m, foc_motor_status_t *out);

#ifdef __cplusplus
}
#endif

#endif /* FOC_MOTOR_H */
