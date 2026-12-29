#ifndef FOC_CORE_H
#define FOC_CORE_H

#include "bsp/bsp_vbus.h"
#include "bsp/foc_pwm.h"
#include "bsp/mt6701.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    FOC_STATE_DISABLED = 0,
    FOC_STATE_CALIBRATING,
    FOC_STATE_VOLTAGE_CLOSED_LOOP,
    FOC_STATE_FAULT
} foc_state_t;

typedef struct {
    mt6701_t *enc;
    foc_pwm_t *pwm;
    bsp_vbus_t *vbus;

    foc_state_t state;
    uint8_t calibrated;

    /* 标定参数 */
    int8_t sensor_dir;          /* +1 或 -1: 电角度递增时编码器角度增减方向 */
    float zero_elec_angle_rad;  /* 电角度零偏 [0, 2*PI) */
    float measured_pp;          /* 标定期间反推验证的极对数 (应接近 7.0) */

    /* 运行时状态 */
    float elec_angle_rad;       /* 实时电角度 [0, 2*PI) */
    float mech_pos_signed;      /* 按电机正方向对齐后的多圈连续机械角 (rad) */
    float mech_vel_signed;      /* 按电机正方向对齐后的机械角速度 (rad/s) */
    float ud_cmd;
    float uq_cmd;
    float v_limit;
} foc_ctrl_t;

void foc_core_init(foc_ctrl_t *foc, mt6701_t *enc, foc_pwm_t *pwm, bsp_vbus_t *vbus);

/**
 * @brief 自动标定编码器方向 (sensor_dir) 与双向平均电角度零偏 (zero_elec_angle_rad)
 * @note  耗时约 1.8 秒, 期间电机微微来回转动 1 个电周期 (~51°), 请保证电机空载自由旋转
 * @return 1=标定成功, 0=失败(欠压/编码器未动/异常, 已安全关闭PWM)
 */
uint8_t foc_calibrate_sensor(foc_ctrl_t *foc);

/**
 * @brief 根据当前编码器机械角计算实时电角度与对齐后的机械速度
 */
void foc_update_angle(foc_ctrl_t *foc);

/**
 * @brief 执行一步闭环电压 FOC (Ud, Uq -> CORDIC -> 反Park -> 7段式SVPWM -> TIM1)
 */
void foc_set_voltage(foc_ctrl_t *foc, float ud, float uq);

/**
 * @brief 安全停机关闭 PWM
 */
void foc_disable(foc_ctrl_t *foc);

#ifdef __cplusplus
}
#endif

#endif /* FOC_CORE_H */
