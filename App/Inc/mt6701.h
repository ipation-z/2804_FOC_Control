#ifndef MT6701_H
#define MT6701_H

#include "stm32g4xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MT6701_CPR                  16384U
#define MT6701_TWO_PI               6.28318530718f
#define MT6701_PI                   3.14159265359f
#define MT6701_RAD_PER_COUNT        (MT6701_TWO_PI / 16384.0f)
#define MT6701_DEG_PER_COUNT        (360.0f / 16384.0f)

/* MT6701 4-bit 磁场状态位 Mg[3:0] */
#define MT6701_MAG_OK               0U

typedef struct {
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;

    /* 原始帧数据 (便于现场调试排查) */
    uint8_t raw_bytes[3];
    uint32_t raw_frame24;
    uint16_t raw_angle;         /* 14-bit 绝对角度 (0 ~ 16383) */
    uint8_t mag_status;         /* 4-bit 磁场状态 Mg[3:0], 0 表示正常 */
    uint8_t rx_crc;             /* 帧内收到的 6-bit CRC */
    uint8_t calc_crc;           /* 本地计算出的 6-bit CRC */
    uint8_t crc_ok;             /* 本次读数 CRC 是否通过 (1=通过, 0=失败) */
    uint32_t read_count;        /* 累计读取次数 */
    uint32_t crc_err_count;     /* 累计 CRC 错误次数 */

    /* 机械角度与多圈计数 */
    float mech_angle_rad;       /* 单圈机械角 [0, 2*PI) */
    float mech_angle_deg;       /* 单圈机械角 [0, 360) */
    float prev_mech_angle_rad;
    int32_t full_rotations;     /* 多圈累计整数圈 */
    float total_angle_rad;      /* 连续多圈机械总角度 (rad) */
    uint8_t initialized;

    /* 转速估算 (原始差分 + 二阶角度-速度 PLL 观测器) */
    float vel_raw_rads;         /* 原始差分角速度 (rad/s) */
    float pll_pos_rad;          /* PLL 跟踪的单圈角度 [0, 2*PI) */
    float pll_vel_rads;         /* PLL 平滑角速度 (rad/s) */
    float pll_kp;
    float pll_ki;
} mt6701_t;

void mt6701_init(mt6701_t *enc,
                 SPI_HandleTypeDef *hspi,
                 GPIO_TypeDef *cs_port,
                 uint16_t cs_pin,
                 float pll_bw_rads);

void mt6701_set_pll_bandwidth(mt6701_t *enc, float pll_bw_rads);

/**
 * @brief 读取一次 MT6701 24-bit SSI 帧并更新单圈角、多圈角和 PLL 速度
 * @param enc   编码器实例
 * @param dt_s  距离上次更新的时间间隔 (秒), 例如 1kHz 时传 0.001f
 * @return 1 表示 SPI 与 CRC 均成功, 0 表示本次读数无效(保持上次有效值)
 */
uint8_t mt6701_update(mt6701_t *enc, float dt_s);

/**
 * @brief 带电磁加速度前馈的龙伯格/PLL 速度观测更新 (显著消除高速阶跃观测滞后)
 * @param accel_ff_rads2  编码器原始方向上的电磁加速度前馈 (rad/s^2)
 */
uint8_t mt6701_update_with_ff(mt6701_t *enc, float dt_s, float accel_ff_rads2);

uint8_t mt6701_crc6(uint32_t data18);

#ifdef __cplusplus
}
#endif

#endif /* MT6701_H */
