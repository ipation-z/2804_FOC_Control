#ifndef BSP_VBUS_H
#define BSP_VBUS_H

#include "stm32g4xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    VBUS_STATUS_OK = 0,
    VBUS_STATUS_UNDERVOLTAGE,
    VBUS_STATUS_OVERVOLTAGE
} bsp_vbus_status_t;

typedef struct {
    ADC_HandleTypeDef *hadc;
    uint16_t raw_adc;
    float raw_voltage_v;
    float filtered_voltage_v;
    float lpf_alpha;            /* 一阶低通滤波系数 (0 < alpha <= 1) */
    uint8_t initialized;
    bsp_vbus_status_t status;
} bsp_vbus_t;

HAL_StatusTypeDef bsp_vbus_init(bsp_vbus_t *vbus, ADC_HandleTypeDef *hadc, float lpf_alpha);
HAL_StatusTypeDef bsp_vbus_sample(bsp_vbus_t *vbus);
float bsp_vbus_get_voltage(const bsp_vbus_t *vbus);
bsp_vbus_status_t bsp_vbus_get_status(const bsp_vbus_t *vbus);

#ifdef __cplusplus
}
#endif

#endif /* BSP_VBUS_H */
