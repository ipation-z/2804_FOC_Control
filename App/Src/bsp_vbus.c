#include "bsp_vbus.h"
#include "foc_config.h"

static float vbus_counts_to_volts(uint16_t counts)
{
    return ((float)counts / BOARD_ADC_MAX_COUNTS) * BOARD_VDDA_V * BOARD_VBUS_DIV_RATIO;
}

HAL_StatusTypeDef bsp_vbus_init(bsp_vbus_t *vbus, ADC_HandleTypeDef *hadc, float lpf_alpha)
{
    if (vbus == NULL || hadc == NULL) {
        return HAL_ERROR;
    }

    vbus->hadc = hadc;
    vbus->raw_adc = 0U;
    vbus->raw_voltage_v = 0.0f;
    vbus->filtered_voltage_v = 0.0f;
    vbus->lpf_alpha = (lpf_alpha > 0.0f && lpf_alpha <= 1.0f) ? lpf_alpha : 0.1f;
    vbus->initialized = 0U;
    vbus->status = VBUS_STATUS_OK;

    /* 启动前执行单端 ADC 硬件校准 */
    if (HAL_ADCEx_Calibration_Start(vbus->hadc, ADC_SINGLE_ENDED) != HAL_OK) {
        return HAL_ERROR;
    }

    /* 预采一次作为滤波器初值, 避免开机电压从 0V 缓慢爬升误触发欠压 */
    return bsp_vbus_sample(vbus);
}

HAL_StatusTypeDef bsp_vbus_sample(bsp_vbus_t *vbus)
{
    if (vbus == NULL || vbus->hadc == NULL) {
        return HAL_ERROR;
    }

    if (HAL_ADC_Start(vbus->hadc) != HAL_OK) {
        return HAL_ERROR;
    }

    if (HAL_ADC_PollForConversion(vbus->hadc, 2U) != HAL_OK) {
        return HAL_ERROR;
    }

    /* 单次规则转换结束后硬件自动清除 ADSTART, 不调用 HAL_ADC_Stop 以免后续阶段关闭注入组 */
    vbus->raw_adc = (uint16_t)HAL_ADC_GetValue(vbus->hadc);

    vbus->raw_voltage_v = vbus_counts_to_volts(vbus->raw_adc);

    if (!vbus->initialized) {
        vbus->filtered_voltage_v = vbus->raw_voltage_v;
        vbus->initialized = 1U;
    } else {
        vbus->filtered_voltage_v += vbus->lpf_alpha * (vbus->raw_voltage_v - vbus->filtered_voltage_v);
    }

    if (vbus->filtered_voltage_v < BOARD_VBUS_UVP_V) {
        vbus->status = VBUS_STATUS_UNDERVOLTAGE;
    } else if (vbus->filtered_voltage_v > BOARD_VBUS_OVP_V) {
        vbus->status = VBUS_STATUS_OVERVOLTAGE;
    } else {
        vbus->status = VBUS_STATUS_OK;
    }

    return HAL_OK;
}

float bsp_vbus_get_voltage(const bsp_vbus_t *vbus)
{
    return (vbus != NULL) ? vbus->filtered_voltage_v : 0.0f;
}

bsp_vbus_status_t bsp_vbus_get_status(const bsp_vbus_t *vbus)
{
    return (vbus != NULL) ? vbus->status : VBUS_STATUS_UNDERVOLTAGE;
}
