#include "bsp_led.h"
#include "main.h"

/* 共阳极 RGB (LED2: TC5050RGBF08), 低电平点亮, 高电平熄灭 */
void bsp_led_set_rgb(uint8_t r_on, uint8_t g_on, uint8_t b_on)
{
    HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, r_on ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(LED_G_GPIO_Port, LED_G_Pin, g_on ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(LED_B_GPIO_Port, LED_B_Pin, b_on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

void bsp_led_set_color(bsp_led_color_t color)
{
    switch (color) {
        case LED_COLOR_RED:     bsp_led_set_rgb(1, 0, 0); break;
        case LED_COLOR_GREEN:   bsp_led_set_rgb(0, 1, 0); break;
        case LED_COLOR_BLUE:    bsp_led_set_rgb(0, 0, 1); break;
        case LED_COLOR_YELLOW:  bsp_led_set_rgb(1, 1, 0); break;
        case LED_COLOR_MAGENTA: bsp_led_set_rgb(1, 0, 1); break;
        case LED_COLOR_CYAN:    bsp_led_set_rgb(0, 1, 1); break;
        case LED_COLOR_WHITE:   bsp_led_set_rgb(1, 1, 1); break;
        case LED_COLOR_OFF:
        default:                bsp_led_set_rgb(0, 0, 0); break;
    }
}

void bsp_led_boot_sequence(void)
{
    bsp_led_set_color(LED_COLOR_RED);
    HAL_Delay(120);
    bsp_led_set_color(LED_COLOR_GREEN);
    HAL_Delay(120);
    bsp_led_set_color(LED_COLOR_BLUE);
    HAL_Delay(120);
    bsp_led_set_color(LED_COLOR_OFF);
}

void bsp_led_update_state(bsp_led_state_t state, uint32_t now_ms)
{
    switch (state) {
        case LED_STATE_NORMAL:
            /* 绿灯 1Hz 心跳 (亮 150ms, 灭 850ms) */
            bsp_led_set_color(((now_ms % 1000U) < 150U) ? LED_COLOR_GREEN : LED_COLOR_OFF);
            break;

        case LED_STATE_CALIBRATING:
            /* 蓝灯 5Hz 闪烁 */
            bsp_led_set_color(((now_ms % 200U) < 100U) ? LED_COLOR_BLUE : LED_COLOR_OFF);
            break;

        case LED_STATE_FAULT_VBUS:
            /* 红灯 5Hz 快闪 */
            bsp_led_set_color(((now_ms % 200U) < 100U) ? LED_COLOR_RED : LED_COLOR_OFF);
            break;

        case LED_STATE_FAULT_OCP:
            /* 红/黄交替快闪 */
            bsp_led_set_color(((now_ms % 200U) < 100U) ? LED_COLOR_RED : LED_COLOR_YELLOW);
            break;

        default:
            bsp_led_set_color(LED_COLOR_OFF);
            break;
    }
}
