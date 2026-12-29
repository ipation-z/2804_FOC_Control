#ifndef BSP_LED_H
#define BSP_LED_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    LED_COLOR_OFF = 0,
    LED_COLOR_RED,
    LED_COLOR_GREEN,
    LED_COLOR_BLUE,
    LED_COLOR_YELLOW,
    LED_COLOR_MAGENTA,
    LED_COLOR_CYAN,
    LED_COLOR_WHITE
} bsp_led_color_t;

typedef enum {
    LED_STATE_NORMAL = 0,   /* 绿灯慢闪: 正常待机/运行 */
    LED_STATE_CALIBRATING,  /* 蓝灯快闪: 校准中 */
    LED_STATE_FAULT_VBUS,   /* 红灯快闪: 欠压/过压报警 */
    LED_STATE_FAULT_OCP     /* 红黄交替: 过流报警 */
} bsp_led_state_t;

void bsp_led_set_rgb(uint8_t r_on, uint8_t g_on, uint8_t b_on);
void bsp_led_set_color(bsp_led_color_t color);
void bsp_led_boot_sequence(void);
void bsp_led_update_state(bsp_led_state_t state, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* BSP_LED_H */
