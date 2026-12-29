#ifndef FOC_PWM_H
#define FOC_PWM_H

#include "stm32g4xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    TIM_HandleTypeDef *htim;
    uint8_t enabled;
    float duty_a;
    float duty_b;
    float duty_c;
} foc_pwm_t;

void foc_pwm_init(foc_pwm_t *pwm, TIM_HandleTypeDef *htim);
HAL_StatusTypeDef foc_pwm_enable(foc_pwm_t *pwm);
void foc_pwm_disable(foc_pwm_t *pwm);
void foc_pwm_set_duty(foc_pwm_t *pwm, float ta, float tb, float tc);

#ifdef __cplusplus
}
#endif

#endif /* FOC_PWM_H */
