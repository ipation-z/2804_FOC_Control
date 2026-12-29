#include "app_serial.h"
#include "vofa_debug.h"
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

static foc_motor_t *s_motor = NULL;

static void app_serial_parse_line(const char *line)
{
    if (s_motor == NULL || line == NULL) {
        return;
    }

    while (*line == ' ' || *line == '\t') {
        line++;
    }

    char key[8];
    size_t klen = 0U;
    while (*line != '\0' && isalpha((unsigned char)*line) && klen < (sizeof(key) - 1U)) {
        key[klen++] = (char)toupper((unsigned char)*line++);
    }
    key[klen] = '\0';
    if (klen == 0U) {
        return;
    }

    /* 无参命令: ZERO (兼容 ZERO / ZERO=1) */
    if (strcmp(key, "ZERO") == 0) {
        foc_motor_set_zero(s_motor);
        return;
    }

    /* 跳过分隔符 (= / : / 空格) */
    while (*line == ' ' || *line == '\t' || *line == '=' || *line == ':') {
        line++;
    }
    if (*line == '\0') {
        return;
    }

    char *endptr = NULL;
    float val = strtof(line, &endptr);
    if (endptr == line) {
        return;
    }

    if (strcmp(key, "EN") == 0) {
        foc_motor_enable(s_motor, (val > 0.5f) ? 1U : 0U);
    } else if (strcmp(key, "IQ") == 0) {
        foc_motor_set_torque_iq(s_motor, val);
    } else if (strcmp(key, "VEL") == 0) {
        foc_motor_set_velocity(s_motor, val);
    } else if (strcmp(key, "RPM") == 0) {
        foc_motor_set_velocity_rpm(s_motor, val);
    } else if (strcmp(key, "DEG") == 0) {
        foc_motor_set_position_deg(s_motor, val);
    } else if (strcmp(key, "POS") == 0) {
        foc_motor_set_position_rad(s_motor, val);
    } else if (strcmp(key, "VMAX") == 0) {
        foc_motor_set_pos_vel_limit(s_motor, val);
    } else if (strcmp(key, "ACC") == 0) {
        foc_motor_set_pos_accel_limit(s_motor, val);
    }
}

void app_serial_init(UART_HandleTypeDef *huart, foc_motor_t *motor)
{
    s_motor = motor;
    vofa_init(huart);
    vofa_rx_start();
}

void app_serial_poll_rx(void)
{
    char rx_line[64];
    while (vofa_rx_readline(rx_line, sizeof(rx_line)) != 0U) {
        app_serial_parse_line(rx_line);
    }
}

void app_serial_send_telemetry(void)
{
    if (s_motor == NULL) {
        return;
    }

    foc_motor_status_t st;
    foc_motor_get_status(s_motor, &st);

    /* VOFA+ JustFloat 6 通道实时遥测:
     * I0: pos_target (°) | I1: pos_meas (°)   | I2: pos_err (°)
     * I3: vel_meas (rad/s) | I4: iq_filt (A)  | I5: id_filt (A) */
    float ch[6];
    ch[0] = st.pos_target_deg;
    ch[1] = st.pos_deg;
    ch[2] = st.pos_err_deg;
    ch[3] = st.vel_rads;
    ch[4] = st.iq_filt_a;
    ch[5] = st.id_filt_a;
    (void)vofa_send_justfloat(ch, 6U);
}
