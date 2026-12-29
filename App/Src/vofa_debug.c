#include "vofa_debug.h"
#include <string.h>

/* JustFloat 协议固定帧尾: 0x00, 0x00, 0x80, 0x7F (+Inf IEEE754 小端) */
static const uint8_t s_justfloat_tail[4] = {0x00U, 0x00U, 0x80U, 0x7FU};

static UART_HandleTypeDef *s_vofa_uart = NULL;
static uint8_t s_tx_buf[(VOFA_MAX_CHANNELS * sizeof(float)) + sizeof(s_justfloat_tail)];
static volatile uint8_t s_tx_busy = 0U;

void vofa_init(UART_HandleTypeDef *huart)
{
    s_vofa_uart = huart;
    s_tx_busy = 0U;
}

uint8_t vofa_send_justfloat(const float *channels, uint8_t count)
{
    if (s_vofa_uart == NULL || channels == NULL || count == 0U || count > VOFA_MAX_CHANNELS) {
        return 0U;
    }

    if (s_tx_busy != 0U) {
        return 0U;
    }

    const uint16_t payload_bytes = (uint16_t)(count * sizeof(float));
    memcpy(s_tx_buf, channels, payload_bytes);
    memcpy(&s_tx_buf[payload_bytes], s_justfloat_tail, sizeof(s_justfloat_tail));

    s_tx_busy = 1U;
    if (HAL_UART_Transmit_DMA(s_vofa_uart, s_tx_buf, (uint16_t)(payload_bytes + sizeof(s_justfloat_tail))) != HAL_OK) {
        s_tx_busy = 0U;
        return 0U;
    }

    return 1U;
}

void vofa_tx_cplt_handler(UART_HandleTypeDef *huart)
{
    if (s_vofa_uart != NULL && huart == s_vofa_uart) {
        s_tx_busy = 0U;
    }
}
