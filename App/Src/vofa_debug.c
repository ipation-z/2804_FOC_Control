#include "vofa_debug.h"
#include <string.h>

/* JustFloat 协议固定帧尾: 0x00, 0x00, 0x80, 0x7F (+Inf IEEE754 小端) */
static const uint8_t s_justfloat_tail[4] = {0x00U, 0x00U, 0x80U, 0x7FU};

#define VOFA_RX_RING_SIZE   128U

static UART_HandleTypeDef *s_vofa_uart = NULL;
static uint8_t s_tx_buf[(VOFA_MAX_CHANNELS * sizeof(float)) + sizeof(s_justfloat_tail)];
static volatile uint8_t s_tx_busy = 0U;

static uint8_t s_rx_byte = 0U;
static volatile uint8_t s_rx_ring[VOFA_RX_RING_SIZE];
static volatile uint16_t s_rx_head = 0U;
static volatile uint16_t s_rx_tail = 0U;

static char s_line_buf[64];
static uint16_t s_line_len = 0U;

void vofa_init(UART_HandleTypeDef *huart)
{
    s_vofa_uart = huart;
    s_tx_busy = 0U;
    s_rx_head = 0U;
    s_rx_tail = 0U;
    s_line_len = 0U;
}

void vofa_rx_start(void)
{
    if (s_vofa_uart == NULL) {
        return;
    }
    (void)HAL_UART_Receive_IT(s_vofa_uart, &s_rx_byte, 1U);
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

uint8_t vofa_rx_readline(char *out_buf, uint16_t max_len)
{
    if (out_buf == NULL || max_len < 2U) {
        return 0U;
    }

    while (s_rx_tail != s_rx_head) {
        char c = (char)s_rx_ring[s_rx_tail];
        s_rx_tail = (uint16_t)((s_rx_tail + 1U) % VOFA_RX_RING_SIZE);

        if (c == '\r' || c == '\n') {
            if (s_line_len > 0U) {
                uint16_t copy_len = (s_line_len < (max_len - 1U)) ? s_line_len : (uint16_t)(max_len - 1U);
                memcpy(out_buf, s_line_buf, copy_len);
                out_buf[copy_len] = '\0';
                s_line_len = 0U;
                return 1U;
            }
        } else if (c >= 32 && c <= 126) {
            if (s_line_len < (sizeof(s_line_buf) - 1U)) {
                s_line_buf[s_line_len++] = c;
            } else {
                /* 行过长自动清空重收 */
                s_line_len = 0U;
            }
        }
    }

    return 0U;
}

void vofa_tx_cplt_handler(UART_HandleTypeDef *huart)
{
    if (s_vofa_uart != NULL && huart == s_vofa_uart) {
        s_tx_busy = 0U;
    }
}

void vofa_rx_cplt_handler(UART_HandleTypeDef *huart)
{
    if (s_vofa_uart != NULL && huart == s_vofa_uart) {
        uint16_t next = (uint16_t)((s_rx_head + 1U) % VOFA_RX_RING_SIZE);
        if (next != s_rx_tail) {
            s_rx_ring[s_rx_head] = s_rx_byte;
            s_rx_head = next;
        }
        (void)HAL_UART_Receive_IT(s_vofa_uart, &s_rx_byte, 1U);
    }
}

void vofa_uart_error_handler(UART_HandleTypeDef *huart)
{
    if (s_vofa_uart != NULL && huart == s_vofa_uart) {
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_PEFLAG(huart);
        (void)HAL_UART_Receive_IT(s_vofa_uart, &s_rx_byte, 1U);
    }
}
