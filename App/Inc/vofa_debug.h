#ifndef VOFA_DEBUG_H
#define VOFA_DEBUG_H

#include "stm32g4xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* JustFloat 单帧最多支持通道数 (可根据需要扩大) */
#define VOFA_MAX_CHANNELS   12U

void vofa_init(UART_HandleTypeDef *huart);

/**
 * @brief 启动 UART 中断接收 (用于实时接收 VOFA+ 滑块/按钮/文本框指令)
 */
void vofa_rx_start(void);

/**
 * @brief 通过 UART TX DMA 非阻塞发送一帧 VOFA+ JustFloat 数据
 * @param channels  float 数组指针
 * @param count     通道数 (1 ~ VOFA_MAX_CHANNELS)
 * @return 1 表示已触发 DMA 发送, 0 表示上一帧未发完已跳过或参数无效
 */
uint8_t vofa_send_justfloat(const float *channels, uint8_t count);

/**
 * @brief 在主循环里非阻塞读取一行以 '\n' 或 '\r' 结尾的串口指令
 * @return 1=读到完整非空指令行, 0=暂无完整行
 */
uint8_t vofa_rx_readline(char *out_buf, uint16_t max_len);

/**
 * @brief 在 HAL_UART_TxCpltCallback 中调用以释放 DMA 发送忙标志
 */
void vofa_tx_cplt_handler(UART_HandleTypeDef *huart);

/**
 * @brief 在 HAL_UART_RxCpltCallback 中调用以写入接收环形缓冲
 */
void vofa_rx_cplt_handler(UART_HandleTypeDef *huart);

/**
 * @brief 在 HAL_UART_ErrorCallback 中调用以清除串口溢出错误并自动恢复接收
 */
void vofa_uart_error_handler(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif

#endif /* VOFA_DEBUG_H */
