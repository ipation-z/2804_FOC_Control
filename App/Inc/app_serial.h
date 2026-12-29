#ifndef APP_SERIAL_H
#define APP_SERIAL_H

#include "foc_motor.h"
#include "stm32g4xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化串口调试与指令通道 (VOFA+ JustFloat 发送 + 精简指令集接收)
 */
void app_serial_init(UART_HandleTypeDef *huart, foc_motor_t *motor);

/**
 * @brief 非阻塞轮询并执行收到的串口文本指令 (在主循环 while(1) 中高频调用)
 *
 * 支持的精简命令集 (不区分大小写, 需以 '\n' 或 '\r' 结尾):
 *   EN=<0|1>      : 使能(1, 同时清过流锁存) / 急停失能卸力(0)
 *   IQ=<A>        : 切入力矩模式, 设置目标 q 轴电流 (±1.80 A)
 *   VEL=<rad/s>   : 切入速度模式, 设置目标角速度 (±220 rad/s)
 *   RPM=<rpm>     : 切入速度模式, 设置目标转速 (±2100 RPM)
 *   DEG=<deg>     : 切入位置模式, 定位到多圈绝对角度 (°)
 *   POS=<rad>     : 切入位置模式, 定位到多圈绝对弧度 (rad)
 *   ZERO          : 将当前位置设为新的角度零点 (0.00°, 也兼容 ZERO=1)
 *   VMAX=<rad/s>  : 设置位置模式最大巡航速度 (1 ~ 220 rad/s)
 *   ACC=<rad/s2>  : 设置位置轨迹加速度 (0=纯阶跃, >0=梯形轨迹)
 */
void app_serial_poll_rx(void);

/**
 * @brief 向 VOFA+ 推送 6 通道 JustFloat 实时运行状态波形 (建议 100 Hz 调用)
 */
void app_serial_send_telemetry(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_SERIAL_H */
