# 2804 FOC Control (STM32G431CBT6)

基于 **STM32G431CBT6** 的 2804 无刷电机三环 FOC 驱动工程（高响应电流环 / 速度环 / 位置环 + 后续 CAN 总线控制）。

## 硬件概览

- **主控**：STM32G431CBT6（170 MHz，带 CORDIC 硬件三角函数加速）
- **三相预驱 & 功率级**：NSG2065Q（高电平有效）+ 6 × AON7544，PMOS（AO4407A）母线缓启动
- **电流采样**：下桥臂三电阻 `50 mΩ` + 外部 `1 kΩ / 15 kΩ` 偏置 + 内部 3 × OPAMP（`PGA = 8`，`VINM0` 开尔文参考地，零点 `1.65 V`，满量程 `±4.4 A`）+ `ADC1/2` 20 kHz 同步注入采样
  - 相序映射：`U (VS1) → OPAMP3 (ADC2_IN18)`、`V (VS2) → OPAMP2 (ADC2_IN16)`、`W (VS3) → OPAMP1 (ADC1_IN13)`
- **母线电压检测**：`PA0 (ADC1_IN1)`，`100 kΩ / 20 kΩ` 分压（`1/6`，满量程 `19.8 V`）
- **磁编码器**：MT6701CT-ACD（`MODE=GND` SSI 模式，`SPI3` 8-bit 5.31 MHz Mode 1 + `PB5` 软件 CSN）
- **调试串口**：`USART1`（`PB6/PB7`，921600 bps + TX DMA，对接 VOFA+ 波形调试）
- **CAN 总线**：SN65HVD230DR（`FDCAN1` on `PA11/PA12`，1 Mbps Classic CAN，双口串联）
- **状态灯**：共阳极 RGB LED（`PA6=R`、`PB10=G`、`PB11=B`，低电平点亮）

## 开发推进路线

详见 [ROADMAP.md](./ROADMAP.md)。开发遵循“**单模块编写 → 上板实测验收 → 手动确认打 Git 版本备份 → 推进下一阶段**”原则。
