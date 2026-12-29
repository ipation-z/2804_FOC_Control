# 2804 FOC Control (STM32G431CBT6)

基于 **STM32G431CBT6** 的 2804 无刷电机三环 FOC 驱动工程与规范化底层静态库 **`FOC_Lib` (`foc_driver`)**（20 kHz 电流环 + 4 kHz 2-DOF 速度环 + 4 kHz 高精度轨迹位置环，后续补齐 FDCAN1 总线控制）。

---

## 仓库分层架构

```text
FOC/
├── FOC_Lib/                    # 独立封装的 2804 三环 FOC 底层驱动静态库 (CMake target: foc_driver)
│   ├── CMakeLists.txt          # 独立 CMake 库构建脚本
│   ├── include/
│   │   ├── foc_motor.h         # ★ 上层唯一入口门面 API (初始化/标定/模式/目标/调参/ISR/状态快照)
│   │   ├── foc_config.h        # 实板辨识电机参数、硬件参数与保护阈值配置表
│   │   ├── bsp/                # 板级外设抽象头文件 (LED / Vbus / PWM / 三相电流采样 / MT6701)
│   │   ├── algo/               # 核心算法头文件 (CORDIC+SVPWM / 标定核心 / 电流环 / 速度环 / 位置环)
│   │   └── diag/               # 片内 20 kHz 高速录波诊断头文件
│   └── src/
│       ├── foc_motor.c         # ★ 统一驱动引擎实现 (20 kHz 核心中断 + 100 Hz 状态机 + 安全联锁)
│       ├── bsp/                # 板级外设实现
│       ├── algo/               # 核心算法与三环控制实现
│       └── diag/               # 片内高速示波器实现
├── App/                        # 上层应用与通信接口层 (当前含 VOFA+ 调试协议, 后续扩展 FDCAN1)
│   ├── Inc/vofa_debug.h
│   └── Src/vofa_debug.c
├── Core/                       # CubeMX 外设初始化与精简入口 (main.c 仅调用 foc_motor_* 与 vofa_*)
└── Drivers/                    # STM32G4 HAL 与 CMSIS
```

---

## 底层驱动库 `foc_motor` 快速接入示例

上层应用（如串口调参或后续 `FDCAN1` 协议）仅需 `#include "foc_motor.h"` 并链接 `foc_driver`：

```c
foc_motor_t g_motor;

const foc_motor_hw_t hw = {
    .hadc1 = &hadc1, .hadc2 = &hadc2, .hcordic = &hcordic,
    .hopamp1 = &hopamp1, .hopamp2 = &hopamp2, .hopamp3 = &hopamp3,
    .hspi_enc = &hspi3, .htim_pwm = &htim1,
    .enc_cs_port = ENC_CSN_GPIO_Port, .enc_cs_pin = ENC_CSN_Pin,
};

foc_motor_init(&g_motor, &hw);
if (foc_motor_calibrate(&g_motor)) {
    foc_motor_start(&g_motor, FOC_MODE_POSITION);
}

/* 控制模式切换与目标下发 (无扰切换) */
foc_motor_set_torque_iq(&g_motor, 0.25f);      /* 力矩模式 (A) */
foc_motor_set_velocity(&g_motor, 60.0f);       /* 速度模式 (rad/s) */
foc_motor_set_position_deg(&g_motor, 90.0f);   /* 位置模式 (°) */

/* 20 kHz ADC2 注入中断钩子 */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc) {
    foc_motor_isr_20khz(&g_motor, hadc);
}

/* 100 Hz 周期维护与状态读取 */
foc_motor_poll_100hz(&g_motor, HAL_GetTick());
foc_motor_status_t st;
foc_motor_get_status(&g_motor, &st);
```

---

## 硬件概览与实测性能指标

- **主控**：STM32G431CBT6（170 MHz，CORDIC 硬件三角函数加速）
- **功率级**：NSG2065Q + 6 × AON7544，PMOS（AO4407A）母线缓启动
- **电流采样**：下桥臂 `50 mΩ` + `1 kΩ / 15 kΩ` + 内部 3 × OPAMP（`PGA = 8`，`0.375 V/A`，`±4.13 A`）+ `ADC1/2` 20 kHz 同步注入
- **磁编码器**：MT6701CT-ACD（`MODE=3V3` SSI，`SPI3` 5.31 MHz + 20 kHz 带电磁前馈龙伯格速度观测器）
- **实测三环性能**：
  - **电流环（20 kHz）**：`1050 Hz` 带宽 / `566 Hz` 实测零极点对消，上升 `0.10 ms`、5% 调节 `0.25 ms`、全速段正反转对称度 `< 0.2%`
  - **速度环（4 kHz 2-DOF）**：`-3 dB` 带宽 `36.1 Hz`、`PM = 58.5°`、谐振峰 `0 dB`、`0.5 ~ 175 rad/s`（350:1）全速段稳定无爬行
  - **位置环（4 kHz 梯形轨迹）**：`PM = 63.9°`、`90°` 纯阶跃 `30.5 ms` 到位静态误差 `0.02°`、`720°` 两圈到位 `157 ms`（过冲 `0.35%`）、静态电流噪 `1.8 mA`

详见 [ROADMAP.md](./ROADMAP.md)。
