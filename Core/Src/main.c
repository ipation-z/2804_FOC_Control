/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "foc_config.h"
#include "bsp_led.h"
#include "bsp_vbus.h"
#include "vofa_debug.h"
#include "mt6701.h"
#include "foc_math.h"
#include "foc_pwm.h"
#include "foc_core.h"
#include "foc_current.h"
#include "foc_current_loop.h"
#include "foc_vel_loop.h"
#include "foc_scope.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;

CORDIC_HandleTypeDef hcordic;

FDCAN_HandleTypeDef hfdcan1;

OPAMP_HandleTypeDef hopamp1;
OPAMP_HandleTypeDef hopamp2;
OPAMP_HandleTypeDef hopamp3;

SPI_HandleTypeDef hspi3;

TIM_HandleTypeDef htim1;

UART_HandleTypeDef huart1;
DMA_HandleTypeDef hdma_usart1_tx;

/* USER CODE BEGIN PV */
bsp_vbus_t g_vbus;
mt6701_t g_encoder;
foc_pwm_t g_pwm;
foc_ctrl_t g_foc;
foc_current_t g_curr;
foc_curr_loop_t g_curr_loop;
foc_vel_loop_t g_vel_loop;
foc_scope_t g_scope;

static volatile uint8_t g_foc_isr_enable = 0U;
static uint8_t g_vel_div_cnt = 0U;
volatile uint8_t g_motor_enable = 1U;
volatile uint8_t g_ctrl_mode = 1U; /* 0=力矩(电流)模式, 1=速度闭环模式 */
volatile uint8_t g_step_test_active = 0U;
volatile uint32_t g_step_test_tick = 0U;
volatile float g_step_test_amp_a = 0.35f;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_ADC2_Init(void);
static void MX_CORDIC_Init(void);
static void MX_FDCAN1_Init(void);
static void MX_OPAMP1_Init(void);
static void MX_OPAMP2_Init(void);
static void MX_OPAMP3_Init(void);
static void MX_SPI3_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void start_id_step_test(float amp_a)
{
  if (amp_a < 0.05f) {
    amp_a = 0.05f;
  } else if (amp_a > 0.60f) {
    amp_a = 0.60f;
  }
  g_step_test_active = 0U;
  g_step_test_amp_a = amp_a;
  g_step_test_tick = 0U;
  foc_scope_arm(&g_scope, 1U);
  g_step_test_active = 1U;
}

static void process_vofa_command(const char *line)
{
  /* 跳过前导空格, 提取大写键名 (IQ / ID / BW / VLIM / EN / STEP) */
  while (*line == ' ' || *line == '\t') {
    line++;
  }
  char key[8];
  size_t klen = 0U;
  while (*line != '\0' && isalpha((unsigned char)*line) && klen < (sizeof(key) - 1U)) {
    key[klen++] = (char)toupper((unsigned char)*line++);
  }
  key[klen] = '\0';

  while (*line == ' ' || *line == '\t' || *line == '=' || *line == ':') {
    line++;
  }
  if (klen == 0U || *line == '\0') {
    return;
  }

  char *endptr = NULL;
  float val = strtof(line, &endptr);
  if (endptr == line) {
    return;
  }

  if (strcmp(key, "VEL") == 0) {
    g_step_test_active = 0U;
    if (g_ctrl_mode != 1U) {
      foc_vel_loop_reset(&g_vel_loop, g_foc.mech_vel_signed);
      g_ctrl_mode = 1U;
    }
    if (val > g_vel_loop.vel_max) {
      val = g_vel_loop.vel_max;
    } else if (val < -g_vel_loop.vel_max) {
      val = -g_vel_loop.vel_max;
    }
    g_vel_loop.vel_target = val;
  } else if (strcmp(key, "RPM") == 0) {
    g_step_test_active = 0U;
    float rads = val * (FOC_TWO_PI / 60.0f);
    if (g_ctrl_mode != 1U) {
      foc_vel_loop_reset(&g_vel_loop, g_foc.mech_vel_signed);
      g_ctrl_mode = 1U;
    }
    if (rads > g_vel_loop.vel_max) {
      rads = g_vel_loop.vel_max;
    } else if (rads < -g_vel_loop.vel_max) {
      rads = -g_vel_loop.vel_max;
    }
    g_vel_loop.vel_target = rads;
  } else if (strcmp(key, "VKP") == 0) {
    if (val >= 0.0f && val <= 0.5f) {
      g_vel_loop.kp = val;
    }
  } else if (strcmp(key, "VKI") == 0) {
    if (val >= 0.0f && val <= 100.0f) {
      g_vel_loop.ki = val;
    }
  } else if (strcmp(key, "VBETA") == 0) {
    if (val < 0.0f) {
      val = 0.0f;
    } else if (val > 1.0f) {
      val = 1.0f;
    }
    g_vel_loop.beta = val;
  } else if (strcmp(key, "ACC") == 0) {
    if (val < 0.0f) {
      val = 0.0f;
    }
    g_vel_loop.accel_limit = val;
  } else if (strcmp(key, "IMAX") == 0) {
    if (val < 0.1f) {
      val = 0.1f;
    } else if (val > FOC_CURR_LOOP_I_MAX_A) {
      val = FOC_CURR_LOOP_I_MAX_A;
    }
    g_vel_loop.iq_limit = val;
  } else if (strcmp(key, "PLLBW") == 0) {
    if (val >= 50.0f && val <= 2000.0f) {
      mt6701_set_pll_bandwidth(&g_encoder, val);
    }
  } else if (strcmp(key, "IQ") == 0) {
    g_step_test_active = 0U;
    g_ctrl_mode = 0U;
    if (val > g_curr_loop.i_max) {
      val = g_curr_loop.i_max;
    } else if (val < -g_curr_loop.i_max) {
      val = -g_curr_loop.i_max;
    }
    g_curr_loop.id_ref = 0.0f;
    g_curr_loop.iq_ref = val;
  } else if (strcmp(key, "ID") == 0) {
    g_step_test_active = 0U;
    g_ctrl_mode = 0U;
    if (val > 0.80f) {
      val = 0.80f;
    } else if (val < -0.80f) {
      val = -0.80f;
    }
    g_curr_loop.id_ref = val;
  } else if (strcmp(key, "BW") == 0) {
    foc_curr_loop_set_bandwidth(&g_curr_loop, val);
  } else if (strcmp(key, "VLIM") == 0) {
    if (val < 0.5f) {
      val = 0.5f;
    } else if (val > 6.5f) {
      val = 6.5f;
    }
    g_curr_loop.v_limit = val;
    g_foc.v_limit = val;
  } else if (strcmp(key, "EN") == 0) {
    if (val > 0.5f) {
      g_curr.ocp_tripped = 0U;
      g_curr.ocp_consec = 0U;
      foc_curr_loop_reset(&g_curr_loop);
      foc_vel_loop_reset(&g_vel_loop, g_foc.mech_vel_signed);
      g_motor_enable = 1U;
    } else {
      g_step_test_active = 0U;
      g_vel_loop.vel_target = 0.0f;
      g_curr_loop.id_ref = 0.0f;
      g_curr_loop.iq_ref = 0.0f;
      g_motor_enable = 0U;
    }
  } else if (strcmp(key, "STEP") == 0) {
    g_ctrl_mode = 0U;
    float amp = (val >= 0.05f && val <= 0.60f) ? val : 0.35f;
    start_id_step_test(amp);
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_CORDIC_Init();
  MX_FDCAN1_Init();
  MX_OPAMP1_Init();
  MX_OPAMP2_Init();
  MX_OPAMP3_Init();
  MX_SPI3_Init();
  MX_TIM1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  /* Phase 7: 4 kHz 2-DOF 速度环 + 20 kHz Id/Iq 电流内环串级控制 + VOFA+ 实时串口调参 */
  bsp_led_boot_sequence();
  vofa_init(&huart1);
  vofa_rx_start();
  if (bsp_vbus_init(&g_vbus, &hadc1, 0.1f) != HAL_OK)
  {
    Error_Handler();
  }
  if (foc_cordic_init(&hcordic) != HAL_OK)
  {
    Error_Handler();
  }

  /* 20 kHz 采样下 MT6701 二阶 PLL 速度观测器初始化 */
  mt6701_init(&g_encoder, &hspi3, ENC_CSN_GPIO_Port, ENC_CSN_Pin, FOC_PLL_BW_RADS);
  (void)mt6701_update(&g_encoder, FOC_PWM_PERIOD_S);
  foc_pwm_init(&g_pwm, &htim1);
  foc_core_init(&g_foc, &g_encoder, &g_pwm, &g_vbus);
  foc_curr_loop_init(&g_curr_loop, FOC_CURR_LOOP_BW_HZ, FOC_CURR_LOOP_I_MAX_A, FOC_CURR_LOOP_V_LIMIT_V);
  foc_vel_loop_init(&g_vel_loop, FOC_VEL_KP_INIT, FOC_VEL_KI_INIT, FOC_VEL_BETA_INIT,
                    FOC_VEL_IQ_LIMIT_A, FOC_VEL_MAX_RADS);
  g_foc.v_limit = FOC_CURR_LOOP_V_LIMIT_V;
  foc_scope_init(&g_scope);

  /* 1. 启动内部三运放 + ADC1/2 同步注入采样 (20 kHz) 并校准零电流偏置 (1024 帧 ≈ 51ms) */
  if (foc_current_init(&g_curr, &hadc1, &hadc2, &hopamp1, &hopamp2, &hopamp3, &htim1) != HAL_OK)
  {
    Error_Handler();
  }
  uint8_t curr_cal_ok = foc_current_calibrate_offsets(&g_curr, 1024U);

  /* 2. 在 20 kHz FOC 中断逻辑介入前完成全 360° 双向电角度零偏与方向自动标定 */
  uint8_t enc_cal_ok = 0U;
  if (curr_cal_ok != 0U)
  {
    enc_cal_ok = foc_calibrate_sensor(&g_foc);
  }

  /* 3. 标定双通过后进入速度闭环模式 (默认目标 VEL=0 rad/s 安全驻停阻尼待命) */
  foc_curr_loop_reset(&g_curr_loop);
  foc_vel_loop_reset(&g_vel_loop, g_foc.mech_vel_signed);
  g_vel_loop.vel_target = 0.0f;
  g_ctrl_mode = 1U;
  if (curr_cal_ok != 0U && enc_cal_ok != 0U)
  {
    g_motor_enable = 1U;
    g_foc_isr_enable = 1U;
  }

  uint32_t last_10ms_tick = HAL_GetTick();
  char rx_line[64];
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    uint32_t now_ms = HAL_GetTick();

    /* 非阻塞解析 VOFA+ 指令 (VEL=50 / RPM=600 / IQ=0.2 / VKP / VKI / VBETA / PLLBW / ACC / EN) */
    while (vofa_rx_readline(rx_line, sizeof(rx_line)) != 0U)
    {
      process_vofa_command(rx_line);
    }

    /* 100 Hz: 采母线电压 + 更新状态灯 + 向 VOFA+ 推 6 路速度环验收波形 */
    if ((now_ms - last_10ms_tick) >= 10U)
    {
      last_10ms_tick = now_ms;

      (void)bsp_vbus_sample(&g_vbus);

      bsp_led_state_t led_state = LED_STATE_NORMAL;
      if (g_curr.ocp_tripped != 0U)
      {
        led_state = LED_STATE_FAULT_OCP;
      }
      else if ((bsp_vbus_get_status(&g_vbus) != VBUS_STATUS_OK) ||
               (g_curr.calibrated == 0U) ||
               (g_foc.calibrated == 0U))
      {
        led_state = LED_STATE_FAULT_VBUS;
      }
      bsp_led_update_state(led_state, now_ms);

      /* VOFA+ JustFloat 6 通道速度环验收波形:
       * I0: vel_target 目标角速度 (rad/s)
       * I1: vel_meas   实测角速度 (rad/s, 紧贴 I0 跟踪!)
       * I2: iq_ref     速度环输出目标力矩电流 (A)
       * I3: iq_filt    实测力矩电流 (A)
       * I4: id_filt    实测直轴电流 (A, 应锁死 0.000A)
       * I5: uq_out     内环输出 q 轴电压 (V)
       */
      float vofa_ch[6];
      vofa_ch[0] = g_vel_loop.vel_ramped;
      vofa_ch[1] = g_foc.mech_vel_signed;
      vofa_ch[2] = g_curr_loop.iq_ref;
      vofa_ch[3] = g_curr.iq_filt;
      vofa_ch[4] = g_curr.id_filt;
      vofa_ch[5] = g_curr_loop.uq_out;
      (void)vofa_send_justfloat(vofa_ch, 6U);
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV2;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};
  ADC_InjectionConfTypeDef sConfigInjected = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.GainCompensation = 0;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_92CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Injected Channel
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_VOPAMP1;
  sConfigInjected.InjectedRank = ADC_INJECTED_RANK_1;
  sConfigInjected.InjectedSamplingTime = ADC_SAMPLETIME_12CYCLES_5;
  sConfigInjected.InjectedSingleDiff = ADC_SINGLE_ENDED;
  sConfigInjected.InjectedOffsetNumber = ADC_OFFSET_NONE;
  sConfigInjected.InjectedOffset = 0;
  sConfigInjected.InjectedNbrOfConversion = 1;
  sConfigInjected.InjectedDiscontinuousConvMode = DISABLE;
  sConfigInjected.AutoInjectedConv = DISABLE;
  sConfigInjected.QueueInjectedContext = DISABLE;
  sConfigInjected.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJEC_T1_CC4;
  sConfigInjected.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONV_EDGE_RISING;
  sConfigInjected.InjecOversamplingMode = DISABLE;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &sConfigInjected) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief ADC2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC2_Init(void)
{

  /* USER CODE BEGIN ADC2_Init 0 */

  /* USER CODE END ADC2_Init 0 */

  ADC_InjectionConfTypeDef sConfigInjected = {0};

  /* USER CODE BEGIN ADC2_Init 1 */

  /* USER CODE END ADC2_Init 1 */

  /** Common config
  */
  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc2.Init.Resolution = ADC_RESOLUTION_12B;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.GainCompensation = 0;
  hadc2.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc2.Init.LowPowerAutoWait = DISABLE;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.NbrOfConversion = 1;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.DMAContinuousRequests = DISABLE;
  hadc2.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc2.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Injected Channel
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_VOPAMP2;
  sConfigInjected.InjectedRank = ADC_INJECTED_RANK_1;
  sConfigInjected.InjectedSamplingTime = ADC_SAMPLETIME_12CYCLES_5;
  sConfigInjected.InjectedSingleDiff = ADC_SINGLE_ENDED;
  sConfigInjected.InjectedOffsetNumber = ADC_OFFSET_NONE;
  sConfigInjected.InjectedOffset = 0;
  sConfigInjected.InjectedNbrOfConversion = 2;
  sConfigInjected.InjectedDiscontinuousConvMode = DISABLE;
  sConfigInjected.AutoInjectedConv = DISABLE;
  sConfigInjected.QueueInjectedContext = DISABLE;
  sConfigInjected.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJEC_T1_CC4;
  sConfigInjected.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONV_EDGE_RISING;
  sConfigInjected.InjecOversamplingMode = DISABLE;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc2, &sConfigInjected) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Injected Channel
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_VOPAMP3_ADC2;
  sConfigInjected.InjectedRank = ADC_INJECTED_RANK_2;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc2, &sConfigInjected) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC2_Init 2 */

  /* USER CODE END ADC2_Init 2 */

}

/**
  * @brief CORDIC Initialization Function
  * @param None
  * @retval None
  */
static void MX_CORDIC_Init(void)
{

  /* USER CODE BEGIN CORDIC_Init 0 */

  /* USER CODE END CORDIC_Init 0 */

  /* USER CODE BEGIN CORDIC_Init 1 */

  /* USER CODE END CORDIC_Init 1 */
  hcordic.Instance = CORDIC;
  if (HAL_CORDIC_Init(&hcordic) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CORDIC_Init 2 */

  /* USER CODE END CORDIC_Init 2 */

}

/**
  * @brief FDCAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_FDCAN1_Init(void)
{

  /* USER CODE BEGIN FDCAN1_Init 0 */

  /* USER CODE END FDCAN1_Init 0 */

  /* USER CODE BEGIN FDCAN1_Init 1 */

  /* USER CODE END FDCAN1_Init 1 */
  hfdcan1.Instance = FDCAN1;
  hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan1.Init.AutoRetransmission = ENABLE;
  hfdcan1.Init.TransmitPause = DISABLE;
  hfdcan1.Init.ProtocolException = DISABLE;
  hfdcan1.Init.NominalPrescaler = 10;
  hfdcan1.Init.NominalSyncJumpWidth = 1;
  hfdcan1.Init.NominalTimeSeg1 = 13;
  hfdcan1.Init.NominalTimeSeg2 = 3;
  hfdcan1.Init.DataPrescaler = 1;
  hfdcan1.Init.DataSyncJumpWidth = 1;
  hfdcan1.Init.DataTimeSeg1 = 1;
  hfdcan1.Init.DataTimeSeg2 = 1;
  hfdcan1.Init.StdFiltersNbr = 1;
  hfdcan1.Init.ExtFiltersNbr = 0;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN1_Init 2 */

  /* USER CODE END FDCAN1_Init 2 */

}

/**
  * @brief OPAMP1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_OPAMP1_Init(void)
{

  /* USER CODE BEGIN OPAMP1_Init 0 */

  /* USER CODE END OPAMP1_Init 0 */

  /* USER CODE BEGIN OPAMP1_Init 1 */

  /* USER CODE END OPAMP1_Init 1 */
  hopamp1.Instance = OPAMP1;
  hopamp1.Init.PowerMode = OPAMP_POWERMODE_HIGHSPEED;
  hopamp1.Init.Mode = OPAMP_PGA_MODE;
  hopamp1.Init.NonInvertingInput = OPAMP_NONINVERTINGINPUT_IO0;
  hopamp1.Init.InternalOutput = ENABLE;
  hopamp1.Init.TimerControlledMuxmode = OPAMP_TIMERCONTROLLEDMUXMODE_DISABLE;
  hopamp1.Init.PgaConnect = OPAMP_PGA_CONNECT_INVERTINGINPUT_IO0_BIAS;
  hopamp1.Init.PgaGain = OPAMP_PGA_GAIN_8_OR_MINUS_7;
  hopamp1.Init.UserTrimming = OPAMP_TRIMMING_FACTORY;
  if (HAL_OPAMP_Init(&hopamp1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN OPAMP1_Init 2 */

  /* USER CODE END OPAMP1_Init 2 */

}

/**
  * @brief OPAMP2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_OPAMP2_Init(void)
{

  /* USER CODE BEGIN OPAMP2_Init 0 */

  /* USER CODE END OPAMP2_Init 0 */

  /* USER CODE BEGIN OPAMP2_Init 1 */

  /* USER CODE END OPAMP2_Init 1 */
  hopamp2.Instance = OPAMP2;
  hopamp2.Init.PowerMode = OPAMP_POWERMODE_HIGHSPEED;
  hopamp2.Init.Mode = OPAMP_PGA_MODE;
  hopamp2.Init.NonInvertingInput = OPAMP_NONINVERTINGINPUT_IO0;
  hopamp2.Init.InternalOutput = ENABLE;
  hopamp2.Init.TimerControlledMuxmode = OPAMP_TIMERCONTROLLEDMUXMODE_DISABLE;
  hopamp2.Init.PgaConnect = OPAMP_PGA_CONNECT_INVERTINGINPUT_IO0_BIAS;
  hopamp2.Init.PgaGain = OPAMP_PGA_GAIN_8_OR_MINUS_7;
  hopamp2.Init.UserTrimming = OPAMP_TRIMMING_FACTORY;
  if (HAL_OPAMP_Init(&hopamp2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN OPAMP2_Init 2 */

  /* USER CODE END OPAMP2_Init 2 */

}

/**
  * @brief OPAMP3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_OPAMP3_Init(void)
{

  /* USER CODE BEGIN OPAMP3_Init 0 */

  /* USER CODE END OPAMP3_Init 0 */

  /* USER CODE BEGIN OPAMP3_Init 1 */

  /* USER CODE END OPAMP3_Init 1 */
  hopamp3.Instance = OPAMP3;
  hopamp3.Init.PowerMode = OPAMP_POWERMODE_HIGHSPEED;
  hopamp3.Init.Mode = OPAMP_PGA_MODE;
  hopamp3.Init.NonInvertingInput = OPAMP_NONINVERTINGINPUT_IO0;
  hopamp3.Init.InternalOutput = ENABLE;
  hopamp3.Init.TimerControlledMuxmode = OPAMP_TIMERCONTROLLEDMUXMODE_DISABLE;
  hopamp3.Init.PgaConnect = OPAMP_PGA_CONNECT_INVERTINGINPUT_IO0_BIAS;
  hopamp3.Init.PgaGain = OPAMP_PGA_GAIN_8_OR_MINUS_7;
  hopamp3.Init.UserTrimming = OPAMP_TRIMMING_FACTORY;
  if (HAL_OPAMP_Init(&hopamp3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN OPAMP3_Init 2 */

  /* USER CODE END OPAMP3_Init 2 */

}

/**
  * @brief SPI3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI3_Init(void)
{

  /* USER CODE BEGIN SPI3_Init 0 */

  /* USER CODE END SPI3_Init 0 */

  /* USER CODE BEGIN SPI3_Init 1 */

  /* USER CODE END SPI3_Init 1 */
  /* SPI3 parameter configuration*/
  hspi3.Instance = SPI3;
  hspi3.Init.Mode = SPI_MODE_MASTER;
  hspi3.Init.Direction = SPI_DIRECTION_2LINES_RXONLY;
  hspi3.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi3.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi3.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi3.Init.NSS = SPI_NSS_SOFT;
  hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
  hspi3.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi3.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi3.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi3.Init.CRCPolynomial = 7;
  hspi3.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi3.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI3_Init 2 */

  /* USER CODE END SPI3_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
  htim1.Init.Period = 4249;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.Pulse = 4240;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 51;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.BreakAFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.Break2AFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMAMUX1_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LED_G_Pin|LED_B_Pin|ENC_CSN_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : LED_R_Pin */
  GPIO_InitStruct.Pin = LED_R_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_R_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LED_G_Pin LED_B_Pin */
  GPIO_InitStruct.Pin = LED_G_Pin|LED_B_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : ENC_CSN_Pin */
  GPIO_InitStruct.Pin = ENC_CSN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(ENC_CSN_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  vofa_tx_cplt_handler(huart);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  vofa_rx_cplt_handler(huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  vofa_uart_error_handler(huart);
}

/* 20 kHz (每 50us) TIM1_CH4 触发 ADC1/ADC2 同步注入完成回调: 实时电流闭环 FOC 核心中断! */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance != ADC2)
  {
    return;
  }

  /* 1. 采样三相下桥臂电流 + 零偏校准 + 过流检查 */
  uint8_t curr_ok = foc_current_isr_sample(&g_curr);

  if (g_foc_isr_enable == 0U)
  {
    return;
  }

  /* 2. 安全联锁: 过流 / 母线异常 / 用户失能时立即关断功率管并清零双环积分 */
  if ((curr_ok == 0U) || (bsp_vbus_get_status(&g_vbus) != VBUS_STATUS_OK) || (g_motor_enable == 0U))
  {
    foc_curr_loop_reset(&g_curr_loop);
    foc_vel_loop_reset(&g_vel_loop, g_foc.mech_vel_signed);
    if (g_pwm.enabled != 0U)
    {
      foc_disable(&g_foc);
    }
    return;
  }

  if (g_pwm.enabled == 0U)
  {
    (void)foc_pwm_enable(&g_pwm);
  }

  /* 3. 20 kHz 读取编码器 (使用上一拍实测 Iq 做电磁加速度前馈, 消除观测器滞后!) -> 算电角 -> CORDIC -> Clarke/Park */
  float obs_accel_ff = (float)g_foc.sensor_dir * FOC_OBS_KM_FF * g_curr.iq;
  (void)mt6701_update_with_ff(&g_encoder, FOC_PWM_PERIOD_S, obs_accel_ff);
  foc_update_angle(&g_foc);

  float sin_t = 0.0f, cos_t = 1.0f;
  foc_sincos(g_foc.elec_angle_rad, &sin_t, &cos_t);
  foc_current_update_dq(&g_curr, sin_t, cos_t);

  /* 4. 外环 4 kHz (每 5 拍 20 kHz 中断执行 1 次) 2-DOF 速度环 -> 输出 Iq_ref */
  if (g_ctrl_mode == 1U)
  {
    g_vel_div_cnt++;
    if (g_vel_div_cnt >= FOC_VEL_LOOP_DIV)
    {
      g_vel_div_cnt = 0U;
      g_curr_loop.id_ref = 0.0f;
      g_curr_loop.iq_ref = foc_vel_loop_step(&g_vel_loop,
                                             g_foc.mech_vel_signed,
                                             FOC_VEL_LOOP_DT_S,
                                             g_curr_loop.saturated);
    }
  }
  else if (g_step_test_active != 0U)
  {
    uint32_t tk = g_step_test_tick;
    if (tk < 100U) {
      g_curr_loop.id_ref = 0.0f;
      g_curr_loop.iq_ref = 0.0f;
    } else if (tk < 600U) {
      g_curr_loop.id_ref = g_step_test_amp_a;
      g_curr_loop.iq_ref = 0.0f;
    } else if (tk < FOC_SCOPE_LEN) {
      g_curr_loop.id_ref = 0.0f;
      g_curr_loop.iq_ref = 0.0f;
    } else {
      g_curr_loop.id_ref = 0.0f;
      g_curr_loop.iq_ref = 0.0f;
      g_step_test_active = 0U;
    }
    g_step_test_tick = tk + 1U;
  }

  /* 5. 内环 20 kHz Id/Iq 电流闭环 PI + 交叉与反电势解耦 + 1.5 拍电角超前补偿 */
  float vbus_v = bsp_vbus_get_voltage(&g_vbus);
  float omega_e = g_foc.mech_vel_signed * (float)MOTOR_POLE_PAIRS;
  float ud = 0.0f, uq = 0.0f;
  foc_curr_loop_step(&g_curr_loop, g_curr.id, g_curr.iq,
                     omega_e, vbus_v, FOC_PWM_PERIOD_S,
                     &ud, &uq);

  float theta_out = foc_wrap_0_2pi(g_foc.elec_angle_rad + (1.5f * FOC_PWM_PERIOD_S * omega_e));
  float sin_out = sin_t, cos_out = cos_t;
  foc_sincos(theta_out, &sin_out, &cos_out);

  float u_alpha = 0.0f, u_beta = 0.0f;
  float ta = 0.5f, tb = 0.5f, tc = 0.5f;
  g_foc.ud_cmd = ud;
  g_foc.uq_cmd = uq;
  foc_inv_park(ud, uq, sin_out, cos_out, &u_alpha, &u_beta);
  foc_svpwm(u_alpha, u_beta, vbus_v, g_curr_loop.v_limit, &ta, &tb, &tc);
  foc_pwm_set_duty(&g_pwm, ta, tb, tc);

  /* 6. 片内高速录波:
   *    CH0: vel_ramped (0.01 rad/s) | CH1: vel_pll (0.01 rad/s) | CH2: vel_raw (0.01 rad/s)
   *    CH3: iq_ref (0.1 mA)         | CH4: iq_meas (0.1 mA)     | CH5: id_meas (0.1 mA) */
  foc_scope_isr_push(&g_scope,
                     g_vel_loop.vel_ramped * 0.01f,
                     g_foc.mech_vel_signed * 0.01f,
                     ((float)g_foc.sensor_dir * g_encoder.vel_raw_rads) * 0.01f,
                     g_curr_loop.iq_ref,
                     g_curr.iq,
                     g_curr.id,
                     g_foc.mech_vel_signed, g_vel_loop.vel_target,
                     vbus_v);
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
