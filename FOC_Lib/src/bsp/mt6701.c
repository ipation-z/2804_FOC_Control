#include "mt6701.h"

/* CRC-6 查表 (多项式 X^6 + X + 1 = 0x43, MSB 先行, 6-bit 分块) */
static const uint8_t s_crc6_lut[64] = {
    0x00, 0x03, 0x06, 0x05, 0x0C, 0x0F, 0x0A, 0x09,
    0x18, 0x1B, 0x1E, 0x1D, 0x14, 0x17, 0x12, 0x11,
    0x30, 0x33, 0x36, 0x35, 0x3C, 0x3F, 0x3A, 0x39,
    0x28, 0x2B, 0x2E, 0x2D, 0x24, 0x27, 0x22, 0x21,
    0x23, 0x20, 0x25, 0x26, 0x2F, 0x2C, 0x29, 0x2A,
    0x3B, 0x38, 0x3D, 0x3E, 0x37, 0x34, 0x31, 0x32,
    0x13, 0x10, 0x15, 0x16, 0x1F, 0x1C, 0x19, 0x1A,
    0x0B, 0x08, 0x0D, 0x0E, 0x07, 0x04, 0x01, 0x02
};

static inline float wrap_0_2pi(float angle)
{
    while (angle >= MT6701_TWO_PI) {
        angle -= MT6701_TWO_PI;
    }
    while (angle < 0.0f) {
        angle += MT6701_TWO_PI;
    }
    return angle;
}

static inline float wrap_pm_pi(float delta)
{
    if (delta > MT6701_PI) {
        delta -= MT6701_TWO_PI;
    } else if (delta < -MT6701_PI) {
        delta += MT6701_TWO_PI;
    }
    return delta;
}

/* 约 200ns CSN 建立延时 (170 MHz 下 > 32 个 NOP, 满足 MT6701 t_CSN >= 100ns) */
static inline void mt6701_cs_delay(void)
{
    for (volatile uint32_t i = 0U; i < 12U; i++) {
        __NOP();
    }
}

/*
 * 中断安全的 SPI3 RXONLY 3字节读取:
 * 1) 短临界区(~5us)防止 RXONLY 关 SPE 窗口被 SysTick/DMA 中断打断导致 FIFO 错位/OVR
 * 2) 不依赖 HAL_GetTick(), 后续可直接安全放进 20kHz 高优先级 FOC 中断里调用
 */
static uint8_t mt6701_spi_read_3bytes(SPI_HandleTypeDef *hspi, uint8_t rx[3])
{
    SPI_TypeDef *spi = hspi->Instance;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    CLEAR_BIT(spi->CR1, SPI_CR1_SPE);
    while ((spi->SR & SPI_SR_FRLVL) != 0U) {
        (void)*(__IO uint8_t *)&spi->DR;
    }
    (void)spi->SR;

    SET_BIT(spi->CR2, SPI_CR2_FRXTH);
    SET_BIT(spi->CR1, SPI_CR1_SPE);

    uint8_t ok = 1U;
    for (uint32_t i = 0U; i < 3U; i++) {
        uint32_t timeout = 4000U;
        while ((spi->SR & SPI_SR_RXNE) == 0U) {
            if (--timeout == 0U) {
                ok = 0U;
                break;
            }
        }
        if (!ok) {
            break;
        }
        if (i == 2U) {
            CLEAR_BIT(spi->CR1, SPI_CR1_SPE);
        }
        rx[i] = *(__IO uint8_t *)&spi->DR;
    }

    CLEAR_BIT(spi->CR1, SPI_CR1_SPE);
    uint32_t bsy_to = 4000U;
    while (((spi->SR & SPI_SR_BSY) != 0U) && (--bsy_to > 0U)) {
    }
    while ((spi->SR & SPI_SR_FRLVL) != 0U) {
        (void)*(__IO uint8_t *)&spi->DR;
    }
    (void)spi->SR;

    if (primask == 0U) {
        __enable_irq();
    }
    return ok;
}

uint8_t mt6701_crc6(uint32_t data18)
{
    uint8_t c0 = (uint8_t)((data18 >> 12) & 0x3FU);
    uint8_t c1 = (uint8_t)((data18 >> 6) & 0x3FU);
    uint8_t c2 = (uint8_t)(data18 & 0x3FU);
    uint8_t crc = s_crc6_lut[c0];
    crc = s_crc6_lut[crc ^ c1];
    crc = s_crc6_lut[crc ^ c2];
    return crc;
}

void mt6701_set_pll_bandwidth(mt6701_t *enc, float pll_bw_rads)
{
    if (enc == NULL || pll_bw_rads <= 0.0f) {
        return;
    }
    /* 临界阻尼二阶 PLL: kp = 2 * wn, ki = wn^2 */
    enc->pll_kp = 2.0f * pll_bw_rads;
    enc->pll_ki = pll_bw_rads * pll_bw_rads;
}

void mt6701_init(mt6701_t *enc,
                 SPI_HandleTypeDef *hspi,
                 GPIO_TypeDef *cs_port,
                 uint16_t cs_pin,
                 float pll_bw_rads)
{
    if (enc == NULL) {
        return;
    }

    enc->hspi = hspi;
    enc->cs_port = cs_port;
    enc->cs_pin = cs_pin;

    enc->raw_bytes[0] = 0U;
    enc->raw_bytes[1] = 0U;
    enc->raw_bytes[2] = 0U;
    enc->raw_frame24 = 0U;
    enc->raw_angle = 0U;
    enc->mag_status = 0U;
    enc->rx_crc = 0U;
    enc->calc_crc = 0U;
    enc->crc_ok = 0U;
    enc->read_count = 0U;
    enc->crc_err_count = 0U;

    enc->mech_angle_rad = 0.0f;
    enc->mech_angle_deg = 0.0f;
    enc->prev_mech_angle_rad = 0.0f;
    enc->full_rotations = 0;
    enc->total_angle_rad = 0.0f;
    enc->initialized = 0U;

    enc->vel_raw_rads = 0.0f;
    enc->pll_pos_rad = 0.0f;
    enc->pll_vel_rads = 0.0f;
    mt6701_set_pll_bandwidth(enc, pll_bw_rads);

    /* 确保片选空闲为高电平 */
    HAL_GPIO_WritePin(enc->cs_port, enc->cs_pin, GPIO_PIN_SET);
}

uint8_t mt6701_update(mt6701_t *enc, float dt_s)
{
    return mt6701_update_with_ff(enc, dt_s, 0.0f);
}

uint8_t mt6701_update_with_ff(mt6701_t *enc, float dt_s, float accel_ff_rads2)
{
    if (enc == NULL || enc->hspi == NULL) {
        return 0U;
    }

    uint8_t rx[3] = {0U, 0U, 0U};

    /* 1. 拉低 CSN 启动一次 24-bit SSI 移位输出 (中断安全直读寄存器) */
    HAL_GPIO_WritePin(enc->cs_port, enc->cs_pin, GPIO_PIN_RESET);
    mt6701_cs_delay();
    uint8_t spi_ok = mt6701_spi_read_3bytes(enc->hspi, rx);
    HAL_GPIO_WritePin(enc->cs_port, enc->cs_pin, GPIO_PIN_SET);

    enc->read_count++;
    enc->raw_bytes[0] = rx[0];
    enc->raw_bytes[1] = rx[1];
    enc->raw_bytes[2] = rx[2];

    if (spi_ok == 0U) {
        enc->crc_ok = 0U;
        enc->crc_err_count++;
        return 0U;
    }

    /* 2. 解析 24-bit SSI 帧: [23:10]=D[13:0], [9:6]=Mg[3:0], [5:0]=CRC[5:0] */
    uint32_t frame24 = ((uint32_t)rx[0] << 16) | ((uint32_t)rx[1] << 8) | (uint32_t)rx[2];
    uint32_t data18  = (frame24 >> 6) & 0x3FFFFUL;
    uint8_t rx_crc   = (uint8_t)(frame24 & 0x3FU);
    uint8_t calc_crc = mt6701_crc6(data18);

    enc->raw_frame24 = frame24;
    enc->rx_crc = rx_crc;
    enc->calc_crc = calc_crc;

    /* 排除全 0 / 全 1 悬空总线导致的巧合 CRC=0 假通过 */
    if ((frame24 == 0x000000UL) || (frame24 == 0xFFFFFFUL) || (rx_crc != calc_crc)) {
        enc->crc_ok = 0U;
        enc->crc_err_count++;
        return 0U;
    }

    enc->crc_ok = 1U;
    enc->raw_angle = (uint16_t)((frame24 >> 10) & 0x3FFFUL);
    enc->mag_status = (uint8_t)((frame24 >> 6) & 0x0FUL);

    float angle_rad = (float)enc->raw_angle * MT6701_RAD_PER_COUNT;
    enc->mech_angle_rad = angle_rad;
    enc->mech_angle_deg = (float)enc->raw_angle * MT6701_DEG_PER_COUNT;

    /* 3. 首帧初始化多圈与 PLL 角度 */
    if (!enc->initialized) {
        enc->prev_mech_angle_rad = angle_rad;
        enc->full_rotations = 0;
        enc->total_angle_rad = angle_rad;
        enc->pll_pos_rad = angle_rad;
        enc->pll_vel_rads = 0.0f;
        enc->vel_raw_rads = 0.0f;
        enc->initialized = 1U;
        return 1U;
    }

    /* 4. 跨零点多圈计数 (Unwrap) */
    float delta = angle_rad - enc->prev_mech_angle_rad;
    if (delta > MT6701_PI) {
        enc->full_rotations--;
        delta -= MT6701_TWO_PI;
    } else if (delta < -MT6701_PI) {
        enc->full_rotations++;
        delta += MT6701_TWO_PI;
    }
    enc->prev_mech_angle_rad = angle_rad;
    enc->total_angle_rad = ((float)enc->full_rotations * MT6701_TWO_PI) + angle_rad;

    /* 5. 更新转速估算 (带电磁力矩前馈的二阶龙伯格/PLL 观测器) */
    if (dt_s > 0.0f) {
        enc->vel_raw_rads = delta / dt_s;

        float pll_err = wrap_pm_pi(angle_rad - enc->pll_pos_rad);
        enc->pll_pos_rad = wrap_0_2pi(enc->pll_pos_rad + (enc->pll_vel_rads + enc->pll_kp * pll_err) * dt_s);
        enc->pll_vel_rads += ((enc->pll_ki * pll_err) + accel_ff_rads2) * dt_s;
    }

    return 1U;
}
