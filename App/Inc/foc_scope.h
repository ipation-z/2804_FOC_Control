#ifndef FOC_SCOPE_H
#define FOC_SCOPE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FOC_SCOPE_LEN       1024U
#define FOC_SCOPE_CHANNELS  6U
#define FOC_SCOPE_MAGIC     0x53434F50UL /* "SCOP" */

typedef enum {
    SCOPE_IDLE      = 0U,
    SCOPE_RECORDING = 1U,
    SCOPE_DONE      = 2U,
} foc_scope_state_t;

typedef struct {
    uint32_t magic;
    volatile uint32_t state;         /* 0=IDLE, 1=RECORDING, 2=DONE */
    volatile uint32_t decim;         /* 抽样分频: 1=20kHz, 2=10kHz, 4=5kHz */
    volatile uint32_t write_idx;     /* 当前写入点位 0..FOC_SCOPE_LEN */
    uint32_t length;                 /* FOC_SCOPE_LEN */
    volatile uint32_t sample_rate_hz;/* 实际采样率 = 20000 / decim */
    volatile float vel_rad_s;        /* 采完瞬间机械角速度 (rad/s) */
    volatile float uq_v;             /* 采完瞬间 Uq 指令 (V) */
    volatile float vbus_v;           /* 采完瞬间母线电压 (V) */
    volatile uint32_t decim_cnt;

    /* 6 通道定点数缓冲 (比例因子统一 10000.0f):
     * [0] Iu (A * 10000)
     * [1] Iv (A * 10000)
     * [2] Iw (A * 10000)
     * [3] Id (A * 10000, 未滤波原始 20kHz 值)
     * [4] Iq (A * 10000, 未滤波原始 20kHz 值)
     * [5] Ta (SVPWM A 相占空比 * 10000, 0..10000)
     */
    int16_t data[FOC_SCOPE_LEN][FOC_SCOPE_CHANNELS];
} foc_scope_t;

void foc_scope_init(foc_scope_t *sc);
void foc_scope_arm(foc_scope_t *sc, uint32_t decim);

/**
 * @brief 在 20 kHz ISR 内零浮点开销记录 1 帧 (仅在 state==SCOPE_RECORDING 时写入)
 */
void foc_scope_isr_push(foc_scope_t *sc,
                        float iu, float iv, float iw,
                        float id, float iq, float ta,
                        float vel_rad_s, float uq_v, float vbus_v);

#ifdef __cplusplus
}
#endif

#endif /* FOC_SCOPE_H */
