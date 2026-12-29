#include "foc_scope.h"
#include "foc_config.h"

static inline int16_t float_to_i16_scaled(float val, float scale)
{
    float s = val * scale;
    if (s > 32767.0f) {
        return 32767;
    }
    if (s < -32767.0f) {
        return -32767;
    }
    return (int16_t)((s >= 0.0f) ? (s + 0.5f) : (s - 0.5f));
}

void foc_scope_init(foc_scope_t *sc)
{
    sc->magic = FOC_SCOPE_MAGIC;
    sc->state = SCOPE_IDLE;
    sc->decim = 1U;
    sc->write_idx = 0U;
    sc->length = FOC_SCOPE_LEN;
    sc->sample_rate_hz = (uint32_t)FOC_PWM_FREQ_HZ;
    sc->vel_rad_s = 0.0f;
    sc->uq_v = 0.0f;
    sc->vbus_v = 0.0f;
    sc->decim_cnt = 0U;
}

void foc_scope_arm(foc_scope_t *sc, uint32_t decim)
{
    if (decim == 0U) {
        decim = 1U;
    }
    sc->state = SCOPE_IDLE;
    sc->decim = decim;
    sc->sample_rate_hz = (uint32_t)FOC_PWM_FREQ_HZ / decim;
    sc->write_idx = 0U;
    sc->decim_cnt = 0U;
    sc->state = SCOPE_RECORDING;
}

void foc_scope_isr_push(foc_scope_t *sc,
                        float iu, float iv, float iw,
                        float id, float iq, float ta,
                        float vel_rad_s, float uq_v, float vbus_v)
{
    if (sc->state != SCOPE_RECORDING) {
        return;
    }

    uint32_t d = sc->decim;
    if (d == 0U) {
        d = 1U;
    }

    if (sc->decim_cnt == 0U) {
        uint32_t idx = sc->write_idx;
        if (idx < FOC_SCOPE_LEN) {
            sc->data[idx][0] = float_to_i16_scaled(iu, 10000.0f);
            sc->data[idx][1] = float_to_i16_scaled(iv, 10000.0f);
            sc->data[idx][2] = float_to_i16_scaled(iw, 10000.0f);
            sc->data[idx][3] = float_to_i16_scaled(id, 10000.0f);
            sc->data[idx][4] = float_to_i16_scaled(iq, 10000.0f);
            sc->data[idx][5] = float_to_i16_scaled(ta, 10000.0f);
            idx++;
            sc->write_idx = idx;
            if (idx >= FOC_SCOPE_LEN) {
                sc->sample_rate_hz = (uint32_t)FOC_PWM_FREQ_HZ / d;
                sc->vel_rad_s = vel_rad_s;
                sc->uq_v = uq_v;
                sc->vbus_v = vbus_v;
                sc->state = SCOPE_DONE;
                return;
            }
        } else {
            sc->state = SCOPE_DONE;
            return;
        }
    }

    sc->decim_cnt++;
    if (sc->decim_cnt >= d) {
        sc->decim_cnt = 0U;
    }
}
