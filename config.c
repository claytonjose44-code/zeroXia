#include "config.h"
#include "hardware/flash.h"
#include "hardware/sync.h"
#include <string.h>
#include <math.h>

#define FLASH_TARGET_OFFSET (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)

controller_config_t g_cfg;

static uint32_t calc_checksum(const controller_config_t * cfg) {
    const uint8_t * data = (const uint8_t *) cfg;
    uint32_t sum = 0x811C9DC5;
    size_t len = sizeof(controller_config_t) - sizeof(uint32_t);
    for (size_t i = 0; i < len; i++) {
        sum ^= data[i];
        sum *= 0x01000193;
    }
    return sum;
}

void config_load_defaults(controller_config_t * cfg) {
    memset(cfg, 0, sizeof(controller_config_t));
    cfg->magic = CONFIG_MAGIC;

    axis_cal_t def = { .min = 200, .center = 2048, .max = 3900, .invert = 0, .adc_ch = 0 };
    cfg->lx = def; cfg->lx.adc_ch = 0;
    cfg->ly = def; cfg->ly.adc_ch = 1; cfg->ly.invert = 1;
    cfg->rx = def; cfg->rx.adc_ch = 2;
    cfg->ry = def; cfg->ry.adc_ch = 3; cfg->ry.invert = 1;

    cfg->dz_in_l     = 5;
    cfg->dz_out_l    = 98;
    cfg->dz_in_r     = 5;
    cfg->dz_out_r    = 98;
    cfg->curve_l     = CURVE_LINEAR;
    cfg->curve_r     = CURVE_DYNAMIC_FPS;
    cfg->debounce_ms = 5;
    cfg->socd_mode   = SOCD_NEUTRAL;

    for (uint8_t i = 0; i < NUM_BUTTONS; i++) {
        cfg->pin_action[i] = i + 1;
    }

    cfg->strafe_en   = 1;
    cfg->strafe_ms   = 220;
    cfg->strafe_amp  = 70;
    cfg->strafe_mode = 0;
    cfg->ai_en       = 1;

    cfg->checksum = calc_checksum(cfg);
}

void config_load_from_flash(void) {
    const controller_config_t * flash_cfg =
        (const controller_config_t *) (XIP_BASE + FLASH_TARGET_OFFSET);

    if (flash_cfg->magic == CONFIG_MAGIC &&
        flash_cfg->checksum == calc_checksum(flash_cfg)) {
        memcpy(&g_cfg, flash_cfg, sizeof(controller_config_t));
    } else {
        config_load_defaults(&g_cfg);
    }
}

void config_save_to_flash(void) {
    g_cfg.magic = CONFIG_MAGIC;
    g_cfg.checksum = calc_checksum(&g_cfg);

    uint8_t page_buf[FLASH_PAGE_SIZE];
    memset(page_buf, 0xFF, sizeof(page_buf));
    memcpy(page_buf, &g_cfg, sizeof(controller_config_t));

    uint32_t ints = save_and_disable_interrupts();
    flash_range_erase(FLASH_TARGET_OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(FLASH_TARGET_OFFSET, page_buf, FLASH_PAGE_SIZE);
    restore_interrupts(ints);
}

static float normalize_axis(uint16_t raw, const axis_cal_t * cal) {
    if (cal->adc_ch >= ADC_CH_DISABLED) {
        return 0.0f;
    }

    float val = 0.0f;
    if (raw >= cal->center) {
        float span = (float)(cal->max > cal->center ? (cal->max - cal->center) : 1);
        val = (float)(raw - cal->center) / span;
    } else {
        float span = (float)(cal->center > cal->min ? (cal->center - cal->min) : 1);
        val = -(float)(cal->center - raw) / span;
    }

    if (val >  1.0f) val =  1.0f;
    if (val < -1.0f) val = -1.0f;
    if (cal->invert) val = -val;
    return val;
}

static float apply_curve(float t, uint8_t curve_mode) {
    switch (curve_mode) {
        case CURVE_EXPONENTIAL:
            return powf(t, 1.75f);

        case CURVE_SCURVE: {
            float s = t * t * (3.0f - 2.0f * t);
            return 0.30f * t + 0.70f * s;
        }

        case CURVE_DYNAMIC_FPS: {
            float s = t * t * (3.0f - 2.0f * t);
            float dyn = t + 0.50f * (t - s);
            if (dyn < 0.0f) dyn = 0.0f;
            if (dyn > 1.0f) dyn = 1.0f;
            return dyn;
        }

        case CURVE_LINEAR:
        default:
            return t;
    }
}

void process_stick(uint16_t raw_x, uint16_t raw_y,
                   const axis_cal_t * cal_x, const axis_cal_t * cal_y,
                   uint8_t dz_in_pct, uint8_t dz_out_pct, uint8_t curve_mode,
                   int16_t * out_x, int16_t * out_y) {
    float x = normalize_axis(raw_x, cal_x);
    float y = normalize_axis(raw_y, cal_y);

    float mag = sqrtf(x * x + y * y);
    float dz_in  = (float)dz_in_pct / 100.0f;
    float dz_out = (float)dz_out_pct / 100.0f;
    if (dz_out <= dz_in + 0.05f) dz_out = dz_in + 0.05f;

    if (mag <= dz_in || mag < 0.0001f) {
        *out_x = 0;
        *out_y = 0;
        return;
    }

    float norm_mag = (mag - dz_in) / (dz_out - dz_in);
    if (norm_mag > 1.0f) norm_mag = 1.0f;

    float curved_mag = apply_curve(norm_mag, curve_mode);

    float nx = (x / mag) * curved_mag;
    float ny = (y / mag) * curved_mag;

    int32_t ix = (int32_t)(nx * 32767.0f);
    int32_t iy = (int32_t)(ny * 32767.0f);

    if (ix >  32767) ix =  32767;
    if (ix < -32768) ix = -32768;
    if (iy >  32767) iy =  32767;
    if (iy < -32768) iy = -32768;

    *out_x = (int16_t)ix;
    *out_y = (int16_t)iy;
}
