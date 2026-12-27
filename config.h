#ifndef _CONFIG_H_
#define _CONFIG_H_

#include <stdint.h>
#include <stdbool.h>

#define CONFIG_MAGIC    0x5A583035  // "ZX05" (Dual-Core AI + Auto-Strafe Blend)
#define NUM_BUTTONS     16
#define ADC_CH_DISABLED 4

typedef enum {
    ACT_NONE  = 0,
    ACT_UP    = 1,
    ACT_DOWN  = 2,
    ACT_LEFT  = 3,
    ACT_RIGHT = 4,
    ACT_A     = 5,
    ACT_B     = 6,
    ACT_X     = 7,
    ACT_Y     = 8,
    ACT_LB    = 9,
    ACT_RB    = 10,
    ACT_LT    = 11,
    ACT_RT    = 12,
    ACT_L3    = 13,
    ACT_R3    = 14,
    ACT_START = 15,
    ACT_BACK  = 16,
    ACT_GUIDE = 17,
    ACT_COUNT = 18
} action_id_t;

typedef enum {
    CURVE_LINEAR      = 0,
    CURVE_EXPONENTIAL = 1,
    CURVE_SCURVE      = 2,
    CURVE_DYNAMIC_FPS = 3
} response_curve_t;

typedef enum {
    SOCD_NEUTRAL      = 0,
    SOCD_UP_PRIORITY  = 1,
    SOCD_LAST_INPUT   = 2
} socd_mode_t;

typedef struct {
    uint16_t min;
    uint16_t center;
    uint16_t max;
    uint8_t  invert;
    uint8_t  adc_ch;
} axis_cal_t;

typedef struct {
    uint32_t   magic;
    axis_cal_t lx;
    axis_cal_t ly;
    axis_cal_t rx;
    axis_cal_t ry;

    uint8_t    dz_in_l;
    uint8_t    dz_out_l;
    uint8_t    dz_in_r;
    uint8_t    dz_out_r;

    uint8_t    curve_l;
    uint8_t    curve_r;

    uint8_t    debounce_ms;
    uint8_t    socd_mode;

    uint8_t    pin_action[NUM_BUTTONS];

    // Macro Auto-Strafe Blend (LB + RB)
    uint8_t    strafe_en;
    uint16_t   strafe_ms;
    uint8_t    strafe_amp;
    uint8_t    strafe_mode;

    // Motor IA Dual-Core (Core 1)
    uint8_t    ai_en;        // 0 = Off, 1 = On

    uint32_t   checksum;
} controller_config_t;

extern controller_config_t g_cfg;

void config_load_defaults(controller_config_t * cfg);
void config_load_from_flash(void);
void config_save_to_flash(void);
void process_stick(uint16_t raw_x, uint16_t raw_y,
                   const axis_cal_t * cal_x, const axis_cal_t * cal_y,
                   uint8_t dz_in_pct, uint8_t dz_out_pct, uint8_t curve_mode,
                   int16_t * out_x, int16_t * out_y);

#endif
