#include "pico/stdlib.h"
#include "pico/bootrom.h"
#include "pico/multicore.h"
#include "hardware/adc.h"
#include "tusb.h"
#include "xinput_driver.h"
#include "config.h"
#include "ai_engine.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

static bool     btn_state[NUM_BUTTONS];
static uint32_t btn_lock_until_us[NUM_BUTTONS];

static bool last_horz_right = false;
static bool last_vert_up    = false;
static bool prev_left = false, prev_right = false, prev_up = false, prev_down = false;

static bool     strafe_was_active = false;
static uint32_t strafe_start_us   = 0;

static int32_t  filt_rx = 0;
static int32_t  filt_ry = 0;

static bool live_telemetry   = false;
static bool cal_range_active = false;
static char cmd_buf[128];
static uint8_t cmd_idx = 0;

static void init_hardware(void) {
    uint32_t now_us = time_us_32();
    for (uint i = 0; i < NUM_BUTTONS; i++) {
        gpio_init(i);
        gpio_set_dir(i, GPIO_IN);
        gpio_pull_up(i);
        btn_lock_until_us[i] = now_us;
    }

    sleep_ms(2);
    uint32_t raw_mask = ~gpio_get_all();
    for (uint i = 0; i < NUM_BUTTONS; i++) {
        btn_state[i] = (raw_mask >> i) & 1u;
    }

    adc_init();
    adc_gpio_init(26);
    adc_gpio_init(27);
    adc_gpio_init(28);
    adc_gpio_init(29);
}

static uint16_t read_adc_oversampled(uint channel) {
    adc_select_input(channel);
    (void) adc_read();
    uint32_t acc = 0;
    for (int i = 0; i < 8; i++) {
        acc += adc_read();
    }
    return (uint16_t)(acc >> 3);
}

static uint16_t apply_drift_offset(uint16_t raw, int16_t off) {
    int32_t v = (int32_t)raw - (int32_t)off;
    if (v < 0)    v = 0;
    if (v > 4095) v = 4095;
    return (uint16_t)v;
}

static void read_buttons_eager(uint32_t now_us) {
    uint32_t raw_mask = ~gpio_get_all();
    uint32_t lock_us  = (uint32_t)g_cfg.debounce_ms * 1000u;

    for (uint i = 0; i < NUM_BUTTONS; i++) {
        bool pressed = (raw_mask >> i) & 1u;
        if (pressed != btn_state[i]) {
            if ((int32_t)(now_us - btn_lock_until_us[i]) >= 0 || pressed) {
                btn_state[i] = pressed;
                btn_lock_until_us[i] = now_us + lock_us;
            }
        }
    }
}

static void cdc_send_str(const char * s) {
    if (!tud_cdc_connected()) return;
    size_t len = strlen(s);
    if (tud_cdc_write_available() >= len) {
        tud_cdc_write(s, len);
        tud_cdc_write_flush();
    }
}

static void send_config_json(void) {
    char out[540];
    int n = snprintf(out, sizeof(out),
        "{\"cfg\":1,"
        "\"dz_in_l\":%u,\"dz_out_l\":%u,\"dz_in_r\":%u,\"dz_out_r\":%u,"
        "\"curve_l\":%u,\"curve_r\":%u,\"deb\":%u,\"socd\":%u,"
        "\"inv_lx\":%u,\"inv_ly\":%u,\"inv_rx\":%u,\"inv_ry\":%u,"
        "\"st_en\":%u,\"st_ms\":%u,\"st_amp\":%u,\"st_mode\":%u,"
        "\"ai_en\":%u,"
        "\"ch\":[%u,%u,%u,%u],"
        "\"lx\":[%u,%u,%u],\"ly\":[%u,%u,%u],\"rx\":[%u,%u,%u],\"ry\":[%u,%u,%u],"
        "\"pins\":[",
        g_cfg.dz_in_l, g_cfg.dz_out_l, g_cfg.dz_in_r, g_cfg.dz_out_r,
        g_cfg.curve_l, g_cfg.curve_r, g_cfg.debounce_ms, g_cfg.socd_mode,
        g_cfg.lx.invert, g_cfg.ly.invert, g_cfg.rx.invert, g_cfg.ry.invert,
        g_cfg.strafe_en, g_cfg.strafe_ms, g_cfg.strafe_amp, g_cfg.strafe_mode,
        g_cfg.ai_en,
        g_cfg.lx.adc_ch, g_cfg.ly.adc_ch, g_cfg.rx.adc_ch, g_cfg.ry.adc_ch,
        g_cfg.lx.min, g_cfg.lx.center, g_cfg.lx.max,
        g_cfg.ly.min, g_cfg.ly.center, g_cfg.ly.max,
        g_cfg.rx.min, g_cfg.rx.center, g_cfg.rx.max,
        g_cfg.ry.min, g_cfg.ry.center, g_cfg.ry.max
    );

    for (uint8_t i = 0; i < NUM_BUTTONS; i++) {
        n += snprintf(out + n, sizeof(out) - (size_t)n, "%u%s",
                      g_cfg.pin_action[i], (i < NUM_BUTTONS - 1) ? "," : "]}\n");
    }
    cdc_send_str(out);
}

static uint8_t clamp_ch(int val) {
    return (val < 0 || val > ADC_CH_DISABLED) ? ADC_CH_DISABLED : (uint8_t)val;
}

static void handle_command(char * line, const uint16_t adc_raw[4]) {
    if (strcmp(line, "GET") == 0) {
        send_config_json();
    } else if (strncmp(line, "SET ", 4) == 0) {
        char * eq = strchr(line + 4, '=');
        if (!eq) return;
        *eq = '\0';
        const char * key = line + 4;
        int val = atoi(eq + 1);

        if      (strcmp(key, "dz_in_l")  == 0) g_cfg.dz_in_l     = (uint8_t)(val < 0 ? 0 : (val > 40 ? 40 : val));
        else if (strcmp(key, "dz_out_l") == 0) g_cfg.dz_out_l    = (uint8_t)(val < 60 ? 60 : (val > 100 ? 100 : val));
        else if (strcmp(key, "dz_in_r")  == 0) g_cfg.dz_in_r     = (uint8_t)(val < 0 ? 0 : (val > 40 ? 40 : val));
        else if (strcmp(key, "dz_out_r") == 0) g_cfg.dz_out_r    = (uint8_t)(val < 60 ? 60 : (val > 100 ? 100 : val));
        else if (strcmp(key, "curve_l")  == 0) g_cfg.curve_l     = (uint8_t)(val & 3);
        else if (strcmp(key, "curve_r")  == 0) g_cfg.curve_r     = (uint8_t)(val & 3);
        else if (strcmp(key, "deb")      == 0) g_cfg.debounce_ms = (uint8_t)(val < 0 ? 0 : (val > 20 ? 20 : val));
        else if (strcmp(key, "socd")     == 0) g_cfg.socd_mode   = (uint8_t)(val % 3);
        else if (strcmp(key, "inv_lx")   == 0) g_cfg.lx.invert   = (uint8_t)(val ? 1 : 0);
        else if (strcmp(key, "inv_ly")   == 0) g_cfg.ly.invert   = (uint8_t)(val ? 1 : 0);
        else if (strcmp(key, "inv_rx")   == 0) g_cfg.rx.invert   = (uint8_t)(val ? 1 : 0);
        else if (strcmp(key, "inv_ry")   == 0) g_cfg.ry.invert   = (uint8_t)(val ? 1 : 0);
        else if (strcmp(key, "ch_lx")    == 0) g_cfg.lx.adc_ch   = clamp_ch(val);
        else if (strcmp(key, "ch_ly")    == 0) g_cfg.ly.adc_ch   = clamp_ch(val);
        else if (strcmp(key, "ch_rx")    == 0) g_cfg.rx.adc_ch   = clamp_ch(val);
        else if (strcmp(key, "ch_ry")    == 0) g_cfg.ry.adc_ch   = clamp_ch(val);
        else if (strcmp(key, "st_en")    == 0) g_cfg.strafe_en   = (uint8_t)(val ? 1 : 0);
        else if (strcmp(key, "st_ms")    == 0) g_cfg.strafe_ms   = (uint16_t)(val < 60 ? 60 : (val > 600 ? 600 : val));
        else if (strcmp(key, "st_amp")   == 0) g_cfg.strafe_amp  = (uint8_t)(val < 20 ? 20 : (val > 100 ? 100 : val));
        else if (strcmp(key, "st_mode")  == 0) g_cfg.strafe_mode = (uint8_t)(val ? 1 : 0);
        else if (strcmp(key, "ai_en")    == 0) {
            g_cfg.ai_en = (uint8_t)(val ? 1 : 0);
            g_ai.enabled = (bool)g_cfg.ai_en;
        }
        else if (strncmp(key, "pin", 3)  == 0) {
            int idx = atoi(key + 3);
            if (idx >= 0 && idx < NUM_BUTTONS && val >= 0 && val < ACT_COUNT) {
                g_cfg.pin_action[idx] = (uint8_t)val;
            }
        }
        cdc_send_str("{\"ok\":\"set\"}\n");
    } else if (strcmp(line, "CAL_CENTER") == 0) {
        if (g_cfg.lx.adc_ch < 4) g_cfg.lx.center = adc_raw[g_cfg.lx.adc_ch];
        if (g_cfg.ly.adc_ch < 4) g_cfg.ly.center = adc_raw[g_cfg.ly.adc_ch];
        if (g_cfg.rx.adc_ch < 4) g_cfg.rx.center = adc_raw[g_cfg.rx.adc_ch];
        if (g_cfg.ry.adc_ch < 4) g_cfg.ry.center = adc_raw[g_cfg.ry.adc_ch];
        send_config_json();
    } else if (strcmp(line, "CAL_RANGE_START") == 0) {
        if (g_cfg.lx.adc_ch < 4) g_cfg.lx.min = g_cfg.lx.max = adc_raw[g_cfg.lx.adc_ch];
        if (g_cfg.ly.adc_ch < 4) g_cfg.ly.min = g_cfg.ly.max = adc_raw[g_cfg.ly.adc_ch];
        if (g_cfg.rx.adc_ch < 4) g_cfg.rx.min = g_cfg.rx.max = adc_raw[g_cfg.rx.adc_ch];
        if (g_cfg.ry.adc_ch < 4) g_cfg.ry.min = g_cfg.ry.max = adc_raw[g_cfg.ry.adc_ch];
        cal_range_active = true;
        cdc_send_str("{\"ok\":\"cal_start\"}\n");
    } else if (strcmp(line, "CAL_RANGE_STOP") == 0) {
        cal_range_active = false;
        send_config_json();
    } else if (strcmp(line, "LIVE 1") == 0) {
        live_telemetry = true;
    } else if (strcmp(line, "LIVE 0") == 0) {
        live_telemetry = false;
    } else if (strcmp(line, "SAVE") == 0) {
        config_save_to_flash();
        cdc_send_str("{\"ok\":\"saved\"}\n");
    } else if (strcmp(line, "RESET") == 0) {
        config_load_defaults(&g_cfg);
        config_save_to_flash();
        send_config_json();
    } else if (strcmp(line, "BOOTSEL") == 0) {
        cdc_send_str("{\"ok\":\"bootsel\"}\n");
        sleep_ms(50);
        reset_usb_boot(0, 0);
    }
}

static void poll_cdc_commands(const uint16_t adc_raw[4]) {
    while (tud_cdc_available()) {
        char c = (char) tud_cdc_read_char();
        if (c == '\r') continue;
        if (c == '\n') {
            cmd_buf[cmd_idx] = '\0';
            if (cmd_idx > 0) {
                handle_command(cmd_buf, adc_raw);
            }
            cmd_idx = 0;
        } else if (cmd_idx < sizeof(cmd_buf) - 1) {
            cmd_buf[cmd_idx++] = c;
        }
    }
}

int main(void) {
    init_hardware();
    config_load_from_flash();
    ai_engine_init();
    g_ai.enabled = (bool)g_cfg.ai_en;

    // Lanca o motor de IA inteiro (int8) no Core 1 sem bloquear o Core 0 (1000 Hz)
    multicore_launch_core1(ai_engine_core1_worker);

    tusb_init();

    xinput_report_t report;
    memset(&report, 0, sizeof(report));
    report.report_id   = 0x00;
    report.report_size = 0x14;

    uint32_t last_telemetry_us = 0;

    while (true) {
        tud_task();

        uint32_t now_us = time_us_32();
        read_buttons_eager(now_us);

        uint16_t adc_raw[4];
        adc_raw[0] = read_adc_oversampled(0);
        adc_raw[1] = read_adc_oversampled(1);
        adc_raw[2] = read_adc_oversampled(2);
        adc_raw[3] = read_adc_oversampled(3);

        uint16_t raw_lx = (g_cfg.lx.adc_ch < 4) ? adc_raw[g_cfg.lx.adc_ch] : g_cfg.lx.center;
        uint16_t raw_ly = (g_cfg.ly.adc_ch < 4) ? adc_raw[g_cfg.ly.adc_ch] : g_cfg.ly.center;
        uint16_t raw_rx = (g_cfg.rx.adc_ch < 4) ? adc_raw[g_cfg.rx.adc_ch] : g_cfg.rx.center;
        uint16_t raw_ry = (g_cfg.ry.adc_ch < 4) ? adc_raw[g_cfg.ry.adc_ch] : g_cfg.ry.center;

        // Publica amostras para o Core 1
        g_ai.raw_lx    = raw_lx;
        g_ai.raw_ly    = raw_ly;
        g_ai.raw_rx    = raw_rx;
        g_ai.raw_ry    = raw_ry;
        g_ai.center_lx = g_cfg.lx.center;
        g_ai.center_ly = g_cfg.ly.center;
        g_ai.center_rx = g_cfg.rx.center;
        g_ai.center_ry = g_cfg.ry.center;

        if (cal_range_active) {
            if (g_cfg.lx.adc_ch < 4) {
                if (raw_lx < g_cfg.lx.min) g_cfg.lx.min = raw_lx;
                if (raw_lx > g_cfg.lx.max) g_cfg.lx.max = raw_lx;
            }
            if (g_cfg.ly.adc_ch < 4) {
                if (raw_ly < g_cfg.ly.min) g_cfg.ly.min = raw_ly;
                if (raw_ly > g_cfg.ly.max) g_cfg.ly.max = raw_ly;
            }
            if (g_cfg.rx.adc_ch < 4) {
                if (raw_rx < g_cfg.rx.min) g_cfg.rx.min = raw_rx;
                if (raw_rx > g_cfg.rx.max) g_cfg.rx.max = raw_rx;
            }
            if (g_cfg.ry.adc_ch < 4) {
                if (raw_ry < g_cfg.ry.min) g_cfg.ry.min = raw_ry;
                if (raw_ry > g_cfg.ry.max) g_cfg.ry.max = raw_ry;
            }
        }

        // Aplica compensacao adaptativa de drift calculada pelo Core 1
        if (g_cfg.ai_en && !cal_range_active) {
            raw_lx = apply_drift_offset(raw_lx, g_ai.drift_off_lx);
            raw_ly = apply_drift_offset(raw_ly, g_ai.drift_off_ly);
            raw_rx = apply_drift_offset(raw_rx, g_ai.drift_off_rx);
            raw_ry = apply_drift_offset(raw_ry, g_ai.drift_off_ry);
        }

        bool act[ACT_COUNT] = { false };
        uint16_t phys_mask = 0;
        for (uint8_t i = 0; i < NUM_BUTTONS; i++) {
            if (btn_state[i]) {
                phys_mask |= (uint16_t)(1u << i);
                uint8_t a = g_cfg.pin_action[i];
                if (a > ACT_NONE && a < ACT_COUNT) {
                    act[a] = true;
                }
            }
        }

        bool d_up    = act[ACT_UP];
        bool d_down  = act[ACT_DOWN];
        bool d_left  = act[ACT_LEFT];
        bool d_right = act[ACT_RIGHT];

        if (d_left && !prev_left)   last_horz_right = false;
        if (d_right && !prev_right) last_horz_right = true;
        if (d_up && !prev_up)       last_vert_up    = true;
        if (d_down && !prev_down)   last_vert_up    = false;
        prev_left = d_left; prev_right = d_right; prev_up = d_up; prev_down = d_down;

        if (d_left && d_right) {
            if (g_cfg.socd_mode == SOCD_LAST_INPUT) {
                d_left  = !last_horz_right;
                d_right =  last_horz_right;
            } else {
                d_left = d_right = false;
            }
        }
        if (d_up && d_down) {
            if (g_cfg.socd_mode == SOCD_UP_PRIORITY) {
                d_down = false;
            } else if (g_cfg.socd_mode == SOCD_LAST_INPUT) {
                d_up   =  last_vert_up;
                d_down = !last_vert_up;
            } else {
                d_up = d_down = false;
            }
        }

        uint8_t b1 = 0, b2 = 0;
        if (d_up)           b1 |= XINPUT_BTN_UP;
        if (d_down)         b1 |= XINPUT_BTN_DOWN;
        if (d_left)         b1 |= XINPUT_BTN_LEFT;
        if (d_right)        b1 |= XINPUT_BTN_RIGHT;
        if (act[ACT_START]) b1 |= XINPUT_BTN_START;
        if (act[ACT_BACK])  b1 |= XINPUT_BTN_BACK;
        if (act[ACT_L3])    b1 |= XINPUT_BTN_L3;
        if (act[ACT_R3])    b1 |= XINPUT_BTN_R3;

        if (act[ACT_LB])    b2 |= XINPUT_BTN_LB;
        if (act[ACT_RB])    b2 |= XINPUT_BTN_RB;
        if (act[ACT_A])     b2 |= XINPUT_BTN_A;
        if (act[ACT_B])     b2 |= XINPUT_BTN_B;
        if (act[ACT_X])     b2 |= XINPUT_BTN_X;
        if (act[ACT_Y])     b2 |= XINPUT_BTN_Y;
        if (act[ACT_GUIDE]) b2 |= XINPUT_BTN_GUIDE;

        if (act[ACT_START] && act[ACT_BACK]) {
            b2 |= XINPUT_BTN_GUIDE;
            b1 &= ~(XINPUT_BTN_START | XINPUT_BTN_BACK);
        }

        report.buttons1 = b1;
        report.buttons2 = b2;
        report.lt       = act[ACT_LT] ? 255 : 0;
        report.rt       = act[ACT_RT] ? 255 : 0;

        process_stick(raw_lx, raw_ly, &g_cfg.lx, &g_cfg.ly,
                      g_cfg.dz_in_l, g_cfg.dz_out_l, g_cfg.curve_l,
                      &report.lx, &report.ly);

        process_stick(raw_rx, raw_ry, &g_cfg.rx, &g_cfg.ry,
                      g_cfg.dz_in_r, g_cfg.dz_out_r, g_cfg.curve_r,
                      &report.rx, &report.ry);

        // Aplica suavizacao adaptativa anti-tremor no RS (0 filtro em flicks)
        if (g_cfg.ai_en) {
            uint8_t s = g_ai.smooth_q8_r;
            if (s == 0) {
                filt_rx = report.rx;
                filt_ry = report.ry;
            } else {
                int32_t alpha = 256 - (int32_t)s;
                filt_rx += ((int32_t)report.rx - filt_rx) * alpha / 256;
                filt_ry += ((int32_t)report.ry - filt_ry) * alpha / 256;
                report.rx = (int16_t)filt_rx;
                report.ry = (int16_t)filt_ry;
            }
        }

        // Macro Auto-Strafe Blend (LB + RB)
        bool strafe_active = g_cfg.strafe_en && act[ACT_LB] && act[ACT_RB];
        if (strafe_active) {
            if (!strafe_was_active) {
                strafe_start_us = now_us;
                strafe_was_active = true;
            }
            uint32_t half_ms = (g_cfg.strafe_ms < 60u) ? 60u : (uint32_t)g_cfg.strafe_ms;
            int32_t  amp     = (32767 * (int32_t)g_cfg.strafe_amp) / 100;
            uint32_t elapsed_us = now_us - strafe_start_us;
            int32_t  strafe_offset = 0;

            if (g_cfg.strafe_mode == 0) {
                bool go_right = (((elapsed_us / 1000u) / half_ms) & 1u) == 0;
                strafe_offset = go_right ? amp : -amp;
            } else {
                float period_us = (float)(half_ms * 2000u);
                float phase = fmodf((float)elapsed_us, period_us) / period_us;
                strafe_offset = (int32_t)(sinf(phase * 6.2831853f) * (float)amp);
            }

            int32_t combined_lx = (int32_t)report.lx + strafe_offset;
            if (combined_lx >  32767) combined_lx =  32767;
            if (combined_lx < -32768) combined_lx = -32768;
            report.lx = (int16_t)combined_lx;
        } else {
            strafe_was_active = false;
        }

        if (xinput_ready()) {
            xinput_send_report(&report);
        }

        poll_cdc_commands(adc_raw);

        if (live_telemetry && (now_us - last_telemetry_us >= 16000u)) {
            last_telemetry_us = now_us;
            char tel[260];
            snprintf(tel, sizeof(tel),
                "{\"live\":1,\"lx\":%d,\"ly\":%d,\"rx\":%d,\"ry\":%d,"
                "\"b1\":%u,\"b2\":%u,\"lt\":%u,\"rt\":%u,\"gpio\":%u,"
                "\"raw\":[%u,%u,%u,%u],\"ai_s\":%u,\"ai_d\":[%d,%d,%d,%d]}\n",
                report.lx, report.ly, report.rx, report.ry,
                report.buttons1, report.buttons2, report.lt, report.rt, phys_mask,
                adc_raw[0], adc_raw[1], adc_raw[2], adc_raw[3],
                g_ai.smooth_q8_r,
                g_ai.drift_off_lx, g_ai.drift_off_ly, g_ai.drift_off_rx, g_ai.drift_off_ry);
            cdc_send_str(tel);
        }
    }
}
