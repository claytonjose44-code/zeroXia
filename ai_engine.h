#ifndef _AI_ENGINE_H_
#define _AI_ENGINE_H_

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    // Entradas escritas pelo Core 0 (1000 Hz)
    volatile uint16_t raw_lx;
    volatile uint16_t raw_ly;
    volatile uint16_t raw_rx;
    volatile uint16_t raw_ry;
    volatile uint16_t center_lx;
    volatile uint16_t center_ly;
    volatile uint16_t center_rx;
    volatile uint16_t center_ry;
    volatile bool     enabled;

    // Saidas calculadas pelo Core 1 (motor int8)
    volatile int16_t  drift_off_lx;
    volatile int16_t  drift_off_ly;
    volatile int16_t  drift_off_rx;
    volatile int16_t  drift_off_ry;
    volatile uint8_t  smooth_q8_r;   // 0 = sem filtro (flick), 255 = suavizacao maxima (micro-tremor)
    volatile uint32_t inferences;    // contador de ciclos do Core 1
} ai_shared_t;

extern ai_shared_t g_ai;

void ai_engine_init(void);
void ai_engine_core1_worker(void);

#endif
