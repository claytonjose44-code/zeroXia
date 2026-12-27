#include "ai_engine.h"
#include "pico/stdlib.h"
#include <stdlib.h>
#include <string.h>

ai_shared_t g_ai;

// Janela curta (32 amostras) para deteccao de drift em repouso
#define WIN_SIZE 32

typedef struct {
    int32_t buf[WIN_SIZE];
    int32_t sum;
    uint8_t idx;
    uint8_t count;
    int32_t drift_q8; // offset em ponto fixo (Q8)
} axis_tracker_t;

static axis_tracker_t tr_lx, tr_ly, tr_rx, tr_ry;

void ai_engine_init(void) {
    memset((void *)&g_ai, 0, sizeof(g_ai));
    memset(&tr_lx, 0, sizeof(tr_lx));
    memset(&tr_ly, 0, sizeof(tr_ly));
    memset(&tr_rx, 0, sizeof(tr_rx));
    memset(&tr_ry, 0, sizeof(tr_ry));
    g_ai.enabled = true;
}

// Atualiza estimativa de drift apenas quando o eixo esta parado proximo ao centro
static int16_t update_drift_tracker(axis_tracker_t * t, uint16_t raw, uint16_t center) {
    int32_t delta = (int32_t)raw - (int32_t)center;

    // Ignora movimento intencional do polegar (> 160 counts ~ 8% do curso)
    if (abs(delta) > 160) {
        return (int16_t)(t->drift_q8 >> 8);
    }

    if (t->count == WIN_SIZE) {
        t->sum -= t->buf[t->idx];
    } else {
        t->count++;
    }
    t->buf[t->idx] = delta;
    t->sum += delta;
    t->idx = (uint8_t)((t->idx + 1u) % WIN_SIZE);

    if (t->count == WIN_SIZE) {
        int32_t mean = t->sum / WIN_SIZE;
        // Convergencia lenta (evita perseguir ruido instantaneo)
        int32_t target_q8 = mean << 8;
        t->drift_q8 += (target_q8 - t->drift_q8) >> 5;

        // Limite de seguranca: +-120 counts
        int32_t max_q8 = 120 << 8;
        if (t->drift_q8 >  max_q8) t->drift_q8 =  max_q8;
        if (t->drift_q8 < -max_q8) t->drift_q8 = -max_q8;
    }

    return (int16_t)(t->drift_q8 >> 8);
}

// Classificador inteiro (int8) de micro-tremor vs. flick no RS
// Quanto menor a velocidade media combinada, maior o fator de suavizacao.
static uint8_t classify_rs_smooth_q8(int32_t vx, int32_t vy) {
    int32_t speed = abs(vx) + abs(vy);
    if (speed <= 6)  return 180; // repouso / micro-tremor -> suavizacao alta
    if (speed <= 18) return 110; // micro-ajuste fino de mira -> suavizacao media
    if (speed <= 40) return 40;  // tracking rapido -> filtro minimo
    return 0;                    // flick -> 0ms de filtro
}

void ai_engine_core1_worker(void) {
    int32_t prev_rx = 2048;
    int32_t prev_ry = 2048;

    while (true) {
        if (g_ai.enabled) {
            uint16_t r_lx = g_ai.raw_lx;
            uint16_t r_ly = g_ai.raw_ly;
            uint16_t r_rx = g_ai.raw_rx;
            uint16_t r_ry = g_ai.raw_ry;

            g_ai.drift_off_lx = update_drift_tracker(&tr_lx, r_lx, g_ai.center_lx);
            g_ai.drift_off_ly = update_drift_tracker(&tr_ly, r_ly, g_ai.center_ly);
            g_ai.drift_off_rx = update_drift_tracker(&tr_rx, r_rx, g_ai.center_rx);
            g_ai.drift_off_ry = update_drift_tracker(&tr_ry, r_ry, g_ai.center_ry);

            int32_t vx = (int32_t)r_rx - prev_rx;
            int32_t vy = (int32_t)r_ry - prev_ry;
            prev_rx = (int32_t)r_rx;
            prev_ry = (int32_t)r_ry;

            g_ai.smooth_q8_r = classify_rs_smooth_q8(vx, vy);
            g_ai.inferences++;
        } else {
            g_ai.drift_off_lx = 0;
            g_ai.drift_off_ly = 0;
            g_ai.drift_off_rx = 0;
            g_ai.drift_off_ry = 0;
            g_ai.smooth_q8_r  = 0;
        }

        // ~200 Hz (5 ms) no Core 1 sem impactar os 1000 Hz do Core 0
        sleep_ms(5);
    }
}
