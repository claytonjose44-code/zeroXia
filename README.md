# ZeroX AI — Firmware XInput 1000Hz Dual-Core (RP2040-Zero)

Firmware XInput 1000 Hz para **Waveshare RP2040-Zero** com arquitetura **Dual-Core**:
- **Core 0 (1000 Hz):** USB XInput, Eager Debounce (com boot seguro), SOCD Cleaner, Auto-Strafe Blend (`LB + RB`) e porta Serial CDC.
- **Core 1 (~200 Hz):** Motor inteiro (`ai_engine.c`) com **Auto-Calibração Adaptativa de Drift** (Hall/TMR) e **Classificador de Micro-Tremor vs. Flick no RS** (zero filtro em movimentos rápidos).

## Comando Serial Adicional
- `SET ai_en=1` / `SET ai_en=0` — liga/desliga o motor de IA em tempo real (salvo na Flash via `SAVE`).
- Telemetria `LIVE 1` inclui `"ai_s"` (nível de suavização `0..255`) e `"ai_d":[lx,ly,rx,ry]` (offsets de drift estimados pelo Core 1).
