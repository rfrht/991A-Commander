#pragma once

#include <stdbool.h>
#include <stdint.h>

void sim_rtlsdr_init(void);
void sim_rtlsdr_shutdown(void);

/* Configure/start/stop RTL-SDR capture (or synthetic RF fallback if no dongle). */
void sim_rtlsdr_configure(bool active, uint32_t if_hz, uint32_t sample_rate_hz,
                          int16_t gain_db10, int16_t ppm);

/* Call periodically from sim_main loop (drives synthetic RF when no dongle is present). */
void sim_rtlsdr_poll(uint32_t now_ms, uint32_t vfo_hz);

bool sim_rtlsdr_is_live_hw(void);
bool sim_rtlsdr_is_present(void);

