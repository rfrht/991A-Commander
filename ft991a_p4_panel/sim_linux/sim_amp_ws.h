#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void sim_amp_ws_init(void);
void sim_amp_ws_configure(bool enabled, const char *ip);
void sim_amp_ws_set_wake_target(bool enabled, const char *ip);
void sim_amp_ws_poll(uint32_t now_ms);
int  sim_amp_ws_send_bin(const uint8_t *data, size_t len, void *ctx);
bool sim_amp_ws_wake_screen(void *ctx);
void sim_amp_ws_force_close(void *ctx);
