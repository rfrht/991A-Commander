#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

int  sim_amp_ws_get_fd(void);
bool sim_amp_ws_is_connecting(void);
void sim_amp_ws_init(void);
void sim_amp_ws_configure(bool enabled, const char *ip);
void sim_amp_ws_poll(uint32_t now_ms);
int  sim_amp_ws_send_bin(const uint8_t *data, size_t len, void *ctx);
void sim_amp_ws_force_close(void *ctx);
