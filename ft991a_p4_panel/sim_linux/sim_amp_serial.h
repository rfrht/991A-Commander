#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void sim_amp_serial_init(void);
void sim_amp_serial_configure(bool enabled, const char *dev_path);
void sim_amp_serial_poll(uint32_t now_ms);
int  sim_amp_serial_send_raw(const uint8_t *data, size_t len, void *ctx);
void sim_amp_serial_force_close(void *ctx);
int  sim_amp_serial_get_fd(void);
