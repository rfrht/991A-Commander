#pragma once
#include <stdbool.h>
#include <stdint.h>

int  sim_http_get_poll_fds(int *out_fds, int max_fds);
int  sim_http_init(uint16_t port, const char *json_path);
/* Polls non-blocking HTTP socket; returns true when POST /api/config updated buttons */
bool sim_http_poll(void);
void sim_http_set_enabled(bool enable);