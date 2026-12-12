#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef void (*sim_hid_phone_cb_t)(void);

void sim_hid_sc60_init(sim_hid_phone_cb_t on_phone_toggle);
void sim_hid_sc60_shutdown(void);
void sim_hid_sc60_poll(uint32_t now_ms);
void sim_hid_sc60_set_tx_led(bool tx_on);
