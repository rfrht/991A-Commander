#pragma once

#include <stdbool.h>
#include "btn_store.h"

/* Role-aware SDL2/PipeWire audio bridge:
 * - LOCAL:  SC60 headset <-> FT-991A USB Audio CODEC (4 streams)
 * - SERVER: FT-991A USB Audio CODEC only (2 streams <-> remote_link)
 * - CLIENT: SC60 headset only (2 streams <-> remote_link) */
void sim_audio_init(bool enabled, remote_role_t role);
void sim_audio_configure(bool enabled, remote_role_t role);
void sim_audio_set_enabled(bool enabled);
void sim_audio_shutdown(void);
bool sim_audio_is_active(void);
