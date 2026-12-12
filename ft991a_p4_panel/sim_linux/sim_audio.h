#pragma once

#include <stdbool.h>

/* Opens Sennheiser SC60 <-> FT-991A USB Audio CODEC directly via SDL2/PipeWire
 * without modifying Fedora's default audio devices. */
void sim_audio_init(bool enabled);
void sim_audio_set_enabled(bool enabled);
void sim_audio_shutdown(void);
bool sim_audio_is_active(void);
