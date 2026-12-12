#pragma once

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Serialize current btn_store + live rig snapshot to heap string (caller must free()) */
char *panel_json_serialize_state(bool include_rig_telemetry);

/* Parse incoming JSON string and update btn_store in-memory */
bool  panel_json_apply_config(const char *json_str);

/* Load/Save buttons.json on POSIX/SPIFFS filesystem */
bool  panel_json_load_file(const char *filepath);
bool  panel_json_save_file(const char *filepath);

#ifdef __cplusplus
}
#endif