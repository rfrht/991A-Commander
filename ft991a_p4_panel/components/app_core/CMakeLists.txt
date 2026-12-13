idf_component_register(
    SRCS "amp_client.c" "audio_bridge.c" "btn_store.c" "cat_engine.c" "cJSON.c" "panel_json.c" "remote_link.c" "scope_dsp.c" "ui_panel.c"
    INCLUDE_DIRS "include"
    REQUIRES lvgl
    PRIV_REQUIRES lwip freertos heap
)
set_source_files_properties(cJSON.c PROPERTIES COMPILE_FLAGS "-Wno-error")
