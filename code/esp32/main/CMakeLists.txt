idf_component_register(
    SRCS "main.cpp" "drive.cpp" "rover.cpp" "wifi.cpp"
         "can.cpp" "motor.cpp" "upgrade.cpp" "config.cpp" "parameters.cpp" "experiment.cpp" "web.cpp"
         "fixed_lqr.cpp" "balance.cpp" "attitude.cpp" "preview.cpp" "vmc.cpp"
    INCLUDE_DIRS "." "../../common"
    LDFRAGMENTS "control.lf"
    PRIV_REQUIRES esp_app_format esp_wifi esp_event esp_netif nvs_flash esp_http_server
                  esp_driver_twai esp_driver_i2c esp_driver_gptimer esp_timer
    EMBED_TXTFILES "../web/index.html" "../web/style.css" "../web/app.js"
)

target_compile_definitions(${COMPONENT_LIB} PRIVATE ATTITUDE_KP=1.f)
target_compile_options(${COMPONENT_LIB} PRIVATE $<$<COMPILE_LANGUAGE:CXX>:-Wno-missing-field-initializers>)
set_source_files_properties(drive.cpp rover.cpp vmc.cpp PROPERTIES COMPILE_OPTIONS "-O2;-fno-math-errno")
