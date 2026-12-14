idf_component_register(
    SRCS "main.c" "drive.c" "wifi.c"
         "can.c" "motor.c" "upgrade.c" "config.c" "parameters.c" "experiment.c" "web.c"
         "fixed_lqr.c" "balance.c" "attitude.c" "preview.c" "vmc.c"
    INCLUDE_DIRS "." "../../common"
    PRIV_REQUIRES esp_wifi esp_event esp_netif nvs_flash esp_http_server
                  esp_driver_twai esp_driver_i2c esp_driver_gptimer esp_timer
    EMBED_TXTFILES "../web/index.html" "../web/style.css" "../web/app.js"
)

target_compile_definitions(${COMPONENT_LIB} PRIVATE ATTITUDE_KP=1.f)
